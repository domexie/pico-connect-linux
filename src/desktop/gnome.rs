//! Mutter's read-only display state. Keep compositor coordinates separate from
//! PICO's primary-relative physical pixels, including fractional scaling.
use std::{
    collections::{BTreeMap, HashMap},
    process::Command,
    sync::{LazyLock, Mutex},
};

use anyhow::{Context, Result, ensure};
use serde::Deserialize;
use serde_json::Value;

use super::backend::ScreenCastLayout;
use super::display::LogicalMonitorRect;
use crate::proto::ps_rpc::pico_connect::{DisplayInfo, DisplayType, Resolution};

type Properties = HashMap<String, Variant>;
type MonitorSpec = (String, String, String, String);
type Mode = (String, u32, u32, f64, f64, Vec<f64>, Properties);
type Monitor = (MonitorSpec, Vec<Mode>, Properties);
type LogicalMonitor = (i32, i32, f64, u32, bool, Vec<MonitorSpec>, Properties);

#[derive(Deserialize)]
struct Variant {
    data: Value,
}

#[derive(Deserialize)]
struct CurrentState {
    data: (u32, Vec<Monitor>, Vec<LogicalMonitor>, Properties),
}

// The portal keeps its grants by display_id across rescans. Never recycle an ID
// when an earlier connector appears, disappears, or gets a different monitor.
// Keep numeric IDs well above DRM's small indices and the virtual manager's
// 1001, 1002, ... even during a temporary DRM fallback, but within signed int.
const FIRST_MONITOR_ID: u64 = 1 << 30;

fn monitor_id(spec: &MonitorSpec) -> Option<u64> {
    // Mutter's ScreenCast virtual monitors appear in GetCurrentState *after*
    // stream negotiation. Keep their rects for input, but don't advertise a
    // second physical display. A connector name alone isn't proof.
    let (connector, vendor, product, _) = spec;
    if vendor == "MetaVendor"
        && product == "Virtual remote monitor"
        && connector.starts_with("Meta-")
    {
        return None;
    }
    static IDS: LazyLock<Mutex<HashMap<MonitorSpec, u64>>> = LazyLock::new(Default::default);
    let mut ids = IDS.lock().unwrap();
    let next = FIRST_MONITOR_ID + ids.len() as u64;
    Some(*ids.entry(spec.clone()).or_insert(next))
}

pub(super) fn is_monitor_id(id: &str) -> bool {
    id.parse::<u64>().is_ok_and(|n| n >= FIRST_MONITOR_ID)
}

struct Output {
    id: Option<u64>,
    rect: LogicalMonitorRect,
    width: u32,
    height: u32,
    refresh_hz: f64,
    scale: f64,
    transform: u32,
    primary: bool,
}

pub(super) struct Layout {
    outputs: BTreeMap<String, Output>,
    logical_layout: bool,
}

impl Layout {
    pub(super) fn query() -> Result<Self> {
        let output = Command::new("busctl")
            .args([
                "--user",
                "--json=short",
                "--timeout=1",
                "call",
                "org.gnome.Mutter.DisplayConfig",
                "/org/gnome/Mutter/DisplayConfig",
                "org.gnome.Mutter.DisplayConfig",
                "GetCurrentState",
            ])
            .output()
            .context("running busctl for GNOME GetCurrentState")?;
        ensure!(
            output.status.success(),
            "GNOME GetCurrentState failed ({}): {}",
            output.status,
            String::from_utf8_lossy(&output.stderr).trim()
        );
        let layout = Self::parse(&output.stdout)?;
        ensure!(
            !layout.outputs.is_empty(),
            "GNOME GetCurrentState returned no active outputs with a current mode"
        );
        Ok(layout)
    }

    fn parse(data: &[u8]) -> Result<Self> {
        let state: CurrentState =
            serde_json::from_slice(data).context("parsing GNOME GetCurrentState JSON tuples")?;
        let (_, monitors, logical_monitors, properties) = state.data;
        let layout_mode = properties
            .get("layout-mode")
            .and_then(|v| v.data.as_u64())
            .context("parsing GNOME GetCurrentState: missing or invalid layout-mode")?;
        ensure!(
            matches!(layout_mode, 1 | 2),
            "parsing GNOME GetCurrentState: unsupported layout-mode {layout_mode}"
        );
        let logical_layout = layout_mode == 1;
        let mut outputs = BTreeMap::new();
        for (x, y, scale, transform, primary, specs, _) in logical_monitors {
            ensure!(
                scale.is_finite() && scale > 0. && transform <= 7,
                "parsing GNOME GetCurrentState: invalid scale {scale} or transform {transform} at ({x}, {y})"
            );
            for spec in specs {
                let (name, _, _, _) = &spec;
                let (_, modes, _) = monitors
                    .iter()
                    .find(|(monitor_spec, _, _)| *monitor_spec == spec)
                    .with_context(|| {
                        format!("parsing GNOME GetCurrentState: active output {name} has no monitor entry")
                    })?;
                let Some(mode) = modes.iter().find(|mode| {
                    mode.6.get("is-current").and_then(|v| v.data.as_bool()) == Some(true)
                }) else {
                    tracing::warn!(
                        "GNOME GetCurrentState: active output {name} has no current mode; skipping output"
                    );
                    continue;
                };
                // Mutter and portal frames use transformed output dimensions.
                let (width, height) = if transform % 2 == 1 {
                    (mode.2, mode.1)
                } else {
                    (mode.1, mode.2)
                };
                let divisor = if logical_layout { scale } else { 1. };
                let rect_width = (f64::from(width) / divisor).round();
                let rect_height = (f64::from(height) / divisor).round();
                ensure!(
                    (1. ..=f64::from(i32::MAX)).contains(&rect_width)
                        && (1. ..=f64::from(i32::MAX)).contains(&rect_height),
                    "parsing GNOME GetCurrentState: invalid dimensions for output {name} ({width}x{height}, scale {scale})"
                );
                outputs.insert(
                    name.clone(),
                    Output {
                        id: monitor_id(&spec),
                        rect: LogicalMonitorRect {
                            x,
                            y,
                            width: rect_width as i32,
                            height: rect_height as i32,
                        },
                        width,
                        height,
                        refresh_hz: mode.3,
                        scale,
                        transform,
                        primary,
                    },
                );
            }
        }
        Ok(Self {
            outputs,
            logical_layout,
        })
    }
}

impl ScreenCastLayout for Layout {
    fn displays(&self) -> Vec<DisplayInfo> {
        // Mirrors share a logical primary; choose just one physical connector.
        let physical = self
            .outputs
            .iter()
            .filter_map(|(name, output)| Some((output.id?, name, output)));
        let primary = physical
            .clone()
            .find(|(_, _, output)| output.primary)
            .or_else(|| physical.clone().next());
        let Some((_, primary_name, primary_output)) = primary else {
            return Vec::new();
        };
        let reference_scale = if self.logical_layout {
            primary_output.scale
        } else {
            1.
        };
        physical
            .map(|(id, name, output)| DisplayInfo {
                display_id: id.to_string(),
                display_name: name.clone(),
                display_type: DisplayType::KDisplayTypePhysical as i32,
                connected: true,
                main_display: name == primary_name,
                capturable: Some(true),
                refresh_rate_khz: (output.refresh_hz * 1000.).round() as i32,
                // Match KScreen's primary-relative physical coordinate contract.
                origin_x: ((f64::from(output.rect.x) - f64::from(primary_output.rect.x))
                    * reference_scale)
                    .round() as f32,
                origin_y: ((f64::from(output.rect.y) - f64::from(primary_output.rect.y))
                    * reference_scale)
                    .round() as f32,
                current_resolution: Some(Resolution {
                    width: output.width as f32,
                    height: output.height as f32,
                    // PICO multiplies these already-physical dimensions by scale.
                    scale: 1.,
                }),
                resolution_list: super::display::standard_resolutions(
                    output.width as f32,
                    output.height as f32,
                ),
                rotation_clockwise_degree: 0,
            })
            .collect()
    }

    /// The picker may stay open across a hotplug. A grant refers to Mutter's
    /// logical output, never the nearest connector in an older display list.
    fn stream_id(&self, position: Option<(i32, i32)>, size: Option<(i32, i32)>) -> Option<String> {
        let mut matches = self.outputs.values().filter(|output| {
            let r = output.rect;
            position.is_none_or(|pos| pos == (r.x, r.y))
                && size.is_none_or(|(w, h)| {
                    (w, h) == (r.width, r.height)
                        || (w > 0 && h > 0 && (w as u32, h as u32) == (output.width, output.height))
                })
        });
        let first = matches.next()?;
        // Mirrors share the same logical rectangle. Two different monitors
        // of the same size without a position, however, cannot be identified.
        if matches.any(|other| other.rect != first.rect) {
            return None;
        }
        Some(first.id?.to_string())
    }
}

impl Layout {
    pub(super) fn rects(&self) -> HashMap<String, LogicalMonitorRect> {
        self.outputs
            .iter()
            .map(|(name, output)| (name.clone(), output.rect))
            .collect()
    }

    pub(super) fn output_transform(&self, name: &str) -> Option<&'static str> {
        Some(match self.outputs.get(name)?.transform {
            0 => "Normal",
            1 => "90",
            2 => "180",
            3 => "270",
            4 => "Flipped",
            5 => "Flipped90",
            6 => "Flipped180",
            7 => "Flipped270",
            _ => unreachable!("validated Mutter transform"),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn spec(name: &str) -> Value {
        json!([name, "vendor", "product", "serial"])
    }

    fn mode(width: u32, height: u32, current: bool) -> Value {
        json!([
            "mode", width, height, 120., 1., [1., 1.333333373, 2.],
            {"is-current": {"type": "b", "data": current}}
        ])
    }

    fn monitor(name: &str, modes: Vec<Value>) -> Value {
        json!([spec(name), modes, {}])
    }

    fn logical(names: &[&str], x: i32, y: i32, scale: f64, transform: u32, primary: bool) -> Value {
        let specs: Vec<_> = names.iter().map(|name| spec(name)).collect();
        json!([x, y, scale, transform, primary, specs, {}])
    }

    fn state(monitors: Vec<Value>, logical: Vec<Value>, layout_mode: u32) -> Value {
        json!({
            "type": "ua((ssss)a(siiddada{sv})a{sv})a(iiduba(ssss)a{sv})a{sv}",
            "data": [1, monitors, logical, {"layout-mode": {"type": "u", "data": layout_mode}}]
        })
    }

    fn parse(state: Value) -> Layout {
        Layout::parse(&serde_json::to_vec(&state).unwrap()).unwrap()
    }

    fn single(scale: f64, transform: u32, layout_mode: u32) -> Layout {
        parse(state(
            vec![monitor("eDP-1", vec![mode(2560, 1600, true)])],
            vec![logical(&["eDP-1"], 0, 0, scale, transform, true)],
            layout_mode,
        ))
    }

    #[test]
    fn fractional_scale_keeps_physical_pixels_and_logical_rect_separate() {
        let layout = single(1.333333373, 0, 1);
        let rect = layout.rects()["eDP-1"];
        assert_eq!(
            (rect.x, rect.y, rect.width, rect.height),
            (0, 0, 1920, 1200)
        );
        let displays = layout.displays();
        let display = &displays[0];
        assert_eq!(display.display_name, "eDP-1");
        assert!(is_monitor_id(&display.display_id));
        for size in [(1920, 1200), (2560, 1600)] {
            assert_eq!(
                layout.stream_id(Some((0, 0)), Some(size)).as_ref(),
                Some(&display.display_id)
            );
        }
        assert_eq!(layout.stream_id(Some((0, 0)), Some((1920, 1080))), None);
        assert!(display.main_display);
        assert_eq!(display.refresh_rate_khz, 120_000);
        let resolution = display.current_resolution.as_ref().unwrap();
        assert_eq!(
            (resolution.width, resolution.height, resolution.scale),
            (2560., 1600., 1.)
        );
    }

    #[test]
    fn quarter_turn_swaps_dimensions_before_scaling() {
        let layout = single(1.333333373, 1, 1);
        let rect = layout.rects()["eDP-1"];
        assert_eq!((rect.width, rect.height), (1200, 1920));
        let displays = layout.displays();
        let resolution = displays[0].current_resolution.as_ref().unwrap();
        assert_eq!((resolution.width, resolution.height), (1600., 2560.));
        assert_eq!(layout.output_transform("eDP-1"), Some("90"));
    }

    #[test]
    fn physical_layout_does_not_divide_or_rescale_coordinates() {
        let layout = parse(state(
            vec![
                monitor("eDP-1", vec![mode(2560, 1600, true)]),
                monitor("DP-1", vec![mode(1920, 1080, true)]),
            ],
            vec![
                logical(&["eDP-1"], 100, 50, 2., 0, true),
                logical(&["DP-1"], -1820, 50, 1., 0, false),
            ],
            2,
        ));
        let rect = layout.rects()["eDP-1"];
        assert_eq!((rect.width, rect.height), (2560, 1600));
        let displays = layout.displays();
        assert_eq!((displays[0].origin_x, displays[0].origin_y), (-1920., 0.));
    }

    #[test]
    fn negative_coordinates_remain_logical_but_pico_origins_use_primary_scale() {
        let layout = parse(state(
            vec![
                monitor("eDP-1", vec![mode(1920, 1080, true)]),
                monitor("DP-1", vec![mode(1280, 720, true)]),
            ],
            vec![
                logical(&["eDP-1"], 100, 50, 1.5, 0, true),
                logical(&["DP-1"], -1180, -670, 1., 0, false),
            ],
            1,
        ));
        let rect = layout.rects()["DP-1"];
        assert_eq!(
            (rect.x, rect.y, rect.width, rect.height),
            (-1180, -670, 1280, 720)
        );
        let displays = layout.displays();
        assert_eq!(displays[0].display_name, "DP-1");
        assert_eq!(
            (displays[0].origin_x, displays[0].origin_y),
            (-1920., -1080.)
        );
        assert!(!displays[0].main_display);
        assert_eq!(displays[1].display_name, "eDP-1");
        assert_ne!(displays[0].display_id, displays[1].display_id);
        assert_eq!((displays[1].origin_x, displays[1].origin_y), (0., 0.));
        assert!(displays[1].main_display);
    }

    #[test]
    fn hotplug_keeps_granted_node_and_input_on_the_same_monitor() {
        let before = single(1., 0, 1);
        let granted = before.stream_id(Some((0, 0)), None).unwrap();
        let nodes = HashMap::from([(granted.clone(), 42)]);
        // DP-1 sorts before eDP-1 and takes its previous position and size.
        let after = parse(state(
            vec![
                monitor("DP-1", vec![mode(2560, 1600, true)]),
                monitor("eDP-1", vec![mode(2560, 1600, true)]),
            ],
            vec![
                logical(&["DP-1"], 0, 0, 1., 0, false),
                logical(&["eDP-1"], 2560, 0, 1., 0, true),
            ],
            1,
        ));
        let displays = after.displays();
        assert!(!nodes.contains_key(&displays[0].display_id));
        assert_eq!(nodes[&displays[1].display_id], 42);
        assert_eq!(
            after.stream_id(Some((2560, 0)), None),
            Some(granted.clone())
        );
        assert_eq!(after.stream_id(Some((2500, 0)), None), None);
        assert_eq!(after.stream_id(None, Some((2560, 1600))), None);
        assert_eq!(after.stream_id(None, None), None);
        let target = displays.iter().find(|d| d.display_id == granted).unwrap();
        assert_eq!(
            crate::desktop::pointer::point(&after.rects(), &target.display_name, 0., 0.),
            Some((2560, 0, 5120, 1600))
        );
        // Removing DP-1 again and changing mode / transform doesn't change identity.
        assert_eq!(single(2., 1, 1).displays()[0].display_id, granted);
        assert!(!is_monitor_id("1"));
        assert!(!is_monitor_id("1001"));
    }

    #[test]
    fn replacement_on_the_same_connector_does_not_inherit_a_grant() {
        let mut replacement = monitor("eDP-1", vec![mode(2560, 1600, true)]);
        replacement[0][3] = json!("new serial");
        let mut output = logical(&["eDP-1"], 0, 0, 1., 0, true);
        output[5][0] = replacement[0].clone();
        let after = parse(state(vec![replacement], vec![output], 1));
        assert_ne!(
            single(1., 0, 1).stream_id(None, None),
            after.stream_id(None, None)
        );
    }

    #[test]
    fn remote_monitor_keeps_an_input_rect_but_no_physical_id() {
        let mut remote = monitor("Meta-0", vec![mode(1920, 1080, true)]);
        remote[0] = json!(["Meta-0", "MetaVendor", "Virtual remote monitor", "0x01"]);
        let mut output = logical(&["Meta-0"], 0, 0, 1., 0, true);
        output[5][0] = remote[0].clone();
        let layout = parse(state(
            vec![remote, monitor("Meta-1", vec![mode(1920, 1080, true)])],
            vec![output, logical(&["Meta-1"], 1920, 0, 1., 0, false)],
            1,
        ));
        let physical = layout.displays();
        assert_eq!(physical.len(), 1);
        assert_eq!(
            physical[0].display_name, "Meta-1",
            "name alone is not proof"
        );
        assert!(physical[0].main_display);
        assert_eq!(physical[0].origin_x, 0.);
        assert_eq!(layout.rects()["Meta-0"].width, 1920);
        assert_eq!(layout.stream_id(Some((0, 0)), None), None);
        assert_eq!(layout.stream_id(None, Some((1920, 1080))), None);
    }

    #[test]
    fn current_mode_need_not_be_first_and_inactive_outputs_are_ignored() {
        let layout = parse(state(
            vec![
                monitor(
                    "eDP-1",
                    vec![mode(1024, 768, false), mode(2560, 1600, true)],
                ),
                monitor("DP-1", vec![mode(1920, 1080, true)]),
            ],
            vec![logical(&["eDP-1"], 0, 0, 1.333333373, 0, true)],
            1,
        ));
        assert_eq!(layout.displays().len(), 1);
        let rect = layout.rects()["eDP-1"];
        assert_eq!((rect.width, rect.height), (1920, 1200));
        assert!(!layout.rects().contains_key("DP-1"));
    }

    #[test]
    fn missing_current_mode_is_not_guessed_from_first_or_preferred() {
        let mut not_current = mode(2560, 1600, false);
        not_current[6] = json!({"is-preferred": {"type": "b", "data": true}});
        let layout = parse(state(
            vec![monitor("eDP-1", vec![not_current])],
            vec![logical(&["eDP-1"], 0, 0, 1., 0, true)],
            1,
        ));
        assert!(layout.displays().is_empty());
        assert!(layout.rects().is_empty());
    }

    #[test]
    fn mirrors_expose_each_connector_with_one_primary() {
        let layout = parse(state(
            vec![
                monitor("eDP-1", vec![mode(2560, 1600, true)]),
                monitor("DP-1", vec![mode(2560, 1600, true)]),
            ],
            vec![logical(&["eDP-1", "DP-1"], -20, 10, 1.333333373, 0, true)],
            1,
        ));
        let rects = layout.rects();
        assert_eq!(rects.len(), 2);
        for name in ["DP-1", "eDP-1"] {
            let rect = rects[name];
            assert_eq!(
                (rect.x, rect.y, rect.width, rect.height),
                (-20, 10, 1920, 1200)
            );
        }
        let displays = layout.displays();
        assert_eq!(
            displays
                .iter()
                .filter(|display| display.main_display)
                .count(),
            1
        );
        assert_eq!(displays[0].display_name, "DP-1");
        assert!(
            displays
                .iter()
                .all(|display| display.origin_x == 0. && display.origin_y == 0.)
        );
    }

    #[test]
    #[ignore = "requires a running GNOME Wayland user session"]
    fn live_get_current_state_has_matching_physical_and_logical_outputs() {
        let layout = Layout::query().expect("querying live GNOME GetCurrentState");
        let displays = layout.displays();
        let rects = layout.rects();
        println!("GNOME displays: {displays:#?}");
        println!("GNOME rectangles: {rects:#?}");
        assert!(!displays.is_empty(), "GNOME reported no active displays");
        assert_eq!(
            displays.len(),
            layout.outputs.values().filter(|o| o.id.is_some()).count()
        );
        assert_eq!(
            displays
                .iter()
                .filter(|display| display.main_display)
                .count(),
            1
        );
        for display in &displays {
            let name = display.display_name.as_str();
            let rect = rects
                .get(name)
                .expect("logical rectangle for display connector");
            let output = &layout.outputs[name];
            let resolution = display
                .current_resolution
                .as_ref()
                .expect("physical resolution");
            let scale = if layout.logical_layout {
                output.scale
            } else {
                1.
            };
            println!(
                "GNOME {name}: coordinate scale={scale}, transform={}",
                output.transform
            );
            assert_eq!(resolution.scale, 1.);
            assert_eq!(
                rect.width,
                (f64::from(resolution.width) / scale).round() as i32
            );
            assert_eq!(
                rect.height,
                (f64::from(resolution.height) / scale).round() as i32
            );
            assert!(rect.width > 0 && rect.height > 0);
        }
    }

    #[test]
    fn invalid_state_reports_specific_parse_context() {
        let error = Layout::parse(br#"{"data": []}"#).err().unwrap();
        assert!(format!("{error:#}").contains("parsing GNOME GetCurrentState JSON tuples"));
        let value = state(vec![], vec![], 3);
        let error = Layout::parse(&serde_json::to_vec(&value).unwrap())
            .err()
            .unwrap();
        assert!(error.to_string().contains("unsupported layout-mode 3"));
    }
}

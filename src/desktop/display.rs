//! Linux monitor detection and layout synchronization.
//!
//! Public entry points dispatch through the session's [`super::backend`] chain.
//! This file holds the KScreen / XRandR / DRM implementations.

use std::collections::HashMap;
use std::fs;
use std::path::Path;
use std::process::Command;

use anyhow::{Context, Result};
use tracing::info;

use crate::proto::ps_rpc::pico_connect::{DisplayInfo, DisplayType, Resolution};

/// Exact logical geometry of a physical monitor in the Wayland compositor coordinate space
/// (matching KDE `kscreen-doctor -j` `pos` and `size / scale`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogicalMonitorRect {
    pub x: i32,
    pub y: i32,
    pub width: i32,
    pub height: i32,
}

/// Compositor output of each virtual display (`display_name` -> output name and its last known
/// rect), recorded when the display is created: the output that appeared in the layout (KDE:
/// `Virtual-virtual-xdp-kde-…`, `…-1` for the next one). Its size is the stream's, which can
/// differ from the requested one (aligned to the codec block).
type VirtualOutputs = HashMap<String, (String, LogicalMonitorRect)>;

fn virtual_outputs() -> &'static std::sync::Mutex<VirtualOutputs> {
    static MAP: std::sync::OnceLock<std::sync::Mutex<VirtualOutputs>> = std::sync::OnceLock::new();
    MAP.get_or_init(Default::default)
}

pub fn register_virtual_output(display_name: &str, output: Option<(String, LogicalMonitorRect)>) {
    let mut map = virtual_outputs().lock().unwrap();
    match output {
        Some(output) => map.insert(display_name.to_string(), output),
        None => map.remove(display_name),
    };
}

/// Follow the recorded virtual outputs to where the compositor has them now.
fn update_virtual_output_rects(current: &HashMap<String, LogicalMonitorRect>) {
    for (output, rect) in virtual_outputs().lock().unwrap().values_mut() {
        if let Some(now) = current.get(output) {
            *rect = *now;
        }
    }
}

/// Give every display a rect in `rects` (keyed by output name), so callers can look displays up
/// by `display_name`. Our virtual displays are named `PICO Virtual (PW#n)`, but the compositor
/// names their output itself: a display takes the output recorded for it at creation
/// ([`register_virtual_output`]), else the unclaimed output of its size nearest to its reported
/// origin. Displays the compositor does not list at all fall back to their own origin and
/// resolution.
pub fn fill_missing_display_rects(
    rects: &mut HashMap<String, LogicalMonitorRect>,
    displays: &[DisplayInfo],
) {
    let named: std::collections::HashSet<&str> =
        displays.iter().map(|d| d.display_name.as_str()).collect();
    let mut unclaimed: Vec<LogicalMonitorRect> = rects
        .iter()
        .filter(|(name, _)| !named.contains(name.as_str()))
        .map(|(_, r)| *r)
        .collect();
    let recorded = virtual_outputs().lock().unwrap().clone();
    for d in displays {
        if rects.contains_key(&d.display_name) {
            continue;
        }
        // A missing Mutter connector has gone away. Never let its old ID
        // claim the rect of a newly plugged-in (possibly unshared) monitor.
        if super::backend::Gnome::owns_monitor(&d.display_id) {
            continue;
        }
        if let Some(&(_, rect)) = recorded.get(&d.display_name) {
            unclaimed.retain(|r| *r != rect);
            rects.insert(d.display_name.clone(), rect);
            continue;
        }
        let Some(res) = d
            .current_resolution
            .as_ref()
            .filter(|r| r.width.is_finite() && r.height.is_finite())
        else {
            continue;
        };
        let own = LogicalMonitorRect {
            x: d.origin_x.round() as i32,
            y: d.origin_y.round() as i32,
            width: (res.width.round() as i32).max(1),
            height: (res.height.round() as i32).max(1),
        };
        let distance =
            |r: &LogicalMonitorRect| (r.x - own.x).unsigned_abs() + (r.y - own.y).unsigned_abs();
        let claimed = unclaimed
            .iter()
            .enumerate()
            .filter(|(_, r)| r.width == own.width && r.height == own.height)
            .min_by_key(|(_, r)| distance(r))
            .map(|(i, _)| i)
            // A scaled output reports another logical size; one left over is still ours.
            .or((unclaimed.len() == 1).then_some(0));
        let rect = match claimed {
            Some(i) => unclaimed.swap_remove(i),
            None => own,
        };
        rects.insert(d.display_name.clone(), rect);
    }
}

/// Query KDE Plasma 6 logical monitor rectangles keyed by output `name` (e.g. `"HDMI-A-1"`, `"DP-4"`).
/// Used to match `xdg-desktop-portal-kde` stream positions and to crop individual monitors
/// out of a combined workspace ScreenCast stream.
/// KWin's transform of output `name` in the names `panel_position` takes (`Normal`, `90`,
/// `180`, `270`), from `kscreen-doctor -j` `rotation` (1 none, 2 left, 4 inverted, 8 right).
pub fn kscreen_output_transform(name: &str) -> Option<String> {
    let output = Command::new("kscreen-doctor").arg("-j").output().ok()?;
    let root: serde_json::Value = serde_json::from_slice(&output.stdout).ok()?;
    let o = root
        .get("outputs")?
        .as_array()?
        .iter()
        .find(|o| o.get("name").and_then(|v| v.as_str()) == Some(name))?;
    kscreen_rotation_transform(o.get("rotation")?.as_u64()?).map(str::to_string)
}

fn kscreen_rotation_transform(rotation: u64) -> Option<&'static str> {
    Some(match rotation {
        1 => "Normal",
        2 => "90",
        4 => "180",
        8 => "270",
        _ => return None,
    })
}

pub fn detect_kscreen_logical_rects() -> HashMap<String, LogicalMonitorRect> {
    let mut rects = HashMap::new();
    let mut virtual_rects = HashMap::new();
    for o in kscreen_outputs() {
        if o.enabled {
            rects.insert(o.name, o.rect);
        } else if o.name.starts_with("Virtual-") {
            virtual_rects.insert(o.name, o.rect);
        }
    }
    update_virtual_output_rects(&virtual_rects);
    rects
}

/// The ScreenCast portal's virtual monitors in the layout, by output name. KScreen lists them
/// as connected but disabled, so [`detect_kscreen_logical_rects`] leaves them out. Empty on
/// other backends.
pub fn detect_virtual_output_rects() -> HashMap<String, LogicalMonitorRect> {
    if super::backend::primary().name() != "kscreen" {
        return HashMap::new();
    }
    kscreen_outputs()
        .into_iter()
        .filter(|o| o.name.starts_with("Virtual-"))
        .map(|o| (o.name, o.rect))
        .collect()
}

/// Gap between virtual outputs and the rest, so none touches another output.
const VIRTUAL_OUTPUT_GAP: i32 = 64;

/// Record `output` as `register_as`'s compositor output and lay out every virtual display's
/// output in a row right of the other outputs, a gap between each. A barrier on a screen edge
/// that touches another screen is refused by xdg-desktop-portal-kde, and the cursor would cross
/// into the neighbour along the desktop layout, which does not match how the screens float in
/// the headset. Apart, each virtual display gets barriers on all four edges: the cursor only
/// gets there through the headset. All of them each time: when an output appears, KWin puts
/// the others back where its config store last had them for this set of outputs. Returns the
/// output's rect (`None`: not on KDE, or the output is unknown).
pub fn isolate_virtual_output(output: &str, register_as: &str) -> Option<LogicalMonitorRect> {
    if super::backend::primary().name() != "kscreen" {
        return None;
    }
    let current = kscreen_outputs()
        .into_iter()
        .find(|o| o.name == output)?
        .rect;
    register_virtual_output(register_as, Some((output.to_string(), current)));
    arrange_virtual_outputs();
    virtual_outputs()
        .lock()
        .unwrap()
        .get(register_as)
        .map(|(_, r)| *r)
}

/// Lay the registered virtual outputs out again (see [`isolate_virtual_output`]), e.g. after
/// KWin resized one to its stream's size. Only moves outputs that are out of place.
pub fn arrange_virtual_outputs() {
    if super::backend::primary().name() != "kscreen" || virtual_outputs().lock().unwrap().is_empty()
    {
        return;
    }
    let outputs = kscreen_outputs();
    let mut registry = virtual_outputs().lock().unwrap();
    let ours: std::collections::HashSet<String> =
        registry.values().map(|(name, _)| name.clone()).collect();
    let mut x = outputs
        .iter()
        .filter(|o| !ours.contains(&o.name))
        .map(|o| o.rect.x + o.rect.width)
        .max()
        .unwrap_or(0)
        + VIRTUAL_OUTPUT_GAP;
    let mut virt: Vec<&KscreenOutput> = outputs.iter().filter(|o| ours.contains(&o.name)).collect();
    virt.sort_by_key(|o| (o.rect.x, o.rect.y));
    let mut args = Vec::new();
    for o in virt {
        let rect = LogicalMonitorRect { x, y: 0, ..o.rect };
        x += rect.width + VIRTUAL_OUTPUT_GAP;
        if rect != o.rect {
            // By id: output names contain dots, which kscreen-doctor's syntax splits on.
            args.push(format!("output.{}.position.{},{}", o.id, rect.x, rect.y));
        }
        // Recorded before the move: the InputCapture zones change as soon as KWin applies
        // it, and the barriers rebuilt then must already know the new rects.
        for (name, r) in registry.values_mut() {
            if *name == o.name {
                *r = rect;
            }
        }
    }
    drop(registry);
    if !args.is_empty() {
        match Command::new("kscreen-doctor").args(&args).output() {
            Ok(out) if out.status.success() => info!(?args, "laid virtual outputs out apart"),
            res => tracing::warn!(?args, ?res, "could not move virtual outputs"),
        }
    }
}

/// Current rects of the virtual displays' outputs.
pub fn virtual_output_rects() -> Vec<LogicalMonitorRect> {
    virtual_outputs()
        .lock()
        .unwrap()
        .values()
        .map(|(_, rect)| *rect)
        .collect()
}

struct KscreenOutput {
    id: String,
    name: String,
    enabled: bool,
    rect: LogicalMonitorRect,
}

/// Every connected output in KScreen's layout.
fn kscreen_outputs() -> Vec<KscreenOutput> {
    let mut rects = Vec::new();
    let Ok(output) = Command::new("kscreen-doctor").arg("-j").output() else {
        return rects;
    };
    if !output.status.success() {
        return rects;
    }
    let Ok(root) = serde_json::from_slice::<serde_json::Value>(&output.stdout) else {
        return rects;
    };
    let Some(outputs) = root.get("outputs").and_then(|v| v.as_array()) else {
        return rects;
    };
    for o in outputs {
        let connected = o
            .get("connected")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let enabled = o.get("enabled").and_then(|v| v.as_bool()).unwrap_or(false);
        if !connected {
            continue;
        }
        let Some(name) = o.get("name").and_then(|v| v.as_str()) else {
            continue;
        };
        let x = o
            .get("pos")
            .and_then(|p| p.get("x"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            .round() as i32;
        let y = o
            .get("pos")
            .and_then(|p| p.get("y"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            .round() as i32;
        let phys_w = o
            .get("size")
            .and_then(|s| s.get("width"))
            .and_then(|v| v.as_f64())
            .unwrap_or(1920.0);
        let phys_h = o
            .get("size")
            .and_then(|s| s.get("height"))
            .and_then(|v| v.as_f64())
            .unwrap_or(1080.0);
        let scale = o
            .get("scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0)
            .max(0.25);
        rects.push(KscreenOutput {
            id: o.get("id").map(|v| v.to_string()).unwrap_or_default(),
            name: name.to_string(),
            enabled,
            rect: LogicalMonitorRect {
                x,
                y,
                width: (phys_w / scale).round().max(1.0) as i32,
                height: (phys_h / scale).round().max(1.0) as i32,
            },
        });
    }
    rects
}

/// Compositor-native logical coordinates (portal stream matching and input mapping).
pub fn detect_logical_rects() -> HashMap<String, LogicalMonitorRect> {
    super::backend::primary().logical_rects()
}

/// Last layout a [`detect_logical_rects`] query returned, and a counter bumped on every update.
fn layout_cache() -> &'static std::sync::Mutex<HashMap<String, LogicalMonitorRect>> {
    static LAST: std::sync::OnceLock<std::sync::Mutex<HashMap<String, LogicalMonitorRect>>> =
        std::sync::OnceLock::new();
    LAST.get_or_init(|| std::sync::Mutex::new(HashMap::new()))
}
static LAYOUT_GEN: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static LAYOUT_REFRESHING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn store_layout(rects: &HashMap<String, LogicalMonitorRect>) {
    if let Ok(mut g) = layout_cache().lock() {
        *g = rects.clone();
    }
    LAYOUT_GEN.fetch_add(1, std::sync::atomic::Ordering::AcqRel);
}

/// The cached layout and its generation (see [`request_logical_rects_refresh`]).
pub fn cached_logical_rects() -> (u64, HashMap<String, LogicalMonitorRect>) {
    let gen_ = LAYOUT_GEN.load(std::sync::atomic::Ordering::Acquire);
    let rects = layout_cache().lock().map(|g| g.clone()).unwrap_or_default();
    (gen_, rects)
}

/// Query the layout in the background (at most one query at a time); the result lands in the
/// cache and bumps its generation.
pub fn request_logical_rects_refresh() {
    use std::sync::atomic::Ordering;
    if LAYOUT_REFRESHING.swap(true, Ordering::AcqRel) {
        return;
    }
    std::thread::spawn(|| {
        store_layout(&detect_logical_rects());
        LAYOUT_REFRESHING.store(false, Ordering::Release);
    });
}

/// [`detect_logical_rects`] for latency-sensitive callers (the session event loop): give up
/// after `timeout` and return the last known layout. `kscreen-doctor` can block for seconds
/// while a DP hotplug (e.g. the HMD switching modes) is in progress; a query that times out
/// still updates the cache when it finishes.
pub fn detect_logical_rects_bounded(
    timeout: std::time::Duration,
) -> HashMap<String, LogicalMonitorRect> {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let rects = detect_logical_rects();
        store_layout(&rects);
        let _ = tx.send(rects);
    });
    match rx.recv_timeout(timeout) {
        Ok(rects) => rects,
        Err(_) => {
            tracing::warn!(
                ?timeout,
                "logical monitor layout query timed out; using the last known layout"
            );
            cached_logical_rects().1
        }
    }
}

pub fn detect_displays() -> Vec<DisplayInfo> {
    for backend in super::backend::chain() {
        if let Some(displays) = backend.detect_displays()
            && !displays.is_empty()
        {
            return displays;
        }
    }
    vec![default_display()]
}

/// Apply display `origin_x`/`origin_y` coordinates back to the Linux desktop (niri IPC,
/// `kscreen-doctor` on KDE Plasma, `xrandr` on X11 — first backend that can).
pub fn apply_os_display_layout(displays: &[DisplayInfo]) -> Result<String> {
    let physical: Vec<&DisplayInfo> = displays
        .iter()
        .filter(|d| d.display_type != DisplayType::KDisplayTypePicoVirtual as i32 && d.connected)
        .collect();
    if physical.is_empty() {
        return Ok("No physical displays available to apply layout".to_string());
    }
    for backend in super::backend::chain() {
        if let Some(res) = backend.apply_layout(&physical) {
            return res;
        }
    }
    Err(anyhow::anyhow!(
        "Neither kscreen-doctor nor xrandr found; cannot apply OS display layout"
    ))
}

/// KDE Plasma 6: apply logical positions with `kscreen-doctor` (`None` if it is unavailable).
pub(super) fn apply_layout_kscreen(physical: &[&DisplayInfo]) -> Option<Result<String>> {
    // Try KDE Plasma 6 `kscreen-doctor` first
    if let Ok(json_out) = Command::new("kscreen-doctor").arg("-j").output()
        && json_out.status.success()
    {
        // Read current per-output scale factors so physical `origin_x/y` converts cleanly
        // back to KDE's logical coordinate space (normalized so min_x == 0, min_y == 0).
        let mut ref_scale = 1.0_f64;
        if let Ok(root) = serde_json::from_slice::<serde_json::Value>(&json_out.stdout)
            && let Some(outputs) = root.get("outputs").and_then(|v| v.as_array())
        {
            let main_name = physical
                .iter()
                .find(|d| d.main_display)
                .map(|d| d.display_name.as_str());
            for o in outputs {
                if o.get("name").and_then(|v| v.as_str()) == main_name {
                    if let Some(s) = o.get("scale").and_then(|v| v.as_f64()) {
                        ref_scale = s.max(0.25);
                    }
                    break;
                }
            }
        }
        let logical_positions: Vec<(&str, i32, i32)> = physical
            .iter()
            .map(|d| {
                let output_name = d
                    .display_id
                    .strip_prefix("kscreen-")
                    .or_else(|| d.display_id.strip_prefix("x11-"))
                    .unwrap_or(&d.display_name);
                let lx = (d.origin_x as f64 / ref_scale).round() as i32;
                let ly = (d.origin_y as f64 / ref_scale).round() as i32;
                (output_name, lx, ly)
            })
            .collect();
        let min_x = logical_positions
            .iter()
            .map(|(_, x, _)| *x)
            .min()
            .unwrap_or(0);
        let min_y = logical_positions
            .iter()
            .map(|(_, _, y)| *y)
            .min()
            .unwrap_or(0);
        let mut args: Vec<String> = Vec::new();
        for (output_name, lx, ly) in logical_positions {
            args.push(format!(
                "output.{output_name}.position.{},{}",
                lx - min_x,
                ly - min_y
            ));
        }
        let out = match Command::new("kscreen-doctor")
            .args(&args)
            .output()
            .context("running kscreen-doctor")
        {
            Ok(o) => o,
            Err(e) => return Some(Err(e)),
        };
        if out.status.success() {
            info!(args = ?args, "applied display layout via kscreen-doctor");
            return Some(Ok(format!(
                "Synced {} display(s) via kscreen-doctor",
                physical.len()
            )));
        } else {
            let err = String::from_utf8_lossy(&out.stderr);
            return Some(Err(anyhow::anyhow!("kscreen-doctor failed: {err}")));
        }
    }

    None
}

/// X11: apply positions with `xrandr` (`None` if it is unavailable).
pub(super) fn apply_layout_xrandr(physical: &[&DisplayInfo]) -> Option<Result<String>> {
    // Fallback to X11 `xrandr`
    if Command::new("xrandr").arg("--version").output().is_ok() {
        let mut args: Vec<String> = Vec::new();
        for d in physical {
            let output_name = d
                .display_id
                .strip_prefix("x11-")
                .or_else(|| d.display_id.strip_prefix("kscreen-"))
                .unwrap_or(&d.display_name);
            args.push("--output".to_string());
            args.push(output_name.to_string());
            args.push("--pos".to_string());
            args.push(format!(
                "{}x{}",
                d.origin_x.round() as i32,
                d.origin_y.round() as i32
            ));
        }
        let out = match Command::new("xrandr")
            .args(&args)
            .output()
            .context("running xrandr")
        {
            Ok(o) => o,
            Err(e) => return Some(Err(e)),
        };
        if out.status.success() {
            info!(args = ?args, "applied display layout via xrandr");
            return Some(Ok(format!(
                "Synced {} display(s) via xrandr",
                physical.len()
            )));
        }
        let err = String::from_utf8_lossy(&out.stderr);
        return Some(Err(anyhow::anyhow!("xrandr failed: {err}")));
    }

    None
}

/// Return true if DRM connector `name` has PICO HMD EDID manufacturer ID "PIR" (`0x41 0x32`).
/// A dual-mode DP headset should never be exposed as a desktop monitor to stream back into itself.
fn is_pico_hmd_connector(name: &str) -> bool {
    let suffix = format!("-{name}");
    let Ok(entries) = std::fs::read_dir("/sys/class/drm") else {
        return false;
    };
    for ent in entries.flatten() {
        let fname = ent.file_name();
        let Some(s) = fname.to_str() else { continue };
        if !s.starts_with("card") || !s.ends_with(&suffix) {
            continue;
        }
        if let Ok(edid) = std::fs::read(ent.path().join("edid"))
            && edid.len() >= 10
            && edid[8] == 0x41
            && edid[9] == 0x32
        {
            return true;
        }
    }
    false
}

/// True if a PICO (`PIR` EDID) DRM connector is physically connected but not driven
/// (sysfs `enabled == disabled`), i.e. KWin keeps it off and the HMD's DP desktop cannot come up.
pub fn pico_hmd_connector_needs_enable() -> bool {
    let Ok(entries) = std::fs::read_dir("/sys/class/drm") else {
        return false;
    };
    for ent in entries.flatten() {
        let path = ent.path();
        let read = |f: &str| std::fs::read_to_string(path.join(f)).unwrap_or_default();
        if read("status").trim() != "connected" || read("enabled").trim() != "disabled" {
            continue;
        }
        if let Ok(edid) = std::fs::read(path.join("edid"))
            && edid.len() >= 10
            && edid[8] == 0x41
            && edid[9] == 0x32
        {
            return true;
        }
    }
    false
}

/// Enable or disable every connected KDE output whose DRM connector carries the PICO `PIR` EDID.
///
/// Disabling hands the DP input over to the SteamVR driver: the patched KWin only offers a
/// dual-mode HMD connector through `wp_drm_lease_v1` while it is disabled, and the HMD only
/// accepts a DP-VR session once the driver drives it with the 5176x2804 DP-VR timing (the
/// official service does the same via `ApplyLocalDpModeToDirectMode`). Enabling returns the
/// connector to DP desktop mode. `cancel` is checked right before switching (the JSON query can
/// take a while), and nothing changes if it returns true. Returns the output names that changed.
pub fn set_pico_hmd_outputs_enabled(
    enable: bool,
    cancel: impl Fn() -> bool,
) -> Result<Vec<String>> {
    let out = Command::new("kscreen-doctor")
        .arg("-j")
        .output()
        .context("running kscreen-doctor -j")?;
    if !out.status.success() {
        return Err(anyhow::anyhow!(
            "kscreen-doctor -j failed: {}",
            String::from_utf8_lossy(&out.stderr)
        ));
    }
    let root: serde_json::Value =
        serde_json::from_slice(&out.stdout).context("parsing kscreen-doctor -j")?;
    let mut changed = Vec::new();
    let mut args = Vec::new();
    for o in root
        .get("outputs")
        .and_then(|v| v.as_array())
        .map(|a| a.as_slice())
        .unwrap_or_default()
    {
        let Some(name) = o.get("name").and_then(|v| v.as_str()) else {
            continue;
        };
        let connected = o
            .get("connected")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let enabled = o.get("enabled").and_then(|v| v.as_bool()).unwrap_or(false);
        if !connected || enabled == enable || !is_pico_hmd_connector(name) {
            continue;
        }
        let action = if enable { "enable" } else { "disable" };
        args.push(format!("output.{name}.{action}"));
        changed.push(name.to_string());
    }
    if args.is_empty() || cancel() {
        return Ok(Vec::new());
    }
    let res = Command::new("kscreen-doctor")
        .args(&args)
        .output()
        .context("running kscreen-doctor")?;
    if !res.status.success() {
        return Err(anyhow::anyhow!(
            "kscreen-doctor {args:?} failed: {}",
            String::from_utf8_lossy(&res.stderr)
        ));
    }
    info!(args = ?args, "switched PICO HMD DP output(s) via kscreen-doctor");
    Ok(changed)
}

pub(super) fn detect_via_kscreen() -> Option<Vec<DisplayInfo>> {
    let output = Command::new("kscreen-doctor").arg("-j").output().ok()?;
    if !output.status.success() {
        return None;
    }
    let root: serde_json::Value = serde_json::from_slice(&output.stdout).ok()?;
    let outputs = root.get("outputs")?.as_array()?;

    let mut out = Vec::new();
    let mut output_scales: Vec<f64> = Vec::new();
    let mut has_primary = false;
    for (idx, o) in outputs.iter().enumerate() {
        let connected = o
            .get("connected")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let enabled = o.get("enabled").and_then(|v| v.as_bool()).unwrap_or(false);
        if !connected || !enabled {
            continue;
        }
        let numeric_id = o
            .get("id")
            .and_then(|v| v.as_u64())
            .unwrap_or((idx + 1) as u64);
        let name = o.get("name").and_then(|v| v.as_str())?.to_string();
        if is_pico_hmd_connector(&name) {
            continue;
        }
        let pos_x = o
            .get("pos")
            .and_then(|p| p.get("x"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0) as f32;
        let pos_y = o
            .get("pos")
            .and_then(|p| p.get("y"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0) as f32;
        let width = o
            .get("size")
            .and_then(|s| s.get("width"))
            .and_then(|v| v.as_f64())
            .unwrap_or(1920.0) as f32;
        let height = o
            .get("size")
            .and_then(|s| s.get("height"))
            .and_then(|v| v.as_f64())
            .unwrap_or(1080.0) as f32;
        let scale = o
            .get("scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0)
            .max(0.25);
        let priority = o.get("priority").and_then(|v| v.as_i64()).unwrap_or(99);
        let cur_mode_id = o
            .get("currentModeId")
            .and_then(|v| v.as_str())
            .unwrap_or("");

        let mut refresh_hz = 60.0f64;
        if let Some(modes) = o.get("modes").and_then(|m| m.as_array()) {
            for m in modes {
                if m.get("id").and_then(|v| v.as_str()) == Some(cur_mode_id) {
                    if let Some(rr) = m.get("refreshRate").and_then(|v| v.as_f64()) {
                        refresh_hz = rr;
                    }
                    break;
                }
            }
        }

        let is_primary = priority == 1 && !has_primary;
        if is_primary {
            has_primary = true;
        }

        output_scales.push(scale);
        out.push(DisplayInfo {
            // Official PICO Connect requires numeric string IDs (e.g. "1", "2") because HMD
            // parses `display_id` as an integer (`cursor_screen_object_id: uint64`).
            display_id: numeric_id.to_string(),
            display_type: DisplayType::KDisplayTypePhysical as i32,
            display_name: name,
            refresh_rate_khz: (refresh_hz * 1000.0).round() as i32,
            main_display: is_primary,
            connected: true,
            capturable: Some(true),
            origin_x: pos_x,
            origin_y: pos_y,
            current_resolution: Some(Resolution {
                width,
                height,
                // PICO headset multiplies `width/height * scale` to compute `capture_resolution`
                // and display footprint! Since `width/height` are already physical pixels
                // (matching Windows `DEVMODE`), advertise `scale = 1.0` so 4K is not doubled to 8K.
                scale: 1.0,
            }),
            resolution_list: standard_resolutions(width, height),
            rotation_clockwise_degree: 0,
        });
    }
    if !has_primary && let Some(first) = out.first_mut() {
        first.main_display = true;
    }

    // KDE `kscreen-doctor -j` reports `pos` in LOGICAL pixels (divided by `scale`) while `size`
    // is in PHYSICAL pixels. Official PICO Connect (Windows `DEVMODE.dmPosition`) expects
    // non-overlapping PHYSICAL pixel coordinates anchored with `main_display` at `(0, 0)`.
    if let Some((main_idx, main)) = out.iter().enumerate().find(|(_, d)| d.main_display) {
        let ref_x = main.origin_x as f64;
        let ref_y = main.origin_y as f64;
        let ref_scale = output_scales.get(main_idx).copied().unwrap_or(1.0);
        for d in &mut out {
            d.origin_x = (((d.origin_x as f64) - ref_x) * ref_scale).round() as f32;
            d.origin_y = (((d.origin_y as f64) - ref_y) * ref_scale).round() as f32;
        }
    }

    // Order left-to-right (ascending origin_x, then origin_y) and assign sequential numeric IDs
    out.sort_by(|a, b| {
        a.origin_x
            .total_cmp(&b.origin_x)
            .then_with(|| a.origin_y.total_cmp(&b.origin_y))
    });
    for (idx, d) in out.iter_mut().enumerate() {
        d.display_id = (idx + 1).to_string();
    }

    Some(out)
}

fn default_display() -> DisplayInfo {
    DisplayInfo {
        display_id: "1".to_string(),
        display_type: DisplayType::KDisplayTypePhysical as i32,
        display_name: "Linux Primary Display".to_string(),
        refresh_rate_khz: 60_000,
        main_display: true,
        connected: true,
        capturable: Some(true),
        origin_x: 0.0,
        origin_y: 0.0,
        current_resolution: Some(Resolution {
            width: 1920.0,
            height: 1080.0,
            scale: 1.0,
        }),
        resolution_list: standard_resolutions(1920.0, 1080.0),
        rotation_clockwise_degree: 0,
    }
}

pub(super) fn standard_resolutions(cur_w: f32, cur_h: f32) -> Vec<Resolution> {
    let mut res = vec![
        Resolution {
            width: cur_w,
            height: cur_h,
            scale: 1.0,
        },
        Resolution {
            width: 2560.0,
            height: 1440.0,
            scale: 1.0,
        },
        Resolution {
            width: 1920.0,
            height: 1080.0,
            scale: 1.0,
        },
        Resolution {
            width: 1280.0,
            height: 720.0,
            scale: 1.0,
        },
    ];
    res.dedup_by(|a, b| (a.width - b.width).abs() < 1.0 && (a.height - b.height).abs() < 1.0);
    res
}

pub(super) fn detect_via_drm() -> Option<Vec<DisplayInfo>> {
    let drm = Path::new("/sys/class/drm");
    let entries = fs::read_dir(drm).ok()?;
    let mut out = Vec::new();
    let mut origin_x = 0.0f32;

    let mut connectors: Vec<_> = entries
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().to_string();
            if name.starts_with("card") && name.contains('-') {
                Some((name, e.path()))
            } else {
                None
            }
        })
        .collect();
    connectors.sort_by(|a, b| a.0.cmp(&b.0));

    for (name, path) in connectors {
        let status = fs::read_to_string(path.join("status")).unwrap_or_default();
        if status.trim() != "connected" {
            continue;
        }
        let modes = fs::read_to_string(path.join("modes")).unwrap_or_default();
        let (w, h) = modes
            .lines()
            .next()
            .and_then(|line| {
                let line = line.trim().trim_end_matches('i').trim_end_matches('p');
                let (ws, hs) = line.split_once('x')?;
                Some((ws.parse::<f32>().ok()?, hs.parse::<f32>().ok()?))
            })
            .unwrap_or((1920.0, 1080.0));

        let idx = out.len();
        out.push(DisplayInfo {
            display_id: (idx + 1).to_string(),
            display_type: DisplayType::KDisplayTypePhysical as i32,
            display_name: format!("Monitor {} ({})", idx + 1, name),
            refresh_rate_khz: 60_000,
            main_display: idx == 0,
            connected: true,
            capturable: Some(true),
            origin_x,
            origin_y: 0.0,
            current_resolution: Some(Resolution {
                width: w,
                height: h,
                scale: 1.0,
            }),
            resolution_list: standard_resolutions(w, h),
            rotation_clockwise_degree: 0,
        });
        origin_x += w;
    }

    Some(out)
}

pub(super) fn detect_via_xrandr() -> Option<Vec<DisplayInfo>> {
    let output = Command::new("xrandr").arg("--current").output().ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&output.stdout);
    let mut out = Vec::new();
    for line in text.lines() {
        if line.contains(" connected") {
            let name = line.split_whitespace().next()?.to_string();
            let main_display = line.contains(" primary ");
            let (mut w, mut h, mut x, mut y) = (1920.0f32, 1080.0f32, 0.0f32, 0.0f32);
            for tok in line.split_whitespace() {
                if let Some((dim, off)) = tok.split_once('+')
                    && let (Some((ws, hs)), Some((xs, ys))) =
                        (dim.split_once('x'), off.split_once('+'))
                    && let (Ok(wv), Ok(hv), Ok(xv), Ok(yv)) = (
                        ws.parse::<f32>(),
                        hs.parse::<f32>(),
                        xs.parse::<f32>(),
                        ys.parse::<f32>(),
                    )
                {
                    w = wv;
                    h = hv;
                    x = xv;
                    y = yv;
                    break;
                }
            }
            let idx = out.len();
            out.push(DisplayInfo {
                display_id: (idx + 1).to_string(),
                display_type: DisplayType::KDisplayTypePhysical as i32,
                display_name: name,
                refresh_rate_khz: 60_000,
                main_display: main_display || out.is_empty(),
                connected: true,
                capturable: Some(true),
                origin_x: x,
                origin_y: y,
                current_resolution: Some(Resolution {
                    width: w,
                    height: h,
                    scale: 1.0,
                }),
                resolution_list: standard_resolutions(w, h),
                rotation_clockwise_degree: 0,
            });
        }
    }
    out.sort_by(|a, b| {
        a.origin_x
            .total_cmp(&b.origin_x)
            .then_with(|| a.origin_y.total_cmp(&b.origin_y))
    });
    for (idx, d) in out.iter_mut().enumerate() {
        d.display_id = (idx + 1).to_string();
    }
    Some(out)
}

#[cfg(test)]
mod rect_tests {
    use super::*;

    fn display(id: &str, name: &str, x: f32, y: f32, w: f32, h: f32) -> DisplayInfo {
        DisplayInfo {
            display_id: id.into(),
            display_name: name.into(),
            origin_x: x,
            origin_y: y,
            current_resolution: Some(Resolution {
                width: w,
                height: h,
                scale: 1.0,
            }),
            ..Default::default()
        }
    }

    fn rect(x: i32, y: i32, width: i32, height: i32) -> LogicalMonitorRect {
        LogicalMonitorRect {
            x,
            y,
            width,
            height,
        }
    }

    #[test]
    fn virtual_display_takes_the_compositor_output_of_its_size() {
        // KDE: the portal's virtual monitor is `Virtual-…`, placed right of the 4K@2x monitor.
        let mut rects = HashMap::from([
            ("HDMI-A-1".to_string(), rect(0, 0, 1920, 1080)),
            (
                "Virtual-virtual-xdp-kde-org.kde.konsole".to_string(),
                rect(1920, 0, 3840, 2160),
            ),
        ]);
        let displays = [
            display("1", "HDMI-A-1", 0., 0., 3840., 2160.),
            // The portal reported no position: `create_virtual_display` guessed (1920, 0) - off.
            display("1002", "PICO Virtual (PW#146)", 0., 0., 3840., 2160.),
        ];
        fill_missing_display_rects(&mut rects, &displays);
        assert_eq!(rects["PICO Virtual (PW#146)"], rect(1920, 0, 3840, 2160));
        assert_eq!(rects["HDMI-A-1"], rect(0, 0, 1920, 1080));
    }

    #[test]
    fn virtual_displays_take_the_outputs_recorded_at_creation() {
        // Live KDE layout with two virtual displays: sizes differ from what the portal reported
        // (aligned to 2176 / 1088 rows) and the portal gave no position.
        // KScreen lists the virtual outputs as disabled: only the real monitor is in `rects`.
        let mut rects = HashMap::from([("HDMI-A-1".to_string(), rect(0, 0, 1920, 1080))]);
        register_virtual_output(
            "PICO Virtual (PW#120)",
            Some(("Virtual-a".into(), rect(1920, 0, 3840, 2176))),
        );
        register_virtual_output(
            "PICO Virtual (PW#145)",
            Some(("Virtual-a-1".into(), rect(5760, 0, 100, 100))),
        );
        // A later layout query sees where KWin has the outputs now.
        update_virtual_output_rects(&HashMap::from([(
            "Virtual-a-1".to_string(),
            rect(5760, 0, 1920, 1088),
        )]));
        let displays = [
            display("1", "HDMI-A-1", 0., 0., 3840., 2160.),
            display("1001", "PICO Virtual (PW#120)", 1920., 0., 3840., 2160.),
            display("1002", "PICO Virtual (PW#145)", 1920., 0., 1920., 1080.),
        ];
        fill_missing_display_rects(&mut rects, &displays);
        register_virtual_output("PICO Virtual (PW#120)", None);
        register_virtual_output("PICO Virtual (PW#145)", None);
        assert_eq!(rects["PICO Virtual (PW#120)"], rect(1920, 0, 3840, 2176));
        assert_eq!(rects["PICO Virtual (PW#145)"], rect(5760, 0, 1920, 1088));
    }

    #[test]
    fn a_lone_scaled_virtual_output_is_still_claimed() {
        let mut rects = HashMap::from([
            ("DP-1".to_string(), rect(0, 0, 2560, 1440)),
            ("Virtual-x".to_string(), rect(2560, 0, 1920, 1080)),
        ]);
        let displays = [
            display("1", "DP-1", 0., 0., 2560., 1440.),
            display("1001", "PICO Virtual (PW#9)", 1920., 0., 3840., 2160.),
        ];
        fill_missing_display_rects(&mut rects, &displays);
        assert_eq!(rects["PICO Virtual (PW#9)"], rect(2560, 0, 1920, 1080));
    }

    #[test]
    fn unknown_display_falls_back_to_its_own_geometry() {
        let mut rects = HashMap::from([("DP-1".to_string(), rect(0, 0, 2560, 1440))]);
        let displays = [
            display("1", "DP-1", 0., 0., 2560., 1440.),
            display("1001", "PICO Virtual (PW#9)", 2560., 0., 1920., 1080.),
        ];
        fill_missing_display_rects(&mut rects, &displays);
        assert_eq!(rects["PICO Virtual (PW#9)"], rect(2560, 0, 1920, 1080));
    }
}

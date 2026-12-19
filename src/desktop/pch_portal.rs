//! True Wayland / KDE Plasma 6 Seamless Edge-Crossing Mouse & Keyboard Sharing (PCH)
//! using `org.freedesktop.portal.InputCapture` (v2) + `reis` (pure-Rust `libei` / EIS).
//!
//! When enabled:
//! 1. Places an invisible 1-pixel Pointer Barrier along the chosen outer edge of the Linux desktop
//!    (Right / Left / Top / Bottom edge across all KDE monitors).
//! 2. When the user physically slides their mouse across that monitor edge, KDE KWin traps the
//!    desktop cursor, emits `Activated`, and streams real relative mouse deltas, clicks, scroll,
//!    and full Linux evdev keyboard keys over the EIS Unix socket.
//! 3. This module immediately activates PCH on the PICO headset (`PCHActiveEvent` + `PCHRequestEvent`)
//!    and forwards every mouse/keyboard event as `InputDeviceEvent` directly into the headset!
//! 4. Moving the HMD cursor back onto any PC desktop window OR pressing `Ctrl + Alt + Esc`
//!    releases the InputCapture portal and smoothly returns the cursor to the KDE desktop!

use std::collections::{HashMap, HashSet};
use std::num::NonZeroU32;
use std::os::unix::net::UnixStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use ashpd::desktop::input_capture::{
    Barrier, BarrierPosition, Capabilities, ConnectToEISOptions, CreateSession2Options,
    CreateSessionOptions, EnableOptions, GetZonesOptions, InputCapture, ReleaseOptions,
    SetPointerBarriersOptions, StartOptions, Zones,
};
use futures_util::StreamExt;
use reis::ei;
use reis::event::{DeviceCapability, EiEvent};
use tokio::sync::{broadcast, watch};
use tracing::{debug, info, warn};

use crate::desktop::display::{
    LogicalMonitorRect, arrange_virtual_outputs, detect_logical_rects, fill_missing_display_rects,
    virtual_output_rects,
};
use crate::proto::ps_rpc::Vector;
use crate::proto::ps_rpc::pico_connect::{
    DisplayInfo, DisplayType, InputDeviceEvent, InputDeviceType,
};
use crate::runtime::{RuntimeState, TrackingControlCmd, push_runtime_log};

/// Which outer edge of the Linux desktop transitions the mouse into the PICO headset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PchEdge {
    All,
    Right,
    Left,
    Top,
    Bottom,
}

impl PchEdge {
    pub fn label_en(self) -> &'static str {
        match self {
            PchEdge::All => "All outer desktop edges -> HMD",
            PchEdge::Right => "Right desktop edge -> HMD",
            PchEdge::Left => "Left desktop edge -> HMD",
            PchEdge::Top => "Top desktop edge -> HMD",
            PchEdge::Bottom => "Bottom desktop edge -> HMD",
        }
    }

    pub fn label_zh(self) -> &'static str {
        match self {
            PchEdge::All => "桌面全部外边缘 → 进入头显",
            PchEdge::Right => "桌面最右边缘 → 进入头显",
            PchEdge::Left => "桌面最左边缘 → 进入头显",
            PchEdge::Top => "桌面最上边缘 → 进入头显",
            PchEdge::Bottom => "桌面最下边缘 → 进入头显",
        }
    }
}

/// Handle to stop or force-release an active Wayland InputCapture edge barrier session.
pub struct PchPortalHandle {
    stop_tx: watch::Sender<bool>,
    release_tx: tokio::sync::mpsc::Sender<()>,
    alive: Arc<AtomicBool>,
}

impl PchPortalHandle {
    pub fn stop(&self) {
        let _ = self.stop_tx.send(true);
    }

    pub fn release_cursor(&self) {
        let _ = self.release_tx.try_send(());
    }

    pub fn is_alive(&self) -> bool {
        self.alive.load(Ordering::Acquire)
    }
}

impl Drop for PchPortalHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

struct AliveGuard(Arc<AtomicBool>);
impl Drop for AliveGuard {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

/// Start the native Wayland `org.freedesktop.portal.InputCapture` + `reis` EIS barrier loop.
pub fn spawn_wayland_pch_barrier(
    edge: PchEdge,
    cmd_tx: broadcast::Sender<TrackingControlCmd>,
    pch_input_tx: broadcast::Sender<InputDeviceEvent>,
    status: Arc<RwLock<RuntimeState>>,
) -> PchPortalHandle {
    let (stop_tx, stop_rx) = watch::channel(false);
    let (release_tx, release_rx) = tokio::sync::mpsc::channel::<()>(8);
    let alive = Arc::new(AtomicBool::new(true));
    let alive_thread = Arc::clone(&alive);

    // Run on a dedicated current-thread runtime + LocalSet because `reis::EiConvertEventStream` is `!Send`.
    let spawn_res = std::thread::Builder::new()
        .name("pico-pch-portal".into())
        .spawn(move || {
            let _guard = AliveGuard(alive_thread);
            let Ok(rt) = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
            else {
                set_portal_status(&status, "Failed to initialize InputCapture runtime");
                return;
            };
            let local = tokio::task::LocalSet::new();
            local.block_on(&rt, async move {
                set_portal_status(
                    &status,
                    "Requesting Wayland InputCapture portal permission...",
                );
                if let Err(e) = run_input_capture_loop(
                    edge,
                    cmd_tx,
                    pch_input_tx,
                    Arc::clone(&status),
                    stop_rx,
                    release_rx,
                )
                .await
                {
                    warn!("Wayland InputCapture PCH stopped: {e:#}");
                    set_portal_status(&status, format!("Inactive: {e}"));
                    push_runtime_log(
                        &Some(Arc::clone(&status)),
                        format!("PCH edge input capture ended: {e}"),
                    );
                } else {
                    set_portal_status(&status, "Stopped");
                }
            });
        });

    if spawn_res.is_err() {
        alive.store(false, Ordering::Release);
    }

    PchPortalHandle {
        stop_tx,
        release_tx,
        alive,
    }
}

fn set_portal_status(status: &Arc<RwLock<RuntimeState>>, msg: impl Into<String>) {
    if let Ok(mut guard) = status.write() {
        guard.pch_portal_status = msg.into();
    }
}

/// A zone as (x, y, width, height), the shape of the portal's regions.
type ZoneRect = (i32, i32, u32, u32);

fn build_edge_barriers(
    zones: &Zones,
    edge: PchEdge,
) -> (Vec<Barrier>, HashMap<u32, (PchEdge, LogicalMonitorRect)>) {
    let regions: Vec<ZoneRect> = zones
        .regions()
        .iter()
        .map(|r| (r.x_offset(), r.y_offset(), r.width(), r.height()))
        .collect();
    edge_barriers(&regions, edge, &virtual_output_rects())
}

/// Barriers for `edge` on the zones' outer edges (the portal refuses an edge shared with
/// another zone). Virtual displays (`virtual_rects`) are reached only through the headset, so
/// they get all their free edges whatever `edge` is, and the desktop's outer edges for `edge`
/// are those of the other zones.
fn edge_barriers(
    regions: &[ZoneRect],
    edge: PchEdge,
    virtual_rects: &[LogicalMonitorRect],
) -> (Vec<Barrier>, HashMap<u32, (PchEdge, LogicalMonitorRect)>) {
    let rect_of = |&(x, y, w, h): &ZoneRect| LogicalMonitorRect {
        x,
        y,
        width: w as i32,
        height: h as i32,
    };
    let is_virtual = |r: &ZoneRect| virtual_rects.contains(&rect_of(r));
    let desktop: Vec<LogicalMonitorRect> = match regions
        .iter()
        .filter(|r| !is_virtual(r))
        .map(rect_of)
        .collect::<Vec<_>>()
    {
        d if d.is_empty() => regions.iter().map(rect_of).collect(),
        d => d,
    };
    let min_x = desktop.iter().map(|r| r.x).min().unwrap_or(0);
    let min_y = desktop.iter().map(|r| r.y).min().unwrap_or(0);
    let max_x = desktop.iter().map(|r| r.x + r.width).max().unwrap_or(1920);
    let max_y = desktop.iter().map(|r| r.y + r.height).max().unwrap_or(1080);

    let mut barriers = Vec::new();
    let mut barrier_edges = HashMap::new();
    let mut next_id = 1u32;

    for (i, region) in regions.iter().enumerate() {
        let rect = rect_of(region);
        let (rx0, ry0) = (rect.x, rect.y);
        let (rx1, ry1) = (rx0 + rect.width, ry0 + rect.height);
        let others = || {
            regions
                .iter()
                .enumerate()
                .filter(move |(j, _)| *j != i)
                .map(|(_, o)| rect_of(o))
        };
        let overlaps_y = |o: &LogicalMonitorRect| o.y < ry1 && o.y + o.height > ry0;
        let overlaps_x = |o: &LogicalMonitorRect| o.x < rx1 && o.x + o.width > rx0;
        let free = |side: PchEdge| match side {
            PchEdge::Left => !others().any(|o| o.x + o.width == rx0 && overlaps_y(&o)),
            PchEdge::Right => !others().any(|o| o.x == rx1 && overlaps_y(&o)),
            PchEdge::Top => !others().any(|o| o.y + o.height == ry0 && overlaps_x(&o)),
            PchEdge::Bottom => !others().any(|o| o.y == ry1 && overlaps_x(&o)),
            PchEdge::All => false,
        };
        let wanted = |side: PchEdge| {
            if is_virtual(region) || edge == PchEdge::All {
                return true;
            }
            side == edge
                && match side {
                    PchEdge::Left => rx0 == min_x,
                    PchEdge::Right => rx1 == max_x,
                    PchEdge::Top => ry0 == min_y,
                    PchEdge::Bottom => ry1 == max_y,
                    PchEdge::All => false,
                }
        };
        for side in [PchEdge::Left, PchEdge::Right, PchEdge::Top, PchEdge::Bottom] {
            if !wanted(side) || !free(side) {
                continue;
            }
            let position = match side {
                PchEdge::Left => BarrierPosition::new(rx0, ry0, rx0, ry1 - 1),
                PchEdge::Right => BarrierPosition::new(rx1, ry0, rx1, ry1 - 1),
                PchEdge::Top => BarrierPosition::new(rx0, ry0, rx1 - 1, ry0),
                _ => BarrierPosition::new(rx0, ry1, rx1 - 1, ry1),
            };
            if let Some(id) = NonZeroU32::new(next_id) {
                barriers.push(Barrier::new(id, position));
                barrier_edges.insert(next_id, (side, rect));
                next_id += 1;
            }
        }
    }

    (barriers, barrier_edges)
}

fn is_gnome_wayland(desktop: &str, session_type: &str, has_wayland_display: bool) -> bool {
    let mut names = desktop.split(':').map(str::trim);
    let session_type = session_type.trim();
    (session_type.eq_ignore_ascii_case("wayland")
        || (session_type.is_empty() && has_wayland_display))
        && names.clone().any(|name| name.eq_ignore_ascii_case("gnome"))
        && !names
            .any(|name| name.eq_ignore_ascii_case("kde") || name.eq_ignore_ascii_case("plasma"))
}

#[derive(Debug)]
struct CursorExit {
    display_id: u64,
    x: f32,
    y: f32,
    safe_return: (f64, f64),
}

fn cursor_exit(display_id: u64, rect: LogicalMonitorRect, (cx, cy): (f64, f64)) -> CursorExit {
    let x = f64::from(rect.x);
    let y = f64::from(rect.y);
    let width = f64::from(rect.width.max(1));
    let height = f64::from(rect.height.max(1));
    // Return inside this monitor to avoid immediately re-triggering capture.
    let inset_x = 32.0_f64.min(width * 0.25);
    let inset_y = 32.0_f64.min(height * 0.25);
    CursorExit {
        display_id,
        x: ((cx - x) / width).clamp(0.0, 1.0) as f32,
        y: ((cy - y) / height).clamp(0.0, 1.0) as f32,
        safe_return: (
            cx.clamp(x + inset_x, x + width - inset_x),
            cy.clamp(y + inset_y, y + height - inset_y),
        ),
    }
}

/// Mutter's activation zone and cursor use logical coordinates. DisplayInfo may instead
/// carry physical pixels, so use it for identification, never to resize the zone.
fn gnome_cursor_exit(
    displays: &[DisplayInfo],
    mut logical_rects: HashMap<String, LogicalMonitorRect>,
    cursor: (f64, f64),
    barrier_rect: Option<LogicalMonitorRect>,
) -> Option<CursorExit> {
    let (cx, cy) = cursor;
    if !cx.is_finite() || !cy.is_finite() {
        return None;
    }
    let zone = barrier_rect.filter(|r| r.width > 0 && r.height > 0);
    if zone.is_none() && logical_rects.is_empty() {
        return None;
    }
    // Resolve virtual display aliases. Without a zone only genuine compositor
    // rectangles are usable, not the physical fallback added for missing outputs.
    let layout = zone.is_none().then(|| logical_rects.clone());
    fill_missing_display_rects(&mut logical_rects, displays);
    let nearest = || {
        let mut best = None;
        let mut best_dist = f64::MAX;
        for display in displays {
            let Some(&rect) = logical_rects.get(&display.display_name) else {
                continue;
            };
            if rect.width <= 0 || rect.height <= 0 {
                continue;
            }
            if let Some(layout) = &layout
                && !layout.contains_key(&display.display_name)
                && (display.display_type != DisplayType::KDisplayTypePicoVirtual as i32
                    || !layout.values().any(|r| *r == rect))
            {
                continue;
            }
            let Ok(id) = display.display_id.parse::<u64>() else {
                continue;
            };
            let x = f64::from(rect.x);
            let y = f64::from(rect.y);
            let dx = cx - cx.clamp(x, x + f64::from(rect.width));
            let dy = cy - cy.clamp(y, y + f64::from(rect.height));
            let distance = dx * dx + dy * dy;
            if distance < best_dist {
                best_dist = distance;
                best = Some((id, rect));
            }
        }
        best
    };
    // The pointer can overshoot the barrier and land nearer another display.
    let (id, rect) = if let Some(zone) = zone {
        let id = displays
            .iter()
            .find(|d| logical_rects.get(&d.display_name) == Some(&zone))
            .or_else(|| {
                displays.iter().find(|d| {
                    d.connected && d.origin_x == zone.x as f32 && d.origin_y == zone.y as f32
                })
            })
            .and_then(|d| d.display_id.parse().ok())
            .or_else(|| nearest().map(|(id, _)| id))
            .unwrap_or(1);
        (id, zone)
    } else {
        nearest()?
    };
    Some(cursor_exit(id, rect, cursor))
}

async fn run_input_capture_loop(
    edge: PchEdge,
    cmd_tx: broadcast::Sender<TrackingControlCmd>,
    pch_input_tx: broadcast::Sender<InputDeviceEvent>,
    status: Arc<RwLock<RuntimeState>>,
    mut stop_rx: watch::Receiver<bool>,
    mut release_rx: tokio::sync::mpsc::Receiver<()>,
) -> Result<()> {
    // Use a private session-bus connection. `InputCapture::new()` would use ashpd's process-wide
    // shared connection, and if this thread happened to create it, zbus would run that
    // connection's I/O on this thread's runtime: stopping the barrier would then break the
    // shared connection with "i/o error" for every other portal user (ScreenCast capture).
    let bus = ashpd::zbus::Connection::session()
        .await
        .context("Failed to connect to the D-Bus session bus")?;
    let portal = InputCapture::with_connection(bus)
        .await
        .context("Failed to connect to org.freedesktop.portal.InputCapture")?;

    let caps = Capabilities::KEYBOARD | Capabilities::POINTER;
    let session = match portal
        .create_session2(CreateSession2Options::default())
        .await
    {
        Ok(sess) => {
            portal
                .start(&sess, None, StartOptions::default().set_capabilities(caps))
                .await
                .context("InputCapture Start failed")?
                .response()
                .context("InputCapture permission denied or cancelled")?;
            sess
        }
        Err(ashpd::Error::RequiresVersion(_, _)) => {
            let (sess, _) = portal
                .create_session(None, CreateSessionOptions::default().set_capabilities(caps))
                .await
                .context("InputCapture v1 CreateSession failed")?;
            sess
        }
        Err(e) => return Err(e.into()),
    };

    let zones = portal
        .zones(&session, GetZonesOptions::default())
        .await
        .context("GetZones failed")?
        .response()
        .context("GetZones response")?;
    let (barriers, mut barrier_edges) = build_edge_barriers(&zones, edge);
    if barriers.is_empty() {
        let _ = session.close().await;
        return Err(anyhow::anyhow!(
            "Failed to generate edge pointer barriers from desktop zones"
        ));
    }

    let barrier_resp = portal
        .set_pointer_barriers(
            &session,
            &barriers,
            zones.zone_set(),
            SetPointerBarriersOptions::default(),
        )
        .await
        .context("SetPointerBarriers failed")?
        .response()?;
    if !barrier_resp.failed_barriers().is_empty() {
        warn!(failed = ?barrier_resp.failed_barriers(), "some InputCapture pointer barriers failed");
    }

    // Connect to KWin EIS (Emulated Input Server) socket
    let eis_fd = portal
        .connect_to_eis(&session, ConnectToEISOptions::default())
        .await
        .context("ConnectToEIS failed")?;
    let unix_stream = UnixStream::from(eis_fd);
    unix_stream.set_nonblocking(true)?;
    let ei_ctx = ei::Context::new(unix_stream).context("init reis ei::Context")?;
    let (_ei_conn, mut ei_stream) = ei_ctx
        .handshake_tokio("pico-connect-linux", ei::handshake::ContextType::Receiver)
        .await
        .map_err(|e| anyhow::anyhow!("EIS handshake failed: {e:?}"))?;

    // Arm the edge barrier!
    portal
        .enable(&session, EnableOptions::default())
        .await
        .context("InputCapture Enable failed")?;

    let mut activated_stream = portal.receive_activated().await?;
    let mut deactivated_stream = portal.receive_deactivated().await?;
    let mut disabled_stream = portal.receive_disabled().await?;
    let mut zones_changed_stream = portal.receive_zones_changed().await?;

    let _ = cmd_tx.send(TrackingControlCmd::SetPchEnabled(true));
    set_portal_status(
        &status,
        format!(
            "Armed: {} (move back onto PC window or press Ctrl+Alt+Esc to return)",
            edge.label_en()
        ),
    );
    push_runtime_log(
        &Some(Arc::clone(&status)),
        format!("Wayland InputCapture PCH armed ({})", edge.label_en()),
    );

    let gnome_wayland = is_gnome_wayland(
        &std::env::var("XDG_CURRENT_DESKTOP").unwrap_or_default(),
        &std::env::var("XDG_SESSION_TYPE").unwrap_or_default(),
        std::env::var_os("WAYLAND_DISPLAY").is_some_and(|s| !s.is_empty()),
    ) && !matches!(super::backend::primary().name(), "niri" | "hyprland");
    let mut cmd_rx = cmd_tx.subscribe();
    let mut captured = false;
    let mut activation_id: Option<u32> = None;
    let mut last_release_at: Option<Instant> = None;
    let mut safe_return_pos: Option<(f64, f64)> = None;
    let mut move_acc_x: f32 = 0.0;
    let mut move_acc_y: f32 = 0.0;
    let mut scroll_acc_x: f32 = 0.0;
    let mut scroll_acc_y: f32 = 0.0;
    let mut left_ctrl_down = false;
    let mut right_ctrl_down = false;
    let mut left_alt_down = false;
    let mut right_alt_down = false;
    let mut pressed_keys: HashSet<u32> = HashSet::new();
    let mut pressed_buttons: HashSet<i32> = HashSet::new();

    const REENTRY_COOLDOWN: Duration = Duration::from_millis(350);

    let release_held_inputs = |pch_tx: &broadcast::Sender<InputDeviceEvent>,
                               keys: &mut HashSet<u32>,
                               buttons: &mut HashSet<i32>| {
        for btn in buttons.drain() {
            let _ = pch_tx.send(InputDeviceEvent {
                r#type: InputDeviceType::KInputDeviceMouse as i32,
                keycode: btn,
                down: false,
                relative: None,
                absolute: None,
            });
        }
        for key in keys.drain() {
            let _ = pch_tx.send(InputDeviceEvent {
                r#type: InputDeviceType::KInputDeviceKeyboardUInput as i32,
                keycode: key as i32,
                down: false,
                relative: None,
                absolute: None,
            });
        }
    };

    loop {
        tokio::select! {
            res = stop_rx.changed() => {
                if res.is_err() || *stop_rx.borrow() {
                    break;
                }
            }
            Ok(TrackingControlCmd::ReleasePchCapture { cursor_pos }) = cmd_rx.recv() => {
                if captured {
                    release_held_inputs(&pch_input_tx, &mut pressed_keys, &mut pressed_buttons);
                    left_ctrl_down = false;
                    right_ctrl_down = false;
                    left_alt_down = false;
                    right_alt_down = false;
                    let mut ropts = ReleaseOptions::default();
                    if let Some(aid) = activation_id {
                        ropts = ropts.set_activation_id(aid);
                    }
                    if let Some(pos) = cursor_pos.or(safe_return_pos) {
                        ropts = ropts.set_cursor_position(pos);
                    }
                    let _ = portal.release(&session, ropts).await;
                    captured = false;
                    last_release_at = Some(Instant::now());
                    set_portal_status(&status, format!("Armed: {}", edge.label_en()));
                    info!(?cursor_pos, "HMD returned cursor focus -> released Wayland InputCapture back to Linux desktop");
                }
            }
            Some(()) = release_rx.recv() => {
                if captured {
                    release_held_inputs(&pch_input_tx, &mut pressed_keys, &mut pressed_buttons);
                    left_ctrl_down = false;
                    right_ctrl_down = false;
                    left_alt_down = false;
                    right_alt_down = false;
                    let mut ropts = ReleaseOptions::default();
                    if let Some(aid) = activation_id {
                        ropts = ropts.set_activation_id(aid);
                    }
                    if let Some(pos) = safe_return_pos {
                        ropts = ropts.set_cursor_position(pos);
                    }
                    let _ = portal.release(&session, ropts).await;
                    captured = false;
                    last_release_at = Some(Instant::now());
                    let _ = cmd_tx.send(TrackingControlCmd::SetPchActive { active: false, show_cursor: false });
                    set_portal_status(&status, format!("Armed: {}", edge.label_en()));
                }
            }
            Some(act) = activated_stream.next() => {
                activation_id = act.activation_id();
                // Do not trap the user's cursor on the Linux desktop if no HMD is actively connected,
                // if a KDE/Wayland portal dialog (e.g. virtual display authorization) is open,
                // or during the brief post-release cooldown window (prevents immediate edge bounce-back).
                let (hmd_connected, portal_dialog_active) = status
                    .read()
                    .map(|s| (s.connected_peer.is_some(), s.portal_dialog_active))
                    .unwrap_or((false, false));
                let in_cooldown = last_release_at.is_some_and(|t| t.elapsed() < REENTRY_COOLDOWN);
                if !hmd_connected || portal_dialog_active || in_cooldown {
                    let mut ropts = ReleaseOptions::default();
                    if let Some(aid) = activation_id {
                        ropts = ropts.set_activation_id(aid);
                    }
                    if (in_cooldown || portal_dialog_active)
                        && let Some(pos) = safe_return_pos {
                            ropts = ropts.set_cursor_position(pos);
                        }
                    let _ = portal.release(&session, ropts).await;
                    continue;
                }

                captured = true;
                move_acc_x = 0.0;
                move_acc_y = 0.0;
                scroll_acc_x = 0.0;
                scroll_acc_y = 0.0;
                left_ctrl_down = false;
                right_ctrl_down = false;
                left_alt_down = false;
                right_alt_down = false;
                pressed_keys.clear();
                pressed_buttons.clear();
                let active_barrier = act
                    .barrier_id()
                    .and_then(|ab| match ab {
                        ashpd::desktop::input_capture::ActivatedBarrier::Barrier(id) => {
                            barrier_edges.get(&id.get()).copied()
                        }
                        _ => None,
                    });
                let fallback_edge = if edge == PchEdge::All { PchEdge::Right } else { edge };
                let active_edge = active_barrier.map_or(fallback_edge, |(direction, _)| direction);

                // Map cursor exit position `(cx, cy)` to the exact PICO `display_id` and normalized
                // edge coordinate `(0.0..=1.0)` so `PCHRequestEvent` spawns the HMD cursor right
                // where the mouse left the monitor.
                let mut exit_display_id: u64 = 1;
                let mut exit_x: f32 = match active_edge {
                    PchEdge::Left => 0.0,
                    PchEdge::Right | PchEdge::All => 1.0,
                    _ => 0.5,
                };
                let mut exit_y: f32 = match active_edge {
                    PchEdge::Top => 0.0,
                    PchEdge::Bottom => 1.0,
                    _ => 0.5,
                };
                let barrier_rect = active_barrier.map(|(_, rect)| rect);
                let current_displays = || status.read().map(|s| s.displays.clone()).unwrap_or_default();
                if gnome_wayland {
                    // Don't reuse another activation's monitor if this event lacks geometry.
                    safe_return_pos = None;
                    if let Some((cx, cy)) = act.cursor_position() {
                        let logical_rects = detect_logical_rects();
                        let displays = current_displays();
                        if let Some(mapped) = gnome_cursor_exit(
                            &displays, logical_rects, (f64::from(cx), f64::from(cy)), barrier_rect,
                        ) {
                            exit_display_id = mapped.display_id;
                            exit_x = mapped.x;
                            exit_y = mapped.y;
                            safe_return_pos = Some(mapped.safe_return);
                        } else {
                            warn!(cx, cy, ?barrier_rect, "GNOME exit monitor could not be mapped; using edge center");
                        }
                    } else {
                        warn!(?barrier_rect, "GNOME InputCapture activation has no cursor position; using edge center");
                    }
                } else if let Some((cx, cy)) = act.cursor_position() {
                    let mut logical_rects = detect_logical_rects();
                    let displays = current_displays();
                    // Virtual displays: their compositor output carries another name.
                    fill_missing_display_rects(&mut logical_rects, &displays);
                    let mut best_dist = f64::MAX;
                    let mut matched_rect = None;
                    // The barrier's own display first: displays are kept apart, but the cursor
                    // may stand past the edge, nearer to another one.
                    if let Some(rect) = barrier_rect
                        && let Some(d) = displays
                            .iter()
                            .find(|d| logical_rects.get(&d.display_name) == Some(&rect))
                        && let Ok(id_num) = d.display_id.parse::<u64>()
                    {
                        exit_display_id = id_num;
                        matched_rect = Some(rect);
                    }
                    let by_barrier = matched_rect.is_some();
                    for d in displays.iter().filter(|_| !by_barrier) {
                        if let Some(lr) = logical_rects.get(&d.display_name) {
                            let dx = if (cx as f64) < lr.x as f64 {
                                lr.x as f64 - cx as f64
                            } else if (cx as f64) > (lr.x + lr.width) as f64 {
                                cx as f64 - (lr.x + lr.width) as f64
                            } else {
                                0.0
                            };
                            let dy = if (cy as f64) < lr.y as f64 {
                                lr.y as f64 - cy as f64
                            } else if (cy as f64) > (lr.y + lr.height) as f64 {
                                cy as f64 - (lr.y + lr.height) as f64
                            } else {
                                0.0
                            };
                            let dist = dx * dx + dy * dy;
                            if dist < best_dist {
                                best_dist = dist;
                                if let Ok(id_num) = d.display_id.parse::<u64>() {
                                    exit_display_id = id_num;
                                }
                                matched_rect = Some(*lr);
                            }
                        }
                    }
                    // The portal supplies logical geometry even when the desktop backend
                    // cannot query it (for example on Wayfire).
                    if matched_rect.is_none()
                        && let Some(rect) = barrier_rect
                        && let Some(display) = displays.iter().filter(|display| display.connected).find(|display| {
                            display.origin_x == rect.x as f32 && display.origin_y == rect.y as f32
                        })
                        && let Ok(id) = display.display_id.parse()
                    {
                        exit_display_id = id;
                    }
                    if let Some(rect) = matched_rect.or(barrier_rect) {
                        let mapped = cursor_exit(exit_display_id, rect, (f64::from(cx), f64::from(cy)));
                        exit_x = mapped.x;
                        exit_y = mapped.y;
                        safe_return_pos = Some(mapped.safe_return);
                    }
                }

                let _ = cmd_tx.send(TrackingControlCmd::SetPchRequest {
                    active: true,
                    display_id: exit_display_id,
                    pos_x: exit_x,
                    pos_y: exit_y,
                });
                set_portal_status(&status, "Active: cursor inside PICO HMD (move back onto PC window or press Ctrl+Alt+Esc to return)");
                info!(aid = ?activation_id, edge = ?active_edge, display_id = exit_display_id, exit_x, exit_y, pos = ?act.cursor_position(), "PCH edge barrier triggered -> cursor entered HMD");
            }
            Some(_deact) = deactivated_stream.next() => {
                if captured {
                    release_held_inputs(&pch_input_tx, &mut pressed_keys, &mut pressed_buttons);
                    captured = false;
                    left_ctrl_down = false;
                    right_ctrl_down = false;
                    left_alt_down = false;
                    right_alt_down = false;
                    last_release_at = Some(Instant::now());
                    let _ = cmd_tx.send(TrackingControlCmd::SetPchActive { active: false, show_cursor: false });
                    set_portal_status(&status, format!("Armed: {}", edge.label_en()));
                }
            }
            Some(_dis) = disabled_stream.next() => {
                if captured {
                    release_held_inputs(&pch_input_tx, &mut pressed_keys, &mut pressed_buttons);
                    captured = false;
                    left_ctrl_down = false;
                    right_ctrl_down = false;
                    left_alt_down = false;
                    right_alt_down = false;
                    let _ = cmd_tx.send(TrackingControlCmd::SetPchActive { active: false, show_cursor: false });
                }
                warn!("Wayland InputCapture session was disabled by compositor; attempting to re-enable");
                if let Err(e) = portal.enable(&session, EnableOptions::default()).await {
                    warn!("failed to re-enable InputCapture after Disabled signal: {e}");
                    set_portal_status(&status, format!("Disabled by compositor: {e}"));
                    break;
                }
                set_portal_status(&status, format!("Armed: {}", edge.label_en()));
                info!("re-enabled Wayland InputCapture barriers after Disabled signal");
            }
            Some(_zc) = zones_changed_stream.next() => {
                if captured {
                    release_held_inputs(&pch_input_tx, &mut pressed_keys, &mut pressed_buttons);
                    captured = false;
                    left_ctrl_down = false;
                    right_ctrl_down = false;
                    left_alt_down = false;
                    right_alt_down = false;
                    let _ = cmd_tx.send(TrackingControlCmd::SetPchActive { active: false, show_cursor: false });
                }
                // A virtual output that grew to its stream's size may touch another again; if
                // this moves outputs, the zones change once more and the barriers follow.
                let _ = tokio::task::spawn_blocking(arrange_virtual_outputs).await;
                if let Ok(req) = portal.zones(&session, GetZonesOptions::default()).await
                    && let Ok(new_zones) = req.response() {
                        let (new_barriers, new_edges) = build_edge_barriers(&new_zones, edge);
                        if !new_barriers.is_empty() {
                            barrier_edges = new_edges;
                            match portal
                                .set_pointer_barriers(
                                    &session,
                                    &new_barriers,
                                    new_zones.zone_set(),
                                    SetPointerBarriersOptions::default(),
                                )
                                .await
                            {
                                Ok(req) => {
                                    if let Ok(resp) = req.response()
                                        && !resp.failed_barriers().is_empty() {
                                            warn!(failed = ?resp.failed_barriers(), "some updated InputCapture barriers failed");
                                        }
                                    if let Err(e) = portal.enable(&session, EnableOptions::default()).await {
                                        warn!("failed to re-enable InputCapture after ZonesChanged: {e}");
                                        set_portal_status(&status, format!("Failed to re-arm barriers: {e}"));
                                        break;
                                    } else {
                                        set_portal_status(&status, format!("Armed: {}", edge.label_en()));
                                        debug!("updated and re-enabled InputCapture pointer barriers after monitor layout change");
                                    }
                                }
                                Err(e) => warn!("SetPointerBarriers after ZonesChanged failed: {e}"),
                            }
                        }
                    }
            }
            Some(item) = ei_stream.next() => {
                match item {
                    Ok(EiEvent::SeatAdded(ev)) => {
                        ev.seat.bind_capabilities(
                            DeviceCapability::Pointer
                                | DeviceCapability::PointerAbsolute
                                | DeviceCapability::Button
                                | DeviceCapability::Scroll
                                | DeviceCapability::Keyboard,
                        );
                        let _ = ei_ctx.flush();
                    }
                    Ok(EiEvent::PointerMotion(m)) if captured => {
                        // Official PICO ReverseControlProcessor: keycode 100 = relative mouse move.
                        // HMD casts float delta to int (truncating fractions), so accumulate subpixels here.
                        move_acc_x += m.dx;
                        move_acc_y += m.dy;
                        let ix = move_acc_x.trunc();
                        let iy = move_acc_y.trunc();
                        if ix != 0.0 || iy != 0.0 {
                            move_acc_x -= ix;
                            move_acc_y -= iy;
                            let _ = pch_input_tx.send(InputDeviceEvent {
                                r#type: InputDeviceType::KInputDeviceMouse as i32,
                                keycode: 100,
                                down: false,
                                relative: Some(Vector { x: ix, y: iy, z: 0.0 }),
                                absolute: None,
                            });
                        }
                    }
                    Ok(EiEvent::Button(b)) if captured => {
                        let down = b.state == ei::button::ButtonState::Press;
                        // Official PICO ReverseControlProcessor mouse button keycodes:
                        // 0=BTN_LEFT(272), 1=BTN_RIGHT(273), 2=BTN_MIDDLE(274), 3=BTN_BACK(278/side 275), 4=BTN_FORWARD(277/extra 276)
                        let pico_btn = match b.button {
                            272 => Some(0),
                            273 => Some(1),
                            274 => Some(2),
                            275 => Some(3),
                            276 => Some(4),
                            _ => None,
                        };
                        debug!(
                            button = b.button,
                            state = ?b.state,
                            down,
                            pico_btn = ?pico_btn,
                            "PCH mouse button -> HMD"
                        );
                        if let Some(keycode) = pico_btn {
                            if down {
                                pressed_buttons.insert(keycode);
                            } else {
                                pressed_buttons.remove(&keycode);
                            }
                            let _ = pch_input_tx.send(InputDeviceEvent {
                                r#type: InputDeviceType::KInputDeviceMouse as i32,
                                keycode,
                                down,
                                relative: None,
                                absolute: None,
                            });
                        }
                    }
                    Ok(EiEvent::ScrollDelta(s)) if captured => {
                        // Official PICO ReverseControlProcessor: keycode 101 = wheel (relative.x=hwheel, relative.y=vwheel)
                        scroll_acc_x += s.dx / 15.0;
                        scroll_acc_y += -s.dy / 15.0;
                        let ix = scroll_acc_x.trunc();
                        let iy = scroll_acc_y.trunc();
                        if ix != 0.0 || iy != 0.0 {
                            scroll_acc_x -= ix;
                            scroll_acc_y -= iy;
                            let _ = pch_input_tx.send(InputDeviceEvent {
                                r#type: InputDeviceType::KInputDeviceMouse as i32,
                                keycode: 101,
                                down: false,
                                relative: Some(Vector { x: ix, y: iy, z: 0.0 }),
                                absolute: None,
                            });
                        }
                    }
                    Ok(EiEvent::ScrollDiscrete(s)) if captured => {
                        let ix = (s.discrete_dx as f32 / 120.0).round();
                        let iy = -(s.discrete_dy as f32 / 120.0).round();
                        if ix != 0.0 || iy != 0.0 {
                            let _ = pch_input_tx.send(InputDeviceEvent {
                                r#type: InputDeviceType::KInputDeviceMouse as i32,
                                keycode: 101,
                                down: false,
                                relative: Some(Vector { x: ix, y: iy, z: 0.0 }),
                                absolute: None,
                            });
                        }
                    }
                    Ok(EiEvent::KeyboardKey(k)) if captured => {
                        let down = k.state == ei::keyboard::KeyState::Press;
                        // Track Ctrl (evdev 29/97) and Alt (evdev 56/100) for Ctrl+Alt+Esc emergency release!
                        match k.key {
                            29 => left_ctrl_down = down,
                            97 => right_ctrl_down = down,
                            56 => left_alt_down = down,
                            100 => right_alt_down = down,
                            _ => {}
                        }
                        if down
                            && k.key == 1 // KEY_ESC
                            && (left_ctrl_down || right_ctrl_down)
                            && (left_alt_down || right_alt_down)
                        {
                            release_held_inputs(&pch_input_tx, &mut pressed_keys, &mut pressed_buttons);
                            left_ctrl_down = false;
                            right_ctrl_down = false;
                            left_alt_down = false;
                            right_alt_down = false;
                            let mut ropts = ReleaseOptions::default();
                            if let Some(aid) = activation_id {
                                ropts = ropts.set_activation_id(aid);
                            }
                            if let Some(pos) = safe_return_pos {
                                ropts = ropts.set_cursor_position(pos);
                            }
                            let _ = portal.release(&session, ropts).await;
                            captured = false;
                            last_release_at = Some(Instant::now());
                            let _ = cmd_tx.send(TrackingControlCmd::SetPchActive { active: false, show_cursor: false });
                            set_portal_status(&status, format!("Armed: {}", edge.label_en()));
                            info!("Ctrl+Alt+Esc emergency release pressed -> cursor returned to Linux desktop");
                            continue;
                        }
                        if down {
                            pressed_keys.insert(k.key);
                        } else {
                            pressed_keys.remove(&k.key);
                        }
                        let _ = pch_input_tx.send(InputDeviceEvent {
                            r#type: InputDeviceType::KInputDeviceKeyboardUInput as i32,
                            keycode: k.key as i32,
                            down,
                            relative: None,
                            absolute: None,
                        });
                    }
                    Ok(EiEvent::Disconnected(_)) => break,
                    Err(e) => {
                        debug!("EIS stream error: {e:?}");
                        break;
                    }
                    _ => {}
                }
            }
        }
    }

    if captured {
        let mut ropts = ReleaseOptions::default();
        if let Some(aid) = activation_id {
            ropts = ropts.set_activation_id(aid);
        }
        let _ = portal.release(&session, ropts).await;
    }
    let _ = cmd_tx.send(TrackingControlCmd::SetPchActive {
        active: false,
        show_cursor: false,
    });
    let _ = session.close().await;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::ps_rpc::pico_connect::Resolution;

    #[test]
    fn gnome_mapping_only_applies_to_gnome_wayland() {
        assert!(is_gnome_wayland("ubuntu:GNOME", "wayland", true));
        assert!(is_gnome_wayland(" gnome :GNOME-Classic", "", true));
        assert!(!is_gnome_wayland("GNOME", "x11", true));
        assert!(!is_gnome_wayland("GNOME", "", false));
        for desktop in ["KDE", "Plasma:GNOME", "GNOME:KDE", "GNOME-Classic", "niri"] {
            assert!(!is_gnome_wayland(desktop, "wayland", true));
        }
    }

    fn display(id: &str, name: &str) -> DisplayInfo {
        DisplayInfo {
            display_id: id.into(),
            display_name: name.into(),
            display_type: DisplayType::KDisplayTypePhysical as i32,
            connected: true,
            current_resolution: Some(Resolution {
                width: 2560.0,
                height: 1600.0,
                scale: 1.0,
            }),
            ..Default::default()
        }
    }

    fn layout() -> HashMap<String, LogicalMonitorRect> {
        HashMap::from([("eDP-1".into(), rect(0, 0, 1920, 1200))])
    }

    fn assert_position(mapped: &CursorExit, id: u64, x: f32, y: f32) {
        assert_eq!(mapped.display_id, id);
        assert!(
            (mapped.x - x).abs() < 0.00001,
            "x={} expected {x}",
            mapped.x
        );
        assert!(
            (mapped.y - y).abs() < 0.00001,
            "y={} expected {y}",
            mapped.y
        );
    }

    #[test]
    fn fractional_scaling_preserves_right_edge_height() {
        let displays = [display("1", "eDP-1")];
        for (cy, expected) in [(300.0, 0.25), (900.0, 0.75)] {
            let mapped = gnome_cursor_exit(&displays, layout(), (1920.0, cy), None).unwrap();
            assert_position(&mapped, 1, 1.0, expected);
            assert_eq!(mapped.safe_return, (1888.0, cy));
        }
    }

    #[test]
    fn all_edges_preserve_noncentral_crossing_positions() {
        let displays = [display("1", "eDP-1")];
        for (cursor, expected) in [
            ((0.0, 300.0), (0.0, 0.25)),
            ((1440.0, 0.0), (0.75, 0.0)),
            ((1440.0, 1200.0), (0.75, 1.0)),
        ] {
            let mapped = gnome_cursor_exit(&displays, layout(), cursor, None).unwrap();
            assert_position(&mapped, 1, expected.0, expected.1);
        }
    }

    #[test]
    fn negative_origin_and_rotated_monitors_select_the_right_display() {
        let displays = [
            display("1", "eDP-1"),
            display("2", "DP-1"),
            display("3", "DP-2"),
        ];
        let mut rects = layout();
        rects.insert("DP-1".into(), rect(-1920, 0, 1920, 1080));
        rects.insert("DP-2".into(), rect(0, 1200, 1200, 1920));
        let left = gnome_cursor_exit(&displays, rects.clone(), (-1920.0, 270.0), None).unwrap();
        assert_position(&left, 2, 0.0, 0.25);
        let bottom = gnome_cursor_exit(&displays, rects, (900.0, 3120.0), None).unwrap();
        assert_position(&bottom, 3, 0.75, 1.0);
        assert_eq!(bottom.safe_return, (900.0, 3088.0));
    }

    #[test]
    fn coordinates_just_outside_an_edge_are_clamped() {
        let displays = [display("1", "eDP-1")];
        let mapped = gnome_cursor_exit(&displays, layout(), (1920.25, -0.25), None).unwrap();
        assert_position(&mapped, 1, 1.0, 0.0);
        assert_eq!(mapped.safe_return, (1888.0, 32.0));
    }

    #[test]
    fn virtual_barrier_wins_when_cursor_overshoots_towards_another_display() {
        let mut virtual_display = display("1001", "PICO Virtual");
        virtual_display.display_type = DisplayType::KDisplayTypePicoVirtual as i32;
        let displays = [display("1", "eDP-1"), virtual_display];
        let mut rects = layout();
        let zone = rect(1984, 0, 3840, 2176);
        rects.insert("Virtual-x".into(), zone);
        let right = gnome_cursor_exit(&displays, rects.clone(), (5824.0, 544.0), None).unwrap();
        assert_position(&right, 1001, 1.0, 0.25);
        let mapped = gnome_cursor_exit(&displays, rects, (1921.0, 544.0), Some(zone)).unwrap();
        assert_position(&mapped, 1001, 0.0, 0.25);
        assert_eq!(mapped.safe_return, (2016.0, 544.0));
    }

    #[test]
    fn portal_zone_preserves_logical_scale_without_backend_geometry() {
        let mut second = display("2", "DP-1");
        second.origin_x = 1920.0;
        let displays = [display("1", "eDP-1"), second];
        let zone = rect(1920, 0, 1920, 1200);
        let left =
            gnome_cursor_exit(&displays, HashMap::new(), (1920.0, 300.0), Some(zone)).unwrap();
        assert_position(&left, 2, 0.0, 0.25);
        let right =
            gnome_cursor_exit(&displays, HashMap::new(), (3840.0, 300.0), Some(zone)).unwrap();
        assert_position(&right, 2, 1.0, 0.25);
        assert_eq!(right.safe_return, (3808.0, 300.0));
    }

    #[test]
    fn portal_zone_can_map_an_exit_before_displays_are_known() {
        let zone = rect(-1920, 100, 1920, 1200);
        let mapped = gnome_cursor_exit(&[], HashMap::new(), (-480.0, 1300.0), Some(zone)).unwrap();
        assert_position(&mapped, 1, 0.75, 1.0);
        assert_eq!(mapped.safe_return, (-480.0, 1268.0));
    }

    #[test]
    fn unknown_layout_does_not_turn_physical_pixels_into_logical_coordinates() {
        let displays = [display("1", "eDP-1")];
        let cursor = (1920.0, 300.0);
        assert!(gnome_cursor_exit(&displays, HashMap::new(), cursor, None).is_none());
        assert!(gnome_cursor_exit(&[display("1", "unknown")], layout(), cursor, None).is_none());
        let invalid = Some(rect(0, 0, 0, 1200));
        assert!(gnome_cursor_exit(&displays, HashMap::new(), cursor, invalid).is_none());
        let partial = HashMap::from([("eDP-1".into(), rect(0, 0, 0, 1200))]);
        assert!(gnome_cursor_exit(&displays, partial, cursor, None).is_none());
        assert!(gnome_cursor_exit(&displays, layout(), (f64::NAN, 0.0), None).is_none());
    }

    fn rect(x: i32, y: i32, width: i32, height: i32) -> LogicalMonitorRect {
        LogicalMonitorRect {
            x,
            y,
            width,
            height,
        }
    }

    fn sides(
        regions: &[ZoneRect],
        edge: PchEdge,
        virt: &[LogicalMonitorRect],
    ) -> Vec<(PchEdge, LogicalMonitorRect)> {
        let (barriers, edges) = edge_barriers(regions, edge, virt);
        assert_eq!(barriers.len(), edges.len());
        let mut v: Vec<_> = edges.into_iter().collect();
        v.sort_by_key(|(id, _)| *id);
        v.into_iter().map(|(_, e)| e).collect()
    }

    // The 4K@2x monitor and two virtual displays moved apart by `isolate_virtual_output`.
    const MONITOR: ZoneRect = (0, 0, 1920, 1080);
    const VIRT_A: ZoneRect = (1984, 0, 3840, 2176);
    const VIRT_B: ZoneRect = (5888, 0, 1920, 1088);

    fn virt() -> Vec<LogicalMonitorRect> {
        vec![rect(1984, 0, 3840, 2176), rect(5888, 0, 1920, 1088)]
    }

    #[test]
    fn virtual_displays_get_all_four_edges_in_single_edge_mode() {
        let got = sides(&[MONITOR, VIRT_A, VIRT_B], PchEdge::Right, &virt());
        // The monitor is the desktop's right edge although the virtual displays lie further right.
        assert_eq!(got[0], (PchEdge::Right, rect(0, 0, 1920, 1080)));
        let a: Vec<_> = got
            .iter()
            .filter(|(_, r)| r.x == 1984)
            .map(|(e, _)| *e)
            .collect();
        let b: Vec<_> = got
            .iter()
            .filter(|(_, r)| r.x == 5888)
            .map(|(e, _)| *e)
            .collect();
        let all = vec![PchEdge::Left, PchEdge::Right, PchEdge::Top, PchEdge::Bottom];
        assert_eq!((a, b), (all.clone(), all));
        assert_eq!(got.len(), 9);
    }

    #[test]
    fn shared_edges_get_no_barrier() {
        // Two monitors side by side and a virtual display still touching the second one.
        let regions = [
            (0, 0, 1920, 1080),
            (1920, 0, 1920, 1080),
            (3840, 0, 1280, 720),
        ];
        let got = sides(&regions, PchEdge::All, &[rect(3840, 0, 1280, 720)]);
        assert!(!got.contains(&(PchEdge::Right, rect(0, 0, 1920, 1080))));
        assert!(!got.contains(&(PchEdge::Left, rect(1920, 0, 1920, 1080))));
        assert!(!got.contains(&(PchEdge::Right, rect(1920, 0, 1920, 1080))));
        assert!(!got.contains(&(PchEdge::Left, rect(3840, 0, 1280, 720))));
        assert_eq!(got.len(), 8);
    }
}

//! Shared server runtime controller used by both `pico-connect-linux` CLI and `pico-connect-gui`.

use std::collections::{HashSet, VecDeque};
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use tokio::net::TcpListener;
use tokio::sync::{broadcast, mpsc, watch};
use tracing::{debug, info, warn};

use crate::desktop::display::{
    detect_displays, pico_hmd_connector_needs_enable, set_pico_hmd_outputs_enabled,
};
use crate::desktop::pch_portal::{PchEdge, PchPortalHandle, spawn_wayland_pch_barrier};
use crate::desktop::virtual_display::VirtualDisplayManager;
use crate::discovery::DiscoveredPeer;
use crate::discovery::broadcast::spawn_udp_broadcast_discovery;
use crate::discovery::mdns::spawn_mdns_discovery;
use crate::headset::{PeerProtocol, ProtocolMode};
use crate::proto::ps_rpc::ControllerVibrationEvent;
use crate::proto::ps_rpc::pico_connect::{DisplayInfo, InputDeviceEvent};
use crate::session::{PeerSession, ServerConfig};
use crate::transport::tcp::{
    TcpReconnectRegistry, accept_tcp_with_reconnect, connect_tcp_with_recovery,
};
use crate::transport::usb::spawn_usb_watcher;
use crate::vr::face_tracking::FaceTrackingMode;
use crate::vr::session::VrTrackingHub;
use crate::vr::steamvr_bridge::spawn_steamvr_driver_bridge;
use crate::vr::steamvr_install::write_driver_full_config;

const MAX_LOG_LINES: usize = 250;

/// Manual recovery operates on just one display of the selected session.
#[derive(Debug, Clone, Copy)]
pub enum DesktopVideoAction {
    Keyframe,
    Rebind,
    Restart,
    Refresh,
}

impl DesktopVideoAction {
    pub fn supported(self, protocol: crate::headset::PeerProtocol, usb: bool) -> bool {
        match self {
            Self::Keyframe | Self::Restart => true,
            Self::Rebind | Self::Refresh => {
                protocol == crate::headset::PeerProtocol::Modern && !usb
            }
        }
    }
}

/// Live control command sent from GUI/CLI to active connected HMD session(s).
#[derive(Debug, Clone)]
pub enum TrackingControlCmd {
    SetFaceTracking {
        enable: bool,
        mode: FaceTrackingMode,
    },
    SetEyeTracking {
        enable: bool,
    },
    SetHandTracking {
        enable: bool,
    },
    /// Push updated official `config_json` via `ChangeConfigEvent` (SR, sharpening, gamma, color, ASW, etc.)
    PushConfigJson(String),
    /// Toggle SSW / ASW half-frame-rate interpolation (`ChangeHalfFrameRateFlagEvent`)
    SetHalfFrameRate(bool),
    /// Enable/disable PC-to-HMD reverse mouse/keyboard sharing (`PCHEnableEvent`)
    SetPchEnabled(bool),
    /// Activate/deactivate HMD cursor focus (`PCHRequestEvent` with exact exit display & edge coords)
    SetPchActive {
        active: bool,
        show_cursor: bool,
    },
    /// Request PCH edge handover to/from HMD (`PCHRequestEvent` only — no `PCHActiveEvent` bounce!)
    SetPchRequest {
        active: bool,
        display_id: u64,
        pos_x: f32,
        pos_y: f32,
    },
    /// Forward a PC mouse or keyboard event to the headset while PCH is active (`InputDeviceEvent`)
    SendPchInput(InputDeviceEvent),
    /// Notify Wayland InputCapture portal to release cursor back to PC desktop (HMD returned focus).
    /// Optional `cursor_pos` is the Wayland logical `(x, y)` coordinate to warp the desktop cursor to.
    ReleasePchCapture {
        cursor_pos: Option<(f64, f64)>,
    },
    /// Update PC monitor layout coordinates (`UpdateDisplayLayoutEvent` + `PCHWindowMapEvent`)
    UpdateDisplayLayout(Vec<DisplayInfo>),
    /// Toggle whether HMD/GUI layout changes are also applied to Linux desktop (`kscreen-doctor`/`xrandr`)
    SetSyncLayoutToOs(bool),
    DesktopVideo {
        session_id: u64,
        display_id: String,
        action: DesktopVideoAction,
    },
    /// Desktop touch input mode (presses become touches)
    SetTouchInput(bool),
    /// Audio routing while streaming (applies to the next started audio stream pair)
    SetAudioRouting {
        keep_pc_output: bool,
        keep_pc_mic: bool,
    },
    /// Notify active HMD session(s) when SteamVR `driver_pico_linux.so` connects or disconnects
    SteamVrDriverStateChanged(bool),
    /// Live sync VR resolution / refresh rate / DP-VR settings from GUI to active PeerSession(s)
    UpdateVrConfig {
        dpvr_mode: bool,
        dpvr_clarity_mode: u32,
        dpvr_rotation: u32,
        dpvr_color_mode: String,
        dpvr_gamma: f32,
        vr_width: u32,
        vr_height: u32,
        vr_fps: u32,
    },
}

#[derive(Debug, Clone)]
pub struct ConnectedPeerInfo {
    pub session_id: u64,
    /// The device name the headset reports (a codename such as "swan").
    pub hmd_name: String,
    /// The headset recognised from `hmd_name`.
    pub hmd_model: crate::headset::HeadsetModel,
    /// The PICO Connect protocol used with this headset.
    pub protocol: crate::headset::PeerProtocol,
    pub hmd_os: String,
    pub peer_addr: String,
    pub is_usb: bool,
    pub desktop_streaming: bool,
    pub desktop_display_ids: Vec<String>,
    pub vr_streaming: bool,
}

#[derive(Debug, Clone)]
pub struct RuntimeState {
    pub running: bool,
    pub listening_port: u16,
    pub connected_peer: Option<ConnectedPeerInfo>,
    pub discovered_peers: Vec<DiscoveredPeer>,
    pub steamvr_driver_connected: bool,
    pub pch_active: bool,
    pub pch_portal_status: String,
    /// True while a desktop Wayland portal dialog (e.g. KDE Create Virtual Display) is open,
    /// temporarily suppressing PCH edge-barrier capture so the user can always interact with it.
    pub portal_dialog_active: bool,
    pub displays: Vec<DisplayInfo>,
    pub displays_revision: u64,
    pub logs: VecDeque<String>,
}

impl Default for RuntimeState {
    fn default() -> Self {
        Self {
            running: false,
            listening_port: 0,
            connected_peer: None,
            discovered_peers: Vec::new(),
            steamvr_driver_connected: false,
            pch_active: false,
            pch_portal_status: "Inactive".to_string(),
            portal_dialog_active: false,
            displays: Vec::new(),
            displays_revision: 0,
            logs: VecDeque::new(),
        }
    }
}

impl RuntimeState {
    pub fn push_log(&mut self, msg: impl Into<String>) {
        let secs = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_secs();
        let h = (secs / 3600) % 24;
        let m = (secs / 60) % 60;
        let s = secs % 60;
        let line = format!("[{h:02}:{m:02}:{s:02}] {}", msg.into());
        if self.logs.len() >= MAX_LOG_LINES {
            self.logs.pop_front();
        }
        self.logs.push_back(line);
    }

    /// Record a discovered headset. The HMD listens on a new port (and service id) every time it
    /// restarts its service, so entries are keyed by IP and keep the latest announcement.
    pub fn add_discovered_peer(&mut self, peer: DiscoveredPeer) {
        if let Some(existing) = self
            .discovered_peers
            .iter_mut()
            .find(|p| p.addr.ip() == peer.addr.ip())
        {
            *existing = peer;
        } else {
            self.discovered_peers.push(peer);
        }
    }
}

pub fn push_runtime_log(status: &Option<Arc<RwLock<RuntimeState>>>, msg: impl Into<String>) {
    if let Some(st) = status
        && let Ok(mut guard) = st.write()
    {
        guard.push_log(msg);
    }
}

/// Live handle to a running PICO Connect server instance.
pub struct RuntimeHandle {
    pub status: Arc<RwLock<RuntimeState>>,
    pub vr_hub: Arc<VrTrackingHub>,
    pub vdisp_mgr: VirtualDisplayManager,
    pub haptic_tx: broadcast::Sender<ControllerVibrationEvent>,
    pub tracking_cmd_tx: broadcast::Sender<TrackingControlCmd>,
    pub pch_input_tx: broadcast::Sender<InputDeviceEvent>,
    live_cfg: Arc<RwLock<ServerConfig>>,
    edge_portal: Mutex<Option<PchPortalHandle>>,
    stop_tx: watch::Sender<bool>,
}

impl RuntimeHandle {
    pub fn stop(&self) {
        self.signal_stop();
        if let Ok(rt) = tokio::runtime::Handle::try_current() {
            let mgr = self.vdisp_mgr.clone();
            rt.spawn(async move {
                mgr.close_all().await;
            });
        }
    }

    pub async fn stop_and_wait(&self) {
        self.signal_stop();
        self.vdisp_mgr.close_all().await;
    }

    fn signal_stop(&self) {
        let already_stopped = *self.stop_tx.borrow();
        let _ = self.stop_tx.send(true);
        self.set_edge_capture(None);
        if !already_stopped && let Ok(mut st) = self.status.write() {
            st.running = false;
            st.connected_peer = None;
            let before = st.displays.len();
            st.displays
                .retain(|d| !d.display_id.starts_with("virtual-"));
            if st.displays.len() != before {
                st.displays_revision = st.displays_revision.wrapping_add(1);
            }
            st.push_log("PICO Connect service stopped");
        }
    }

    pub fn send_tracking_cmd(&self, cmd: TrackingControlCmd) {
        let _ = self.tracking_cmd_tx.send(cmd);
    }

    /// Update live server config for future sessions and push VR/DP-VR settings to active session(s).
    /// Use `cfg` for the next headset sessions (the running one gets a command).
    pub fn set_live_config(&self, cfg: &ServerConfig) {
        if let Ok(mut guard) = self.live_cfg.write() {
            *guard = cfg.clone();
        }
    }

    pub fn update_vr_config(&self, cfg: &ServerConfig) {
        if let Ok(mut guard) = self.live_cfg.write() {
            *guard = cfg.clone();
        }
        let vr_active = self
            .status
            .read()
            .map(|s| s.connected_peer.as_ref().is_some_and(|p| p.vr_streaming))
            .unwrap_or(false);
        if !vr_active {
            let (eff_w, eff_h) = cfg.effective_vr_resolution();
            let eff_fps = cfg.effective_vr_fps();
            let dp_mode = cfg.effective_dp_mode();
            self.vr_hub.set_render_resolution(eff_w, eff_h);
            self.vr_hub.set_dp_mode(dp_mode, cfg.dpvr_rotation);
            self.vr_hub.set_refresh_rate(eff_fps as f32);
            let _ = write_driver_full_config(eff_w, eff_h, eff_fps, dp_mode, cfg.dpvr_rotation);
        }
        self.send_tracking_cmd(TrackingControlCmd::UpdateVrConfig {
            dpvr_mode: cfg.dpvr_mode,
            dpvr_clarity_mode: cfg.dpvr_clarity_mode,
            dpvr_rotation: cfg.dpvr_rotation,
            dpvr_color_mode: cfg.dpvr_color_mode.clone(),
            dpvr_gamma: cfg.dpvr_gamma,
            vr_width: cfg.vr_width,
            vr_height: cfg.vr_height,
            vr_fps: cfg.vr_fps,
        });
    }

    pub fn send_pch_input(&self, ev: InputDeviceEvent) {
        let _ = self.pch_input_tx.send(ev);
    }

    pub fn trigger_test_haptic(&self, side_type: i32, amplitude: f32, duration: f32) {
        let _ = self.haptic_tx.send(ControllerVibrationEvent {
            side_type,
            amplitude,
            duration,
            frequency: 160.0,
        });
    }

    /// Arm Wayland InputCapture edge crossing on `edge`, replacing any running barrier, or
    /// disarm it with `None`.
    pub fn set_edge_capture(&self, edge: Option<PchEdge>) {
        let Ok(mut guard) = self.edge_portal.lock() else {
            return;
        };
        if let Some(prev) = guard.take() {
            prev.stop();
        }
        *guard = edge.map(|edge| {
            spawn_wayland_pch_barrier(
                edge,
                self.tracking_cmd_tx.clone(),
                self.pch_input_tx.clone(),
                Arc::clone(&self.status),
            )
        });
    }

    /// Whether an edge-crossing barrier is armed (its portal session is still running).
    pub fn edge_capture_active(&self) -> bool {
        self.edge_portal
            .lock()
            .is_ok_and(|g| g.as_ref().is_some_and(PchPortalHandle::is_alive))
    }

    /// Hand the cursor back to the Linux desktop while it is in the headset.
    pub fn release_edge_cursor(&self) {
        if let Ok(guard) = self.edge_portal.lock()
            && let Some(p) = guard.as_ref()
        {
            p.release_cursor();
        }
    }
}

impl Drop for RuntimeHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Start the complete PICO Connect server stack (TCP, UDP/mDNS discovery, USB watcher,
/// SteamVR OpenVR bridge socket, JSON IPC socket, OSC face/eye tracking forwarder).
pub async fn start_server_runtime(
    cfg: ServerConfig,
    bind_port: u16,
    enable_usb: bool,
    vr_ipc_socket: Option<PathBuf>,
    auto_dial_discovered: bool,
    vr_hub: Arc<VrTrackingHub>,
    status: Arc<RwLock<RuntimeState>>,
) -> anyhow::Result<RuntimeHandle> {
    // Undo audio default-device switching left behind by a server that exited while streaming.
    crate::media::audio::recover_audio_routing().await;
    vr_hub.set_osc_config(cfg.osc_enabled, cfg.osc_target);
    vr_hub.set_vrcft_mode(cfg.vrcft_output_mode);
    vr_hub.set_vrcft_eye_options(cfg.vrcft_eye_options());
    let (eff_w, eff_h) = cfg.effective_vr_resolution();
    let eff_fps = cfg.effective_vr_fps();
    let dp_mode = cfg.effective_dp_mode();
    vr_hub.set_refresh_rate(eff_fps as f32);
    vr_hub.set_render_resolution(eff_w, eff_h);
    vr_hub.set_dp_mode(dp_mode, cfg.dpvr_rotation);
    let _ = write_driver_full_config(eff_w, eff_h, eff_fps, dp_mode, cfg.dpvr_rotation);
    if let Err(e) = crate::vr::steamvr_install::write_stream_live_gaze(cfg.stream_live_gaze) {
        warn!("failed to write the streaming gaze setting for the SteamVR driver: {e}");
    }
    if let Err(e) = crate::vr::steamvr_install::write_hand_gestures(&cfg.hand_gestures) {
        warn!("failed to write hand gesture settings for the SteamVR driver: {e}");
    }
    // Keep an installed driver in sync with this build (a stale one drops every tracking packet).
    if let Some(msg) = crate::vr::steamvr_install::refresh_installed_driver_logged()
        && let Ok(mut guard) = status.write()
    {
        guard.push_log(msg);
    }
    // The headset may start SteamVR itself; keep the installed input profiles current.
    if crate::vr::steamvr_install::installed_driver_dir()
        .join("driver.vrdrivermanifest")
        .exists()
        && let Err(e) = crate::vr::steamvr_install::ensure_driver_input_profiles()
    {
        warn!("failed to refresh SteamVR input profiles: {e}");
    }

    let live_cfg = Arc::new(RwLock::new(cfg.clone()));

    let vdisp_mgr = VirtualDisplayManager::new();

    // Populate initial display list off the Tokio async worker thread, and pre-warm
    // the Wayland ScreenCast portal in the background so KeepAlive is never blocked
    // when the headset later sends StartDisplayStreamingRequest.
    {
        let st_c = Arc::clone(&status);
        let mgr_c = vdisp_mgr.clone();
        let prewarm_portal = crate::desktop::capture::needs_physical_portal(cfg.capture_source);
        tokio::spawn(async move {
            let mut displays = tokio::task::spawn_blocking(detect_displays)
                .await
                .unwrap_or_default();
            for (vinfo, _) in mgr_c.list_virtual_displays().await {
                if !displays.iter().any(|d| d.display_id == vinfo.display_id) {
                    displays.push(vinfo);
                }
            }
            if let Ok(mut guard) = st_c.write() {
                guard.displays = displays.clone();
                guard.displays_revision = guard.displays_revision.wrapping_add(1);
            }
            if prewarm_portal {
                mgr_c.ensure_physical_monitors_bg(displays);
            }
        });
    }

    let (stop_tx, mut stop_rx) = watch::channel(false);
    let (haptic_tx, _) = broadcast::channel::<ControllerVibrationEvent>(64);
    let (tracking_cmd_tx, _) = broadcast::channel::<TrackingControlCmd>(64);
    let (pch_input_tx, _) = broadcast::channel::<InputDeviceEvent>(512);

    if let Some(ipc_path) = vr_ipc_socket {
        vr_hub.spawn_ipc_server(ipc_path, stop_rx.clone());
    }

    // Start SteamVR OpenVR driver bridge socket (`~/.local/share/pico-connect-linux/vr-bridge.sock`)
    let (driver_conn_tx, mut driver_conn_rx) = watch::channel(false);
    spawn_steamvr_driver_bridge(
        Arc::clone(&vr_hub),
        haptic_tx.clone(),
        driver_conn_tx,
        stop_rx.clone(),
    );
    {
        let st_c = Arc::clone(&status);
        let cmd_c = tracking_cmd_tx.clone();
        let mut stop_c = stop_rx.clone();
        tokio::spawn(async move {
            loop {
                tokio::select! {
                    res = stop_c.changed() => {
                        if res.is_err() || *stop_c.borrow() { break; }
                    }
                    res = driver_conn_rx.changed() => {
                        if res.is_err() { break; }
                        let connected = *driver_conn_rx.borrow();
                        if let Ok(mut guard) = st_c.write() {
                            guard.steamvr_driver_connected = connected;
                            guard.push_log(if connected {
                                "SteamVR driver (driver_pico_linux.so) connected"
                            } else {
                                "SteamVR driver disconnected"
                            });
                        }
                        let _ = cmd_c.send(TrackingControlCmd::SteamVrDriverStateChanged(connected));
                    }
                }
            }
        });
    }

    // Bind main TCP listener
    let listener = TcpListener::bind(("0.0.0.0", bind_port)).await?;
    let local_port = listener.local_addr()?.port();
    info!(
        port = local_port,
        service_id = %cfg.service_id,
        name = %cfg.device_name,
        os_type = %cfg.device_os_type,
        "PICO Connect Linux server listening on TCP"
    );
    if let Ok(mut guard) = status.write() {
        guard.running = true;
        guard.listening_port = local_port;
        guard.push_log(format!(
            "Service started: TCP :{local_port} | name={} | OS={}",
            cfg.device_name, cfg.device_os_type
        ));
    }

    // Start LAN discovery (UDP broadcast on 61375, 61537, 61735 + mDNS _picoxrss2._tcp)
    let (disc_tx, mut disc_rx) = mpsc::channel::<DiscoveredPeer>(64);
    spawn_udp_broadcast_discovery(
        cfg.service_id.clone(),
        local_port,
        disc_tx.clone(),
        stop_rx.clone(),
    );
    spawn_mdns_discovery(cfg.service_id.clone(), local_port, disc_tx, stop_rx.clone());

    // Start USB bulk watcher
    let (usb_tx, mut usb_rx) = mpsc::channel(8);
    if enable_usb {
        spawn_usb_watcher(usb_tx, stop_rx.clone());
    }

    // DP-desktop keeper: KWin remembers the PICO DP output as disabled after a DP-VR lease
    // (and the HMD usually drops DP before our session ends, so it cannot be restored then).
    // While no DP-VR session holds it, re-enable it whenever it is connected but undriven,
    // otherwise the HMD's DP desktop (needed to activate USB mode) never comes up.
    if cfg.dpvr_mode {
        let mut keeper_stop = stop_rx.clone();
        tokio::spawn(async move {
            let mut tick = tokio::time::interval(std::time::Duration::from_secs(1));
            loop {
                tokio::select! {
                    res = keeper_stop.changed() => {
                        if res.is_err() || *keeper_stop.borrow() { break; }
                    }
                    _ = tick.tick() => {
                        if crate::session::dpvr_output_held() || !pico_hmd_connector_needs_enable() {
                            continue;
                        }
                        // `kscreen-doctor -j` can take a second while KWin handles a DP hotplug;
                        // a DP-VR session may take the output meanwhile, so check again last thing.
                        match tokio::task::spawn_blocking(|| {
                            set_pico_hmd_outputs_enabled(true, crate::session::dpvr_output_held)
                        })
                        .await
                        {
                            Ok(Ok(changed)) if !changed.is_empty() => {
                                info!(outputs = ?changed, "re-enabled PICO DP output in KDE for DP desktop mode");
                            }
                            Ok(Ok(_)) => {}
                            Ok(Err(e)) => debug!("DP desktop keeper: {e}"),
                            Err(e) => debug!("DP desktop keeper task failed: {e}"),
                        }
                    }
                }
            }
        });
    }

    // Automatically arm Wayland InputCapture edge barriers when PCH is enabled on Wayland
    // so both CLI and GUI users can slide the mouse off any desktop edge directly into the HMD.
    let auto_pch_handle =
        if cfg.pch_enabled && cfg.pch_edge_capture && std::env::var("WAYLAND_DISPLAY").is_ok() {
            Some(spawn_wayland_pch_barrier(
                cfg.pch_edge,
                tracking_cmd_tx.clone(),
                pch_input_tx.clone(),
                Arc::clone(&status),
            ))
        } else {
            None
        };

    let handle = RuntimeHandle {
        status: Arc::clone(&status),
        vr_hub: Arc::clone(&vr_hub),
        vdisp_mgr: vdisp_mgr.clone(),
        haptic_tx: haptic_tx.clone(),
        tracking_cmd_tx: tracking_cmd_tx.clone(),
        pch_input_tx: pch_input_tx.clone(),
        live_cfg: Arc::clone(&live_cfg),
        edge_portal: Mutex::new(auto_pch_handle),
        stop_tx: stop_tx.clone(),
    };

    tokio::spawn(async move {
        let dialed_peers = Arc::new(Mutex::new(HashSet::<SocketAddr>::new()));
        // Headsets whose next Wi-Fi dial skips the PRC1 hello: 10.6.x drops a connection
        // that starts with it. Set from the protocol of each answered handshake (so a PICO
        // Space Pro goes back to PRC1 and its reconnection), flipped when one goes unanswered.
        let rpc_first_peers = Arc::new(Mutex::new(HashSet::<std::net::IpAddr>::new()));
        let tcp_reconnect_registry = TcpReconnectRegistry::new();

        loop {
            tokio::select! {
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow() {
                        info!("stopping PICO Connect runtime loop");
                        break;
                    }
                }
                accept = listener.accept() => {
                    match accept {
                        Ok((stream, peer_addr)) => {
                            info!(peer = %peer_addr, "accepted incoming TCP connection from HMD");
                            let reg = tcp_reconnect_registry.clone();
                            let cfg_lock = Arc::clone(&live_cfg);
                            let hub = Arc::clone(&vr_hub);
                            let st = Arc::clone(&status);
                            let h_tx = haptic_tx.clone();
                            let t_tx = tracking_cmd_tx.clone();
                            let p_tx = pch_input_tx.clone();
                            let s_rx = stop_rx.clone();
                            let vd = vdisp_mgr.clone();
                            tokio::spawn(async move {
                                match accept_tcp_with_reconnect(stream, peer_addr, reg).await {
                                    Ok(Some((sender, rx))) => {
                                        let cur_cfg = cfg_lock.read().unwrap().clone();
                                        let sess = PeerSession::with_runtime(
                                            cur_cfg,
                                            sender,
                                            hub,
                                            Some(st),
                                            Some(h_tx.subscribe()),
                                            Some(t_tx.subscribe()),
                                            Some(s_rx),
                                        )
                                        .with_pch_input(p_tx.subscribe())
                                        .with_tracking_cmd_tx(t_tx)
                                        .with_virtual_displays(vd);
                                        sess.run(rx, false).await;
                                    }
                                    Ok(None) => {
                                        // Socket was transparently rebound to an existing PeerSession via PRC1 token
                                    }
                                    Err(e) => {
                                        warn!(peer = %peer_addr, "incoming TCP handshake/peek failed: {e}");
                                    }
                                }
                            });
                        }
                        Err(e) => warn!("TCP accept error: {e}"),
                    }
                }
                Some((usb_sender, usb_pkt_rx)) = usb_rx.recv() => {
                    let mut cur_cfg = live_cfg.read().unwrap().clone();
                    // Rotate BOTH `service_id` and `device_id` on every new USB session:
                    // the headset's PICO Connect UI keys its USB PC entry & connection state by
                    // `device_id`, so reusing an old `device_id` after a USB disconnect or
                    // `00cb` -> `00c5` switch leaves the headset UI ignoring Connect clicks!
                    let fresh_uuid = uuid::Uuid::new_v4();
                    let short = fresh_uuid.simple().to_string();
                    cur_cfg.service_id = format!("xre_{}", &short[..8]);
                    cur_cfg.device_id = fresh_uuid.to_string();
                    info!(
                        peer = %usb_sender.peer_addr(),
                        service_id = %cur_cfg.service_id,
                        device_id = %cur_cfg.device_id,
                        "starting USB session with fresh service_id & device_id"
                    );
                    let sess = PeerSession::with_runtime(
                        cur_cfg,
                        usb_sender,
                        Arc::clone(&vr_hub),
                        Some(Arc::clone(&status)),
                        Some(haptic_tx.subscribe()),
                        Some(tracking_cmd_tx.subscribe()),
                        Some(stop_rx.clone()),
                    )
                    .with_pch_input(pch_input_tx.subscribe())
                    .with_tracking_cmd_tx(tracking_cmd_tx.clone())
                    .with_virtual_displays(vdisp_mgr.clone());
                    tokio::spawn(async move {
                        sess.run(usb_pkt_rx, true).await;
                    });
                }
                Some(peer) = disc_rx.recv() => {
                    if let Ok(mut guard) = status.write() {
                        guard.add_discovered_peer(peer.clone());
                    }
                    let should_dial = auto_dial_discovered
                        && dialed_peers
                            .lock()
                            .map(|mut set| set.insert(peer.addr))
                            .unwrap_or(false);
                    if should_dial {
                        info!(
                            service_id = %peer.service_id,
                            addr = %peer.addr,
                            method = peer.method,
                            "discovered PICO HMD, initiating peer connection"
                        );
                        push_runtime_log(
                            &Some(Arc::clone(&status)),
                            format!("Discovered HMD {} ({}, {})", peer.addr, peer.service_id, peer.method),
                        );
                        let c = live_cfg.read().unwrap().clone();
                        let hub = Arc::clone(&vr_hub);
                        let st = Arc::clone(&status);
                        let h_rx = haptic_tx.subscribe();
                        let t_tx = tracking_cmd_tx.clone();
                        let t_rx = tracking_cmd_tx.subscribe();
                        let p_rx = pch_input_tx.subscribe();
                        let s_rx = stop_rx.clone();
                        let vd = vdisp_mgr.clone();
                        let dialed = Arc::clone(&dialed_peers);
                        let rpc_first_set = Arc::clone(&rpc_first_peers);
                        let ip = peer.addr.ip();
                        let rpc_first = match c.protocol {
                            ProtocolMode::Auto => rpc_first_set.lock().is_ok_and(|s| s.contains(&ip)),
                            ProtocolMode::Modern => false,
                            ProtocolMode::Connect10 => true,
                        };
                        let auto = c.protocol == ProtocolMode::Auto;
                        tokio::spawn(async move {
                            let outcome = match connect_tcp_with_recovery(peer.addr, !rpc_first).await {
                                Ok((sender, rx)) => {
                                    let sess = PeerSession::with_runtime(
                                        c,
                                        sender,
                                        hub,
                                        Some(st),
                                        Some(h_rx),
                                        Some(t_rx),
                                        Some(s_rx),
                                    )
                                    .with_pch_input(p_rx)
                                    .with_tracking_cmd_tx(t_tx)
                                    .with_virtual_displays(vd)
                                    .with_rpc_first_dial(rpc_first);
                                    // Some(protocol) once answered, None if it never was.
                                    sess.run(rx, true).await.map(Some)
                                }
                                Err(e) => {
                                    warn!(addr = %peer.addr, "connect to discovered peer failed: {e}");
                                    // Brief cooldown before allowing auto-redial
                                    tokio::time::sleep(Duration::from_secs(3)).await;
                                    // Nothing learnt about the protocol.
                                    Some(None)
                                }
                            };
                            if auto && let Ok(mut set) = rpc_first_set.lock() {
                                match outcome {
                                    Some(Some(protocol)) => {
                                        if protocol == PeerProtocol::Connect10 {
                                            set.insert(ip);
                                        } else {
                                            set.remove(&ip);
                                        }
                                    }
                                    Some(None) => {}
                                    None => {
                                        let next = !set.remove(&ip);
                                        if next {
                                            set.insert(ip);
                                        }
                                        info!(%ip, rpc_first = next, "headset did not answer the handshake; switching how the next dial starts");
                                    }
                                }
                            }
                            if let Ok(mut set) = dialed.lock() {
                                set.remove(&peer.addr);
                            }
                        });
                    }
                }
            }
        }
    });

    Ok(handle)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovered_peers_are_merged_by_ip() {
        let mut st = RuntimeState::default();
        let peer = |id: &str, addr: &str, method| DiscoveredPeer {
            service_id: id.to_string(),
            addr: addr.parse().unwrap(),
            method,
        };
        st.add_discovered_peer(peer("hmd_a", "192.168.1.5:34621", "udp_broadcast"));
        st.add_discovered_peer(peer("hmd_b", "192.168.1.5:40305", "mdns"));
        st.add_discovered_peer(peer("hmd_c", "192.168.1.6:40305", "mdns"));
        assert_eq!(st.discovered_peers.len(), 2);
        assert_eq!(st.discovered_peers[0].service_id, "hmd_b");
        assert_eq!(st.discovered_peers[0].addr.port(), 40305);
    }
}

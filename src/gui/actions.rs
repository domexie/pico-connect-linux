//! Everything the GUI does to the server: start/stop, live config pushes, displays, input, SteamVR.

use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::Ordering;

use uuid::Uuid;

use pico_connect_linux::desktop::display::{apply_os_display_layout, detect_displays};
use pico_connect_linux::desktop::pch_portal::PchEdge;
use pico_connect_linux::proto::ps_rpc::pico_connect::{InputDeviceEvent, InputDeviceType};
use pico_connect_linux::proto::ps_rpc::{SideType, Vector};
use pico_connect_linux::runtime::{DesktopVideoAction, TrackingControlCmd, start_server_runtime};
use pico_connect_linux::vr::steamvr_install::{
    inspect_steamvr_status, install_and_register_steamvr, launch_steamvr, unregister_steamvr,
    write_driver_full_config, write_hand_gestures,
};

use crate::state::{Event, Gui, STEAMVR_POLL_SECS, TOAST_SECS};
use pico_connect_linux::vr::steam_control::{self, Stopped};

/// How long a first press of "Restart Steam" waits for the confirming second one.
pub const STEAM_RESTART_CONFIRM_SECS: f64 = 4.0;

fn restart_message(zh: bool, what: &str, st: Stopped) -> String {
    match (zh, st.found, st.killed) {
        (true, 0, _) => format!("{what} 未在运行，已启动"),
        (true, _, 0) => format!("{what} 已重启"),
        (true, _, k) => format!("{what} 已重启（强制结束了 {k} 个卡住的进程）"),
        (false, 0, _) => format!("{what} was not running; started it"),
        (false, _, 0) => format!("{what} restarted"),
        (false, _, k) => format!("{what} restarted ({k} stuck processes killed)"),
    }
}

/// What changed in the VR render settings, so the right hub setters run without a server.
#[derive(Clone, Copy)]
pub enum VrChange {
    Resolution,
    RefreshRate,
    DpMode,
}

impl Gui {
    pub fn start_service(&mut self) {
        if self.core.handle.is_some() || self.demo {
            return;
        }
        self.cfg.service_id = format!("xre_{}", &Uuid::new_v4().simple().to_string()[..8]);
        let ipc = std::env::var_os("XDG_RUNTIME_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("/tmp"))
            .join("pico-connect-vr.sock");
        let res = self.core.rt.block_on(start_server_runtime(
            self.cfg.clone(),
            self.bind_port,
            self.enable_usb,
            Some(ipc),
            true,
            Arc::clone(&self.core.hub),
            Arc::clone(&self.core.status),
        ));
        match res {
            Ok(h) => {
                self.core.handle = Some(h);
                let m = self.t("服务已启动", "Service started").to_owned();
                self.toast(m, true);
            }
            Err(e) => {
                let m = format!("{}: {e}", self.t("启动服务失败", "Failed to start service"));
                self.toast(m, false);
            }
        }
    }

    pub fn stop_service(&mut self) {
        self.pad_active = false;
        self.edge_armed = false;
        if let Some(h) = self.core.handle.take() {
            let _g = self.core.rt.enter();
            h.stop();
            let m = self.t("服务已停止", "Service stopped").to_owned();
            self.toast(m, true);
        }
    }

    pub fn restart_service(&mut self) {
        self.stop_service();
        self.start_service();
    }

    pub fn shutdown(&mut self) {
        self.persist_settings(true);
        self.stop_service();
        self.core.hub.shutdown();
    }

    fn send(&self, cmd: TrackingControlCmd) {
        if let Some(h) = &self.core.handle {
            h.send_tracking_cmd(cmd);
        }
    }

    pub fn push_config(&self) {
        self.send(TrackingControlCmd::PushConfigJson(
            self.cfg.default_config_json(),
        ));
    }

    pub fn push_tracking(&self) {
        self.send(TrackingControlCmd::SetFaceTracking {
            enable: self.cfg.enable_face_tracking,
            mode: self.cfg.face_tracking_mode,
        });
        self.send(TrackingControlCmd::SetEyeTracking {
            enable: self.cfg.enable_eye_tracking,
        });
        self.send(TrackingControlCmd::SetHandTracking {
            enable: self.cfg.enable_hand_tracking,
        });
        self.push_config();
    }

    /// Hand gesture switches go straight to the driver's file, server running or not.
    pub fn apply_stream_live_gaze(&mut self) {
        if let Some(h) = &self.core.handle {
            h.set_live_config(&self.cfg);
        }
        if let Err(e) = pico_connect_linux::vr::steamvr_install::write_stream_live_gaze(
            self.cfg.stream_live_gaze,
        ) {
            let m = format!(
                "{}: {e}",
                self.t("设置写入失败", "Could not save the setting")
            );
            self.toast(m, false);
        }
    }

    pub fn apply_hand_gestures(&mut self) {
        if let Err(e) = write_hand_gestures(&self.cfg.hand_gestures) {
            let m = format!(
                "{}: {e}",
                self.t("手势设置写入失败", "Could not save gesture settings")
            );
            self.toast(m, false);
        }
    }

    pub fn push_config_with_toast(&mut self) {
        self.push_config();
        let m = self
            .t(
                "画质设置已同步到头显",
                "Quality settings sent to the headset",
            )
            .to_owned();
        self.toast(m, true);
    }

    pub fn set_half_frame_rate(&self) {
        self.send(TrackingControlCmd::SetHalfFrameRate(self.cfg.asw_enabled));
    }

    pub fn push_audio_routing(&self) {
        self.send(TrackingControlCmd::SetAudioRouting {
            keep_pc_output: self.cfg.audio_keep_pc_output,
            keep_pc_mic: self.cfg.audio_keep_pc_mic,
        });
    }

    pub fn push_pch_enabled(&mut self) {
        self.send(TrackingControlCmd::SetPchEnabled(self.cfg.pch_enabled));
        self.push_config();
        self.apply_edge_capture();
    }

    pub fn push_touch_input(&self) {
        if let Some(h) = &self.core.handle {
            h.set_live_config(&self.cfg);
        }
        self.send(TrackingControlCmd::SetTouchInput(self.cfg.desktop_touch));
    }

    pub fn push_sync_layout_to_os(&self) {
        self.send(TrackingControlCmd::SetSyncLayoutToOs(
            self.cfg.sync_layout_to_os,
        ));
    }

    /// Apply VR render settings: live through the server, or straight to the hub and driver
    /// config when no server runs.
    pub fn apply_vr(&self, change: VrChange) {
        if let Some(h) = &self.core.handle {
            h.update_vr_config(&self.cfg);
            return;
        }
        let (w, h) = self.cfg.effective_vr_resolution();
        let fps = self.cfg.effective_vr_fps();
        let dm = self.cfg.effective_dp_mode();
        let hub = &self.core.hub;
        match change {
            VrChange::Resolution => hub.set_render_resolution(w, h),
            VrChange::RefreshRate => hub.set_refresh_rate(fps as f32),
            VrChange::DpMode => {
                hub.set_render_resolution(w, h);
                hub.set_refresh_rate(fps as f32);
                hub.set_dp_mode(dm, self.cfg.dpvr_rotation);
            }
        }
        let _ = write_driver_full_config(w, h, fps, dm, self.cfg.dpvr_rotation);
    }

    pub fn set_vr_resolution(&mut self, w: u32, h: u32, preset: Option<&str>) {
        self.cfg.vr_width = w.clamp(320, 8192) & !1;
        self.cfg.vr_height = h.clamp(320, 8192) & !1;
        if let Some(p) = preset {
            self.cfg.vr_resolution_preset = p.to_owned();
        }
        self.sync_vr_fields();
        self.apply_vr(VrChange::Resolution);
    }

    pub fn clamp_bitrate(&mut self) {
        let max = self.cfg.max_vr_bitrate_kbps();
        if self.cfg.vr_bitrate_kbps > max {
            self.cfg.vr_bitrate_kbps = max;
        }
    }

    // ---- OSC / VRCFT -------------------------------------------------------------------

    pub fn apply_osc(&mut self) {
        match self.osc_target.text.trim().parse::<SocketAddr>() {
            Ok(addr) => {
                self.cfg.osc_target = addr;
                self.core.hub.set_osc_config(self.cfg.osc_enabled, addr);
                self.toast(format!("OSC → {addr}"), true);
            }
            Err(e) => {
                let m = format!("{}: {e}", self.t("OSC 地址无效", "Invalid OSC address"));
                self.toast(m, false);
            }
        }
    }

    pub fn apply_vrcft_eye(&mut self) {
        self.core
            .hub
            .set_vrcft_eye_options(self.cfg.vrcft_eye_options());
    }

    pub fn apply_vrcft_mode(&mut self) {
        self.core.hub.set_vrcft_mode(self.cfg.vrcft_output_mode);
        let m = self
            .t("VRCFT 输出协议已切换", "VRCFT output protocol updated")
            .to_owned();
        self.toast(m, true);
    }

    // ---- Keyboard & mouse sharing ------------------------------------------------------

    /// Turn edge crossing on or off. Saved for later launches; applied now if the server runs.
    pub fn set_edge_capture(&mut self, on: bool) {
        self.cfg.pch_edge_capture = on;
        self.apply_edge_capture();
    }

    /// Choose the edge that moves the cursor into the headset.
    pub fn set_edge(&mut self, edge: PchEdge) {
        if self.cfg.pch_edge == edge {
            return;
        }
        self.cfg.pch_edge = edge;
        if self.cfg.pch_edge_capture {
            self.apply_edge_capture();
        }
    }

    fn apply_edge_capture(&mut self) {
        let Some(h) = &self.core.handle else { return };
        let wayland = std::env::var_os("WAYLAND_DISPLAY").is_some();
        let on = self.cfg.pch_edge_capture && self.cfg.pch_enabled && wayland;
        h.set_edge_capture(on.then_some(self.cfg.pch_edge));
        self.edge_armed = on;
    }

    /// Write the settings once they have stopped changing for a second (or right away
    /// with `now`), skipping demo sessions and unchanged settings.
    pub fn persist_settings(&mut self, now: bool) {
        if self.demo {
            return;
        }
        let cur = crate::settings::Settings::capture(self);
        if self.saved_settings.as_ref() == Some(&cur) {
            self.settings_dirty_since = None;
            return;
        }
        let since = *self.settings_dirty_since.get_or_insert(self.now);
        if now || self.now - since >= 1.0 {
            cur.save();
            self.saved_settings = Some(cur);
            self.settings_dirty_since = None;
        }
    }

    pub fn desktop_video(
        &mut self,
        session_id: u64,
        display_id: String,
        action: DesktopVideoAction,
    ) {
        self.send(TrackingControlCmd::DesktopVideo {
            session_id,
            display_id,
            action,
        });
        let message = match action {
            DesktopVideoAction::Keyframe => self.t("已请求关键帧", "Keyframe requested"),
            DesktopVideoAction::Rebind => self.t(
                "已请求重协商视频流并补发关键帧",
                "Video rebind and keyframe requested",
            ),
            DesktopVideoAction::Restart => {
                self.t("已请求重启本机视频", "Local video restart requested")
            }
            DesktopVideoAction::Refresh => self.t("已请求恢复画面", "Video refresh requested"),
        };
        self.toast(message.to_owned(), true);
    }

    pub fn release_cursor(&self) {
        if let Some(h) = &self.core.handle {
            h.release_edge_cursor();
        }
    }

    pub fn set_pad_active(&mut self, active: bool) {
        self.pad_active = active;
        self.pad_last = (0.0, 0.0);
        self.send(TrackingControlCmd::SetPchActive {
            active,
            show_cursor: active,
        });
    }

    fn pad_event(&self, keycode: i32, down: bool, rel: Option<(f32, f32)>) {
        if let Some(h) = &self.core.handle {
            h.send_pch_input(InputDeviceEvent {
                r#type: InputDeviceType::KInputDeviceMouse as i32,
                keycode,
                down,
                relative: rel.map(|(x, y)| Vector { x, y, z: 0.0 }),
                absolute: None,
            });
        }
    }

    pub fn pad_move(&self, dx: f32, dy: f32) {
        if dx.abs() > 0.2 || dy.abs() > 0.2 {
            self.pad_event(100, false, Some((dx, dy)));
        }
    }

    /// Mouse button `code`: 0 left, 1 right, 2 middle.
    pub fn pad_click(&self, code: i32) {
        self.pad_event(code, true, None);
        self.pad_event(code, false, None);
    }

    pub fn pad_scroll(&self, dy: f32) {
        if dy.abs() > 0.5 {
            self.pad_event(101, false, Some((0.0, dy / 15.0)));
        }
    }

    /// Restart the DP-VR output (or re-announce the DP mode when the HMD never switched its
    /// DP input); the running DP-VR session carries it out.
    pub fn reconnect_dp(&mut self) {
        self.core.hub.request_dp_reconnect();
        let msg = self
            .t(
                "正在重连 DP（DP-VR 运行中才生效）",
                "Reconnecting DP (applies while DP-VR runs)",
            )
            .to_owned();
        self.toast(msg, true);
    }

    /// Remove the persistent "PICO Headset" speaker and microphone devices (they are otherwise
    /// kept so apps never lose them); the next stream creates them again.
    pub fn remove_headset_audio_devices(&self) {
        let tx = self.core.tx.clone();
        let zh = self.lang == crate::state::Lang::Zh;
        self.core.rt.spawn(async move {
            let n = pico_connect_linux::media::audio::remove_headset_devices().await;
            let msg = if zh {
                format!("已移除 {n} 个头显音频设备")
            } else {
                format!("Removed {n} headset audio device(s)")
            };
            let _ = tx.send(Event::Toast(msg, true));
        });
    }

    pub fn refresh_vrcft(&mut self) {
        self.core.hub.request_osc_refresh();
        let msg = self
            .t(
                "正在重新查找 VRChat OSCQuery（结果见日志）",
                "Looking for VRChat OSCQuery again (see the log)",
            )
            .to_owned();
        self.toast(msg, true);
    }

    // ---- Displays ----------------------------------------------------------------------

    pub fn rescan_displays(&self) {
        let tx = self.core.tx.clone();
        let mgr = self.core.handle.as_ref().map(|h| h.vdisp_mgr.clone());
        let done = self
            .t("显示器列表已刷新", "Display list refreshed")
            .to_owned();
        self.core.rt.spawn(async move {
            let mut displays = tokio::task::spawn_blocking(detect_displays)
                .await
                .unwrap_or_default();
            if let Some(mgr) = mgr {
                for (v, _) in mgr.list_virtual_displays().await {
                    if !displays.iter().any(|d| d.display_id == v.display_id) {
                        displays.push(v);
                    }
                }
            }
            let _ = tx.send(Event::Displays(displays));
            let _ = tx.send(Event::Toast(done, true));
        });
    }

    /// Show the system dialog to choose which monitors the headset may stream.
    pub fn reselect_monitors(&mut self) {
        let Some(mgr) = self.core.handle.as_ref().map(|h| h.vdisp_mgr.clone()) else {
            let m = self.t("请先启动服务", "Start the service first").to_owned();
            self.toast(m, false);
            return;
        };
        let tx = self.core.tx.clone();
        let (ok_zh, ok_en) = ("已更新共享的显示器", "Shared monitors updated");
        let fail = self
            .t("未更改共享的显示器", "Shared monitors unchanged")
            .to_owned();
        let ok = self.t(ok_zh, ok_en).to_owned();
        self.core.rt.spawn(async move {
            let displays = tokio::task::spawn_blocking(detect_displays)
                .await
                .unwrap_or_default();
            match mgr.reselect_physical_monitors(displays).await {
                Ok(ids) => {
                    let _ = tx.send(Event::Toast(format!("{ok}: {}", ids.join(", ")), true));
                }
                Err(e) => {
                    let _ = tx.send(Event::Toast(format!("{fail} ({e})"), false));
                }
            }
        });
    }

    pub fn sync_layout_to_hmd(&mut self) {
        if self.core.handle.is_some() {
            self.send(TrackingControlCmd::UpdateDisplayLayout(
                self.displays_edit.clone(),
            ));
            let m = self
                .t(
                    "显示器布局已同步到头显",
                    "Display layout sent to the headset",
                )
                .to_owned();
            self.toast(m, true);
        }
    }

    pub fn apply_layout_to_os(&self) {
        let tx = self.core.tx.clone();
        let displays = self.displays_edit.clone();
        self.core.rt.spawn_blocking(move || {
            let ev = match apply_os_display_layout(&displays) {
                Ok(msg) => Event::Toast(msg, true),
                Err(e) => Event::Toast(format!("{e}"), false),
            };
            let _ = tx.send(ev);
        });
    }

    pub fn create_virtual_display(&mut self) {
        let Some(h) = &self.core.handle else { return };
        let mgr = h.vdisp_mgr.clone();
        let status = Arc::clone(&self.core.status);
        let cmd_tx = h.tracking_cmd_tx.clone();
        self.core.rt.spawn(async move {
            if let Ok(mut g) = status.write() {
                g.portal_dialog_active = true;
            }
            let _ = cmd_tx.send(TrackingControlCmd::ReleasePchCapture { cursor_pos: None });
            let res = mgr.create_virtual_display(1920, 1080, 60).await;
            if let Ok(mut g) = status.write() {
                g.portal_dialog_active = false;
                match res {
                    Ok((info, node)) => {
                        g.displays.push(info.clone());
                        g.displays_revision = g.displays_revision.wrapping_add(1);
                        g.push_log(format!(
                            "Created virtual display {} (PipeWire node={node:?})",
                            info.display_name
                        ));
                        let _ = cmd_tx
                            .send(TrackingControlCmd::UpdateDisplayLayout(g.displays.clone()));
                    }
                    Err(e) => g.push_log(format!("Failed to create virtual display: {e}")),
                }
            }
        });
        let m = self
            .t("正在创建虚拟显示器", "Creating a virtual display")
            .to_owned();
        self.toast(m, true);
    }

    pub fn close_virtual_display(&self, id: String) {
        let Some(h) = &self.core.handle else { return };
        let mgr = h.vdisp_mgr.clone();
        let status = Arc::clone(&self.core.status);
        let cmd_tx = h.tracking_cmd_tx.clone();
        self.core.rt.spawn(async move {
            mgr.close_virtual_display(&id).await;
            if let Ok(mut g) = status.write() {
                g.displays.retain(|d| d.display_id != id);
                g.displays_revision = g.displays_revision.wrapping_add(1);
                g.push_log(format!("Closed virtual display {id}"));
                let _ = cmd_tx.send(TrackingControlCmd::UpdateDisplayLayout(g.displays.clone()));
            }
        });
    }

    // ---- SteamVR -----------------------------------------------------------------------

    pub fn poll_steamvr(&mut self) {
        if self.demo {
            return;
        }
        if self.steamvr_inflight {
            self.steamvr_repoll = true;
            return;
        }
        self.steamvr_inflight = true;
        self.last_steamvr_poll = self.now;
        let tx = self.core.tx.clone();
        self.core.rt.spawn_blocking(move || {
            let _ = tx.send(Event::SteamVrLogs(
                pico_connect_linux::vr::steamvr_logs::read_steamvr_logs(),
            ));
            let _ = tx.send(Event::SteamVr(inspect_steamvr_status()));
        });
    }

    pub fn install_steamvr(&mut self, vk_layer: bool) {
        let (w, h) = self.cfg.effective_vr_resolution();
        let (fps, dm, rot) = (
            self.cfg.effective_vr_fps(),
            self.cfg.effective_dp_mode(),
            self.cfg.dpvr_rotation,
        );
        let tx = self.core.tx.clone();
        self.core.rt.spawn_blocking(move || {
            let _ = write_driver_full_config(w, h, fps, dm, rot);
            let ev = match install_and_register_steamvr(vk_layer) {
                Ok(msg) => Event::Toast(msg, true),
                Err(e) => Event::Toast(format!("{e}"), false),
            };
            let _ = tx.send(ev);
            let _ = tx.send(Event::SteamVr(inspect_steamvr_status()));
        });
    }

    pub fn unregister_steamvr(&self) {
        let tx = self.core.tx.clone();
        self.core.rt.spawn_blocking(move || {
            let ev = match unregister_steamvr() {
                Ok(msg) => Event::Toast(msg, true),
                Err(e) => Event::Toast(format!("{e}"), false),
            };
            let _ = tx.send(ev);
            let _ = tx.send(Event::SteamVr(inspect_steamvr_status()));
        });
    }

    pub fn launch_steamvr(&self) {
        let tx = self.core.tx.clone();
        let ok = self.t("SteamVR 正在启动", "Launching SteamVR").to_owned();
        self.core.rt.spawn_blocking(move || {
            let ev = match launch_steamvr() {
                Ok(()) => Event::Toast(ok, true),
                Err(e) => Event::Toast(format!("{e}"), false),
            };
            let _ = tx.send(ev);
        });
    }

    /// Whether "Restart Steam" is waiting for its confirming second press.
    pub fn steam_restart_armed(&self) -> bool {
        self.steam_restart_armed_at
            .is_some_and(|t| self.now - t < STEAM_RESTART_CONFIRM_SECS)
    }

    pub fn restart_steamvr(&mut self) {
        if self.steam_restarting {
            return;
        }
        self.steam_restarting = true;
        self.toast(
            self.t("正在重启 SteamVR…", "Restarting SteamVR…")
                .to_owned(),
            true,
        );
        let tx = self.core.tx.clone();
        let zh = self.lang == crate::state::Lang::Zh;
        self.core.rt.spawn_blocking(move || {
            let ev = match steam_control::restart_steamvr() {
                Ok(st) => Event::SteamRestarted(restart_message(zh, "SteamVR", st), true),
                Err(e) => Event::SteamRestarted(format!("{e:#}"), false),
            };
            let _ = tx.send(ev);
        });
    }

    /// First press arms, a second press within a few seconds restarts Steam (it closes games).
    pub fn restart_steam(&mut self) {
        if self.steam_restarting {
            return;
        }
        if !self.steam_restart_armed() {
            self.steam_restart_armed_at = Some(self.now);
            return;
        }
        self.steam_restart_armed_at = None;
        self.steam_restarting = true;
        self.toast(
            self.t(
                "正在重启 Steam，卡死时最多等 20 秒再强制结束…",
                "Restarting Steam; a hung Steam is killed after 20 s…",
            )
            .to_owned(),
            true,
        );
        let tx = self.core.tx.clone();
        let zh = self.lang == crate::state::Lang::Zh;
        self.core.rt.spawn_blocking(move || {
            let ev = match steam_control::restart_steam() {
                Ok(st) => Event::SteamRestarted(restart_message(zh, "Steam", st), true),
                Err(e) => Event::SteamRestarted(format!("{e:#}"), false),
            };
            let _ = tx.send(ev);
        });
    }

    pub fn test_haptic(&mut self, left: bool) {
        let Some(h) = &self.core.handle else { return };
        let side = if left {
            SideType::KSideLeft
        } else {
            SideType::KSideRight
        };
        h.trigger_test_haptic(side as i32, 0.7, 0.25);
        let m = if left {
            self.t("左手柄已振动", "Left controller pulsed")
        } else {
            self.t("右手柄已振动", "Right controller pulsed")
        };
        let m = m.to_owned();
        self.toast(m, true);
    }

    // ---- Per-frame ---------------------------------------------------------------------

    /// Pull live state and background results. Runs at the start of every frame.
    pub fn tick(&mut self, now: f64) {
        self.now = now;
        while let Ok(ev) = self.core.rx.try_recv() {
            match ev {
                Event::SteamVr(st) => {
                    self.steamvr = st;
                    self.steamvr_inflight = false;
                    if std::mem::take(&mut self.steamvr_repoll) {
                        self.poll_steamvr();
                    }
                }
                Event::SteamVrLogs(logs) => self.steamvr_logs = logs,
                Event::Displays(d) => {
                    let mut rev = self.displays_rev;
                    if let Ok(mut g) = self.core.status.write() {
                        g.displays = d.clone();
                        g.displays_revision = g.displays_revision.wrapping_add(1);
                        rev = g.displays_revision;
                    }
                    self.set_displays(d, rev);
                }
                Event::Toast(msg, ok) => self.toast(msg, ok),
                Event::SteamRestarted(msg, ok) => {
                    self.steam_restarting = false;
                    self.toast(msg, ok);
                    self.poll_steamvr();
                }
            }
        }
        if !self.demo {
            if let Ok(g) = self.core.status.read() {
                self.st = g.clone();
            }
            self.vr = self.core.hub.snapshot();
            self.captured = self
                .core
                .hub
                .steamvr_frames_captured
                .load(Ordering::Relaxed);
        }
        if self.st.displays_revision != self.displays_rev {
            self.set_displays(self.st.displays.clone(), self.st.displays_revision);
        }
        self.edge_armed = self
            .core
            .handle
            .as_ref()
            .is_some_and(|h| h.edge_capture_active());
        if self.pad_active && self.page != crate::state::Page::Desktop {
            self.set_pad_active(false);
        }
        if self.page == crate::state::Page::SteamVr
            && self.now - self.last_steamvr_poll > STEAMVR_POLL_SECS
        {
            self.poll_steamvr();
        }
        if self
            .toast
            .as_ref()
            .is_some_and(|t| self.now - t.at >= TOAST_SECS)
        {
            self.toast = None;
        }
        self.clamp_bitrate();
        self.persist_settings(false);
    }
}

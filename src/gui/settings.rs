//! GUI settings kept across launches in `$XDG_CONFIG_HOME/pico-connect-linux/gui.json`.
//!
//! Every frame the GUI compares a [`Settings`] snapshot with the last one written and saves
//! it shortly after it stops changing, so no control needs its own save call. Missing or
//! unknown fields fall back to the defaults, so older and newer files both load.

use std::net::SocketAddr;
use std::path::PathBuf;

use serde::{Deserialize, Serialize};

use pico_connect_linux::desktop::pch_portal::PchEdge;
use pico_connect_linux::headset::ProtocolMode;
use pico_connect_linux::media::encoder::{CaptureSource, EncoderBackend};
use pico_connect_linux::proto::ps_rpc::package_config::PackageType;
use pico_connect_linux::proto::ps_rpc::video_codec_config::VideoCodecType;
use pico_connect_linux::session::ServerConfig;
use pico_connect_linux::vr::face_tracking::{FaceTrackingMode, VrcftOutputMode};
use pico_connect_linux::vr::session::VrFrameSource;
use pico_connect_linux::vr::steamvr_install::HandGestures;

use crate::state::{DEFAULT_PORT, Gui, Lang};

#[derive(Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub lang: Option<String>,
    // Host
    pub device_name: String,
    pub device_os_type: String,
    pub port: u16,
    pub usb: bool,
    pub protocol: ProtocolMode,
    // Encoding and streaming
    pub codec: i32,
    pub bit_depth_10: bool,
    pub encoder_backend: EncoderBackend,
    pub package_type: i32,
    pub capture_source: CaptureSource,
    pub desktop_fps: u32,
    pub pipewire_hide_cursor: bool,
    /// Stored under a new key: it used to be the bitrate for a headset request without one
    /// and is now a ceiling, so old values (often the old 30 Mbps default) are not reused.
    #[serde(rename = "desktop_bitrate_max_kbps")]
    pub desktop_bitrate_kbps: u32,
    pub desktop_bitrate_unlock: bool,
    pub vr_width: u32,
    pub vr_height: u32,
    pub vr_fps: u32,
    pub vr_bitrate_kbps: u32,
    pub vr_resolution_preset: String,
    pub vr_frame_source: VrFrameSource,
    // Picture
    pub asw_enabled: bool,
    pub stream_live_gaze: bool,
    pub super_resolution: bool,
    pub auto_bitrate: bool,
    pub frame_buffer: bool,
    pub performance_panel: bool,
    pub sharpen_rate: u32,
    pub desktop_sharpen_rate: u32,
    pub desktop_mipmap_bias: f64,
    pub gamma: f32,
    pub color_mode: String,
    // Audio
    pub audio_keep_pc_output: bool,
    pub audio_keep_pc_mic: bool,
    // Desktop and input
    pub pch_enabled: bool,
    pub sync_layout_to_os: bool,
    pub desktop_touch: bool,
    pub edge_capture: bool,
    pub edge: PchEdge,
    // DP-VR
    pub dpvr_mode: bool,
    pub dpvr_clarity_mode: u32,
    pub dpvr_rotation: u32,
    // Face, eyes, hands
    pub face_tracking: bool,
    pub face_tracking_mode: FaceTrackingMode,
    pub eye_tracking: bool,
    pub hand_tracking: bool,
    pub hand_gestures: HandGestures,
    pub vrcft_output_mode: VrcftOutputMode,
    pub vrcft_eye_range_deg: f32,
    pub vrcft_eye_sync: bool,
    pub osc_enabled: bool,
    pub osc_target: String,
}

impl Default for Settings {
    fn default() -> Self {
        Settings::capture_config(&ServerConfig::default(), None, DEFAULT_PORT, true)
    }
}

fn path() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join("pico-connect-linux").join("gui.json"))
}

impl Settings {
    fn capture_config(c: &ServerConfig, lang: Option<Lang>, port: u16, usb: bool) -> Self {
        Settings {
            lang: lang.map(|l| if l == Lang::Zh { "zh" } else { "en" }.to_owned()),
            device_name: c.device_name.clone(),
            device_os_type: c.device_os_type.clone(),
            port,
            usb,
            protocol: c.protocol,
            codec: c.codec as i32,
            bit_depth_10: c.bit_depth_10,
            encoder_backend: c.encoder_backend,
            package_type: c.package_type as i32,
            capture_source: c.capture_source,
            desktop_fps: c.desktop_fps,
            pipewire_hide_cursor: c.pipewire_hide_cursor,
            desktop_bitrate_kbps: c.desktop_bitrate_kbps,
            desktop_bitrate_unlock: c.desktop_bitrate_unlock,
            vr_width: c.vr_width,
            vr_height: c.vr_height,
            vr_fps: c.vr_fps,
            vr_bitrate_kbps: c.vr_bitrate_kbps,
            vr_resolution_preset: c.vr_resolution_preset.clone(),
            vr_frame_source: c.vr_frame_source,
            asw_enabled: c.asw_enabled,
            stream_live_gaze: c.stream_live_gaze,
            super_resolution: c.super_resolution,
            auto_bitrate: c.auto_bitrate,
            frame_buffer: c.frame_buffer,
            performance_panel: c.performance_panel,
            sharpen_rate: c.sharpen_rate,
            desktop_sharpen_rate: c.desktop_sharpen_rate,
            desktop_mipmap_bias: c.desktop_mipmap_bias,
            gamma: c.gamma,
            color_mode: c.color_mode.clone(),
            audio_keep_pc_output: c.audio_keep_pc_output,
            audio_keep_pc_mic: c.audio_keep_pc_mic,
            pch_enabled: c.pch_enabled,
            sync_layout_to_os: c.sync_layout_to_os,
            desktop_touch: c.desktop_touch,
            edge_capture: c.pch_edge_capture,
            edge: c.pch_edge,
            dpvr_mode: c.dpvr_mode,
            dpvr_clarity_mode: c.dpvr_clarity_mode,
            dpvr_rotation: c.dpvr_rotation,
            face_tracking: c.enable_face_tracking,
            face_tracking_mode: c.face_tracking_mode,
            eye_tracking: c.enable_eye_tracking,
            hand_tracking: c.enable_hand_tracking,
            hand_gestures: c.hand_gestures,
            vrcft_output_mode: c.vrcft_output_mode,
            vrcft_eye_range_deg: c.vrcft_eye_range_deg,
            vrcft_eye_sync: c.vrcft_eye_sync,
            osc_enabled: c.osc_enabled,
            osc_target: c.osc_target.to_string(),
        }
    }

    /// The settings the GUI currently shows.
    pub fn capture(g: &Gui) -> Self {
        Settings::capture_config(&g.cfg, Some(g.lang), g.bind_port, g.enable_usb)
    }

    /// Put these settings into the GUI (before the server starts).
    pub fn apply(&self, g: &mut Gui) {
        let d = ServerConfig::default();
        let c = &mut g.cfg;
        c.protocol = self.protocol;
        c.device_name = self.device_name.clone();
        c.device_os_type = self.device_os_type.clone();
        c.codec = VideoCodecType::try_from(self.codec).unwrap_or(d.codec);
        c.bit_depth_10 = self.bit_depth_10;
        c.encoder_backend = self.encoder_backend;
        c.package_type = PackageType::try_from(self.package_type).unwrap_or(d.package_type);
        c.capture_source = self.capture_source;
        c.desktop_fps = self.desktop_fps.clamp(30, 120);
        c.pipewire_hide_cursor = self.pipewire_hide_cursor;
        c.desktop_bitrate_kbps = self.desktop_bitrate_kbps.clamp(
            5_000,
            pico_connect_linux::session::DESKTOP_UNLOCKED_MAX_KBPS,
        );
        c.desktop_bitrate_unlock = self.desktop_bitrate_unlock;
        c.vr_width = self.vr_width.clamp(320, 8192) & !1;
        c.vr_height = self.vr_height.clamp(320, 8192) & !1;
        c.vr_fps = self.vr_fps;
        c.vr_bitrate_kbps = self.vr_bitrate_kbps.max(20_000);
        c.vr_resolution_preset = self.vr_resolution_preset.clone();
        c.vr_frame_source = self.vr_frame_source;
        c.asw_enabled = self.asw_enabled;
        c.stream_live_gaze = self.stream_live_gaze;
        c.super_resolution = self.super_resolution;
        c.auto_bitrate = self.auto_bitrate;
        c.frame_buffer = self.frame_buffer;
        c.performance_panel = self.performance_panel;
        c.sharpen_rate = self.sharpen_rate.min(100);
        c.desktop_sharpen_rate = self.desktop_sharpen_rate.min(100);
        c.desktop_mipmap_bias =
            pico_connect_linux::session::desktop_mipmap_bias(self.desktop_mipmap_bias);
        c.gamma = if self.gamma.is_finite() {
            self.gamma.clamp(0.5, 1.5)
        } else {
            d.gamma
        };
        c.color_mode = self.color_mode.clone();
        c.audio_keep_pc_output = self.audio_keep_pc_output;
        c.audio_keep_pc_mic = self.audio_keep_pc_mic;
        c.pch_enabled = self.pch_enabled;
        c.sync_layout_to_os = self.sync_layout_to_os;
        c.desktop_touch = self.desktop_touch;
        c.pch_edge_capture = self.edge_capture;
        c.pch_edge = self.edge;
        c.dpvr_mode = self.dpvr_mode;
        c.dpvr_clarity_mode = self.dpvr_clarity_mode.clamp(1, 3);
        c.dpvr_rotation = self.dpvr_rotation.min(3);
        c.enable_face_tracking = self.face_tracking;
        c.face_tracking_mode = self.face_tracking_mode;
        c.enable_eye_tracking = self.eye_tracking;
        c.enable_hand_tracking = self.hand_tracking;
        c.hand_gestures = self.hand_gestures;
        c.vrcft_output_mode = self.vrcft_output_mode;
        c.vrcft_eye_range_deg = self.vrcft_eye_range_deg.clamp(0.0, 90.0);
        c.vrcft_eye_sync = self.vrcft_eye_sync;
        c.osc_enabled = self.osc_enabled;
        c.osc_target = self
            .osc_target
            .parse::<SocketAddr>()
            .unwrap_or(d.osc_target);
        g.clamp_bitrate();

        g.bind_port = self.port;
        g.enable_usb = self.usb;
        match self.lang.as_deref() {
            Some("zh") => g.lang = Lang::Zh,
            Some("en") => g.lang = Lang::En,
            _ => {}
        }
        g.sync_fields();
    }

    pub fn load() -> Option<Self> {
        let bytes = std::fs::read(path()?).ok()?;
        match serde_json::from_slice(&bytes) {
            Ok(s) => Some(s),
            Err(e) => {
                tracing::warn!("ignoring unreadable GUI settings: {e}");
                None
            }
        }
    }

    pub fn save(&self) {
        let Some(p) = path() else { return };
        let res = p
            .parent()
            .map_or(Ok(()), std::fs::create_dir_all)
            .and_then(|_| std::fs::write(&p, serde_json::to_vec_pretty(self).unwrap_or_default()));
        if let Err(e) = res {
            tracing::warn!(path = %p.display(), "failed to save GUI settings: {e}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_through_json() {
        let s = Settings {
            protocol: ProtocolMode::Connect10,
            edge: PchEdge::Left,
            desktop_mipmap_bias: -0.83,
            pipewire_hide_cursor: true,
            face_tracking_mode: FaceTrackingMode::LipsOnly,
            capture_source: CaptureSource::PipeWire,
            codec: VideoCodecType::KAv1 as i32,
            ..Default::default()
        };
        let json = serde_json::to_string(&s).unwrap();
        assert!(json.contains("\"edge\":\"left\""));
        assert!(json.contains("\"capture_source\":\"pipe_wire\""));
        assert!(serde_json::from_str::<Settings>(&json).unwrap() == s);
    }

    #[test]
    fn partial_or_unknown_fields_fall_back_to_defaults() {
        let s: Settings = serde_json::from_str(r#"{"vr_fps": 120, "future_option": 1}"#).unwrap();
        assert_eq!(s.vr_fps, 120);
        assert_eq!(s.protocol, ProtocolMode::Auto);
        assert_eq!(s.desktop_mipmap_bias, -0.25);
        assert!(!s.pipewire_hide_cursor);
        assert!(s.edge_capture);
        assert_eq!(s.edge, PchEdge::All);
        assert!(serde_json::from_str::<Settings>(r#"{"edge": "diagonal"}"#).is_err());
    }

    #[test]
    fn old_desktop_bitrate_is_not_reused_as_the_ceiling() {
        let old: Settings = serde_json::from_str(r#"{"desktop_bitrate_kbps": 30000}"#).unwrap();
        assert_eq!(old.desktop_bitrate_kbps, 60_000);
        let new: Settings = serde_json::from_str(r#"{"desktop_bitrate_max_kbps": 20000}"#).unwrap();
        assert_eq!(new.desktop_bitrate_kbps, 20_000);
    }
}

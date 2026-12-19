//! VR Streaming engine (SteamVR / OpenXR mode) + real-time 6DoF, Face & Eye Tracking hub.
//!
//! Supports BOTH:
//! - Live SteamVR game frames captured via our ALVR-style Vulkan layer (`vr-frames.shm`)
//! - Procedural 6DoF-reactive 3D stereo test scene (automatic fallback when SteamVR isn't presenting)
//! - PICO Face Tracking (`FacialSimulationDataEvent`) + Eye Tracking (`EyeTrackingDataEvent`)
//!   with built-in VRChat OSC (`127.0.0.1:9000`) forwarder!

use std::net::SocketAddr;
use std::os::unix::fs::MetadataExt;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

use bytes::Bytes;
use serde::Serialize;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::UnixListener;
use tokio::sync::{Notify, broadcast, mpsc, watch};
use tracing::{debug, info, trace, warn};

use crate::media::dynamic_packet::{
    DynamicExtension, PicoDynamicHeader, PoseHeader, VideoPacketFormat,
    serialize_dynamic_extension_packet,
};
use crate::media::encoder::{VideoEncoderConfig, annexb_is_keyframe, spawn_raw_frame_encoder};
use crate::proto::ps_rpc::package_config::PackageType;
use crate::proto::ps_rpc::{
    ControllerButtonEvent, ControllerStateEvent, DeviceBatteryVolumesEvent, DevicePose,
    DevicePoseEvent, DeviceType, EyeTrackingDataEvent, FacialSimulationDataEvent, FovChangedEvent,
    HandJointLocations, HandJointLocationsEvent, IpdChangedEvent, SideType, ViewLocationsEvent,
};
use crate::stream_clock::{FrameTiming, StreamTiming, now_ns};
use crate::transport::tcp::PeerSender;
use crate::vr::face_tracking::{
    EyeTrackingSnapshot, FaceTrackingSnapshot, OscFaceForwarder, OscQueryDiscoveryState,
    VrcftOutputMode, spawn_vrcft_oscquery_service,
};
use crate::vr::steamvr_bridge::{
    ENCODED_MAGIC, EncodedEyePacketHeader, SteamVrShmReader, encoded_socket_path,
};

// Older installed drivers can still supply Unix capture or codec timestamps.
// Never mix those with the host monotonic clock or rewrite headset pose time.
fn pose_timestamp_ns(format: VideoPacketFormat, pose: i64, capture: i64) -> i64 {
    if pose > 0 {
        pose
    } else if format == VideoPacketFormat::Pico4Dynamic {
        // Connect 10.6 compares this field with its own uptime, not the PC's.
        0
    } else {
        capture
    }
}

fn host_capture_ns(capture: i64, received: i64) -> i64 {
    if (1..=received).contains(&capture) {
        capture
    } else {
        received
    }
}

fn host_encode_ms(start: i64, finish: i64, capture_ns: i64, received_ns: i64) -> (i64, i64) {
    let capture = capture_ns / 1_000_000;
    let received = received_ns / 1_000_000;
    if capture <= start && start <= finish && finish <= received {
        (start, finish)
    } else {
        // The old NVENC bridge measured encode time with system_clock. Keep
        // the duration when plausible, anchored at the pre-encode capture.
        let elapsed = finish
            .checked_sub(start)
            .filter(|d| *d >= 0 && *d <= received - capture);
        (capture, capture + elapsed.unwrap_or(0))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VrFrameSource {
    /// Use live SteamVR Vulkan capture frames whenever available, else render 6DoF test scene.
    Auto,
    /// Only stream SteamVR Vulkan capture frames.
    SteamVrOnly,
    /// Always render built-in 6DoF-reactive 3D test scene.
    TestScene,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct PoseSnapshot {
    pub active: bool,
    pub timestamp_ns: i64,
    #[serde(skip)]
    pub last_updated: Option<Instant>,
    pub position: [f32; 3],
    pub orientation: [f32; 4], // x, y, z, w
    pub linear_velocity: [f32; 3],
    /// Linear acceleration (m/s^2); SteamVR uses it for prediction like the official driver.
    pub linear_acceleration: [f32; 3],
    pub angular_velocity: [f32; 3],
    pub location_flags: u64,
}

const CONTROLLER_STALE_TIMEOUT: Duration = Duration::from_millis(500);

impl PoseSnapshot {
    pub fn expire_if_stale(&mut self, now: Instant) -> bool {
        if self.active {
            let stale = self
                .last_updated
                .map(|t| now.saturating_duration_since(t) > CONTROLLER_STALE_TIMEOUT)
                .unwrap_or(true);
            if stale {
                self.active = false;
                self.last_updated = None;
                return true;
            }
        }
        false
    }
}

impl From<&DevicePose> for PoseSnapshot {
    fn from(p: &DevicePose) -> Self {
        let pos = p.position.as_ref();
        let rot = p.rotation.as_ref();
        let lin = p.linear.as_ref().and_then(|m| m.velocity.as_ref());
        let ang = p.angular.as_ref().and_then(|m| m.velocity.as_ref());
        let lin_acc = p.linear.as_ref().and_then(|m| m.acceleration.as_ref());
        Self {
            active: p.active,
            timestamp_ns: p.timestamp_ns,
            last_updated: p.active.then(Instant::now),
            position: pos.map(|v| [v.x, v.y, v.z]).unwrap_or([0.0; 3]),
            orientation: rot
                .map(|q| [q.x, q.y, q.z, q.w])
                .unwrap_or([0.0, 0.0, 0.0, 1.0]),
            linear_velocity: lin.map(|v| [v.x, v.y, v.z]).unwrap_or([0.0; 3]),
            linear_acceleration: lin_acc.map(|v| [v.x, v.y, v.z]).unwrap_or([0.0; 3]),
            angular_velocity: ang.map(|v| [v.x, v.y, v.z]).unwrap_or([0.0; 3]),
            location_flags: p.location_flags,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct ControllerSnapshot {
    pub active: bool,
    pub state_bitmask: u32,
    pub joystick_x: f32,
    pub joystick_y: f32,
    pub trigger: f32,
    pub grip: f32,
    /// 0..=100, or -1 when no valid reading has arrived (or the controller is off).
    pub battery_percent: i32,
}

impl Default for ControllerSnapshot {
    fn default() -> Self {
        Self {
            active: false,
            state_bitmask: 0,
            joystick_x: 0.0,
            joystick_y: 0.0,
            trigger: 0.0,
            grip: 0.0,
            battery_percent: -1,
        }
    }
}

/// A battery reading from the headset: valid only for an active device and 0..=100.
fn battery_reading(active: bool, percent: i32) -> i32 {
    if active && (0..=100).contains(&percent) {
        percent
    } else {
        -1
    }
}

impl ControllerSnapshot {
    pub fn clear_inputs(&mut self) {
        self.active = false;
        self.state_bitmask = 0;
        self.joystick_x = 0.0;
        self.joystick_y = 0.0;
        self.trigger = 0.0;
        self.grip = 0.0;
    }
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct FovSnapshot {
    pub left: f32,
    pub right: f32,
    pub up: f32,
    pub down: f32,
}

pub const HAND_JOINT_COUNT: usize = 26;

#[inline]
fn sanitize_finite(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}

#[inline]
fn sanitize_unit01(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

#[inline]
fn sanitize_quat(q: [f32; 4]) -> [f32; 4] {
    let x = sanitize_finite(q[0]);
    let y = sanitize_finite(q[1]);
    let z = sanitize_finite(q[2]);
    let w = sanitize_finite(q[3]);
    let n2 = x * x + y * y + z * z + w * w;
    if !n2.is_finite() || n2 < 1e-8 {
        [0.0, 0.0, 0.0, 1.0]
    } else {
        let inv = n2.sqrt().recip();
        [x * inv, y * inv, z * inv, w * inv]
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct HandJointPose {
    pub valid: bool,
    pub pos: [f32; 3],
    pub rot: [f32; 4], // x, y, z, w
    pub radius: f32,
}

impl Default for HandJointPose {
    fn default() -> Self {
        Self {
            valid: false,
            pos: [0.0; 3],
            rot: [0.0, 0.0, 0.0, 1.0],
            radius: 0.0,
        }
    }
}

/// Decoded PICO / OpenXR `XR_EXT_hand_tracking` 26-joint hand snapshot + aim & pinch/grasp state.
#[derive(Debug, Clone, Serialize)]
pub struct HandSnapshot {
    pub active: bool,
    pub timestamp_ns: i64,
    #[serde(skip)]
    pub last_updated: Option<Instant>,
    pub joints: [HandJointPose; HAND_JOINT_COUNT],
    pub aim_valid: bool,
    pub aim_pos: [f32; 3],
    pub aim_rot: [f32; 4], // x, y, z, w
    pub pinch_index: f32,
    pub pinch_middle: f32,
    pub pinch_ring: f32,
    pub pinch_little: f32,
    pub click_strength: f32,
    pub grasp_value: f32,
    pub poke_active: bool,
    pub menu_pressed: bool,
}

impl Default for HandSnapshot {
    fn default() -> Self {
        Self {
            active: false,
            timestamp_ns: 0,
            last_updated: None,
            joints: [HandJointPose::default(); HAND_JOINT_COUNT],
            aim_valid: false,
            aim_pos: [0.0; 3],
            aim_rot: [0.0, 0.0, 0.0, 1.0],
            pinch_index: 0.0,
            pinch_middle: 0.0,
            pinch_ring: 0.0,
            pinch_little: 0.0,
            click_strength: 0.0,
            grasp_value: 0.0,
            poke_active: false,
            menu_pressed: false,
        }
    }
}

const HAND_STALE_TIMEOUT: Duration = Duration::from_millis(500);

impl HandSnapshot {
    pub fn valid_joint_count(&self) -> usize {
        self.joints.iter().filter(|j| j.valid).count()
    }

    pub fn clear_active(&mut self) {
        self.active = false;
        self.last_updated = None;
        self.aim_valid = false;
        self.pinch_index = 0.0;
        self.pinch_middle = 0.0;
        self.pinch_ring = 0.0;
        self.pinch_little = 0.0;
        self.click_strength = 0.0;
        self.grasp_value = 0.0;
        self.poke_active = false;
        self.menu_pressed = false;
        self.joints = [HandJointPose::default(); HAND_JOINT_COUNT];
    }

    pub fn expire_if_stale(&mut self, now: Instant) {
        if self.active {
            let stale = self
                .last_updated
                .map(|t| now.saturating_duration_since(t) > HAND_STALE_TIMEOUT)
                .unwrap_or(true);
            if stale {
                self.clear_active();
            }
        }
    }

    pub fn update_from_proto(&mut self, h: &HandJointLocations) {
        self.timestamp_ns = h.timestamp_ns;
        if !h.is_active {
            self.clear_active();
            return;
        }

        self.active = true;
        self.last_updated = Some(Instant::now());
        self.joints = [HandJointPose::default(); HAND_JOINT_COUNT];

        // OpenXR XR_SPACE_LOCATION_POSITION_VALID_BIT (2) | ORIENTATION_VALID_BIT (1).
        // If any joint carries non-zero flags, require both bits so occluded joints (flags == 0)
        // never spike to origin (0, 0, 0). Only if all joints omit flags fall back to non-zero pos.
        let any_flags = h.joint_locations.iter().any(|j| j.location_flags != 0);
        for (i, j) in h.joint_locations.iter().take(HAND_JOINT_COUNT).enumerate() {
            let Some(pose) = &j.pose else { continue };
            let pos = pose
                .position
                .as_ref()
                .map(|v| {
                    [
                        sanitize_finite(v.x),
                        sanitize_finite(v.y),
                        sanitize_finite(v.z),
                    ]
                })
                .unwrap_or([0.0; 3]);
            let rot = pose
                .orientation
                .as_ref()
                .map(|q| sanitize_quat([q.x, q.y, q.z, q.w]))
                .unwrap_or([0.0, 0.0, 0.0, 1.0]);
            let valid = if any_flags {
                (j.location_flags & 0x3) == 0x3
            } else {
                pos[0].abs() + pos[1].abs() + pos[2].abs() > 1e-6
            };
            self.joints[i] = HandJointPose {
                valid,
                pos,
                rot,
                radius: sanitize_finite(j.radius).max(0.0),
            };
        }

        self.aim_valid = false;
        self.pinch_index = 0.0;
        self.pinch_middle = 0.0;
        self.pinch_ring = 0.0;
        self.pinch_little = 0.0;
        self.click_strength = 0.0;
        self.grasp_value = 0.0;
        self.poke_active = false;
        self.menu_pressed = false;

        if let Some(aim) = &h.aim_state {
            self.pinch_index = sanitize_unit01(aim.pinch_strength_index);
            self.pinch_middle = sanitize_unit01(aim.pinch_strength_middle);
            self.pinch_ring = sanitize_unit01(aim.pinch_strength_ring);
            self.pinch_little = sanitize_unit01(aim.pinch_strength_little);
            self.click_strength = sanitize_unit01(aim.click_strength);
            // OpenXR XR_FB_hand_tracking_aim status bitmask:
            // 0x04=INDEX_PINCHING, 0x08=MIDDLE_PINCHING, 0x10=RING_PINCHING,
            // 0x20=LITTLE_PINCHING, 0x100=MENU_PRESSED.
            if (aim.status & 0x04) != 0 {
                self.pinch_index = 1.0;
                self.click_strength = 1.0;
            }
            if (aim.status & 0x08) != 0 {
                self.pinch_middle = 1.0;
            }
            if (aim.status & 0x10) != 0 {
                self.pinch_ring = 1.0;
            }
            if (aim.status & 0x20) != 0 {
                self.pinch_little = 1.0;
            }
            if (aim.status & 0x100) != 0 {
                self.menu_pressed = true;
            }
            // OpenXR XR_FB_hand_tracking_aim: bit 0 = COMPUTED, bit 1 = VALID (0x2).
            // Require VALID bit (0x2) so unvalidated/noisy computed rays never cause pointer jumps!
            if let Some(p) = &aim.aim_pose
                && let Some(v) = &p.position
            {
                let apos = [
                    sanitize_finite(v.x),
                    sanitize_finite(v.y),
                    sanitize_finite(v.z),
                ];
                let non_zero = apos[0].abs() + apos[1].abs() + apos[2].abs() > 1e-6;
                let valid = ((aim.status & 0x2) != 0 && non_zero) || (aim.status == 0 && non_zero);
                if valid {
                    self.aim_pos = apos;
                    self.aim_rot = p
                        .orientation
                        .as_ref()
                        .map(|q| sanitize_quat([q.x, q.y, q.z, q.w]))
                        .unwrap_or([0.0, 0.0, 0.0, 1.0]);
                    self.aim_valid = true;
                }
            }
        }

        if let Some(inter) = &h.interaction_state {
            if let Some(pinch) = &inter.pinch {
                if pinch.active || pinch.value > 0.01 {
                    self.pinch_index = self.pinch_index.max(sanitize_unit01(pinch.value));
                }
                if !self.aim_valid
                    && pinch.pose_valid
                    && let Some(p) = &pinch.pose
                    && let Some(v) = &p.position
                {
                    self.aim_pos = [
                        sanitize_finite(v.x),
                        sanitize_finite(v.y),
                        sanitize_finite(v.z),
                    ];
                    self.aim_rot = p
                        .orientation
                        .as_ref()
                        .map(|q| sanitize_quat([q.x, q.y, q.z, q.w]))
                        .unwrap_or([0.0, 0.0, 0.0, 1.0]);
                    self.aim_valid = true;
                }
            }
            if let Some(aim_act) = &inter.aim_activate {
                if aim_act.active || aim_act.value > 0.01 {
                    self.click_strength = self.click_strength.max(sanitize_unit01(aim_act.value));
                }
                if !self.aim_valid
                    && aim_act.pose_valid
                    && let Some(p) = &aim_act.pose
                    && let Some(v) = &p.position
                {
                    self.aim_pos = [
                        sanitize_finite(v.x),
                        sanitize_finite(v.y),
                        sanitize_finite(v.z),
                    ];
                    self.aim_rot = p
                        .orientation
                        .as_ref()
                        .map(|q| sanitize_quat([q.x, q.y, q.z, q.w]))
                        .unwrap_or([0.0, 0.0, 0.0, 1.0]);
                    self.aim_valid = true;
                }
            }
            if let Some(grasp) = &inter.grasp
                && (grasp.active || grasp.value > 0.01)
            {
                self.grasp_value = sanitize_unit01(grasp.value);
            }
            if let Some(poke) = &inter.poke {
                self.poke_active = poke.active && poke.value > 0.5;
            }
        }

        // ALVR `hand_gestures.rs` finger-radius-aware 3D thumb-tip (joint 5) to fingertip pinch fusion:
        // subtracting thumb + fingertip radii measures skin-to-skin distance rather than bone centers,
        // so natural comfortable fingertip contact cleanly reaches 1.0 every time.
        if self.joints[5].valid {
            let thumb = self.joints[5].pos;
            let thumb_r = if self.joints[5].radius > 0.003 && self.joints[5].radius < 0.025 {
                self.joints[5].radius
            } else {
                0.0075
            };
            let tip_pinch = |tip_idx: usize, fallback_r: f32| -> f32 {
                if !self.joints[tip_idx].valid {
                    return 0.0;
                }
                let tip = self.joints[tip_idx].pos;
                let tip_r =
                    if self.joints[tip_idx].radius > 0.003 && self.joints[tip_idx].radius < 0.025 {
                        self.joints[tip_idx].radius
                    } else {
                        fallback_r
                    };
                let dx = tip[0] - thumb[0];
                let dy = tip[1] - thumb[1];
                let dz = tip[2] - thumb[2];
                let surface_dist =
                    ((dx * dx + dy * dy + dz * dz).sqrt() - (thumb_r + tip_r)).max(0.0);
                // 2.8 cm surface gap -> 0.0 (open), 0.5 cm surface gap -> 1.0 (pinched)
                ((0.028 - surface_dist) / (0.028 - 0.005)).clamp(0.0, 1.0)
            };
            let g_idx = tip_pinch(10, 0.0065);
            let g_mid = tip_pinch(15, 0.0065);
            let g_rng = tip_pinch(20, 0.0060);
            let g_pnk = tip_pinch(25, 0.0050);
            self.pinch_index = self.pinch_index.max(g_idx);
            self.pinch_middle = self.pinch_middle.max(g_mid);
            self.pinch_ring = self.pinch_ring.max(g_rng);
            self.pinch_little = self.pinch_little.max(g_pnk);
            // Also derive fist grasp from middle/ring/little tips close to palm (joint 0)
            if self.joints[0].valid && self.joints[15].valid && self.joints[20].valid {
                let palm = self.joints[0].pos;
                let d_palm = |idx: usize| -> f32 {
                    let p = self.joints[idx].pos;
                    let dx = p[0] - palm[0];
                    let dy = p[1] - palm[1];
                    let dz = p[2] - palm[2];
                    (dx * dx + dy * dy + dz * dz).sqrt()
                };
                let avg_d = 0.5 * (d_palm(15) + d_palm(20));
                let g_grasp = ((0.095 - avg_d) / (0.095 - 0.055)).clamp(0.0, 1.0);
                self.grasp_value = self.grasp_value.max(g_grasp);
            }
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct VrTrackingState {
    pub hmd: PoseSnapshot,
    pub left_controller_pose: PoseSnapshot,
    pub right_controller_pose: PoseSnapshot,
    pub left_controller: ControllerSnapshot,
    pub right_controller: ControllerSnapshot,
    pub left_fov: FovSnapshot,
    pub right_fov: FovSnapshot,
    pub eye_to_head_valid: bool,
    pub left_eye_pos: [f32; 3],
    pub left_eye_rot: [f32; 4],
    pub right_eye_pos: [f32; 3],
    pub right_eye_rot: [f32; 4],
    pub ipd: f32,
    pub refresh_rate: f32,
    pub render_eye_width: u32,
    pub render_eye_height: u32,
    pub dp_mode: u32,
    pub dp_rotation: u32,
    pub enc_codec: u32,
    pub enc_bitrate_kbps: u32,
    pub enc_force_idr_seq: u32,
    /// Bumped to make `driver_pico_linux.so` restart the DP output (fresh DP link start).
    pub dp_relink_seq: u32,
    pub hmd_battery_percent: i32,
    pub clock_offset_us: i64,
    pub face: FaceTrackingSnapshot,
    pub eye: EyeTrackingSnapshot,
    pub hand_tracking_active: bool,
    pub left_hand: HandSnapshot,
    pub right_hand: HandSnapshot,
}

impl Default for VrTrackingState {
    fn default() -> Self {
        Self {
            hmd: PoseSnapshot {
                orientation: [0.0, 0.0, 0.0, 1.0],
                position: [0.0, 1.6, 0.0],
                ..Default::default()
            },
            left_controller_pose: PoseSnapshot::default(),
            right_controller_pose: PoseSnapshot::default(),
            left_controller: ControllerSnapshot::default(),
            right_controller: ControllerSnapshot::default(),
            left_fov: FovSnapshot {
                left: -0.9162734,
                right: 0.7417405,
                up: 0.7523713,
                down: -0.7523713,
            },
            right_fov: FovSnapshot {
                left: -0.7417405,
                right: 0.9162734,
                up: 0.7523713,
                down: -0.7523713,
            },
            eye_to_head_valid: false,
            left_eye_pos: [-0.032, 0.0, 0.0],
            left_eye_rot: [0.0, 0.0, 0.0, 1.0],
            right_eye_pos: [0.032, 0.0, 0.0],
            right_eye_rot: [0.0, 0.0, 0.0, 1.0],
            ipd: 0.064,
            refresh_rate: 90.0,
            render_eye_width: 3840,
            render_eye_height: 3840,
            dp_mode: 0,
            dp_rotation: 0,
            enc_codec: 0,
            enc_bitrate_kbps: 75_000,
            enc_force_idr_seq: 0,
            dp_relink_seq: 0,
            hmd_battery_percent: -1,
            clock_offset_us: 0,
            face: FaceTrackingSnapshot::default(),
            eye: EyeTrackingSnapshot::default(),
            hand_tracking_active: false,
            left_hand: HandSnapshot::default(),
            right_hand: HandSnapshot::default(),
        }
    }
}

/// Shared VR tracking hub receiving 6DoF poses, controller inputs, face tracking & eye tracking.
pub struct VrTrackingHub {
    state: RwLock<VrTrackingState>,
    ipc_tx: broadcast::Sender<String>,
    osc_tx: mpsc::Sender<()>,
    osc_stop_tx: watch::Sender<bool>,
    bridge_notify: Arc<Notify>,
    osc_enabled: AtomicBool,
    osc_target: RwLock<SocketAddr>,
    vrcft_mode: RwLock<VrcftOutputMode>,
    vrcft_eye: RwLock<crate::vr::vrcft::EyeOptions>,
    pub steamvr_frames_captured: AtomicU64,
    /// Controller pose diagnostics (left, right).
    pose_stats: std::sync::Mutex<[crate::vr::pose_stats::ControllerPoseStats; 2]>,
    /// The connected headset and the controller family for the official pose offsets.
    headset: RwLock<(
        crate::headset::HeadsetModel,
        crate::vr::controller_offset::ControllerModel,
    )>,
    /// The peer session whose headset this hub currently describes (0 = none). A session that is
    /// shutting down after a newer one took over must not reset the newer session's state.
    owner_session: AtomicU64,
    /// DP output state last reported by the driver (`DP_STATUS_*`, `DP_STATUS_UNKNOWN` = none)
    /// and its full-modeset count.
    dp_driver_status: AtomicU32,
    dp_driver_modesets: AtomicU32,
    /// "Reconnect DP" pressed in the GUI; the DP-VR session picks it up.
    dp_reconnect_req: AtomicBool,
    /// "Refresh VRCFT" pressed in the GUI; wakes the OSCQuery discovery.
    osc_refresh: Arc<Notify>,
}

/// DP output states reported by `driver_pico_linux.so` (`DpDirectOutput::kStatus*`).
pub const DP_STATUS_IDLE: u32 = 0;
pub const DP_STATUS_NO_LEASE: u32 = 1;
pub const DP_STATUS_NO_VR_MODE: u32 = 2;
pub const DP_STATUS_SCANOUT: u32 = 3;
const DP_STATUS_UNKNOWN: u32 = u32::MAX;

fn dp_status_name(status: u32) -> &'static str {
    match status {
        DP_STATUS_IDLE => "idle",
        DP_STATUS_NO_LEASE => "waiting for lease",
        DP_STATUS_NO_VR_MODE => "leased, no DP-VR mode (HMD desktop EDID)",
        DP_STATUS_SCANOUT => "scanning out",
        DP_STATUS_UNKNOWN => "driver disconnected",
        _ => "unknown",
    }
}

impl Drop for VrTrackingHub {
    fn drop(&mut self) {
        let _ = self.osc_stop_tx.send(true);
    }
}

impl VrTrackingHub {
    pub fn new() -> Arc<Self> {
        let (ipc_tx, _) = broadcast::channel(128);
        let (osc_tx, mut osc_rx) = mpsc::channel::<()>(16);
        let (osc_stop_tx, osc_stop_rx) = watch::channel(false);
        let default_osc: SocketAddr = "127.0.0.1:9000".parse().unwrap();

        let hub = Arc::new(Self {
            state: RwLock::new(VrTrackingState::default()),
            ipc_tx,
            osc_tx,
            osc_stop_tx,
            bridge_notify: Arc::new(Notify::new()),
            osc_enabled: AtomicBool::new(true),
            osc_target: RwLock::new(default_osc),
            vrcft_mode: RwLock::new(VrcftOutputMode::VrcftStandalone),
            vrcft_eye: RwLock::new(Default::default()),
            steamvr_frames_captured: AtomicU64::new(0),
            pose_stats: Default::default(),
            headset: RwLock::new((
                crate::headset::HeadsetModel::Unknown,
                crate::vr::controller_offset::ControllerModel::Pico4S,
            )),
            owner_session: AtomicU64::new(0),
            dp_driver_status: AtomicU32::new(DP_STATUS_UNKNOWN),
            dp_driver_modesets: AtomicU32::new(0),
            dp_reconnect_req: AtomicBool::new(false),
            osc_refresh: Arc::new(Notify::new()),
        });

        // Background VRCFT / OSC forwarder + bidirectional OSCQuery mDNS discovery
        let hub_weak = Arc::downgrade(&hub);
        let osc_refresh = Arc::clone(&hub.osc_refresh);
        if let Ok(rt) = tokio::runtime::Handle::try_current() {
            let mut fwd_stop = osc_stop_rx.clone();
            rt.spawn(async move {
                let discovery = Arc::new(RwLock::new(OscQueryDiscoveryState::default()));
                spawn_vrcft_oscquery_service(osc_stop_rx, Arc::clone(&discovery), osc_refresh);
                let mut fwd = OscFaceForwarder::new(default_osc, true, discovery);
                loop {
                    tokio::select! {
                        res = fwd_stop.changed() => {
                            if res.is_err() || *fwd_stop.borrow() {
                                break;
                            }
                        }
                        msg = osc_rx.recv() => {
                            if msg.is_none() {
                                break;
                            }
                            let Some(h) = hub_weak.upgrade() else {
                                break;
                            };
                            fwd.set_enabled(h.osc_enabled.load(Ordering::Relaxed));
                            fwd.set_target(*h.osc_target.read().unwrap());
                            fwd.set_mode(*h.vrcft_mode.read().unwrap());
                            fwd.set_eye_options(*h.vrcft_eye.read().unwrap());
                            let (face, eye) = {
                                let st = h.state.read().unwrap();
                                (st.face.clone(), st.eye.clone())
                            };
                            fwd.send_face_and_eye(&face, &eye).await;
                        }
                    }
                }
            });
        }

        hub
    }

    pub fn shutdown(&self) {
        let _ = self.osc_stop_tx.send(true);
    }

    pub fn bridge_notify(&self) -> Arc<Notify> {
        Arc::clone(&self.bridge_notify)
    }

    pub fn set_refresh_rate(&self, fps: f32) {
        self.state.write().unwrap().refresh_rate = fps.clamp(30.0, 144.0);
        self.bridge_notify.notify_one();
    }

    pub fn set_render_resolution(&self, eye_width: u32, eye_height: u32) {
        let mut st = self.state.write().unwrap();
        st.render_eye_width = eye_width.clamp(320, 8192) & !1;
        st.render_eye_height = eye_height.clamp(320, 8192) & !1;
        drop(st);
        self.bridge_notify.notify_one();
    }

    pub fn set_dp_mode(&self, dp_mode: u32, dp_rotation: u32) {
        let mut st = self.state.write().unwrap();
        st.dp_mode = dp_mode.min(3);
        st.dp_rotation = dp_rotation.min(3);
        drop(st);
        self.bridge_notify.notify_one();
    }

    /// Configure zero-copy in-driver NVENC encoder (`codec`: 0=off/SHM, 1=H264, 2=H265, 3=AV1).
    pub fn set_stream_encoder(&self, codec: u32, per_eye_bitrate_kbps: u32) {
        let mut st = self.state.write().unwrap();
        st.enc_codec = codec;
        if per_eye_bitrate_kbps >= 2_000 {
            st.enc_bitrate_kbps = per_eye_bitrate_kbps;
        }
        drop(st);
        self.bridge_notify.notify_one();
    }

    /// Request an immediate zero-restart IDR keyframe from `driver_pico_linux.so` NVENC.
    pub fn request_vr_keyframe(&self) {
        let mut st = self.state.write().unwrap();
        st.enc_force_idr_seq = st.enc_force_idr_seq.wrapping_add(1).max(1);
        drop(st);
        self.bridge_notify.notify_one();
    }

    /// Make the driver restart the DP output: CRTC off, lease released and taken again, full
    /// modeset (the DP link retrains and the HMD's DP-in sees a fresh video start).
    pub fn request_dp_relink(&self) {
        let mut st = self.state.write().unwrap();
        st.dp_relink_seq = st.dp_relink_seq.wrapping_add(1);
        drop(st);
        self.bridge_notify.notify_one();
    }

    /// Record the driver's DP status report; `None` when the driver disconnected.
    pub fn set_dp_driver_status(&self, report: Option<(u32, u32)>) {
        let (status, modesets) = report.unwrap_or((DP_STATUS_UNKNOWN, 0));
        let prev = self.dp_driver_status.swap(status, Ordering::AcqRel);
        self.dp_driver_modesets.store(modesets, Ordering::Release);
        if prev != status {
            info!(
                status = dp_status_name(status),
                modesets, "SteamVR driver DP output status"
            );
        }
    }

    /// (status, modeset count) last reported by the driver.
    pub fn dp_driver_status(&self) -> Option<(u32, u32)> {
        let status = self.dp_driver_status.load(Ordering::Acquire);
        (status != DP_STATUS_UNKNOWN)
            .then(|| (status, self.dp_driver_modesets.load(Ordering::Acquire)))
    }

    /// Re-discover VRChat's OSCQuery server and re-sync the avatar parameters (GUI button).
    pub fn request_osc_refresh(&self) {
        self.osc_refresh.notify_one();
    }

    /// Ask the DP-VR session to reconnect the DP output (GUI button).
    pub fn request_dp_reconnect(&self) {
        self.dp_reconnect_req.store(true, Ordering::Release);
    }

    pub fn take_dp_reconnect_request(&self) -> bool {
        self.dp_reconnect_req.swap(false, Ordering::AcqRel)
    }

    pub fn set_osc_config(&self, enabled: bool, target: SocketAddr) {
        self.osc_enabled.store(enabled, Ordering::Relaxed);
        *self.osc_target.write().unwrap() = target;
    }

    pub fn set_vrcft_eye_options(&self, options: crate::vr::vrcft::EyeOptions) {
        *self.vrcft_eye.write().unwrap() = options;
    }

    pub fn set_vrcft_mode(&self, mode: VrcftOutputMode) {
        *self.vrcft_mode.write().unwrap() = mode;
    }

    pub fn snapshot(&self) -> VrTrackingState {
        let mut snap = self.state.read().unwrap().clone();
        let now = Instant::now();
        if snap.left_controller_pose.expire_if_stale(now) {
            snap.left_controller.clear_inputs();
        }
        if snap.right_controller_pose.expire_if_stale(now) {
            snap.right_controller.clear_inputs();
        }
        snap.left_hand.expire_if_stale(now);
        snap.right_hand.expire_if_stale(now);
        snap.hand_tracking_active = snap.left_hand.active || snap.right_hand.active;
        snap
    }

    /// Recognise the headset from its `device_name`: picks the controller pose offsets and
    /// tells the SteamVR driver the model name (read when SteamVR activates the headset).
    pub fn set_hmd_device_name(&self, device_name: &str) {
        let headset = crate::headset::HeadsetModel::from_device_name(device_name);
        let controllers = headset.controller_model(device_name);
        if let Ok(mut h) = self.headset.write()
            && *h != (headset, controllers)
        {
            info!(device_name, ?headset, ?controllers, "headset recognised");
            *h = (headset, controllers);
            if let Err(e) = crate::vr::steamvr_install::write_headset_model(headset.display_name())
            {
                warn!("could not save the headset model for the SteamVR driver: {e}");
            }
        }
    }

    pub fn headset_model(&self) -> crate::headset::HeadsetModel {
        self.headset.read().map(|h| h.0).unwrap_or_default()
    }

    pub fn controller_model(&self) -> crate::vr::controller_offset::ControllerModel {
        self.headset
            .read()
            .map(|h| h.1)
            .unwrap_or(crate::vr::controller_offset::ControllerModel::Pico4S)
    }

    pub fn update_clock_offset(&self, offset_us: i64) {
        self.state.write().unwrap().clock_offset_us = offset_us;
    }

    pub fn on_device_pose(&self, ev: &DevicePoseEvent) {
        use std::sync::atomic::{AtomicI64, AtomicU32};
        static MOTION_LOG_COUNT: AtomicU32 = AtomicU32::new(0);
        static LAST_LOG_TS_NS: AtomicI64 = AtomicI64::new(0);
        static PREV_HEAD_TS_NS: AtomicI64 = AtomicI64::new(0);
        static PREV_HEAD_QY_BITS: AtomicU32 = AtomicU32::new(0);
        type PoseLogSample = (i64, [f32; 4], Option<(i64, [f32; 4])>, u64);
        let mut log_sample: Option<PoseLogSample> = None;
        {
            let mut st = self.state.write().unwrap();
            // HMD `NotifyUpdateDevicePose` packs both `KDeviceTypeHead` (primary predicted
            // head pose) and `KDeviceTypeHeadBackup` (secondary backup prediction timestamp)
            // in the same `pose_arr`. Never let `HeadBackup` overwrite primary `Head`!
            let mut saw_primary_head = false;
            let mut primary_dt_us = 0i64;
            let mut primary_head: Option<PoseSnapshot> = None;
            let mut backup_head: Option<PoseSnapshot> = None;
            for p in &ev.pose_arr {
                let dev =
                    DeviceType::try_from(p.device_type).unwrap_or(DeviceType::KDeviceTypeUndef);
                let side = p
                    .hand_side
                    .and_then(|s| SideType::try_from(s).ok())
                    .unwrap_or(SideType::KSideUndef);
                match (dev, side) {
                    (DeviceType::KDeviceTypeHead, _) => {
                        let snap = PoseSnapshot::from(p);
                        let q = snap.orientation;
                        let norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
                        if p.active && norm2.is_finite() && norm2 >= 0.5 {
                            let prev_ts =
                                PREV_HEAD_TS_NS.swap(snap.timestamp_ns, Ordering::Relaxed);
                            primary_dt_us = if prev_ts > 0 {
                                (snap.timestamp_ns - prev_ts) / 1000
                            } else {
                                0
                            };
                            primary_head = Some(snap.clone());
                            st.hmd = snap;
                            saw_primary_head = true;
                            trace!(pos = ?st.hmd.position, rot = ?st.hmd.orientation, "HMD 6DoF pose");
                        }
                    }
                    (DeviceType::KDeviceTypeHeadBackup, _) => {
                        let snap = PoseSnapshot::from(p);
                        let q = snap.orientation;
                        let norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
                        if p.active && norm2.is_finite() && norm2 >= 0.5 {
                            backup_head = Some(snap);
                        }
                    }
                    (DeviceType::KDeviceTypeHandController, SideType::KSideLeft) => {
                        st.left_controller_pose = PoseSnapshot::from(p);
                        if let Ok(mut stats) = self.pose_stats.lock() {
                            stats[0].observe("left", &st.left_controller_pose, st.clock_offset_us);
                        }
                        if !p.active {
                            st.left_controller.clear_inputs();
                        }
                    }
                    (DeviceType::KDeviceTypeHandController, SideType::KSideRight) => {
                        st.right_controller_pose = PoseSnapshot::from(p);
                        if let Ok(mut stats) = self.pose_stats.lock() {
                            stats[1].observe(
                                "right",
                                &st.right_controller_pose,
                                st.clock_offset_us,
                            );
                        }
                        if !p.active {
                            st.right_controller.clear_inputs();
                        }
                    }
                    _ => {}
                }
            }
            if let Some(ref ph) = primary_head {
                let prev_qy = f32::from_bits(
                    PREV_HEAD_QY_BITS.swap(ph.orientation[1].to_bits(), Ordering::Relaxed),
                );
                let dqy = (ph.orientation[1] - prev_qy).abs();
                let prev_log = LAST_LOG_TS_NS.load(Ordering::Relaxed);
                if dqy > 0.008
                    && MOTION_LOG_COUNT.load(Ordering::Relaxed) < 12
                    && (prev_log == 0 || ph.timestamp_ns - prev_log >= 25_000_000)
                {
                    LAST_LOG_TS_NS.store(ph.timestamp_ns, Ordering::Relaxed);
                    MOTION_LOG_COUNT.fetch_add(1, Ordering::Relaxed);
                    let bk = backup_head
                        .as_ref()
                        .map(|b| ((b.timestamp_ns - ph.timestamp_ns) / 1000, b.orientation));
                    log_sample = Some((primary_dt_us, ph.orientation, bk, ph.location_flags));
                }
            }
            if !saw_primary_head && let Some(bh) = backup_head {
                st.hmd = bh;
            }
        }
        if let Some((dt_us, rot, backup, flags)) = log_sample {
            info!(
                dt_us,
                rot = ?rot,
                backup = ?backup,
                flags,
                "HMD moving DevicePose sample"
            );
        }
        self.bridge_notify.notify_one();
        self.broadcast_ipc();
    }

    pub fn on_view_locations(&self, ev: &ViewLocationsEvent) {
        if ev.pose_arr.len() < 2 {
            trace!(
                views = ev.pose_arr.len(),
                ts = ev.timestamp_ns,
                "ViewLocationsEvent (< 2 views)"
            );
            return;
        }
        let mut left_pose: Option<PoseSnapshot> = None;
        let mut right_pose: Option<PoseSnapshot> = None;
        for (idx, p) in ev.pose_arr.iter().enumerate() {
            let snap = PoseSnapshot::from(p);
            let q = snap.orientation;
            let n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
            if !n2.is_finite() || n2 < 0.5 {
                continue;
            }
            let side = p
                .hand_side
                .and_then(|s| SideType::try_from(s).ok())
                .unwrap_or(SideType::KSideUndef);
            match side {
                SideType::KSideLeft => left_pose = Some(snap),
                SideType::KSideRight => right_pose = Some(snap),
                _ => {
                    if idx == 0 && left_pose.is_none() {
                        left_pose = Some(snap);
                    } else if idx == 1 && right_pose.is_none() {
                        right_pose = Some(snap);
                    }
                }
            }
        }
        let (Some(lp), Some(rp)) = (left_pose, right_pose) else {
            return;
        };
        let mut changed = false;
        let mut first = false;
        {
            let mut st = self.state.write().unwrap();
            let diff = |a: &[f32], b: &[f32]| -> bool {
                a.iter().zip(b.iter()).any(|(x, y)| (x - y).abs() > 1e-4)
            };
            if !st.eye_to_head_valid
                || diff(&st.left_eye_pos, &lp.position)
                || diff(&st.left_eye_rot, &lp.orientation)
                || diff(&st.right_eye_pos, &rp.position)
                || diff(&st.right_eye_rot, &rp.orientation)
            {
                first = !st.eye_to_head_valid;
                st.eye_to_head_valid = true;
                st.left_eye_pos = lp.position;
                st.left_eye_rot = lp.orientation;
                st.right_eye_pos = rp.position;
                st.right_eye_rot = rp.orientation;
                changed = true;
            }
        }
        if first || changed {
            info!(
                left_pos = ?lp.position,
                left_rot = ?lp.orientation,
                right_pos = ?rp.position,
                right_rot = ?rp.orientation,
                "HMD ViewLocationsEvent (EyeToHead) updated"
            );
            self.bridge_notify.notify_one();
            self.broadcast_ipc();
        }
    }

    pub fn on_controller_button(&self, ev: &ControllerButtonEvent) {
        {
            let mut guard = self.state.write().unwrap();
            let st = &mut *guard;
            let (target, pose) = match SideType::try_from(ev.hand_side).ok() {
                Some(SideType::KSideLeft) => {
                    (&mut st.left_controller, &mut st.left_controller_pose)
                }
                Some(SideType::KSideRight) => {
                    (&mut st.right_controller, &mut st.right_controller_pose)
                }
                _ => return,
            };
            if ev.active {
                target.active = true;
                target.state_bitmask = ev.state;
                target.joystick_x = ev.joystick_x;
                target.joystick_y = ev.joystick_y;
                target.trigger = ev.trigger_value;
                target.grip = ev.grip_value;
            } else {
                target.clear_inputs();
                pose.active = false;
                pose.last_updated = None;
            }
        }
        self.bridge_notify.notify_one();
        self.broadcast_ipc();
    }

    pub fn on_controller_state(&self, ev: &ControllerStateEvent) {
        {
            let mut st = self.state.write().unwrap();
            for c in &ev.states {
                match SideType::try_from(c.side_type).ok() {
                    Some(SideType::KSideLeft) => {
                        st.left_controller.active = c.active;
                        st.left_controller.battery_percent =
                            battery_reading(c.active, c.battery_percent);
                        if !c.active {
                            st.left_controller_pose.active = false;
                            st.left_controller_pose.last_updated = None;
                            st.left_controller.clear_inputs();
                        }
                    }
                    Some(SideType::KSideRight) => {
                        st.right_controller.active = c.active;
                        st.right_controller.battery_percent =
                            battery_reading(c.active, c.battery_percent);
                        if !c.active {
                            st.right_controller_pose.active = false;
                            st.right_controller_pose.last_updated = None;
                            st.right_controller.clear_inputs();
                        }
                    }
                    _ => {}
                }
            }
        }
        self.bridge_notify.notify_one();
        self.broadcast_ipc();
    }

    pub fn on_fov_changed(&self, ev: &FovChangedEvent) {
        let mut st = self.state.write().unwrap();
        for f in &ev.fov_infos {
            let snap = FovSnapshot {
                left: f.left,
                right: f.right,
                up: f.up,
                down: f.down,
            };
            match SideType::try_from(f.eye_side).ok() {
                Some(SideType::KSideLeft) => st.left_fov = snap,
                Some(SideType::KSideRight) => st.right_fov = snap,
                Some(SideType::KSideBoth) => {
                    st.left_fov = snap.clone();
                    st.right_fov = snap;
                }
                _ => {}
            }
        }
        info!(left = ?st.left_fov, right = ?st.right_fov, "HMD FOV updated");
        drop(st);
        self.bridge_notify.notify_one();
    }

    pub fn on_ipd_changed(&self, ev: &IpdChangedEvent) {
        self.state.write().unwrap().ipd = ev.ipd;
        info!(ipd_mm = ev.ipd * 1000.0, "HMD IPD updated");
        self.bridge_notify.notify_one();
    }

    pub fn on_battery_volumes(&self, ev: &DeviceBatteryVolumesEvent) {
        {
            let mut st = self.state.write().unwrap();
            for b in &ev.device_battery_volume {
                let percent = battery_reading(b.active, b.battery_percent);
                match DeviceType::try_from(b.device_type).ok() {
                    // The headset always reports itself; its entry was never gated on `active`
                    // before and is not known to set it, so only the range is checked.
                    Some(DeviceType::KDeviceTypeHead) => {
                        st.hmd_battery_percent = battery_reading(true, b.battery_percent)
                    }
                    // The headset tags each controller with hand_side; the list order is not fixed.
                    Some(DeviceType::KDeviceTypeHandController) => {
                        match b.hand_side.and_then(|v| SideType::try_from(v).ok()) {
                            Some(SideType::KSideLeft) => {
                                st.left_controller.battery_percent = percent
                            }
                            Some(SideType::KSideRight) => {
                                st.right_controller.battery_percent = percent
                            }
                            _ => {}
                        }
                    }
                    _ => {}
                }
            }
        }
        self.bridge_notify.notify_one();
        self.broadcast_ipc();
    }

    /// Battery readings outlive a VR stop (the desktop channel keeps reporting them);
    /// only a disconnect from the headset clears them.
    /// Mark `session_id` as the session whose headset this hub describes.
    pub fn claim(&self, session_id: u64) {
        self.owner_session.store(session_id, Ordering::Release);
    }

    /// True if `session_id` may reset per-headset state: it owns the hub, or nobody does.
    pub fn held_by(&self, session_id: u64) -> bool {
        let cur = self.owner_session.load(Ordering::Acquire);
        cur == session_id || cur == 0
    }

    /// Give up ownership. Returns false (and changes nothing) if another session took over, in
    /// which case the caller must leave the per-headset state alone.
    pub fn release(&self, session_id: u64) -> bool {
        match self.owner_session.compare_exchange(
            session_id,
            0,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            Ok(_) => true,
            Err(cur) => cur == 0,
        }
    }

    pub fn reset_device_batteries(&self) {
        {
            let mut st = self.state.write().unwrap();
            st.hmd_battery_percent = -1;
            st.left_controller.battery_percent = -1;
            st.right_controller.battery_percent = -1;
        }
        self.bridge_notify.notify_one();
        self.broadcast_ipc();
    }

    pub fn on_face_tracking(&self, ev: &FacialSimulationDataEvent) {
        {
            let mut st = self.state.write().unwrap();
            let was_active = st.face.active;
            st.face.update_from_proto(ev);
            if !was_active && st.face.active {
                info!(
                    upper_valid = st.face.upper_valid,
                    lower_valid = st.face.lower_valid,
                    weights = st.face.weights.len(),
                    lips = st.face.lip_weights.len(),
                    jaw_open = st.face.weight(7),
                    smile_l = st.face.weight(19),
                    blink_l = st.face.weight(28),
                    blink_r = st.face.weight(38),
                    tongue_out = st.face.weight(51),
                    "first HMD FacialSimulationDataEvent active"
                );
            }
        }
        let _ = self.osc_tx.try_send(());
        self.broadcast_ipc();
    }

    pub fn on_eye_tracking(&self, ev: &EyeTrackingDataEvent) {
        {
            let mut st = self.state.write().unwrap();
            let was_active = st.eye.active;
            st.eye.update_from_proto(ev);
            if !was_active && st.eye.active {
                info!(
                    left_open = st.eye.left_openness,
                    right_open = st.eye.right_openness,
                    left_dir = ?st.eye.left_gaze_dir,
                    right_dir = ?st.eye.right_gaze_dir,
                    left_gaze = ?st.eye.left_gaze_2d,
                    right_gaze = ?st.eye.right_gaze_2d,
                    "first HMD EyeTrackingDataEvent active"
                );
            }
        }
        let _ = self.osc_tx.try_send(());
        self.broadcast_ipc();
    }

    pub fn on_hand_tracking(&self, ev: &HandJointLocationsEvent) {
        {
            let mut st = self.state.write().unwrap();
            let was_active = st.hand_tracking_active;
            for hand in &ev.hand_joints {
                match SideType::try_from(hand.side_type).ok() {
                    Some(SideType::KSideLeft) => st.left_hand.update_from_proto(hand),
                    Some(SideType::KSideRight) => st.right_hand.update_from_proto(hand),
                    _ => {}
                }
            }
            st.hand_tracking_active = st.left_hand.active || st.right_hand.active;
            if !was_active && st.hand_tracking_active {
                info!(
                    left_active = st.left_hand.active,
                    left_joints = st.left_hand.valid_joint_count(),
                    left_aim = st.left_hand.aim_valid,
                    left_wrist = ?st.left_hand.joints[1].pos,
                    left_aim_pos = ?st.left_hand.aim_pos,
                    left_ctrl_active = st.left_controller_pose.active,
                    right_active = st.right_hand.active,
                    right_joints = st.right_hand.valid_joint_count(),
                    right_aim = st.right_hand.aim_valid,
                    right_wrist = ?st.right_hand.joints[1].pos,
                    right_aim_pos = ?st.right_hand.aim_pos,
                    right_ctrl_active = st.right_controller_pose.active,
                    "first HMD HandJointLocationsEvent active"
                );
            }
        }
        self.bridge_notify.notify_one();
        self.broadcast_ipc();
    }

    pub fn set_hand_tracking_active(&self, active: bool) {
        let mut st = self.state.write().unwrap();
        st.hand_tracking_active = active;
        if !active {
            st.left_hand.clear_active();
            st.right_hand.clear_active();
        }
    }

    /// Clear transient VR controller & hand tracking active flags (called on VR stop or disconnect).
    pub fn reset_tracking_inputs(&self) {
        let mut st = self.state.write().unwrap();
        st.left_controller_pose.active = false;
        st.right_controller_pose.active = false;
        st.left_controller.clear_inputs();
        st.right_controller.clear_inputs();
        st.hand_tracking_active = false;
        st.left_hand.clear_active();
        st.right_hand.clear_active();
    }

    fn broadcast_ipc(&self) {
        if self.ipc_tx.receiver_count() > 0
            && let Ok(line) = serde_json::to_string(&self.snapshot())
        {
            let _ = self.ipc_tx.send(line);
        }
    }

    /// Spawn a Unix domain socket server streaming live 6DoF + face/eye tracking JSON lines.
    pub fn spawn_ipc_server(
        self: &Arc<Self>,
        sock_path: PathBuf,
        mut stop_rx: watch::Receiver<bool>,
    ) {
        let hub = Arc::clone(self);
        tokio::spawn(async move {
            let _ = std::fs::remove_file(&sock_path);
            let listener = match UnixListener::bind(&sock_path) {
                Ok(l) => l,
                Err(e) => {
                    warn!(path = %sock_path.display(), "failed to bind VR JSON IPC socket: {e}");
                    return;
                }
            };
            let bound_id = std::fs::metadata(&sock_path)
                .ok()
                .map(|m| (m.dev(), m.ino()));
            info!(path = %sock_path.display(), "VR 6DoF + Face/Eye tracking JSON IPC listening");
            loop {
                tokio::select! {
                    res = stop_rx.changed() => {
                        if res.is_err() || *stop_rx.borrow() {
                            break;
                        }
                    }
                    accept_res = listener.accept() => {
                        match accept_res {
                            Ok((mut stream, _)) => {
                                let mut rx = hub.ipc_tx.subscribe();
                                let mut client_stop = stop_rx.clone();
                                tokio::spawn(async move {
                                    loop {
                                        tokio::select! {
                                            res = client_stop.changed() => {
                                                if res.is_err() || *client_stop.borrow() {
                                                    break;
                                                }
                                            }
                                            msg = rx.recv() => {
                                                match msg {
                                                    Ok(line) => {
                                                        if stream.write_all(line.as_bytes()).await.is_err()
                                                            || stream.write_all(b"\n").await.is_err()
                                                        {
                                                            break;
                                                        }
                                                    }
                                                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                                                    Err(broadcast::error::RecvError::Closed) => break,
                                                }
                                            }
                                        }
                                    }
                                });
                            }
                            Err(e) => {
                                debug!("VR IPC accept error: {e}");
                                break;
                            }
                        }
                    }
                }
            }
            if let Some(id) = bound_id
                && std::fs::metadata(&sock_path)
                    .ok()
                    .map(|m| (m.dev(), m.ino()))
                    == Some(id)
            {
                let _ = std::fs::remove_file(&sock_path);
            }
            debug!("VR JSON IPC server stopped");
        });
    }
}

/// Exact render/capture-time pose metadata paired 1:1 with each raw frame sent into the encoder,
/// ensuring accurate HMD Asynchronous TimeWarp (ATW) and exact left/right `frame_index` pairing!
#[derive(Clone, Copy)]
struct FramePoseMeta {
    frame_index: u32,
    pose: PoseHeader,
    pose_ts: i64,
    capture_ns: i64,
    gaze: [f32; 2],
}

/// Spawn synchronized dual-eye VR streaming (`left_eye` + `right_eye`):
/// - Primary path: zero-copy Vulkan->CUDA->NVENC inside `driver_pico_linux.so` streaming compressed
///   bitstreams + exact render-time pose directly over `vr-encoded.sock` (ZERO FFmpeg, ZERO CPU copy!).
/// - Automatic fallback: if no direct NVENC frames arrive within 2s (e.g. AMD/Intel GPU or `TestScene`),
///   transparently starts the legacy `vr-frames.shm` + VAAPI/SW fallback pipeline.
#[allow(clippy::too_many_arguments)]
pub fn spawn_vr_stereo_streamer(
    left_channel: Arc<AtomicU8>,
    right_channel: Arc<AtomicU8>,
    package_type: impl Into<VideoPacketFormat>,
    frame_source: VrFrameSource,
    mut per_eye_cfg: VideoEncoderConfig,
    hub: Arc<VrTrackingHub>,
    sender: PeerSender,
    mut left_kf_rx: mpsc::Receiver<()>,
    mut right_kf_rx: mpsc::Receiver<()>,
    stop_rx: watch::Receiver<bool>,
) {
    let package_type = package_type.into();
    per_eye_cfg.width = per_eye_cfg.width.clamp(320, 8192) & !1;
    per_eye_cfg.height = per_eye_cfg.height.clamp(320, 8192) & !1;
    per_eye_cfg.fps = per_eye_cfg.fps.clamp(30, 144);

    let direct_active = Arc::new(AtomicBool::new(false));
    let (fb_stop_tx, fb_stop_rx) = watch::channel(false);
    let (fb_lkf_tx, fb_lkf_rx) = mpsc::channel::<()>(8);
    let (fb_rkf_tx, fb_rkf_rx) = mpsc::channel::<()>(8);

    // Forward keyframe requests to BOTH direct in-driver NVENC (zero-restart IDR) AND fallback encoders
    {
        let hub_kf = Arc::clone(&hub);
        let mut stop_kf = stop_rx.clone();
        let fb_stop_tx_c = fb_stop_tx.clone();
        tokio::spawn(async move {
            loop {
                tokio::select! {
                    res = stop_kf.changed() => {
                        if res.is_err() || *stop_kf.borrow() {
                            let _ = fb_stop_tx_c.send(true);
                            break;
                        }
                    }
                    msg = left_kf_rx.recv() => {
                        if msg.is_none() {
                            break;
                        }
                        hub_kf.request_vr_keyframe();
                        let _ = fb_lkf_tx.try_send(());
                    }
                    msg = right_kf_rx.recv() => {
                        if msg.is_none() {
                            break;
                        }
                        hub_kf.request_vr_keyframe();
                        let _ = fb_rkf_tx.try_send(());
                    }
                }
            }
        });
    }

    // Primary zero-copy receiver: reads directly-encoded NVENC eye frames from `vr-encoded.sock`
    if frame_source != VrFrameSource::TestScene {
        let lch = Arc::clone(&left_channel);
        let rch = Arc::clone(&right_channel);
        let hub_c = Arc::clone(&hub);
        let sender_c = sender.clone();
        let direct_c = Arc::clone(&direct_active);
        let fb_stop_tx_c = fb_stop_tx.clone();
        let mut stop_enc = stop_rx.clone();

        tokio::spawn(async move {
            let sock_path = encoded_socket_path();
            let _ = std::fs::remove_file(&sock_path);
            let listener = match UnixListener::bind(&sock_path) {
                Ok(l) => l,
                Err(e) => {
                    warn!(path = %sock_path.display(), "failed to bind vr-encoded.sock ({e}); will use SHM fallback");
                    return;
                }
            };
            let bound_id = std::fs::metadata(&sock_path)
                .ok()
                .map(|m| (m.dev(), m.ino()));
            info!(path = %sock_path.display(), "zero-copy VR encoded stream socket listening");

            let mut logged_first_l = false;
            let mut logged_first_r = false;
            // Per eye: the channel last sent on, and whether we wait for a keyframe because
            // the channel was (re)bound and the HMD decoder starts from scratch there.
            let mut last_ch = [0u8; 2];
            let mut awaiting_idr = [true; 2];
            let mut clocks = [StreamTiming::default(), StreamTiming::default()];
            let mut logged_unbound = false;
            let mut stat_frames_l: u64 = 0;
            let mut stat_bytes_l: u64 = 0;
            let mut last_stat_at = Instant::now();

            loop {
                tokio::select! {
                    res = stop_enc.changed() => {
                        if res.is_err() || *stop_enc.borrow() {
                            break;
                        }
                    }
                    accept_res = listener.accept() => {
                        let Ok((mut stream, _)) = accept_res else {
                            break;
                        };
                        info!("driver_pico_linux.so connected to vr-encoded.sock (zero-copy NVENC active!)");
                        hub_c.request_vr_keyframe();
                        let mut hdr_buf = [0u8; std::mem::size_of::<EncodedEyePacketHeader>()];
                        let mut payload_buf: Vec<u8> = Vec::with_capacity(256 * 1024);

                        loop {
                            let read_hdr = tokio::select! {
                                res = stop_enc.changed() => {
                                    if res.is_err() || *stop_enc.borrow() {
                                        break;
                                    }
                                    continue;
                                }
                                r = stream.read_exact(&mut hdr_buf) => r,
                            };
                            if read_hdr.is_err() {
                                break;
                            }
                            let hdr: EncodedEyePacketHeader =
                                unsafe { std::ptr::read_unaligned(hdr_buf.as_ptr() as *const _) };
                            if hdr.magic != ENCODED_MAGIC
                                || hdr.payload_len == 0
                                || hdr.payload_len > 16 * 1024 * 1024
                            {
                                warn!(magic = format_args!("{:#x}", hdr.magic), len = hdr.payload_len, "invalid vr-encoded.sock header");
                                break;
                            }
                            payload_buf.resize(hdr.payload_len as usize, 0);
                            let read_pay = tokio::select! {
                                res = stop_enc.changed() => {
                                    if res.is_err() || *stop_enc.borrow() {
                                        break;
                                    }
                                    continue;
                                }
                                r = stream.read_exact(&mut payload_buf) => r,
                            };
                            if read_pay.is_err() {
                                break;
                            }

                            if !direct_c.swap(true, Ordering::AcqRel) {
                                // Stop any SHM/FFmpeg fallback immediately once direct NVENC delivers frames
                                let _ = fb_stop_tx_c.send(true);
                            }

                            let is_left = hdr.eye == 0;
                            let is_idr = (hdr.flags & 1) != 0;
                            let tx_ch = if is_left {
                                lch.load(Ordering::Relaxed)
                            } else {
                                rch.load(Ordering::Relaxed)
                            };
                            if tx_ch == 0 {
                                // the HMD has not bound this eye's stream yet
                                if !logged_unbound {
                                    logged_unbound = true;
                                    info!(eye = hdr.eye, "dropping VR frames until the HMD binds the eye streams (SetStreamingSessionParamResponse)");
                                }
                                continue;
                            }
                            let e = usize::from(!is_left);
                            if tx_ch != last_ch[e] {
                                last_ch[e] = tx_ch;
                                awaiting_idr[e] = true;
                                hub_c.request_vr_keyframe();
                            }
                            if awaiting_idr[e] {
                                if !is_idr {
                                    continue;
                                }
                                awaiting_idr[e] = false;
                            }
                            let pose = PoseHeader {
                                orientation: hdr.orientation,
                                position: hdr.position,
                            };
                            let read_ns = now_ns();
                            let capture_ns = host_capture_ns(hdr.capture_ts_ns, read_ns);
                            let (start_ms, finish_ms) = host_encode_ms(
                                hdr.encode_start_ms, hdr.encode_finish_ms, capture_ns, read_ns,
                            );
                            let timing = clocks[e].resolve(Some(FrameTiming {
                                capture_ns,
                                start_ns: start_ms * 1_000_000,
                                finish_ns: finish_ms * 1_000_000,
                            }), read_ns);
                            let pose_ts = pose_timestamp_ns(package_type, hdr.pose_ts_ns, timing.capture_ns);

                            let pkt = match package_type.wire_type() {
                                PackageType::KDynamicExtension => {
                                    let exts = [
                                        DynamicExtension::LayerInfo(pose),
                                        DynamicExtension::TimeStatics {
                                            pose_generated_timestamp_ns: pose_ts,
                                            capture_start_timestamp_ns: timing.capture_ns,
                                            present_time_cost_ns: 0,
                                        },
                                        DynamicExtension::CodecInfo {
                                            start_timestamp_ms: timing.start_ns / 1_000_000,
                                            finish_timestamp_ms: timing.finish_ns / 1_000_000,
                                        },
                                        DynamicExtension::GazePoint2D {
                                            x: hdr.gaze[0],
                                            y: hdr.gaze[1],
                                        },
                                    ];
                                    serialize_dynamic_extension_packet(
                                        hdr.frame_index,
                                        &exts,
                                        &payload_buf,
                                    )
                                }
                                PackageType::KRaw => Bytes::copy_from_slice(&payload_buf),
                                _ => {
                                    let ph = PicoDynamicHeader {
                                        frame_index: hdr.frame_index,
                                        pose,
                                        gaze_x: hdr.gaze[0],
                                        gaze_y: hdr.gaze[1],
                                        timestamp_ns: pose_ts,
                                        stat_encode_start: 0,
                                        stat_encode_finish: 0,
                                        stat_present_cost: 0,
                                    };
                                    package_type.serialize_dynamic(&ph, &payload_buf)
                                }
                            };

                            if is_left {
                                hub_c.steamvr_frames_captured.fetch_add(1, Ordering::Relaxed);
                                stat_frames_l += 1;
                                stat_bytes_l += payload_buf.len() as u64;
                                if !logged_first_l {
                                    logged_first_l = true;
                                    info!(
                                        eye = "left_eye",
                                        channel = tx_ch,
                                        frame_index = hdr.frame_index,
                                        width = hdr.width,
                                        height = hdr.height,
                                        codec = hdr.codec,
                                        bytes = pkt.len(),
                                        idr = (hdr.flags & 1) != 0,
                                        "first zero-copy NVENC VR eye frame transmitted to HMD"
                                    );
                                }
                                if last_stat_at.elapsed() >= Duration::from_secs(5) {
                                    let avg_kb = stat_bytes_l.checked_div(stat_frames_l).unwrap_or(0) / 1024;
                                    info!(
                                        direct_nvenc_frames_5s = stat_frames_l,
                                        avg_eye_kb = avg_kb,
                                        res = format_args!("{}x{}", hdr.width, hdr.height),
                                        "zero-copy NVENC VR stats"
                                    );
                                    stat_frames_l = 0;
                                    stat_bytes_l = 0;
                                    last_stat_at = Instant::now();
                                }
                            } else if !logged_first_r {
                                logged_first_r = true;
                                info!(
                                    eye = "right_eye",
                                    channel = tx_ch,
                                    frame_index = hdr.frame_index,
                                    width = hdr.width,
                                    height = hdr.height,
                                    codec = hdr.codec,
                                    bytes = pkt.len(),
                                    idr = (hdr.flags & 1) != 0,
                                    "first zero-copy NVENC VR eye frame transmitted to HMD"
                                );
                            }
                            sender_c.try_send_video(tx_ch, pkt);
                        }
                        debug!("driver_pico_linux.so disconnected from vr-encoded.sock");
                    }
                }
            }

            if let Some(id) = bound_id
                && std::fs::metadata(&sock_path)
                    .ok()
                    .map(|m| (m.dev(), m.ino()))
                    == Some(id)
            {
                let _ = std::fs::remove_file(&sock_path);
            }
            debug!("zero-copy VR encoded receiver stopped");
        });
    }

    // Delayed fallback launcher: only spawns SHM + FFmpeg/VAAPI if direct NVENC hasn't activated
    // within 2.5s (or immediately if `VrFrameSource::TestScene` is requested).
    tokio::spawn(async move {
        if frame_source != VrFrameSource::TestScene {
            let mut stop_wait = stop_rx.clone();
            tokio::select! {
                _ = stop_wait.changed() => {
                    if *stop_wait.borrow() {
                        return;
                    }
                }
                _ = tokio::time::sleep(Duration::from_millis(2500)) => {}
            }
            if direct_active.load(Ordering::Acquire) || *stop_rx.borrow() || *fb_stop_rx.borrow() {
                return;
            }
            info!("direct NVENC not active after 2.5s -> starting SHM/FFmpeg VR fallback pipeline");
        }

        let (left_raw_tx, left_raw_rx) = mpsc::channel::<(Vec<u8>, FramePoseMeta)>(3);
        let (right_raw_tx, right_raw_rx) = mpsc::channel::<(Vec<u8>, FramePoseMeta)>(3);

        spawn_eye_encode_and_send(
            "left_eye",
            true,
            left_channel,
            package_type,
            per_eye_cfg.clone(),
            Arc::clone(&hub),
            sender.clone(),
            left_raw_rx,
            fb_lkf_rx,
            fb_stop_rx.clone(),
        );
        spawn_eye_encode_and_send(
            "right_eye",
            false,
            right_channel,
            package_type,
            per_eye_cfg.clone(),
            Arc::clone(&hub),
            sender,
            right_raw_rx,
            fb_rkf_rx,
            fb_stop_rx.clone(),
        );

        let w = per_eye_cfg.width as usize;
        let h = per_eye_cfg.height as usize;
        let fps = per_eye_cfg.fps.max(1);
        let stop_prod = fb_stop_rx;

        let _ = std::thread::Builder::new()
            .name("pico-vr-capture".into())
            .spawn(move || {
                let mut shm_reader = if frame_source != VrFrameSource::TestScene {
                    match SteamVrShmReader::open_or_create() {
                        Ok(r) => Some(r),
                        Err(e) => {
                            warn!("failed to open SteamVR SHM frame buffer ({e}); falling back to test scene");
                            None
                        }
                    }
                } else {
                    None
                };

                let frame_interval = Duration::from_nanos(1_000_000_000 / fps as u64);
                let mut next_tick = Instant::now();
                let mut frame_no: u32 = 0;
                let mut pair_frame_index: u32 = 1;
                let mut last_shm_frame_at = Instant::now() - Duration::from_secs(10);
                let mut last_stat_at = Instant::now();
                let mut stat_shm_frames: u64 = 0;
                let mut logged_first_pose = false;

                while !*stop_prod.borrow() {
                    if left_raw_tx.is_closed() && right_raw_tx.is_closed() {
                        break;
                    }

                    let snap = hub.snapshot();
                    if snap.hmd.active && !logged_first_pose {
                        logged_first_pose = true;
                        info!(
                            pos = ?snap.hmd.position,
                            rot = ?snap.hmd.orientation,
                            eye_active = snap.eye.active,
                            left_gaze = ?snap.eye.left_gaze_2d,
                            "first live HMD 6DoF pose received during VR streaming"
                        );
                    }
                    let capture_ns = now_ns();
                    let pose_hdr = PoseHeader {
                        orientation: snap.hmd.orientation,
                        position: snap.hmd.position,
                    };
                    let pose_ts = snap.hmd.timestamp_ns;
                    let left_gaze = if snap.eye.active
                        && (snap.eye.left_gaze_2d[0] != 0.0 || snap.eye.left_gaze_2d[1] != 0.0)
                    {
                        snap.eye.left_gaze_2d
                    } else {
                        [0.5, 0.5]
                    };
                    let right_gaze = if snap.eye.active
                        && (snap.eye.right_gaze_2d[0] != 0.0 || snap.eye.right_gaze_2d[1] != 0.0)
                    {
                        snap.eye.right_gaze_2d
                    } else {
                        [0.5, 0.5]
                    };

                    let mut pushed_real = false;
                    if let Some(reader) = shm_reader.as_mut()
                        && let Some((left_rgba, right_rgba, shm_ts, shm_lg, shm_rg)) =
                            reader.try_read_stereo_rgba(w, h)
                        {
                            let meta_ts = host_capture_ns(shm_ts, now_ns());
                            let sanitize_gaze = |g: [f32; 2], fallback: [f32; 2]| {
                                if g[0].is_finite()
                                    && g[1].is_finite()
                                    && (g[0].abs() > 1e-4 || g[1].abs() > 1e-4)
                                {
                                    [g[0].clamp(0.1875, 0.8125), g[1].clamp(0.1875, 0.8125)]
                                } else {
                                    fallback
                                }
                            };
                            let lg = sanitize_gaze(shm_lg, left_gaze);
                            let rg = sanitize_gaze(shm_rg, right_gaze);
                            if left_raw_tx.capacity() > 0 && right_raw_tx.capacity() > 0 {
                                let fidx = pair_frame_index;
                                pair_frame_index = pair_frame_index.wrapping_add(1).max(1);
                                let _ = left_raw_tx.try_send((
                                    left_rgba,
                                    FramePoseMeta {
                                        frame_index: fidx,
                                        pose: pose_hdr,
                                        pose_ts,
                                        capture_ns: meta_ts,
                                        gaze: lg,
                                    },
                                ));
                                let _ = right_raw_tx.try_send((
                                    right_rgba,
                                    FramePoseMeta {
                                        frame_index: fidx,
                                        pose: pose_hdr,
                                        pose_ts,
                                        capture_ns: meta_ts,
                                        gaze: rg,
                                    },
                                ));
                                hub.steamvr_frames_captured.fetch_add(1, Ordering::Relaxed);
                                stat_shm_frames += 1;
                            }
                            last_shm_frame_at = Instant::now();
                            pushed_real = true;
                        }
                    if last_stat_at.elapsed() >= Duration::from_secs(5) {
                        info!(
                            shm_frames_5s = stat_shm_frames,
                            hmd_active = snap.hmd.active,
                            hmd_pos = ?snap.hmd.position,
                            "VR capture stats"
                        );
                        stat_shm_frames = 0;
                        last_stat_at = Instant::now();
                    }

                    if !pushed_real
                        && frame_source != VrFrameSource::SteamVrOnly
                        && last_shm_frame_at.elapsed() > Duration::from_millis(500)
                        && left_raw_tx.capacity() > 0 && right_raw_tx.capacity() > 0 {
                            let fidx = pair_frame_index;
                            pair_frame_index = pair_frame_index.wrapping_add(1).max(1);
                            let left_rgba =
                                render_vr_horizon_frame(w, h, &snap.hmd.orientation, -0.5, frame_no);
                            let right_rgba =
                                render_vr_horizon_frame(w, h, &snap.hmd.orientation, 0.5, frame_no);
                            let _ = left_raw_tx.try_send((
                                left_rgba,
                                FramePoseMeta {
                                    frame_index: fidx,
                                    pose: pose_hdr,
                                    pose_ts,
                                    capture_ns,
                                    gaze: left_gaze,
                                },
                            ));
                            let _ = right_raw_tx.try_send((
                                right_rgba,
                                FramePoseMeta {
                                    frame_index: fidx,
                                    pose: pose_hdr,
                                    pose_ts,
                                    capture_ns,
                                    gaze: right_gaze,
                                },
                            ));
                        }

                    frame_no = frame_no.wrapping_add(1);
                    next_tick += frame_interval;
                    let now = Instant::now();
                    if next_tick > now {
                        std::thread::sleep(next_tick - now);
                    } else {
                        next_tick = now;
                    }
                }
                debug!("VR stereo SHM fallback producer thread exited");
            });
    });
}

#[allow(clippy::too_many_arguments)]
fn spawn_eye_encode_and_send(
    eye_name: &'static str,
    is_left: bool,
    video_channel: Arc<AtomicU8>,
    package_type: VideoPacketFormat,
    cfg: VideoEncoderConfig,
    hub: Arc<VrTrackingHub>,
    sender: PeerSender,
    raw_rx: mpsc::Receiver<(Vec<u8>, FramePoseMeta)>,
    keyframe_rx: mpsc::Receiver<()>,
    mut stop_rx: watch::Receiver<bool>,
) {
    tokio::spawn(async move {
        let (enc_tx, mut enc_rx) = mpsc::channel::<(Bytes, Option<FramePoseMeta>)>(8);
        // Use `rgb0` (4-byte RGBA ignoring alpha) so NVENC performs RGB->YUV420p directly in silicon
        // with zero CPU swscale overhead, while VAAPI/SW automatically convert `rgb0` -> `nv12`/`yuv420p`.
        spawn_raw_frame_encoder(
            cfg.clone(),
            "rgb0",
            raw_rx,
            enc_tx,
            keyframe_rx,
            stop_rx.clone(),
        );

        info!(
            eye = eye_name,
            channel = video_channel.load(Ordering::Relaxed),
            width = cfg.width,
            height = cfg.height,
            fps = cfg.fps,
            bitrate_kbps = cfg.bitrate_kbps,
            "VR eye encoder pipeline active"
        );

        let mut fallback_frame_index: u32 = 1;
        let mut clock = StreamTiming::default();
        let mut logged_first_sent = false;
        let mut logged_unbound = false;
        let codec = cfg.codec;
        // As on the direct NVENC path: after the channel changes (bind), send nothing until a
        // keyframe, since the headset's decoder starts fresh on the new channel.
        let mut last_ch = 0u8;
        let mut awaiting_idr = true;
        loop {
            tokio::select! {
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow() {
                        info!(eye = eye_name, channel = video_channel.load(Ordering::Relaxed), "stopping VR eye video stream");
                        break;
                    }
                }
                maybe_au = enc_rx.recv() => {
                    let Some((au, maybe_meta)) = maybe_au else {
                        debug!(eye = eye_name, channel = video_channel.load(Ordering::Relaxed), "VR eye encoder channel closed");
                        break;
                    };
                    let tx_ch = video_channel.load(Ordering::Relaxed);
                    if tx_ch == 0 {
                        // the HMD has not bound this eye's stream yet
                        if !logged_unbound {
                            logged_unbound = true;
                            info!(eye = eye_name, "dropping VR frames until the HMD binds this eye's stream");
                        }
                        continue;
                    }
                    if tx_ch != last_ch {
                        last_ch = tx_ch;
                        awaiting_idr = true;
                    }
                    if awaiting_idr {
                        if annexb_is_keyframe(codec, &au) == Some(false) {
                            continue;
                        }
                        awaiting_idr = false;
                    }
                    let t_ns = now_ns();
                    let t_ms = t_ns / 1_000_000;
                    let meta = maybe_meta.unwrap_or_else(|| {
                        let snap = hub.snapshot();
                        let g = if is_left {
                            snap.eye.left_gaze_2d
                        } else {
                            snap.eye.right_gaze_2d
                        };
                        let gaze = if snap.eye.active && (g[0] != 0.0 || g[1] != 0.0) {
                            g
                        } else {
                            [0.5, 0.5]
                        };
                        FramePoseMeta {
                            frame_index: fallback_frame_index,
                            pose: PoseHeader {
                                orientation: snap.hmd.orientation,
                                position: snap.hmd.position,
                            },
                            pose_ts: snap.hmd.timestamp_ns,
                            capture_ns: t_ns,
                            gaze,
                        }
                    });
                    let frame_index = meta.frame_index;
                    fallback_frame_index = frame_index.wrapping_add(1).max(1);
                    let timing = clock.resolve(Some(FrameTiming {
                        capture_ns: meta.capture_ns,
                        ..FrameTiming::at(t_ns)
                    }), t_ns);
                    let pose_ts = pose_timestamp_ns(package_type, meta.pose_ts, timing.capture_ns);

                    let pkt = match package_type.wire_type() {
                        PackageType::KDynamicExtension => {
                            let exts = [
                                DynamicExtension::LayerInfo(meta.pose),
                                DynamicExtension::TimeStatics {
                                    pose_generated_timestamp_ns: pose_ts,
                                    capture_start_timestamp_ns: timing.capture_ns,
                                    present_time_cost_ns: 0,
                                },
                                DynamicExtension::CodecInfo {
                                    start_timestamp_ms: t_ms,
                                    finish_timestamp_ms: t_ms,
                                },
                                DynamicExtension::GazePoint2D {
                                    x: meta.gaze[0],
                                    y: meta.gaze[1],
                                },
                            ];
                            serialize_dynamic_extension_packet(frame_index, &exts, &au)
                        }
                        PackageType::KRaw => au,
                        _ => {
                            let hdr = PicoDynamicHeader {
                                frame_index,
                                pose: meta.pose,
                                gaze_x: meta.gaze[0],
                                gaze_y: meta.gaze[1],
                                timestamp_ns: pose_ts,
                                stat_encode_start: 0,
                                stat_encode_finish: 0,
                                stat_present_cost: 0,
                            };
                            package_type.serialize_dynamic(&hdr, &au)
                        }
                    };
                    if !logged_first_sent {
                        logged_first_sent = true;
                        info!(
                            eye = eye_name,
                            channel = tx_ch,
                            frame_index,
                            bytes = pkt.len(),
                            "first VR eye video frame transmitted to HMD"
                        );
                    }
                    sender.try_send_video(tx_ch, pkt);
                }
            }
        }
    });
}

/// Fast CPU procedural stereo VR sky/grid renderer reacting to real-time HMD yaw & pitch.
fn render_vr_horizon_frame(
    width: usize,
    height: usize,
    quat: &[f32; 4],
    eye_offset: f32,
    frame_no: u32,
) -> Vec<u8> {
    let [qx, qy, qz, qw] = *quat;
    let sinp = (2.0 * (qw * qx - qy * qz)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();
    let yaw = (2.0 * (qw * qy + qx * qz)).atan2(1.0 - 2.0 * (qx * qx + qy * qy));

    let horizon_y = ((0.5 + pitch * 0.45) * height as f32) as i32;
    let yaw_px = ((yaw * 220.0 + eye_offset * 40.0) as i32).rem_euclid(128);
    let pulse = ((frame_no % 120) as i32 - 60).unsigned_abs() as u8;

    let mut rgba = vec![255u8; width * height * 4];
    for y in 0..height {
        let row_off = y * width * 4;
        let is_sky = (y as i32) < horizon_y;
        let is_horizon = ((y as i32) - horizon_y).abs() <= 2;
        for x in 0..width {
            let px = row_off + x * 4;
            if is_horizon {
                rgba[px] = 255;
                rgba[px + 1] = 210;
                rgba[px + 2] = 60;
            } else if is_sky {
                let g = ((y * 120) / height.max(1)) as u8;
                rgba[px] = 18;
                rgba[px + 1] = 40 + g / 2;
                rgba[px + 2] = 90 + g;
            } else {
                let gx = ((x as i32 + yaw_px) & 63) < 3;
                let gy = (((y as i32 - horizon_y) * 2) & 63) < 3;
                if gx || gy {
                    rgba[px] = 40 + pulse;
                    rgba[px + 1] = 200;
                    rgba[px + 2] = 180;
                } else {
                    rgba[px] = 22;
                    rgba[px + 1] = 28;
                    rgba[px + 2] = 36;
                }
            }
        }
    }
    rgba
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::ps_rpc::{HandAimState, HandJointLocation, Pose, Quaternion, Vector};

    #[test]
    fn connect10_preserves_only_headset_pose_time() {
        let capture = 123_000_000_000;
        let format = VideoPacketFormat::Pico4Dynamic;
        assert_eq!(pose_timestamp_ns(format, 1234, capture), 1234);
        assert_eq!(pose_timestamp_ns(format, 0, capture), 0);
        assert_eq!(pose_timestamp_ns(format, -1, capture), 0);
        let modern = PackageType::KDynamicExtension.into();
        assert_eq!(pose_timestamp_ns(modern, 1234, capture), 1234);
        assert_eq!(pose_timestamp_ns(modern, 0, capture), capture);
    }

    #[test]
    fn host_timestamps_support_monotonic_and_legacy_drivers() {
        let capture = 4_000_000_000;
        let received = capture + 10_000_000;
        let epoch_ms = 1_800_000_000_000;
        assert_eq!(host_capture_ns(capture, received), capture);
        assert_eq!(host_capture_ns(epoch_ms * 1_000_000, received), received);
        assert_eq!(host_encode_ms(4001, 4008, capture, received), (4001, 4008));
        assert_eq!(
            host_encode_ms(epoch_ms, epoch_ms + 7, capture, received),
            (4000, 4007)
        );
        assert_eq!(
            host_encode_ms(epoch_ms, epoch_ms - 1, capture, received),
            (4000, 4000)
        );
    }

    #[test]
    fn seamless_controller_to_hand_and_back_switch() {
        let hub = VrTrackingHub::new();

        // 1. Both physical controllers active
        hub.on_device_pose(&DevicePoseEvent {
            timestamp_ns: 1,
            pose_arr: vec![
                DevicePose {
                    device_type: DeviceType::KDeviceTypeHandController as i32,
                    hand_side: Some(SideType::KSideLeft as i32),
                    active: true,
                    ..Default::default()
                },
                DevicePose {
                    device_type: DeviceType::KDeviceTypeHandController as i32,
                    hand_side: Some(SideType::KSideRight as i32),
                    active: true,
                    ..Default::default()
                },
            ],
        });
        hub.on_controller_button(&ControllerButtonEvent {
            hand_side: SideType::KSideLeft as i32,
            active: true,
            trigger_value: 0.9,
            ..Default::default()
        });
        let s1 = hub.snapshot();
        assert!(s1.left_controller_pose.active && s1.right_controller_pose.active);
        assert!((s1.left_controller.trigger - 0.9).abs() < 1e-4);

        // 2. Left controller reports active=false via button event while left bare hand arrives ->
        //    Left switches seamlessly to hand, Right stays physical controller!
        hub.on_controller_button(&ControllerButtonEvent {
            hand_side: SideType::KSideLeft as i32,
            active: false,
            trigger_value: 0.9,
            ..Default::default()
        });
        hub.on_hand_tracking(&HandJointLocationsEvent {
            hand_joints: vec![HandJointLocations {
                side_type: SideType::KSideLeft as i32,
                timestamp_ns: 2,
                is_active: true,
                joint_locations: vec![HandJointLocation {
                    location_flags: 0x3,
                    pose: Some(Pose {
                        position: Some(Vector {
                            x: -0.2,
                            y: 1.2,
                            z: -0.3,
                        }),
                        orientation: Some(Quaternion {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                            w: 1.0,
                        }),
                    }),
                    radius: 0.01,
                }],
                joint_velocities: Vec::new(),
                aim_state: Some(HandAimState {
                    status: 0x3,
                    aim_pose: Some(Pose {
                        position: Some(Vector {
                            x: -0.2,
                            y: 1.2,
                            z: -0.3,
                        }),
                        orientation: Some(Quaternion {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                            w: 1.0,
                        }),
                    }),
                    pinch_strength_index: 0.8,
                    ..Default::default()
                }),
                interaction_state: None,
            }],
        });
        let s2 = hub.snapshot();
        assert!(!s2.left_controller_pose.active);
        assert_eq!(s2.left_controller.trigger, 0.0);
        assert!(s2.left_hand.active && s2.left_hand.aim_valid);
        assert!(s2.right_controller_pose.active);

        // 3. Simulate right controller set down on desk without active=false (stale > 500ms) ->
        //    Right controller auto-expires so bare hand can take over seamlessly!
        {
            let mut st = hub.state.write().unwrap();
            st.right_controller_pose.last_updated =
                Some(Instant::now() - Duration::from_millis(600));
            st.right_controller.trigger = 0.5;
        }
        let s3 = hub.snapshot();
        assert!(!s3.right_controller_pose.active);
        assert_eq!(s3.right_controller.trigger, 0.0);

        // 4. Pick left controller back up -> immediately switches back to physical controller
        hub.on_device_pose(&DevicePoseEvent {
            timestamp_ns: 3,
            pose_arr: vec![DevicePose {
                device_type: DeviceType::KDeviceTypeHandController as i32,
                hand_side: Some(SideType::KSideLeft as i32),
                active: true,
                ..Default::default()
            }],
        });
        let s4 = hub.snapshot();
        assert!(s4.left_controller_pose.active);
    }
}

#[cfg(test)]
#[test]
fn battery_volumes_route_by_device_and_side() {
    use crate::proto::ps_rpc::DeviceBatteryVolume;
    let hub = VrTrackingHub::new();
    let entry =
        |device_type: DeviceType, hand_side: Option<SideType>, active: bool, battery_percent| {
            DeviceBatteryVolume {
                device_type: device_type as i32,
                hand_side: hand_side.map(|v| v as i32),
                active,
                battery_percent,
            }
        };
    assert_eq!(hub.snapshot().hmd_battery_percent, -1);
    assert_eq!(hub.snapshot().left_controller.battery_percent, -1);
    hub.on_battery_volumes(&DeviceBatteryVolumesEvent {
        device_battery_volume: vec![
            entry(
                DeviceType::KDeviceTypeHandController,
                Some(SideType::KSideRight),
                true,
                43,
            ),
            entry(DeviceType::KDeviceTypeHead, None, true, 87),
            entry(
                DeviceType::KDeviceTypeHandController,
                Some(SideType::KSideLeft),
                true,
                0,
            ),
            entry(DeviceType::KDeviceTypeHandController, None, true, 99),
        ],
    });
    let snap = hub.snapshot();
    assert_eq!(snap.hmd_battery_percent, 87);
    assert_eq!(snap.left_controller.battery_percent, 0);
    assert_eq!(snap.right_controller.battery_percent, 43);
    // A VR stop clears inputs but keeps the readings.
    hub.reset_tracking_inputs();
    assert_eq!(hub.snapshot().right_controller.battery_percent, 43);
    hub.on_battery_volumes(&DeviceBatteryVolumesEvent {
        device_battery_volume: vec![entry(
            DeviceType::KDeviceTypeHandController,
            Some(SideType::KSideRight),
            false,
            100,
        )],
    });
    assert_eq!(hub.snapshot().right_controller.battery_percent, -1);
    assert_eq!(hub.snapshot().left_controller.battery_percent, 0);
    hub.reset_device_batteries();
    assert_eq!(hub.snapshot().hmd_battery_percent, -1);
    assert_eq!(hub.snapshot().left_controller.battery_percent, -1);
}

#[test]
fn hub_ownership_survives_a_stale_session_teardown() {
    let hub = VrTrackingHub::new();
    assert!(hub.held_by(1) && hub.release(1)); // unowned: anyone may reset
    hub.claim(1);
    hub.claim(2); // a reconnect took over before session 1 finished closing
    assert!(!hub.held_by(1));
    assert!(!hub.release(1));
    assert!(hub.held_by(2));
    assert!(hub.release(2));
    assert!(hub.held_by(1));
}

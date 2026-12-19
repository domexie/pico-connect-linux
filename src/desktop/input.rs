//! Linux `/dev/uinput` virtual mouse & keyboard input injector.
//!
//! Translates PICO Connect desktop input events (`MotionEvent`, `MultiMotionEvent`,
//! `MultipleTouchEvent`, `InputDeviceEvent`) into Linux kernel evdev events so pointer
//! clicks, scrolling, and keyboard typing work on both Wayland (KDE Plasma) and X11!

use super::{
    display::{LogicalMonitorRect, fill_missing_display_rects},
    pointer::{LayoutBounds, Pointer, PointerBackend, point_with_bounds},
};
use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::io::Write;
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};

use tracing::{debug, info, warn};

use crate::proto::ps_rpc::{
    ControllerButtonEvent, SideType,
    pico_connect::{
        DisplayInfo, InputDeviceEvent, InputDeviceType, MotionEvent, MultiMotionActionMasked,
        MultiMotionEvent, MultipleTouchEvent, TouchEventType,
    },
};

// Linux evdev constants
const MAX_REGISTERED_KEY: i32 = 248;
const EV_SYN: u16 = 0x00;
const EV_KEY: u16 = 0x01;
const EV_REL: u16 = 0x02;
const EV_ABS: u16 = 0x03;

const SYN_REPORT: u16 = 0x00;
const REL_X: u16 = 0x00;
const REL_Y: u16 = 0x01;
const REL_HWHEEL: u16 = 0x06;
const REL_WHEEL: u16 = 0x08;
const REL_WHEEL_HI_RES: u16 = 0x0b;
const REL_HWHEEL_HI_RES: u16 = 0x0c;
const ABS_X: u16 = 0x00;
const ABS_Y: u16 = 0x01;

pub(super) const BTN_LEFT: u16 = 0x110;
pub(super) const BTN_RIGHT: u16 = 0x111;
pub(super) const BTN_MIDDLE: u16 = 0x112;

// uinput ioctl numbers (x86_64 Linux)
const UI_DEV_CREATE: libc::c_ulong = 0x5501;
const UI_DEV_DESTROY: libc::c_ulong = 0x5502;
const UI_SET_EVBIT: libc::c_ulong = 0x4004_5564;
const UI_SET_KEYBIT: libc::c_ulong = 0x4004_5565;
const UI_SET_RELBIT: libc::c_ulong = 0x4004_5566;
const UI_SET_ABSBIT: libc::c_ulong = 0x4004_5567;
const UI_ABS_SETUP: libc::c_ulong = 0x401c_5504;
const UI_DEV_SETUP: libc::c_ulong = 0x405c_5503;

pub(super) const ABS_MAX: i32 = 32767;

#[repr(C)]
struct InputId {
    bustype: u16,
    vendor: u16,
    product: u16,
    version: u16,
}

#[repr(C)]
struct UinputSetup {
    id: InputId,
    name: [u8; 80],
    ff_effects_max: u32,
}

#[repr(C)]
struct InputAbsinfo {
    value: i32,
    minimum: i32,
    maximum: i32,
    fuzz: i32,
    flat: i32,
    resolution: i32,
}

#[repr(C)]
struct UinputAbsSetup {
    code: u16,
    absinfo: InputAbsinfo,
}

#[repr(C)]
pub(super) struct InputEvent {
    tv_sec: libc::time_t,
    tv_usec: libc::suseconds_t,
    type_: u16,
    code: u16,
    value: i32,
}

impl InputEvent {
    fn new(type_: u16, code: u16, value: i32) -> Self {
        Self {
            tv_sec: 0,
            tv_usec: 0,
            type_,
            code,
            value,
        }
    }
}

/// uinput absolute pointer (KDE Plasma / X11): events go into the shared virtual
/// keyboard+mouse device's report, with hi-res wheel events plus whole notches.
#[derive(Default)]
struct UinputPointer {
    scroll_rem_x: f64,
    scroll_rem_y: f64,
}

impl PointerBackend for UinputPointer {
    fn native(&self) -> bool {
        false
    }
    fn reset_scroll(&mut self) {
        self.scroll_rem_x = 0.0;
        self.scroll_rem_y = 0.0;
    }
    fn absolute_norm(&mut self, batch: &mut Vec<InputEvent>, x: f32, y: f32) {
        if !x.is_finite() || !y.is_finite() {
            return;
        }
        batch.push(InputEvent::new(
            EV_ABS,
            ABS_X,
            (x.clamp(0.0, 1.0) * ABS_MAX as f32) as i32,
        ));
        batch.push(InputEvent::new(
            EV_ABS,
            ABS_Y,
            (y.clamp(0.0, 1.0) * ABS_MAX as f32) as i32,
        ));
    }
    fn absolute(&mut self, batch: &mut Vec<InputEvent>, x: u32, y: u32, w: u32, h: u32) {
        self.absolute_norm(batch, x as f32 / w as f32, y as f32 / h as f32);
    }
    fn relative(&mut self, batch: &mut Vec<InputEvent>, dx: f64, dy: f64) {
        if dx != 0.0 {
            batch.push(InputEvent::new(EV_REL, REL_X, dx as i32));
        }
        if dy != 0.0 {
            batch.push(InputEvent::new(EV_REL, REL_Y, dy as i32));
        }
    }
    fn button(&mut self, batch: &mut Vec<InputEvent>, code: u16, down: bool) {
        batch.push(InputEvent::new(EV_KEY, code, i32::from(down)));
    }
    fn scroll(
        &mut self,
        batch: &mut Vec<InputEvent>,
        horizontal: bool,
        ticks: f64,
        _continuous: bool,
    ) {
        let (hi_code, lo_code) = if horizontal {
            (REL_HWHEEL_HI_RES, REL_HWHEEL)
        } else {
            (REL_WHEEL_HI_RES, REL_WHEEL)
        };
        let hi_res = (ticks * 120.0).round().clamp(-14_400.0, 14_400.0) as i32;
        if hi_res != 0 {
            batch.push(InputEvent::new(EV_REL, hi_code, hi_res));
        }
        let rem = if horizontal {
            &mut self.scroll_rem_x
        } else {
            &mut self.scroll_rem_y
        };
        *rem += ticks;
        let whole = rem.trunc();
        if whole.abs() >= 1.0 {
            *rem -= whole;
            batch.push(InputEvent::new(
                EV_REL,
                lo_code,
                (whole as i32).clamp(-120, 120),
            ));
        }
    }
}

/// Borrow the report as the kernel ABI bytes, without allocating or copying.
fn encode_report(events: &[InputEvent]) -> &[u8] {
    const _: () = assert!(
        std::mem::size_of::<InputEvent>()
            == std::mem::size_of::<libc::time_t>() + std::mem::size_of::<libc::suseconds_t>() + 8
    );
    // SAFETY: repr(C), initialized integer fields and no padding (asserted above).
    unsafe { std::slice::from_raw_parts(events.as_ptr().cast(), std::mem::size_of_val(events)) }
}

// PICO's MultipleTouchEvent has no contact ID. Use a single native contact
// rather than guessing identities from positions or event order.
struct Touchscreen {
    file: File,
    down: bool,
    id: i32,
    events: Vec<InputEvent>,
}

impl Touchscreen {
    /// The kernel's name for the device (`inputNN`), from `UI_GET_SYSNAME`.
    fn sysname(&self) -> Option<String> {
        let mut buf = [0u8; 64];
        // _IOC(_IOC_READ, 'U', 44, 64)
        let req: libc::c_ulong = (2 << 30) | (64 << 16) | (0x55 << 8) | 44;
        // SAFETY: the kernel writes at most 64 bytes into `buf`.
        if unsafe { libc::ioctl(self.file.as_raw_fd(), req, buf.as_mut_ptr()) } < 0 {
            return None;
        }
        let len = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
        String::from_utf8(buf[..len].to_vec()).ok()
    }

    fn open() -> std::io::Result<Self> {
        let file = OpenOptions::new().write(true).open("/dev/uinput")?;
        let fd = file.as_raw_fd();
        let check = |rc| {
            if rc < 0 {
                Err(std::io::Error::last_os_error())
            } else {
                Ok(())
            }
        };
        unsafe {
            check(libc::ioctl(fd, 0x4004_556e_u64, 1))?; // UI_SET_PROPBIT, INPUT_PROP_DIRECT
            for kind in [EV_KEY, EV_ABS] {
                check(libc::ioctl(fd, UI_SET_EVBIT, i32::from(kind)))?;
            }
            check(libc::ioctl(fd, UI_SET_KEYBIT, 0x14a))?; // BTN_TOUCH
            for (code, maximum) in [
                (ABS_X, ABS_MAX),
                (ABS_Y, ABS_MAX),
                (0x2f, 0),
                (0x35, ABS_MAX),
                (0x36, ABS_MAX),
                (0x39, 65535),
            ] {
                let abs = UinputAbsSetup {
                    code,
                    absinfo: InputAbsinfo {
                        value: 0,
                        minimum: 0,
                        maximum,
                        fuzz: 0,
                        flat: 0,
                        resolution: 0,
                    },
                };
                check(libc::ioctl(fd, UI_SET_ABSBIT, i32::from(code)))?;
                check(libc::ioctl(fd, UI_ABS_SETUP, &abs))?;
            }
            let mut name = [0; 80];
            let label = b"PICO Connect Touchscreen";
            name[..label.len()].copy_from_slice(label);
            check(libc::ioctl(
                fd,
                UI_DEV_SETUP,
                &UinputSetup {
                    id: InputId {
                        bustype: 3,
                        vendor: 0x2d40,
                        product: 2,
                        version: 1,
                    },
                    name,
                    ff_effects_max: 0,
                },
            ))?;
            check(libc::ioctl(fd, UI_DEV_CREATE))?;
        }
        Ok(Self {
            file,
            down: false,
            id: 0,
            events: Vec::with_capacity(7),
        })
    }

    fn report(&mut self, action: i32, xy: Option<(f32, f32)>) {
        self.events.clear();
        let mut push = |type_, code, value| {
            self.events.push(InputEvent {
                tv_sec: 0,
                tv_usec: 0,
                type_,
                code,
                value,
            })
        };
        match action {
            0 if !self.down && xy.is_some() => {
                self.down = true;
                self.id = (self.id + 1) & 65535;
                push(EV_KEY, 0x14a, 1);
                push(EV_ABS, 0x39, self.id);
            }
            1 | 3 if self.down => {
                self.down = false;
                push(EV_KEY, 0x14a, 0);
                push(EV_ABS, 0x39, -1);
            }
            2 if self.down && xy.is_some() => {}
            _ => return,
        }
        if let Some((x, y)) = xy.filter(|_| self.down) {
            let axis = |v: f32| (v.clamp(0., 1.) * ABS_MAX as f32).round() as i32;
            for (code, val) in [(0x35, x), (0x36, y), (ABS_X, x), (ABS_Y, y)] {
                push(EV_ABS, code, axis(val));
            }
        }
        push(EV_SYN, SYN_REPORT, 0);
        if let Err(e) = self.file.write_all(encode_report(&self.events)) {
            warn!("touch report failed: {e}");
        }
    }
}

/// Bind the virtual touchscreen `inputNN` to `output` in KWin (`InputDevice.outputName`).
fn bind_touchscreen_to_output(sysname: &str, output: &str) {
    for _ in 0..30 {
        let event = std::fs::read_dir(format!("/sys/devices/virtual/input/{sysname}"))
            .ok()
            .and_then(|dir| {
                dir.flatten()
                    .map(|e| e.file_name().to_string_lossy().into_owned())
                    .find(|n| n.starts_with("event"))
            });
        if let Some(event) = event {
            let ok = std::process::Command::new("busctl")
                .args([
                    "--user",
                    "set-property",
                    "org.kde.KWin",
                    &format!("/org/kde/KWin/InputDevice/{event}"),
                    "org.kde.KWin.InputDevice",
                    "outputName",
                    "s",
                    output,
                ])
                .stderr(std::process::Stdio::null())
                .status()
                .is_ok_and(|s| s.success());
            if ok {
                info!(device = %event, output, "virtual touchscreen bound to its output");
                return;
            }
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    warn!(
        sysname,
        output, "could not bind the virtual touchscreen to its output (KWin DBus)"
    );
}

fn panel_position(transform: &str, x: f32, y: f32) -> Option<(f32, f32)> {
    if !x.is_finite() || !y.is_finite() {
        return None;
    }
    Some(match transform {
        "Normal" => (x, y),
        "90" => (y, 1. - x),
        "180" => (1. - x, 1. - y),
        "270" => (1. - y, x),
        "Flipped" => (1. - x, y),
        "Flipped90" => (y, x),
        "Flipped180" => (x, 1. - y),
        "Flipped270" => (1. - y, 1. - x),
        _ => return None,
    })
}

fn scroll_motion(action: i32, axis: i32, value: i32) -> Option<(u16, i32)> {
    // Android AXIS_VSCROLL=9, AXIS_HSCROLL=10. A legacy ACTION_SCROLL
    // without the Android axis number is vertical.
    if value == 0 || !(action == 8 || matches!(action, 2 | 7) && matches!(axis, 9 | 10)) {
        return None;
    }
    Some((
        if axis == 10 { REL_HWHEEL } else { REL_WHEEL },
        value.clamp(-120, 120),
    ))
}

fn motion_scroll_ticks(value: i32) -> f64 {
    if value.abs() <= 12 {
        f64::from(value)
    } else {
        (f64::from(value) / 120.0).clamp(-12.0, 12.0)
    }
}

const JOYSTICK_DEADZONE: f64 = 0.20;
/// `ControllerButtonEvent.state` bit of the A / X button (as the SteamVR driver reads it).
const CONTROLLER_AX_CLICK: u32 = 1 << 0;
const JOYSTICK_DOMINANT_THRESHOLD: f64 = 0.40;
const JOYSTICK_CROSS_SUPPRESS: f64 = 0.35;
const JOYSTICK_MAX_RATE_TICKS_PER_SEC: f64 = 18.0;
const JOYSTICK_STALE_TIMEOUT: Duration = Duration::from_millis(300);
const NATIVE_SCROLL_SUPPRESS: Duration = Duration::from_millis(500);
const HOVER_AIM_MAX_AGE: Duration = Duration::from_secs(2);

/// Press-and-hold on the headset that is released without dragging becomes a right click.
/// The headset only forwards Android touch actions (down/move/up, see
/// `DesktopGLSurfaceView.h()`) and never a button state, so a long press can only be
/// recognised by timing here. Override the threshold with `PICO_LONG_PRESS_MS`.
const LONG_PRESS_MIN: Duration = Duration::from_millis(450);
/// Movement beyond this fraction of the display turns the press into a (left) drag. Pulling
/// a controller trigger or pinching jerks the ray by 1-4 % of the panel (measured), so the
/// first moments of a press allow more before a click becomes a drag.
const PRESS_SLOP: f32 = 0.025;
const PRESS_SLOP_EARLY: f32 = 0.05;
const PRESS_SLOP_EARLY_FOR: Duration = Duration::from_millis(150);
/// A synthesized click keeps the button down this long. Press and release in the same input
/// frame (a zero-length click) is dropped by KDE: quick trigger taps never clicked.
const CLICK_HOLD: Duration = Duration::from_millis(40);

/// Whether a press that moved `(dx, dy)` (display fractions) `held` after going down is a drag.
fn beyond_slop(held: Duration, dx: f32, dy: f32) -> bool {
    let slop = if held < PRESS_SLOP_EARLY_FOR {
        PRESS_SLOP_EARLY
    } else {
        PRESS_SLOP
    };
    dx.abs() > slop || dy.abs() > slop
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Press {
    /// Button still held; becomes a right click if held long enough, otherwise left.
    Pending,
    /// Left button is down and was reported to the host.
    LeftDown,
}

/// Clock used for the press gesture. Tests replace it to drive time deterministically.
#[cfg(not(test))]
fn input_now() -> Instant {
    Instant::now()
}

#[cfg(test)]
fn input_now() -> Instant {
    TEST_NOW.with(|c| c.get())
}

#[cfg(test)]
thread_local! {
    static TEST_NOW: std::cell::Cell<Instant> = std::cell::Cell::new(Instant::now());
}

fn parse_long_press_ms(val: Option<&str>, default: Duration) -> Duration {
    val.and_then(|s| s.parse::<u64>().ok())
        .map(Duration::from_millis)
        .filter(|d| !d.is_zero())
        .unwrap_or(default)
}

fn map_joystick_axes(jx: f32, jy: f32, swapped_legacy: bool) -> (f32, f32) {
    if swapped_legacy { (-jy, -jx) } else { (jx, jy) }
}

fn joystick_scroll_velocity(x: f32, y: f32, speed: f64, invert_y: bool) -> (f64, f64) {
    let mut ax = if x.is_finite() { f64::from(x) } else { 0.0 };
    let mut ay = if y.is_finite() { f64::from(y) } else { 0.0 };
    if ay.abs() > JOYSTICK_DOMINANT_THRESHOLD && ax.abs() < JOYSTICK_CROSS_SUPPRESS {
        ax = 0.0;
    } else if ax.abs() > JOYSTICK_DOMINANT_THRESHOLD && ay.abs() < JOYSTICK_CROSS_SUPPRESS {
        ay = 0.0;
    }
    let curve = |v: f64| -> f64 {
        let mag = v.abs();
        if mag <= JOYSTICK_DEADZONE {
            0.0
        } else {
            let norm = ((mag - JOYSTICK_DEADZONE) / (1.0 - JOYSTICK_DEADZONE)).clamp(0.0, 1.0);
            v.signum() * norm.powf(1.6) * JOYSTICK_MAX_RATE_TICKS_PER_SEC * speed
        }
    };
    let vx = curve(ax);
    let mut vy = curve(ay);
    if invert_y {
        vy = -vy;
    }
    (vx, vy)
}

fn parse_joystick_invert(val: Option<&str>) -> bool {
    val != Some("0")
}

struct JoystickScroller {
    enabled: bool,
    speed: f64,
    invert_y: bool,
    swap_axes_override: Option<bool>,
    left: Option<(f32, f32, Instant)>,
    right: Option<(f32, f32, Instant)>,
    last_tick: Option<Instant>,
    last_native_scroll: Option<Instant>,
    scrolling: bool,
    /// Wheel notches owed per axis (horizontal, vertical): the stick scrolls like a mouse
    /// wheel, whole notches at a rate set by how far it is pushed.
    wheel_acc: (f64, f64),
}

impl JoystickScroller {
    fn from_env() -> Self {
        let enabled = std::env::var("PICO_JOYSTICK_SCROLL").as_deref() != Ok("0");
        let speed = std::env::var("PICO_JOYSTICK_SCROLL_SPEED")
            .ok()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .map(|v| v.clamp(0.1, 5.0))
            .unwrap_or(1.0);
        let invert_y =
            parse_joystick_invert(std::env::var("PICO_JOYSTICK_SCROLL_INVERT").ok().as_deref());
        let swap_axes_override = match std::env::var("PICO_JOYSTICK_SWAP_AXES").as_deref() {
            Ok("1") => Some(true),
            Ok("0") => Some(false),
            _ => None,
        };
        Self {
            enabled,
            speed,
            invert_y,
            swap_axes_override,
            left: None,
            right: None,
            last_tick: None,
            last_native_scroll: None,
            scrolling: false,
            wheel_acc: (0.0, 0.0),
        }
    }

    /// Whole wheel notches to send for velocity `v` (notches/s) over `dt` seconds on one axis.
    /// The first notch of a push is sent at once, the rest at the stick's rate.
    fn take_notches(acc: &mut f64, v: f64, dt: f64) -> f64 {
        if v == 0.0 {
            *acc = 0.0;
            return 0.0;
        }
        if *acc == 0.0 || acc.signum() != v.signum() {
            *acc = v.signum() * 0.999;
        }
        *acc += v * dt;
        let n = acc.trunc();
        *acc -= n;
        n
    }

    fn note_native_scroll(&mut self, now: Instant) {
        self.last_native_scroll = Some(now);
    }

    fn update_hand(&mut self, hand: SideType, active: bool, x: f32, y: f32, now: Instant) {
        let slot = match hand {
            SideType::KSideLeft => &mut self.left,
            SideType::KSideRight => &mut self.right,
            _ => return,
        };
        if active && x.is_finite() && y.is_finite() {
            *slot = Some((x, y, now));
        } else {
            *slot = None;
        }
    }

    fn pick_velocity(&self, now: Instant) -> (f64, f64) {
        if !self.enabled {
            return (0.0, 0.0);
        }
        if self
            .last_native_scroll
            .is_some_and(|t| now.saturating_duration_since(t) < NATIVE_SCROLL_SUPPRESS)
        {
            return (0.0, 0.0);
        }
        let fresh = |slot: Option<(f32, f32, Instant)>| {
            slot.filter(|&(_, _, ts)| now.saturating_duration_since(ts) < JOYSTICK_STALE_TIMEOUT)
                .map(|(x, y, _)| (x, y))
        };
        let best = match (fresh(self.left), fresh(self.right)) {
            (Some((lx, ly)), Some((rx, ry))) => {
                if rx * rx + ry * ry > lx * lx + ly * ly {
                    Some((rx, ry))
                } else {
                    Some((lx, ly))
                }
            }
            (l, r) => l.or(r),
        };
        match best {
            Some((x, y)) => joystick_scroll_velocity(x, y, self.speed, self.invert_y),
            None => (0.0, 0.0),
        }
    }

    fn is_active_at(&self, now: Instant) -> bool {
        if !self.enabled {
            return false;
        }
        if self.scrolling {
            return true;
        }
        let (vx, vy) = self.pick_velocity(now);
        vx != 0.0 || vy != 0.0
    }

    fn clear_sticks(&mut self) {
        self.left = None;
        self.right = None;
        self.last_tick = None;
    }
}

pub struct VirtualInputDevice {
    file: Option<File>,
    pointer: Box<dyn PointerBackend>,
    outputs: HashMap<String, String>,
    rects: HashMap<String, LogicalMonitorRect>,
    bounds: Option<LayoutBounds>,
    /// uinput path: the displays `rects` were filled from, the layout cache generation they
    /// came from, and when a background refresh was last requested. Outputs that are not
    /// shared with the headset (e.g. the HMD's own DP output toggling for DP-VR) still move
    /// the workspace, so the layout is re-checked while the pointer is in use.
    layout_displays: Vec<DisplayInfo>,
    layout_gen: u64,
    layout_checked: Option<std::time::Instant>,
    passive_hover: bool,
    last_hover: Option<(String, f32, f32, Instant)>,
    last_hover_aimed: bool,
    joystick: JoystickScroller,
    last_scroll_log: Option<(Instant, u8, i32, i32)>,
    touch: Option<Touchscreen>,
    touch_target: Option<(String, String)>,
    /// Press-and-hold gesture recogniser for the headset pointer (`None` = no press).
    press: Option<(Press, Instant, f32, f32)>,
    /// Button of a synthesized click still held, and when to release it.
    click_release: Option<(u16, Instant)>,
    /// A / X held per hand (bit 0 left, bit 1 right): the right mouse button.
    ax_held: u8,
    /// Touch input mode (KDE): presses become touches, on one virtual touchscreen per output
    /// (KWin maps a touchscreen to a single output), keyed by output name with the output's
    /// transform. The ray's hover does not move the mouse then (the headset draws its own).
    /// `None` when off.
    kde_touch: Option<HashMap<String, (Touchscreen, String)>>,
    long_press_min: Duration,
    /// Coalesce all events of one input report into a single uinput write.
    /// A click otherwise costs one write for the button, one per axis and one
    /// for SYN_REPORT, adding avoidable syscall latency to the control path.
    pending: Vec<InputEvent>,
}

impl VirtualInputDevice {
    pub fn try_open() -> Self {
        let backend = super::backend::primary();
        let native = if backend.native_pointer() {
            Pointer::open()
                .map_err(|e| {
                    warn!(
                        backend = backend.name(),
                        "Wayland virtual pointer unavailable: {e}"
                    )
                })
                .ok()
        } else {
            None
        };
        let x11 = if native.is_none()
            && std::env::var_os("DISPLAY").is_some()
            && std::env::var_os("WAYLAND_DISPLAY").is_none()
            && std::env::var("XDG_SESSION_TYPE").as_deref() != Ok("wayland")
        {
            super::x11_pointer::X11Pointer::open()
                .map_err(|e| warn!("XTEST unavailable, using uinput mouse: {e}"))
                .ok()
        } else {
            None
        };
        let file = Self::create_uinput(native.is_none() && x11.is_none())
            .map_err(|e| warn!("uinput unavailable: {e}"))
            .ok();
        let pointer: Box<dyn PointerBackend> = match (native, x11) {
            (Some(p), _) => {
                info!(
                    backend = backend.name(),
                    "desktop mouse uses the Wayland virtual pointer"
                );
                Box::new(p)
            }
            (None, Some(p)) => {
                info!("desktop mouse uses X11 XTEST");
                Box::new(p)
            }
            (None, None) => Box::new(UinputPointer::default()),
        };
        let native_pointer = pointer.native();
        Self {
            file,
            pointer,
            outputs: HashMap::new(),
            rects: HashMap::new(),
            bounds: None,
            layout_displays: Vec::new(),
            layout_gen: 0,
            layout_checked: None,
            passive_hover: !native_pointer
                || std::env::var("PICO_POINTER_HOVER").as_deref() == Ok("1"),
            last_hover: None,
            last_hover_aimed: false,
            joystick: JoystickScroller::from_env(),
            last_scroll_log: None,
            pending: Vec::with_capacity(8),
            touch: (native_pointer && std::env::var_os("PICO_TOUCH_OUTPUT").is_some())
                .then(|| {
                    Touchscreen::open()
                        .map_err(|e| warn!("native touch unavailable: {e}"))
                        .ok()
                })
                .flatten(),
            touch_target: None,
            press: None,
            click_release: None,
            ax_held: 0,
            kde_touch: None,
            long_press_min: parse_long_press_ms(
                std::env::var("PICO_LONG_PRESS_MS").ok().as_deref(),
                LONG_PRESS_MIN,
            ),
        }
    }

    pub fn set_layout(&mut self, displays: &[DisplayInfo]) {
        self.outputs = displays
            .iter()
            .map(|d| (d.display_id.clone(), d.display_name.clone()))
            .collect();
        self.last_hover = None;
        self.last_hover_aimed = false;
        let backend = super::backend::primary();
        if self.pointer.native() {
            // Compositor-native pointer: positions live in the compositor's logical layout.
            self.rects = backend.logical_rects();
            if let Some(touch) = &mut self.touch {
                touch.report(3, None);
                self.touch_target = (|| {
                    let output = std::env::var("PICO_TOUCH_OUTPUT").ok()?;
                    let transform = backend.output_transform(&output)?;
                    panel_position(&transform, 0., 0.)?;
                    Some((output, transform))
                })();
            }
        } else {
            // Runs on the session event loop: never let a slow kscreen-doctor stall it.
            self.rects = super::display::detect_logical_rects_bounded(Duration::from_millis(400));
            self.layout_gen = super::display::cached_logical_rects().0;
            self.layout_displays = displays.to_vec();
            self.layout_checked = Some(std::time::Instant::now());
            fill_missing_display_rects(&mut self.rects, displays);
        }
        self.bounds = LayoutBounds::from_rects(&self.rects);
        self.refresh_touchscreens();
    }

    /// Turn touch input mode on or off (uinput backends, i.e. KDE; niri uses
    /// `PICO_TOUCH_OUTPUT`).
    pub fn set_touch_mode(&mut self, on: bool) {
        if self.pointer.native() || on == self.kde_touch.is_some() {
            return;
        }
        if on {
            self.kde_touch = Some(HashMap::new());
            self.refresh_touchscreens();
            info!("desktop touch input on");
        } else {
            for (touch, _) in self
                .kde_touch
                .take()
                .into_iter()
                .flat_map(|m| m.into_values())
            {
                let mut touch = touch;
                touch.report(3, None);
            }
            info!("desktop touch input off");
        }
    }

    /// One touchscreen per output of the current layout, bound to it in KWin.
    fn refresh_touchscreens(&mut self) {
        let Some(screens) = self.kde_touch.as_mut() else {
            return;
        };
        let wanted: std::collections::HashSet<String> = self.outputs.values().cloned().collect();
        screens.retain(|name, _| wanted.contains(name));
        let backend = super::backend::primary();
        for name in wanted {
            let transform = backend
                .output_transform(&name)
                .unwrap_or_else(|| "Normal".into());
            if let Some(entry) = screens.get_mut(&name) {
                entry.1 = transform;
                continue;
            }
            match Touchscreen::open() {
                Ok(touch) => {
                    if let Some(sys) = touch.sysname() {
                        let output = name.clone();
                        std::thread::spawn(move || bind_touchscreen_to_output(&sys, &output));
                    }
                    screens.insert(name, (touch, transform));
                }
                Err(e) => warn!(output = %name, "virtual touchscreen unavailable: {e}"),
            }
        }
    }

    fn native_touch(&mut self, id: &str, action: i32, x: f32, y: f32) -> bool {
        if let Some(screens) = self.kde_touch.as_mut() {
            // A pointer press while A / X is held is the headset's select for that button.
            if action == 0 && self.ax_held != 0 {
                return true;
            }
            let Some((touch, transform)) = self.outputs.get(id).and_then(|o| screens.get_mut(o))
            else {
                return false;
            };
            // KWin maps touch positions on the panel's native orientation.
            touch.report(action, panel_position(transform, x, y));
            return true;
        }
        let Some((output, transform)) = &self.touch_target else {
            return false;
        };
        if self.outputs.get(id) != Some(output) {
            return false;
        }
        let Some(touch) = &mut self.touch else {
            return false;
        };
        touch.report(action, panel_position(transform, x, y));
        true
    }

    fn create_uinput(mouse: bool) -> anyhow::Result<File> {
        let file = OpenOptions::new().write(true).open("/dev/uinput")?;
        let fd = file.as_raw_fd();

        unsafe {
            let ioctl_u = |req: libc::c_ulong, val: libc::c_int| -> anyhow::Result<()> {
                if libc::ioctl(fd, req, val) < 0 {
                    Err(std::io::Error::last_os_error().into())
                } else {
                    Ok(())
                }
            };

            ioctl_u(UI_SET_EVBIT, EV_KEY as i32)?;
            ioctl_u(UI_SET_EVBIT, EV_SYN as i32)?;
            for key in 1..=MAX_REGISTERED_KEY {
                let _ = ioctl_u(UI_SET_KEYBIT, key);
            }
            if mouse {
                ioctl_u(UI_SET_EVBIT, EV_REL as i32)?;
                ioctl_u(UI_SET_EVBIT, EV_ABS as i32)?;
                for code in [BTN_LEFT, BTN_RIGHT, BTN_MIDDLE] {
                    ioctl_u(UI_SET_KEYBIT, code as i32)?;
                }
                ioctl_u(UI_SET_RELBIT, REL_X as i32)?;
                ioctl_u(UI_SET_RELBIT, REL_Y as i32)?;
                ioctl_u(UI_SET_RELBIT, REL_WHEEL as i32)?;
                ioctl_u(UI_SET_RELBIT, REL_HWHEEL as i32)?;
                ioctl_u(UI_SET_RELBIT, REL_WHEEL_HI_RES as i32)?;
                ioctl_u(UI_SET_RELBIT, REL_HWHEEL_HI_RES as i32)?;

                ioctl_u(UI_SET_ABSBIT, ABS_X as i32)?;
                ioctl_u(UI_SET_ABSBIT, ABS_Y as i32)?;

                for code in [ABS_X, ABS_Y] {
                    let abs = UinputAbsSetup {
                        code,
                        absinfo: InputAbsinfo {
                            value: 0,
                            minimum: 0,
                            maximum: ABS_MAX,
                            fuzz: 0,
                            flat: 0,
                            resolution: 0,
                        },
                    };
                    if libc::ioctl(fd, UI_ABS_SETUP, &abs as *const UinputAbsSetup) < 0 {
                        return Err(std::io::Error::last_os_error().into());
                    }
                }
            }
            let mut name = [0u8; 80];
            let label = b"PICO Connect Virtual Input";
            name[..label.len()].copy_from_slice(label);
            let setup = UinputSetup {
                id: InputId {
                    bustype: 0x06, // BUS_VIRTUAL
                    vendor: 0x2D40,
                    product: 0x0001,
                    version: 1,
                },
                name,
                ff_effects_max: 0,
            };
            if libc::ioctl(fd, UI_DEV_SETUP, &setup as *const UinputSetup) < 0 {
                return Err(std::io::Error::last_os_error().into());
            }
            if libc::ioctl(fd, UI_DEV_CREATE) < 0 {
                return Err(std::io::Error::last_os_error().into());
            }
        }
        Ok(file)
    }

    /// Queue one event: pointer events go to the pointer backend, everything else (keyboard)
    /// into the uinput report.
    fn emit(&mut self, type_: u16, code: u16, value: i32) {
        match (type_, code) {
            (EV_KEY, BTN_LEFT | BTN_RIGHT | BTN_MIDDLE) => {
                self.pointer.button(&mut self.pending, code, value != 0)
            }
            (EV_REL, REL_HWHEEL | REL_WHEEL) => self.pointer.scroll(
                &mut self.pending,
                code == REL_HWHEEL,
                f64::from(value),
                false,
            ),
            (EV_REL, REL_X) => self.pointer.relative(&mut self.pending, value.into(), 0.),
            (EV_REL, REL_Y) => self.pointer.relative(&mut self.pending, 0., value.into()),
            _ => self.pending.push(InputEvent::new(type_, code, value)),
        }
    }

    fn sync(&mut self) {
        self.pointer.frame();
        if self.pending.is_empty() {
            return;
        }
        let Some(ref mut f) = self.file else {
            self.pending.clear();
            return;
        };
        self.pending.push(InputEvent::new(EV_SYN, SYN_REPORT, 0));
        let report = encode_report(&self.pending);
        let _ = f.write_all(report);
        self.pending.clear();
    }

    fn move_abs_norm(&mut self, x_norm: f32, y_norm: f32) {
        self.pointer
            .absolute_norm(&mut self.pending, x_norm, y_norm);
    }

    /// uinput path: pick up a newer cached layout, and ask for a fresh one every 2 s.
    fn sync_layout(&mut self) {
        // Only once `set_layout` has established a uinput layout.
        let Some(checked) = self.layout_checked.filter(|_| !self.pointer.native()) else {
            return;
        };
        let now = std::time::Instant::now();
        if now.duration_since(checked) >= Duration::from_secs(2) {
            self.layout_checked = Some(now);
            super::display::request_logical_rects_refresh();
        }
        let (gen_, rects) = super::display::cached_logical_rects();
        if gen_ == self.layout_gen {
            return;
        }
        self.layout_gen = gen_;
        let mut rects = rects;
        fill_missing_display_rects(&mut rects, &self.layout_displays);
        if rects != self.rects {
            info!(?rects, "desktop layout changed; remapping pointer input");
            self.bounds = LayoutBounds::from_rects(&rects);
            self.rects = rects;
        }
    }

    fn aim(&mut self, id: &str, x: f32, y: f32) -> bool {
        self.sync_layout();
        let mapped = self
            .outputs
            .get(id)
            .and_then(|o| point_with_bounds(&self.rects, self.bounds, o, x, y));
        let Some((px, py, w, h)) = mapped else {
            // A stale monitor ID must not click on the remaining desktop.
            if super::backend::primary().requires_exact_monitor(id) {
                return false;
            }
            // Preserve upstream KDE/X11 direct uinput positioning when display_id is
            // empty or the output rect wasn't mapped (e.g. X11 or early events).
            if !self.pointer.native() && x.is_finite() && y.is_finite() {
                self.move_abs_norm(x, y);
                return true;
            }
            return false;
        };
        self.pointer.absolute(&mut self.pending, px, py, w, h);
        true
    }

    fn aim_last_hover_if_fresh(&mut self) {
        if self.last_hover_aimed {
            return;
        }
        let Some((id, x, y, ts)) = self.last_hover.as_ref() else {
            return;
        };
        if ts.elapsed() >= HOVER_AIM_MAX_AGE {
            self.last_hover = None;
            return;
        }
        let (id, x, y) = (id.clone(), *x, *y);
        if self.aim(&id, x, y) {
            self.last_hover_aimed = true;
        }
    }

    fn stop_smooth_scroll(&mut self) {
        self.pointer.stop_smooth_scroll();
    }

    fn emit_scroll_ticks(&mut self, horizontal: bool, ticks: f64, continuous: bool) {
        if !ticks.is_finite() || ticks.abs() < 1e-4 {
            return;
        }
        self.pointer
            .scroll(&mut self.pending, horizontal, ticks, continuous);
    }

    pub fn release_buttons(&mut self) {
        self.last_hover = None;
        self.last_hover_aimed = false;
        self.reset_joystick_scroll();
        // Forget any press still being classified so it cannot fire a click afterwards.
        self.press = None;
        self.click_release = None;
        self.ax_held = 0;
        if let Some(touch) = &mut self.touch {
            touch.report(3, None);
        }
        for (touch, _) in self.kde_touch.iter_mut().flat_map(|m| m.values_mut()) {
            touch.report(3, None);
        }
        for code in [BTN_LEFT, BTN_RIGHT, BTN_MIDDLE] {
            self.emit(EV_KEY, code, 0);
        }
        self.sync();
    }

    fn should_log_scroll(&mut self, kind: u8, a: i32, b: i32) -> bool {
        let now = Instant::now();
        let emit = match self.last_scroll_log {
            Some((prev_t, pk, pa, pb)) => {
                pk != kind
                    || pa != a
                    || pb != b
                    || now.saturating_duration_since(prev_t) >= Duration::from_millis(500)
            }
            None => true,
        };
        if emit {
            self.last_scroll_log = Some((now, kind, a, b));
        }
        emit
    }

    pub fn handle_controller_button(&mut self, ev: &ControllerButtonEvent) {
        let Ok(hand) = SideType::try_from(ev.hand_side) else {
            return;
        };
        // PICO headsets report the stick with its axes swapped (seen on PICO 4 Ultra and Space
        // Pro): `joystick_x` is up / down.
        let swapped = self.joystick.swap_axes_override.unwrap_or(true);
        let (hx, vy) = map_joystick_axes(ev.joystick_x, ev.joystick_y, swapped);
        if ev.active
            && (ev.joystick_x.abs() > 0.2 || ev.joystick_y.abs() > 0.2)
            && self.should_log_scroll(3, ev.hand_side, 0)
        {
            debug!(
                hand = ev.hand_side,
                jx = ev.joystick_x,
                jy = ev.joystick_y,
                hx,
                vy,
                swapped,
                "desktop joystick ControllerButtonEvent"
            );
        }
        // A / X is the right mouse button, held as long as the button is.
        let bit = if hand == SideType::KSideLeft { 1 } else { 2 };
        let ax = ev.active && ev.state & CONTROLLER_AX_CLICK != 0;
        if ax != (self.ax_held & bit != 0) {
            debug!(
                hand = ev.hand_side,
                down = ax,
                state = ev.state,
                "desktop A/X -> right button"
            );
            if ax {
                self.ax_held |= bit;
                // The headset also reports A / X as a select (a pointer press, like the
                // trigger): that click must not follow the right click.
                if self.press.is_some_and(|(p, ..)| p == Press::Pending) {
                    self.press = None;
                }
                if self.ax_held == bit {
                    self.aim_last_hover_if_fresh();
                    self.emit(EV_KEY, BTN_RIGHT, 1);
                }
            } else {
                self.ax_held &= !bit;
                if self.ax_held == 0 {
                    self.emit(EV_KEY, BTN_RIGHT, 0);
                }
            }
            self.sync();
        }
        let now = Instant::now();
        self.joystick.update_hand(hand, ev.active, hx, vy, now);
        if self.joystick.scrolling {
            let (vx, vy) = self.joystick.pick_velocity(now);
            if vx == 0.0 && vy == 0.0 {
                self.stop_smooth_scroll();
                self.pointer.reset_scroll();
                self.sync();
                self.joystick.scrolling = false;
                self.joystick.wheel_acc = (0.0, 0.0);
                self.joystick.last_tick = None;
            }
        }
    }

    pub fn joystick_scroll_active(&self) -> bool {
        self.joystick.is_active_at(Instant::now())
    }

    pub fn tick_joystick_scroll(&mut self) {
        let now = Instant::now();
        let (vx, vy) = self.joystick.pick_velocity(now);
        if vx != 0.0 || vy != 0.0 {
            let dt = self
                .joystick
                .last_tick
                .map(|t| {
                    now.saturating_duration_since(t)
                        .as_secs_f64()
                        .clamp(0.001, 0.050)
                })
                .unwrap_or(0.016);
            self.joystick.last_tick = Some(now);
            self.aim_last_hover_if_fresh();
            let ny = JoystickScroller::take_notches(&mut self.joystick.wheel_acc.1, vy, dt);
            let nx = JoystickScroller::take_notches(&mut self.joystick.wheel_acc.0, vx, dt);
            self.emit_scroll_ticks(false, ny, false);
            self.emit_scroll_ticks(true, nx, false);
            self.sync();
            self.joystick.scrolling = true;
        } else if self.joystick.scrolling {
            self.stop_smooth_scroll();
            self.pointer.reset_scroll();
            self.sync();
            self.joystick.scrolling = false;
            self.joystick.wheel_acc = (0.0, 0.0);
            self.joystick.last_tick = None;
        }
    }

    pub fn reset_joystick_scroll(&mut self) {
        self.joystick.clear_sticks();
        self.pointer.reset_scroll();
        if self.joystick.scrolling {
            self.joystick.scrolling = false;
            self.joystick.wheel_acc = (0.0, 0.0);
            self.stop_smooth_scroll();
            self.sync();
        }
    }

    pub fn handle_motion(&mut self, ev: &MotionEvent) {
        debug!(
            display = %ev.display_id,
            action = ev.action_event,
            x = ev.normalized_x,
            y = ev.normalized_y,
            axis_type = ev.axis_type,
            axis_value = ev.axis_value,
            "Desktop MotionEvent"
        );
        if (ev.action_event == 8 || ev.axis_type != 0 || ev.axis_value != 0)
            && self.should_log_scroll(1, ev.action_event, ev.axis_type)
        {
            debug!(
                display = %ev.display_id,
                action = ev.action_event,
                axis_type = ev.axis_type,
                axis_value = ev.axis_value,
                x = ev.normalized_x,
                y = ev.normalized_y,
                mapped = ?scroll_motion(ev.action_event, ev.axis_type, ev.axis_value),
                "desktop scroll MotionEvent"
            );
        }
        if let Some((axis, steps)) = scroll_motion(ev.action_event, ev.axis_type, ev.axis_value) {
            // Scrolling is independent of hover/touch mode. Some packets carry only
            // the axis delta: do not require a usable absolute position in that case.
            if self.outputs.contains_key(&ev.display_id)
                || ev.display_id.is_empty()
                || !self.pointer.native()
            {
                let has_pos = (0.0..=1.0).contains(&ev.normalized_x)
                    && (0.0..=1.0).contains(&ev.normalized_y)
                    && (ev.normalized_x != 0.0 || ev.normalized_y != 0.0);
                if has_pos {
                    self.aim(&ev.display_id, ev.normalized_x, ev.normalized_y);
                } else {
                    self.aim_last_hover_if_fresh();
                }
                self.joystick.note_native_scroll(Instant::now());
                self.emit_scroll_ticks(axis == REL_HWHEEL, motion_scroll_ticks(steps), false);
                self.sync();
            }
            return;
        }
        if matches!(ev.action_event, 0..=3)
            && self.native_touch(
                &ev.display_id,
                ev.action_event,
                ev.normalized_x,
                ev.normalized_y,
            )
        {
            return;
        }
        match ev.action_event {
            3 => {
                self.release_buttons();
                return;
            }
            10 => {
                self.last_hover = None;
                self.last_hover_aimed = false;
                return;
            }
            0..=2 | 11 | 12 => {}
            7 | 9 => {
                if self.outputs.contains_key(&ev.display_id) {
                    self.last_hover = Some((
                        ev.display_id.clone(),
                        ev.normalized_x,
                        ev.normalized_y,
                        Instant::now(),
                    ));
                    self.last_hover_aimed = self.passive_hover && self.kde_touch.is_none();
                }
                if !self.passive_hover || self.kde_touch.is_some() {
                    return;
                }
            }
            _ => return, // outside carries no actionable position
        }
        // Android can also report ACTION_BUTTON_PRESS / RELEASE for a controller.
        let action = match ev.action_event {
            11 => 0,
            12 => 1,
            other => other,
        };
        if matches!(action, 0..=2) {
            self.pointer_press(&ev.display_id, action, ev.normalized_x, ev.normalized_y);
        } else if self.aim(&ev.display_id, ev.normalized_x, ev.normalized_y) {
            self.sync();
        }
    }

    /// One step of a press gesture (Android action 0 = down, 1 = up, 2 = move) at `(x, y)`
    /// on display `id`. A quick press is a left click, a press held still is a right click and
    /// a press that moves is a left drag. Until that is known the pointer stays where the
    /// press went down, so trigger / pinch jitter neither moves the click nor starts a drag.
    fn pointer_press(&mut self, id: &str, action: i32, x: f32, y: f32) {
        let now = input_now();
        // A new press must not overlap the previous click's release.
        if action == 0 {
            self.flush_click_release(None);
        }
        // A pointer press while A / X is held is the headset's select for that button: the
        // right click already handles it, so only move the pointer.
        if action == 0 && self.ax_held != 0 {
            if self.aim(id, x, y) {
                self.sync();
            }
            return;
        }
        let pending = self.press.is_some_and(|(p, ..)| p == Press::Pending);
        let within_slop = self.press.is_some_and(|(_, started, sx, sy)| {
            !beyond_slop(now.saturating_duration_since(started), x - sx, y - sy)
        });
        if pending && within_slop && matches!(action, 1 | 2) {
            if action == 1 {
                self.press_end(now);
            }
            self.sync();
            return;
        }
        // A press that just left the slop becomes a drag starting where it went down.
        if pending && action == 2 {
            self.commit_left();
            self.sync();
        }
        if !self.aim(id, x, y) && action != 1 {
            return;
        }
        match action {
            0 => self.press_begin(now, x, y),
            1 => self.press_end(now),
            _ => {}
        }
        self.sync();
    }

    /// Press `code` now (in its own input frame) and release it `CLICK_HOLD` later, from
    /// `flush_click_release`.
    fn click(&mut self, code: u16, now: Instant) {
        self.flush_click_release(None);
        self.emit(EV_KEY, code, 1);
        self.sync();
        self.click_release = Some((code, now + CLICK_HOLD));
    }

    /// Release a synthesized click's button if it is due at `now` (always with `None`).
    fn flush_click_release(&mut self, now: Option<Instant>) {
        let Some((code, due)) = self.click_release else {
            return;
        };
        if now.is_some_and(|n| n < due) {
            return;
        }
        self.click_release = None;
        self.emit(EV_KEY, code, 0);
        self.sync();
    }

    /// Whether a click still waits for its button release (drive `tick_click_release`).
    pub fn click_release_pending(&self) -> bool {
        self.click_release.is_some()
    }

    pub fn tick_click_release(&mut self) {
        self.flush_click_release(Some(input_now()));
    }

    /// Pointer went down. The button is chosen when the intent is known: a quick tap or a
    /// drag is the left button, a press that is held without moving and then released is the
    /// right button.
    fn press_begin(&mut self, now: Instant, x: f32, y: f32) {
        // A second down without an up in between: keep whatever the host already sees.
        if self.press.is_some() {
            return;
        }
        self.press = Some((Press::Pending, now, x, y));
    }

    /// Resolve a pending press to a held left button once the pointer actually moves,
    /// i.e. the gesture turned out to be a click or a drag rather than a long press.
    fn commit_left(&mut self) {
        if self.press.is_some_and(|(p, ..)| p == Press::Pending) {
            self.emit(EV_KEY, BTN_LEFT, 1);
            if let Some((p, ..)) = self.press.as_mut() {
                *p = Press::LeftDown;
            }
        }
    }

    fn press_end(&mut self, now: Instant) {
        let Some((state, started, ..)) = self.press.take() else {
            return;
        };
        match state {
            Press::Pending if now.saturating_duration_since(started) >= self.long_press_min => {
                // Long press released: a right click where the press went down.
                self.click(BTN_RIGHT, now);
            }
            Press::Pending => self.click(BTN_LEFT, now),
            Press::LeftDown => self.emit(EV_KEY, BTN_LEFT, 0),
        }
    }

    pub fn handle_multi_motion(&mut self, ev: &MultiMotionEvent) {
        if ev.action_masked == 3 {
            self.release_buttons();
            return;
        }
        if !matches!(ev.action_masked, 0 | 1 | 2 | 5 | 6 | 11 | 12)
            && !(self.passive_hover && matches!(ev.action_masked, 7 | 9))
        {
            return;
        }
        if matches!(ev.action_masked, 1 | 12) && ev.pointers.is_empty() {
            self.release_buttons();
            return;
        }
        if let Some(p) = usize::try_from(ev.action_index)
            .ok()
            .and_then(|i| ev.pointers.get(i))
            .or_else(|| ev.pointers.first())
        {
            if !self.aim(&ev.display_id, p.x_norm, p.y_norm) && !matches!(ev.action_masked, 1 | 12)
            {
                return;
            }

            match MultiMotionActionMasked::try_from(ev.action_masked).ok() {
                Some(MultiMotionActionMasked::KMultiMotionActionDown)
                | Some(MultiMotionActionMasked::KMultiMotionActionButtonPress) => {
                    let btn = match ev.buttons.unwrap_or(1) {
                        2 => BTN_RIGHT,
                        4 => BTN_MIDDLE,
                        _ => BTN_LEFT,
                    };
                    self.emit(EV_KEY, btn, 1);
                }
                Some(MultiMotionActionMasked::KMultiMotionActionUp)
                | Some(MultiMotionActionMasked::KMultiMotionActionButtonRelease) => {
                    self.emit(EV_KEY, BTN_LEFT, 0);
                    self.emit(EV_KEY, BTN_RIGHT, 0);
                    self.emit(EV_KEY, BTN_MIDDLE, 0);
                }
                _ => {}
            }
            self.sync();
        }
    }

    pub fn handle_touch(&mut self, ev: &MultipleTouchEvent) {
        for t in &ev.events {
            if self.native_touch(&ev.display_id, t.event_type, t.pos_x, t.pos_y) {
                continue;
            }
            match TouchEventType::try_from(t.event_type) {
                Ok(
                    TouchEventType::KTouchEventTypeDown
                    | TouchEventType::KTouchEventTypeUp
                    | TouchEventType::KTouchEventTypeMove,
                ) => {}
                Ok(TouchEventType::KTouchEventTypeHover) if self.passive_hover => {}
                _ => continue,
            }
            // Same press gesture as `handle_motion`.
            let action = match TouchEventType::try_from(t.event_type).ok() {
                Some(TouchEventType::KTouchEventTypeDown) => 0,
                Some(TouchEventType::KTouchEventTypeUp) => 1,
                Some(TouchEventType::KTouchEventTypeMove) => 2,
                _ => {
                    if self.aim(&ev.display_id, t.pos_x, t.pos_y) {
                        self.sync();
                    }
                    continue;
                }
            };
            self.pointer_press(&ev.display_id, action, t.pos_x, t.pos_y);
        }
    }

    pub fn handle_input_device(&mut self, ev: &InputDeviceEvent) {
        let dev_type =
            InputDeviceType::try_from(ev.r#type).unwrap_or(InputDeviceType::KInputDeviceNone);
        debug!(
            ?dev_type,
            keycode = ev.keycode,
            down = ev.down,
            "Desktop InputDeviceEvent"
        );
        match dev_type {
            InputDeviceType::KInputDeviceMouse => {
                if (ev.keycode == 101 || ev.relative.as_ref().is_some_and(|r| r.z != 0.0))
                    && self.should_log_scroll(2, ev.keycode, 0)
                {
                    debug!(
                        keycode = ev.keycode,
                        down = ev.down,
                        rel = ?ev.relative,
                        "desktop scroll InputDeviceEvent"
                    );
                }
                if ev.keycode == 101 {
                    // Official PICO ReverseControlProcessor: keycode 101 = wheel (relative.x=hwheel, relative.y/z=vwheel)
                    if let Some(rel) = ev.relative.as_ref() {
                        let vx = f64::from(rel.x);
                        let vy = f64::from(if rel.y != 0.0 { rel.y } else { rel.z });
                        let mut scrolled = false;
                        if vx.is_finite() && vx != 0.0 {
                            self.emit_scroll_ticks(true, vx, false);
                            scrolled = true;
                        }
                        if vy.is_finite() && vy != 0.0 {
                            self.emit_scroll_ticks(false, vy, false);
                            scrolled = true;
                        }
                        if scrolled {
                            self.joystick.note_native_scroll(Instant::now());
                            self.sync();
                        }
                    }
                    return;
                }
                if let Some(rel) = ev
                    .relative
                    .as_ref()
                    .filter(|r| r.x != 0. || r.y != 0. || r.z != 0.)
                {
                    self.pointer
                        .relative(&mut self.pending, rel.x.into(), rel.y.into());
                    if rel.z.is_finite() && rel.z != 0.0 {
                        self.joystick.note_native_scroll(Instant::now());
                        self.emit_scroll_ticks(false, f64::from(rel.z), false);
                    }
                } else if let Some(abs) = &ev.absolute {
                    self.move_abs_norm(abs.x, abs.y);
                }
                if ev.keycode > 0 {
                    let btn = match ev.keycode {
                        1 | 272 => Some(BTN_LEFT),
                        2 | 273 => Some(BTN_RIGHT),
                        3 | 274 => Some(BTN_MIDDLE),
                        _ => None,
                    };
                    if let Some(btn) = btn {
                        self.emit(EV_KEY, btn, if ev.down { 1 } else { 0 });
                    }
                }
                self.sync();
            }
            InputDeviceType::KInputDeviceKeyboardUInput => {
                // Direct Linux evdev keycode!
                if (1..=MAX_REGISTERED_KEY).contains(&ev.keycode) {
                    self.emit(EV_KEY, ev.keycode as u16, if ev.down { 1 } else { 0 });
                    self.sync();
                }
            }
            InputDeviceType::KInputDeviceKeyboardAndroid
            | InputDeviceType::KInputDeviceKeyboardWindows
            | InputDeviceType::KInputDeviceKeyboardApple => {
                if let Some(code) = map_basic_keycode(dev_type, ev.keycode) {
                    self.emit(EV_KEY, code, if ev.down { 1 } else { 0 });
                    self.sync();
                }
            }
            _ => {}
        }
    }
}

impl Drop for VirtualInputDevice {
    fn drop(&mut self) {
        if let Some(ref f) = self.file {
            unsafe {
                let _ = libc::ioctl(f.as_raw_fd(), UI_DEV_DESTROY);
            }
        }
    }
}

/// Map the headset virtual keyboard's keycodes to Linux evdev keycodes.
///
/// The headset chooses the keyboard flavour from the OS the PC advertised in
/// `PeerDeviceInfo.device_os_type`: `win32`/`Windows` makes the system IME (`PicoIME`,
/// `m7/m.java` map `a`) send Windows virtual-key codes with
/// `kInputDeviceKeyboardWindows`; any other OS makes it send macOS Carbon virtual
/// keycodes (`PicoIME` map `b`) with `kInputDeviceKeyboardApple`
/// (`DesktopActivity.isConnectedDeviceWindows()`). Only `kInputDeviceKeyboardUInput`
/// carries raw Linux evdev codes and is used for the reverse (PC -> headset)
/// direction. The two tables are the complete key sets of both IME maps, so every
/// key the on-screen keyboard can send is translated.
fn map_basic_keycode(dev_type: InputDeviceType, kc: i32) -> Option<u16> {
    match dev_type {
        InputDeviceType::KInputDeviceKeyboardAndroid => match kc {
            // AKEYCODE_0..9 (7..16) -> KEY_0..9
            7 => Some(11),
            8..=16 => Some((kc - 6) as u16),
            // AKEYCODE_ENTER=66, DEL=67, SPACE=62, ESC=111, TAB=61
            66 => Some(28),
            67 => Some(14),
            62 => Some(57),
            111 => Some(1),
            61 => Some(15),
            // AKEYCODE_A..Z (29..54)
            29 => Some(30),
            30 => Some(48),
            31 => Some(46),
            32 => Some(32),
            33 => Some(18),
            34 => Some(33),
            35 => Some(34),
            36 => Some(35),
            37 => Some(23),
            38 => Some(36),
            39 => Some(37),
            40 => Some(38),
            41 => Some(50),
            42 => Some(49),
            43 => Some(24),
            44 => Some(25),
            45 => Some(16),
            46 => Some(19),
            47 => Some(31),
            48 => Some(20),
            49 => Some(22),
            50 => Some(47),
            51 => Some(17),
            52 => Some(45),
            53 => Some(21),
            54 => Some(44),
            _ => None,
        },
        InputDeviceType::KInputDeviceKeyboardWindows => match kc {
            0x08 => Some(14),  // VK_BACK -> KEY_BACKSPACE
            0x09 => Some(15),  // VK_TAB -> KEY_TAB
            0x0D => Some(28),  // VK_ENTER -> KEY_ENTER
            0x13 => Some(119), // VK_PAUSE BREAK -> KEY_PAUSE
            0x14 => Some(58),  // VK_CAPS LOCK -> KEY_CAPSLOCK
            0x1B => Some(1),   // VK_ESC -> KEY_ESC
            0x20 => Some(57),  // VK_SPACE -> KEY_SPACE
            0x21 => Some(104), // VK_PAGE UP -> KEY_PAGEUP
            0x22 => Some(109), // VK_PAGE DOWN -> KEY_PAGEDOWN
            0x23 => Some(107), // VK_END -> KEY_END
            0x24 => Some(102), // VK_HOME -> KEY_HOME
            0x25 => Some(105), // VK_LEFT -> KEY_LEFT
            0x26 => Some(103), // VK_UP -> KEY_UP
            0x27 => Some(106), // VK_RIGHT -> KEY_RIGHT
            0x28 => Some(108), // VK_DOWN -> KEY_DOWN
            0x2C => Some(99),  // VK_PRT SCRN -> KEY_SYSRQ
            0x2D => Some(110), // VK_INSERT -> KEY_INSERT
            0x2E => Some(111), // VK_DELETE -> KEY_DELETE
            0x30 => Some(11),  // VK_NORMAL -> KEY_0
            0x31 => Some(2),   // VK_TRUE -> KEY_1
            0x32 => Some(3),   // VK_2 -> KEY_2
            0x33 => Some(4),   // VK_3 -> KEY_3
            0x34 => Some(5),   // VK_4 -> KEY_4
            0x35 => Some(6),   // VK_5 -> KEY_5
            0x36 => Some(7),   // VK_6 -> KEY_6
            0x37 => Some(8),   // VK_7 -> KEY_7
            0x38 => Some(9),   // VK_8 -> KEY_8
            0x39 => Some(10),  // VK_9 -> KEY_9
            0x41 => Some(30),  // VK_A -> KEY_A
            0x42 => Some(48),  // VK_B -> KEY_B
            0x43 => Some(46),  // VK_C -> KEY_C
            0x44 => Some(32),  // VK_D -> KEY_D
            0x45 => Some(18),  // VK_E -> KEY_E
            0x46 => Some(33),  // VK_F -> KEY_F
            0x47 => Some(34),  // VK_G -> KEY_G
            0x48 => Some(35),  // VK_H -> KEY_H
            0x49 => Some(23),  // VK_I -> KEY_I
            0x4A => Some(36),  // VK_J -> KEY_J
            0x4B => Some(37),  // VK_K -> KEY_K
            0x4C => Some(38),  // VK_L -> KEY_L
            0x4D => Some(50),  // VK_M -> KEY_M
            0x4E => Some(49),  // VK_N -> KEY_N
            0x4F => Some(24),  // VK_O -> KEY_O
            0x50 => Some(25),  // VK_P -> KEY_P
            0x51 => Some(16),  // VK_Q -> KEY_Q
            0x52 => Some(19),  // VK_R -> KEY_R
            0x53 => Some(31),  // VK_S -> KEY_S
            0x54 => Some(20),  // VK_T -> KEY_T
            0x55 => Some(22),  // VK_U -> KEY_U
            0x56 => Some(47),  // VK_V -> KEY_V
            0x57 => Some(17),  // VK_W -> KEY_W
            0x58 => Some(45),  // VK_X -> KEY_X
            0x59 => Some(21),  // VK_Y -> KEY_Y
            0x5A => Some(44),  // VK_Z -> KEY_Z
            0x5B => Some(125), // VK_L_WIN -> KEY_LEFTMETA
            0x5C => Some(126), // VK_R_WIN -> KEY_RIGHTMETA
            0x70 => Some(59),  // VK_F1 -> KEY_F1
            0x71 => Some(60),  // VK_F2 -> KEY_F2
            0x72 => Some(61),  // VK_F3 -> KEY_F3
            0x73 => Some(62),  // VK_F4 -> KEY_F4
            0x74 => Some(63),  // VK_F5 -> KEY_F5
            0x75 => Some(64),  // VK_F6 -> KEY_F6
            0x76 => Some(65),  // VK_F7 -> KEY_F7
            0x77 => Some(66),  // VK_F8 -> KEY_F8
            0x78 => Some(67),  // VK_F9 -> KEY_F9
            0x79 => Some(68),  // VK_F10 -> KEY_F10
            0x7A => Some(87),  // VK_F11 -> KEY_F11
            0x7B => Some(88),  // VK_F12 -> KEY_F12
            0x91 => Some(70),  // VK_SCROLL LOCK -> KEY_SCROLLLOCK
            0xA0 => Some(42),  // VK_L_SHIFT -> KEY_LEFTSHIFT
            0xA1 => Some(54),  // VK_R_SHIFT -> KEY_RIGHTSHIFT
            0xA2 => Some(29),  // VK_L_CTRL -> KEY_LEFTCTRL
            0xA3 => Some(97),  // VK_R_CTRL -> KEY_RIGHTCTRL
            0xA4 => Some(56),  // VK_L_ALT -> KEY_LEFTALT
            0xA5 => Some(100), // VK_R_ALT -> KEY_RIGHTALT
            0xBA => Some(39),  // VK_; -> KEY_SEMICOLON
            0xBB => Some(13),  // VK_= -> KEY_EQUAL
            0xBC => Some(51),  // VK_, -> KEY_COMMA
            0xBD => Some(12),  // VK_- -> KEY_MINUS
            0xBE => Some(52),  // VK_. -> KEY_DOT
            0xBF => Some(53),  // VK_/ -> KEY_SLASH
            0xC0 => Some(41),  // VK_` -> KEY_GRAVE
            0xDB => Some(26),  // VK_[ -> KEY_LEFTBRACE
            0xDC => Some(43),  // VK_\\ -> KEY_BACKSLASH
            0xDD => Some(27),  // VK_] -> KEY_RIGHTBRACE
            0xDE => Some(40),  // VK_OEM_7 (quote) -> KEY_APOSTROPHE
            _ => None,
        },
        InputDeviceType::KInputDeviceKeyboardApple => match kc {
            0x00 => Some(30),  // kVK_A -> KEY_A
            0x01 => Some(31),  // kVK_S -> KEY_S
            0x02 => Some(32),  // kVK_D -> KEY_D
            0x03 => Some(33),  // kVK_F -> KEY_F
            0x04 => Some(35),  // kVK_H -> KEY_H
            0x05 => Some(34),  // kVK_G -> KEY_G
            0x06 => Some(44),  // kVK_Z -> KEY_Z
            0x07 => Some(45),  // kVK_X -> KEY_X
            0x08 => Some(46),  // kVK_C -> KEY_C
            0x09 => Some(47),  // kVK_V -> KEY_V
            0x0B => Some(48),  // kVK_B -> KEY_B
            0x0C => Some(16),  // kVK_Q -> KEY_Q
            0x0D => Some(17),  // kVK_W -> KEY_W
            0x0E => Some(18),  // kVK_E -> KEY_E
            0x0F => Some(19),  // kVK_R -> KEY_R
            0x10 => Some(21),  // kVK_Y -> KEY_Y
            0x11 => Some(20),  // kVK_T -> KEY_T
            0x12 => Some(2),   // kVK_true -> KEY_1
            0x13 => Some(3),   // kVK_2 -> KEY_2
            0x14 => Some(4),   // kVK_3 -> KEY_3
            0x15 => Some(5),   // kVK_4 -> KEY_4
            0x16 => Some(7),   // kVK_6 -> KEY_6
            0x17 => Some(6),   // kVK_5 -> KEY_5
            0x18 => Some(13),  // kVK_= -> KEY_EQUAL
            0x19 => Some(10),  // kVK_9 -> KEY_9
            0x1A => Some(8),   // kVK_7 -> KEY_7
            0x1B => Some(12),  // kVK_- -> KEY_MINUS
            0x1C => Some(9),   // kVK_8 -> KEY_8
            0x1D => Some(11),  // kVK_normal -> KEY_0
            0x1E => Some(27),  // kVK_] -> KEY_RIGHTBRACE
            0x1F => Some(24),  // kVK_O -> KEY_O
            0x20 => Some(22),  // kVK_U -> KEY_U
            0x21 => Some(26),  // kVK_[ -> KEY_LEFTBRACE
            0x22 => Some(23),  // kVK_I -> KEY_I
            0x23 => Some(25),  // kVK_P -> KEY_P
            0x24 => Some(28),  // kVK_Enter -> KEY_ENTER
            0x25 => Some(38),  // kVK_L -> KEY_L
            0x26 => Some(36),  // kVK_J -> KEY_J
            0x27 => Some(40),  // kVK_‘ -> KEY_APOSTROPHE
            0x28 => Some(37),  // kVK_K -> KEY_K
            0x29 => Some(39),  // kVK_; -> KEY_SEMICOLON
            0x2A => Some(43),  // kVK_\\ -> KEY_BACKSLASH
            0x2B => Some(51),  // kVK_, -> KEY_COMMA
            0x2C => Some(53),  // kVK_/ -> KEY_SLASH
            0x2D => Some(49),  // kVK_N -> KEY_N
            0x2E => Some(50),  // kVK_M -> KEY_M
            0x2F => Some(52),  // kVK_. -> KEY_DOT
            0x30 => Some(15),  // kVK_Tab -> KEY_TAB
            0x31 => Some(57),  // kVK_Space -> KEY_SPACE
            0x32 => Some(41),  // kVK_` -> KEY_GRAVE
            0x33 => Some(111), // kVK_Delete -> KEY_DELETE
            0x35 => Some(1),   // kVK_Esc -> KEY_ESC
            0x36 => Some(126), // kVK_R_Command -> KEY_RIGHTMETA
            0x37 => Some(125), // kVK_L_Command -> KEY_LEFTMETA
            0x38 => Some(42),  // kVK_L_Shift -> KEY_LEFTSHIFT
            0x39 => Some(58),  // kVK_Caps Lock -> KEY_CAPSLOCK
            0x3A => Some(56),  // kVK_L_Option -> KEY_LEFTALT
            0x3B => Some(29),  // kVK_Control -> KEY_LEFTCTRL
            0x3C => Some(54),  // kVK_R_Shift -> KEY_RIGHTSHIFT
            0x3D => Some(100), // kVK_R_Option -> KEY_RIGHTALT
            0x60 => Some(63),  // kVK_F5 -> KEY_F5
            0x61 => Some(64),  // kVK_F6 -> KEY_F6
            0x62 => Some(65),  // kVK_F7 -> KEY_F7
            0x63 => Some(61),  // kVK_F3 -> KEY_F3
            0x64 => Some(66),  // kVK_F8 -> KEY_F8
            0x65 => Some(67),  // kVK_F9 -> KEY_F9
            0x67 => Some(87),  // kVK_F11 -> KEY_F11
            0x6D => Some(68),  // kVK_F10 -> KEY_F10
            0x6F => Some(88),  // kVK_F12 -> KEY_F12
            0x76 => Some(62),  // kVK_F4 -> KEY_F4
            0x78 => Some(60),  // kVK_F2 -> KEY_F2
            0x7A => Some(59),  // kVK_F1 -> KEY_F1
            0x7B => Some(105), // kVK_Left -> KEY_LEFT
            0x7C => Some(106), // kVK_Right -> KEY_RIGHT
            0x7D => Some(108), // kVK_Down -> KEY_DOWN
            0x7E => Some(103), // kVK_Up -> KEY_UP
            // kVK_Function (0x3F): KEY_FN (464) exceeds this uinput device's keybits.
            _ => None,
        },
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn event(type_: u16, code: u16, value: i32) -> InputEvent {
        InputEvent {
            tv_sec: 0,
            tv_usec: 0,
            type_,
            code,
            value,
        }
    }

    #[test]
    fn one_report_is_serialized_as_one_contiguous_write() {
        let events = [event(EV_KEY, BTN_LEFT, 1), event(EV_SYN, SYN_REPORT, 0)];
        let bytes = encode_report(&events);
        assert_eq!(bytes.len(), std::mem::size_of::<InputEvent>() * 2);
        let second = &bytes[std::mem::size_of::<InputEvent>()..];
        assert_eq!(&second[16..18], &EV_SYN.to_ne_bytes());
        assert_eq!(&second[18..20], &SYN_REPORT.to_ne_bytes());
    }
}

#[cfg(test)]
#[test]
fn native_touch_undoes_output_rotation() {
    assert_eq!(panel_position("90", 0., 0.), Some((0., 1.)));
    assert_eq!(panel_position("180", 1., 0.), Some((0., 1.)));
    assert_eq!(panel_position("Flipped270", 1., 0.), Some((1., 0.)));
    assert_eq!(panel_position("Normal", f32::NAN, 0.), None);
}

#[cfg(test)]
#[test]
#[ignore = "requires write access to /dev/uinput; creates a virtual touchscreen but sends no taps"]
fn live_touchscreen_opens() {
    let _touch = Touchscreen::open().unwrap();
    assert!(
        std::fs::read_to_string("/proc/bus/input/devices")
            .unwrap()
            .contains("PICO Connect Touchscreen")
    );
}

#[cfg(test)]
#[test]
fn desktop_scroll_accepts_axis_only_motion() {
    assert_eq!(scroll_motion(8, 0, -1), Some((REL_WHEEL, -1)));
    assert_eq!(scroll_motion(7, 10, 1), Some((REL_HWHEEL, 1)));
    assert_eq!(scroll_motion(2, 9, 3), Some((REL_WHEEL, 3)));
    assert_eq!(scroll_motion(2, 0, 3), None);
    assert_eq!(scroll_motion(8, 9, 0), None);
}

#[cfg(test)]
#[test]
fn motion_scroll_normalizes_wheel_delta_and_detents() {
    assert_eq!(motion_scroll_ticks(-1), -1.0);
    assert_eq!(motion_scroll_ticks(3), 3.0);
    assert_eq!(motion_scroll_ticks(120), 1.0);
    assert_eq!(motion_scroll_ticks(-120), -1.0);
    assert!((motion_scroll_ticks(60) - 0.5).abs() < 1e-6);
}

#[cfg(test)]
#[test]
fn joystick_scroll_velocity_respects_deadzone_dominance_speed_and_invert() {
    // Inside deadzone -> zero
    assert_eq!(
        joystick_scroll_velocity(0.15, -0.19, 1.0, false),
        (0.0, 0.0)
    );
    // Strong vertical push suppresses minor horizontal wobble
    let (vx, vy) = joystick_scroll_velocity(0.25, 1.0, 1.0, false);
    assert_eq!(vx, 0.0);
    assert!((vy - 18.0).abs() < 1e-6);
    // Inverted vertical + 2x speed
    let (vx_inv, vy_inv) = joystick_scroll_velocity(0.0, 1.0, 2.0, true);
    assert_eq!(vx_inv, 0.0);
    assert!((vy_inv + 36.0).abs() < 1e-6);
    // Strong diagonal preserves both axes
    let (dx, dy) = joystick_scroll_velocity(0.6, -0.6, 1.0, false);
    assert!(dx > 0.0 && dy < 0.0);
}

#[cfg(test)]
#[test]
fn joystick_scroller_respects_native_suppression_and_staleness() {
    let mut scroller = JoystickScroller {
        enabled: true,
        speed: 1.0,
        invert_y: false,
        swap_axes_override: None,
        left: None,
        right: None,
        last_tick: None,
        last_native_scroll: None,
        scrolling: false,
        wheel_acc: (0.0, 0.0),
    };
    let t0 = Instant::now();
    scroller.update_hand(SideType::KSideRight, true, 0.0, -0.8, t0);
    assert!(scroller.is_active_at(t0));
    let (_, vy) = scroller.pick_velocity(t0);
    assert!(vy < 0.0);

    // Native scroll suppresses joystick scrolling for 500ms
    scroller.note_native_scroll(t0);
    assert_eq!(
        scroller.pick_velocity(t0 + Duration::from_millis(100)),
        (0.0, 0.0)
    );
    assert!((scroller.pick_velocity(t0 + Duration::from_millis(600))).1 == 0.0); // > 300ms stale too!

    // Fresh update after native suppression expires resumes
    let t1 = t0 + Duration::from_millis(600);
    scroller.update_hand(SideType::KSideRight, true, 0.0, 1.0, t1);
    assert!(scroller.pick_velocity(t1).1 > 0.0);
    assert_eq!(
        scroller.pick_velocity(t1 + Duration::from_millis(350)),
        (0.0, 0.0)
    );
}

#[cfg(test)]
#[test]
fn input_device_wheel_keycode_101_does_not_click_left_button() {
    use crate::proto::ps_rpc::Vector;
    let mut dev = VirtualInputDevice {
        file: None,
        pointer: Box::new(UinputPointer::default()),
        outputs: HashMap::new(),
        rects: HashMap::new(),
        bounds: None,
        layout_displays: Vec::new(),
        layout_gen: 0,
        layout_checked: None,
        passive_hover: false,
        last_hover: None,
        last_hover_aimed: false,
        joystick: JoystickScroller::from_env(),
        last_scroll_log: None,
        touch: None,
        touch_target: None,
        press: None,
        click_release: None,
        ax_held: 0,
        kde_touch: None,
        long_press_min: LONG_PRESS_MIN,
        pending: Vec::new(),
    };
    let ev = InputDeviceEvent {
        r#type: InputDeviceType::KInputDeviceMouse as i32,
        keycode: 101,
        down: true,
        relative: Some(Vector {
            x: 0.0,
            y: -2.0,
            z: 0.0,
        }),
        absolute: None,
    };
    dev.handle_input_device(&ev);
    assert!(dev.joystick.last_native_scroll.is_some());
    assert!(
        !dev.pending
            .iter()
            .any(|e| e.type_ == EV_KEY && e.code == BTN_LEFT)
    );
}

#[cfg(test)]
/// Decode raw `input_event` bytes written to a uinput file into `(type, code, value)`.
fn decode_reports(buf: &[u8]) -> impl Iterator<Item = (u16, u16, i32)> + '_ {
    const SZ: usize = std::mem::size_of::<InputEvent>();
    let (chunks, _rest) = buf.as_chunks::<SZ>();
    chunks.iter().map(|c| {
        let e = unsafe { std::ptr::read_unaligned(c.as_ptr().cast::<InputEvent>()) };
        (e.type_, e.code, e.value)
    })
}

#[cfg(test)]
/// Feed events through a `VirtualInputDevice` whose uinput file is one end of a socket
/// pair, and return the evdev reports it wrote as `(type, code, value)` triples, one
/// group per `SYN_REPORT`. Nothing reaches a real virtual input device.
fn emulate_events(events: &[InputDeviceEvent]) -> Vec<Vec<(u16, u16, i32)>> {
    use std::io::Read;
    use std::os::fd::FromRawFd;

    let (tx, mut rx) = std::os::unix::net::UnixStream::pair().unwrap();
    let mut dev = VirtualInputDevice {
        file: Some(unsafe { File::from_raw_fd(std::os::unix::io::IntoRawFd::into_raw_fd(tx)) }),
        pointer: Box::new(UinputPointer::default()),
        outputs: HashMap::new(),
        rects: HashMap::new(),
        bounds: None,
        layout_displays: Vec::new(),
        layout_gen: 0,
        layout_checked: None,
        passive_hover: false,
        last_hover: None,
        last_hover_aimed: false,
        joystick: JoystickScroller::from_env(),
        last_scroll_log: None,
        touch: None,
        touch_target: None,
        press: None,
        click_release: None,
        ax_held: 0,
        kde_touch: None,
        long_press_min: LONG_PRESS_MIN,
        pending: Vec::new(),
    };
    for ev in events {
        dev.handle_input_device(ev);
    }
    // Dropping the device closes the writer so `read_to_end` terminates.
    drop(dev);
    let mut buf = Vec::new();
    rx.read_to_end(&mut buf).unwrap();
    let events: Vec<(u16, u16, i32)> = decode_reports(&buf).collect();
    let mut reports = Vec::new();
    let mut current = Vec::new();
    for e in events {
        current.push(e);
        if e.0 == EV_SYN {
            reports.push(std::mem::take(&mut current));
        }
    }
    reports
}

#[cfg(test)]
fn key_event(kind: InputDeviceType, keycode: i32, down: bool) -> InputDeviceEvent {
    InputDeviceEvent {
        r#type: kind as i32,
        keycode,
        down,
        relative: None,
        absolute: None,
    }
}

#[cfg(test)]
#[test]
fn headset_windows_keyboard_keys_are_fully_translated() {
    use crate::proto::ps_rpc::pico_connect::InputDeviceType as T;
    // Spot-check the keycodes PicoIME emits for keys that were previously dropped.
    let cases = [
        (0x41, 30, "A"),
        (0x5A, 44, "Z"),
        (0x30, 11, "0"),
        (0x39, 10, "9"),
        (0x70, 59, "F1"),
        (0x7B, 88, "F12"),
        (0xA0, 42, "Left Shift"),
        (0xA3, 97, "Right Ctrl"),
        (0xA5, 100, "Right Alt"),
        (0x5B, 125, "Left Win"),
        (0x2E, 111, "Delete"),
        (0x2D, 110, "Insert"),
        (0x21, 104, "Page Up"),
        (0x23, 107, "End"),
        (0x2C, 99, "Print Screen"),
        (0xBD, 12, "Minus"),
        (0xC0, 41, "Grave"),
        (0xDB, 26, "Left Bracket"),
        (0xDC, 43, "Backslash"),
        (0xDE, 40, "Quote"),
    ];
    for (kc, key, name) in cases {
        assert_eq!(
            map_basic_keycode(T::KInputDeviceKeyboardWindows, kc),
            Some(key),
            "Windows VK {kc:#x} ({name})"
        );
    }
}

#[cfg(test)]
#[test]
fn headset_apple_keyboard_keys_are_fully_translated() {
    use crate::proto::ps_rpc::pico_connect::InputDeviceType as T;
    let cases = [
        (0x00, 30, "A"),
        (0x0C, 16, "Q"),
        (0x12, 2, "1"),
        (0x1D, 11, "0"),
        (0x24, 28, "Return"),
        (0x33, 111, "Forward Delete"),
        (0x35, 1, "Escape"),
        (0x7A, 59, "F1"),
        (0x6F, 88, "F12"),
        (0x38, 42, "Left Shift"),
        (0x3B, 29, "Control"),
        (0x3A, 56, "Left Option"),
        (0x3D, 100, "Right Option"),
        (0x37, 125, "Left Command"),
        (0x7B, 105, "Left Arrow"),
        (0x7E, 103, "Up Arrow"),
    ];
    for (kc, key, name) in cases {
        assert_eq!(
            map_basic_keycode(T::KInputDeviceKeyboardApple, kc),
            Some(key),
            "macOS kVK {kc:#x} ({name})"
        );
    }
    // Fn has no evdev code within this uinput device's keybits and must be ignored.
    assert_eq!(map_basic_keycode(T::KInputDeviceKeyboardApple, 0x3F), None);
}

#[cfg(test)]
#[test]
fn every_key_the_headset_ime_can_send_maps_to_a_registered_uinput_key() {
    use crate::proto::ps_rpc::pico_connect::InputDeviceType as T;
    // The uinput device registers EV_KEY bits 1..=248 only (see `create_uinput`).
    for kind in [T::KInputDeviceKeyboardWindows, T::KInputDeviceKeyboardApple] {
        for kc in 0..256 {
            if let Some(key) = map_basic_keycode(kind, kc) {
                assert!(
                    (1..=248).contains(&key),
                    "{kind:?} keycode {kc:#x} -> {key} is outside the uinput keybit range"
                );
            }
        }
    }
}

#[cfg(test)]
#[test]
fn keyboard_event_is_emitted_as_evdev_key_press_and_release() {
    use crate::proto::ps_rpc::pico_connect::InputDeviceType as T;
    // Windows VK_A (0x41) -> KEY_A (30), macOS kVK_ANSI_Return (0x24) -> KEY_ENTER (28).
    let reports = emulate_events(&[
        key_event(T::KInputDeviceKeyboardWindows, 0x41, true),
        key_event(T::KInputDeviceKeyboardWindows, 0x41, false),
        key_event(T::KInputDeviceKeyboardApple, 0x24, true),
    ]);
    assert_eq!(
        reports,
        vec![
            vec![(EV_KEY, 30, 1), (EV_SYN, SYN_REPORT, 0)],
            vec![(EV_KEY, 30, 0), (EV_SYN, SYN_REPORT, 0)],
            vec![(EV_KEY, 28, 1), (EV_SYN, SYN_REPORT, 0)],
        ]
    );
}

/// Drive `MotionEvent`s (down=0, move=2, up=1) through a device with a single mapped
/// display and return the evdev button reports it wrote as `(code, value)`.
#[cfg(test)]
fn emulate_taps(steps: &[(Duration, i32, f32, f32)]) -> Vec<Vec<(u16, i32)>> {
    emulate_frames(steps)
        .into_iter()
        .map(|f| {
            f.into_iter()
                .filter(|e| e.0 == EV_KEY)
                .map(|e| (e.1, e.2))
                .collect::<Vec<_>>()
        })
        .filter(|r: &Vec<_>| !r.is_empty())
        .collect()
}

/// Feed `steps` (time, action, x, y) as MotionEvents and return every uinput frame
/// (type, code, value) written, including the delayed release of a click.
#[cfg(test)]
fn emulate_frames(steps: &[(Duration, i32, f32, f32)]) -> Vec<Vec<(u16, u16, i32)>> {
    use crate::proto::ps_rpc::pico_connect::DisplayType;
    use std::os::fd::{FromRawFd, IntoRawFd};

    let t0 = Instant::now();
    TEST_NOW.with(|c| c.set(t0));
    let (tx, mut rx) = std::os::unix::net::UnixStream::pair().unwrap();
    let mut dev = VirtualInputDevice {
        file: Some(unsafe { File::from_raw_fd(tx.into_raw_fd()) }),
        pointer: Box::new(UinputPointer::default()),
        outputs: HashMap::from([("1".to_string(), "DP-1".to_string())]),
        rects: HashMap::from([(
            "DP-1".to_string(),
            LogicalMonitorRect {
                x: 0,
                y: 0,
                width: 1920,
                height: 1080,
            },
        )]),
        layout_displays: Vec::new(),
        layout_gen: 0,
        layout_checked: None,
        bounds: LayoutBounds::from_rects(&HashMap::from([(
            "DP-1".to_string(),
            LogicalMonitorRect {
                x: 0,
                y: 0,
                width: 1920,
                height: 1080,
            },
        )])),
        passive_hover: false,
        last_hover: None,
        last_hover_aimed: false,
        joystick: JoystickScroller::from_env(),
        last_scroll_log: None,
        touch: None,
        touch_target: None,
        press: None,
        click_release: None,
        ax_held: 0,
        kde_touch: None,
        long_press_min: LONG_PRESS_MIN,
        pending: Vec::new(),
    };
    dev.set_layout(&[DisplayInfo {
        display_id: "1".to_string(),
        display_type: DisplayType::KDisplayTypePhysical as i32,
        display_name: "DP-1".to_string(),
        current_resolution: Some(crate::proto::ps_rpc::pico_connect::Resolution {
            width: 1920.0,
            height: 1080.0,
            scale: 1.0,
        }),
        ..Default::default()
    }]);
    for (at, action, x, y) in steps {
        TEST_NOW.with(|c| c.set(t0 + *at));
        dev.handle_motion(&MotionEvent {
            display_id: "1".to_string(),
            action_event: *action,
            normalized_x: *x,
            normalized_y: *y,
            ..Default::default()
        });
    }
    // The session tick releases a synthesized click's button once it has been held.
    let last = steps.last().map_or(Duration::ZERO, |s| s.0);
    TEST_NOW.with(|c| c.set(t0 + last + CLICK_HOLD));
    dev.tick_click_release();
    drop(dev);
    let mut buf = Vec::new();
    std::io::Read::read_to_end(&mut rx, &mut buf).unwrap();
    let mut reports = Vec::new();
    let mut current = Vec::new();
    for (type_, code, value) in decode_reports(&buf) {
        if type_ == EV_SYN {
            reports.push(std::mem::take(&mut current));
        } else {
            current.push((type_, code, value));
        }
    }
    reports.into_iter().filter(|r| !r.is_empty()).collect()
}

#[cfg(test)]
#[test]
fn quick_tap_is_a_left_click() {
    // Down then up 50ms later: left press and release, never the right button.
    let r = emulate_taps(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(50), 1, 0.5, 0.5),
    ]);
    assert_eq!(r, vec![vec![(BTN_LEFT, 1)], vec![(BTN_LEFT, 0)]]);
}

#[cfg(test)]
#[test]
fn long_press_then_release_is_a_right_click() {
    // Held still for 600ms (>= 450ms threshold) without moving, then released.
    let r = emulate_taps(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(600), 1, 0.5, 0.5),
    ]);
    assert_eq!(r, vec![vec![(BTN_RIGHT, 1)], vec![(BTN_RIGHT, 0)]]);
    assert!(
        !r.iter().flatten().any(|(c, _)| *c == BTN_LEFT),
        "a long press must not also click the left button"
    );
}

#[cfg(test)]
#[test]
fn press_that_moves_becomes_a_left_drag_not_a_right_click() {
    // Held long, but dragged beyond the slop distance: it is a drag, so left button.
    let r = emulate_taps(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(100), 2, 0.6, 0.5),
        (Duration::from_millis(700), 1, 0.6, 0.5),
    ]);
    assert_eq!(r, vec![vec![(BTN_LEFT, 1)], vec![(BTN_LEFT, 0)]]);
}

#[cfg(test)]
#[test]
fn stationary_move_events_do_not_turn_a_press_into_a_drag() {
    // Tiny in-place jitter (well inside the slop distance) must not be treated as a drag:
    // the press stays pending and is still delivered as one clean click.
    let r = emulate_taps(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(100), 2, 0.501, 0.5),
        (Duration::from_millis(200), 2, 0.5, 0.501),
        (Duration::from_millis(260), 1, 0.5, 0.5),
    ]);
    assert_eq!(r, vec![vec![(BTN_LEFT, 1)], vec![(BTN_LEFT, 0)]]);
}

#[cfg(test)]
#[test]
fn stationary_long_press_with_jitter_is_still_a_right_click() {
    let r = emulate_taps(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(200), 2, 0.503, 0.5),
        (Duration::from_millis(400), 2, 0.5, 0.504),
        (Duration::from_millis(600), 1, 0.5, 0.5),
    ]);
    assert_eq!(r, vec![vec![(BTN_RIGHT, 1)], vec![(BTN_RIGHT, 0)]]);
}

#[cfg(test)]
#[test]
fn cancelling_a_press_does_not_click() {
    // ACTION_CANCEL (3) discards the press. The host only ever sees button *releases*
    // (the existing safety behaviour of `release_buttons`), never a press.
    let r = emulate_taps(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(600), 3, 0.5, 0.5),
    ]);
    let pressed: Vec<_> = r.iter().flatten().filter(|(_, v)| *v == 1).collect();
    assert!(pressed.is_empty(), "cancel must not press a button: {r:?}");
}

#[cfg(test)]
#[test]
fn kde_uinput_path_carries_pointer_and_keyboard_together() {
    use crate::proto::ps_rpc::pico_connect::{DisplayType, Resolution};
    use std::os::fd::{FromRawFd, IntoRawFd};

    // KDE / X11: no Wayland virtual pointer, so mouse *and* keyboard share one uinput device.
    let (tx, mut rx) = std::os::unix::net::UnixStream::pair().unwrap();
    let mut dev = VirtualInputDevice {
        file: Some(unsafe { File::from_raw_fd(tx.into_raw_fd()) }),
        pointer: Box::new(UinputPointer::default()),
        outputs: HashMap::new(),
        rects: HashMap::new(),
        bounds: None,
        layout_displays: Vec::new(),
        layout_gen: 0,
        layout_checked: None,
        passive_hover: true,
        last_hover: None,
        last_hover_aimed: false,
        joystick: JoystickScroller::from_env(),
        last_scroll_log: None,
        touch: None,
        touch_target: None,
        press: None,
        click_release: None,
        ax_held: 0,
        kde_touch: None,
        long_press_min: LONG_PRESS_MIN,
        pending: Vec::new(),
    };
    dev.set_layout(&[DisplayInfo {
        display_id: "1".to_string(),
        display_type: DisplayType::KDisplayTypePhysical as i32,
        display_name: "DP-1".to_string(),
        current_resolution: Some(Resolution {
            width: 1920.0,
            height: 1080.0,
            scale: 1.0,
        }),
        ..Default::default()
    }]);
    // Hover with an unknown display id must still move the pointer (unmapped uinput aim).
    dev.handle_motion(&MotionEvent {
        display_id: String::new(),
        action_event: 7,
        normalized_x: 0.25,
        normalized_y: 0.75,
        ..Default::default()
    });
    // A keyboard key must reach the same device.
    dev.handle_input_device(&key_event(
        InputDeviceType::KInputDeviceKeyboardWindows,
        0x41,
        true,
    ));
    drop(dev);
    let mut buf = Vec::new();
    std::io::Read::read_to_end(&mut rx, &mut buf).unwrap();
    let evs: Vec<(u16, u16, i32)> = decode_reports(&buf).collect();
    assert!(
        evs.contains(&(EV_ABS, ABS_X, (0.25 * ABS_MAX as f32) as i32)),
        "pointer must move over uinput on KDE: {evs:?}"
    );
    assert!(
        evs.contains(&(EV_ABS, ABS_Y, (0.75 * ABS_MAX as f32) as i32)),
        "pointer must move over uinput on KDE: {evs:?}"
    );
    assert!(
        evs.contains(&(EV_KEY, 30, 1)),
        "keyboard must reach the same uinput device on KDE: {evs:?}"
    );
}

#[cfg(test)]
#[test]
fn legacy_joystick_axes_map_up_down_left_right() {
    // Non-legacy stays identity
    assert_eq!(map_joystick_axes(0.5, -0.25, false), (0.5, -0.25));

    // Legacy 10.6.6 (PICO 4 Ultra):
    // Up (jx=-1, jy=0) -> scroll UP (vx=0, vy=+18)
    let (hx, vy) = map_joystick_axes(-1.0, 0.0, true);
    assert_eq!((hx, vy), (0.0, 1.0));
    let (svx, svy) = joystick_scroll_velocity(hx, vy, 1.0, false);
    assert_eq!(svx, 0.0);
    assert!((svy - 18.0).abs() < 1e-6);

    // Down (jx=+1, jy=0) -> scroll DOWN (vx=0, vy=-18)
    let (hx, vy) = map_joystick_axes(1.0, 0.0, true);
    assert_eq!((hx, vy), (0.0, -1.0));
    let (svx, svy) = joystick_scroll_velocity(hx, vy, 1.0, false);
    assert_eq!(svx, 0.0);
    assert!((svy + 18.0).abs() < 1e-6);

    // Left (jx=0, jy=+1) -> scroll LEFT (vx=-18, vy=0)
    let (hx, vy) = map_joystick_axes(0.0, 1.0, true);
    assert_eq!((hx, vy), (-1.0, 0.0));
    let (svx, svy) = joystick_scroll_velocity(hx, vy, 1.0, false);
    assert!((svx + 18.0).abs() < 1e-6);
    assert_eq!(svy, 0.0);

    // Right (jx=0, jy=-1) -> scroll RIGHT (vx=+18, vy=0)
    let (hx, vy) = map_joystick_axes(0.0, -1.0, true);
    assert_eq!((hx, vy), (1.0, 0.0));
    let (svx, svy) = joystick_scroll_velocity(hx, vy, 1.0, false);
    assert!((svx - 18.0).abs() < 1e-6);
    assert_eq!(svy, 0.0);
}

#[cfg(test)]
#[test]
fn joystick_scroll_invert_defaults_to_true() {
    assert!(parse_joystick_invert(None));
    assert!(parse_joystick_invert(Some("1")));
    assert!(!parse_joystick_invert(Some("0")));
}

#[cfg(test)]
#[test]
fn kde_virtual_display_and_unmapped_uinput_aim_succeed() {
    use crate::proto::ps_rpc::pico_connect::{DisplayType, Resolution};

    let mut rects = HashMap::from([(
        "DP-1".to_string(),
        LogicalMonitorRect {
            x: 0,
            y: 0,
            width: 2560,
            height: 1440,
        },
    )]);
    let displays = vec![
        DisplayInfo {
            display_id: "1".to_string(),
            display_type: DisplayType::KDisplayTypePhysical as i32,
            display_name: "DP-1".to_string(),
            origin_x: 100.0,
            origin_y: 100.0,
            current_resolution: Some(Resolution {
                width: 1920.0,
                height: 1080.0,
                scale: 1.0,
            }),
            ..Default::default()
        },
        DisplayInfo {
            display_id: "2".to_string(),
            display_type: DisplayType::KDisplayTypePicoVirtual as i32,
            display_name: "PICO Virtual (PW#42)".to_string(),
            origin_x: 2560.0,
            origin_y: 0.0,
            current_resolution: Some(Resolution {
                width: 1920.0,
                height: 1080.0,
                scale: 1.0,
            }),
            ..Default::default()
        },
    ];
    fill_missing_display_rects(&mut rects, &displays);
    assert_eq!(rects["DP-1"].x, 0);
    assert_eq!(rects["DP-1"].width, 2560);
    assert_eq!(rects["PICO Virtual (PW#42)"].x, 2560);
    assert_eq!(rects["PICO Virtual (PW#42)"].width, 1920);
    let bounds = LayoutBounds::from_rects(&rects);
    assert_eq!(
        point_with_bounds(&rects, bounds, "PICO Virtual (PW#42)", 0.5, 0.5),
        Some((2560 + 960, 540, 4480, 1440))
    );

    let mut uinput_dev = VirtualInputDevice {
        file: None,
        pointer: Box::new(UinputPointer::default()),
        outputs: HashMap::new(),
        rects,
        layout_displays: Vec::new(),
        layout_gen: 0,
        layout_checked: None,
        bounds,
        passive_hover: true,
        last_hover: None,
        last_hover_aimed: false,
        joystick: JoystickScroller::from_env(),
        last_scroll_log: None,
        touch: None,
        touch_target: None,
        press: None,
        click_release: None,
        ax_held: 0,
        kde_touch: None,
        long_press_min: LONG_PRESS_MIN,
        pending: Vec::new(),
    };
    assert!(uinput_dev.aim("", 0.5, 0.5));
    assert!(uinput_dev.aim("unknown", 0.25, 0.75));
}

#[cfg(test)]
#[test]
fn trigger_jitter_neither_moves_nor_cancels_a_quick_click() {
    // Measured: a 130 ms trigger pull jerked the ray by 0.04 of the panel. It is still a
    // click, at the position where the trigger went down.
    let frames = emulate_frames(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(60), 2, 0.52, 0.53),
        (Duration::from_millis(130), 1, 0.54, 0.54),
    ]);
    let keys: Vec<_> = frames
        .iter()
        .flatten()
        .filter(|e| e.0 == EV_KEY)
        .map(|e| (e.1, e.2))
        .collect();
    assert_eq!(keys, vec![(BTN_LEFT, 1), (BTN_LEFT, 0)]);
    let down = frames
        .iter()
        .position(|f| f.iter().any(|e| e.0 == EV_KEY))
        .unwrap();
    assert!(
        frames[down..].iter().flatten().all(|e| e.0 != EV_ABS),
        "the pointer must not move between press and release: {frames:?}"
    );
}

#[cfg(test)]
#[test]
fn a_drag_starts_where_the_press_went_down() {
    let frames = emulate_frames(&[
        (Duration::ZERO, 0, 0.5, 0.5),
        (Duration::from_millis(300), 2, 0.6, 0.5),
        (Duration::from_millis(400), 1, 0.6, 0.5),
    ]);
    let down = frames
        .iter()
        .position(|f| f.contains(&(EV_KEY, BTN_LEFT, 1)))
        .expect("left button pressed");
    assert!(
        frames[down].iter().all(|e| e.0 != EV_ABS),
        "press before moving: {frames:?}"
    );
    assert!(
        frames[down + 1..].iter().flatten().any(|e| e.0 == EV_ABS),
        "then the drag moves"
    );
}

#[cfg(test)]
#[test]
fn stick_scrolls_whole_wheel_notches_starting_at_once() {
    let mut acc = 0.0;
    // 10 notches/s, ticked every 16 ms: the first tick already scrolls one notch...
    assert_eq!(JoystickScroller::take_notches(&mut acc, 10.0, 0.016), 1.0);
    // ...then one notch per 100 ms.
    let total: f64 = (0..30)
        .map(|_| JoystickScroller::take_notches(&mut acc, 10.0, 0.016))
        .sum();
    assert!((4.0..=5.0).contains(&total), "{total}");
    // Reversing scrolls the other way immediately; releasing forgets the remainder.
    assert_eq!(JoystickScroller::take_notches(&mut acc, -10.0, 0.016), -1.0);
    assert_eq!(JoystickScroller::take_notches(&mut acc, 0.0, 0.016), 0.0);
    assert_eq!(acc, 0.0);
}

#[cfg(test)]
#[test]
fn kscreen_rotation_names_match_kwin_transforms() {
    // A portrait monitor turned left: a tap at the top-left of what the headset shows lands at
    // the panel's bottom-left before KWin's 90 degree transform.
    assert_eq!(panel_position("90", 0.0, 0.0), Some((0.0, 1.0)));
    assert_eq!(panel_position("Normal", 0.25, 0.75), Some((0.25, 0.75)));
}

#[cfg(test)]
mod desktop_usage {
    use super::*;
    use InputDeviceType::*;

    #[test]
    fn copy_paste_shortcuts_keep_modifier_order() {
        let seq = [
            (0xa2, true, 29),
            (0x43, true, 46),
            (0x43, false, 46),
            (0x56, true, 47),
            (0x56, false, 47),
            (0xa2, false, 29),
        ];
        let events = seq.map(|(key, down, _)| key_event(KInputDeviceKeyboardWindows, key, down));
        let reports = emulate_events(&events);
        assert_eq!(reports.len(), seq.len());
        for (report, (_, down, key)) in reports.into_iter().zip(seq) {
            assert_eq!(
                report,
                [(EV_KEY, key, i32::from(down)), (EV_SYN, SYN_REPORT, 0)]
            );
        }
    }

    #[test]
    fn android_typing_navigation_and_editing() {
        for (key, code) in [
            (29, 30),
            (7, 11),
            (62, 57),
            (61, 15),
            (67, 14),
            (66, 28),
            (111, 1),
        ] {
            let events =
                [true, false].map(|down| key_event(KInputDeviceKeyboardAndroid, key, down));
            let reports = emulate_events(&events);
            assert_eq!(reports.len(), 2);
            assert_eq!(
                (reports[0][0], reports[1][0]),
                ((EV_KEY, code, 1), (EV_KEY, code, 0))
            );
        }
    }

    #[test]
    fn unregistered_uinput_codes_never_reach_evdev() {
        for key in [-1, 0, 249, 255, 256, i32::MAX] {
            assert!(
                emulate_events(&[key_event(KInputDeviceKeyboardUInput, key, true)]).is_empty(),
                "key {key}"
            );
        }
        assert_eq!(
            emulate_events(&[key_event(KInputDeviceKeyboardUInput, 248, true)])[0][0],
            (EV_KEY, 248, 1)
        );
    }

    #[test]
    fn press_threshold_and_early_jitter_boundaries() {
        for (ms, button) in [(449, BTN_LEFT), (450, BTN_RIGHT), (451, BTN_RIGHT)] {
            let reports = emulate_taps(&[
                (Duration::ZERO, 0, 0.4, 0.4),
                (Duration::from_millis(ms), 1, 0.4, 0.4),
            ]);
            assert_eq!(reports.concat(), [(button, 1), (button, 0)]);
        }
        assert!(!beyond_slop(Duration::from_millis(149), 0.04, 0.));
        assert!(beyond_slop(Duration::from_millis(150), 0.04, 0.));
    }
}

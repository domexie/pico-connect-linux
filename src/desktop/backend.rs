//! Desktop session backends.
//!
//! Everything that depends on *which* compositor / display server we run under goes through
//! [`DesktopBackend`]: monitor detection, logical layout, applying layout edits, mapping
//! ScreenCast streams to monitors, and which capture / pointer paths fit the session.
//!
//! niri, Hyprland and GNOME Wayland use compositor-specific backends before DRM.
//! Other sessions, including Plasma on Wayland and X11, keep KScreen → XRandR → DRM.

use std::collections::HashMap;
use std::sync::OnceLock;

use anyhow::Result;

use super::display::{self, LogicalMonitorRect};
use super::{gnome, hyprland, niri};
use crate::proto::ps_rpc::pico_connect::DisplayInfo;

/// Physical screens and portal matching must refer to the same post-picker snapshot.
pub trait ScreenCastLayout: Send + Sync {
    fn displays(&self) -> Vec<DisplayInfo>;
    fn stream_id(&self, position: Option<(i32, i32)>, size: Option<(i32, i32)>) -> Option<String>;
}

#[derive(Default)]
pub struct ScreenCastMapping {
    pub snapshot: Option<Box<dyn ScreenCastLayout>>,
    pub logical_rects: HashMap<String, LogicalMonitorRect>,
    pub outputs: Option<HashMap<u32, String>>,
}

pub trait DesktopBackend: Send + Sync {
    fn name(&self) -> &'static str;

    /// Physical monitors. `None` / empty means "not available here", try the next backend.
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>>;

    /// Logical monitor rectangles (compositor coordinates) keyed by output name.
    fn logical_rects(&self) -> HashMap<String, LogicalMonitorRect> {
        HashMap::new()
    }

    /// A missing output for an identity owned by this backend must not be guessed.
    fn requires_exact_monitor(&self, _id: &str) -> bool {
        false
    }

    /// Read the portal mapping once after the picker closes. Backends with a
    /// single layout snapshot can resolve both identity and geometry from it.
    fn screencast_mapping(&self) -> ScreenCastMapping {
        ScreenCastMapping {
            logical_rects: self.logical_rects(),
            outputs: self.screencast_outputs(),
            ..Default::default()
        }
    }

    /// Apply the physical displays' origins to the OS. `None` = this backend can't, try the next.
    fn apply_layout(&self, physical: &[&DisplayInfo]) -> Option<Result<String>>;

    /// Exact PipeWire ScreenCast node id → output name mapping, if the compositor exposes it.
    /// When `Some`, portal streams are mapped strictly by it (no position/size guessing,
    /// no combined-workspace cropping, no "first stream" fallback).
    fn screencast_outputs(&self) -> Option<HashMap<u32, String>> {
        None
    }

    /// The compositor supports wlr-screencopy well enough to prefer it over the ScreenCast
    /// portal in `CaptureSource::Auto` (tool availability is checked by the capture code).
    fn prefers_screencopy(&self) -> bool {
        false
    }

    /// Drive the desktop pointer through the compositor's virtual-pointer protocol instead of
    /// a uinput absolute device.
    fn native_pointer(&self) -> bool {
        false
    }

    /// Output transform name (`Normal`, `90`, `180`, `270`, `Flipped*`) of `output`, for
    /// compositor-native capture/touch paths that must rotate frames themselves.
    fn output_transform(&self, _output: &str) -> Option<String> {
        None
    }
}

// GNOME may use the generic KScreen → XRandR → DRM chain. Check the session,
// not the display detection tool, and preserve Plasma in mixed environments.
fn is_gnome_wayland(desktop: &str, session: &str, has_display: bool) -> bool {
    let mut names = desktop.split(':').map(str::trim);
    (session.eq_ignore_ascii_case("wayland") || (session.is_empty() && has_display))
        && names.clone().any(|n| n.eq_ignore_ascii_case("gnome"))
        && !names.any(|n| n.eq_ignore_ascii_case("kde") || n.eq_ignore_ascii_case("plasma"))
}

#[test]
fn only_gnome_wayland_enables_session_capabilities() {
    assert!(is_gnome_wayland("ubuntu:GNOME", "wayland", false));
    assert!(is_gnome_wayland(" gnome :GNOME-Classic", "", true));
    assert!(!is_gnome_wayland("GNOME", "x11", true));
    assert!(!is_gnome_wayland("GNOME", "", false));
    for desktop in [
        "KDE",
        "KDE:Plasma",
        "Plasma:GNOME",
        "GNOME:KDE",
        "GNOME-Classic",
        "notGNOME",
        "GNOME-like",
        "niri",
        "",
    ] {
        assert!(!is_gnome_wayland(desktop, "wayland", true));
    }
}

/// niri: compositor IPC (`niri msg`), wlr-screencopy and wlr virtual pointer.
pub struct Niri;

impl DesktopBackend for Niri {
    fn name(&self) -> &'static str {
        "niri"
    }
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>> {
        match niri::Layout::query() {
            Ok(layout) => Some(layout.displays()),
            Err(e) => {
                tracing::warn!("niri display detection failed: {e:#}; falling back to DRM");
                None
            }
        }
    }
    fn logical_rects(&self) -> HashMap<String, LogicalMonitorRect> {
        niri::Layout::query().map(|l| l.rects()).unwrap_or_default()
    }
    fn apply_layout(&self, physical: &[&DisplayInfo]) -> Option<Result<String>> {
        Some(niri::Layout::query().and_then(|l| l.apply(physical)))
    }
    fn screencast_outputs(&self) -> Option<HashMap<u32, String>> {
        Some(niri::cast_outputs())
    }
    fn prefers_screencopy(&self) -> bool {
        true
    }
    fn native_pointer(&self) -> bool {
        true
    }
    fn output_transform(&self, output: &str) -> Option<String> {
        niri::Layout::query()
            .ok()?
            .output_transform(output)
            .map(str::to_string)
    }
}

/// GNOME Wayland (`org.gnome.Mutter.DisplayConfig`, read-only).
pub struct Gnome;

impl Gnome {
    fn layout() -> Option<gnome::Layout> {
        match gnome::Layout::query() {
            Ok(layout) => Some(layout),
            Err(e) => {
                tracing::warn!("GNOME GetCurrentState query failed: {e:#}");
                None
            }
        }
    }
}

impl DesktopBackend for Gnome {
    fn name(&self) -> &'static str {
        "gnome"
    }
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>> {
        Self::layout().map(|layout| layout.displays())
    }
    fn requires_exact_monitor(&self, id: &str) -> bool {
        gnome::is_monitor_id(id)
    }
    fn screencast_mapping(&self) -> ScreenCastMapping {
        ScreenCastMapping {
            snapshot: Self::layout().map(|layout| Box::new(layout) as Box<dyn ScreenCastLayout>),
            ..Default::default()
        }
    }
    fn logical_rects(&self) -> HashMap<String, LogicalMonitorRect> {
        Self::layout()
            .map(|layout| layout.rects())
            .unwrap_or_default()
    }
    fn apply_layout(&self, _physical: &[&DisplayInfo]) -> Option<Result<String>> {
        None
    }
    fn output_transform(&self, output: &str) -> Option<String> {
        Self::layout()?.output_transform(output).map(str::to_string)
    }
}

/// Hyprland (`hyprctl`), wlr-screencopy (`wf-recorder`) and headless virtual outputs.
pub struct Hyprland;

impl DesktopBackend for Hyprland {
    fn name(&self) -> &'static str {
        "hyprland"
    }
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>> {
        hyprland::detect_displays()
    }
    fn logical_rects(&self) -> HashMap<String, LogicalMonitorRect> {
        hyprland::logical_rects()
    }
    fn apply_layout(&self, _physical: &[&DisplayInfo]) -> Option<Result<String>> {
        None
    }
    fn prefers_screencopy(&self) -> bool {
        true
    }
    fn output_transform(&self, output: &str) -> Option<String> {
        hyprland::output_transform(output)
    }
}

/// KDE Plasma (`kscreen-doctor`).
pub struct KScreen;

impl DesktopBackend for KScreen {
    fn name(&self) -> &'static str {
        "kscreen"
    }
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>> {
        display::detect_via_kscreen()
    }
    fn logical_rects(&self) -> HashMap<String, LogicalMonitorRect> {
        display::detect_kscreen_logical_rects()
    }
    fn apply_layout(&self, physical: &[&DisplayInfo]) -> Option<Result<String>> {
        display::apply_layout_kscreen(physical)
    }
    fn output_transform(&self, output: &str) -> Option<String> {
        display::kscreen_output_transform(output)
    }
}

/// X11 (`xrandr`).
pub struct Xrandr;

impl DesktopBackend for Xrandr {
    fn name(&self) -> &'static str {
        "xrandr"
    }
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>> {
        display::detect_via_xrandr()
    }
    fn apply_layout(&self, physical: &[&DisplayInfo]) -> Option<Result<String>> {
        display::apply_layout_xrandr(physical)
    }
}

/// Headless / last resort: DRM connectors from sysfs (read-only).
pub struct Drm;

impl DesktopBackend for Drm {
    fn name(&self) -> &'static str {
        "drm"
    }
    fn detect_displays(&self) -> Option<Vec<DisplayInfo>> {
        display::detect_via_drm()
    }
    fn apply_layout(&self, _physical: &[&DisplayInfo]) -> Option<Result<String>> {
        None
    }
}

// Only opt into Mutter for a GNOME Wayland session. Never drop Plasma's XRandR
// fallback: the same chain handles detection and applying a monitor layout.
fn default_chain(
    desktop: &str,
    session: &str,
    has_wayland: bool,
) -> Vec<&'static dyn DesktopBackend> {
    if is_gnome_wayland(desktop, session, has_wayland) {
        vec![&Gnome, &Drm]
    } else {
        vec![&KScreen, &Xrandr, &Drm]
    }
}

/// Backends to try, in order, for this session (decided once from the environment).
pub fn chain() -> &'static [&'static dyn DesktopBackend] {
    static CHAIN: OnceLock<Vec<&'static dyn DesktopBackend>> = OnceLock::new();
    CHAIN.get_or_init(|| {
        let chain: Vec<&'static dyn DesktopBackend> = if niri::active() {
            vec![&Niri, &Drm]
        } else if hyprland::active() {
            vec![&Hyprland, &Drm]
        } else {
            default_chain(
                &std::env::var("XDG_CURRENT_DESKTOP").unwrap_or_default(),
                &std::env::var("XDG_SESSION_TYPE").unwrap_or_default(),
                std::env::var_os("WAYLAND_DISPLAY").is_some_and(|s| !s.is_empty()),
            )
        };
        tracing::info!(
            backends = ?chain.iter().map(|b| b.name()).collect::<Vec<_>>(),
            "desktop backends"
        );
        chain
    })
}

/// The session's main backend (capabilities and logical layout come from it).
pub fn primary() -> &'static dyn DesktopBackend {
    chain()[0]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(desktop: &str, session: &str, has_wayland: bool) -> Vec<&'static str> {
        default_chain(desktop, session, has_wayland)
            .iter()
            .map(|backend| backend.name())
            .collect()
    }

    #[test]
    fn plasma_keeps_kscreen_and_both_fallbacks() {
        for desktop in ["KDE", "Plasma", "KDE:GNOME", "gnome:plasma", ""] {
            for (session, display) in [("wayland", true), ("x11", false), ("", true)] {
                assert_eq!(
                    names(desktop, session, display),
                    ["kscreen", "xrandr", "drm"],
                    "{desktop}:{session}"
                );
            }
        }
    }

    #[test]
    fn only_the_owning_backend_rejects_stale_monitor_fallbacks() {
        let id = (1_u64 << 30).to_string();
        let backend = default_chain("ubuntu:GNOME", "wayland", true)[0];
        assert!(backend.requires_exact_monitor(&id));
        for other in ["", "1", "1001"] {
            assert!(!backend.requires_exact_monitor(other));
        }
        for backend in default_chain("GNOME:KDE", "wayland", true) {
            assert!(!backend.requires_exact_monitor(&id));
        }
    }

    #[test]
    fn only_gnome_wayland_uses_mutter() {
        assert_eq!(names("ubuntu:GNOME", "wayland", false), ["gnome", "drm"]);
        assert_eq!(names("gnome", "", true), ["gnome", "drm"]);
        for (session, display) in [("x11", false), ("x11", true), ("", false)] {
            assert_eq!(
                names("GNOME", session, display),
                ["kscreen", "xrandr", "drm"]
            );
        }
    }
}

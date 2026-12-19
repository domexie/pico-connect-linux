//! Opt-in PipeWire → GStreamer VA encoding. Never substitute another GPU if the
//! VA plugin registered its default elements on a different render node.
use anyhow::{Context, Result};
use gst::prelude::*;
use gstreamer as gst;
use tracing::info;

use super::capture::{gst_element_available, hdr_test_mode};
use super::virtual_display::PipeWireCrop;
use crate::media::encoder::VideoEncoderConfig;
use crate::proto::ps_rpc::video_codec_config::VideoCodecType;
use crate::session::DESKTOP_UNLOCKED_MAX_KBPS;

#[derive(Clone, Copy)]
pub(super) struct Encoder {
    pub element: &'static str,
    parser: &'static str,
    out_caps: &'static str,
}

impl Encoder {
    fn requested(cfg: &VideoEncoderConfig, enabled: Option<&str>, hdr_test: bool) -> Option<Self> {
        if enabled != Some("1") || cfg.bit_depth_10 || hdr_test {
            return None;
        }
        match cfg.codec {
            VideoCodecType::KH264 => Some(Self {
                element: "vah264enc",
                parser: "h264parse",
                out_caps: "video/x-h264,stream-format=byte-stream,alignment=au",
            }),
            VideoCodecType::KH265 => Some(Self {
                element: "vah265enc",
                parser: "h265parse",
                out_caps: "video/x-h265,stream-format=byte-stream,alignment=au",
            }),
            _ => None,
        }
    }

    pub fn detect(cfg: &VideoEncoderConfig) -> Option<Self> {
        let enabled = std::env::var("PICO_VAAPI_PIPEWIRE").ok();
        let encoder = Self::requested(cfg, enabled.as_deref(), hdr_test_mode())?;
        let device =
            std::env::var("PICO_VAAPI_DEVICE").unwrap_or_else(|_| "/dev/dri/renderD128".into());
        for element in [encoder.element, "vapostproc"] {
            if !on_device(element, &device) {
                info!(%device, element, "GStreamer VA element unavailable on selected render node; using FFmpeg VA-API");
                return None;
            }
        }
        if !gst_element_available(encoder.parser) {
            info!(
                parser = encoder.parser,
                "GStreamer parser unavailable; using FFmpeg VA-API"
            );
            return None;
        }
        info!(%device, encoder = encoder.element, "selected GStreamer VA render node");
        Some(encoder)
    }
}

fn device_path(inspect: &str) -> Option<&str> {
    let mut lines = inspect.lines();
    lines.find(|line| {
        line.trim_start()
            .strip_prefix("device-path")
            .is_some_and(|rest| rest.trim_start().starts_with(':'))
    })?;
    lines.take(4).find_map(|line| {
        line.trim()
            .strip_prefix("String. Default: \"")?
            .strip_suffix('"')
    })
}

fn on_device(element: &str, device: &str) -> bool {
    let Ok(output) = std::process::Command::new("gst-inspect-1.0")
        .env("LC_ALL", "C")
        .arg(element)
        .output()
    else {
        return false;
    };
    if !output.status.success() {
        return false;
    }
    let inspect = String::from_utf8_lossy(&output.stdout);
    let Some(actual) = device_path(&inspect) else {
        return false;
    };
    actual == device
        || std::fs::canonicalize(actual)
            .ok()
            .zip(std::fs::canonicalize(device).ok())
            .is_some_and(|(actual, selected)| actual == selected)
}

// The generic XRandR/DRM backends assume 60 Hz. Let users with a physical
// 120 Hz GNOME monitor opt in without querying Mutter on other desktops.
pub(super) fn request_120_to_90() -> bool {
    std::env::var("PICO_GNOME_120_TO_90").as_deref() == Ok("1")
        && std::env::var_os("WAYLAND_DISPLAY").is_some()
        && std::env::var("XDG_CURRENT_DESKTOP").is_ok_and(|desktop| is_gnome(&desktop))
        && gst_element_available("capssetter")
}

fn is_gnome(desktop: &str) -> bool {
    let mut names = desktop.split(':').map(str::trim);
    names.clone().any(|name| name.eq_ignore_ascii_case("gnome"))
        && !names
            .any(|name| name.eq_ignore_ascii_case("kde") || name.eq_ignore_ascii_case("plasma"))
}

pub(super) struct Pipeline {
    pub node_id: u32,
    pub portal_fd: bool,
    pub zero_copy: bool,
    pub crop: Option<PipeWireCrop>,
    pub width: u32,
    pub height: u32,
    pub max_fps: u32,
    pub split_120_90: bool,
    pub bitrate_kbps: u32,
    pub encoder: Encoder,
}

impl Pipeline {
    pub fn args(&self) -> Vec<String> {
        let fps = self.max_fps.clamp(15, 240);
        let split = self.split_120_90 && fps == 90 && self.zero_copy;
        let mut args = vec!["-q".into(), "pipewiresrc".into()];
        if self.portal_fd {
            args.push("fd=3".into());
        }
        let capture_fps = if split { 120 } else { fps };
        let source = if self.zero_copy {
            // Preserve DRM format and modifier for vapostproc to import.
            format!("video/x-raw(memory:DMABuf),format=DMA_DRM,max-framerate={capture_fps}/1")
        } else {
            format!("video/x-raw,max-framerate={fps}/1")
        };
        args.extend([
            format!("path={}", self.node_id),
            "stream-properties=props,node.dont-fallback=(boolean)true,node.dont-reconnect=(boolean)true".into(),
            "do-timestamp=true".into(),
            "max-buffers=4".into(),
            "!".into(),
            source,
            "!".into(),
            "queue".into(),
            "max-size-buffers=2".into(),
            "max-size-bytes=0".into(),
            "max-size-time=0".into(),
            "leaky=downstream".into(),
            "!".into(),
        ]);
        if split {
            // Drop surplus buffers before VA import, not after encoding.
            args.extend(["identity".into(), "name=pico_120_to_90".into(), "!".into()]);
        }
        if let Some(crop) = self.crop.filter(|c| !c.is_empty()) {
            args.extend([
                "videocrop".into(),
                format!("left={}", crop.left),
                format!("top={}", crop.top),
                format!("right={}", crop.right),
                format!("bottom={}", crop.bottom),
                "!".into(),
            ]);
        }
        let bitrate = self.bitrate_kbps.clamp(4_000, DESKTOP_UNLOCKED_MAX_KBPS);
        args.extend([
            "vapostproc".into(),
            "!".into(),
            format!(
                "video/x-raw(memory:VAMemory),format=NV12,width={},height={}",
                self.width, self.height
            ),
            "!".into(),
        ]);
        if split {
            // Tell rate control about the 90 fps limit without duplicating idle frames.
            args.extend([
                "capssetter".into(),
                "caps=video/x-raw,max-framerate=(fraction)90/1".into(),
                "!".into(),
            ]);
        }
        args.extend([
            self.encoder.element.into(),
            "name=pico_encoder".into(),
            "rate-control=cbr".into(),
            format!("bitrate={bitrate}"),
            format!("cpb-size={}", bitrate / 4),
            format!("key-int-max={fps}"),
            "b-frames=0".into(),
            "target-usage=7".into(),
            "aud=false".into(),
            "!".into(),
            self.encoder.parser.into(),
            "config-interval=-1".into(),
            "!".into(),
            self.encoder.out_caps.into(),
            "!".into(),
            "fdsink".into(),
            "fd=1".into(),
            "sync=false".into(),
        ]);
        args
    }
}

/// Keep one real buffer per 1/90 s slot. Restarting the interval at every
/// accepted frame would reduce a 120 Hz source to only 60 frames per second.
#[derive(Default)]
struct FrameSlots {
    last: Option<u64>,
}

impl FrameSlots {
    fn accept(&mut self, pts: u64) -> bool {
        let slot = |t: u64| u128::from(t) * 90 / 1_000_000_000;
        if self
            .last
            .is_some_and(|last| pts >= last && slot(pts) == slot(last))
        {
            return false;
        }
        self.last = Some(pts);
        true
    }
}

/// Only touch our named VA elements, before the helper enters PLAYING.
pub(super) fn configure(pipeline: &gst::Element) -> Result<()> {
    let Some(bin) = pipeline.downcast_ref::<gst::Bin>() else {
        return Ok(());
    };
    if let Some(pacer) = bin.by_name("pico_120_to_90") {
        let slots = std::sync::Mutex::new(FrameSlots::default());
        let pad = pacer.static_pad("sink").context("missing pacing pad")?;
        pad.add_probe(gst::PadProbeType::BUFFER, move |_, info| {
            if let Some(pts) = info.buffer().and_then(|buf| buf.pts())
                && !slots
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .accept(pts.nseconds())
            {
                return gst::PadProbeReturn::Drop;
            }
            gst::PadProbeReturn::Ok
        })
        .context("install 120 to 90 FPS probe")?;
    }
    // AMD HEVC CBR can spend the unused budget of a static desktop on a huge IDR.
    if let Some(encoder) = bin.by_name("pico_encoder")
        && let Some(factory) = encoder.factory()
        && factory.name() == "vah265enc"
        && factory.longname().contains("AMD")
        && encoder.find_property("min-qp").is_some_and(|p| {
            p.value_type() == u32::static_type()
                && p.flags().contains(gst::glib::ParamFlags::WRITABLE)
        })
    {
        encoder.set_property("min-qp", 22u32);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use VideoCodecType::{KAv1, KH264, KH265};

    fn pipeline(zero_copy: bool, codec: VideoCodecType) -> Pipeline {
        let cfg = VideoEncoderConfig {
            codec,
            ..Default::default()
        };
        Pipeline {
            node_id: 73,
            portal_fd: true,
            zero_copy,
            crop: None,
            width: 2560,
            height: 1600,
            max_fps: 60,
            split_120_90: false,
            bitrate_kbps: 60_000,
            encoder: Encoder::requested(&cfg, Some("1"), false).unwrap(),
        }
    }

    #[test]
    fn direct_va_requires_explicit_opt_in_and_eight_bit_avc_or_hevc() {
        let mut cfg = VideoEncoderConfig::default();
        for enabled in [None, Some(""), Some("0"), Some("true")] {
            assert!(Encoder::requested(&cfg, enabled, false).is_none());
        }
        assert!(Encoder::requested(&cfg, Some("1"), true).is_none());
        cfg.bit_depth_10 = true;
        assert!(Encoder::requested(&cfg, Some("1"), false).is_none());
        cfg.bit_depth_10 = false;
        cfg.codec = KAv1;
        assert!(Encoder::requested(&cfg, Some("1"), false).is_none());
    }

    #[test]
    fn gdp_framing_precedes_the_unsynchronised_sink() {
        for codec in [KH264, KH265] {
            let mut p = pipeline(true, codec);
            p.bitrate_kbps = u32::MAX;
            let mut args = p.args();
            super::super::capture::frame_gpu_output(&mut args);
            assert!(args.contains(&format!("bitrate={DESKTOP_UNLOCKED_MAX_KBPS}")));
            assert!(
                args.ends_with(
                    &[
                        p.encoder.out_caps,
                        "!",
                        "gdppay",
                        "crc-header=false",
                        "!",
                        "fdsink",
                        "fd=1",
                        "sync=false",
                    ]
                    .map(String::from)
                )
            );
        }
    }

    #[test]
    fn dmabuf_keeps_conversion_and_encoding_on_gpu() {
        for (codec, element, parser) in [
            (KH264, "vah264enc", "h264parse"),
            (KH265, "vah265enc", "h265parse"),
        ] {
            let p = pipeline(true, codec);
            let args = p.args();
            for required in [
                "fd=3",
                "path=73",
                "stream-properties=props,node.dont-fallback=(boolean)true,node.dont-reconnect=(boolean)true",
                "video/x-raw(memory:DMABuf),format=DMA_DRM,max-framerate=60/1",
                "video/x-raw(memory:VAMemory),format=NV12,width=2560,height=1600",
                "max-buffers=4",
                "max-size-buffers=2",
                "max-size-bytes=0",
                "max-size-time=0",
                "leaky=downstream",
                "vapostproc",
                element,
                parser,
                p.encoder.out_caps,
                "config-interval=-1",
                "rate-control=cbr",
                "bitrate=60000",
                "cpb-size=15000",
                "key-int-max=60",
                "b-frames=0",
                "aud=false",
                "sync=false",
            ] {
                assert!(args.iter().any(|arg| arg == required), "missing {required}");
            }
            assert!(!args.iter().any(|arg| {
                arg.starts_with("keepalive-time=")
                    || matches!(arg.as_str(), "videoconvert" | "videoscale" | "cudaupload")
            }));
        }
    }

    #[test]
    fn system_memory_preserves_crop_and_frame_rate_limit() {
        let mut p = pipeline(false, KH265);
        p.portal_fd = false;
        p.max_fps = 30;
        p.crop = Some(PipeWireCrop {
            left: 10,
            top: 20,
            right: 30,
            bottom: 40,
        });
        let line = p.args().join(" ");
        assert!(line.contains("video/x-raw,max-framerate=30/1"));
        assert!(line.contains("videocrop left=10 top=20 right=30 bottom=40 ! vapostproc"));
        assert!(line.contains("key-int-max=30"));
        assert!(!line.contains("fd=3") && !line.contains("DMA_DRM"));
    }

    #[test]
    fn only_exact_gnome_desktop_tokens_allow_the_split() {
        assert!(is_gnome("ubuntu:GNOME"));
        assert!(is_gnome("gnome"));
        for desktop in [
            "KDE",
            "KDE:Plasma",
            "KDE:GNOME",
            "GNOME:Plasma",
            "notGNOME",
            "GNOME-like",
            "",
        ] {
            assert!(!is_gnome(desktop));
        }
    }

    #[test]
    fn split_only_paces_ninety_fps_dma_buf_before_import() {
        let mut p = pipeline(true, KH265);
        p.max_fps = 90;
        assert!(!p.args().join(" ").contains("pico_120_to_90"));
        p.split_120_90 = true;
        let line = p.args().join(" ");
        assert!(line.contains("max-framerate=120/1"));
        assert!(line.contains("identity name=pico_120_to_90 ! vapostproc"));
        assert!(line.contains("max-framerate=(fraction)90/1 ! vah265enc"));
        assert!(line.contains("key-int-max=90"));
        p.zero_copy = false;
        assert!(!p.args().join(" ").contains("pico_120_to_90"));
        p.zero_copy = true;
        p.max_fps = 60;
        assert!(!p.args().join(" ").contains("pico_120_to_90"));
    }

    #[test]
    fn slots_keep_ninety_real_frames_and_resume_after_gaps() {
        let mut slots = FrameSlots::default();
        let kept = (0..1200u64)
            .filter(|i| slots.accept(i * 1_000_000_000 / 120))
            .count();
        assert_eq!(kept, 900);
        assert!(slots.accept(30_000_000_000));
        assert!(!slots.accept(30_000_000_001));
        assert!(slots.accept(0));
    }

    #[test]
    fn gst_device_inspection_reads_the_actual_render_node() {
        let inspect = "  device-path         : DRM device path\n                        flags: readable\n                        String. Default: \"/dev/dri/renderD129\"\n";
        assert_eq!(device_path(inspect), Some("/dev/dri/renderD129"));
        assert_eq!(device_path("No such element"), None);
        assert_eq!(
            device_path("device-path : unknown\n flags: readable\n"),
            None
        );
    }
}

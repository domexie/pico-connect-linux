//! Linux Desktop Screen Capture & Streaming pipeline.
//!
//! Captures the Linux desktop via:
//! - Wayland screencopy (`wf-recorder` with DMA-BUF/VA-API, SHM/NVENC, or raw NUT → FFmpeg) for named niri outputs.
//! - PipeWire/GStreamer (`gst-launch-1.0 pipewiresrc ! ...`) for Wayland virtual displays
//!   (by PipeWire `node_id`) or when `--capture pipewire` / `PICO_PW_NODE` is selected,
//!   piped through the unified FFmpeg hardware/software encoder (`NVENC` / `VA-API` / Software,
//!   H.264 / H.265 / AV1, 10-bit, keyframe recovery).
//! - X11 (`ffmpeg -f x11grab`) when running under X11 or XWayland (`DISPLAY` set).
//! - Synthetic animated test pattern (`ffmpeg -f lavfi -i testsrc2`) as fallback or `--capture test`.
//!
//! Encoded Access Units are wrapped in `PICODynamicExtensionPacket` (`kDynamicExtension = 4`),
//! `PicoDynamicPacket` (`kDynamic = 3`), or `kRaw = 0` and transmitted over the allocated
//! PICO Connect video channel.

use std::os::fd::AsRawFd;
use std::process::Stdio;
use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use bytes::{Buf, Bytes, BytesMut};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::process::Command;
use tokio::sync::{mpsc, watch};
use tracing::{debug, info, warn};

use super::{va_control, vaapi};
use crate::desktop::virtual_display::{PipeWireCrop, PipeWireSource, VirtualDisplayManager};
use crate::media::dynamic_packet::{
    DynamicExtension, PicoDynamicHeader, PoseHeader, VideoPacketFormat,
    serialize_dynamic_extension_packet,
};
use crate::media::encoder::{
    CaptureSource, EncoderBackend, VideoEncoderConfig, VideoFrameSplitter,
    build_ffmpeg_encoder_args, effective_backend, spawn_stderr_drain,
};
use crate::proto::ps_rpc::package_config::PackageType;
use crate::proto::ps_rpc::video_codec_config::VideoCodecType;
use crate::session::DESKTOP_UNLOCKED_MAX_KBPS;
use crate::transport::tcp::PeerSender;

fn now_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as i64
}

fn now_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as i64
}

/// Drop a leading access unit delimiter (H.265 NAL type 35, H.264 type 9) from an Annex-B
/// access unit. `h26xparse` inserts one in front of every frame, and the headset looks at the
/// first NAL to find keyframes: with an AUD there, it took no frame for a keyframe, dropped
/// everything as "not continuous" and kept asking for keyframes (a black desktop).
pub fn strip_leading_aud(codec: VideoCodecType, au: Bytes) -> Bytes {
    let start = if au.starts_with(&[0, 0, 0, 1]) {
        4
    } else if au.starts_with(&[0, 0, 1]) {
        3
    } else {
        return au;
    };
    let Some(&header) = au.get(start) else {
        return au;
    };
    let is_aud = match codec {
        VideoCodecType::KH265 => (header >> 1) & 0x3f == 35,
        VideoCodecType::KH264 => header & 0x1f == 9,
        _ => false,
    };
    if !is_aud {
        return au;
    }
    // The next start code begins the first real NAL unit.
    match au[start..].windows(3).position(|w| w == [0, 0, 1]) {
        Some(p) => {
            let mut next = start + p;
            if next > 0 && au[next - 1] == 0 {
                next -= 1;
            }
            au.slice(next..)
        }
        None => au,
    }
}

fn package_desktop_au(package_type: VideoPacketFormat, frame_index: u32, au: Bytes) -> Bytes {
    let t_ms = now_ms();
    let t_ns = now_ns();
    match package_type.wire_type() {
        PackageType::KDynamicExtension => {
            let exts = [
                DynamicExtension::TimeStatics {
                    pose_generated_timestamp_ns: t_ns,
                    capture_start_timestamp_ns: t_ns,
                    present_time_cost_ns: 0,
                },
                DynamicExtension::CodecInfo {
                    start_timestamp_ms: t_ms,
                    finish_timestamp_ms: t_ms,
                },
            ];
            serialize_dynamic_extension_packet(frame_index, &exts, &au)
        }
        PackageType::KRaw => au,
        _ => {
            let hdr = PicoDynamicHeader {
                frame_index,
                pose: PoseHeader::identity(),
                gaze_x: 0.5,
                gaze_y: 0.5,
                timestamp_ns: t_ns,
                stat_encode_start: 0,
                stat_encode_finish: 0,
                stat_present_cost: 0,
            };
            package_type.serialize_dynamic(&hdr, &au)
        }
    }
}

/// Backends with good wlr-screencopy support (niri) prefer it in Auto when `wf-recorder` is
/// installed. Other Wayland desktops keep their portal default. An explicit PipeWire node also
/// takes precedence in Auto.
fn prefer_screencopy() -> bool {
    super::backend::primary().prefers_screencopy()
        && std::env::var_os("PICO_PW_NODE").is_none()
        && std::env::var_os("PATH").is_some_and(|paths| {
            use std::os::unix::fs::PermissionsExt;
            std::env::split_paths(&paths).any(|dir| {
                dir.join("wf-recorder")
                    .metadata()
                    .is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
            })
        })
}

pub(crate) fn needs_physical_portal(source: CaptureSource) -> bool {
    std::env::var_os("WAYLAND_DISPLAY").is_some()
        && (source == CaptureSource::PipeWire
            || (source == CaptureSource::Auto && !prefer_screencopy()))
}

// wf-recorder hardcodes /tmp/wf-recorder-shared-* for its mmap buffers.
// With a disk-backed /tmp, compositor writes to those mappings can block even
// the physical pointer on writeback. Isolate only the recorder's /tmp.
fn screencopy_command() -> Command {
    use std::sync::OnceLock;
    static PRIVATE_TMP: OnceLock<bool> = OnceLock::new();
    let private = *PRIVATE_TMP.get_or_init(|| {
        let mut fs = std::mem::MaybeUninit::<libc::statfs>::uninit();
        // SAFETY: statfs initializes fs on success; the pathname is NUL terminated.
        if unsafe { libc::statfs(c"/tmp".as_ptr(), fs.as_mut_ptr()) } == 0
            && unsafe { fs.assume_init() }.f_type == libc::TMPFS_MAGIC
        {
            return false;
        }
        let ok = std::process::Command::new("bwrap")
            .args([
                "--bind", "/", "/", "--dev-bind", "/dev", "/dev", "--tmpfs", "/tmp", "--", "true",
            ])
            .status()
            .is_ok_and(|s| s.success());
        if !ok {
            warn!("disk-backed /tmp: install bubblewrap or mount /tmp on tmpfs to avoid screencopy writeback stalls; continuing without private /tmp");
        }
        ok
    });
    if private {
        let mut cmd = Command::new("bwrap");
        cmd.args([
            "--die-with-parent",
            "--bind",
            "/",
            "/",
            "--dev-bind",
            "/dev",
            "/dev",
            "--tmpfs",
            "/tmp",
            "--",
            "wf-recorder",
        ]);
        cmd
    } else {
        Command::new("wf-recorder")
    }
}

// wf-recorder applies the output transform *after* our filters. Downsample before
// rotating and feed NVENC here instead of piping full-size raw frames to ffmpeg.
fn direct_nvenc_args(cfg: &VideoEncoderConfig, output: &str, swap: bool) -> Vec<String> {
    let (w, h) = if swap {
        (cfg.height, cfg.width)
    } else {
        (cfg.width, cfg.height)
    };
    let (codec, mux) = if cfg.codec == VideoCodecType::KH265 {
        ("hevc_nvenc", "hevc")
    } else {
        ("h264_nvenc", "h264")
    };
    let rate = cfg.bitrate_kbps.max(500);
    let mut args: Vec<String> = [
        "-o",
        output,
        "--no-dmabuf",
        "-D",
        "-r",
        &cfg.fps.to_string(),
        "-F",
        &format!("fps={},scale={w}:{h}:flags=fast_bilinear", cfg.fps),
        "-x",
        "nv12",
        "-c",
        codec,
        "-b",
        "0",
        "-m",
        mux,
        "-f",
        "pipe:1",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    for opt in [
        "preset=p1".into(),
        "tune=ull".into(),
        "zerolatency=1".into(),
        "delay=0".into(),
        "rc-lookahead=0".into(),
        "rc=cbr".into(),
        format!("b={rate}k"),
        format!("maxrate={rate}k"),
        format!("bufsize={}k", rate.div_ceil(4)),
        format!("g={}", (cfg.fps / 2).max(15)),
    ] {
        args.extend(["-p".into(), opt]);
    }
    args
}

// Rotation is applied after scaling, matching wf-recorder's SHM path. Specifying
// transpose_vaapi explicitly also prevents wf-recorder appending a CPU transpose.
#[derive(Clone, Copy, Debug)]
struct OutputTransform {
    swap: bool,
    filters: &'static str,
}

impl OutputTransform {
    fn parse(name: &str) -> Option<Self> {
        let (swap, filters) = match name {
            "Normal" => (false, ""),
            "90" => (true, ",transpose_vaapi=dir=clock"),
            "180" => (false, ",transpose_vaapi=dir=reversal"),
            "270" => (true, ",transpose_vaapi=dir=cclock"),
            "Flipped" => (false, ",transpose_vaapi=dir=hflip"),
            "Flipped90" => (true, ",transpose_vaapi=dir=clock,transpose_vaapi=dir=hflip"),
            "Flipped180" => (false, ",transpose_vaapi=dir=vflip"),
            "Flipped270" => (
                true,
                ",transpose_vaapi=dir=cclock,transpose_vaapi=dir=hflip",
            ),
            _ => return None,
        };
        Some(Self { swap, filters })
    }
}

fn vaapi_prefer_low_power() -> bool {
    if let Ok(v) = std::env::var("PICO_VAAPI_LOW_POWER") {
        return v != "0";
    }
    std::fs::read_to_string("/sys/class/drm/renderD128/device/vendor")
        .map(|s| s.trim().eq_ignore_ascii_case("0x8086"))
        .unwrap_or(false)
}

fn dmabuf_args(
    cfg: &VideoEncoderConfig,
    output: &str,
    transform: OutputTransform,
    low_power: bool,
) -> Vec<String> {
    // No hwupload/hwdownload: the VAAPI-only filter must accept a hardware frame
    // or fail. Let wf-recorder select the compositor's DRM device on hybrid GPUs.
    // Place scale_vaapi before wf-recorder's implicit trailing fps=<fps> filter
    // so downscaling happens before rate pacing without stalling 3-display VDENC.
    let (w, h) = if transform.swap {
        (cfg.height, cfg.width)
    } else {
        (cfg.width, cfg.height)
    };
    let (enc, mux) = if cfg.codec == VideoCodecType::KH265 {
        ("hevc_vaapi", "hevc")
    } else {
        ("h264_vaapi", "h264")
    };
    let rate = cfg.bitrate_kbps.max(500);
    let gop = (cfg.fps / 2).max(15);
    let filter = format!(
        "scale_vaapi=w={w}:h={h}:format=nv12:mode=fast{}",
        transform.filters
    );
    let mut args: Vec<String> = [
        "-o",
        output,
        "-D",
        "-r",
        &cfg.fps.to_string(),
        "-F",
        &filter,
        "-c",
        enc,
        "-b",
        "0",
        "-p",
        "async_depth=1",
        "-p",
        &format!("g={gop}"),
        "-p",
        &format!("b={rate}k"),
        "-p",
        &format!("maxrate={rate}k"),
        "-p",
        &format!("bufsize={}k", rate.div_ceil(4)),
    ]
    .into_iter()
    .map(String::from)
    .collect();
    if low_power {
        args.extend(["-p".into(), "low_power=1".into()]);
    }
    args.extend(["-m".into(), mux.into(), "-f".into(), "pipe:1".into()]);
    args
}

// x11grab's video_size selects a rectangle on the root window. The encoder
// size belongs only in the scale filter, including any codec block padding.
fn x11_grab_args(
    displays: &[crate::proto::ps_rpc::pico_connect::DisplayInfo],
    output: Option<&str>,
) -> Option<Vec<String>> {
    let display = match output {
        Some(name) => displays.iter().find(|d| d.display_name == name),
        None => displays.iter().find(|d| d.main_display),
    }?;
    let r = display.current_resolution.as_ref()?;
    if !(r.width > 0. && r.height > 0. && display.origin_x >= 0. && display.origin_y >= 0.) {
        return None;
    }
    Some(vec![
        "-video_size".into(),
        format!("{}x{}", r.width as u32, r.height as u32),
        "-grab_x".into(),
        (display.origin_x as u32).to_string(),
        "-grab_y".into(),
        (display.origin_y as u32).to_string(),
    ])
}

/// Spawn a desktop video streaming task sending frames on `video_channel` (updated dynamically
/// when the HMD returns its remote RX channel in `SetStreamingSessionParamResponse`).
#[allow(clippy::too_many_arguments)]
pub fn spawn_desktop_video_streamer(
    display_id: String,
    physical_output: Option<String>,
    video_channel: Arc<AtomicU8>,
    package_type: impl Into<VideoPacketFormat>,
    capture_source: CaptureSource,
    vdisp_mgr: VirtualDisplayManager,
    mut cfg: VideoEncoderConfig,
    sender: PeerSender,
    mut keyframe_rx: mpsc::Receiver<()>,
    mut stop_rx: watch::Receiver<bool>,
) {
    let package_type = package_type.into();
    // Normalize dimensions to valid even values
    cfg.width = (cfg.width.max(320)) & !1;
    cfg.height = (cfg.height.max(240)) & !1;
    cfg.fps = cfg.fps.clamp(15, 144);

    tokio::spawn(async move {
        let physical_output = match physical_output {
            Some(output) => Some(output),
            None => vdisp_mgr.hyprland_output(&display_id).await,
        };
        let resolved_capture = match capture_source {
            CaptureSource::Auto if physical_output.is_some() && prefer_screencopy() => {
                CaptureSource::Screencopy
            }
            CaptureSource::Screencopy if physical_output.is_none() => CaptureSource::PipeWire,
            CaptureSource::Auto => {
                // On Wayland (e.g. KDE Plasma 6), WAYLAND_DISPLAY is set even when XWayland
                // also sets DISPLAY=:0; always prefer PipeWire ScreenCast over X11 on Wayland!
                if vdisp_mgr.pipewire_node_id(&display_id).await.is_some()
                    || std::env::var("WAYLAND_DISPLAY").is_ok()
                {
                    CaptureSource::PipeWire
                } else if std::env::var("DISPLAY").is_ok() {
                    CaptureSource::X11
                } else {
                    CaptureSource::TestPattern
                }
            }
            other => other,
        };

        if resolved_capture == CaptureSource::PipeWire {
            // If the Wayland ScreenCast portal prompt is still waiting for user approval in the
            // background, wait here without blocking PeerSession KeepAlive!
            if vdisp_mgr.pipewire_node_id(&display_id).await.is_none()
                && vdisp_mgr.is_physical_in_flight()
            {
                info!(
                    display = %display_id,
                    "waiting for Wayland ScreenCast portal approval in background..."
                );
                tokio::select! {
                    _ = stop_rx.changed() => {
                        if *stop_rx.borrow() {
                            return;
                        }
                    }
                    _ = vdisp_mgr.wait_physical_attempt() => {}
                }
            }

            let has_pw = vdisp_mgr.pipewire_node_id(&display_id).await.is_some()
                || std::env::var("PICO_PW_NODE")
                    .ok()
                    .and_then(|s| s.parse::<u32>().ok())
                    .is_some();

            if has_pw {
                run_gstreamer_pipewire_capture(
                    display_id,
                    vdisp_mgr,
                    video_channel,
                    package_type,
                    cfg,
                    sender,
                    keyframe_rx,
                    stop_rx,
                )
                .await;
                return;
            } else {
                warn!(
                    display = %display_id,
                    "no PipeWire node_id or PICO_PW_NODE available; falling back to testsrc2 pattern"
                );
            }
        }

        let effective_capture = if resolved_capture == CaptureSource::PipeWire {
            CaptureSource::TestPattern
        } else {
            resolved_capture
        };

        let mut backend = effective_backend(cfg.backend);
        let mut frame_index: u32 = 1;
        let mut last_kf_restart = Instant::now() - Duration::from_secs(5);
        let mut scale_filter = format!("scale={}:{}", cfg.width, cfg.height);
        let mut x11_region = Vec::new();
        if effective_capture == CaptureSource::X11 {
            let displays = tokio::task::spawn_blocking(super::display::detect_via_xrandr)
                .await
                .ok()
                .flatten();
            if let Some(displays) = displays.filter(|d| !d.is_empty()) {
                let Some(region) = x11_grab_args(&displays, physical_output.as_deref()) else {
                    warn!(?physical_output, "X11 capture output unavailable");
                    return;
                };
                x11_region = region;
            } else {
                // Without XRandR, let x11grab query the X screen size.
                warn!("XRandR unavailable, capturing the X screen");
            }
            info!(?physical_output, ?x11_region, "X11 capture region");
            scale_filter.push_str(":flags=fast_bilinear");
        }

        let mut transform = None;
        if effective_capture == CaptureSource::Screencopy
            && cfg.backend != EncoderBackend::Software
            && !cfg.bit_depth_10
            && matches!(cfg.codec, VideoCodecType::KH264 | VideoCodecType::KH265)
        {
            let output = physical_output.clone().unwrap();
            transform = tokio::task::spawn_blocking(move || {
                OutputTransform::parse(&super::backend::primary().output_transform(&output)?)
            })
            .await
            .ok()
            .flatten();
        }

        let mut dma = transform
            .filter(|_| matches!(cfg.backend, EncoderBackend::Auto | EncoderBackend::Vaapi));
        let mut nvenc = transform.filter(|_| backend == EncoderBackend::Nvenc);
        let mut vaapi_low_power = vaapi_prefer_low_power();

        'encoder_loop: while !*stop_rx.borrow() {
            let direct = dma.is_some() || nvenc.is_some();
            let (mut enc_name, pre_input, post_input) =
                build_ffmpeg_encoder_args(&cfg, backend, Some(&scale_filter));
            let size_arg = format!("{}x{}", cfg.width, cfg.height);
            let fps_arg = cfg.fps.to_string();

            let mut args: Vec<String> =
                vec!["-hide_banner".into(), "-loglevel".into(), "error".into()];
            args.extend(pre_input);
            // Keep the producer in this iteration's scope: stream stop, IDR
            // restarts and encoder fallback must also close the Wayland client.
            let mut producer = None;
            let mut stdin = Stdio::null();
            let mut program = "ffmpeg";
            match effective_capture {
                CaptureSource::Screencopy if dma.is_some() => {
                    program = "wf-recorder";
                    args = dmabuf_args(
                        &cfg,
                        physical_output.as_deref().unwrap(),
                        dma.unwrap(),
                        vaapi_low_power,
                    );
                    enc_name = if cfg.codec == VideoCodecType::KH265 {
                        "hevc_vaapi"
                    } else {
                        "h264_vaapi"
                    };
                }
                CaptureSource::Screencopy if nvenc.is_some() => {
                    program = "wf-recorder";
                    args = direct_nvenc_args(
                        &cfg,
                        physical_output.as_deref().unwrap(),
                        nvenc.unwrap().swap,
                    );
                }
                CaptureSource::Screencopy => {
                    let output = physical_output
                        .as_deref()
                        .expect("physical screencopy output");
                    // wf-recorder handles wl_output transforms and shm stride. NUT
                    // preserves frame dimensions/pixel format without a lossy encode.
                    let mut screencopy = screencopy_command();
                    die_with_parent(&mut screencopy);
                    let proc = screencopy
                        .args([
                            "-o",
                            output,
                            "--no-dmabuf",
                            "-D",
                            "-r",
                            &fps_arg,
                            "-c",
                            "rawvideo",
                            "-x",
                            "yuv420p",
                            "-m",
                            "nut",
                            "-f",
                            "pipe:1",
                        ])
                        .stdin(Stdio::null())
                        .stdout(Stdio::piped())
                        .stderr(Stdio::piped())
                        .kill_on_drop(true)
                        .spawn();
                    let mut proc = match proc {
                        Ok(proc) => proc,
                        Err(e) => {
                            warn!(%output, %e, "could not start wf-recorder");
                            return;
                        }
                    };
                    if let Some(stderr) = proc.stderr.take() {
                        spawn_stderr_drain(stderr, "screencopy");
                    }
                    let Some(fd) = proc.stdout.take().and_then(|s| s.into_owned_fd().ok()) else {
                        warn!(%output, "could not open screencopy frame pipe");
                        return;
                    };
                    stdin = Stdio::from(fd);
                    producer = Some(proc);
                    args.extend([
                        "-fflags".into(),
                        "+nobuffer".into(),
                        "-flags".into(),
                        "low_delay".into(),
                        "-f".into(),
                        "nut".into(),
                        "-analyzeduration".into(),
                        "0".into(),
                        "-probesize".into(),
                        "32".into(),
                        "-i".into(),
                        "pipe:0".into(),
                    ]);
                }
                CaptureSource::X11 => {
                    let display = std::env::var("DISPLAY").unwrap_or_else(|_| ":0".into());
                    args.extend(["-f".into(), "x11grab".into(), "-framerate".into(), fps_arg]);
                    args.extend_from_slice(&x11_region);
                    args.extend(["-i".into(), display]);
                }
                _ => {
                    args.extend([
                        "-re".into(),
                        "-f".into(),
                        "lavfi".into(),
                        "-i".into(),
                        format!("testsrc2=size={size_arg}:rate={fps_arg}"),
                    ]);
                }
            }
            if !direct && effective_capture == CaptureSource::Screencopy {
                // NUT timestamps may have a much finer timebase than the
                // requested rate. Do not let FFmpeg duplicate frames at 1 kHz.
                args.extend(["-r".into(), cfg.fps.to_string()]);
            }
            if !direct {
                args.extend(post_input);
            }

            info!(
                display = %display_id,
                channel = video_channel.load(Ordering::Relaxed),
                capture = ?effective_capture,
                program,
                dmabuf_requested = dma.is_some(),
                encoder = enc_name,
                width = cfg.width,
                height = cfg.height,
                fps = cfg.fps,
                bitrate_kbps = cfg.bitrate_kbps,
                "starting desktop video stream"
            );

            let mut command = if direct {
                screencopy_command()
            } else {
                Command::new(program)
            };
            die_with_parent(&mut command);
            let mut child = match command
                .args(&args)
                .stdin(stdin)
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .kill_on_drop(true)
                .spawn()
            {
                Ok(c) => c,
                Err(e) => {
                    if dma.take().is_some() || nvenc.take().is_some() {
                        warn!(%e, "direct screencopy unavailable; trying next capture path");
                        continue;
                    }
                    if backend != EncoderBackend::Software {
                        warn!(
                            display = %display_id,
                            encoder = enc_name,
                            "ffmpeg spawn failed ({e}); falling back to software encoder"
                        );
                        backend = EncoderBackend::Software;
                        continue;
                    }
                    warn!(
                        display = %display_id,
                        "ffmpeg failed to spawn ({e}); waiting for stream stop"
                    );
                    while !*stop_rx.borrow() {
                        if stop_rx.changed().await.is_err() {
                            break;
                        }
                    }
                    return;
                }
            };

            let mut stdout = child.stdout.take().unwrap();
            if let Some(stderr) = child.stderr.take() {
                spawn_stderr_drain(
                    stderr,
                    if dma.is_some() {
                        "screencopy-dmabuf"
                    } else if direct {
                        "screencopy-nvenc"
                    } else {
                        "desktop-ffmpeg"
                    },
                );
            }

            let mut splitter = VideoFrameSplitter::new(cfg.codec);
            let mut buf = vec![0u8; 64 * 1024];
            let mut frames_this_run: u64 = 0;
            let mut restart_for_keyframe = false;

            let startup = tokio::time::sleep(Duration::from_secs(5));
            tokio::pin!(startup);
            loop {
                tokio::select! {
                    _ = &mut startup, if dma.is_some() && frames_this_run == 0 => {
                        warn!(%display_id, "DMA-BUF capture timed out before first access unit");
                        break;
                    }
                    res = stop_rx.changed() => {
                        if res.is_err() || *stop_rx.borrow() {
                            info!(
                                display = %display_id,
                                channel = video_channel.load(Ordering::Relaxed),
                                "stopping desktop video stream"
                            );
                            let _ = child.kill().await;
                            break 'encoder_loop;
                        }
                    }
                    Some(()) = keyframe_rx.recv() => {
                        // Direct stream emits an IDR every <=0.5s. Restarting the
                        // capture client would take longer and interrupt every pending frame.
                        if !direct && last_kf_restart.elapsed() >= Duration::from_millis(250) {
                            last_kf_restart = Instant::now();
                            debug!(display = %display_id, "keyframe requested by HMD -> restarting desktop encoder for immediate IDR");
                            restart_for_keyframe = true;
                            break;
                        }
                    }
                    res = stdout.read(&mut buf) => {
                        match res {
                            Ok(0) => {
                                debug!(display = %display_id, encoder = enc_name, frames = frames_this_run, "ffmpeg desktop stream EOF");
                                break;
                            }
                            Ok(n) => {
                                for au in splitter.push(&buf[..n]) {
                                    let pkt = package_desktop_au(package_type, frame_index, au);
                                    let ch = video_channel.load(Ordering::Relaxed);
                                    sender.try_send_video(ch, pkt);
                                    frame_index = frame_index.wrapping_add(1);
                                    frames_this_run += 1;
                                }
                            }
                            Err(e) => {
                                debug!(display = %display_id, "ffmpeg read error: {e}");
                                break;
                            }
                        }
                    }
                }
            }

            let _ = child.kill().await;

            drop(producer);
            if restart_for_keyframe {
                continue;
            }
            if frames_this_run == 0 && dma.is_some() && vaapi_low_power {
                warn!(%display_id, "DMA-BUF low_power=1 produced 0 frames; retrying standard VA-API");
                vaapi_low_power = false;
                continue;
            }
            if dma.take().is_some() || nvenc.take().is_some() {
                warn!(%display_id, frames_this_run, "direct screencopy stopped; trying next capture path");
                continue;
            }
            if frames_this_run == 0 && backend != EncoderBackend::Software {
                warn!(
                    display = %display_id,
                    encoder = enc_name,
                    "hardware desktop encoder produced 0 frames; falling back to software encoder"
                );
                backend = EncoderBackend::Software;
                continue;
            }
            break;
        }
    });
}

/// Frame pacing of an encoded desktop stream, logged every 10 s (compare with the headset's
/// `[VIDEO_DECODE] input_interval_ms_*` statistics).
#[derive(Default)]
struct FramePacing {
    window_start: Option<Instant>,
    last: Option<Instant>,
    frames: u32,
    bytes: u64,
    interval_sum_ms: f64,
    interval_max_ms: f64,
}

impl FramePacing {
    const WINDOW: Duration = Duration::from_secs(10);

    fn frame(&mut self, bytes: usize, display_id: &str) {
        let now = Instant::now();
        let start = *self.window_start.get_or_insert(now);
        if let Some(last) = self.last {
            let ms = now.duration_since(last).as_secs_f64() * 1000.0;
            self.interval_sum_ms += ms;
            self.interval_max_ms = self.interval_max_ms.max(ms);
        }
        self.last = Some(now);
        self.frames += 1;
        self.bytes += bytes as u64;
        let elapsed = now.duration_since(start);
        if elapsed >= Self::WINDOW && self.frames > 1 {
            let secs = elapsed.as_secs_f64();
            info!(
                display = %display_id,
                fps = format!("{:.1}", f64::from(self.frames) / secs),
                interval_avg_ms = format!("{:.1}", self.interval_sum_ms / f64::from(self.frames - 1)),
                interval_max_ms = format!("{:.1}", self.interval_max_ms),
                kbps = (self.bytes as f64 * 8.0 / 1000.0 / secs) as u64,
                "desktop stream pacing"
            );
            *self = FramePacing {
                last: self.last,
                ..Default::default()
            };
        }
    }
}

/// HDR test mode (`PICO_DESKTOP_HDR_TEST=1`): desktop streams send a synthetic PQ / BT.2020
/// test chart as 10-bit HEVC instead of the screen, to check what the headset does with HDR.
pub fn hdr_test_mode() -> bool {
    std::env::var_os("PICO_DESKTOP_HDR_TEST").is_some_and(|v| v != "0")
}

/// Nits of the grey patches in the HDR test chart (top row, left to right).
pub const HDR_TEST_GREYS: [f64; 12] = [
    0.0, 0.5, 5.0, 50.0, 100.0, 203.0, 400.0, 600.0, 1000.0, 2000.0, 4000.0, 10000.0,
];

/// SMPTE ST 2084 (PQ) inverse EOTF: absolute luminance in nits -> signal in 0..=1.
pub fn pq_encode(nits: f64) -> f64 {
    const M1: f64 = 0.159_301_757_812_5;
    const M2: f64 = 78.843_75;
    const C1: f64 = 0.835_937_5;
    const C2: f64 = 18.851_562_5;
    const C3: f64 = 18.6875;
    let l = (nits / 10_000.0).clamp(0.0, 1.0).powf(M1);
    ((C1 + C2 * l) / (1.0 + C3 * l)).powf(M2)
}

/// BT.2020 non-constant-luminance Y'CbCr, 10-bit limited range, from PQ-encoded R'G'B'.
fn bt2020_ycbcr10(r: f64, g: f64, b: f64) -> (u16, u16, u16) {
    let y = 0.2627 * r + 0.6780 * g + 0.0593 * b;
    let cb = (b - y) / 1.8814;
    let cr = (r - y) / 1.4746;
    let q = |v: f64| v.round().clamp(0.0, 1023.0) as u16;
    (
        q(64.0 + 876.0 * y),
        q(512.0 + 896.0 * cb),
        q(512.0 + 896.0 * cr),
    )
}

/// Luminance (nits) of the patches in the HDR test chart's step row: one muted orange
/// (`HDR_TEST_STEP_COLOUR`), only getting brighter, in small steps from below SDR white
/// (203 nits) to 1000 nits, to find where the panel stops.
pub const HDR_TEST_STEPS: [f64; 12] = [
    80.0, 100.0, 125.0, 160.0, 203.0, 250.0, 300.0, 400.0, 500.0, 600.0, 800.0, 1000.0,
];

/// Linear BT.2020 RGB ratio of the step row's colour (scaled so its luminance is the step).
pub const HDR_TEST_STEP_COLOUR: [f64; 3] = [1.0, 0.6, 0.35];

/// 3x5 bitmap digits for the patch labels (bit 2 = left column).
const DIGITS: [[u8; 5]; 10] = [
    [7, 5, 5, 5, 7],
    [2, 6, 2, 2, 7],
    [7, 1, 7, 4, 7],
    [7, 1, 7, 1, 7],
    [5, 5, 7, 1, 1],
    [7, 4, 7, 1, 7],
    [7, 4, 7, 5, 7],
    [7, 1, 1, 1, 1],
    [7, 5, 7, 5, 7],
    [7, 5, 7, 1, 7],
];

/// Whether `(x, y)` (relative to the label's top-left corner) is on the digits of `n`, drawn
/// `scale` pixels per dot with one dot between digits.
fn label_dot(n: f64, scale: usize, x: usize, y: usize) -> bool {
    let text = if n.fract() == 0.0 {
        format!("{n}")
    } else {
        format!("{n:.1}")
    };
    let (cx, cy) = (x / scale, y / scale);
    if cy >= 5 {
        return false;
    }
    let Some(ch) = text.chars().nth(cx / 4) else {
        return false;
    };
    let col = cx % 4;
    if col == 3 {
        return false;
    }
    match ch.to_digit(10) {
        Some(d) => DIGITS[d as usize][cy] >> (2 - col) & 1 == 1,
        None => ch == '.' && cy == 4 && col == 1,
    }
}

/// One P010 (10-bit 4:2:0, little-endian, value in the top bits) frame of the HDR test chart.
/// Rows, top to bottom: grey patches (`HDR_TEST_GREYS`), colour steps (`HDR_TEST_STEPS`), a PQ
/// ramp from 0 to 10000 nits, and BT.2020 pure red / green / blue at 203 then 1000 nits. Every
/// patch of the first two rows is labelled with its nits.
pub fn hdr_test_frame_p010(w: u32, h: u32) -> Vec<u8> {
    let (w, h) = ((w & !1) as usize, (h & !1) as usize);
    let row_h = h / 4;
    let scale = (w / 12 / 24).max(1);
    // Linear BT.2020 RGB in nits for pixel (x, y).
    let rgb = |x: usize, y: usize| -> (f64, f64, f64) {
        let row = (y / row_h.max(1)).min(3);
        match row {
            0 | 1 => {
                let table: &[f64] = if row == 0 {
                    &HDR_TEST_GREYS
                } else {
                    &HDR_TEST_STEPS
                };
                let i = (x * table.len() / w).min(table.len() - 1);
                let n = table[i];
                let (px, py) = (x - i * w / table.len(), y - row * row_h);
                let (lx, ly) = (2 * scale, row_h.saturating_sub(7 * scale));
                if px >= lx && py >= ly && label_dot(n, scale, px - lx, py - ly) {
                    // Dark text on bright patches, 100-nit text on dark ones.
                    let t = if n >= 50.0 { 0.0 } else { 100.0 };
                    return (t, t, t);
                }
                if row == 1 {
                    let [r, g, b] = HDR_TEST_STEP_COLOUR;
                    let k = n / (0.2627 * r + 0.6780 * g + 0.0593 * b);
                    return (k * r, k * g, k * b);
                }
                (n, n, n)
            }
            2 => {
                // Even steps in PQ signal.
                let n = pq_decode(x as f64 / (w - 1).max(1) as f64);
                (n, n, n)
            }
            _ => {
                let i = (x * 6 / w).min(5);
                let n = if i < 3 { 203.0 } else { 1000.0 };
                match i % 3 {
                    0 => (n, 0.0, 0.0),
                    1 => (0.0, n, 0.0),
                    _ => (0.0, 0.0, n),
                }
            }
        }
    };
    let mut out = vec![0u8; w * h * 3];
    let (luma, chroma) = out.split_at_mut(w * h * 2);
    for y in 0..h {
        for x in 0..w {
            let (r, g, b) = rgb(x, y);
            let (yy, cb, cr) = bt2020_ycbcr10(pq_encode(r), pq_encode(g), pq_encode(b));
            let i = (y * w + x) * 2;
            luma[i..i + 2].copy_from_slice(&(yy << 6).to_le_bytes());
            if x % 2 == 0 && y % 2 == 0 {
                let j = ((y / 2) * (w / 2) + x / 2) * 4;
                chroma[j..j + 2].copy_from_slice(&(cb << 6).to_le_bytes());
                chroma[j + 2..j + 4].copy_from_slice(&(cr << 6).to_le_bytes());
            }
        }
    }
    out
}

/// PQ EOTF: signal in 0..=1 -> nits.
pub fn pq_decode(signal: f64) -> f64 {
    const M1: f64 = 0.159_301_757_812_5;
    const M2: f64 = 78.843_75;
    const C1: f64 = 0.835_937_5;
    const C2: f64 = 18.851_562_5;
    const C3: f64 = 18.6875;
    let e = signal.clamp(0.0, 1.0).powf(1.0 / M2);
    let l = ((e - C1).max(0.0) / (C2 - C3 * e)).powf(1.0 / M1);
    l * 10_000.0
}

/// HDR10 static metadata sent with the HDR test chart. The headset's compositor tone maps PQ
/// with a LUT spanning `max(MaxCLL, 500)` nits, so MaxCLL decides which input range is squeezed
/// into the panel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HdrMetadata {
    /// Brightest pixel of the content (CTA-861.3 MaxCLL), nits. Also the mastering display peak.
    pub max_cll: u16,
    /// Brightest frame average (MaxFALL), nits.
    pub max_fall: u16,
}

/// HDR metadata for the test chart: `PICO_DESKTOP_HDR_MAXCLL` (default 1000, 0 = send none)
/// and `PICO_DESKTOP_HDR_MAXFALL` (default min(MaxCLL, 400)).
pub fn hdr_test_metadata() -> Option<HdrMetadata> {
    let env = |k: &str| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.trim().parse::<u16>().ok())
    };
    let max_cll = env("PICO_DESKTOP_HDR_MAXCLL").unwrap_or(1000);
    (max_cll > 0).then(|| HdrMetadata {
        max_cll,
        max_fall: env("PICO_DESKTOP_HDR_MAXFALL")
            .unwrap_or(max_cll.min(400))
            .min(max_cll),
    })
}

/// GStreamer `mastering-display-info` for a BT.2020 mastering display (D65) peaking at
/// `max_nits` (0.005 nits black); NVENC turns it into the mastering display colour volume SEI.
fn bt2020_mastering_display_info(max_nits: u16) -> String {
    // Chromaticity in 0.00002 units (R, G, B, white), luminance in 0.0001 nits.
    format!(
        "35400:14600:8500:39850:6550:2300:15635:16450:{}:50",
        u32::from(max_nits) * 10_000
    )
}

/// Insert an H.265 content light level SEI (payload 144: MaxCLL, MaxFALL) in front of the first
/// slice of an Annex-B access unit. NVENC writes the mastering display SEI but not this one.
pub fn insert_hevc_cll_sei(au: Bytes, max_cll: u16, max_fall: u16) -> Bytes {
    // First VCL NAL (type < 32) after a start code.
    let mut i = 0;
    let mut slice = None;
    while i + 3 < au.len() {
        if au[i] == 0 && au[i + 1] == 0 && au[i + 2] == 1 {
            if (au[i + 3] >> 1) & 0x3f < 32 {
                slice = Some(if i > 0 && au[i - 1] == 0 { i - 1 } else { i });
                break;
            }
            i += 3;
        } else {
            i += 1;
        }
    }
    let Some(at) = slice else {
        return au;
    };
    let [c0, c1] = max_cll.to_be_bytes();
    let [f0, f1] = max_fall.to_be_bytes();
    let payload = [144u8, 4, c0, c1, f0, f1, 0x80];
    let mut sei = vec![0, 0, 0, 1, 39 << 1, 1];
    let mut zeros = 0;
    for b in payload {
        if zeros >= 2 && b <= 3 {
            sei.push(3);
            zeros = 0;
        }
        zeros = if b == 0 { zeros + 1 } else { 0 };
        sei.push(b);
    }
    let mut out = Vec::with_capacity(au.len() + sei.len());
    out.extend_from_slice(&au[..at]);
    out.extend_from_slice(&sei);
    out.extend_from_slice(&au[at..]);
    Bytes::from(out)
}

/// `gst-launch-1.0` arguments streaming the HDR test chart in `frame` (a P010 file written by
/// `hdr_test_frame_p010`) as 10-bit HEVC tagged BT.2020 / PQ in the VUI, with the mastering
/// display SEI when `meta` is set (the content light level SEI is added by
/// `insert_hevc_cll_sei`).
pub fn hdr_test_gst_args(
    frame: &str,
    w: u32,
    h: u32,
    fps: u32,
    bitrate_kbps: u32,
    meta: Option<HdrMetadata>,
) -> Vec<String> {
    // `capssetter` adds the HDR fields: the raw parser cannot produce them and a capsfilter
    // only matches what is already there.
    let mut caps = vec![
        format!("video/x-raw,framerate={}/1", fps.clamp(15, 240)),
        "!".into(),
    ];
    if let Some(m) = meta {
        caps.extend([
            "capssetter".into(),
            format!(
                "caps=video/x-raw,mastering-display-info=(string){},content-light-level=(string){}:{}",
                bt2020_mastering_display_info(m.max_cll),
                m.max_cll,
                m.max_fall
            ),
            "!".into(),
        ]);
    }
    let mut args: Vec<String> = vec![
        "-q".into(),
        "filesrc".into(),
        format!("location={frame}"),
        "!".into(),
        "rawvideoparse".into(),
        "format=p010-10le".into(),
        format!("width={}", w & !1),
        format!("height={}", h & !1),
        format!("framerate={}/1", fps.clamp(15, 240)),
        "colorimetry=bt2100-pq".into(),
        "!".into(),
        "imagefreeze".into(),
        "is-live=true".into(),
        "!".into(),
        "CAPS".into(),
        "cudaupload".into(),
        "!".into(),
        "nvautogpuh265enc".into(),
        "preset=p1".into(),
        "tune=low-latency".into(),
        nvenc_low_latency_props("nvautogpuh265enc")[0].into(),
        "rc-mode=cbr".into(),
        format!(
            "bitrate={}",
            bitrate_kbps.clamp(4_000, DESKTOP_UNLOCKED_MAX_KBPS)
        ),
        "gop-size=-1".into(),
        nvenc_low_latency_props("nvautogpuh265enc")[1].into(),
        "aud=false".into(),
        "!".into(),
        "h265parse".into(),
        "config-interval=-1".into(),
        "!".into(),
        "video/x-h265,stream-format=byte-stream,alignment=au".into(),
        "!".into(),
        "fdsink".into(),
        "fd=1".into(),
    ];
    let at = args.iter().position(|a| a == "CAPS").expect("placeholder");
    args.splice(at..=at, caps);
    args
}

/// Make a capture child die with the server: a leftover `gst-launch-1.0` keeps the ScreenCast
/// stream busy (the next one fails with "target not found").
fn die_with_parent(cmd: &mut Command) {
    // SAFETY: only an async-signal-safe syscall runs between fork and exec.
    unsafe {
        cmd.pre_exec(|| {
            if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                return Err(std::io::Error::last_os_error());
            }
            Ok(())
        });
    }
}

/// Whether a GStreamer element is installed (e.g. `cudaconvertscale`, which nvcodec only
/// registers when NVIDIA's NVRTC is loadable).
/// Whether GStreamer can actually create `name`. `gst-inspect-1.0 --exists` only reads the
/// registry: nvcodec registers `cudaconvertscale` without NVRTC, and the element then fails to
/// load in the pipeline ("link has no sink"). A full inspect loads the plugin. Cached per name.
/// `zerolatency` / `bframes` on `element`, spelled the way this GStreamer build names them:
/// some releases call them `zero-reorder-delay` / `b-frames` (Ubuntu 24.04), others keep
/// the older names (1.28 on NixOS). An unknown property makes the whole pipeline fail.
fn nvenc_low_latency_props(element: &str) -> [&'static str; 2] {
    use std::collections::HashMap;
    use std::sync::{Mutex, OnceLock};
    static CACHE: OnceLock<Mutex<HashMap<String, [&'static str; 2]>>> = OnceLock::new();
    let cache = CACHE.get_or_init(Default::default);
    if let Some(&known) = cache.lock().unwrap().get(element) {
        return known;
    }
    let inspect = std::process::Command::new("gst-inspect-1.0")
        .arg(element)
        .stderr(Stdio::null())
        .output()
        .map(|o| String::from_utf8_lossy(&o.stdout).into_owned())
        .unwrap_or_default();
    let props = pick_nvenc_low_latency_props(&inspect);
    cache.lock().unwrap().insert(element.to_string(), props);
    props
}

/// Prefer the older names whenever `gst-inspect-1.0` lists them (or lists nothing).
fn pick_nvenc_low_latency_props(inspect: &str) -> [&'static str; 2] {
    let has = |prop: &str| {
        inspect.lines().any(|l| {
            l.trim_start()
                .strip_prefix(prop)
                .is_some_and(|rest| rest.trim_start().starts_with(':'))
        })
    };
    [
        if has("zero-reorder-delay") && !has("zerolatency") {
            "zero-reorder-delay=true"
        } else {
            "zerolatency=true"
        },
        if has("b-frames") && !has("bframes") {
            "b-frames=0"
        } else {
            "bframes=0"
        },
    ]
}

pub(super) fn gst_element_available(name: &str) -> bool {
    use std::collections::HashMap;
    use std::sync::{Mutex, OnceLock};
    static CACHE: OnceLock<Mutex<HashMap<String, bool>>> = OnceLock::new();
    let cache = CACHE.get_or_init(Default::default);
    if let Some(&known) = cache.lock().unwrap().get(name) {
        return known;
    }
    let ok = std::process::Command::new("gst-inspect-1.0")
        .arg(name)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false);
    if !ok {
        debug!(element = name, "GStreamer element unavailable");
    }
    cache.lock().unwrap().insert(name.to_string(), ok);
    ok
}

/// The NVENC element for desktop streams and how its output is finished.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NvencEncoder {
    pub element: &'static str,
    /// Parser that re-inserts VPS/SPS/PPS before every keyframe (`nvautogpu*enc` has no
    /// `repeat-sequence-header`); `None` for the older elements, which repeat headers themselves.
    pub parser: Option<&'static str>,
    pub out_caps: &'static str,
}

/// Pick the NVENC encoder for `codec`. Prefers `nvautogpuh26xenc`: it takes GL memory without
/// stalling, while `nvh26xenc` held the GL frames long enough to starve the compositor of
/// buffers (a 240 Hz desktop arrived at ~48 uneven fps; see `examples/capture_probe.rs`).
pub fn nvenc_encoder(codec: VideoCodecType) -> Option<NvencEncoder> {
    let (auto, legacy, parser, out_caps) = match codec {
        VideoCodecType::KH265 => (
            "nvautogpuh265enc",
            "nvh265enc",
            "h265parse",
            "video/x-h265,stream-format=byte-stream,alignment=au",
        ),
        VideoCodecType::KH264 => (
            "nvautogpuh264enc",
            "nvh264enc",
            "h264parse",
            "video/x-h264,stream-format=byte-stream,alignment=au",
        ),
        _ => return None,
    };
    if gst_element_available(auto) && gst_element_available(parser) {
        Some(NvencEncoder {
            element: auto,
            parser: Some(parser),
            out_caps,
        })
    } else if gst_element_available(legacy) {
        Some(NvencEncoder {
            element: legacy,
            parser: None,
            out_caps,
        })
    } else {
        None
    }
}

/// How frames reach NVENC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvencInput {
    /// Compositor DMA-BUF imported as GL textures, converted and scaled on the GPU.
    ZeroCopy,
    /// System-memory frames uploaded to CUDA and scaled there (needs NVRTC).
    CudaScale,
    /// System-memory frames scaled on the CPU, then uploaded to CUDA.
    CpuScale,
}

impl NvencInput {
    pub fn describe(self) -> &'static str {
        match self {
            NvencInput::ZeroCopy => "DMA-BUF -> GL -> NVENC (zero-copy)",
            NvencInput::CudaScale => "system memory -> CUDA scale -> NVENC",
            NvencInput::CpuScale => "system memory -> CPU scale -> CUDA -> NVENC",
        }
    }
}

/// Everything that shapes the `gst-launch-1.0` NVENC desktop pipeline.
#[derive(Debug, Clone)]
pub struct NvencPipeline {
    pub node_id: u32,
    /// The ScreenCast portal's PipeWire remote is passed as fd 3.
    pub portal_fd: bool,
    pub input: NvencInput,
    pub crop: Option<PipeWireCrop>,
    /// Encoded size (exactly what the headset was told).
    pub width: u32,
    pub height: u32,
    /// Most frames per second to take from the compositor (the rate the headset asked for).
    pub max_fps: u32,
    pub bitrate_kbps: u32,
    pub encoder: NvencEncoder,
}

/// `gst-launch-1.0` arguments for an NVENC desktop stream writing Annex-B access units to stdout.
pub fn nvenc_gst_args(p: &NvencPipeline) -> Vec<String> {
    let mut a: Vec<String> = vec!["-q".into(), "pipewiresrc".into()];
    if p.portal_fd {
        a.push("fd=3".into());
    }
    a.extend([
        format!("path={}", p.node_id),
        // Never let WirePlumber link a different source (e.g. a USB capture card / webcam) when
        // the target node is gone: a stale portal node id must fail, not stream the wrong video.
        "stream-properties=props,node.dont-fallback=(boolean)true,node.dont-reconnect=(boolean)true"
            .into(),
        "do-timestamp=true".into(),
        // No `keepalive-time`: to resend the last frame pipewiresrc holds the compositor's buffer
        // until the next one. A static desktop simply sends no new frames.
        "max-buffers=4".into(),
    ]);
    let fps = p.max_fps.clamp(15, 240);
    let size =
        |feature: &str| format!("video/x-raw{feature},width={},height={}", p.width, p.height);
    let mut tail: Vec<String> = Vec::new();
    match p.input {
        NvencInput::ZeroCopy => {
            // The compositor paces frames at `max-framerate` (as Sunshine negotiates), evenly
            // instead of every vblank of a high-refresh desktop.
            a.extend([
                "!".into(),
                format!("video/x-raw(memory:DMABuf),max-framerate={fps}/1"),
            ]);
            tail.extend([
                "glupload".into(),
                "!".into(),
                "glcolorconvert".into(),
                "!".into(),
                "glcolorscale".into(),
                "!".into(),
                // NV12 (NVENC's native input, 3/8 of BGRA) is rendered into the pipeline's own
                // texture, so the compositor's buffer is released right here.
                "glcolorconvert".into(),
                "!".into(),
                format!("{},format=NV12", size("(memory:GLMemory)")),
            ]);
        }
        NvencInput::CudaScale | NvencInput::CpuScale => {
            if let Some(c) = p.crop.filter(|c| !c.is_empty()) {
                tail.extend([
                    "videocrop".into(),
                    format!("left={}", c.left),
                    format!("top={}", c.top),
                    format!("right={}", c.right),
                    format!("bottom={}", c.bottom),
                    "!".into(),
                ]);
            }
            if p.input == NvencInput::CudaScale {
                tail.extend([
                    "cudaupload".into(),
                    "!".into(),
                    "cudaconvertscale".into(),
                    "!".into(),
                    size("(memory:CUDAMemory)"),
                ]);
            } else {
                tail.extend([
                    "videoscale".into(),
                    "!".into(),
                    size(""),
                    "!".into(),
                    "cudaupload".into(),
                ]);
            }
        }
    }
    a.extend([
        "!".into(),
        "queue".into(),
        "max-size-buffers=2".into(),
        "leaky=downstream".into(),
        "!".into(),
    ]);
    a.extend(tail);
    a.extend([
        "!".into(),
        p.encoder.element.into(),
        "preset=p1".into(),
        "tune=low-latency".into(),
        nvenc_low_latency_props(p.encoder.element)[0].into(),
        "rc-mode=cbr".into(),
        format!(
            "bitrate={}",
            p.bitrate_kbps.clamp(4_000, DESKTOP_UNLOCKED_MAX_KBPS)
        ),
        // Keyframes only when the stream starts or the headset asks for one (as Moonlight /
        // Sunshine do): a 4K keyframe is ~10x a normal frame and a GOP of one second made the
        // picture stutter every second. The TCP link does not lose frames by itself.
        "gop-size=-1".into(),
        nvenc_low_latency_props(p.encoder.element)[1].into(),
        "aud=false".into(),
    ]);
    match p.encoder.parser {
        Some(parser) => a.extend(["!".into(), parser.into(), "config-interval=-1".into()]),
        None => a.push("repeat-sequence-header=true".into()),
    }
    a.extend([
        "!".into(),
        p.encoder.out_caps.into(),
        "!".into(),
        "fdsink".into(),
        "fd=1".into(),
    ]);
    a
}

#[derive(Default)]
struct GdpFrames {
    pending: BytesMut,
}

impl GdpFrames {
    fn push(&mut self, data: &[u8]) -> std::io::Result<Vec<Bytes>> {
        const HEADER_LEN: usize = 62;
        const BUFFER_TYPE: u16 = 1;
        const MAX_PAYLOAD: usize = 64 * 1024 * 1024;

        self.pending.extend_from_slice(data);
        let mut frames = Vec::new();
        while self.pending.len() >= HEADER_LEN {
            let kind = u16::from_be_bytes(self.pending[4..6].try_into().unwrap());
            let size = u32::from_be_bytes(self.pending[6..10].try_into().unwrap()) as usize;
            if self.pending[..2] != [1, 0] || size > MAX_PAYLOAD {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "invalid GStreamer Data Protocol header",
                ));
            }
            if self.pending.len() < HEADER_LEN + size {
                break;
            }
            self.pending.advance(HEADER_LEN);
            if kind == BUFFER_TYPE && size != 0 {
                frames.push(self.pending.split_to(size).freeze());
            } else {
                self.pending.advance(size);
            }
        }
        Ok(frames)
    }
}

#[derive(Clone, Copy)]
enum GpuEncoder {
    Nvenc(NvencEncoder),
    Vaapi(vaapi::Encoder),
}

impl GpuEncoder {
    fn element(self) -> &'static str {
        match self {
            Self::Nvenc(enc) => enc.element,
            Self::Vaapi(enc) => enc.element,
        }
    }
}

// VA sets sync=false on fdsink, so its suffix is longer than NVENC's.
pub(super) fn frame_gpu_output(args: &mut Vec<String>) {
    let sink = args
        .iter()
        .rposition(|arg| arg == "fdsink")
        .expect("GPU pipeline lacks fdsink");
    args.splice(
        sink..sink,
        ["gdppay", "crc-header=false", "!"].map(String::from),
    );
}

/// Low-latency Wayland ScreenCast PipeWire capture & encode pipeline.
/// - On NVIDIA GPUs with GStreamer `nvcodec`, one `gst-launch-1.0` process encodes with NVENC.
///   Preferred: the compositor's DMA-BUF frames are imported as GL textures (`glupload`), converted
///   and scaled on the GPU and handed to NVENC as GL memory, so pixels never leave video memory.
///   If that produces no frames (no DMA-BUF from the compositor, no EGL import), it falls back to
///   system-memory frames uploaded with `cudaupload` (scaled by `cudaconvertscale` when NVRTC is
///   available, else `videoscale`).
///   Either way the encoded size is exactly the size announced to the headset.
/// - `PICO_VAAPI_PIPEWIRE=1` opts 8-bit AVC/HEVC on VA-API into DMA-BUF → VA processing
///   and encoding, retrying system-memory input when needed. `PICO_GNOME_120_TO_90=1`
///   additionally requests 120 Hz input for 90 fps streams on GNOME Wayland 120 Hz monitors.
/// - Otherwise falls back to kernel-piped `gst-launch-1.0 -> ffmpeg`.
///
/// Opens a fresh exclusive `OpenPipeWireRemote` FD per launch so multi-display and IDR restarts
/// never share or corrupt a PipeWire Unix socket.
#[allow(clippy::too_many_arguments)]
async fn run_gstreamer_pipewire_capture(
    display_id: String,
    vdisp_mgr: VirtualDisplayManager,
    video_channel: Arc<AtomicU8>,
    package_type: VideoPacketFormat,
    cfg: VideoEncoderConfig,
    sender: PeerSender,
    mut keyframe_rx: mpsc::Receiver<()>,
    mut stop_rx: watch::Receiver<bool>,
) {
    let mut backend = effective_backend(cfg.backend);
    let mut frame_index: u32 = 1;
    let mut last_kf_restart = Instant::now() - Duration::from_secs(5);
    let mut skip_portal_fd = false;
    let mut portal_reopens: u32 = 0;
    let mut reconnect = Reconnect::new();
    let mut import_dmabuf = false;
    let mut direct_gst_encoder = match backend {
        EncoderBackend::Nvenc => nvenc_encoder(cfg.codec).map(GpuEncoder::Nvenc),
        EncoderBackend::Vaapi => vaapi::Encoder::detect(&cfg).map(GpuEncoder::Vaapi),
        _ => None,
    };
    let mut va_control_enabled = true;
    // Disable DMA-BUF for this stream if GPU import yields no frames.
    let mut gpu_zero_copy = direct_gst_encoder.is_some();
    let mut framed_output = match direct_gst_encoder {
        Some(GpuEncoder::Nvenc(enc)) => enc.parser.is_some(),
        Some(GpuEncoder::Vaapi(_)) => true,
        None => false,
    } && gst_element_available("gdppay");
    let cuda_scale = matches!(direct_gst_encoder, Some(GpuEncoder::Nvenc(_)))
        && gst_element_available("cudaconvertscale");
    // The headset was told this size; the encoder always outputs exactly it.
    let (out_w, out_h) = (cfg.width.max(2) & !1, cfg.height.max(2) & !1);
    let mut hdr_test_frame: Option<std::path::PathBuf> = None;

    'pipeline_loop: while !*stop_rx.borrow() {
        let pw = match vdisp_mgr.open_pipewire_source(&display_id).await {
            Some(src) => src,
            None => match std::env::var("PICO_PW_NODE")
                .ok()
                .and_then(|s| s.parse::<u32>().ok())
            {
                Some(node_id) => PipeWireSource {
                    node_id,
                    pw_fd: None,
                    crop: None,
                    capture_size: None,
                },
                None => {
                    warn!(display = %display_id, "PipeWire source unavailable on pipeline launch");
                    break;
                }
            },
        };

        let use_fd = pw.pw_fd.is_some() && !skip_portal_fd;
        let path_arg = format!("path={}", pw.node_id);
        // Never let WirePlumber link a different source (e.g. a USB capture card / webcam) when
        // the target node is gone: a stale portal node id must fail, not stream the wrong video.
        let no_fallback_arg =
            "stream-properties=props,node.dont-fallback=(boolean)true,node.dont-reconnect=(boolean)true"
                .to_string();

        // ---- FAST PATH: Single-process GStreamer PipeWire -> GPU conversion and encoding ----
        if let Some(encoder) = direct_gst_encoder {
            let va = matches!(encoder, GpuEncoder::Vaapi(_));
            let controlled = !va || va_control_enabled;
            // videocrop works on system memory only, so cropped streams skip DMA-BUF.
            let crop = pw.crop.filter(|c| !c.is_empty());
            let zero_copy = gpu_zero_copy && crop.is_none();
            let split_120_90 = va
                && controlled
                && zero_copy
                && cfg.fps == 90
                && vaapi::request_120_to_90()
                && !vdisp_mgr.is_virtual(&display_id).await;
            let input = if zero_copy {
                NvencInput::ZeroCopy
            } else if cuda_scale {
                NvencInput::CudaScale
            } else {
                NvencInput::CpuScale
            };
            let hdr_test = hdr_test_mode() && cfg.codec == VideoCodecType::KH265;
            if hdr_test && hdr_test_frame.is_none() {
                let path =
                    std::env::temp_dir().join(format!("pico-hdr-test-{}.p010", std::process::id()));
                let frame = hdr_test_frame_p010(out_w, out_h);
                match std::fs::write(&path, frame) {
                    Ok(()) => hdr_test_frame = Some(path),
                    Err(e) => warn!("HDR test chart not written: {e}"),
                }
            }
            let hdr_meta = if hdr_test && hdr_test_frame.is_some() {
                hdr_test_metadata()
            } else {
                None
            };
            let mut gst_args = if let (true, Some(frame)) = (hdr_test, hdr_test_frame.as_ref()) {
                warn!(display = %display_id, metadata = ?hdr_meta, "HDR test mode: streaming a PQ / BT.2020 test chart instead of the desktop");
                hdr_test_gst_args(
                    &frame.to_string_lossy(),
                    out_w,
                    out_h,
                    cfg.fps,
                    cfg.bitrate_kbps,
                    hdr_meta,
                )
            } else {
                match encoder {
                    GpuEncoder::Nvenc(encoder) => nvenc_gst_args(&NvencPipeline {
                        node_id: pw.node_id,
                        portal_fd: use_fd,
                        input,
                        crop,
                        width: out_w,
                        height: out_h,
                        max_fps: cfg.fps,
                        bitrate_kbps: cfg.bitrate_kbps,
                        encoder,
                    }),
                    GpuEncoder::Vaapi(encoder) => vaapi::Pipeline {
                        node_id: pw.node_id,
                        portal_fd: use_fd,
                        zero_copy,
                        crop,
                        width: out_w,
                        height: out_h,
                        max_fps: cfg.fps,
                        split_120_90,
                        bitrate_kbps: cfg.bitrate_kbps,
                        encoder,
                    }
                    .args(),
                }
            };
            if framed_output {
                // The parser already emits whole access units. Preserve the
                // boundaries across stdout so we can send each AU immediately.
                frame_gpu_output(&mut gst_args);
            }
            let bitrate_kbps = cfg.bitrate_kbps.clamp(4_000, DESKTOP_UNLOCKED_MAX_KBPS);

            // Our helper takes keyframe requests on stdin. VA can retry without it.
            let mut gst_cmd = if controlled {
                let mut cmd = crate::desktop::gst_pipeline::command(&gst_args);
                cmd.stdin(Stdio::piped());
                cmd
            } else {
                let mut cmd = Command::new("gst-launch-1.0");
                cmd.args(&gst_args);
                cmd
            };
            gst_cmd
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .kill_on_drop(true);
            die_with_parent(&mut gst_cmd);
            if use_fd && let Some(ref owned_fd) = pw.pw_fd {
                let raw_fd = owned_fd.as_raw_fd();
                unsafe {
                    gst_cmd.pre_exec(move || {
                        if libc::dup2(raw_fd, 3) < 0 {
                            return Err(std::io::Error::last_os_error());
                        }
                        Ok(())
                    });
                }
            }

            info!(
                display = %display_id,
                channel = video_channel.load(Ordering::Relaxed),
                pw_node = pw.node_id,
                use_portal_fd = use_fd,
                encoder = encoder.element(),
                capture_size = ?pw.capture_size,
                encoded_size = %format!("{out_w}x{out_h}"),
                path = match encoder {
                    GpuEncoder::Nvenc(_) => input.describe(),
                    GpuEncoder::Vaapi(_) if zero_copy => "DMA-BUF -> VA postprocess -> VA-API",
                    GpuEncoder::Vaapi(_) => "system memory -> VA postprocess -> VA-API",
                },
                controlled,
                split_120_90,
                framed_output,
                max_fps = cfg.fps,
                bitrate_kbps,
                "starting GPU desktop stream"
            );

            let mut gst_child = match gst_cmd.spawn() {
                Ok(c) => c,
                Err(e) if va && controlled => {
                    warn!(display = %display_id, "VA control helper unavailable ({e}); retrying with gst-launch");
                    va_control_enabled = false;
                    continue;
                }
                Err(e) => {
                    warn!(display = %display_id, "GPU pipeline spawn failed ({e}); falling back to FFmpeg");
                    direct_gst_encoder = None;
                    continue;
                }
            };
            drop(pw.pw_fd);

            let mut stdout = gst_child.stdout.take().unwrap();
            let mut control = gst_child.stdin.take();
            let mut recovery =
                va.then(|| va_control::Recovery::new(controlled, sender.subscribe_resync()));
            if let Some(stderr) = gst_child.stderr.take() {
                spawn_stderr_drain(
                    stderr,
                    if va {
                        "pipewire-vaapi-gst"
                    } else {
                        "pipewire-nvenc-gst"
                    },
                );
            }

            let mut splitter = VideoFrameSplitter::new(cfg.codec);
            let mut gdp = GdpFrames::default();
            let mut buf = vec![0u8; 64 * 1024];
            let mut frames_this_run: u64 = 0;
            let mut restart_for_keyframe = false;
            let mut pacing = FramePacing::default();
            let startup = tokio::time::sleep(Duration::from_secs(8));
            tokio::pin!(startup);

            'gpu: loop {
                let due = recovery.as_ref().and_then(va_control::Recovery::due);
                tokio::select! {
                    _ = &mut startup, if va && frames_this_run == 0 => {
                        warn!(display = %display_id, "VA pipeline timed out before first frame");
                        break;
                    }
                    res = stop_rx.changed() => {
                        if res.is_err() || *stop_rx.borrow() {
                            info!(
                                display = %display_id,
                                channel = video_channel.load(Ordering::Relaxed),
                                frames = frames_this_run,
                                "stopping GPU PipeWire desktop video stream"
                            );
                            let _ = gst_child.kill().await;
                            break 'pipeline_loop;
                        }
                    }
                    Some(()) = keyframe_rx.recv() => {
                        // A newly started encoder already begins with a keyframe. Initial
                        // channel negotiation can arrive while the portal is still starting.
                        if frames_this_run == 0 {
                            continue;
                        }
                        if let Some(state) = &mut recovery && controlled {
                            state.request(Instant::now());
                        } else if last_kf_restart.elapsed() >= Duration::from_millis(250) {
                            last_kf_restart = Instant::now();
                            let asked = match control.as_mut() {
                                Some(c) => c.write_all(b"k").await.is_ok(),
                                None => false,
                            };
                            if asked {
                                info!(display = %display_id, "keyframe requested -> forcing an IDR");
                            } else {
                                warn!(display = %display_id, "keyframe requested; encoder control closed -> restarting GPU PipeWire encoder");
                                restart_for_keyframe = true;
                                break;
                            }
                        }
                    }
                    _ = async {
                        if let Some(at) = due {
                            tokio::time::sleep_until(at.into()).await;
                        }
                    }, if due.is_some() => {
                        let stdin = control.as_mut().expect("controlled VA pipeline has a command pipe");
                        if let Err(e) = stdin.write_all(b"k").await {
                            warn!(display = %display_id, "VA control pipe failed ({e}); retrying with gst-launch");
                            va_control_enabled = false;
                            restart_for_keyframe = true;
                            break;
                        }
                        recovery.as_mut().expect("scheduled VA request").sent(Instant::now());
                    }
                    res = stdout.read(&mut buf) => {
                        match res {
                            Ok(0) => {
                                warn!(display = %display_id, encoder = encoder.element(), frames = frames_this_run, use_portal_fd = use_fd, "GPU PipeWire stream EOF");
                                break;
                            }
                            Ok(n) => {
                                let frames = if framed_output {
                                    match gdp.push(&buf[..n]) {
                                        Ok(frames) => frames,
                                        Err(e) => {
                                            warn!(display = %display_id, "GPU PipeWire frame reader: {e}");
                                            break;
                                        }
                                    }
                                } else {
                                    splitter.push(&buf[..n])
                                };
                                for au in frames {
                                    let au = strip_leading_aud(cfg.codec, au);
                                    let au = match hdr_meta {
                                        Some(m) => insert_hevc_cll_sei(au, m.max_cll, m.max_fall),
                                        None => au,
                                    };
                                    let ch = video_channel.load(Ordering::Relaxed);
                                    let mut send = |au| {
                                        let pkt = package_desktop_au(package_type, frame_index, au);
                                        let bytes = pkt.len();
                                        let queued = sender.try_send_video(ch, pkt);
                                        if frames_this_run == 0 {
                                            info!(display = %display_id, channel = ch, bytes, queued, "first GPU PipeWire desktop video frame");
                                        }
                                        frame_index = frame_index.wrapping_add(1);
                                        frames_this_run += 1;
                                        pacing.frame(bytes, &display_id);
                                        queued
                                    };
                                    let Some(state) = &mut recovery else {
                                        send(au);
                                        continue;
                                    };
                                    let (_, outcome) = state.deliver(cfg.codec, &au, Instant::now(), || send(au.clone()));
                                    match outcome {
                                        va_control::Outcome::Recovered(elapsed) => {
                                            info!(display = %display_id, channel = ch, idr_ms = elapsed.as_millis() as u64, "VA recovery IDR enqueued without restart");
                                        }
                                        va_control::Outcome::Timeout => {
                                            warn!(display = %display_id, "VA ForceKeyUnit timed out while receiving frames; retrying with gst-launch");
                                            va_control_enabled = false;
                                            restart_for_keyframe = true;
                                            break 'gpu;
                                        }
                                        va_control::Outcome::Restart => {
                                            warn!(display = %display_id, "VA stream lost references; restarting for IDR");
                                            restart_for_keyframe = true;
                                            break 'gpu;
                                        }
                                        va_control::Outcome::Continue => {}
                                    }
                                }
                            }
                            Err(e) => {
                                warn!(display = %display_id, "GPU PipeWire read error: {e}");
                                break;
                            }
                        }
                    }
                }
            }

            let _ = gst_child.kill().await;
            if frames_this_run > 0 {
                portal_reopens = 0;
            }
            if restart_for_keyframe {
                continue;
            }
            if frames_this_run == 0 {
                if framed_output {
                    warn!(display = %display_id, "framed GPU PipeWire stream produced 0 frames; retrying Annex-B output");
                    framed_output = false;
                    continue;
                }
                if zero_copy {
                    warn!(display = %display_id, encoder = encoder.element(), "GPU DMA-BUF capture produced 0 frames; retrying with system-memory frames");
                    gpu_zero_copy = false;
                    continue;
                }
                // Only physical monitors share the re-openable session; re-opening it for a
                // virtual display would end the physical streams instead.
                if use_fd && portal_reopens == 0 && !vdisp_mgr.is_virtual(&display_id).await {
                    portal_reopens += 1;
                    warn!(display = %display_id, "GPU PipeWire with portal fd=3 produced 0 frames; re-opening ScreenCast session");
                    vdisp_mgr.reopen_physical().await;
                    continue;
                }
                if use_fd {
                    warn!(display = %display_id, "GPU PipeWire with portal fd=3 produced 0 frames; retrying direct PipeWire socket");
                    skip_portal_fd = true;
                    continue;
                }
                warn!(display = %display_id, encoder = encoder.element(), "direct GStreamer GPU encoder produced 0 frames; falling back to PipeWire -> FFmpeg");
                direct_gst_encoder = None;
                skip_portal_fd = false;
                continue;
            }
            if reconnect.should_retry(&stop_rx, &display_id).await {
                continue;
            }
            break;
        }

        // ---- FALLBACK PATH: PipeWire (GStreamer) -> FFmpeg (VA-API / Software / AV1) ----
        // Exactly the size the headset was told (see `align_stream_size`).
        let enc_w = cfg.width.max(320) & !1;
        let enc_h = cfg.height.max(240) & !1;
        let size_arg = format!("{enc_w}x{enc_h}");
        let fps_arg = cfg.fps.to_string();
        let gst_caps = format!("video/x-raw,format=NV12,width={enc_w},height={enc_h}");

        let mut gst_args: Vec<String> = vec!["-q".into(), "pipewiresrc".into()];
        if use_fd {
            gst_args.push("fd=3".into());
        }
        gst_args.extend([
            path_arg,
            no_fallback_arg,
            "do-timestamp=true".into(),
            "keepalive-time=16".into(),
            "max-buffers=2".into(),
            "!".into(),
            "queue".into(),
            "max-size-buffers=2".into(),
            "leaky=downstream".into(),
        ]);
        if import_dmabuf {
            // Some compositors advertise only DMA-BUF. Import their native
            // buffers with GL before the system-memory crop/convert pipeline.
            gst_args.extend(
                [
                    "!",
                    "glupload",
                    "!",
                    "glcolorconvert",
                    "!",
                    "video/x-raw(memory:GLMemory),format=RGBA",
                    "!",
                    "gldownload",
                    "!",
                    "video/x-raw,format=RGBA",
                ]
                .map(String::from),
            );
        }
        if let Some(crop) = pw.crop.filter(|c| !c.is_empty()) {
            gst_args.extend([
                "!".into(),
                "videocrop".into(),
                format!("left={}", crop.left),
                format!("top={}", crop.top),
                format!("right={}", crop.right),
                format!("bottom={}", crop.bottom),
            ]);
        }
        gst_args.extend([
            "!".into(),
            "videoconvert".into(),
            "n-threads=4".into(),
            "!".into(),
            "videoscale".into(),
            "n-threads=4".into(),
            "add-borders=false".into(),
            "!".into(),
            gst_caps,
            "!".into(),
            "fdsink".into(),
            "fd=1".into(),
        ]);

        let mut gst_cmd = Command::new("gst-launch-1.0");
        gst_cmd
            .args(&gst_args)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .kill_on_drop(true);
        die_with_parent(&mut gst_cmd);
        if use_fd && let Some(ref owned_fd) = pw.pw_fd {
            let raw_fd = owned_fd.as_raw_fd();
            // SAFETY: `dup2` is async-signal-safe and clears `FD_CLOEXEC` on fd 3 for the child.
            unsafe {
                gst_cmd.pre_exec(move || {
                    if libc::dup2(raw_fd, 3) < 0 {
                        return Err(std::io::Error::last_os_error());
                    }
                    Ok(())
                });
            }
        }

        let mut gst_child = match gst_cmd.spawn() {
            Ok(c) => c,
            Err(e) => {
                warn!(display = %display_id, "gst-launch-1.0 unavailable ({e})");
                while !*stop_rx.borrow() {
                    if stop_rx.changed().await.is_err() {
                        break;
                    }
                }
                return;
            }
        };
        // Drop parent's copy of the exclusive PipeWire remote fd now that the child inherited fd 3.
        drop(pw.pw_fd);

        if let Some(stderr) = gst_child.stderr.take() {
            spawn_stderr_drain(stderr, "pipewire-gst");
        }
        let gst_stdout_std: Stdio =
            match gst_child.stdout.take().and_then(|s| s.into_owned_fd().ok()) {
                Some(fd) => Stdio::from(fd),
                None => {
                    let _ = gst_child.kill().await;
                    warn!(display = %display_id, "failed to convert gst-launch stdout to raw fd");
                    return;
                }
            };

        let mut ff_cfg = cfg.clone();
        ff_cfg.width = enc_w;
        ff_cfg.height = enc_h;
        let (enc_name, pre_input, post_input) = build_ffmpeg_encoder_args(&ff_cfg, backend, None);
        let mut ff_args: Vec<String> = vec![
            "-hide_banner".into(),
            "-loglevel".into(),
            "error".into(),
            "-fflags".into(),
            "nobuffer".into(),
            "-flags".into(),
            "low_delay".into(),
            "-probesize".into(),
            "32".into(),
            "-analyzeduration".into(),
            "0".into(),
        ];
        ff_args.extend(pre_input);
        ff_args.extend([
            "-f".into(),
            "rawvideo".into(),
            "-pix_fmt".into(),
            "nv12".into(),
            "-s".into(),
            size_arg,
            "-framerate".into(),
            fps_arg,
            "-i".into(),
            "pipe:0".into(),
        ]);
        ff_args.extend(post_input);

        info!(
            display = %display_id,
            channel = video_channel.load(Ordering::Relaxed),
            pw_node = pw.node_id,
            use_portal_fd = use_fd,
            encoder = enc_name,
            width = enc_w,
            height = enc_h,
            fps = cfg.fps,
            bitrate_kbps = cfg.bitrate_kbps,
            "starting PipeWire -> FFmpeg desktop video stream"
        );

        let mut ff_cmd = Command::new("ffmpeg");
        ff_cmd
            .args(&ff_args)
            .stdin(gst_stdout_std)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .kill_on_drop(true);
        die_with_parent(&mut ff_cmd);
        let mut ff_child = match ff_cmd.spawn() {
            Ok(c) => c,
            Err(e) => {
                let _ = gst_child.kill().await;
                if backend != EncoderBackend::Software {
                    warn!(display = %display_id, encoder = enc_name, "ffmpeg spawn failed ({e}); falling back to software");
                    backend = EncoderBackend::Software;
                    continue;
                }
                warn!(display = %display_id, "ffmpeg unavailable ({e})");
                return;
            }
        };

        let mut stdout = ff_child.stdout.take().unwrap();
        if let Some(stderr) = ff_child.stderr.take() {
            spawn_stderr_drain(stderr, "desktop-pw-ffmpeg");
        }

        let mut splitter = VideoFrameSplitter::new(cfg.codec);
        let mut buf = vec![0u8; 64 * 1024];
        let mut frames_this_run: u64 = 0;
        let mut restart_for_keyframe = false;

        loop {
            tokio::select! {
                res = stop_rx.changed() => {
                    if res.is_err() || *stop_rx.borrow() {
                        info!(
                            display = %display_id,
                            channel = video_channel.load(Ordering::Relaxed),
                            frames = frames_this_run,
                            "stopping PipeWire desktop video stream"
                        );
                        let _ = ff_child.kill().await;
                        let _ = gst_child.kill().await;
                        break 'pipeline_loop;
                    }
                }
                Some(()) = keyframe_rx.recv() => {
                    if frames_this_run != 0 && last_kf_restart.elapsed() >= Duration::from_millis(250) {
                        last_kf_restart = Instant::now();
                        debug!(display = %display_id, "keyframe requested -> restarting PipeWire encoder for immediate IDR");
                        restart_for_keyframe = true;
                        break;
                    }
                }
                res = stdout.read(&mut buf) => {
                    match res {
                        Ok(0) => {
                            warn!(display = %display_id, encoder = enc_name, frames = frames_this_run, use_portal_fd = use_fd, "PipeWire desktop ffmpeg EOF");
                            break;
                        }
                        Ok(n) => {
                            for au in splitter.push(&buf[..n]) {
                                let pkt = package_desktop_au(package_type, frame_index, au);
                                let ch = video_channel.load(Ordering::Relaxed);
                                if frames_this_run == 0 {
                                    info!(
                                        display = %display_id,
                                        channel = ch,
                                        bytes = pkt.len(),
                                        "first PipeWire desktop video frame transmitted to HMD"
                                    );
                                }
                                sender.try_send_video(ch, pkt);
                                frame_index = frame_index.wrapping_add(1);
                                frames_this_run += 1;
                            }
                        }
                        Err(e) => {
                            warn!(display = %display_id, "PipeWire desktop ffmpeg read error: {e}");
                            break;
                        }
                    }
                }
            }
        }

        let _ = ff_child.kill().await;
        let _ = gst_child.kill().await;
        if frames_this_run > 0 {
            portal_reopens = 0;
        }

        if restart_for_keyframe {
            continue;
        }
        if frames_this_run == 0
            && !import_dmabuf
            && !*stop_rx.borrow()
            && ["glupload", "glcolorconvert", "gldownload"]
                .into_iter()
                .all(gst_element_available)
        {
            warn!(display = %display_id, "PipeWire capture produced 0 frames; retrying with GL DMA-BUF import");
            import_dmabuf = true;
            continue;
        }
        if frames_this_run == 0
            && use_fd
            && portal_reopens == 0
            && !vdisp_mgr.is_virtual(&display_id).await
        {
            portal_reopens += 1;
            warn!(display = %display_id, "PipeWire capture with portal fd=3 produced 0 frames; re-opening ScreenCast session");
            vdisp_mgr.reopen_physical().await;
            continue;
        }
        if frames_this_run == 0 && use_fd {
            warn!(
                display = %display_id,
                "PipeWire capture with portal fd=3 produced 0 frames; retrying direct PipeWire socket"
            );
            skip_portal_fd = true;
            continue;
        }
        if frames_this_run == 0 && backend != EncoderBackend::Software {
            warn!(
                display = %display_id,
                encoder = enc_name,
                "PipeWire hardware encoder produced 0 frames; falling back to software encoder"
            );
            backend = EncoderBackend::Software;
            continue;
        }
        if frames_this_run > 0 && reconnect.should_retry(&stop_rx, &display_id).await {
            continue;
        }
        break;
    }
}

/// A stream that was delivering frames and then ended (EOF or a read error) without being
/// stopped: its PipeWire node went away, e.g. the physical-monitor ScreenCast session was
/// re-opened for another display or KWin restarted the stream. Open the source again (it
/// resolves the current node) instead of leaving the headset on a frozen picture, at most a
/// few times a minute.
struct Reconnect {
    recent: std::collections::VecDeque<Instant>,
}

impl Reconnect {
    const WINDOW: Duration = Duration::from_secs(60);
    const MAX_PER_WINDOW: usize = 5;

    fn new() -> Self {
        Self {
            recent: std::collections::VecDeque::new(),
        }
    }

    async fn should_retry(&mut self, stop_rx: &watch::Receiver<bool>, display_id: &str) -> bool {
        if *stop_rx.borrow() {
            return false;
        }
        let now = Instant::now();
        while self
            .recent
            .front()
            .is_some_and(|t| now.duration_since(*t) > Self::WINDOW)
        {
            self.recent.pop_front();
        }
        if self.recent.len() >= Self::MAX_PER_WINDOW {
            warn!(display = %display_id, "PipeWire desktop stream keeps ending; giving up");
            return false;
        }
        self.recent.push_back(now);
        warn!(display = %display_id, "PipeWire desktop stream ended; reconnecting");
        tokio::time::sleep(Duration::from_millis(300)).await;
        !*stop_rx.borrow()
    }
}

#[cfg(test)]
mod direct_screencopy_tests {
    use super::*;

    #[test]
    fn nvenc_property_names_follow_the_gstreamer_build() {
        let old = "  bframes             : Number of B-frames\n  zerolatency         : Zero latency";
        let new = "  b-frames            : Number of B-frames\n  zero-reorder-delay  : Zero latency";
        assert_eq!(pick_nvenc_low_latency_props(old), ["zerolatency=true", "bframes=0"]);
        assert_eq!(
            pick_nvenc_low_latency_props(new),
            ["zero-reorder-delay=true", "b-frames=0"]
        );
        assert_eq!(pick_nvenc_low_latency_props(""), ["zerolatency=true", "bframes=0"]);
    }

    #[test]
    fn x11_grabs_the_whole_selected_monitor_with_its_origin() {
        use crate::proto::ps_rpc::pico_connect::{DisplayInfo, Resolution};
        let displays = [DisplayInfo {
            display_name: "DP-2".into(),
            origin_x: 1920.,
            origin_y: 80.,
            current_resolution: Some(Resolution {
                width: 3840.,
                height: 2160.,
                scale: 1.,
            }),
            ..Default::default()
        }];
        assert_eq!(
            x11_grab_args(&displays, Some("DP-2")).unwrap(),
            [
                "-video_size",
                "3840x2160",
                "-grab_x",
                "1920",
                "-grab_y",
                "80"
            ]
        );
        assert!(x11_grab_args(&displays, Some("DP-1")).is_none());
    }

    #[test]
    fn dmabuf_pipeline_uses_only_gpu_filters_and_the_compositors_device() {
        let cfg = VideoEncoderConfig {
            width: 900,
            height: 1440,
            ..Default::default()
        };
        for (name, size, rotate) in [
            ("Normal", "900:h=1440", ""),
            ("90", "1440:h=900", ",transpose_vaapi=dir=clock"),
            ("180", "900:h=1440", ",transpose_vaapi=dir=reversal"),
        ] {
            let args = dmabuf_args(&cfg, "DP-1", OutputTransform::parse(name).unwrap(), true);
            assert!(args.contains(&format!(
                "scale_vaapi=w={size}:format=nv12:mode=fast{rotate}"
            )));
            assert!(args.contains(&"h264_vaapi".into()));
            assert!(args.windows(2).any(|p| p == ["-p", "low_power=1"]));
            assert!(args.windows(2).any(|p| p == ["-p", "g=30"]));
            assert!(
                !args
                    .iter()
                    .any(|s| matches!(s.as_str(), "-d" | "--no-dmabuf")
                        || s.contains("hwupload")
                        || s.contains("hwdownload"))
            );
        }
        assert!(OutputTransform::parse("unknown").is_none());
    }

    #[test]
    fn nvenc_scales_before_rotation_and_bounds_keyframe_wait() {
        let cfg = VideoEncoderConfig {
            width: 900,
            height: 1440,
            fps: 30,
            codec: VideoCodecType::KH265,
            ..Default::default()
        };
        for (swap, size) in [(true, "1440:900"), (false, "900:1440")] {
            let args = direct_nvenc_args(&cfg, "DP-1", swap);
            assert!(args.contains(&format!("fps=30,scale={size}:flags=fast_bilinear")));
            for opt in ["g=15", "delay=0", "rc-lookahead=0"] {
                assert!(args.windows(2).any(|p| p == ["-p", opt]));
            }
        }
    }

    fn pipeline(input: NvencInput, encoder: NvencEncoder) -> Vec<String> {
        nvenc_gst_args(&NvencPipeline {
            node_id: 42,
            portal_fd: true,
            input,
            crop: Some(PipeWireCrop {
                left: 8,
                top: 0,
                right: 8,
                bottom: 0,
            }),
            width: 3840,
            height: 2160,
            max_fps: 300,
            bitrate_kbps: 200_000,
            encoder,
        })
    }

    const AUTO: NvencEncoder = NvencEncoder {
        element: "nvautogpuh265enc",
        parser: Some("h265parse"),
        out_caps: "video/x-h265,stream-format=byte-stream,alignment=au",
    };
    const LEGACY: NvencEncoder = NvencEncoder {
        element: "nvh265enc",
        parser: None,
        ..AUTO
    };

    #[test]
    fn zero_copy_pipeline_paces_and_stays_on_the_gpu() {
        let a = pipeline(NvencInput::ZeroCopy, AUTO);
        assert_eq!(&a[..4], ["-q", "pipewiresrc", "fd=3", "path=42"]);
        assert!(
            !a.iter().any(|x| x.starts_with("keepalive-time")),
            "keepalive holds a compositor buffer"
        );
        assert!(
            a.contains(&"video/x-raw(memory:DMABuf),max-framerate=240/1".to_string()),
            "fps capped at 240"
        );
        assert!(a.contains(
            &"video/x-raw(memory:GLMemory),width=3840,height=2160,format=NV12".to_string()
        ));
        assert!(!a.iter().any(|x| x == "videocrop" || x == "cudaupload"));
        assert!(a.contains(&"bitrate=200000".to_string()));
        assert!(
            a.contains(&"gop-size=-1".to_string()),
            "keyframes only on request"
        );
        let enc = a.iter().position(|x| x == "nvautogpuh265enc").unwrap();
        assert_eq!(
            a[a.len() - 7..],
            [
                "h265parse",
                "config-interval=-1",
                "!",
                AUTO.out_caps,
                "!",
                "fdsink",
                "fd=1"
            ],
            "every keyframe gets VPS/SPS/PPS from the parser"
        );
        assert!(!a[enc..].iter().any(|x| x == "repeat-sequence-header=true"));
    }

    #[test]
    fn legacy_encoder_repeats_headers_itself() {
        let a = pipeline(NvencInput::ZeroCopy, LEGACY);
        assert!(a.contains(&"repeat-sequence-header=true".to_string()));
        assert!(!a.iter().any(|x| x == "h265parse"));
    }

    #[test]
    fn system_memory_pipelines_crop_and_scale_to_the_announced_size() {
        let cuda = pipeline(NvencInput::CudaScale, AUTO);
        let crop = cuda.iter().position(|x| x == "videocrop").unwrap();
        let up = cuda.iter().position(|x| x == "cudaupload").unwrap();
        assert!(crop < up && cuda.contains(&"cudaconvertscale".to_string()));
        assert!(
            cuda.contains(&"video/x-raw(memory:CUDAMemory),width=3840,height=2160".to_string())
        );
        assert!(!cuda.iter().any(|x| x.contains("memory:DMABuf")));
        let cpu = pipeline(NvencInput::CpuScale, AUTO);
        let scale = cpu.iter().position(|x| x == "videoscale").unwrap();
        assert!(scale < cpu.iter().position(|x| x == "cudaupload").unwrap());
        assert!(cpu.contains(&"video/x-raw,width=3840,height=2160".to_string()));
    }

    #[test]
    fn leading_access_unit_delimiters_are_removed() {
        // H.265: AUD (type 35) + VPS (type 32) + IDR (type 19)
        let au = Bytes::from_static(&[
            0, 0, 0, 1, 0x46, 0x01, 0x50, 0, 0, 0, 1, 0x40, 0x01, 0x0c, 0, 0, 1, 0x26, 0x01,
        ]);
        let out = strip_leading_aud(VideoCodecType::KH265, au);
        assert_eq!(&out[..5], &[0, 0, 0, 1, 0x40], "starts with the VPS");
        // 3-byte start code after the AUD
        let au = Bytes::from_static(&[0, 0, 1, 0x46, 0x01, 0x50, 0, 0, 1, 0x02, 0x01]);
        assert_eq!(
            &strip_leading_aud(VideoCodecType::KH265, au)[..],
            &[0, 0, 1, 0x02, 0x01]
        );
        // No AUD: unchanged
        let au = Bytes::from_static(&[0, 0, 0, 1, 0x40, 0x01, 0, 0, 1, 0x26]);
        assert_eq!(strip_leading_aud(VideoCodecType::KH265, au.clone()), au);
        // H.264 AUD (type 9) before an IDR (type 5)
        let au = Bytes::from_static(&[0, 0, 0, 1, 0x09, 0xf0, 0, 0, 0, 1, 0x65, 0x88]);
        assert_eq!(
            &strip_leading_aud(VideoCodecType::KH264, au)[..],
            &[0, 0, 0, 1, 0x65, 0x88]
        );
    }

    #[test]
    fn pq_curve_matches_reference_values() {
        assert!((pq_encode(100.0) - 0.5081).abs() < 1e-3);
        assert!((pq_encode(203.0) - 0.5806).abs() < 1e-3);
        assert!((pq_encode(1000.0) - 0.7518).abs() < 1e-3);
        assert!((pq_encode(10_000.0) - 1.0).abs() < 1e-9);
        assert!(pq_encode(0.0) < 1e-6, "black");
        for nits in [0.5, 50.0, 400.0, 4000.0] {
            assert!(
                (pq_decode(pq_encode(nits)) - nits).abs() / nits < 1e-6,
                "{nits}"
            );
        }
    }

    #[test]
    fn hdr_test_chart_is_p010_with_pq_greys() {
        let (w, h) = (240, 120);
        let f = hdr_test_frame_p010(w, h);
        assert_eq!(
            f.len(),
            240 * 120 * 3 / 2 * 2,
            "P010: 2 bytes per sample, 4:2:0"
        );
        let luma = |x: usize, y: usize| {
            u16::from_le_bytes([f[(y * 240 + x) * 2], f[(y * 240 + x) * 2 + 1]]) >> 6
        };
        // Top row: 12 patches of 20 px (labels at the bottom). Patch 4 = 100 nits, 11 = 10000.
        assert_eq!(
            luma(4 * 20 + 10, 5),
            (64.0 + 876.0 * pq_encode(100.0)).round() as u16
        );
        assert_eq!(
            luma(11 * 20 + 10, 5),
            940,
            "10000 nits = top of the limited range"
        );
        assert_eq!(luma(5, 5), 64, "0 nits = black");
        // Second row (y 30..60): one colour (not grey), brighter with every patch.
        let steps: Vec<u16> = (0..12).map(|i| luma(i * 20 + 10, 35)).collect();
        assert!(steps.windows(2).all(|p| p[0] < p[1]), "{steps:?}");
        let j = 240 * 120 * 2 + (17 * 120 + 5) * 4;
        let cb2 = u16::from_le_bytes([f[j], f[j + 1]]) >> 6;
        let cr2 = u16::from_le_bytes([f[j + 2], f[j + 3]]) >> 6;
        assert!(cb2 < 512 && cr2 > 512, "orange: Cb {cb2} Cr {cr2}");
        // Grey chroma sits at the neutral 512.
        let cb = u16::from_le_bytes([f[240 * 120 * 2], f[240 * 120 * 2 + 1]]) >> 6;
        assert_eq!(cb, 512);
    }

    #[test]
    fn content_light_level_sei_goes_before_the_first_slice() {
        // VPS, SPS, PPS, IDR slice.
        let au = Bytes::from_static(&[
            0, 0, 0, 1, 0x40, 1, 0xaa, 0, 0, 0, 1, 0x42, 1, 0xbb, 0, 0, 0, 1, 0x44, 1, 0xcc, 0, 0,
            0, 1, 0x26, 1, 0xdd,
        ]);
        let out = insert_hevc_cll_sei(au, 1000, 400);
        let sei = [0, 0, 0, 1, 0x4e, 1, 144, 4, 0x03, 0xe8, 0x01, 0x90, 0x80];
        let at = out
            .windows(sei.len())
            .position(|w| w == sei)
            .expect("SEI inserted");
        assert_eq!(at, 21, "after the PPS");
        assert_eq!(
            &out[at + sei.len()..at + sei.len() + 5],
            &[0, 0, 0, 1, 0x26]
        );
        // Emulation prevention: MaxCLL 0 / MaxFALL 1 would form 00 00 01.
        let out = insert_hevc_cll_sei(Bytes::from_static(&[0, 0, 1, 0x26, 1]), 0, 1);
        assert_eq!(&out[..12], &[0, 0, 0, 1, 0x4e, 1, 144, 4, 0, 0, 3, 0]);
    }

    fn gdp_packet(kind: u16, payload: &[u8]) -> Vec<u8> {
        let mut p = vec![0u8; 62];
        p[0] = 1;
        p[4..6].copy_from_slice(&kind.to_be_bytes());
        p[6..10].copy_from_slice(&(payload.len() as u32).to_be_bytes());
        p.extend_from_slice(payload);
        p
    }

    #[test]
    fn gdp_frames_keep_buffer_boundaries_across_reads() {
        let mut stream = gdp_packet(2, b"video/x-h264"); // caps
        stream.extend(gdp_packet(64, b"stream-start")); // event
        stream.extend(gdp_packet(1, &[0, 0, 0, 1, 0x65, 1, 2, 3]));
        stream.extend(gdp_packet(1, &[0, 0, 0, 1, 0x41, 9]));
        // Split mid-header and mid-payload.
        for chunk in [1, 7, 61, 63, 100] {
            let mut gdp = GdpFrames::default();
            let frames: Vec<Bytes> = stream
                .chunks(chunk)
                .flat_map(|c| gdp.push(c).unwrap())
                .collect();
            assert_eq!(
                frames,
                [
                    Bytes::from_static(&[0, 0, 0, 1, 0x65, 1, 2, 3]),
                    Bytes::from_static(&[0, 0, 0, 1, 0x41, 9]),
                ],
                "chunk {chunk}"
            );
        }
        assert!(GdpFrames::default().push(&[0u8; 62]).is_err());
    }

    /// Needs GStreamer with nvcodec and an NVIDIA GPU:
    /// `cargo test --lib gdp_frames_match_annex_b_from_nvenc -- --ignored`.
    #[test]
    #[ignore]
    fn gdp_frames_match_annex_b_from_nvenc() {
        let run = |gdp: bool| {
            let [zero_latency, bframes] = nvenc_low_latency_props("nvautogpuh264enc");
            let pipeline = format!(
                "-q videotestsrc num-buffers=30 pattern=ball ! \
                video/x-raw,width=1280,height=720,framerate=60/1 ! cudaupload ! \
                nvautogpuh264enc preset=p1 tune=low-latency {zero_latency} gop-size=-1 \
                {bframes} aud=false ! h264parse config-interval=-1 ! \
                video/x-h264,stream-format=byte-stream,alignment=au ! fdsink fd=1"
            );
            let mut args: Vec<&str> = pipeline.split_whitespace().collect();
            if gdp {
                let sink = args.len() - 2;
                args.splice(sink..sink, ["gdppay", "crc-header=false", "!"]);
            }
            let out = std::process::Command::new("gst-launch-1.0")
                .args(&args)
                .output()
                .unwrap();
            assert!(
                out.status.success(),
                "{}",
                String::from_utf8_lossy(&out.stderr)
            );
            out.stdout
        };
        let raw = run(false);
        let mut gdp = GdpFrames::default();
        let frames: Vec<Bytes> = run(true)
            .chunks(4096)
            .flat_map(|c| gdp.push(c).unwrap())
            .collect();
        assert_eq!(frames.len(), 30);
        assert!(
            frames
                .iter()
                .all(|f| f.starts_with(&[0, 0, 0, 1]) || f.starts_with(&[0, 0, 1]))
        );
        assert_eq!(frames.concat(), raw);
        let mut splitter = VideoFrameSplitter::new(VideoCodecType::KH264);
        let mut annexb = splitter.push(&raw);
        // The Annex-B splitter only ends an access unit when the next one starts.
        assert_eq!(annexb.len(), 29);
        annexb.push(Bytes::copy_from_slice(
            &raw[annexb.iter().map(|f| f.len()).sum::<usize>()..],
        ));
        assert_eq!(annexb, frames);
    }
}

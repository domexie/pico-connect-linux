//! Low-latency H.264 / H.265 / AV1 video encoder & frame splitter (Annex-B + IVF).
//!
//! Supports:
//! - NVIDIA NVENC (`h264_nvenc`, `hevc_nvenc`, `av1_nvenc`) — ultra-low latency (`ll`/`ull`)
//! - VA-API (`h264_vaapi`, `hevc_vaapi`, `av1_vaapi`) with proper `-vaapi_device` + `hwupload`
//! - Software fallback (`libx264`, `libx265`, `libsvtav1`) with automatic fallback if HW fails
//! - Exact Annex-B Access Unit splitter (H.264 + multi-slice H.265 `first_slice_segment_in_pic_flag`)
//! - Exact IVF OBU frame splitter for AV1 (`DKIF` 32B header + 12B frame headers)
//! - HMD keyframe request (`0xBD 0x01`) recovery & drained FFmpeg `stderr` (never deadlocks)

use std::collections::VecDeque;
use std::process::Stdio;
use std::time::{Duration, Instant};

use bytes::{Bytes, BytesMut};
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::process::Command;
use tokio::sync::{mpsc, watch};
use tracing::{debug, info, warn};

use crate::proto::ps_rpc::video_codec_config::VideoCodecType;

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EncoderBackend {
    Auto,
    Nvenc,
    Vaapi,
    Software,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CaptureSource {
    Auto,
    X11,
    PipeWire,
    Screencopy,
    TestPattern,
}

#[derive(Debug, Clone)]
pub struct VideoEncoderConfig {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub bitrate_kbps: u32,
    pub codec: VideoCodecType,
    pub backend: EncoderBackend,
    pub gop: u32,
    pub bit_depth_10: bool,
}

/// Whether an Annex-B access unit holds a random-access picture (H.264 IDR, H.265 IRAP).
/// `None` for codecs this does not parse (AV1): the caller should not gate on it.
pub fn annexb_is_keyframe(codec: VideoCodecType, au: &[u8]) -> Option<bool> {
    let is_key = |header: u8| match codec {
        VideoCodecType::KH264 => header & 0x1f == 5,
        VideoCodecType::KH265 => (16..=21).contains(&((header >> 1) & 0x3f)),
        _ => false,
    };
    if !matches!(codec, VideoCodecType::KH264 | VideoCodecType::KH265) {
        return None;
    }
    Some(
        au.windows(4)
            .any(|w| w[0] == 0 && w[1] == 0 && w[2] == 1 && is_key(w[3])),
    )
}

impl Default for VideoEncoderConfig {
    fn default() -> Self {
        Self {
            width: 1920,
            height: 1080,
            fps: 60,
            bitrate_kbps: 25_000,
            codec: VideoCodecType::KH264,
            backend: EncoderBackend::Auto,
            gop: 60,
            bit_depth_10: false,
        }
    }
}

/// Resolve effective backend when `EncoderBackend::Auto` is requested.
pub fn effective_backend(backend: EncoderBackend) -> EncoderBackend {
    match backend {
        EncoderBackend::Auto => {
            if std::path::Path::new("/dev/nvidia0").exists()
                || std::path::Path::new("/dev/nvidiactl").exists()
            {
                EncoderBackend::Nvenc
            } else if std::path::Path::new("/dev/dri/renderD128").exists() {
                EncoderBackend::Vaapi
            } else {
                EncoderBackend::Software
            }
        }
        other => other,
    }
}

/// Choose the concrete FFmpeg encoder name & extra flags based on codec and backend.
pub fn resolve_ffmpeg_encoder(
    codec: VideoCodecType,
    backend: EncoderBackend,
) -> (&'static str, Vec<&'static str>) {
    let eff = effective_backend(backend);

    match (codec, eff) {
        (VideoCodecType::KH264, EncoderBackend::Nvenc) => (
            "h264_nvenc",
            vec![
                "-preset",
                "p1",
                "-tune",
                "ull",
                "-zerolatency",
                "1",
                "-rc",
                "cbr",
                "-forced-idr",
                "1",
                "-bf",
                "0",
            ],
        ),
        (VideoCodecType::KH265, EncoderBackend::Nvenc) => (
            "hevc_nvenc",
            vec![
                "-preset",
                "p1",
                "-tune",
                "ull",
                "-zerolatency",
                "1",
                "-rc",
                "cbr",
                "-forced-idr",
                "1",
                "-bf",
                "0",
            ],
        ),
        (VideoCodecType::KAv1, EncoderBackend::Nvenc) => (
            "av1_nvenc",
            vec![
                "-preset",
                "p1",
                "-tune",
                "ull",
                "-zerolatency",
                "1",
                "-delay",
                "0",
                "-rc",
                "cbr",
                "-bf",
                "0",
            ],
        ),
        (VideoCodecType::KH264, EncoderBackend::Vaapi) => (
            "h264_vaapi",
            vec!["-rc_mode", "CBR", "-bf", "0", "-async_depth", "1"],
        ),
        (VideoCodecType::KH265, EncoderBackend::Vaapi) => (
            "hevc_vaapi",
            vec!["-rc_mode", "CBR", "-bf", "0", "-async_depth", "1"],
        ),
        (VideoCodecType::KAv1, EncoderBackend::Vaapi) => (
            "av1_vaapi",
            vec!["-rc_mode", "CBR", "-bf", "0", "-async_depth", "1"],
        ),
        (VideoCodecType::KAv1, _) => (
            "libsvtav1",
            vec![
                "-preset",
                "10",
                "-svtav1-params",
                "pred-struct=1:low-delay=1",
            ],
        ),
        (VideoCodecType::KH265, _) => (
            "libx265",
            vec![
                "-preset",
                "ultrafast",
                "-tune",
                "zerolatency",
                "-x265-params",
                "repeat-headers=1:bframes=0",
            ],
        ),
        _ => (
            "libx264",
            vec![
                "-preset",
                "ultrafast",
                "-tune",
                "zerolatency",
                "-profile:v",
                "baseline",
                "-x264-params",
                "repeat-headers=1:bframes=0:scenecut=0",
            ],
        ),
    }
}

/// Output container format for raw elementary stream over stdout.
pub fn ffmpeg_output_format(codec: VideoCodecType) -> &'static str {
    match codec {
        VideoCodecType::KH265 => "hevc",
        VideoCodecType::KAv1 => "ivf",
        _ => "h264",
    }
}

/// Explicit VA-API render node for hybrid GPUs; preserve the historical default otherwise.
pub fn vaapi_device() -> String {
    std::env::var("PICO_VAAPI_DEVICE").unwrap_or_else(|_| "/dev/dri/renderD128".into())
}

/// Append proper FFmpeg video filter + pixel format + device args for NVENC / VA-API / Software.
pub fn build_ffmpeg_encoder_args(
    cfg: &VideoEncoderConfig,
    backend_override: EncoderBackend,
    pre_filter: Option<&str>,
) -> (&'static str, Vec<String>, Vec<String>) {
    let (enc_name, extra_args) = resolve_ffmpeg_encoder(cfg.codec, backend_override);
    let is_vaapi = enc_name.ends_with("_vaapi");
    let is_hevc_10 = cfg.bit_depth_10 && cfg.codec == VideoCodecType::KH265;
    let br_arg = format!("{}k", cfg.bitrate_kbps.max(500));
    let buf_arg = format!("{}k", (cfg.bitrate_kbps / 2).max(1_000));
    let gop_arg = cfg.gop.max(1).to_string();
    let out_fmt = ffmpeg_output_format(cfg.codec);

    let mut pre_input_args = Vec::new();
    if is_vaapi {
        pre_input_args.extend(["-vaapi_device".into(), vaapi_device()]);
    }

    let mut post_input_args: Vec<String> = Vec::new();
    if is_vaapi {
        let upload = if is_hevc_10 {
            "format=p010,hwupload"
        } else {
            "format=nv12,hwupload"
        };
        let vf = match pre_filter {
            Some(pf) if !pf.is_empty() => format!("{pf},{upload}"),
            _ => upload.to_string(),
        };
        post_input_args.extend(["-vf".into(), vf]);
    } else {
        if let Some(pf) = pre_filter
            && !pf.is_empty()
        {
            post_input_args.extend(["-vf".into(), pf.to_string()]);
        }
        let pix_fmt = if is_hevc_10 {
            if enc_name.contains("nvenc") {
                "p010le"
            } else {
                "yuv420p10le"
            }
        } else {
            "yuv420p"
        };
        post_input_args.extend(["-pix_fmt".into(), pix_fmt.into()]);
    }

    post_input_args.extend([
        "-c:v".into(),
        enc_name.into(),
        "-b:v".into(),
        br_arg.clone(),
        "-maxrate".into(),
        br_arg,
        "-bufsize".into(),
        buf_arg,
        "-g".into(),
        gop_arg,
    ]);
    if is_hevc_10 && !is_vaapi {
        post_input_args.extend(["-profile:v".into(), "main10".into()]);
    }
    for a in extra_args {
        post_input_args.push(a.into());
    }
    post_input_args.extend(["-f".into(), out_fmt.into(), "pipe:1".into()]);

    (enc_name, pre_input_args, post_input_args)
}

/// Spawn a lightweight background task draining FFmpeg's stderr pipe so it can never deadlock.
pub fn spawn_stderr_drain(stderr: tokio::process::ChildStderr, label: &'static str) {
    tokio::spawn(async move {
        let mut lines = BufReader::new(stderr).lines();
        while let Ok(Some(line)) = lines.next_line().await {
            if !line.trim().is_empty() {
                warn!(source = label, "subprocess stderr: {line}");
            }
        }
    });
}

/// Desktop stream size the headset can show without cropping: H.264 coded in 16x16 macroblocks,
/// H.265 in 32x32 blocks (NVENC's CTB). A size that is not a multiple is padded by the encoder
/// (NVENC repeats the last row) and only cropped by the SPS conformance window, which the
/// headset ignores: 3840x2160 H.265 showed a 16-row smeared strip at the bottom. Rounded up, so
/// the picture is scaled by under 1.5%.
pub fn align_stream_size(codec: VideoCodecType, width: u32, height: u32) -> (u32, u32) {
    let block = match codec {
        VideoCodecType::KH264 => 16,
        VideoCodecType::KH265 => 32,
        _ => 2,
    };
    let up = |v: u32| v.div_ceil(block) * block;
    (up(width), up(height))
}

/// Unified frame splitter supporting Annex-B (H.264 / H.265) and IVF (AV1).
pub enum VideoFrameSplitter {
    AnnexB(AnnexBAuSplitter),
    Ivf(IvfFrameSplitter),
}

impl VideoFrameSplitter {
    pub fn new(codec: VideoCodecType) -> Self {
        match codec {
            VideoCodecType::KAv1 => Self::Ivf(IvfFrameSplitter::new()),
            _ => Self::AnnexB(AnnexBAuSplitter::new(codec)),
        }
    }

    pub fn push(&mut self, data: &[u8]) -> Vec<Bytes> {
        match self {
            Self::AnnexB(s) => s.push(data),
            Self::Ivf(s) => s.push(data),
        }
    }
}

/// IVF container frame extractor for AV1 elementary OBU frames (`DKIF` 32-byte file header
/// followed by repeated 12-byte `[u32_le frame_size][u64_le pts]` + exact OBU bytes).
pub struct IvfFrameSplitter {
    buf: BytesMut,
    header_skipped: bool,
}

impl IvfFrameSplitter {
    pub fn new() -> Self {
        Self {
            buf: BytesMut::with_capacity(256 * 1024),
            header_skipped: false,
        }
    }

    pub fn push(&mut self, data: &[u8]) -> Vec<Bytes> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();

        if !self.header_skipped {
            if self.buf.len() < 32 {
                return out;
            }
            if &self.buf[..4] == b"DKIF" {
                let hdr_len = u16::from_le_bytes([self.buf[6], self.buf[7]]) as usize;
                let skip = hdr_len.max(32);
                if self.buf.len() < skip {
                    return out;
                }
                let _ = self.buf.split_to(skip);
            }
            self.header_skipped = true;
        }

        loop {
            if self.buf.len() < 12 {
                break;
            }
            let frame_size =
                u32::from_le_bytes([self.buf[0], self.buf[1], self.buf[2], self.buf[3]]) as usize;
            if frame_size > 32 * 1024 * 1024 {
                // Corrupt IVF stream; drop buffer to prevent OOM
                self.buf.clear();
                break;
            }
            if self.buf.len() < 12 + frame_size {
                break;
            }
            let _ = self.buf.split_to(12);
            let frame = self.buf.split_to(frame_size).freeze();
            if !frame.is_empty() {
                out.push(frame);
            }
        }
        out
    }
}

impl Default for IvfFrameSplitter {
    fn default() -> Self {
        Self::new()
    }
}

/// Incremental Annex-B Access Unit splitter for H.264 and H.265 (with multi-slice support).
pub struct AnnexBAuSplitter {
    codec: VideoCodecType,
    buf: BytesMut,
    pending_au: BytesMut,
    has_vcl_in_pending: bool,
}

impl AnnexBAuSplitter {
    pub fn new(codec: VideoCodecType) -> Self {
        Self {
            codec,
            buf: BytesMut::with_capacity(512 * 1024),
            pending_au: BytesMut::with_capacity(256 * 1024),
            has_vcl_in_pending: false,
        }
    }

    pub fn push(&mut self, data: &[u8]) -> Vec<Bytes> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        let min_peek = if self.codec == VideoCodecType::KH265 {
            3
        } else {
            2
        };

        while let Some((first_pos, first_len)) = find_start_code(&self.buf, 0) {
            if first_pos > 0 {
                let _ = self.buf.split_to(first_pos);
            }
            let Some((next_pos, next_sc_len)) = find_start_code(&self.buf, first_len) else {
                if self.has_vcl_in_pending && self.buf.len() >= first_len + min_peek {
                    let b0 = self.buf[first_len];
                    let b1 = self.buf[first_len + 1];
                    let b2 = self.buf.get(first_len + 2).copied();
                    let (starts_new_au, _) = self.classify_nal(b0, b1, b2);
                    if starts_new_au && !self.pending_au.is_empty() {
                        out.push(self.pending_au.split().freeze());
                        self.has_vcl_in_pending = false;
                    }
                }
                break;
            };

            let nal = self.buf.split_to(next_pos);
            let sc_len = if nal.len() >= 4 && nal[0..4] == [0, 0, 0, 1] {
                4
            } else {
                3
            };
            if nal.len() <= sc_len + 1 {
                continue;
            }
            let (starts_new_au, is_vcl) =
                self.classify_nal(nal[sc_len], nal[sc_len + 1], nal.get(sc_len + 2).copied());

            if self.has_vcl_in_pending && starts_new_au && !self.pending_au.is_empty() {
                out.push(self.pending_au.split().freeze());
                self.has_vcl_in_pending = false;
            }

            self.pending_au.extend_from_slice(&nal);
            if is_vcl {
                self.has_vcl_in_pending = true;
            }

            if self.has_vcl_in_pending && self.buf.len() >= next_sc_len + min_peek {
                let (next_starts, _) = self.classify_nal(
                    self.buf[next_sc_len],
                    self.buf[next_sc_len + 1],
                    self.buf.get(next_sc_len + 2).copied(),
                );
                if next_starts && !self.pending_au.is_empty() {
                    out.push(self.pending_au.split().freeze());
                    self.has_vcl_in_pending = false;
                }
            }
        }

        out
    }

    /// Returns `(starts_new_au, is_vcl)`.
    fn classify_nal(&self, b0: u8, b1: u8, b2: Option<u8>) -> (bool, bool) {
        match self.codec {
            VideoCodecType::KH265 => {
                // HEVC NAL header is 2 bytes; byte after header (b2) has `first_slice_segment_in_pic_flag` in MSB (0x80)
                let nal_type = (b0 >> 1) & 0x3F;
                let is_vcl = nal_type <= 31;
                let starts_new_au = if is_vcl {
                    b2.map(|x| (x & 0x80) != 0).unwrap_or(true)
                } else {
                    matches!(nal_type, 32..=35) // VPS, SPS, PPS, AUD
                };
                (starts_new_au, is_vcl)
            }
            _ => {
                // H.264 NAL header is 1 byte; byte b1 MSB (0x80) == 1 indicates first_mb_in_slice == 0
                let nal_type = b0 & 0x1F;
                let is_vcl = matches!(nal_type, 1..=5);
                let first_mb_zero = (b1 & 0x80) != 0;
                let starts_new_au = match nal_type {
                    7..=9 => true, // SPS, PPS, AUD
                    1..=5 => first_mb_zero,
                    _ => false,
                };
                (starts_new_au, is_vcl)
            }
        }
    }
}

fn find_start_code(buf: &[u8], from: usize) -> Option<(usize, usize)> {
    let mut i = from;
    while i + 3 <= buf.len() {
        if buf[i] == 0 && buf[i + 1] == 0 {
            if buf[i + 2] == 1 {
                return Some((i, 3));
            }
            if i + 4 <= buf.len() && buf[i + 2] == 0 && buf[i + 3] == 1 {
                return Some((i, 4));
            }
        }
        i += 1;
    }
    None
}

/// Spawn an FFmpeg raw-RGB24 stdin -> encoded Access Unit stdout pipeline with:
/// - non-blocking concurrent stdin/stdout multiplexing (prevents two-pipe deadlock on large RGB frames)
/// - lockstep per-frame metadata tracking (automatically synced on AU drops & keyframe restarts)
/// - automatic HW -> Software fallback if the hardware encoder exits before producing frames
/// - HMD keyframe request recovery (restarts encoder with debounce to emit immediate SPS/PPS+IDR)
/// - drained stderr pipe so FFmpeg never deadlocks.
pub fn spawn_raw_rgb_encoder<M: Send + Sync + 'static>(
    cfg: VideoEncoderConfig,
    raw_rx: mpsc::Receiver<(Vec<u8>, M)>,
    encoded_tx: mpsc::Sender<(Bytes, Option<M>)>,
    keyframe_rx: mpsc::Receiver<()>,
    stop_rx: watch::Receiver<bool>,
) {
    spawn_raw_frame_encoder(cfg, "rgb24", raw_rx, encoded_tx, keyframe_rx, stop_rx);
}

/// Spawn an FFmpeg raw-frame stdin (`rgb24` or `rgba`) -> encoded Access Unit stdout pipeline.
pub fn spawn_raw_frame_encoder<M: Send + Sync + 'static>(
    cfg: VideoEncoderConfig,
    input_pix_fmt: &'static str,
    mut raw_rx: mpsc::Receiver<(Vec<u8>, M)>,
    encoded_tx: mpsc::Sender<(Bytes, Option<M>)>,
    mut keyframe_rx: mpsc::Receiver<()>,
    mut stop_rx: watch::Receiver<bool>,
) {
    tokio::spawn(async move {
        let mut active_backend = cfg.backend;
        let mut last_kf_restart = Instant::now() - Duration::from_secs(10);

        loop {
            if *stop_rx.borrow() {
                break;
            }

            let size_arg = format!("{}x{}", cfg.width, cfg.height);
            let fps_arg = cfg.fps.max(1).to_string();
            let (enc_name, pre_args, mut post_args) =
                build_ffmpeg_encoder_args(&cfg, active_backend, None);
            // When feeding 4-byte `rgb0`/`rgba` frames into 8-bit NVENC, keep `-pix_fmt rgb0`
            // so NVIDIA NVENC performs RGB->YUV420p conversion directly on GPU (zero CPU swscale!).
            if enc_name.contains("nvenc")
                && !(cfg.bit_depth_10 && cfg.codec == VideoCodecType::KH265)
                && (input_pix_fmt == "rgb0" || input_pix_fmt == "rgba")
            {
                for i in 0..post_args.len().saturating_sub(1) {
                    if post_args[i] == "-pix_fmt" && post_args[i + 1] == "yuv420p" {
                        post_args[i + 1] = "rgb0".into();
                        break;
                    }
                }
            }

            let mut args: Vec<String> =
                vec!["-hide_banner".into(), "-loglevel".into(), "warning".into()];
            args.extend(pre_args);
            args.extend([
                "-f".into(),
                "rawvideo".into(),
                "-pix_fmt".into(),
                input_pix_fmt.into(),
                "-video_size".into(),
                size_arg,
                "-framerate".into(),
                fps_arg,
                "-i".into(),
                "pipe:0".into(),
            ]);
            args.extend(post_args);

            info!(
                encoder = enc_name,
                width = cfg.width,
                height = cfg.height,
                fps = cfg.fps,
                bitrate_kbps = cfg.bitrate_kbps,
                bit_depth = if cfg.bit_depth_10 && cfg.codec == VideoCodecType::KH265 {
                    10
                } else {
                    8
                },
                "spawning raw-frame FFmpeg encoder"
            );

            let mut child = match Command::new("ffmpeg")
                .args(&args)
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .kill_on_drop(true)
                .spawn()
            {
                Ok(c) => c,
                Err(e) => {
                    warn!(
                        "failed to spawn ffmpeg ({e}); run inside `nix develop` or install ffmpeg"
                    );
                    return;
                }
            };

            let mut stdin = child.stdin.take().unwrap();
            let mut stdout = child.stdout.take().unwrap();
            if let Some(stderr) = child.stderr.take() {
                spawn_stderr_drain(stderr, enc_name);
            }

            let mut splitter = VideoFrameSplitter::new(cfg.codec);
            let mut buf = vec![0u8; 64 * 1024];
            let mut frames_emitted: u64 = 0;
            let mut restart_for_keyframe = false;
            let mut input_closed = false;
            let mut pending_write: Option<(Vec<u8>, usize, Option<M>)> = None;
            let mut inflight_meta: VecDeque<M> = VecDeque::with_capacity(16);

            loop {
                tokio::select! {
                    res = stop_rx.changed() => {
                        if res.is_err() || *stop_rx.borrow() {
                            let _ = child.kill().await;
                            let _ = child.wait().await;
                            return;
                        }
                    }
                    Some(()) = keyframe_rx.recv() => {
                        if last_kf_restart.elapsed() >= Duration::from_millis(250) {
                            debug!(encoder = enc_name, "HMD keyframe requested -> restarting encoder for immediate IDR");
                            last_kf_restart = Instant::now();
                            restart_for_keyframe = true;
                            break;
                        }
                    }
                    frame = raw_rx.recv(), if pending_write.is_none() => {
                        match frame {
                            Some((rgb, meta)) => {
                                if !rgb.is_empty() {
                                    pending_write = Some((rgb, 0, Some(meta)));
                                }
                            }
                            None => {
                                input_closed = true;
                                break;
                            }
                        }
                    }
                    res = async {
                        let (data, off, _) = pending_write.as_ref().unwrap();
                        stdin.write(&data[*off..]).await
                    }, if pending_write.is_some() => {
                        match res {
                            Ok(0) | Err(_) => break,
                            Ok(n) => {
                                let finished = if let Some((data, off, _)) = pending_write.as_mut() {
                                    *off += n;
                                    *off >= data.len()
                                } else {
                                    false
                                };
                                if finished
                                    && let Some((_, _, Some(meta))) = pending_write.take() {
                                        if inflight_meta.len() >= 16 {
                                            inflight_meta.pop_front();
                                        }
                                        inflight_meta.push_back(meta);
                                    }
                            }
                        }
                    }
                    res = stdout.read(&mut buf) => {
                        match res {
                            Ok(0) => break,
                            Ok(n) => {
                                for au in splitter.push(&buf[..n]) {
                                    frames_emitted += 1;
                                    let meta = inflight_meta.pop_front();
                                    if encoded_tx.try_send((au, meta)).is_err() {
                                        debug!("dropped encoded AU due to consumer backpressure");
                                    }
                                }
                            }
                            Err(e) => {
                                debug!("ffmpeg stdout read ended: {e}");
                                break;
                            }
                        }
                    }
                }
            }

            let _ = child.kill().await;
            let _ = child.wait().await;

            if input_closed || *stop_rx.borrow() || encoded_tx.is_closed() {
                break;
            }
            if restart_for_keyframe {
                continue;
            }
            // Automatic fallback from hardware (NVENC/VA-API) to Software if HW failed with 0 frames
            if frames_emitted == 0 && effective_backend(active_backend) != EncoderBackend::Software
            {
                warn!(
                    failed_encoder = enc_name,
                    "hardware encoder exited with 0 frames; falling back to Software encoder"
                );
                active_backend = EncoderBackend::Software;
                continue;
            }
            break;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vaapi_encoder_uses_selected_render_node() {
        let cfg = VideoEncoderConfig::default();
        let (_, pre_input, _) = build_ffmpeg_encoder_args(&cfg, EncoderBackend::Vaapi, None);
        assert_eq!(pre_input, vec!["-vaapi_device".to_string(), vaapi_device()]);
        let (_, pre_input, _) = build_ffmpeg_encoder_args(&cfg, EncoderBackend::Nvenc, None);
        assert!(pre_input.is_empty());
    }

    #[test]
    fn stream_sizes_align_to_the_coding_block() {
        use VideoCodecType::*;
        assert_eq!(align_stream_size(KH265, 3840, 2160), (3840, 2176));
        assert_eq!(align_stream_size(KH264, 3840, 2160), (3840, 2160));
        assert_eq!(align_stream_size(KH264, 1920, 1080), (1920, 1088));
        assert_eq!(align_stream_size(KH265, 2560, 1440), (2560, 1440));
        assert_eq!(align_stream_size(KAv1, 1366, 768), (1366, 768));
    }

    /// The aligned sizes need no cropping, so the headset shows every coded row.
    /// Needs GStreamer nvcodec and ffprobe: `cargo test --lib aligned_nvenc -- --ignored`.
    #[test]
    #[ignore]
    fn aligned_nvenc_streams_are_not_cropped() {
        for (codec, enc, parse, w, h) in [
            (
                VideoCodecType::KH265,
                "nvautogpuh265enc",
                "h265parse",
                3840,
                2160,
            ),
            (
                VideoCodecType::KH264,
                "nvautogpuh264enc",
                "h264parse",
                1920,
                1080,
            ),
            (
                VideoCodecType::KH265,
                "nvautogpuh265enc",
                "h265parse",
                1920,
                1080,
            ),
        ] {
            let (w, h) = align_stream_size(codec, w, h);
            let file = std::env::temp_dir().join(format!("pico-align-{}", uuid::Uuid::new_v4()));
            let format = if codec == VideoCodecType::KH265 {
                "hevc"
            } else {
                "h264"
            };
            let stream = format!(
                "video/x-{},stream-format=byte-stream,alignment=au",
                if codec == VideoCodecType::KH265 { "h265" } else { "h264" }
            );
            let caps = format!("video/x-raw,width={w},height={h},framerate=60/1");
            let ok = std::process::Command::new("gst-launch-1.0")
                .args([
                    "-q",
                    "videotestsrc",
                    "num-buffers=3",
                    "!",
                    &caps,
                    "!",
                    "cudaupload",
                ])
                .args(["!", enc, "!", parse, "!", &stream, "!", "filesink"])
                .arg(format!("location={}", file.display()))
                .status()
                .unwrap();
            assert!(ok.success());
            let out = std::process::Command::new("ffprobe")
                .args([
                    "-v",
                    "error",
                    "-show_entries",
                    "stream=coded_width,coded_height",
                ])
                .args(["-of", "csv=p=0", "-f", format])
                .arg(&file)
                .output()
                .unwrap();
            let _ = std::fs::remove_file(&file);
            assert!(
                out.status.success(),
                "{}",
                String::from_utf8_lossy(&out.stderr)
            );
            assert_eq!(
                String::from_utf8_lossy(&out.stdout).trim(),
                format!("{w},{h}"),
                "{enc}"
            );
        }
    }

    #[test]
    fn splits_h264_annexb_access_units() {
        let mut s = AnnexBAuSplitter::new(VideoCodecType::KH264);
        let mut stream = Vec::new();
        stream.extend_from_slice(&[0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E]);
        stream.extend_from_slice(&[0, 0, 0, 1, 0x68, 0xCE, 0x3C, 0x80]);
        stream.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0x84, 0x21]);
        stream.extend_from_slice(&[0, 0, 0, 1, 0x41, 0x9A, 0x01, 0x02]);
        stream.extend_from_slice(&[0, 0, 0, 1, 0x41, 0x9B, 0x03, 0x04]);

        let aus = s.push(&stream);
        assert_eq!(aus.len(), 2);
        assert!(aus[0].starts_with(&[0, 0, 0, 1, 0x67]));
        assert!(aus[1].starts_with(&[0, 0, 0, 1, 0x41, 0x9A]));
    }

    #[test]
    fn merges_hevc_multislice_frame() {
        let mut s = AnnexBAuSplitter::new(VideoCodecType::KH265);
        let mut stream = Vec::new();
        // VPS (nal_type 32 -> b0 = 32<<1 = 0x40)
        stream.extend_from_slice(&[0, 0, 0, 1, 0x40, 0x01, 0x0C]);
        // Slice 1 of IDR (nal_type 19 -> b0 = 19<<1 = 0x26, b2 = 0x80 first_slice=1)
        stream.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01, 0xAF, 0x11]);
        // Slice 2 of same IDR (nal_type 19 -> b2 = 0x00 first_slice=0 -> MUST NOT split!)
        stream.extend_from_slice(&[0, 0, 0, 1, 0x26, 0x01, 0x20, 0x22]);
        // Next frame TRAIL_R (nal_type 1 -> b0 = 0x02, b2 = 0x80 first_slice=1 -> splits here!)
        stream.extend_from_slice(&[0, 0, 0, 1, 0x02, 0x01, 0xD0, 0x33]);

        let aus = s.push(&stream);
        assert_eq!(aus.len(), 1);
        // Must contain VPS + both IDR slices together
        assert!(aus[0].starts_with(&[0, 0, 0, 1, 0x40]));
        assert!(aus[0].windows(4).any(|w| w == [0x26, 0x01, 0x20, 0x22]));
    }

    #[test]
    fn splits_av1_ivf_frames() {
        let mut s = IvfFrameSplitter::new();
        let mut ivf = Vec::new();
        // 32-byte DKIF header
        ivf.extend_from_slice(b"DKIF");
        ivf.extend_from_slice(&0u16.to_le_bytes()); // version
        ivf.extend_from_slice(&32u16.to_le_bytes()); // header size
        ivf.extend_from_slice(b"AV01");
        ivf.extend_from_slice(&[0u8; 20]);
        // Frame 1: 5 bytes
        ivf.extend_from_slice(&5u32.to_le_bytes());
        ivf.extend_from_slice(&0u64.to_le_bytes());
        ivf.extend_from_slice(&[0x12, 0x00, 0x00, 0x01, 0xAA]); // intentionally contains 00 00 01!
        // Frame 2: 3 bytes
        ivf.extend_from_slice(&3u32.to_le_bytes());
        ivf.extend_from_slice(&1u64.to_le_bytes());
        ivf.extend_from_slice(&[0x32, 0xBB, 0xCC]);

        let frames = s.push(&ivf);
        assert_eq!(frames.len(), 2);
        assert_eq!(&frames[0][..], &[0x12, 0x00, 0x00, 0x01, 0xAA]);
        assert_eq!(&frames[1][..], &[0x32, 0xBB, 0xCC]);
    }
}

#[cfg(test)]
mod keyframe_tests {
    use super::*;

    #[test]
    fn annexb_keyframe_detection() {
        let h264_idr = [0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x65, 9];
        let h264_p = [0, 0, 0, 1, 0x41, 9, 9];
        assert_eq!(
            annexb_is_keyframe(VideoCodecType::KH264, &h264_idr),
            Some(true)
        );
        assert_eq!(
            annexb_is_keyframe(VideoCodecType::KH264, &h264_p),
            Some(false)
        );
        // H.265: VPS (32) then IDR_W_RADL (19); TRAIL_R (1) is not a keyframe.
        let h265_idr = [0, 0, 0, 1, 0x40, 1, 0, 0, 1, 0x26, 1, 7];
        let h265_p = [0, 0, 1, 0x02, 1, 7];
        assert_eq!(
            annexb_is_keyframe(VideoCodecType::KH265, &h265_idr),
            Some(true)
        );
        assert_eq!(
            annexb_is_keyframe(VideoCodecType::KH265, &h265_p),
            Some(false)
        );
        assert_eq!(annexb_is_keyframe(VideoCodecType::KAv1, &h264_idr), None);
    }
}

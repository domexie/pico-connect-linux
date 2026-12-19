//! Opt-in single-panel scanout. The parent owns the ScreenCast grant; dropping
//! this future also closes the encoder process and the helper's private socket.
use super::*;
use crate::desktop::{cursor::Link, virtual_display::KmsGrant};
use anyhow::{Context, Result, bail, ensure};

pub(super) fn eligible(cfg: &VideoEncoderConfig) -> bool {
    effective_backend(cfg.backend) == EncoderBackend::Vaapi
        && matches!(cfg.codec, VideoCodecType::KH264 | VideoCodecType::KH265)
        && !cfg.bit_depth_10
        && (30..=120).contains(&cfg.fps)
}

fn pipeline(cfg: &VideoEncoderConfig) -> Vec<String> {
    let (encoder, parser, codec) = match cfg.codec {
        VideoCodecType::KH264 => ("vah264enc", "h264parse", "h264"),
        _ => ("vah265enc", "h265parse", "h265"),
    };
    let bitrate = cfg.bitrate_kbps.clamp(4000, DESKTOP_UNLOCKED_MAX_KBPS);
    format!(
        "appsrc name=pico_kms_src is-live=true format=time do-timestamp=false \
        block=false max-buffers=1 max-bytes=0 leaky-type=downstream ! vapostproc ! \
        video/x-raw(memory:VAMemory),format=NV12,width={},height={} ! \
        {encoder} name=pico_encoder rate-control=cbr bitrate={bitrate} cpb-size={} \
        key-int-max={} b-frames=0 target-usage=7 aud=false ! {parser} config-interval=-1 ! \
        video/x-{codec},stream-format=byte-stream,alignment=au ! gdppay crc-header=false ! \
        fdsink fd=1 sync=false",
        cfg.width,
        cfg.height,
        bitrate / 4,
        cfg.fps
    )
    .split_ascii_whitespace()
    .map(str::to_owned)
    .collect()
}

#[allow(clippy::too_many_arguments)]
pub(super) async fn run(
    panel: crate::desktop::backend::KmsPanel,
    cfg: &VideoEncoderConfig,
    size: Option<(u32, u32)>,
    cursor: &Link,
    keys: &mut mpsc::Receiver<()>,
    sender: &PeerSender,
    channel: &AtomicU8,
    format: VideoPacketFormat,
    index: &mut u32,
    grant: &KmsGrant,
) -> Result<()> {
    let size = size.context("unknown native portal size")?;
    let connector = panel.connector(size, cfg.fps).await?;
    let mut cmd = crate::desktop::gst_pipeline::command(&pipeline(cfg));
    cmd.env("PICO_KMS_CONNECTOR", connector)
        .env("PICO_KMS_FPS", cfg.fps.to_string())
        .env("PICO_KMS_SIZE", format!("{}x{}", size.0, size.1))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true);
    die_with_parent(&mut cmd);
    let remote = cursor.attach(&mut cmd)?;
    ensure!(!grant.is_revoked(), "ScreenCast grant expired");
    let mut child = cmd.spawn().context("start KMS pipeline")?;
    drop(remote);
    if let Some(stderr) = child.stderr.take() {
        spawn_stderr_drain(stderr, "kms-gst");
    }
    let mut stdout = child.stdout.take().context("no KMS output")?;
    let mut control = child.stdin.take().context("no KMS keyframe pipe")?;
    let mut frames = GdpFrames::default();
    let mut buf = vec![0; 64 * 1024];
    // Allow time for polkit once. Only a complete AU extends the running deadline.
    let mut deadline = tokio::time::Instant::now() + Duration::from_secs(35);
    loop {
        tokio::select! {
            biased;
            _ = tokio::time::sleep_until(deadline) => bail!("timed out waiting for encoded KMS frame"),
            Some(()) = keys.recv() => {
                tokio::time::timeout(Duration::from_millis(250), control.write_all(b"k")).await??;
            }
            read = stdout.read(&mut buf) => {
                let n = read?;
                ensure!(n != 0, "KMS encoder closed output");
                for au in frames.push(&buf[..n])? {
                    ensure!(!grant.is_revoked(), "ScreenCast grant expired");
                    let packet = package_desktop_au(format, *index, au);
                    sender.try_send_video(channel.load(Ordering::Relaxed), packet);
                    *index = index.wrapping_add(1);
                    deadline = tokio::time::Instant::now() + Duration::from_secs(3);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scanout_does_not_pass_the_portal_fd_to_gstreamer() {
        let line = pipeline(&VideoEncoderConfig::default()).join(" ");
        assert!(line.starts_with("appsrc name=pico_kms_src"));
        assert!(line.contains("vah264enc"));
        assert!(line.contains("key-int-max=60"));
        assert!(!line.contains("fd=3") && !line.contains("pipewiresrc"));
    }
}

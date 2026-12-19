//! Opt-in single-panel scanout. The parent owns the ScreenCast grant; dropping
//! this future also closes the encoder process and the helper's private socket.
use super::*;
use crate::desktop::{cursor::Link, virtual_display::KmsGrant};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;

fn gnome_session(desktop: &str, session: &str) -> bool {
    let mut names = desktop.split(':').map(str::trim);
    session.eq_ignore_ascii_case("wayland")
        && names.clone().any(|n| n.eq_ignore_ascii_case("gnome"))
        && !names.any(|n| n.eq_ignore_ascii_case("kde") || n.eq_ignore_ascii_case("plasma"))
}

pub(super) fn eligible(cfg: &VideoEncoderConfig) -> bool {
    gnome_session(
        &std::env::var("XDG_CURRENT_DESKTOP").unwrap_or_default(),
        &std::env::var("XDG_SESSION_TYPE").unwrap_or_default(),
    ) && effective_backend(cfg.backend) == EncoderBackend::Vaapi
        && matches!(cfg.codec, VideoCodecType::KH264 | VideoCodecType::KH265)
        && !cfg.bit_depth_10
        && (30..=120).contains(&cfg.fps)
}

// GNOME's logical monitor may be scaled. Require its current native mode to
// match the portal capture and reject rotation, mirroring and virtual outputs.
fn panel(state: &Value, size: (u32, u32), fps: u32) -> Result<&str> {
    let data = &state["data"];
    let logical = data[2].as_array().context("missing logical monitors")?;
    let [output] = logical.as_slice() else {
        bail!("expected one logical display")
    };
    ensure!(output[3] == 0, "rotated display");
    let specs = output[5].as_array().context("missing output names")?;
    let [spec] = specs.as_slice() else {
        bail!("mirrored or missing panel")
    };
    let name = spec[0].as_str().context("missing connector")?;
    ensure!(
        crate::desktop::kms_client::valid_connector(name),
        "not an internal panel: {name}"
    );
    let monitor = data[1]
        .as_array()
        .context("missing monitors")?
        .iter()
        .find(|m| &m[0] == spec)
        .context("unknown panel")?;
    let mode = monitor[1]
        .as_array()
        .context("missing panel modes")?
        .iter()
        .find(|m| m[6]["is-current"]["data"] == true)
        .context("unknown active mode")?;
    ensure!(
        mode[1] == size.0 && mode[2] == size.1,
        "panel and portal sizes differ"
    );
    let hz = mode[3].as_f64().context("unknown refresh rate")?;
    ensure!(
        (hz - f64::from(fps)).abs() < 0.1,
        "panel refresh {hz} does not match {fps} fps"
    );
    Ok(name)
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
    let mut query = Command::new("busctl");
    query.kill_on_drop(true).args([
        "--user",
        "--json=short",
        "--timeout=1",
        "call",
        "org.gnome.Mutter.DisplayConfig",
        "/org/gnome/Mutter/DisplayConfig",
        "org.gnome.Mutter.DisplayConfig",
        "GetCurrentState",
    ]);
    let out = tokio::time::timeout(Duration::from_secs(2), query.output()).await??;
    ensure!(
        out.status.success(),
        "Mutter GetCurrentState: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let state = serde_json::from_slice(&out.stdout)?;
    let connector = panel(&state, size, cfg.fps)?;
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
    use serde_json::json;

    #[test]
    fn only_gnome_wayland_is_eligible() {
        assert!(gnome_session("ubuntu:GNOME", "wayland"));
        assert!(!gnome_session("GNOME", "x11"));
        assert!(!gnome_session("KDE:GNOME", "wayland"));
        assert!(!gnome_session("KDE", "wayland"));
    }

    #[test]
    fn require_an_unrotated_single_panel_matching_the_grant() {
        let spec = json!(["eDP-2", "vendor", "model", "serial"]);
        let mode = json!(["mode", 1920, 1080, 59.94, 1, [], {"is-current":{"data":true}}]);
        let mut state = json!({"data":[1,[[spec,[mode],{}]],[[0,0,1.25,0,true,[spec],{}]],{}]});
        let size = (1920, 1080);
        assert_eq!(panel(&state, size, 60).unwrap(), "eDP-2");
        assert!(panel(&state, size, 90).is_err());
        assert!(panel(&state, (2560, 1440), 60).is_err());
        state["data"][2][0][3] = json!(1);
        assert!(panel(&state, size, 60).is_err());
        state["data"][2][0][3] = json!(0);
        state["data"][2][0][5] = json!([spec, spec]);
        assert!(panel(&state, size, 60).is_err());
    }

    #[test]
    fn scanout_does_not_pass_the_portal_fd_to_gstreamer() {
        let line = pipeline(&VideoEncoderConfig::default()).join(" ");
        assert!(line.starts_with("appsrc name=pico_kms_src"));
        assert!(line.contains("vah264enc"));
        assert!(line.contains("key-int-max=60"));
        assert!(!line.contains("fd=3") && !line.contains("pipewiresrc"));
    }
}

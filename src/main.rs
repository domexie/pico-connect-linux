use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::{Arc, RwLock};

use clap::{CommandFactory, Parser, ValueEnum};
use clap_complete::{Shell, generate};
use clap_complete_nushell::Nushell;
use tracing::info;
use uuid::Uuid;

use pico_connect_linux::media::encoder::{CaptureSource, EncoderBackend};
use pico_connect_linux::proto::ps_rpc::package_config::PackageType;
use pico_connect_linux::proto::ps_rpc::video_codec_config::VideoCodecType;
use pico_connect_linux::runtime::{RuntimeState, start_server_runtime};
use pico_connect_linux::session::{
    DEFAULT_DESKTOP_MIPMAP_BIAS, ServerConfig, default_device_name, desktop_mipmap_bias,
};
use pico_connect_linux::vr::face_tracking::{FaceTrackingMode, VrcftOutputMode};
use pico_connect_linux::vr::session::{VrFrameSource, VrTrackingHub};
use pico_connect_linux::vr::steamvr_install::{
    HandGestures, inspect_steamvr_status, install_and_register_steamvr, unregister_steamvr,
    write_driver_full_config,
};

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ProtocolArg {
    /// Per headset: PICO 4 / 4 Ultra use 10.6, PICO Space Pro uses 20
    Auto,
    /// PICO Connect 20.x
    Modern,
    /// PICO Connect 10.6.x (PICO 4, PICO 4 Ultra)
    Connect10,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CodecArg {
    H264,
    H265,
    Av1,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum EncoderArg {
    Auto,
    Nvenc,
    Vaapi,
    Software,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CaptureArg {
    Auto,
    X11,
    Pipewire,
    Screencopy,
    Test,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum PackageArg {
    DynamicExtension,
    Dynamic,
    Raw,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum VrSourceArg {
    Auto,
    Steamvr,
    Test,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum CompletionShellArg {
    Bash,
    Zsh,
    Fish,
    #[value(alias = "nu")]
    Nushell,
    Powershell,
    Elvish,
}

fn parse_desktop_mipmap_bias(raw: &str) -> Result<f64, String> {
    let value = raw
        .parse::<f64>()
        .map_err(|_| "expected a number from -1 to 0.5")?;
    if !(-1.0..=0.5).contains(&value) {
        return Err("desktop anti-flicker strength must be between -1 and 0.5".into());
    }
    Ok(desktop_mipmap_bias(value))
}

#[derive(Debug, Parser)]
#[command(
    name = "pico-connect-linux",
    about = "Linux PICO Connect (v20.6.7) Desktop, SteamVR Direct-Mode & Face Tracking protocol server"
)]
struct Args {
    /// Device name shown inside PICO Connect on the headset (defaults to `<hostname> (Linux)`)
    #[arg(long)]
    name: Option<String>,

    /// Advertised OS type ("Windows" unlocks BOTH Desktop & VR modes on PICO headsets)
    #[arg(long, default_value = "Windows")]
    os_type: String,

    /// TCP service port to bind (default 56137 for firewall rules; 0 = OS ephemeral port)
    #[arg(long, default_value_t = 56137)]
    port: u16,

    /// Video codec (default H.265 / HEVC for sharp high-resolution VR & Desktop)
    #[arg(long, value_enum, default_value_t = CodecArg::H265)]
    codec: CodecArg,

    /// Hardware/software encoder backend
    #[arg(long, value_enum, default_value_t = EncoderArg::Auto)]
    encoder: EncoderArg,

    /// Desktop capture backend
    #[arg(long, value_enum, default_value_t = CaptureArg::Auto)]
    capture: CaptureArg,

    /// Video packetization mode
    #[arg(long, value_enum, default_value_t = PackageArg::DynamicExtension)]
    package: PackageArg,

    /// Desktop target FPS
    #[arg(long, default_value_t = 60)]
    desktop_fps: u32,

    /// Exclude the PC cursor from PipeWire portal streams (including virtual displays).
    #[arg(long)]
    pipewire_hide_cursor: bool,

    /// Most desktop bitrate (kbps) given to the headset's request (Wi-Fi allows up to 60000,
    /// USB 20000)
    #[arg(long, default_value_t = 60_000)]
    desktop_bitrate: u32,

    /// Wi-Fi desktop streams use --desktop-bitrate up to 300000 instead of at most the
    /// headset's request and 60000 (not on USB, not while VR is streaming)
    #[arg(long)]
    desktop_bitrate_unlock: bool,

    /// VR per-eye width (up to 8192; 3840 -> 1600 ET-AADT native 4K-class fovea sharpness)
    #[arg(long, default_value_t = 3840)]
    vr_width: u32,

    /// VR per-eye height (up to 8192; 3840 -> 1600 ET-AADT native 4K-class fovea sharpness)
    #[arg(long, default_value_t = 3840)]
    vr_height: u32,

    /// VR target FPS (72 / 90 / 120)
    #[arg(long, default_value_t = 90)]
    vr_fps: u32,

    /// VR total bitrate across both eyes in kbps (H.264 up to 1,000,000; H.265/AV1 up to 600,000)
    #[arg(long, default_value_t = 200_000)]
    vr_bitrate: u32,

    /// Enable 10-bit HEVC encoding (effective when --codec h265)
    #[arg(long)]
    bit_depth_10: bool,

    /// Desktop touch input: headset presses become touches (KDE)
    #[arg(long)]
    touch_input: bool,

    /// Enable SSW / ASW half-frame-rate interpolation on headset
    #[arg(long)]
    asw: bool,

    /// Wi-Fi VR: keep the sharp (foveated) region in the centre instead of following the gaze
    #[arg(long)]
    no_stream_live_gaze: bool,

    /// Enable headset-side Super Resolution
    #[arg(long)]
    super_resolution: bool,

    /// VR sharpening intensity (0..100, default 20 for clean detail without micro-shimmer)
    #[arg(long, default_value_t = 20)]
    sharpen_rate: u32,

    /// Desktop sharpening intensity (0..100, official default 0)
    #[arg(long, default_value_t = 0)]
    desktop_sharpen: u32,

    /// Desktop anti-flicker strength (-1..0.5, step 0.01). Higher values soften text edges.
    #[arg(long, alias = "desktop-anti-flicker", allow_negative_numbers = true,
          default_value_t = DEFAULT_DESKTOP_MIPMAP_BIAS, value_parser = parse_desktop_mipmap_bias)]
    desktop_mipmap_bias: f64,

    /// Display gamma (0.5..1.5, official default 1.0)
    #[arg(long, default_value_t = 1.0)]
    gamma: f32,

    /// Color mode (default, vivid, bright, natural)
    #[arg(long, default_value = "default")]
    color_mode: String,

    /// Enable dynamic auto bitrate
    #[arg(long)]
    auto_bitrate: bool,

    /// Disable frame buffering
    #[arg(long)]
    no_frame_buffer: bool,

    /// Show headset performance overlay panel
    #[arg(long)]
    performance_panel: bool,

    /// Disable PC-to-HMD reverse keyboard/mouse sharing (PCH)
    #[arg(long)]
    no_pch: bool,

    /// Do not arm Wayland edge crossing (moving the mouse past a desktop edge into the headset)
    #[arg(long)]
    no_edge_capture: bool,

    /// VR frame source (auto = SteamVR Direct-Mode / Vulkan SHM with 6DoF test scene fallback)
    #[arg(long, value_enum, default_value_t = VrSourceArg::Auto)]
    vr_source: VrSourceArg,

    /// Disable PICO Face Tracking
    #[arg(long)]
    no_face_tracking: bool,

    /// PICO Face Tracking mode (1=Face52, 2=HybridFace+Lips+Eye, 4=Face+Lips, 8=LipsOnly)
    #[arg(long, default_value_t = 2)]
    face_mode: i32,

    /// Disable PICO Eye Tracking
    #[arg(long)]
    no_eye_tracking: bool,

    /// Disable PICO Hand Tracking passthrough (enabled by default for Space Pro / controller-less mode)
    #[arg(long)]
    no_hand_tracking: bool,

    /// Turn off One Euro smoothing of bare hands and their ray in the SteamVR driver
    #[arg(long)]
    no_hand_smoothing: bool,

    /// Turn off the bare-hand gestures in the SteamVR driver (left palm-up pinch for the
    /// Dashboard, steady pinch clicks, fist as grip); the headset's own pinch values are used
    #[arg(long)]
    no_hand_gestures: bool,

    /// Enable lossless DisplayPort Direct Mode (DP-VR: 5176x2804@90Hz via Vulkan DRM Lease, no video encoding)
    #[arg(long)]
    dpvr: bool,

    /// DP-VR clarity mode (1 = 2800x2588, 2 = 4200x3882 AADT, 3 = 5600x5176 ET-AADT)
    #[arg(long, default_value_t = 3)]
    dpvr_clarity: u32,

    /// DP-VR eye panel rotation inside 5176x2800 frame (0 = 90 CW, 1 = 90 CCW, 2 = 0 deg, 3 = 180 deg)
    #[arg(long, default_value_t = 0)]
    dpvr_rotation: u32,

    /// VRChat OSC UDP target for face & eye tracking
    #[arg(long, default_value = "127.0.0.1:9000")]
    osc_target: SocketAddr,

    /// Disable VRChat OSC forwarding
    #[arg(long)]
    no_osc: bool,

    /// While streaming, keep playing audio on the PC's own output too (default: headset only)
    #[arg(long)]
    keep_pc_audio: bool,

    /// While streaming, keep the PC's default microphone (default: use the headset microphone)
    #[arg(long)]
    keep_pc_mic: bool,

    /// Disable automatic USB bulk watcher
    #[arg(long)]
    no_usb: bool,

    /// PICO Connect protocol to speak with headsets
    #[arg(long, value_enum, default_value_t = ProtocolArg::Auto)]
    protocol: ProtocolArg,

    /// Path for the local Unix socket streaming 6DoF + Face/Eye tracking JSON lines
    #[arg(long)]
    vr_ipc_socket: Option<PathBuf>,

    /// Install & register SteamVR Linux OpenVR driver and exit
    #[arg(long)]
    install_steamvr: bool,

    /// Also install optional legacy Vulkan implicit capture layer when used with --install-steamvr
    #[arg(long)]
    with_vk_layer: bool,

    /// Unregister SteamVR Linux OpenVR driver and exit
    #[arg(long)]
    unregister_steamvr: bool,

    /// Print a shell completion script (bash, zsh, fish, nushell, powershell, elvish) and exit
    #[arg(long, value_enum, value_name = "SHELL")]
    completions: Option<CompletionShellArg>,
}

fn generate_completions(shell: CompletionShellArg, out: &mut dyn std::io::Write) {
    let mut cmd = Args::command();
    let bin = cmd.get_name().to_owned();
    match shell {
        CompletionShellArg::Bash => generate(Shell::Bash, &mut cmd, bin, out),
        CompletionShellArg::Zsh => generate(Shell::Zsh, &mut cmd, bin, out),
        CompletionShellArg::Fish => generate(Shell::Fish, &mut cmd, bin, out),
        CompletionShellArg::Powershell => generate(Shell::PowerShell, &mut cmd, bin, out),
        CompletionShellArg::Elvish => generate(Shell::Elvish, &mut cmd, bin, out),
        CompletionShellArg::Nushell => generate(Nushell, &mut cmd, bin, out),
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    pico_connect_linux::desktop::gst_pipeline::run_if_requested();
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "pico_connect_linux=info".into()),
        )
        .init();

    let args = Args::parse();

    if let Some(shell) = args.completions {
        generate_completions(shell, &mut std::io::stdout());
        return Ok(());
    }

    if args.install_steamvr {
        let dp_mode = if args.dpvr {
            args.dpvr_clarity.clamp(1, 3)
        } else {
            0
        };
        let (eff_w, eff_h) = match dp_mode {
            1 => (2800, 2588),
            2 => (4200, 3882),
            3 => (5600, 5176),
            _ => (
                args.vr_width.clamp(320, 8192) & !1,
                args.vr_height.clamp(320, 8192) & !1,
            ),
        };
        let eff_fps = if dp_mode > 0 {
            90
        } else {
            args.vr_fps.clamp(30, 144)
        };
        let _ = write_driver_full_config(eff_w, eff_h, eff_fps, dp_mode, args.dpvr_rotation);
        let msg = install_and_register_steamvr(args.with_vk_layer)?;
        println!("{msg}");
        let st = inspect_steamvr_status();
        println!("Driver dir: {}", st.driver_dir.display());
        println!("Registered: {}", st.driver_registered);
        return Ok(());
    }
    if args.unregister_steamvr {
        let msg = unregister_steamvr()?;
        println!("{msg}");
        return Ok(());
    }

    let face_mode = match args.face_mode {
        1 => FaceTrackingMode::FaceOnly,
        2 => FaceTrackingMode::HybridFaceAndLips,
        4 => FaceTrackingMode::FaceAndLips,
        8 => FaceTrackingMode::LipsOnly,
        _ => FaceTrackingMode::HybridFaceAndLips,
    };

    let cfg = ServerConfig {
        protocol: match args.protocol {
            ProtocolArg::Auto => pico_connect_linux::headset::ProtocolMode::Auto,
            ProtocolArg::Modern => pico_connect_linux::headset::ProtocolMode::Modern,
            ProtocolArg::Connect10 => pico_connect_linux::headset::ProtocolMode::Connect10,
        },
        service_id: format!("xre_{}", &Uuid::new_v4().to_string()[..8]),
        device_id: Uuid::new_v4().to_string(),
        device_name: args.name.unwrap_or_else(default_device_name),
        device_os_type: args.os_type,
        codec: match args.codec {
            CodecArg::H264 => VideoCodecType::KH264,
            CodecArg::H265 => VideoCodecType::KH265,
            CodecArg::Av1 => VideoCodecType::KAv1,
        },
        encoder_backend: match args.encoder {
            EncoderArg::Auto => EncoderBackend::Auto,
            EncoderArg::Nvenc => EncoderBackend::Nvenc,
            EncoderArg::Vaapi => EncoderBackend::Vaapi,
            EncoderArg::Software => EncoderBackend::Software,
        },
        capture_source: match args.capture {
            CaptureArg::Auto => CaptureSource::Auto,
            CaptureArg::X11 => CaptureSource::X11,
            CaptureArg::Screencopy => CaptureSource::Screencopy,
            CaptureArg::Pipewire => CaptureSource::PipeWire,
            CaptureArg::Test => CaptureSource::TestPattern,
        },
        desktop_fps: args.desktop_fps,
        pipewire_hide_cursor: args.pipewire_hide_cursor,
        desktop_bitrate_kbps: args.desktop_bitrate,
        desktop_bitrate_unlock: args.desktop_bitrate_unlock,
        vr_width: args.vr_width,
        vr_height: args.vr_height,
        vr_fps: args.vr_fps,
        vr_bitrate_kbps: args.vr_bitrate,
        vr_resolution_preset: match args.vr_width {
            0..=1800 => "smooth",
            1801..=2050 => "sd",
            2051..=2400 => "hd",
            2401..=2850 => "ultra",
            2851..=3300 => "uhd",
            3301..=3900 => "uhdplus",
            3901..=4750 => "legend",
            _ => "legendplus",
        }
        .to_string(),
        bit_depth_10: args.bit_depth_10,
        desktop_touch: args.touch_input,
        asw_enabled: args.asw,
        stream_live_gaze: !args.no_stream_live_gaze,
        super_resolution: args.super_resolution,
        sharpen_rate: args.sharpen_rate.min(100),
        desktop_sharpen_rate: args.desktop_sharpen.min(100),
        desktop_mipmap_bias: args.desktop_mipmap_bias,
        gamma: if args.gamma.is_finite() {
            args.gamma.clamp(0.5, 1.5)
        } else {
            1.0
        },
        color_mode: args.color_mode,
        auto_bitrate: args.auto_bitrate,
        frame_buffer: !args.no_frame_buffer,
        performance_panel: args.performance_panel,
        pch_enabled: !args.no_pch,
        pch_edge_capture: !args.no_edge_capture,
        pch_edge: pico_connect_linux::desktop::pch_portal::PchEdge::All,
        sync_layout_to_os: true,
        package_type: match args.package {
            PackageArg::DynamicExtension => PackageType::KDynamicExtension,
            PackageArg::Dynamic => PackageType::KDynamic,
            PackageArg::Raw => PackageType::KRaw,
        },
        vr_frame_source: match args.vr_source {
            VrSourceArg::Auto => VrFrameSource::Auto,
            VrSourceArg::Steamvr => VrFrameSource::SteamVrOnly,
            VrSourceArg::Test => VrFrameSource::TestScene,
        },
        enable_face_tracking: !args.no_face_tracking,
        face_tracking_mode: face_mode,
        vrcft_output_mode: VrcftOutputMode::VrcftStandalone,
        vrcft_eye_range_deg: 30.0,
        vrcft_eye_sync: true,
        enable_eye_tracking: !args.no_eye_tracking,
        enable_hand_tracking: !args.no_hand_tracking,
        hand_gestures: HandGestures {
            smoothing: !args.no_hand_smoothing,
            dashboard: !args.no_hand_gestures,
            click_stabilize: !args.no_hand_gestures,
            fist_grip: !args.no_hand_gestures,
        },
        dpvr_mode: args.dpvr,
        dpvr_clarity_mode: args.dpvr_clarity.clamp(1, 3),
        dpvr_color_mode: "default".to_string(),
        dpvr_gamma: 1.0,
        dpvr_rotation: args.dpvr_rotation.min(3),
        osc_enabled: !args.no_osc,
        audio_keep_pc_output: args.keep_pc_audio,
        audio_keep_pc_mic: args.keep_pc_mic,
        osc_target: args.osc_target,
    };

    let ipc_path = args.vr_ipc_socket.unwrap_or_else(|| {
        std::env::var("XDG_RUNTIME_DIR")
            .map(|d| PathBuf::from(d).join("pico-connect-vr.sock"))
            .unwrap_or_else(|_| PathBuf::from("/tmp/pico-connect-vr.sock"))
    });

    let vr_hub = VrTrackingHub::new();
    let status = Arc::new(RwLock::new(RuntimeState::default()));

    let handle = start_server_runtime(
        cfg,
        args.port,
        !args.no_usb,
        Some(ipc_path),
        true,
        vr_hub,
        status,
    )
    .await?;

    let mut terminate = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    tokio::select! {
        signal = tokio::signal::ctrl_c() => signal?,
        _ = terminate.recv() => {},
    }
    info!("shutting down pico-connect-linux");
    handle.stop_and_wait().await;
    Ok(())
}

#[test]
fn desktop_options_accept_negative_bias_and_hide_the_cursor_only_on_request() {
    let defaults = Args::try_parse_from(["pico-connect-linux"]).unwrap();
    assert_eq!(defaults.desktop_mipmap_bias, -0.25);
    assert!(!defaults.pipewire_hide_cursor);
    let args = Args::try_parse_from([
        "pico-connect-linux",
        "--desktop-anti-flicker",
        "-0.831",
        "--pipewire-hide-cursor",
    ])
    .unwrap();
    assert_eq!(args.desktop_mipmap_bias, -0.83);
    assert!(args.pipewire_hide_cursor);

    let parse = |v| Args::try_parse_from(["pico-connect-linux", "--desktop-mipmap-bias", v]);
    assert_eq!(parse("-1").unwrap().desktop_mipmap_bias, -1.0);
    assert_eq!(parse("0.5").unwrap().desktop_mipmap_bias, 0.5);
    for invalid in ["-1.01", "0.51", "NaN", "inf", "bad"] {
        assert!(parse(invalid).is_err(), "{invalid}");
    }
}

#[cfg(test)]
mod completion_tests {
    use super::*;

    #[test]
    fn completions_generate_for_every_shell() {
        let nu = Args::try_parse_from(["pico-connect-linux", "--completions", "nu"]).unwrap();
        assert_eq!(nu.completions, Some(CompletionShellArg::Nushell));
        for shell in CompletionShellArg::value_variants() {
            let mut buf = Vec::new();
            generate_completions(*shell, &mut buf);
            let script = String::from_utf8(buf).unwrap();
            assert!(script.contains("pico-connect-linux"), "{shell:?}");
        }
    }
}

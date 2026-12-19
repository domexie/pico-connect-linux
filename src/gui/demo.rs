//! Fixed sample data for headless snapshots (`--snap`) and `--demo`; never used with a live server.

use pico_connect_linux::discovery::DiscoveredPeer;
use pico_connect_linux::proto::ps_rpc::pico_connect::{DisplayInfo, Resolution};
use pico_connect_linux::runtime::ConnectedPeerInfo;

use crate::state::{Gui, Page};

type Scene = (&'static str, fn(&mut Gui));

pub const SCENES: &[Scene] = &[
    ("overview", |s| s.page = Page::Overview),
    ("waiting", |s| {
        s.st.connected_peer = None;
        s.page = Page::Overview;
    }),
    ("stopped", |s| {
        s.st.connected_peer = None;
        s.st.running = false;
        s.page = Page::Overview;
    }),
    ("stream", |s| s.page = Page::Stream),
    ("dpvr", |s| {
        s.cfg.dpvr_mode = true;
        s.cfg.dpvr_clarity_mode = 3;
        s.page = Page::DpVr;
    }),
    ("desktop", |s| s.page = Page::Desktop),
    ("tracking", |s| s.page = Page::Tracking),
    ("steamvr", |s| s.page = Page::SteamVr),
    ("logs", |s| s.page = Page::Logs),
    ("toast", |s| s.toast("Display list refreshed", true)),
    ("select", |s| {
        s.page = Page::Tracking;
        s.open = Some("face-mode");
    }),
];

pub fn fill(s: &mut Gui) {
    let st = &mut s.st;
    st.running = true;
    st.listening_port = 56137;
    st.connected_peer = Some(ConnectedPeerInfo {
        session_id: 1,
        hmd_name: "swan".into(),
        hmd_model: pico_connect_linux::headset::HeadsetModel::PicoSpacePro,
        protocol: pico_connect_linux::headset::PeerProtocol::Modern,
        hmd_os: "Android".into(),
        peer_addr: "192.168.1.42:54321".into(),
        is_usb: false,
        desktop_streaming: false,
        desktop_display_ids: Vec::new(),
        vr_streaming: true,
    });
    st.discovered_peers = vec![DiscoveredPeer {
        service_id: "pico_7f3a21".into(),
        addr: "192.168.1.42:54321".parse().unwrap(),
        method: "mDNS",
    }];
    st.steamvr_driver_connected = true;
    st.pch_portal_status = String::new();
    let disp = |id: &str, name: &str, x: f32, w: i32, h: i32| DisplayInfo {
        display_id: id.into(),
        display_name: name.into(),
        origin_x: x,
        origin_y: 0.0,
        connected: true,
        current_resolution: Some(Resolution {
            width: w as _,
            height: h as _,
            ..Default::default()
        }),
        ..Default::default()
    };
    st.displays = vec![
        disp("DP-2", "DP-2", 0.0, 2560, 1440),
        disp("HDMI-A-1", "HDMI-A-1", 2560.0, 1920, 1080),
        disp("virtual-1", "Virtual 1", 4480.0, 1920, 1080),
    ];
    st.displays_revision = 1;
    st.logs = [
        "pico-connect-linux 0.2 listening on TCP 56137",
        "mDNS: advertising _pico-connect._tcp",
        "Discovered peer 192.168.1.42:54321 via mDNS",
        "Session 1 established with PICO Space Pro",
        "SteamVR driver connected over IPC",
        "VR stream started: HEVC 3120x3120@90 300 Mbps",
        "Audio routing: default sink -> PICO Headset",
    ]
    .into_iter()
    .map(String::from)
    .collect();

    let vr = &mut s.vr;
    vr.hmd.position = [0.12, 1.64, -0.08];
    vr.ipd = 0.0635;
    vr.hmd_battery_percent = 86;
    vr.clock_offset_us = 420;
    vr.left_controller.trigger = 0.32;
    vr.left_controller.grip = 0.0;
    vr.left_controller.battery_percent = 70;
    vr.left_controller.joystick_x = -0.18;
    vr.right_controller.trigger = 0.0;
    vr.right_controller.grip = 0.9;
    vr.right_controller.battery_percent = 64;
    vr.face.active = true;
    vr.face.weights = (0..52).map(|i| ((i * 37) % 100) as f32 / 140.0).collect();
    vr.eye.active = true;
    vr.eye.left_openness = 0.92;
    vr.eye.right_openness = 0.88;
    vr.eye.left_gaze_2d = [0.58, 0.44];
    vr.eye.right_gaze_2d = [0.62, 0.46];
    vr.hand_tracking_active = false;

    s.steamvr.vrserver_running = true;
    s.steamvr.driver_installed = true;
    s.steamvr.driver_registered = true;
    s.captured = 18342;
    s.cfg.vr_width = 3120;
    s.cfg.vr_height = 3120;
    s.cfg.vr_bitrate_kbps = 300_000;
    s.sync_vr_fields();
    let (d, r) = (s.st.displays.clone(), s.st.displays_revision);
    s.set_displays(d, r);
}

use rune::{El, col, row, text};
use rune_kit::{Button, ButtonVariant, Kit, NumberField, TextInput};

use pico_connect_linux::headset::ProtocolMode;
use pico_connect_linux::media::encoder::{CaptureSource, EncoderBackend};
use pico_connect_linux::proto::ps_rpc::package_config::PackageType;
use pico_connect_linux::proto::ps_rpc::video_codec_config::VideoCodecType;
use pico_connect_linux::session::{DESKTOP_UNLOCKED_MAX_KBPS, DESKTOP_WIFI_MAX_KBPS};
use pico_connect_linux::vr::session::VrFrameSource;

use crate::actions::VrChange;
use crate::state::Gui;
use crate::ui::{group, item, item_block, page, seg, select, slider, switch, tag};

/// Per-eye render presets: (preset id, name, width, height).
pub const VR_PRESETS: [(&str, &str, u32, u32); 9] = [
    ("smooth", "Smooth", 1728, 1728),
    ("sd", "SD", 1920, 1920),
    ("hd", "HD", 2208, 2208),
    ("ultra", "Ultra", 2592, 2592),
    ("uhd", "UHD", 3120, 3120),
    ("uhdplus", "UHD+", 3480, 3480),
    ("legend", "Legend", 4320, 4320),
    ("legendplus", "Legend+", 5184, 5184),
    ("legendplus", "DP Max", 5600, 5176),
];
const REFRESH: [u32; 3] = [72, 90, 120];
const BITRATE_PICKS: [u32; 7] = [100, 150, 300, 500, 600, 800, 1000];
const COLOR_MODES: [(&str, &str, &str); 4] = [
    ("default", "默认", "Default"),
    ("vivid", "鲜艳", "Vivid"),
    ("bright", "明亮", "Bright"),
    ("natural", "自然", "Natural"),
];

pub fn view(s: &Gui, k: &Kit, layer: &mut Vec<El>) -> El {
    let c = &s.cfg;
    let restart = tag(k, s.t("重启服务后生效", "Applies on restart"));
    let live = tag(k, s.t("实时生效", "Live"));

    // ---- Encoding -------------------------------------------------------------------
    // Options the connected headset cannot use are hidden; the saved choice is kept.
    let f = s.features();
    let codecs: &'static [VideoCodecType] = if f.av1 {
        &[
            VideoCodecType::KH264,
            VideoCodecType::KH265,
            VideoCodecType::KAv1,
        ]
    } else {
        &[VideoCodecType::KH264, VideoCodecType::KH265]
    };
    let codec_labels = ["H.264", "HEVC", "AV1"];
    let mut enc_rows = vec![item(
        k,
        s.t("视频编码", "Video codec"),
        seg(
            k,
            &codec_labels[..codecs.len()],
            codecs.iter().position(|x| *x == c.codec),
            move |s, i| {
                s.cfg.codec = codecs[i];
                s.clamp_bitrate();
            },
        ),
    )];
    if c.codec == VideoCodecType::KH265 && f.ten_bit {
        enc_rows.push(item(
            k,
            "10-bit",
            switch(k, c.bit_depth_10, |s| {
                s.cfg.bit_depth_10 = !s.cfg.bit_depth_10
            }),
        ));
    }
    let backends = [
        EncoderBackend::Auto,
        EncoderBackend::Nvenc,
        EncoderBackend::Vaapi,
        EncoderBackend::Software,
    ];
    enc_rows.push(item(
        k,
        s.t("编码器", "Encoder"),
        seg(
            k,
            &[s.t("自动", "Auto"), "NVENC", "VA-API", s.t("CPU", "CPU")],
            backends.iter().position(|x| *x == c.encoder_backend),
            move |s, i| s.cfg.encoder_backend = backends[i],
        ),
    ));
    enc_rows.push(item(
        k,
        s.t("封装格式", "Packet format"),
        select(
            s,
            k,
            layer,
            "packet",
            vec![
                ("ext", "DynamicExtension".into()),
                ("dyn", "Dynamic".into()),
                ("raw", "Raw Annex-B".into()),
            ],
            match c.package_type {
                PackageType::KDynamicExtension => "ext",
                PackageType::KDynamic => "dyn",
                _ => "raw",
            },
            |s, v| {
                s.cfg.package_type = match v {
                    "ext" => PackageType::KDynamicExtension,
                    "dyn" => PackageType::KDynamic,
                    _ => PackageType::KRaw,
                }
            },
        ),
    ));
    let encoding = group(k, s.t("编码", "Encoding"), Some(restart.clone()), enc_rows);

    // ---- VR ---------------------------------------------------------------------------
    let presets = {
        let tile = |i: usize| {
            let (id, name, w, h) = VR_PRESETS[i];
            let on = c.vr_width == w && c.vr_height == h;
            let res = if w == h {
                format!("{w}²")
            } else {
                format!("{w}×{h}")
            };
            col()
                .grow(1.0)
                .min_w(105.0)
                .gap(2.0)
                .px(12.0)
                .py(10.0)
                .radius(9.0)
                .border(1.0, if on { k.c.bg_accent } else { k.c.border_weak })
                .fill(if on {
                    k.c.bg_accent.alpha(0.12)
                } else {
                    k.c.layer_02
                })
                .hover_fill(if on {
                    k.c.bg_accent.alpha(0.16)
                } else {
                    k.c.hover
                })
                .child(text(name).font(k.ty.ui_medium).color(if on {
                    k.c.text_strong
                } else {
                    k.c.text_base
                }))
                .child(text(res).font(k.ty.small).color(k.c.text_muted))
                .on_press(move |s: &mut Gui| s.set_vr_resolution(w, h, Some(id)))
                .key(format!("preset-{i}"))
        };
        let custom = row()
            .gap(8.0)
            .center_y()
            .child(
                NumberField::new(&s.vr_w_field)
                    .on_edit(|s: &mut Gui| &mut s.vr_w_field)
                    .integer()
                    .range(320.0..=8192.0)
                    .step(16.0)
                    .suffix(" W")
                    .on_commit(|s: &mut Gui, v| {
                        if let Some(v) = v {
                            let h = s.cfg.vr_height;
                            s.set_vr_resolution(v as u32, h, None);
                        }
                    })
                    .build(k)
                    .w(110.0)
                    .key("vr-w"),
            )
            .child(text("×").color(k.c.text_faint))
            .child(
                NumberField::new(&s.vr_h_field)
                    .on_edit(|s: &mut Gui| &mut s.vr_h_field)
                    .integer()
                    .range(320.0..=8192.0)
                    .step(16.0)
                    .suffix(" H")
                    .on_commit(|s: &mut Gui, v| {
                        if let Some(v) = v {
                            let w = s.cfg.vr_width;
                            s.set_vr_resolution(w, v as u32, None);
                        }
                    })
                    .build(k)
                    .w(110.0)
                    .key("vr-h"),
            );
        col()
            .w_full()
            .gap(8.0)
            .child(
                row()
                    .w_full()
                    .flex_wrap()
                    .gap(8.0)
                    .children((0..9).map(tile)),
            )
            .child(row().pt(4.0).child(custom))
    };
    let max_mbps = c.max_vr_bitrate_kbps() / 1000;
    let mbps = (c.vr_bitrate_kbps / 1000).clamp(20, max_mbps);
    let picks: Vec<u32> = BITRATE_PICKS
        .iter()
        .copied()
        .filter(|m| *m <= max_mbps)
        .collect();
    let pick_labels: Vec<String> = picks.iter().map(|m| format!("{m}M")).collect();
    let bitrate = col()
        .gap(12.0)
        .items_start()
        .child(slider(
            k,
            "vr-bitrate",
            mbps as f32,
            20.0..=max_mbps as f32,
            10.0,
            format!("{mbps} Mbps"),
            |s, v, _| s.cfg.vr_bitrate_kbps = v as u32 * 1000,
        ))
        .child(seg(
            k,
            &pick_labels,
            picks.iter().position(|m| *m == mbps),
            move |s, i| s.cfg.vr_bitrate_kbps = picks[i] * 1000,
        ));
    let sources = [
        VrFrameSource::Auto,
        VrFrameSource::SteamVrOnly,
        VrFrameSource::TestScene,
    ];
    let vr = group(
        k,
        "VR",
        Some(restart.clone()),
        vec![
            item_block(k, s.t("单眼分辨率", "Per-eye resolution"), None, presets),
            item(
                k,
                s.t("刷新率", "Refresh rate"),
                seg(
                    k,
                    &["72 Hz", "90 Hz", "120 Hz"],
                    REFRESH.iter().position(|f| *f == c.vr_fps),
                    |s, i| {
                        s.cfg.vr_fps = REFRESH[i];
                        s.apply_vr(VrChange::RefreshRate);
                    },
                ),
            ),
            item_block(k, s.t("码率", "Bitrate"), None, bitrate),
            item(
                k,
                s.t("画面来源", "Frame source"),
                seg(
                    k,
                    &[
                        s.t("自动", "Auto"),
                        "SteamVR",
                        s.t("测试场景", "Test scene"),
                    ],
                    sources.iter().position(|x| *x == c.vr_frame_source),
                    move |s, i| s.cfg.vr_frame_source = sources[i],
                ),
            ),
        ],
    );

    // ---- Desktop ----------------------------------------------------------------------
    let capture = [
        ("auto", CaptureSource::Auto, "Auto"),
        ("x11", CaptureSource::X11, "X11"),
        (
            "screencopy",
            CaptureSource::Screencopy,
            "Wayland screencopy",
        ),
        ("pipewire", CaptureSource::PipeWire, "PipeWire"),
        ("test", CaptureSource::TestPattern, ""),
    ];
    let cap_id = capture
        .iter()
        .find(|x| x.1 == c.capture_source)
        .map_or("auto", |x| x.0);
    let desktop = group(
        k,
        s.t("桌面", "Desktop"),
        Some(restart.clone()),
        vec![
            item(
                k,
                s.t("采集方式", "Capture"),
                select(
                    s,
                    k,
                    layer,
                    "capture",
                    capture
                        .iter()
                        .map(|(id, _, l)| {
                            (
                                *id,
                                if l.is_empty() {
                                    s.t("测试画面", "Test pattern").to_owned()
                                } else {
                                    (*l).to_owned()
                                },
                            )
                        })
                        .collect(),
                    cap_id,
                    move |s, v| {
                        if let Some(x) = capture.iter().find(|x| x.0 == v) {
                            s.cfg.capture_source = x.1;
                        }
                    },
                ),
            ),
            item(
                k,
                s.t("PipeWire 嵌入电脑光标", "Embed PC cursor in PipeWire video"),
                switch(k, !c.pipewire_hide_cursor, |s| {
                    s.cfg.pipewire_hide_cursor = !s.cfg.pipewire_hide_cursor;
                }),
            ),
            item(
                k,
                s.t("帧率", "Frame rate"),
                slider(
                    k,
                    "desk-fps",
                    c.desktop_fps as f32,
                    30.0..=120.0,
                    1.0,
                    format!("{} fps", c.desktop_fps),
                    |s, v, _| s.cfg.desktop_fps = v as u32,
                ),
            ),
            item(
                k,
                s.t(
                    "码率解锁（仅 Wi-Fi，最高 300 Mbps）",
                    "Unlock bitrate (Wi-Fi only, up to 300 Mbps)",
                ),
                switch(k, c.desktop_bitrate_unlock, |s| {
                    s.cfg.desktop_bitrate_unlock = !s.cfg.desktop_bitrate_unlock;
                    if !s.cfg.desktop_bitrate_unlock {
                        s.cfg.desktop_bitrate_kbps =
                            s.cfg.desktop_bitrate_kbps.min(DESKTOP_WIFI_MAX_KBPS);
                    }
                }),
            ),
            item(
                k,
                if c.desktop_bitrate_unlock {
                    s.t("码率", "Bitrate")
                } else {
                    s.t("码率上限", "Bitrate limit")
                },
                slider(
                    k,
                    "desk-br",
                    (c.desktop_bitrate_kbps / 1000) as f32,
                    5.0..=if c.desktop_bitrate_unlock {
                        (DESKTOP_UNLOCKED_MAX_KBPS / 1000) as f32
                    } else {
                        (DESKTOP_WIFI_MAX_KBPS / 1000) as f32
                    },
                    1.0,
                    format!("{} Mbps", c.desktop_bitrate_kbps / 1000),
                    |s, v, _| s.cfg.desktop_bitrate_kbps = v as u32 * 1000,
                ),
            ),
        ],
    );

    // ---- Picture (live) ---------------------------------------------------------------
    let live_switch = |on: bool, f: fn(&mut Gui)| {
        switch(k, on, move |s| {
            f(s);
            s.push_config();
        })
    };
    let mut picture_rows = vec![item(
        k,
        s.t("补帧", "Frame interpolation"),
        switch(k, c.asw_enabled, |s| {
            s.cfg.asw_enabled = !s.cfg.asw_enabled;
            s.set_half_frame_rate();
            s.push_config();
        }),
    )];
    // ET-AADT that follows the gaze needs eye tracking and the 20 protocol.
    if f.live_gaze {
        picture_rows.push(item(
            k,
            s.t("注视点串流", "Foveated streaming"),
            switch(k, c.stream_live_gaze, |s| {
                s.cfg.stream_live_gaze = !s.cfg.stream_live_gaze;
                s.apply_stream_live_gaze();
            }),
        ));
    }
    picture_rows.extend([
        item(
            k,
            s.t("超分辨率", "Super resolution"),
            live_switch(c.super_resolution, |s| {
                s.cfg.super_resolution = !s.cfg.super_resolution
            }),
        ),
        item(
            k,
            s.t("动态码率", "Adaptive bitrate"),
            live_switch(c.auto_bitrate, |s| s.cfg.auto_bitrate = !s.cfg.auto_bitrate),
        ),
        item(
            k,
            s.t("帧缓冲", "Frame buffer"),
            live_switch(c.frame_buffer, |s| s.cfg.frame_buffer = !s.cfg.frame_buffer),
        ),
        item(
            k,
            s.t("性能面板", "Performance overlay"),
            live_switch(c.performance_panel, |s| {
                s.cfg.performance_panel = !s.cfg.performance_panel
            }),
        ),
        item(
            k,
            s.t("VR 锐化", "VR sharpening"),
            slider(
                k,
                "sharpen",
                c.sharpen_rate as f32,
                0.0..=100.0,
                1.0,
                format!("{}%", c.sharpen_rate),
                |s, v, done| {
                    s.cfg.sharpen_rate = v as u32;
                    if done {
                        s.push_config();
                    }
                },
            ),
        ),
        item(
            k,
            s.t("桌面锐化", "Desktop sharpening"),
            slider(
                k,
                "dsharpen",
                c.desktop_sharpen_rate as f32,
                0.0..=100.0,
                1.0,
                format!("{}%", c.desktop_sharpen_rate),
                |s, v, done| {
                    s.cfg.desktop_sharpen_rate = v as u32;
                    if done {
                        s.push_config();
                    }
                },
            ),
        ),
        item(
            k,
            s.t("桌面抗闪烁强度", "Desktop anti-flicker strength"),
            slider(
                k,
                "desktop-mipmap-bias",
                c.desktop_mipmap_bias as f32,
                -1.0..=0.5,
                0.01,
                format!("{:.2}", c.desktop_mipmap_bias),
                |s, v, done| {
                    let bias = pico_connect_linux::session::desktop_mipmap_bias(f64::from(v));
                    s.cfg.desktop_mipmap_bias = bias;
                    if done && let Some(h) = &s.core.handle {
                        h.set_desktop_mipmap_bias(bias);
                    }
                },
            ),
        ),
        item(
            k,
            "Gamma",
            slider(
                k,
                "gamma",
                c.gamma,
                0.5..=1.5,
                0.05,
                format!("{:.2}", c.gamma),
                |s, v, done| {
                    s.cfg.gamma = (v * 20.0).round() / 20.0;
                    if done {
                        s.push_config();
                    }
                },
            ),
        ),
        item(
            k,
            s.t("色彩", "Color"),
            seg(
                k,
                &COLOR_MODES.map(|(_, zh, en)| s.t(zh, en)),
                COLOR_MODES.iter().position(|m| m.0 == c.color_mode),
                |s, i| {
                    s.cfg.color_mode = COLOR_MODES[i].0.to_owned();
                    s.push_config();
                },
            ),
        ),
    ]);
    let picture = group(k, s.t("画质", "Picture"), Some(live), picture_rows);

    // ---- Audio ------------------------------------------------------------------------
    let audio = group(
        k,
        s.t("音频", "Audio"),
        None,
        vec![
            item(
                k,
                s.t("电脑扬声器同时播放", "Also play on PC speakers"),
                switch(k, c.audio_keep_pc_output, |s| {
                    s.cfg.audio_keep_pc_output = !s.cfg.audio_keep_pc_output;
                    s.push_audio_routing();
                }),
            ),
            item(
                k,
                s.t("保留电脑麦克风", "Keep PC microphone"),
                switch(k, c.audio_keep_pc_mic, |s| {
                    s.cfg.audio_keep_pc_mic = !s.cfg.audio_keep_pc_mic;
                    s.push_audio_routing();
                }),
            ),
            item(
                k,
                s.t(
                    "头显音频设备（断开后保留）",
                    "Headset audio devices (kept after disconnect)",
                ),
                Button::new(s.t("移除", "Remove"))
                    .variant(ButtonVariant::Ghost)
                    .on_press(|s: &mut Gui| s.remove_headset_audio_devices())
                    .build(k),
            ),
        ],
    );

    // ---- Host -------------------------------------------------------------------------
    let os = ["Windows", "macOS"];
    let host = group(
        k,
        s.t("主机", "Host"),
        Some(restart),
        vec![
            item(
                k,
                s.t("主机名称", "Host name"),
                TextInput::new(&s.host_name)
                    .on_edit(|s: &mut Gui| &mut s.host_name)
                    .on_change(|s: &mut Gui, _| s.cfg.device_name = s.host_name.text.clone())
                    .width(Some(250.0))
                    .build(k)
                    .key("host-name"),
            ),
            item(
                k,
                s.t("系统类型", "Advertised OS"),
                seg(
                    k,
                    &os,
                    os.iter().position(|x| *x == c.device_os_type),
                    move |s, i| s.cfg.device_os_type = os[i].to_owned(),
                ),
            ),
            item(
                k,
                s.t("TCP 端口", "TCP port"),
                NumberField::new(&s.port_field)
                    .on_edit(|s: &mut Gui| &mut s.port_field)
                    .integer()
                    .range(0.0..=65535.0)
                    .placeholder(s.t("自动", "Auto"))
                    .on_change(|s: &mut Gui, v| s.bind_port = v.map_or(0, |v| v as u16))
                    .build(k)
                    .w(120.0)
                    .key("port"),
            ),
            item(
                k,
                s.t("头显协议", "Headset protocol"),
                select(
                    s,
                    k,
                    layer,
                    "protocol",
                    vec![
                        (
                            "auto",
                            s.t("自动（按头显识别）", "Auto (per headset)").to_owned(),
                        ),
                        (
                            "modern",
                            s.t("PICO 互联 20（Space Pro）", "PICO Connect 20 (Space Pro)")
                                .to_owned(),
                        ),
                        (
                            "connect10",
                            s.t(
                                "PICO 互联 10.6（PICO 4 / 4 Ultra）",
                                "PICO Connect 10.6 (PICO 4 / 4 Ultra)",
                            )
                            .to_owned(),
                        ),
                    ],
                    match c.protocol {
                        ProtocolMode::Auto => "auto",
                        ProtocolMode::Modern => "modern",
                        ProtocolMode::Connect10 => "connect10",
                    },
                    |s, v| {
                        s.cfg.protocol = match v {
                            "modern" => ProtocolMode::Modern,
                            "connect10" => ProtocolMode::Connect10,
                            _ => ProtocolMode::Auto,
                        }
                    },
                ),
            ),
            item(
                k,
                s.t("USB 连接", "USB connection"),
                switch(k, s.enable_usb, |s| s.enable_usb = !s.enable_usb),
            ),
        ],
    );

    let actions = row()
        .flex_wrap()
        .gap(10.0)
        .child(
            Button::new(s.t("应用并重启服务", "Apply and restart"))
                .variant(ButtonVariant::Submit)
                .on_press(|s: &mut Gui| s.restart_service())
                .build(k),
        )
        .child(
            Button::new(s.t("同步画质到头显", "Send picture settings"))
                .variant(ButtonVariant::Outline)
                .on_press(|s: &mut Gui| s.push_config_with_toast())
                .build(k),
        );

    page(
        k,
        s.t("串流", "Streaming"),
        Some(actions),
        vec![vr, encoding, desktop, picture, audio, host],
    )
}

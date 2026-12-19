use rune::{Drag, El, Phase, Tx, col, el, row, spacer, text};
use rune_kit::{Button, ButtonVariant, Kit, NumberField};

use pico_connect_linux::desktop::pch_portal::PchEdge;
use pico_connect_linux::runtime::DesktopVideoAction;

use crate::state::Gui;
use crate::ui::{Tone, group, item, mono, muted, page, pill, row_pad, seg, switch};

const EDGES: [PchEdge; 5] = [
    PchEdge::All,
    PchEdge::Right,
    PchEdge::Left,
    PchEdge::Top,
    PchEdge::Bottom,
];
const PREVIEW_W: f32 = 420.0;
const PREVIEW_H: f32 = 170.0;

pub fn view(s: &Gui, k: &Kit) -> El {
    // ---- Edge crossing -----------------------------------------------------------------
    let on = s.cfg.pch_edge_capture;
    let state = if !on {
        pill(k, s.t("未启用", "Off"), Tone::Idle)
    } else if !s.running() {
        pill(
            k,
            s.t("服务启动后生效", "Starts with the service"),
            Tone::Idle,
        )
    } else if s.st.pch_active {
        pill(k, s.t("光标在头显中", "Cursor in headset"), Tone::Good)
    } else if s.edge_armed {
        pill(k, s.t("已就绪", "Armed"), Tone::Busy)
    } else {
        pill(k, s.t("未就绪", "Not armed"), Tone::Bad)
    };
    let edge_labels = [
        s.t("全部", "All"),
        s.t("右", "Right"),
        s.t("左", "Left"),
        s.t("上", "Top"),
        s.t("下", "Bottom"),
    ];
    let mut status = row().w_full().center_y().child(state).child(spacer());
    if on && s.running() && s.edge_armed {
        status = status.child(
            Button::new(s.t("释放光标", "Release cursor"))
                .variant(ButtonVariant::Outline)
                .on_press(|s: &mut Gui| s.release_cursor())
                .build(k),
        );
    }
    let mut edge_rows = vec![
        item(
            k,
            s.t("边缘穿越", "Edge crossing"),
            switch(k, on, |s| {
                let on = !s.cfg.pch_edge_capture;
                s.set_edge_capture(on)
            }),
        ),
        item(
            k,
            s.t("触发边缘", "Trigger edge"),
            seg(
                k,
                &edge_labels,
                EDGES.iter().position(|e| *e == s.cfg.pch_edge),
                |s, i| s.set_edge(EDGES[i]),
            ),
        ),
        row_pad(status),
    ];
    if on && s.running() && !s.st.pch_portal_status.is_empty() {
        edge_rows.push(row_pad(
            mono(k, s.st.pch_portal_status.clone()).w_full().wrap(),
        ));
    }
    let edge = group(
        k,
        s.t("边缘穿越", "Edge crossing"),
        Some(crate::ui::tag(k, "Ctrl+Alt+Esc")),
        edge_rows,
    );

    // ---- Displays ----------------------------------------------------------------------
    // PICO Connect 10.6 headsets have no keyboard & mouse sharing (PCH) or edge crossing.
    let pch = s.features().pch;
    let mut disp_rows = Vec::new();
    if pch {
        disp_rows.push(item(
            k,
            s.t("键鼠共享", "Keyboard & mouse sharing"),
            switch(k, s.cfg.pch_enabled, |s| {
                s.cfg.pch_enabled = !s.cfg.pch_enabled;
                s.push_pch_enabled();
            }),
        ));
    }
    disp_rows.extend([
        item(
            k,
            s.t(
                "触屏输入（扳机 / 捏合按触摸处理）",
                "Touch input (trigger / pinch act as touch)",
            ),
            switch(k, s.cfg.desktop_touch, |s| {
                s.cfg.desktop_touch = !s.cfg.desktop_touch;
                s.push_touch_input();
            }),
        ),
        item(
            k,
            s.t("同步系统显示布局", "Sync system display layout"),
            switch(k, s.cfg.sync_layout_to_os, |s| {
                s.cfg.sync_layout_to_os = !s.cfg.sync_layout_to_os;
                s.push_sync_layout_to_os();
            }),
        ),
        row()
            .w_full()
            .padding(16.0)
            .justify_center()
            .child(layout_preview(s, k)),
    ]);
    for (i, d) in s.displays_edit.iter().enumerate() {
        let (w, h) = d
            .current_resolution
            .as_ref()
            .map_or((1920, 1080), |r| (r.width as u32, r.height as u32));
        let virt = d.display_id.starts_with("virtual-");
        let Some((fx, fy)) = s.origin_fields.get(i) else {
            continue;
        };
        let field = |f: &rune_kit::NumberFieldState, x: bool| {
            NumberField::new(f)
                .on_edit(move |s: &mut Gui| {
                    let p = &mut s.origin_fields[i];
                    if x { &mut p.0 } else { &mut p.1 }
                })
                .integer()
                .step(10.0)
                .prefix(if x { "X " } else { "Y " })
                .on_change(move |s: &mut Gui, v| {
                    if let (Some(v), Some(d)) = (v, s.displays_edit.get_mut(i)) {
                        if x {
                            d.origin_x = v as f32
                        } else {
                            d.origin_y = v as f32
                        }
                    }
                })
                .build(k)
                .w(104.0)
                .key(format!("origin-{i}-{x}"))
        };
        let mut r = row()
            .w_full()
            .flex_wrap()
            .gap(10.0)
            .center_y()
            .child(crate::ui::dot(
                if virt { k.c.bg_accent } else { k.c.text_faint },
                7.0,
            ))
            .child(
                col()
                    .grow(1.0)
                    .min_w(110.0)
                    .gap(2.0)
                    .child(
                        text(d.display_name.clone())
                            .font(k.ty.ui_medium)
                            .color(k.c.text_base),
                    )
                    .child(muted(k, format!("{}   {w}×{h}", d.display_id))),
            )
            .child(field(fx, true))
            .child(field(fy, false));
        if virt {
            let id = d.display_id.clone();
            r = r.child(
                Button::new(s.t("关闭", "Close"))
                    .variant(ButtonVariant::Ghost)
                    .on_press(move |s: &mut Gui| s.close_virtual_display(id.clone()))
                    .build(k),
            );
        }
        if let Some(peer) = &s.st.connected_peer
            && !peer.vr_streaming
            && peer.desktop_display_ids.contains(&d.display_id)
        {
            let session = peer.session_id;
            let mut buttons = row().w_full().flex_wrap().gap(8.0);
            for (action, label) in [
                (
                    DesktopVideoAction::Keyframe,
                    s.t("请求关键帧", "Request keyframe"),
                ),
                (
                    DesktopVideoAction::Rebind,
                    s.t("重协商并请求关键帧", "Rebind + keyframe"),
                ),
                (
                    DesktopVideoAction::Restart,
                    s.t("仅重启本机视频", "Restart local video"),
                ),
                (
                    DesktopVideoAction::Refresh,
                    s.t("完整恢复画面", "Full refresh"),
                ),
            ] {
                if action.supported(peer.protocol, peer.is_usb) {
                    let id = d.display_id.clone();
                    buttons = buttons.child(
                        Button::new(label)
                            .variant(ButtonVariant::Outline)
                            .on_press(move |s: &mut Gui| {
                                s.desktop_video(session, id.clone(), action)
                            })
                            .build(k),
                    );
                }
            }
            r = r.child(buttons);
        }
        disp_rows.push(row_pad(r).key(format!("display-{}", d.display_id)));
    }
    disp_rows.push(row_pad(
        row()
            .w_full()
            .flex_wrap()
            .gap(8.0)
            .child(
                Button::new(s.t("同步到头显", "Send to headset"))
                    .variant(ButtonVariant::Submit)
                    .on_press(|s: &mut Gui| s.sync_layout_to_hmd())
                    .build(k),
            )
            .child(
                Button::new(s.t("应用到桌面", "Apply to desktop"))
                    .variant(ButtonVariant::Outline)
                    .on_press(|s: &mut Gui| s.apply_layout_to_os())
                    .build(k),
            )
            .child(
                Button::new(s.t("重新检测", "Rescan"))
                    .variant(ButtonVariant::Ghost)
                    .on_press(|s: &mut Gui| s.rescan_displays())
                    .build(k),
            )
            .child(
                Button::new(s.t("选择共享的显示器", "Choose shared monitors"))
                    .variant(ButtonVariant::Ghost)
                    .on_press(|s: &mut Gui| s.reselect_monitors())
                    .build(k),
            )
            .child(spacer())
            .child(
                Button::new(s.t("新建虚拟显示器", "New virtual display"))
                    .variant(ButtonVariant::Outline)
                    .on_press(|s: &mut Gui| s.create_virtual_display())
                    .build(k),
            ),
    ));
    let displays = group(k, s.t("显示器", "Displays"), None, disp_rows);

    // ---- Touch pad ---------------------------------------------------------------------
    let pad = col()
        .w_full()
        .h(150.0)
        .radius(10.0)
        .center()
        .gap(6.0)
        .border(
            1.0,
            if s.pad_active {
                k.c.bg_accent
            } else {
                k.c.border_base
            },
        )
        .border_dash(if s.pad_active { 0.0 } else { 5.0 }, 4.0)
        .fill(if s.pad_active {
            k.c.bg_accent.alpha(0.10)
        } else {
            k.c.layer_02
        })
        .child(
            text(
                if s.pad_active {
                    s.t(
                        "拖动移动光标  轻点单击  右键菜单  滚轮滚动",
                        "Drag to move   Tap to click   Right-click   Scroll",
                    )
                } else {
                    s.t("点击接管头显光标", "Click to control the headset cursor")
                }
                .to_owned(),
            )
            .font(k.ty.ui)
            .color(if s.pad_active {
                k.c.text_base
            } else {
                k.c.text_muted
            }),
        )
        .on_drag(|s: &mut Gui, d: &mut Drag, _: &mut Tx| match d.phase {
            Phase::Down => s.pad_last = (0.0, 0.0),
            Phase::Move => {
                if s.pad_active {
                    let (lx, ly) = s.pad_last;
                    s.pad_move(d.dx - lx, d.dy - ly);
                    s.pad_last = (d.dx, d.dy);
                }
            }
            Phase::Up => {
                let moved = d.dx.abs() + d.dy.abs() > 3.0;
                if !s.pad_active {
                    s.set_pad_active(true);
                } else if !moved {
                    s.pad_click(0);
                }
            }
        })
        .on_secondary_press(|s: &mut Gui, _, _: &mut Tx| {
            if s.pad_active {
                s.pad_click(1)
            }
        })
        .on_middle_press(|s: &mut Gui, _| {
            if s.pad_active {
                s.pad_click(2)
            }
        })
        .on_wheel(|s: &mut Gui, e, _| {
            if s.pad_active {
                s.pad_scroll(e.dy);
            }
            s.pad_active
        })
        .key("pad");
    let pad_toggle = Button::new(if s.pad_active {
        s.t("释放 (Esc)", "Release (Esc)")
    } else {
        s.t("接管", "Activate")
    })
    .variant(if s.pad_active {
        ButtonVariant::Outline
    } else {
        ButtonVariant::Ghost
    })
    .on_press(|s: &mut Gui| {
        let a = !s.pad_active;
        s.set_pad_active(a)
    })
    .build(k);
    let touch = group(
        k,
        s.t("触控板", "Touch pad"),
        None,
        vec![
            col()
                .w_full()
                .padding(16.0)
                .gap(12.0)
                .child(pad)
                .child(row().w_full().child(spacer()).child(pad_toggle)),
        ],
    );

    page(
        k,
        s.t("桌面与键鼠", "Desktop & Input"),
        None,
        if pch {
            vec![edge, displays, touch]
        } else {
            vec![displays, touch]
        },
    )
}

/// Scaled map of the desktop with the headset space to its right.
fn layout_preview(s: &Gui, k: &Kit) -> El {
    let size = |d: &pico_connect_linux::proto::ps_rpc::pico_connect::DisplayInfo| {
        d.current_resolution
            .as_ref()
            .map_or((1920.0, 1080.0), |r| (r.width, r.height))
    };
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (0.0f32, 0.0f32, 1920.0f32, 1080.0f32);
    for d in &s.displays_edit {
        let (w, h) = size(d);
        min_x = min_x.min(d.origin_x);
        min_y = min_y.min(d.origin_y);
        max_x = max_x.max(d.origin_x + w);
        max_y = max_y.max(d.origin_y + h);
    }
    let (hmd_x, hmd_w, hmd_h) = (max_x + 120.0, 1600.0, 1080.0);
    let span_x = (hmd_x + hmd_w - min_x).max(1.0);
    let span_y = (max_y.max(hmd_h) - min_y).max(1.0);
    let scale = ((PREVIEW_W - 32.0) / span_x).min((PREVIEW_H - 28.0) / span_y);
    let (ox, oy) = (16.0, 14.0);

    let mut canvas = el()
        .size(PREVIEW_W, PREVIEW_H)
        .radius(10.0)
        .fill(k.c.layer_02);
    for d in &s.displays_edit {
        let (w, h) = size(d);
        let virt = d.display_id.starts_with("virtual-");
        canvas = canvas.child(
            col()
                .absolute(
                    ox + (d.origin_x - min_x) * scale,
                    oy + (d.origin_y - min_y) * scale,
                )
                .size((w * scale).max(24.0), (h * scale).max(18.0))
                .radius(5.0)
                .center()
                .fill(if virt {
                    k.c.bg_accent.alpha(0.22)
                } else {
                    k.c.layer_04
                })
                .border(
                    1.0,
                    if virt {
                        k.c.bg_accent
                    } else {
                        k.c.border_strong
                    },
                )
                .child(
                    text(d.display_name.clone())
                        .font(k.ty.text_xsmall_medium)
                        .color(k.c.text_base),
                )
                .key(format!("pv-{}", d.display_id)),
        );
    }
    canvas.child(
        col()
            .absolute(ox + (hmd_x - min_x) * scale, oy)
            .size((hmd_w * scale).max(40.0), (hmd_h * scale).max(24.0))
            .radius(5.0)
            .center()
            .border(1.0, k.c.bg_accent)
            .border_dash(4.0, 3.0)
            .fill(k.c.bg_accent.alpha(0.08))
            .child(
                text(s.t("头显", "Headset").to_owned())
                    .font(k.ty.text_xsmall_medium)
                    .color(k.c.text_accent),
            )
            .key("pv-hmd"),
    )
}

pub fn on_key(s: &mut Gui, ev: &rune::KeyEvent) -> bool {
    if s.pad_active && ev.key == rune::Key::Escape {
        s.set_pad_active(false);
        return true;
    }
    false
}

# pico-connect-android

**简体中文** | [English](#english)

把安卓手机/平板当作 PICO Connect 的“电脑端”：手机接上实体键盘和鼠标后，可以把手机屏幕投到 PICO 头显，并在应用处于前台时**完全捕获**鼠标和键盘输入，用它们来操作头显。头显不会反向控制手机。

协议实现移植自本仓库的 Linux 版（`src/session.rs`、`src/transport`、`src/discovery`、`src/media/dynamic_packet.rs`、`src/desktop/pch_portal.rs`），只保留桌面串流和键鼠共享（PCH）部分。

## 功能

| 功能 | 说明 |
| :--- | :--- |
| 发现与连接 | UDP 广播（61375/61537/61735）+ mDNS `_picoxrss2._tcp`；监听 TCP 56137，同时主动连接发现的头显 |
| 投屏 | MediaProjection + MediaCodec 硬件编码（H.265 优先，不支持时回退 H.264），`PICODynamicExtension` 封包，响应头显关键帧请求 |
| 声音 | 可选：AudioPlaybackCapture 采集手机播放的声音（48 kHz 立体声 PCM）送到头显 |
| 键鼠控制头显 | 前台时 `requestPointerCapture()` 捕获鼠标（相对移动、5 个按键、滚轮，含触控板），所有按键以 Linux evdev 键码通过 PCH 发送给头显 |
| 释放/重新捕获 | `Ctrl+Alt+Esc` 释放；点击捕获区域或切回应用重新捕获；应用进入后台时自动交还 |

## 使用

1. 安装 APK（Android 10 及以上），手机和头显连同一个 Wi-Fi。
2. 打开应用，点 **启动（投屏）**，允许通知/麦克风（用于采集手机声音）权限，并在系统弹窗中选择**整个屏幕**。拒绝投屏时仍可只用键鼠共享。
3. 在头显上打开 PICO Connect，选择这台手机（默认名称为“<型号> (Android)”）并连接。头显 PICO Connect 设置里的“私密访问（仅限同账号）”需关闭。
4. 头显连接后，回到本应用：鼠标和键盘会被自动捕获并控制头显；在头显中打开桌面串流即可看到手机屏幕。

## 限制

- Home、最近任务、电源等系统键和部分系统级 Meta 组合键无法被应用截获。
- 旋转屏幕后画面会按原方向加黑边；需要时在头显上重新打开串流。
- 不支持虚拟显示器、SteamVR / VR 串流、头显麦克风回传。
- 未经实机验证的部分：本实现基于 Linux 版的协议逆向结果，并用模拟头显的端到端单元测试校验了消息流程，但尚未在真实 PICO 头显上测试。

## 构建

```bash
cd android
./gradlew assembleRelease testDebugUnitTest
```

需要 JDK 17+ 和 Android SDK（compileSdk 35）。APK 位于 `app/build/outputs/apk/`（release 版使用 debug 签名，可直接安装）。

---

## English

Turns an Android phone or tablet into the "PC" side of PICO Connect: with a physical keyboard and mouse attached, it mirrors the screen to a PICO headset and, while the app is in the foreground, **fully captures** the mouse and keyboard to control the headset. The headset never controls the phone.

The protocol is ported from this repository's Linux implementation (desktop streaming and keyboard & mouse sharing / PCH only).

- Discovery: UDP broadcast on 61375/61537/61735 and mDNS `_picoxrss2._tcp`; listens on TCP 56137 and dials discovered headsets.
- Screen: MediaProjection + hardware MediaCodec (H.265, falling back to H.264), `PICODynamicExtension` packets, keyframes on request.
- Audio (optional): AudioPlaybackCapture, 48 kHz stereo PCM.
- Input: pointer capture (relative motion, 5 buttons, wheel, touchpads) and every key as a Linux evdev code via PCH `InputDeviceEvent`s. `Ctrl+Alt+Esc` releases; click the capture area or return to the app to capture again.

Limitations: Home / Recents / Power and some system Meta shortcuts cannot be intercepted; rotation letterboxes the stream until it is restarted; no virtual displays, VR streaming or headset microphone. Verified with a simulated-headset end-to-end test, not yet on a real headset.

Build: `cd android && ./gradlew assembleRelease testDebugUnitTest` (JDK 17+, Android SDK 35).

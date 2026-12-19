# pico-connect-linux

[English](README.md) | **简体中文**

pico-connect-linux 是 PICO 互联（PICO Connect）PC 端的开源 Linux 实现，非官方项目。
主要基于 **PICO Space Pro** 开发与测试，兼容其他支持 PICO 互联的头显。

- 桌面串流，支持虚拟显示器与键鼠共享（PCH）
- SteamVR 串流，支持手柄与手势追踪；裸手手势（左手掌心朝上捏合打开菜单、捏合点击防偏移、握拳当握把）与 One Euro 手部防抖
- 面部与眼动追踪，内置 VRCFaceTracking 输出（适用于 VRChat）
- **DP-VR**：经 DisplayPort 传输无压缩画面，低延迟（PICO Space Pro）
- 中英双语图形界面与命令行服务端

无需登录 PICO 账号，所有通信仅在局域网内进行。

> 如果你在 Linux 上玩 VR，还可以看看我的其他项目：
> [ImmersiveVR](https://github.com/xkeyC/ImmersiveVR)（实时桌面 2D 转 3D）、
> [utk-steamvr](https://github.com/xkeyC/utk-steamvr)（在 Linux 上使用 VIVE UTK 追踪器）。

## 功能状态

| 连接模式 | 功能 | 状态 |
| :--- | :--- | :---: |
| **WiFi** | 桌面串流 | ✅ 正常 |
| **WiFi** | 虚拟显示器 | ✅ 正常 |
| **WiFi** | 键鼠共享（PCH） | ✅ 正常 |
| **WiFi** | VR 串流 & 手势追踪 | ✅ 正常 |
| **WiFi** | VR 注视点串流（眼动追踪） + VR 注视点渲染（SteamVR OpenXR + OpenVR） | ✅ 正常 |
| **WiFi** | SteamVR 手追优化（手势、捏合点击防偏移、防抖；来自 [PICO 手势与串流增强](https://github.com/doxtor6/pico-connect-enhancements)） | ✅ 正常 |
| **WiFi** | 手柄（桌面输入与 SteamVR） | ✅ 正常 |
| **WiFi** | VRCFT 集成协议（面捕 & 眼追） | ✅ 正常 |
| **WiFi** | 音频：头显扬声器与麦克风（串流时电脑音频仅输出到头显，头显麦克风设为默认输入） | ✅ 正常 |
| **USB** | USB 模式相关功能 | ⚠️ 不稳定（不推荐使用） |
| **DP-VR** | DP 传输画面 + WiFi 控制（`5176×2804@90Hz`） | ✅ 正常 |

详细说明：

- [桌面串流、输入与音频](docs/DESKTOP_ZH.md)
- [DP-VR 配置、清晰度档位与调试](docs/DPVR_ZH.md)
- [头显 HDR：行为、实测与测试模式](docs/HDR_ZH.md)

## 系统支持

| | 支持情况 |
| :--- | :--- |
| **桌面环境** | KDE Plasma 6（Wayland，完整支持）、niri、X11（基础支持） |
| **视频编码** | NVIDIA NVENC、VA-API（AMD / Intel）、软件编码 |
| **VR 运行时** | SteamVR（Linux） |
| **DP-VR** | PICO Space Pro；显卡需支持 DisplayPort 1.4 与 DSC；KDE Plasma 6 需应用 KWin 补丁（[`patches/kwin`](patches/kwin/README.md)）；已在 RTX 4090 上验证 |
| **音频** | PipeWire |
| **发行版** | NixOS（提供 flake 与 NixOS 模块）；其他发行版需从源码构建 |

## 安装

### NixOS（推荐）

添加 flake 输入并启用模块：

```nix
# flake.nix
inputs.pico-connect-linux.url = "github:xkeyC/pico-connect-linux";

# configuration.nix（需要把 `inputs` 传给模块）
imports = [ inputs.pico-connect-linux.nixosModules.default ];
programs.pico-connect-linux = {
  enable = true;      # 服务端、图形界面、SteamVR 驱动、防火墙端口与设备权限
  patchKWin = true;   # 仅 KDE Plasma 上使用 DP-VR 时需要
  # cudaSupport：附带 NVIDIA NVRTC，让 NVENC 桌面串流在 GPU 上缩放（非自由软件）。
  # services.xserver.videoDrivers 含 "nvidia" 时默认开启；AMD/Intel 不需要。
};
```

### 预编译包

每个 [release](https://github.com/xkeyC/pico-connect-linux/releases) 都提供 `.deb`（Ubuntu 22.04+、Debian 12+）、`.rpm`（Fedora、openSUSE）、
Arch 的 `.pkg.tar.zst` 和通用 `.tar.gz`（`./install.sh`）；Nix 用户可以用 `.#pico-connect-linux-bin`。详见 [docs/PACKAGING_ZH.md](docs/PACKAGING_ZH.md)。

### 其他发行版（源码构建）

1. 安装构建依赖：Rust（stable）、`protobuf`（protoc）、`gcc`、`pkg-config`、OpenVR 与 Vulkan 头文件、
   FFmpeg、PipeWire、GStreamer（base/good/bad 插件），以及 Wayland、X11、xkbcommon 开发包。
   即使使用默认采集模式，构建服务端和独立 KMS 助手也需要链接 libva（含 libva-drm）、libdrm、libsystemd 和
   GStreamer allocators，测试还需要 GBM。Ubuntu 请安装
   `libva-dev libdrm-dev libsystemd-dev libgstreamer-plugins-base1.0-dev libgbm-dev`。
   实验性 `--capture kms` 运行时另需 `busctl` 和 polkit（`pkexec`）。它直接读取硬件显示输出，而非门户过滤后的画面。
   请只对可信的助手授权，不要以 root 身份运行图形界面。
2. 构建服务端与 SteamVR 驱动：

   ```bash
   git clone https://github.com/xkeyC/pico-connect-linux.git
   cd pico-connect-linux
   cargo build --release
   ./steamvr-driver/build.sh
   ```
3. 添加以下 udev 规则以授予输入设备与头显 USB 设备的访问权限，重新登录后生效：

   ```text
   KERNEL=="uinput", MODE="0660", TAG+="uaccess"
   SUBSYSTEM=="usb", ATTR{idVendor}=="2d40", MODE="0660", TAG+="uaccess"
   ```
   并加载 `uinput` 内核模块。
4. 防火墙放行 TCP `56137`，UDP `5353`、`61375`、`61537`、`61735`。
5. KDE Plasma 上使用 DP-VR 时，需应用 [patches/kwin](patches/kwin/README.md) 中的补丁并重新构建 KWin。

### 首次使用

1. 启动图形界面：`pico-connect-gui`（源码构建时为 `./target/release/pico-connect-gui`）。
2. 在 **SteamVR** 页「安装并注册驱动」一项点击 **安装**（仅需一次）。
3. 在头显中打开 PICO 互联，选择本机，开始桌面或 SteamVR 串流。
   头显 PICO 互联设置中的「**仅允许同一账号连接 / Private Access**」需保持关闭，否则未登录时无法发现主机。

命令行方式：`pico-connect-linux --install-steamvr` 注册驱动，`pico-connect-linux` 启动服务端，
`pico-connect-linux --help` 查看全部选项。DP-VR 配置见 [docs/DPVR_ZH.md](docs/DPVR_ZH.md)。

驱动安装过一次之后，服务端（图形界面或命令行）每次启动、以及每次启动 SteamVR 前，都会自动把它更新到当前版本。
这是因为驱动和服务端版本不一致时，驱动会丢掉所有追踪数据，头显里只能看到一张卡住的首帧画面。
日志提示时请重启 SteamVR。设置 `PICO_NO_DRIVER_AUTO_UPDATE=1` 可以保留已安装的驱动、不自动更新。

### PICO 4 / PICO 4 Ultra

运行 PICO 互联 10.6 的头显（PICO 4、PICO 4 Ultra）通过 Wi-Fi 连接时会自动识别。需要手动指定时，用 GUI 的 **头显协议** 或 `--protocol`。参阅 [协议说明](docs/PICO4_WIFI_ZH.md) 和 [桌面测试说明](docs/DESKTOP_TESTS_ZH.md)。

## 开发与贡献

```bash
nix develop                 # 或手动安装上文列出的构建依赖
cargo build --release
./steamvr-driver/build.sh   # SteamVR 驱动（C++）
cargo test
```

- `src/`：服务端与图形界面（Rust）；`steamvr-driver/`：SteamVR 驱动（C++/Vulkan）；
  `proto/`：协议定义；`docs/`：功能文档；`patches/`：合成器补丁。
- 桌面环境相关逻辑通过抽象接口实现（`src/desktop/backend.rs`、`src/desktop/pointer.rs`），
  新增桌面环境支持时实现对应接口即可。
- 欢迎提交 Issue 与 Pull Request。任何改动不得破坏已有功能与已支持的环境；请尽量补充测试，运行日志使用英文。

## 致谢

- **PICO**：感谢 PICO 的头显与 PICO 互联平台，本项目与之互通。
- **[PICO 手势与串流增强](https://github.com/doxtor6/pico-connect-enhancements)**（MIT）：SteamVR 驱动中的裸手手势、
  捏合点击防偏移与 One Euro 手部防抖移植自它的 `hand/` 代码（[`steamvr-driver/hand_gestures.h`](steamvr-driver/hand_gestures.h)）。
- **[ALVR](https://github.com/alvr-org/ALVR)**：它的 SteamVR 驱动与 Vulkan 采集层为在 Linux 上串流 SteamVR 指明了路，
  本项目的画面采集与提交时序沿用了它的做法。
- **[Monado](https://monado.freedesktop.org/)**：感谢它为 Linux 构建开源 XR 生态。
- **[Wayland](https://wayland.freedesktop.org/)** 以及各协议、门户与合成器的开发者（DRM 租用、ScreenCast 与
  InputCapture 门户、KDE KWin、wlroots、niri），DP-VR、桌面采集与边缘穿越都建立在它们之上。
- **Valve** 的 OpenVR 与 SteamVR，以及 **[VRCFaceTracking](https://github.com/benaclejames/VRCFaceTracking)**
  提供的 VRChat 面捕协议。

## 开源协议与免责声明

本项目采用 **GNU Affero General Public License v3.0 or later (`AGPL-3.0-or-later`)** 开源协议，详见 [LICENSE](LICENSE) 及补充声明 [NOTICE](NOTICE)。

> **免责声明**：本项目**不是** PICO 官方程序，也未获得 PICO 官方的认可、授权或支持，仅作为 Linux 桌面环境下的独立替代方案提供。PICO 相关的软件、硬件、商标及相关产品的全部权利均归 PICO 官方主体所有。本软件按“现状”（AS IS）提供，不附带任何形式的担保。

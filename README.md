# pico-connect-linux

**English** | [简体中文](README_ZH.md)

pico-connect-linux is an open-source, unofficial Linux implementation of the PICO Connect PC application.
It is developed and tested primarily on **PICO Space Pro** and is compatible with other headsets that support PICO Connect.

- Desktop streaming with virtual displays and keyboard & mouse sharing (PCH)
- SteamVR streaming with controllers and hand tracking, with bare-hand gestures (left palm-up pinch opens the
  Dashboard, steady pinch clicks, fist as grip) and One Euro hand smoothing
- Face and eye tracking with built-in VRCFaceTracking output (for VRChat)
- **DP-VR**: uncompressed, low-latency video over DisplayPort (PICO Space Pro)
- Bilingual (English / Chinese) GUI and a command-line server

No PICO account sign-in is required; all communication stays on the local network.

> If you play VR on Linux, you may also like my other projects:
> [ImmersiveVR](https://github.com/xkeyC/ImmersiveVR) (real-time 2D-to-3D for the desktop) and
> [utk-steamvr](https://github.com/xkeyC/utk-steamvr) (VIVE Ultimate Trackers on Linux).

## Feature Support

| Connection Mode | Feature | Status |
| :--- | :--- | :---: |
| **WiFi** | Desktop Streaming | ✅ Working |
| **WiFi** | Virtual Displays | ✅ Working |
| **WiFi** | Keyboard & Mouse Sharing (PCH) | ✅ Working |
| **WiFi** | VR Streaming & Hand Tracking | ✅ Working |
| **WiFi** | VR Foveated Streaming (eye-tracked) + VR Foveated Rendering (SteamVR OpenXR + OpenVR) | ✅ Working |
| **WiFi** | SteamVR Hand Tracking Enhancements (gestures, steady pinch clicks, smoothing; from [PICO Enhancements](https://github.com/doxtor6/pico-connect-enhancements)) | ✅ Working |
| **WiFi** | Controllers (desktop input & SteamVR) | ✅ Working |
| **WiFi** | Built-in VRCFT Protocol (Face & Eye Tracking) | ✅ Working |
| **WiFi** | Audio: headset speaker & microphone (PC audio is output only to the headset while streaming; the headset microphone becomes the default input) | ✅ Working |
| **USB** | USB Mode Features | ⚠️ Unstable (not recommended) |
| **DP-VR** | DisplayPort Video with WiFi Controller (`5176×2804@90Hz`) | ✅ Working |

Documentation:

- [Desktop streaming, input & audio](docs/DESKTOP.md)
- [DP-VR configuration, clarity modes & debugging](docs/DPVR.md)
- [HDR on the headset: behaviour, measurements & test mode](docs/HDR.md)

## System Support

| | Supported |
| :--- | :--- |
| **Desktop environment** | KDE Plasma 6 (Wayland, full support), niri, X11 (basic support) |
| **Video encoding** | NVIDIA NVENC, VA-API (AMD / Intel), software encoding |
| **VR runtime** | SteamVR (Linux) |
| **DP-VR** | PICO Space Pro; GPU with DisplayPort 1.4 and DSC; KDE Plasma 6 requires the KWin patch ([`patches/kwin`](patches/kwin/README.md)); verified on RTX 4090 |
| **Audio** | PipeWire |
| **Distributions** | NixOS (flake and NixOS module); other distributions build from source |

## Installation

### NixOS (recommended)

Add the flake input and enable the module:

```nix
# flake.nix
inputs.pico-connect-linux.url = "github:xkeyC/pico-connect-linux";

# configuration.nix (with `inputs` passed to your modules)
imports = [ inputs.pico-connect-linux.nixosModules.default ];
programs.pico-connect-linux = {
  enable = true;      # server, GUI, SteamVR driver, firewall ports and device permissions
  patchKWin = true;   # required only for DP-VR on KDE Plasma
  # cudaSupport: NVIDIA NVRTC for GPU scaling of NVENC desktop streams (unfree).
  # On by default when services.xserver.videoDrivers includes "nvidia"; AMD/Intel do not need it.
};
```

### Prebuilt packages

Each [release](https://github.com/xkeyC/pico-connect-linux/releases) has a `.deb` (Ubuntu 22.04+, Debian 12+), an `.rpm`
(Fedora, openSUSE), an Arch `.pkg.tar.zst` and a generic `.tar.gz` (`./install.sh`); Nix users can use
`.#pico-connect-linux-bin`. See [docs/PACKAGING.md](docs/PACKAGING.md).

### Other distributions (build from source)

1. Install the build dependencies: Rust (stable), `protobuf` (protoc), `gcc`, `pkg-config`, OpenVR and Vulkan headers,
   FFmpeg, PipeWire, GStreamer (base/good/bad plugins), and the Wayland, X11 and xkbcommon development packages.
   The server and standalone KMS helper also link against libva (including libva-drm), libdrm, libsystemd and
   GStreamer allocators, even if you use the default capture mode. Tests also link GBM. On Ubuntu install
   `libva-dev libdrm-dev libsystemd-dev libgstreamer-plugins-base1.0-dev libgbm-dev`.
   Experimental `--capture kms` also needs `busctl` and polkit (`pkexec`) at runtime. It reads raw display
   scanout, not the portal-filtered video. Only authorize a trusted helper; do not run the GUI as root.
2. Build the server and the SteamVR driver:

   ```bash
   git clone https://github.com/xkeyC/pico-connect-linux.git
   cd pico-connect-linux
   cargo build --release
   ./steamvr-driver/build.sh
   ```
3. Grant access to input devices and the headset's USB device with the following udev rules (effective after re-login):

   ```text
   KERNEL=="uinput", MODE="0660", TAG+="uaccess"
   SUBSYSTEM=="usb", ATTR{idVendor}=="2d40", MODE="0660", TAG+="uaccess"
   ```
   and load the `uinput` kernel module.
4. Allow TCP `56137` and UDP `5353`, `61375`, `61537`, `61735` through the firewall.
5. For DP-VR on KDE Plasma, apply the patch in [patches/kwin](patches/kwin/README.md) and rebuild KWin.

### First Use

1. Start the GUI: `pico-connect-gui` (`./target/release/pico-connect-gui` when built from source).
2. On the **SteamVR** page, click **Install** next to *Install and register driver* (required once).
3. On the headset, open PICO Connect, select this PC and start desktop or SteamVR streaming.
   **"Private Access (same account only)"** in the headset's PICO Connect settings must stay disabled; otherwise the
   PC cannot be discovered without signing in.

Command line: `pico-connect-linux --install-steamvr` registers the driver, `pico-connect-linux` starts the server, and
`pico-connect-linux --help` lists all options. DP-VR configuration: [docs/DPVR.md](docs/DPVR.md).

Once installed, the SteamVR driver is updated automatically whenever the server (GUI or command line) starts or
launches SteamVR, because a driver from another build drops every tracking packet and the headset then shows only a
frozen first frame. Restart SteamVR when the log says so. Set `PICO_NO_DRIVER_AUTO_UPDATE=1` to keep the installed
driver.

### PICO 4 and PICO 4 Ultra

Headsets on PICO Connect 10.6 (PICO 4, PICO 4 Ultra) are detected automatically over Wi-Fi. To force a protocol, use **Headset protocol** in the GUI or `--protocol`. See the [protocol notes (Chinese)](docs/PICO4_WIFI_ZH.md) and [desktop tests](docs/DESKTOP_TESTS_ZH.md).

## Development & Contributing

```bash
nix develop                 # or install the build dependencies listed above
cargo build --release
./steamvr-driver/build.sh   # SteamVR driver (C++)
cargo test
```

- `src/` — server and GUI (Rust); `steamvr-driver/` — SteamVR driver (C++/Vulkan);
  `proto/` — protocol definitions; `docs/` — feature documentation; `patches/` — compositor patches.
- Desktop-environment-specific logic is implemented behind abstract interfaces (`src/desktop/backend.rs`,
  `src/desktop/pointer.rs`); support for a new desktop environment is added by implementing them.
- Issues and pull requests are welcome. A change must not break any existing feature or supported environment;
  please add tests where possible and keep runtime log messages in English.

## Acknowledgements

- **PICO**: for the headsets and the PICO Connect platform this project interoperates with.
- **[PICO Enhancements](https://github.com/doxtor6/pico-connect-enhancements)** (MIT): the bare-hand
  gestures, pinch click stabilisation and One Euro hand smoothing in the SteamVR driver are adapted from its
  `hand/` code ([`steamvr-driver/hand_gestures.h`](steamvr-driver/hand_gestures.h)).
- **[ALVR](https://github.com/alvr-org/ALVR)**: its SteamVR driver and Vulkan capture layer showed how to stream
  SteamVR on Linux; the frame capture and present timing here follow its approach.
- **[Monado](https://monado.freedesktop.org/)**: for building the open-source XR stack on Linux.
- **[Wayland](https://wayland.freedesktop.org/)** and the protocol, portal and compositor developers
  (DRM leasing, ScreenCast and InputCapture portals, KDE KWin, wlroots and niri), which make DP-VR, desktop
  capture and edge crossing possible.
- **Valve** for OpenVR and SteamVR, and **[VRCFaceTracking](https://github.com/benaclejames/VRCFaceTracking)**
  for the face tracking protocol used with VRChat.

## License & Disclaimer

This project is licensed under the **GNU Affero General Public License v3.0 or later (`AGPL-3.0-or-later`)** — see [LICENSE](LICENSE) and [NOTICE](NOTICE) for details.

> **Disclaimer**: This project is **NOT** an official PICO application and is **NOT** affiliated with, endorsed, authorized, or supported by PICO. It is provided solely as an independent alternative for Linux desktop environments. All PICO software, hardware, trademarks, and related products belong exclusively to their respective official PICO entities. This software is provided "AS IS", without warranty of any kind.

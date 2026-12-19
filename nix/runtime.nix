# Runtime environment shared by the source build (flake.nix) and the release-tarball wrapper
# (pico-connect-linux-bin.nix): libraries loaded with dlopen, GStreamer plugins, external tools.
{ pkgs, cudaSupport ? false }:
let
  inherit (pkgs) lib;
in
rec {
  # KMS links these directly; the helper runs under pkexec without the
  # GUI's wrapper environment and needs its own RPATH.
  kmsLibs = with pkgs; [ libva libdrm systemd ];

  # winit / wgpu open these at runtime.
  guiLibs = with pkgs; [
    libGL
    libxkbcommon
    wayland
    libx11
    libxcursor
    libxi
    libxrandr
    fontconfig
    vulkan-loader
  ];

  # `cudaSupport`: put NVIDIA's NVRTC (unfree, CUDA) on the library path so GStreamer's nvcodec
  # registers its CUDA kernels (`cudaconvertscale`, ...) and NVENC streams can scale on the GPU.
  # Without it NVIDIA still encodes on the GPU; only the system-memory fallback scales on the CPU.
  cudaLibs = lib.optionals cudaSupport [ pkgs.cudaPackages.cuda_nvrtc ];

  runtimeBins = with pkgs; [
    systemd # busctl: verify the current Mutter layout before authorizing KMS.
    wf-recorder
    bubblewrap
    ffmpeg-full
    pipewire
    pulseaudio
    xdg-utils
    procps
    gst_all_1.gstreamer
  ];

  # Core elements (queue, fdsink, ...) live in gstreamer's `out` output; the default output is `bin`.
  gstPluginPath = lib.makeSearchPath "lib/gstreamer-1.0" (with pkgs; [
    pipewire
    gst_all_1.gstreamer.out
    gst_all_1.gst-plugins-base
    gst_all_1.gst-plugins-good
    gst_all_1.gst-plugins-bad
  ]);

  # `wrapProgram` arguments for both binaries; `driverDir` holds the SteamVR driver `.so` files.
  wrapperArgs = driverDir: [
    "--set" "PICO_CONNECT_DRIVER_DIR" driverDir
    "--set" "PICO_CONNECT_CJK_FONT" "${pkgs.wqy_microhei}/share/fonts/truetype/wqy-microhei.ttc"
    "--prefix" "GST_PLUGIN_SYSTEM_PATH_1_0" ":" gstPluginPath
    "--prefix" "LD_LIBRARY_PATH" ":" "/run/opengl-driver/lib:${lib.makeLibraryPath (guiLibs ++ cudaLibs)}"
    "--prefix" "PATH" ":" (lib.makeBinPath runtimeBins)
  ];

  desktopItem = pkgs.makeDesktopItem {
    name = "pico-connect-gui";
    desktopName = "PICO Connect Linux";
    genericName = "VR & Desktop Streaming Host";
    comment = "Linux PICO Connect (v20.6.7) Desktop, SteamVR Direct-Mode, DP-VR & Face/Eye Tracking";
    exec = "pico-connect-gui";
    icon = "video-display";
    categories = [ "Game" "Utility" "Network" ];
  };
}

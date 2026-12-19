{
  description = "Open-source PICO Connect (v20.6.7) for Linux — primarily built for PICO Space Pro (DP-VR Direct Mode, SteamVR, Hand/Face/Eye Tracking, Wayland PCH & GUI)";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
  };

  outputs = { self, nixpkgs }:
    let
      system = "x86_64-linux";
      pkgs = import nixpkgs {
        inherit system;
        config.allowUnfree = true;
      };

      mkPicoConnect = pkgs': { cudaSupport ? false }:
        let
          lib = pkgs'.lib;
          runtime = import ./nix/runtime.nix { pkgs = pkgs'; inherit cudaSupport; };
          inherit (runtime) guiLibs desktopItem;
          src = lib.cleanSourceWith {
            src = ./.;
            filter = path: type:
              let
                base = baseNameOf (toString path);
                rel = lib.removePrefix (toString ./. + "/") (toString path);
              in
              !(base == "target"
                || base == ".git"
                || rel == "steamvr-driver/build"
                || lib.hasPrefix "steamvr-driver/build/" rel);
          };
        in
        pkgs'.rustPlatform.buildRustPackage {
          pname = "pico-connect-linux";
          version = "0.0.1";

          inherit src;

          cargoLock = {
            lockFile = ./Cargo.lock;
            # The GUI's Rune crates are git dependencies pinned to one revision in Cargo.lock.
            allowBuiltinFetchGit = true;
          };

          # rune-text embeds Rune's default fonts by a path relative to the `rune` crate in the Rune
          # repository (`../../../rune/assets`); recreate that sibling in the vendored crates.
          preBuild = ''
            vendor="$NIX_BUILD_TOP/cargo-vendor-dir"
            chmod u+w "$vendor"
            ln -sfn "$vendor/rune-0.0.1" "$vendor/rune"
          '';

          nativeBuildInputs = with pkgs'; [
            protobuf
            pkg-config
            makeWrapper
          ];

          buildInputs = guiLibs ++ runtime.kmsLibs ++ (with pkgs'; [
            openvr
            vulkan-headers
            libusb1
            # The encoder pipeline helper (`--gst-pipeline`) links GStreamer.
            gst_all_1.gstreamer
            gst_all_1.gst-plugins-base
          ]);

          PROTOC = "${pkgs'.protobuf}/bin/protoc";

          # Build C++ SteamVR OpenVR Direct-Mode + DP-VR driver & optional Vulkan capture layer
          postBuild = ''
            OPENVR_INCLUDE="${pkgs'.openvr}/include/openvr" \
            VULKAN_INCLUDE="${pkgs'.vulkan-headers}/include" \
            bash ./steamvr-driver/build.sh
          '';

          # Network/loopback tests are verified via `cargo test`; skip sandbox-sensitive E2E in Nix build
          doCheck = false;

          postInstall = ''
            mkdir -p $out/share/pico-connect-linux $out/share/applications
            install -m755 steamvr-driver/build/driver_pico_linux.so $out/share/pico-connect-linux/
            install -m755 steamvr-driver/build/libpico_vulkan_layer.so $out/share/pico-connect-linux/
            cp ${desktopItem}/share/applications/*.desktop $out/share/applications/

            for bin in pico-connect-linux pico-connect-gui; do
              wrapProgram "$out/bin/$bin" ${lib.escapeShellArgs (runtime.wrapperArgs "${placeholder "out"}/share/pico-connect-linux")}
            done
          '';

          meta = with lib; {
            description = "Open-source PICO Connect (v20.6.7) for Linux — DP-VR Direct Mode, SteamVR, Hand/Face/Eye Tracking & GUI";
            license = licenses.agpl3Plus;
            platforms = [ "x86_64-linux" ];
            mainProgram = "pico-connect-gui";
          };
        };

      inherit (import ./nix/runtime.nix { inherit pkgs; }) guiLibs kmsLibs;
      mkDevShell = extraLibs: pkgs.mkShell {
        packages = with pkgs; [
          rustc
          cargo
          rustfmt
          clippy
          gcc
          pkg-config
          protobuf
          openvr
          vulkan-headers
          vulkan-loader
          wf-recorder
          bubblewrap
          ffmpeg-full
          pipewire
          gst_all_1.gstreamer
          gst_all_1.gst-plugins-base
          gst_all_1.gst-plugins-good
          gst_all_1.gst-plugins-bad
          gst_all_1.gst-plugins-ugly
          gst_all_1.gst-libav
          libusb1
          libgbm # Hardware-gated KMS tests still link GBM.
          noto-fonts-cjk-sans-static
          wqy_microhei
        ] ++ guiLibs ++ kmsLibs;

        PROTOC = "${pkgs.protobuf}/bin/protoc";
        OPENVR_INCLUDE = "${pkgs.openvr}/include/openvr";
        VULKAN_INCLUDE = "${pkgs.vulkan-headers}/include";
        LD_LIBRARY_PATH = pkgs.lib.makeLibraryPath (guiLibs ++ extraLibs);
      };
      mkKWinPicoDrmLease = pkgs': pkgs'.kdePackages.kwin.overrideAttrs (old: {
        patches = (old.patches or [ ]) ++ [ ./patches/kwin/kwin-pico-drm-lease.patch ];
      });
    in
    {
      packages.${system} = rec {
        pico-connect-linux = mkPicoConnect pkgs { };
        # With NVIDIA CUDA (NVRTC) for GPU scaling in NVENC desktop streams.
        pico-connect-linux-cuda = mkPicoConnect pkgs { cudaSupport = true; };
        default = pico-connect-linux;
        # Prebuilt GitHub release (nix/release.json), patched and wrapped like the source build.
        pico-connect-linux-bin = pkgs.callPackage ./nix/pico-connect-linux-bin.nix { };
        pico-connect-linux-bin-cuda = pkgs.callPackage ./nix/pico-connect-linux-bin.nix { cudaSupport = true; };
        # KWin with the PICO DP-VR DRM-lease patch (see patches/kwin/README.md).
        kwin-pico-drm-lease = mkKWinPicoDrmLease pkgs;
      };

      nixosModules.default = { config, lib, pkgs, ... }:
        let
          cfg = config.programs.pico-connect-linux;
        in
        {
          options.programs.pico-connect-linux = {
            enable = lib.mkEnableOption "PICO Connect Linux server, GUI & SteamVR Direct-Mode driver";

            cudaSupport = lib.mkOption {
              type = lib.types.bool;
              default = lib.elem "nvidia" config.services.xserver.videoDrivers;
              defaultText = lib.literalExpression ''lib.elem "nvidia" config.services.xserver.videoDrivers'';
              description = ''
                Ship NVIDIA's NVRTC (CUDA, unfree) so NVENC desktop streams can scale on the GPU.
                Not needed on AMD/Intel. Requires `nixpkgs.config.allowUnfree`.
              '';
            };

            package = lib.mkOption {
              type = lib.types.package;
              default = mkPicoConnect pkgs { inherit (cfg) cudaSupport; };
              defaultText = lib.literalMD "pico-connect-linux built with `cudaSupport`";
              description = "The pico-connect-linux package to install.";
            };

            openFirewall = lib.mkOption {
              type = lib.types.bool;
              default = true;
              description = "Open TCP service port and UDP discovery/mDNS ports in the NixOS firewall.";
            };

            tcpPort = lib.mkOption {
              type = lib.types.port;
              default = 56137;
              description = "Default TCP service port advertised to PICO headsets (must match CLI --port / GUI bind port).";
            };

            patchKWin = lib.mkOption {
              type = lib.types.bool;
              default = false;
              description = ''
                Run a KWin built with patches/kwin/kwin-pico-drm-lease.patch so DP-VR can lease the PICO
                DisplayPort output (its EDID is not marked non-desktop). Only the kwin_wayland compositor
                binary is swapped (via its cap_sys_nice wrapper); the rest of Plasma keeps the stock KWin.
              '';
            };

            enableUdevRules = lib.mkOption {
              type = lib.types.bool;
              default = true;
              description = "Grant uaccess permissions for PICO USB bulk devices (VID 2d40 / 05c6:9101-9102) and /dev/uinput.";
            };
          };

          config = lib.mkIf cfg.enable {
            environment.systemPackages = [ cfg.package ];

            security.wrappers.kwin_wayland.source =
              lib.mkIf cfg.patchKWin (lib.mkForce "${mkKWinPicoDrmLease pkgs}/bin/kwin_wayland");

            networking.firewall = lib.mkIf cfg.openFirewall {
              allowedTCPPorts = [ cfg.tcpPort ];
              # 5353: mDNS (_picoxrss2._tcp), 61375/61537/61735: PICO UDP broadcast discovery
              allowedUDPPorts = [ 5353 61375 61537 61735 ];
            };

            boot.kernelModules = lib.mkIf cfg.enableUdevRules [ "uinput" ];

            services.udev.extraRules = lib.mkIf cfg.enableUdevRules ''
              # PICO XR headsets (USB bulk streaming & DP-VR tracking/audio)
              SUBSYSTEM=="usb", ATTR{idVendor}=="2d40", MODE="0660", TAG+="uaccess"
              SUBSYSTEM=="usb", ATTR{idVendor}=="05c6", ATTR{idProduct}=="9101", MODE="0660", TAG+="uaccess"
              SUBSYSTEM=="usb", ATTR{idVendor}=="05c6", ATTR{idProduct}=="9102", MODE="0660", TAG+="uaccess"
              # Virtual mouse/keyboard injection for desktop streaming
              KERNEL=="uinput", MODE="0660", TAG+="uaccess"
            '';
          };
        };

      devShells.${system} = rec {
        default = mkDevShell [ ];
        # NVIDIA: NVRTC on the library path, as in `pico-connect-linux-cuda`.
        cuda = mkDevShell [ pkgs.cudaPackages.cuda_nvrtc ];
      };
    };
}

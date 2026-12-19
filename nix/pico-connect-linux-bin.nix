# pico-connect-linux from a GitHub release tarball (the same build the .deb/.rpm/Arch packages
# ship), patched for Nix and wrapped like the source build. No Rust toolchain needed.
#
# Pinned by nix/release.json; refresh with `nix/update-release.sh <version>`.
# `tarball` overrides the download, e.g. to test a locally built dist/*.tar.gz.
{
  lib,
  stdenv,
  pkgs,
  fetchurl,
  autoPatchelfHook,
  makeWrapper,
  gst_all_1,
  libxkbcommon,
  cudaSupport ? false,
  tarball ? null,
}:
let
  release = lib.importJSON ./release.json;
  runtime = import ./runtime.nix { inherit pkgs cudaSupport; };
in
stdenv.mkDerivation (finalAttrs: {
  pname = "pico-connect-linux-bin";
  inherit (release) version;

  src =
    if tarball != null then
      tarball
    else
      fetchurl {
        url = "https://github.com/xkeyC/pico-connect-linux/releases/download/v${finalAttrs.version}/pico-connect-linux-${finalAttrs.version}-x86_64.tar.gz";
        inherit (release) hash;
      };

  nativeBuildInputs = [
    autoPatchelfHook
    makeWrapper
  ];

  # DT_NEEDED of the binaries and driver libraries.
  buildInputs = [
    stdenv.cc.cc.lib
    gst_all_1.gstreamer
    gst_all_1.gst-plugins-base
    libxkbcommon
  ] ++ runtime.kmsLibs;

  dontConfigure = true;
  dontBuild = true;

  installPhase = ''
    runHook preInstall

    install -Dm755 -t $out/bin bin/pico-connect-linux bin/pico-connect-gui
    # Older pinned tarballs predate optional KMS capture.
    if [ -f bin/pico-kms-helper ]; then
      install -Dm755 -t $out/bin bin/pico-kms-helper
    fi
    install -Dm755 -t $out/lib/pico-connect-linux lib/pico-connect-linux/*.so
    # services.udev.packages = [ this ] picks these up.
    install -Dm644 -t $out/lib/udev/rules.d lib/udev/rules.d/*.rules
    install -Dm644 -t $out/share/doc/pico-connect-linux share/doc/pico-connect-linux/*
    install -Dm644 -t $out/share/licenses/pico-connect-linux share/licenses/pico-connect-linux/*
    install -Dm644 -t $out/share/applications ${runtime.desktopItem}/share/applications/*.desktop

    runHook postInstall
  '';

  postFixup = ''
    for bin in pico-connect-linux pico-connect-gui; do
      wrapProgram "$out/bin/$bin" ${lib.escapeShellArgs (runtime.wrapperArgs "${placeholder "out"}/lib/pico-connect-linux")}
    done
  '';

  meta = {
    description = "Open-source PICO Connect for Linux (prebuilt release) — DP-VR Direct Mode, SteamVR, Hand/Face/Eye Tracking & GUI";
    homepage = "https://github.com/xkeyC/pico-connect-linux";
    license = lib.licenses.agpl3Plus;
    sourceProvenance = [ lib.sourceTypes.binaryNativeCode ];
    platforms = [ "x86_64-linux" ];
    mainProgram = "pico-connect-gui";
  };
})

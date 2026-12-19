#!/usr/bin/env bash
# Build the release binaries and assemble the generic tarball every distro package is made from:
#
#   pico-connect-linux-<version>-x86_64/
#     bin/                 pico-connect-linux, pico-connect-gui, pico-kms-helper
#     lib/pico-connect-linux/  driver_pico_linux.so, libpico_vulkan_layer.so (found via ../lib)
#     lib/udev/rules.d/    70-pico-connect-linux.rules
#     lib/modules-load.d/  pico-connect-linux.conf (uinput)
#     lib/firewalld/services/pico-connect-linux.xml
#     share/applications/  pico-connect-gui.desktop
#     share/doc/pico-connect-linux/, share/licenses/pico-connect-linux/
#     install.sh           installs the tree into a prefix (tarball users)
#
# Usage: packaging/build-release.sh [version]   (default: the Cargo.toml version)
# Output: dist/pico-connect-linux-<version>-x86_64.tar.gz (+ .sha256) and the unpacked tree.
# Set SKIP_BUILD=1 to package already-built binaries.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

VERSION="${1:-$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -1)}"
VERSION="${VERSION#v}"
ARCH="x86_64"
NAME="pico-connect-linux-${VERSION}-${ARCH}"
DIST="$ROOT/dist"
STAGE="$DIST/$NAME"

if [ "${SKIP_BUILD:-0}" != 1 ]; then
  cargo build --release --locked --bins
  bash steamvr-driver/build.sh
fi

rm -rf "$STAGE" "$DIST/$NAME.tar.gz" "$DIST/$NAME.tar.gz.sha256"
install -Dm755 -t "$STAGE/bin" "${CARGO_TARGET_DIR:-target}/release/"{pico-connect-linux,pico-connect-gui,pico-kms-helper}
strip --strip-unneeded "$STAGE/bin/"*
install -Dm755 -t "$STAGE/lib/pico-connect-linux" \
  steamvr-driver/build/driver_pico_linux.so steamvr-driver/build/libpico_vulkan_layer.so
install -Dm644 packaging/linux/70-pico-connect-linux.rules "$STAGE/lib/udev/rules.d/70-pico-connect-linux.rules"
install -Dm644 packaging/linux/modules-load.conf "$STAGE/lib/modules-load.d/pico-connect-linux.conf"
install -Dm644 packaging/linux/firewalld.xml "$STAGE/lib/firewalld/services/pico-connect-linux.xml"
install -Dm644 packaging/linux/pico-connect-gui.desktop "$STAGE/share/applications/pico-connect-gui.desktop"
install -Dm644 -t "$STAGE/share/doc/pico-connect-linux" README.md README_ZH.md
install -Dm644 -t "$STAGE/share/licenses/pico-connect-linux" LICENSE NOTICE LICENSES/*
install -Dm755 packaging/linux/install.sh "$STAGE/install.sh"
echo "$VERSION" > "$STAGE/VERSION"

tar -C "$DIST" --owner=0 --group=0 --numeric-owner --sort=name -czf "$DIST/$NAME.tar.gz" "$NAME"
(cd "$DIST" && sha256sum "$NAME.tar.gz" > "$NAME.tar.gz.sha256")
echo "$DIST/$NAME.tar.gz"

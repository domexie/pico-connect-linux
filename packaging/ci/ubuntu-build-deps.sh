#!/usr/bin/env bash
# Build dependencies on Ubuntu 22.04 (the release baseline: glibc 2.35) and newer, for CI and
# local container builds. Run as root. Installs protoc and the OpenVR / Vulkan headers into /opt
# and prints the matching environment (PROTOC, OPENVR_INCLUDE, VULKAN_INCLUDE) to $GITHUB_ENV
# when set. INSTALL_RUST=0 skips rustup (C++-only jobs).
set -euo pipefail

PROTOC_VERSION="${PROTOC_VERSION:-27.3}"
# Keep in step with nixpkgs (flake.lock): the driver is built against these interface versions.
OPENVR_VERSION="${OPENVR_VERSION:-v2.15.6}"
VULKAN_HEADERS_VERSION="${VULKAN_HEADERS_VERSION:-vulkan-sdk-1.4.363.0}"

export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends \
  build-essential ca-certificates curl git pkg-config unzip xz-utils file \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  libva-dev libdrm-dev libsystemd-dev libgbm-dev \
  libxkbcommon-dev libwayland-dev libvulkan-dev libfontconfig-dev \
  linux-libc-dev

fetch() { curl --proto '=https' --tlsv1.2 --retry 8 --retry-all-errors --retry-delay 3 -fsSL "$@"; }

fetch -o /tmp/protoc.zip \
  "https://github.com/protocolbuffers/protobuf/releases/download/v${PROTOC_VERSION}/protoc-${PROTOC_VERSION}-linux-x86_64.zip"
unzip -q -o /tmp/protoc.zip -d /usr/local bin/protoc 'include/*'
rm -f /tmp/protoc.zip

mkdir -p /opt/openvr/headers
fetch -o /opt/openvr/headers/openvr_driver.h \
  "https://raw.githubusercontent.com/ValveSoftware/openvr/${OPENVR_VERSION}/headers/openvr_driver.h"

rm -rf /opt/vulkan-headers
mkdir -p /opt/vulkan-headers
fetch "https://github.com/KhronosGroup/Vulkan-Headers/archive/refs/tags/${VULKAN_HEADERS_VERSION}.tar.gz" \
  | tar -xz -C /opt/vulkan-headers --strip-components=1

if [ "${INSTALL_RUST:-1}" = 1 ] && ! command -v cargo >/dev/null; then
  fetch https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable
fi

if [ -n "${GITHUB_ENV:-}" ]; then
  {
    echo "PROTOC=/usr/local/bin/protoc"
    echo "OPENVR_INCLUDE=/opt/openvr/headers"
    echo "VULKAN_INCLUDE=/opt/vulkan-headers/include"
  } >> "$GITHUB_ENV"
  echo "$HOME/.cargo/bin" >> "$GITHUB_PATH"
fi

#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build dist/ECU_Simulator-<version>-x86_64.AppImage, portable across Linux distributions.
#
#   packaging/appimage/build.sh
#
# The app is built inside an Ubuntu 22.04 container (Podman or Docker), because an AppImage only runs on
# systems whose glibc is at least as new as the build system's: glibc 2.35 covers Ubuntu 22.04+, Linux Mint
# 21+, Debian 12+, Fedora 36+ and current Arch. Building on a rolling distribution would need its newest glibc.
#
# Needs: podman (or docker), curl. Downloads the ubuntu:22.04 image, Ubuntu packages and Python wheels into
# the container, and the AppImage runtime (github.com/AppImage/type2-runtime) once into build/appimage/.
#   UBUNTU_MIRROR=http://de.archive.ubuntu.com/ubuntu/ packaging/appimage/build.sh   # if archive.ubuntu.com is down
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
cd "$root"

ENGINE=${CONTAINER_ENGINE:-$(command -v podman || command -v docker || true)}
if [ -z "$ENGINE" ]; then
    echo "Needs podman or docker (Arch: sudo pacman -S podman)." >&2
    exit 1
fi
IMAGE=${IMAGE:-docker.io/library/ubuntu:22.04}
RUNTIME_URL=${RUNTIME_URL:-https://github.com/AppImage/type2-runtime/releases/download/continuous/runtime-x86_64}
version=$(sed -n 's/^version = "\(.*\)"/\1/p' pyproject.toml)
work="$root/build/appimage"
out="$root/dist/ECU_Simulator-$version-x86_64.AppImage"
mkdir -p "$work" "$root/dist"

# 1. AppImage runtime (the small launcher at the front of every AppImage)
if [ ! -s "$work/runtime-x86_64" ]; then
    echo "Downloading the AppImage runtime from $RUNTIME_URL"
    curl -fL --retry 3 -o "$work/runtime-x86_64.part" "$RUNTIME_URL"
    mv "$work/runtime-x86_64.part" "$work/runtime-x86_64"
fi
echo "AppImage runtime sha256: $(sha256sum "$work/runtime-x86_64" | cut -d' ' -f1)"

# 2. Build the app (one folder) and the SquashFS image inside the container. It runs as the container's root
#    (with rootless podman that is your own user on the host, so build/ stays yours).
"$ENGINE" run --rm -e HOME=/tmp/home -e VERSION="$version" -e UBUNTU_MIRROR="${UBUNTU_MIRROR:-}" \
    -v "$root:/src:ro" -v "$work:/work" "$IMAGE" bash /src/packaging/appimage/in_container.sh

# 3. Runtime + SquashFS = AppImage
cat "$work/runtime-x86_64" "$work/ecusim.squashfs" > "$out.part"
chmod +x "$out.part"
mv "$out.part" "$out"
echo "Built $out ($(du -h "$out" | cut -f1))"

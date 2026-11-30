#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Runs inside the ubuntu:22.04 container started by build.sh. Source tree read-only at /src, output in /work.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

if [ "$(id -u)" != 0 ]; then  # apt needs the container's root
    echo "in_container.sh must run as the container's root user" >&2
    exit 1
fi

# UBUNTU_MIRROR (e.g. http://de.archive.ubuntu.com/ubuntu/) replaces archive/security.ubuntu.com when they are
# unreachable; the timeouts make a dead mirror fail in seconds instead of hanging
if [ -n "${UBUNTU_MIRROR:-}" ]; then
    sed -i -E "s#http://(archive|security)\.ubuntu\.com/ubuntu/?#${UBUNTU_MIRROR%/}/#g" /etc/apt/sources.list
fi
printf 'Acquire::http::Timeout "20";\nAcquire::Retries "3";\n' > /etc/apt/apt.conf.d/99timeouts
apt-get update -qq
# PyInstaller's needs, the X11/XCB, D-Bus and audio libraries Qt loads at run time (bundled into the AppImage),
# fontconfig/freetype only for building (the host's are used at run time), and squashfs-tools for the image
apt-get install -y -qq --no-install-recommends \
    python3-pip binutils ca-certificates squashfs-tools file \
    libgl1 libegl1 libglib2.0-0 libfontconfig1 libfreetype6 libdbus-1-3 libpulse0 libusb-1.0-0 \
    libxkbcommon0 libxkbcommon-x11-0 libxcb1 libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
    libxcb-randr0 libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 libxcb-xkb1 libxcb-xfixes0 \
    libxcb-shm0 libxcb-sync1 libxcb-glx0 libx11-xcb1 libsm6 libice6 libwayland-client0 libwayland-cursor0 \
    libwayland-egl1 >/dev/null

# Python itself: Ubuntu 22.04's python3.11 is a release candidate (3.11.0rc1) that crashes PySide6. Use a
# portable CPython build (python-build-standalone, made to run on old glibc) installed by uv.
python3 -m pip install -q uv
export UV_PYTHON_INSTALL_DIR=/tmp/pythons
python3 -m uv venv -q --python 3.12 /tmp/venv
python3 -m uv pip install -q --python /tmp/venv/bin/python \
    "python-can>=4.3" msgpack pyserial gs_usb jeepney PySide6 pyqtgraph numpy pyinstaller
/tmp/venv/bin/python -c "import sys, PySide6, can; print('Python', sys.version.split()[0], '/ PySide6', PySide6.__version__, '/ python-can', can.__version__)"

# Plugins that drag in large dependency trees the app does not use (same as build_linux.sh)
PLUGINS=$(/tmp/venv/bin/python -c "import PySide6, os; print(os.path.join(os.path.dirname(PySide6.__file__), 'Qt', 'plugins'))")
rm -f "$PLUGINS/platformthemes/libqgtk3.so" "$PLUGINS/platforminputcontexts/libqtvirtualkeyboardplugin.so"

# The spec is read from the read-only source tree; PyInstaller writes only to /tmp
mkdir -p /tmp/src
tar -C /src --exclude='./.venv*' --exclude=./build --exclude=./dist --exclude=./out --exclude=./.git \
    --exclude='*.mp3' --exclude='*.wav' -cf - . | tar -C /tmp/src -xf -
cd /tmp/src
ECUSIM_ONEDIR=1 ECUSIM_NOSTRIP=1 ECUSIM_HOST_FONTS=1 /tmp/venv/bin/python -m PyInstaller --noconfirm --clean --log-level WARN \
    --workpath /tmp/pyi --distpath /tmp/dist packaging/ecusim.spec

# AppDir: the app under usr/lib/ecusim, launcher, desktop entry and icon at the top
app=/tmp/AppDir
rm -rf "$app"
mkdir -p "$app/usr/lib" "$app/usr/share/applications" "$app/usr/share/icons/hicolor/scalable/apps"
cp -a /tmp/dist/ecusim "$app/usr/lib/ecusim"
install -m 755 packaging/appimage/AppRun "$app/AppRun"
install -m 644 packaging/linux/ecusim.desktop "$app/ecusim.desktop"
install -m 644 packaging/linux/ecusim.desktop "$app/usr/share/applications/ecusim.desktop"
install -m 644 packaging/linux/ecusim.svg "$app/ecusim.svg"
install -m 644 packaging/linux/ecusim.svg "$app/usr/share/icons/hicolor/scalable/apps/ecusim.svg"
ln -s ecusim.svg "$app/.DirIcon"

# Smoke test inside the container (no display: offscreen)
QT_QPA_PLATFORM=offscreen "$app/AppRun" --version
QT_QPA_PLATFORM=offscreen "$app/AppRun" --no-can --no-state --quit-after 1

# Highest glibc any bundled file needs (the oldest system the AppImage runs on)
/tmp/venv/bin/python - "$app" <<'EOF'
import pathlib, re, subprocess, sys
need = (0, 0)
for f in pathlib.Path(sys.argv[1]).rglob("*"):
    if f.is_file() and not f.is_symlink() and (".so" in f.name or f.name == "ecusim"):
        out = subprocess.run(["objdump", "-T", str(f)], capture_output=True, text=True).stdout
        for v in re.findall(r"GLIBC_2\.(\d+)", out):
            need = max(need, (2, int(v)))
print(f"Needs glibc {need[0]}.{need[1]} or newer")
EOF

mksquashfs "$app" /work/ecusim.squashfs -root-owned -noappend -comp zstd -Xcompression-level 19 -quiet
chmod 666 /work/ecusim.squashfs

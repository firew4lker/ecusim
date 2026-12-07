#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build "dist/ECU Simulator.app" on macOS (Apple Silicon or Intel: the build machine's architecture).
#   packaging/build_macos.sh            # another Python with:  PYTHON=/path/to/python3 packaging/build_macos.sh
#
# The app is a folder bundle (PyInstaller's one-file mode is deprecated for .app bundles); the command-line
# program is inside it: "dist/ECU Simulator.app/Contents/MacOS/ecusim". It is not signed with a developer ID:
# the first start needs System Settings → Privacy & Security → Open Anyway (or: xattr -dr com.apple.quarantine).
# Ends by starting the built program once without a window, to prove it works.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PYTHON:-python3}
"$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 11) else "Python 3.11 or newer is required")'
[ -x .venv-build/bin/python ] || "$PY" -m venv .venv-build
.venv-build/bin/python -m pip install -q --upgrade pip
# PySide6 pinned as on Windows: raise it only after a build with the new version has been tested
.venv-build/bin/python -m pip install -q --upgrade "python-can>=4.3" msgpack pyserial "PySide6==6.12.0" pyqtgraph numpy \
    pyinstaller
.venv-build/bin/python -m pip install -q --upgrade gs_usb pyusb \
    || echo "warning: optional USB packages missing: --interface gs_usb will not work" >&2
rm -rf "dist/ECU Simulator.app" dist/ecusim
ECUSIM_ONEDIR=1 .venv-build/bin/python -m PyInstaller --noconfirm --clean --log-level WARN --workpath build \
    --distpath dist packaging/ecusim.spec
rm -rf dist/ecusim  # the same files are in the app bundle

bin="dist/ECU Simulator.app/Contents/MacOS/ecusim"
QT_QPA_PLATFORM=offscreen "$bin" --version
QT_QPA_PLATFORM=offscreen "$bin" --no-can --no-state --quit-after 1
echo "Build OK: dist/ECU Simulator.app"

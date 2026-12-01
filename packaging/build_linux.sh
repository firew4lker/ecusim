#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Build the self-contained Linux binary dist/ecusim.
# Uses a dedicated virtual environment (no system site-packages) so only runtime dependencies are bundled.
set -euo pipefail
cd "$(dirname "$0")/.."

PY=${PYTHON:-python3}
VENV=.venv-build
if [ ! -x "$VENV/bin/python" ]; then
    "$PY" -m venv "$VENV"
fi
"$VENV/bin/python" -m pip install -q --upgrade "python-can>=4.3" msgpack pyserial gs_usb jeepney PySide6 pyqtgraph pyinstaller
# PySide6 is several pip packages sharing one folder; upgrading them can delete PySide6/__init__.py. Repair if so.
if ! "$VENV/bin/python" -c "import PySide6, sys; sys.exit(PySide6.__file__ is None)"; then
    v=$("$VENV/bin/python" -m pip show PySide6 | sed -n 's/^Version: //p')
    "$VENV/bin/python" -m pip install -q --force-reinstall --no-deps "PySide6==$v" "PySide6_Essentials==$v" \
        "PySide6_Addons==$v" "shiboken6==$v"
fi

# Qt plugins the app never uses but which drag in large dependency trees:
#  - GTK3 platform theme: libgtk-3, a second ICU, cairo, ... (the app uses its own Fusion style)
#  - virtual keyboard input context: QtQuick / Qml
PLUGINS=$("$VENV/bin/python" -c "import PySide6, os; print(os.path.join(os.path.dirname(PySide6.__file__), 'Qt', 'plugins'))")
rm -f "$PLUGINS/platformthemes/libqgtk3.so" "$PLUGINS/platforminputcontexts/libqtvirtualkeyboardplugin.so"

"$VENV/bin/python" -m PyInstaller --noconfirm --clean --log-level WARN --workpath build --distpath dist packaging/ecusim.spec
ls -la dist/ecusim

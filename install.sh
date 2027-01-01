#!/usr/bin/env bash
# AXM-BLENDER v10.0.0 Portable Installer (Linux / macOS / Termux)
set -euo pipefail

INSTALL_DIR="${AXM_INSTALL_DIR:-$HOME/.local/bin}"
mkdir -p "$INSTALL_DIR"

if [[ -f "build/axm-blender" ]]; then
    SRC="build/axm-blender"
else
    bash scripts/build.sh
    SRC="build/axm-blender"
fi

cp "$SRC" "$INSTALL_DIR/axm-blender"
chmod +x "$INSTALL_DIR/axm-blender"

echo "[AXM-BLENDER v10.0.0] Installed to $INSTALL_DIR/axm-blender"
if [[ ":$PATH:" != *":$INSTALL_DIR:"* ]]; then
    echo "Add to PATH: export PATH=\"$INSTALL_DIR:\$PATH\""
fi

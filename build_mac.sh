#!/bin/bash
# Build qkSDF on macOS and install the binary into the kit.
#   ./build_mac.sh                 (LXSDK next to this kit: ../LXSDK-251515)
#   LXSDK_PATH=/path ./build_mac.sh
# Runs fine from Modo's Python (MCP): PATH is set explicitly, output goes to
# build.log next to this script, the last line says OK or FAILED.
set -uo pipefail
export PATH="/opt/homebrew/bin:/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin:$PATH"
KIT="$(cd "$(dirname "$0")" && pwd)"
SDK="${LXSDK_PATH:-$KIT/../LXSDK-251515}"
BUILD="$HOME/.qksdf_build"            # outside Dropbox
LOG="$KIT/build.log"
{
  echo "== qkSDF build $(date '+%Y-%m-%d %H:%M:%S')"
  cmake -S "$KIT/source" -B "$BUILD" -DLXSDK_PATH="$SDK" -DCMAKE_BUILD_TYPE=Release -Wno-dev >/dev/null &&
  cmake --build "$BUILD" -j "$(/usr/sbin/sysctl -n hw.ncpu)" 2>&1 | grep -v "maybe_unused\|^\s*[0-9]* |\|^\s*|\s*\^\|In file included\|from /"
  status=${PIPESTATUS[0]}
  if [ "$status" = "0" ] && [ -f "$BUILD/qkSDF.lx" ]; then
    # Install as a NEW file and rename into place: overwriting a loaded
    # plug-in invalidates its code signature and macOS kills Modo.
    DEST="$KIT/extra/macos"; mkdir -p "$DEST"
    cp "$BUILD/qkSDF.lx" "$DEST/.qkSDF.lx.new" && mv -f "$DEST/.qkSDF.lx.new" "$DEST/qkSDF.lx"
    ls -la "$DEST/qkSDF.lx"
    echo "OK"
  else
    echo "FAILED"
  fi
} > "$LOG" 2>&1
tail -1 "$LOG"

#!/usr/bin/env bash
# RoboArm Studio — avvio su macOS (Apple Silicon M1/M2/M3/M4 e Intel).
BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# toglie la "quarantena" di macOS ai file scaricati, altrimenti uv e Python vengono bloccati
xattr -dr com.apple.quarantine "$BASE" 2>/dev/null
chmod +x "$BASE/strumenti/avvia_comune.sh" "$BASE"/strumenti/mac-*/uv 2>/dev/null
if [ "$(uname -m)" = "arm64" ]; then QUALE=mac-arm; else QUALE=mac-intel; fi
exec bash "$BASE/strumenti/avvia_comune.sh" "$QUALE"

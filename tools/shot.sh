#!/usr/bin/env bash
# Renders a few frames of Enginr straight to a PNG.
# `caffeinate -u` nudges the display awake first: macOS tears down the GL
# context when the screen sleeps, and window creation fails without it.
set -e
OUT="$1"; shift || true
FRAMES="${1:-45}"
caffeinate -u -t 25 >/dev/null 2>&1 &
sleep 2
"$(dirname "$0")/../build/enginr" --shot "$OUT" --shot-frames "$FRAMES" 2>&1 | grep -v "Failed to determine Monitor" || true
ls -la "$OUT"

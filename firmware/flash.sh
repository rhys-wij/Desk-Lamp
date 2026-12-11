#!/bin/sh
# Build and flash over USB (no BOOTSEL needed while the firmware is running).
# Usage: ./flash.sh [edge]   edge: 0 rising, 1 falling, 2 both
set -e
cd "$(dirname "$0")"
SDK="$HOME/.pico-sdk"
PATH="$SDK/cmake/v4.3.4/bin:$SDK/ninja/v1.13.2:$PATH"
if [ -n "$1" ]; then EDGE="-DPDM_SAMPLE_EDGE=$1"; fi
cmake -S . -B build -G Ninja $EDGE > /dev/null
cmake --build build
PT="$SDK/picotool/2.3.1/picotool/picotool"
OUT=$("$PT" load -x -f build/mic_capture.uf2 2>&1 | tr '\r' '\n') || true
if ! echo "$OUT" | grep -q "rebooted to start the application"; then
    # -f sometimes times out after the Pico is already in BOOTSEL: retry without it
    sleep 2
    OUT=$("$PT" load -x build/mic_capture.uf2 2>&1 | tr '\r' '\n') || true
fi
if echo "$OUT" | grep -q "rebooted to start the application"; then
    echo "flash OK"
else
    echo "$OUT" | grep -v '%' >&2
    echo "FLASH FAILED" >&2
    exit 1
fi

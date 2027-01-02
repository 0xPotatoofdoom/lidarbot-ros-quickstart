#!/bin/bash
# Build lidarbot_base on a Linux build host (native ESP-IDF 5.5.1 in ~/esp/esp-idf) and flash it from the rover Pi.
# Builds stay off the rover: its SD card is small and heavy work there starves the base-board link.
#
#   ./build_on_linus.sh           build on BUILD_HOST, copy to the Pi, flash, restart the rover services
#   ./build_on_linus.sh build     build only (the .bin lands in build/ here too)
#
# Needs: ssh to BUILD_HOST (default linus) and to the Pi (PI, PI_KEY); on the Pi ~/fw/venv/bin/esptool (esptool 5).
#   BUILD_HOST=mybox PI=me@rover.local PI_KEY=~/.ssh/id_rover ./build_on_linus.sh
set -euo pipefail
cd "$(dirname "$0")"
BUILD_HOST="${BUILD_HOST:-linus}"
PI="${PI:-matt@192.168.1.215}"
PI_KEY="${PI_KEY:-$HOME/.ssh/id_ed25519_pi}"
PI_SSH=(ssh -o BatchMode=yes -o IdentitiesOnly=yes -i "$PI_KEY" "$PI")
ssh "$BUILD_HOST" "mkdir -p fw/lidarbot_base"
rsync -a --delete --exclude build --exclude managed_components --exclude '*.log' ./ "$BUILD_HOST":fw/lidarbot_base/
ssh "$BUILD_HOST" 'cd ~/fw/lidarbot_base && . ~/esp/esp-idf/export.sh >/dev/null 2>&1 &&
  (idf.py build 2>&1 | grep -E "warning:|error:|binary size|FAILED" || true) && test -f build/lidarbot_base.bin &&
  sha256sum build/lidarbot_base.bin'
mkdir -p build && scp -q "$BUILD_HOST":fw/lidarbot_base/build/lidarbot_base.bin build/
[ "${1:-}" = "build" ] && exit 0
scp -q -o IdentitiesOnly=yes -i "$PI_KEY" build/lidarbot_base.bin "$PI":fw/lidarbot_base.bin
# Only the app partition (0x10000); bootloader, partition table and nvs stay. 115200: faster gives
# "Invalid head of packet" on this board's CP2102.
"${PI_SSH[@]}" 'sudo systemctl stop rover-stack && sleep 2 &&
  ~/fw/venv/bin/esptool --chip esp32s3 --port /dev/ttyUSB0 --baud 115200 write-flash 0x10000 ~/fw/lidarbot_base.bin 2>&1 |
    tr "\r" "\n" | grep -E "Wrote|verified|rror";
  sudo systemctl start rover-stack && sleep 3 &&
  sudo systemctl restart battery-watch rover-display rover-watchdog rover-modes rover-web && echo services restarted'

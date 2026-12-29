#!/bin/bash
# Install the rover's services on the Orange Pi for the user who runs this (docs/10-onboard-computer.md).
#   cd ~/lidarbot && onboard/install.sh
# The unit files and sudoers rule in this folder name the user "orangepi"; this swaps in the real one.
# It installs and reloads but doesn't enable: test first, then
#   sudo systemctl enable --now rover-stack battery-watch rover-display rover-watchdog rover-modes rover-web
# rover-web needs python3-aiohttp; rover-display needs the SPI overlay (docs/10-onboard-computer.md).
set -euo pipefail
cd "$(dirname "$0")"
U=${SUDO_USER:-$USER}
[ "$U" != root ] || { echo "run as the ROS user, not root" >&2; exit 1; }
H=$(getent passwd "$U" | cut -d: -f6)

sub() { sed -e "s#/home/orangepi#$H#g" -e "s/orangepi/$U/g" "$1"; }

sudo install -m 755 battery_watch.py /usr/local/bin/battery_watch.py
sub battery-watch.service | sudo tee /etc/systemd/system/battery-watch.service >/dev/null
sub rover-stack.service | sudo tee /etc/systemd/system/rover-stack.service >/dev/null
for u in rover-display rover-watchdog rover-modes rover-web; do
  sub $u.service | sudo tee /etc/systemd/system/$u.service >/dev/null
done

# The display's SPI bus and GPIO lines without root, and fixed names for the IR devices.
getent group spi >/dev/null || sudo groupadd --system spi
getent group gpio >/dev/null || sudo groupadd --system gpio
sudo install -m 644 99-rover-display.rules 99-rover-ir.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger

# Keep the services' shared memory when the last login session ends. Without lingering, logind
# (RemoveIPC) deletes the user's /dev/shm at logout and ROS between the services goes silent.
sudo loginctl enable-linger "$U"

rule=$(mktemp)
trap 'rm -f "$rule"' EXIT
sub battery-watch.sudoers > "$rule"
sudo visudo -cqf "$rule"                       # never install a sudoers file that doesn't parse
sudo install -m 440 "$rule" /etc/sudoers.d/battery-watch
sub rover-watchdog.sudoers > "$rule"
sudo visudo -cqf "$rule"
sudo install -m 440 "$rule" /etc/sudoers.d/rover-watchdog

# Settings for this rover; left alone if they already exist.
[ -f /etc/default/rover-stack ] || echo 'ROVER_ARGS="agent_transport:=serial nav:=true"' | sudo tee /etc/default/rover-stack >/dev/null
[ -f /etc/default/battery-watch ] || echo 'BATTERY_WATCH_SOURCE=ros' | sudo tee /etc/default/battery-watch >/dev/null

mkdir -p "$H/lidarbot/data" "$H/lidarbot/private"
sudo systemctl daemon-reload
echo "installed for $U (home $H)"

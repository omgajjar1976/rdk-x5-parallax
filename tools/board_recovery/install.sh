#!/usr/bin/env bash
# Keep the board reachable under any load, without ever cutting its power. Run ON the board:
#   sudo ./install.sh            install (safe to run again)
#   sudo ./install.sh remove     take it all out again
#
#   1. everything started from a login (builds, the car's nodes) may use 80 % of RAM at most: the kernel stops the
#      largest of those programs there, before the board stalls
#   2. the system keeps memory of its own for the login service and the serial console
#   3. the watchdog service restarts the board cleanly if it stops answering (parallax-alive)
#   4. the hardware watchdog resets it if even that service stops
#   5. all serial emergency keys
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
drop() { mkdir -p "/etc/systemd/system/$1.d"; printf '%s\n' "${@:2}" > "/etc/systemd/system/$1.d/50-recovery.conf"; }
UNITS="user.slice system.slice ssh.service serial-getty@ttyS0.service"
if [ "${1:-}" = remove ]; then
  for u in $UNITS; do rm -f "/etc/systemd/system/$u.d/50-recovery.conf"; done
  rm -f /etc/sysctl.d/90-recovery.conf /usr/local/sbin/parallax-alive
  [ -f /etc/watchdog.conf.stock ] && cp /etc/watchdog.conf.stock /etc/watchdog.conf
  systemctl daemon-reload && sysctl -q --system && systemctl restart watchdog
  echo "removed (restart the board to clear the memory limits)"; exit 0
fi
command -v watchdog >/dev/null || { echo "the watchdog package is missing: sudo apt install watchdog"; exit 1; }
install -m 755 "$HERE/parallax-alive" /usr/local/sbin/parallax-alive
/usr/local/sbin/parallax-alive || { echo "the alive check fails right now: not installing a watchdog that would restart the board"; exit 1; }
drop user.slice '[Slice]' 'MemoryMax=80%' 'MemorySwapMax=0'
drop system.slice '[Slice]' 'MemoryMin=256M'
# No CPU settings here: the RDK X5 kernel has real-time group scheduling, and switching the CPU controller on (CPUWeight)
# takes real-time priority away from every program on the board, the watchdog included (seen 5 Dec).
drop ssh.service '[Service]' 'MemoryMin=64M'
drop serial-getty@ttyS0.service '[Service]' 'MemoryMin=32M'
install -m 644 "$HERE/sysctl.conf" /etc/sysctl.d/90-recovery.conf
[ -f /etc/watchdog.conf.stock ] || cp /etc/watchdog.conf /etc/watchdog.conf.stock
install -m 644 "$HERE/watchdog.conf" /etc/watchdog.conf
systemctl daemon-reload
sysctl -q -p /etc/sysctl.d/90-recovery.conf
systemctl enable -q watchdog 2>/dev/null || true
# not 'restart': stopping the Debian service starts wd_keepalive in its place, which would cancel the new start
systemctl stop watchdog 2>/dev/null || true
sleep 2
systemctl reset-failed watchdog 2>/dev/null || true
systemctl stop wd_keepalive
systemctl start watchdog
sleep 3
"$HERE/status.sh"

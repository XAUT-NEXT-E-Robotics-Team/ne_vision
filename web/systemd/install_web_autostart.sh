#!/usr/bin/env bash
set -eu
[[ $(uname) == Linux && -d /run/systemd/system ]] || { echo 'Requires Linux systemd user services.' >&2; exit 1; }
service=ne-vision-web.service
case ${1:-enable} in
disable) exec systemctl --user disable "$service";;
enable) ;;
*) echo 'Usage: install_web_autostart.sh [enable|disable]' >&2; exit 2;;
esac
if systemctl is-active --quiet ne-vision-reality.service || systemctl is-enabled --quiet ne-vision-reality.service; then
 echo 'Disable the legacy ne-vision-reality.service first.' >&2; exit 1
fi
root=$(cd "$(dirname "$0")/.." && pwd -P)
[[ $root =~ ^[[:alnum:]/_.-]+$ ]] || { echo 'Unsupported path' >&2; exit 1; }
dir="$HOME/.config/systemd/user"
mkdir -p "$dir"
cat > "$dir/$service" <<UNIT
[Unit]
Description=NE Vision Web
[Service]
ExecStart=$root/start.sh
Restart=on-failure
RestartSec=4
KillMode=mixed
TimeoutStopSec=15
[Install]
WantedBy=default.target
UNIT
systemctl --user daemon-reload
systemctl --user enable "$service"

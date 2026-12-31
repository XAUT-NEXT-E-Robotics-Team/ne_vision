#!/usr/bin/env bash
# Install the CMake-installed real-vehicle adapter as a systemd service.
set -euo pipefail

die() {
    echo "Error: $*" >&2
    exit 1
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo "Usage: sudo $0 [install-prefix]"
    echo "Defaults to the repository's install/ and runs as the user invoking sudo."
    exit 0
fi
[[ $# -le 1 ]] || die "Expected at most one install prefix. See --help."
[[ $(uname -s) == Linux && -d /run/systemd/system ]] ||
    die "Run this script on the Linux deployment device with systemd."
(( EUID == 0 )) || die "Run this script with sudo."

run_user=${SUDO_USER:-root}
[[ $run_user =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*$ ]] ||
    die "Invalid service user: $run_user."
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
prefix=${1:-"$repo_dir/install"}
if ! prefix=$(cd -- "$prefix" && pwd -P); then
    die "Cannot open the install prefix. Build and install the real-vehicle adapter first."
fi
[[ $prefix != *$'\n'* && $prefix != *$'\r'* && $prefix != *$'\t'* ]] ||
    die "The install path must not contain newlines, carriage returns or tabs."

binary="$prefix/bin/ne_vision_reality"
config_dir="$prefix/share/ne_vision_reality/config"
[[ -f $binary && -x $binary ]] || die "Missing executable: $binary"
for config in config.yaml hardware.yaml; do
    [[ -f $config_dir/$config ]] || die "Missing configuration: $config_dir/$config"
done

# Quote paths for systemd and preserve literal percent signs.
unit_path() {
    local path=$1
    path=${path//\\/\\\\}
    path=${path//\"/\\\"}
    path=${path//%/%%}
    printf '"%s"' "$path"
}

# 同一设备只能由一个服务管理视觉进程。
home_dir=$(getent passwd "$run_user" | cut -d: -f6)
if [[ -L "$home_dir/.config/systemd/user/default.target.wants/ne-vision-web.service" ]] ||
   systemctl --user --machine="$run_user@.host" is-active --quiet ne-vision-web.service 2>/dev/null; then
    die "Stop and disable the user service ne-vision-web.service first."
fi
service=ne-vision-reality.service
unit_dir=/etc/systemd/system
tmp_unit=$(mktemp "$unit_dir/.$service.XXXXXX")
trap 'rm -f -- "$tmp_unit"' EXIT
cat > "$tmp_unit" <<UNIT
[Unit]
Description=NE Vision real-vehicle adapter

[Service]
Type=exec
User=$run_user
WorkingDirectory=${prefix//%/%%}
ExecStart=:$(unit_path "$binary")
Restart=on-failure
RestartSec=5s

[Install]
WantedBy=multi-user.target
UNIT

chmod 0644 "$tmp_unit"
mv -fT -- "$tmp_unit" "$unit_dir/$service"
systemctl daemon-reload
systemctl enable "$service"
if ! systemctl restart "$service"; then
    die "Service startup failed. Check: sudo journalctl -u $service -b"
fi
echo "Enabled and started $service as $run_user."
echo "Logs: sudo journalctl -u $service -f"

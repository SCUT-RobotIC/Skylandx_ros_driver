#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
BUILD_DIR="${TMPDIR:-/tmp}/skylandx_skylandx_ip_set_build"
TOOL_CONFIG="$SCRIPT_DIR/config.yaml"

read_config_value() {
    local config_key="$1"
    awk -F: -v key="$config_key" '$1 == key {gsub(/^[[:space:]]+|[[:space:]]+$/, "", $2); print $2; exit}' "$TOOL_CONFIG"
}

if [ ! -f "$TOOL_CONFIG" ]; then
    echo "Missing tool config: $TOOL_CONFIG" >&2
    exit 2
fi

if [ -n "${HOST_IP:-}" ]; then
    DRIVER_HOST_IP="$HOST_IP"
else
    DRIVER_HOST_IP="$(awk -F: '/^[[:space:]]*host_ip:/ {gsub(/[[:space:]\"]/, "", $2); print $2; exit}' "$PACKAGE_DIR/config/param.yaml")"
    DRIVER_HOST_IP="${DRIVER_HOST_IP:-192.168.1.49}"
fi

TARGET_LIDAR_IP="$(read_config_value target_lidar_ip)"
NEW_LIDAR_IP="$(read_config_value new_lidar_ip)"
NETMASK="$(read_config_value netmask)"
GATEWAY="$(read_config_value gateway)"

if [ -z "$NEW_LIDAR_IP" ] || [ -z "$NETMASK" ] || [ -z "$GATEWAY" ]; then
    echo "Set new_lidar_ip, netmask, and gateway in $TOOL_CONFIG. target_lidar_ip may be left blank for discovery." >&2
    exit 2
fi
if [ "$TARGET_LIDAR_IP" = "0.0.0.0" ] || [ "$NEW_LIDAR_IP" = "0.0.0.0" ]; then
    echo "Replace the 0.0.0.0 placeholders in $TOOL_CONFIG before running the tool." >&2
    exit 2
fi

cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR"
cmake --build "$BUILD_DIR" --target set_skylandx_lidar_ip -j"$(nproc)"
cd "$SCRIPT_DIR"
exec "$BUILD_DIR/set_skylandx_lidar_ip" \
    --host-ip "$DRIVER_HOST_IP" \
    --target-ip "$TARGET_LIDAR_IP" \
    --new-ip "$NEW_LIDAR_IP" \
    --netmask "$NETMASK" \
    --gateway "$GATEWAY" "$@"

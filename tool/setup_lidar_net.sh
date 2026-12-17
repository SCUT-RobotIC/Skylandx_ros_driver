#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# 配置主机网卡，使其能收到 RoboLidar V65 / V90 雷达数据
#
# 雷达默认行为（出厂/常见配置）：
#   源 192.168.100.200:56300 -> 192.168.100.150:56301  (点云)
#   源 192.168.100.200:56400 -> 192.168.100.150:56401  (IMU)
#   目的 MAC 可能是写死的（如 11:22:33:44:55:66），与主机网卡不符时
#   网卡会在二层直接把包丢掉，表现为“链路是通的但一个包都收不到”。
#
# 用法：
#   sudo bash setup_lidar_net.sh [网卡名] [主机IP]
#   例：sudo bash setup_lidar_net.sh enx00e04c1e1d88 192.168.100.150
#
# 注意：这是运行时配置，重启后失效；需要持久化请用 NetworkManager /
# systemd-networkd 配置静态 IP，并在开机时执行 `ip link set <if> promisc on`。
# ---------------------------------------------------------------------------
set -uo pipefail

REQUIRED_MAC="${REQUIRED_MAC:-11:22:33:44:55:66}"
HOST_IP="${2:-192.168.100.150}"
IF="${1:-}"

if [ "$(id -u)" -ne 0 ]; then
    echo "请用 root 运行：sudo bash $0 [网卡名] [主机IP]" >&2
    exit 1
fi

# 未指定网卡时，自动挑一个 up 且不承载默认路由的接口
if [ -z "$IF" ]; then
    for d in /sys/class/net/*; do
        n=$(basename "$d")
        [ "$n" = "lo" ] && continue
        [ "$(cat "$d/operstate" 2>/dev/null)" = "up" ] || continue
        if ip route | grep -q "default .* dev $n"; then
            continue
        fi
        IF="$n"
        break
    done
fi

if [ -z "$IF" ]; then
    echo "未能自动确定接雷达的网卡，请显式指定，例如：" >&2
    echo "  ip -br addr    # 找到接雷达的接口名" >&2
    exit 1
fi

echo "网卡      : $IF"
echo "主机 IP   : $HOST_IP/24"
echo "雷达 IP   : 192.168.100.200"
echo

ip link set dev "$IF" up
ip addr replace "$HOST_IP/24" dev "$IF"

# 目的 MAC 与网卡不一致时，优先尝试把网卡 MAC 改成雷达期望的值；
# 多数 USB 网卡驱动不允许改 MAC，此时退化为混杂模式（内核仍按 IP 收包）。
ip link set dev "$IF" down 2>/dev/null
if ip link set dev "$IF" address "$REQUIRED_MAC" 2>/dev/null; then
    echo "已把网卡 MAC 设置为 $REQUIRED_MAC"
    MAC_OK=1
else
    echo "该网卡不支持修改 MAC，改用混杂模式"
    MAC_OK=0
fi
ip link set dev "$IF" up
if [ "$MAC_OK" -eq 0 ]; then
    ip link set dev "$IF" promisc on
fi
# 保证接口最终处于 up 状态（改 MAC 失败时驱动可能把链路拉低）
ip link set dev "$IF" up
sleep 1

echo
echo "当前状态："
ip -br addr show "$IF"
ip link show "$IF" | grep -E 'ether|promisc' || true

echo
echo "接收测试（3 秒）："
before=$(cat "/sys/class/net/$IF/statistics/rx_packets")
sleep 3
after=$(cat "/sys/class/net/$IF/statistics/rx_packets")
echo "  rx_packets: $before -> $after (增加 $((after - before)))"

if [ $((after - before)) -le 0 ]; then
    echo
    echo "仍未收到数据包，请检查："
    echo "  1) 雷达是否上电（网口指示灯）"
    echo "  2) 网线是否插在 $IF 上"
    echo "  3) 用 tcpdump 确认：sudo tcpdump -i $IF -nn udp port 56300"
    exit 2
fi

echo
echo "OK：可以启动驱动了，例如"
echo "  rosrun skylandx_ros_driver skylandx_ros_driver_node _host_ip:=$HOST_IP"
echo "  ros2 run skylandx_ros_driver skylandx_ros_driver_node --ros-args -p host_ip:=$HOST_IP"

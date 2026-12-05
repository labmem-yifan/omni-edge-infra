#!/usr/bin/env bash
set -euo pipefail

# 加载 Linux 虚拟 CAN 内核驱动模块 vcan（无需物理硬件即可做跨进程 SocketCAN 通信）
sudo modprobe vcan

# 若 vcan0 虚拟网卡尚不存在，则创建它；并将 MTU 设为 72 字节以启用 CAN-FD (64B 载荷 + 8B 帧头)
if ! ip link show vcan0 >/dev/null 2>&1; then
    sudo ip link add dev vcan0 type vcan
fi
sudo ip link set dev vcan0 mtu 72
sudo ip link set up vcan0

# 打印 vcan0 详细状态，方便一眼确认 <NOARP,UP,LOWER_UP> 与 mtu 72
ip -details link show vcan0

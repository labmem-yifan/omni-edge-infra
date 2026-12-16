#!/usr/bin/env bash
set -euo pipefail

# RDK X5 原生 CAN-FD (can0) 初始化脚本
# 物理参数严格对齐 STM32H723 FDCAN1：
#   仲裁段 1Mbps (sample-point 0.875) + 数据段 5Mbps BRS (dsample-point 0.75) + fd on + txqueuelen 1024

IFACE="${OMNI_CAN_IFACE:-can0}"
DRY_RUN=0

usage() {
    cat <<'EOF'
用法: setup_can0_rdkx5.sh [--dry-run] [--iface can0]
  --dry-run   仅打印待执行的 ip link 配置命令，不实际修改网卡状态
  --iface     指定 CAN 网卡名称（默认: can0）
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        --iface)
            IFACE="${2:?--iface 需要参数}"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "未知参数: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

run_cmd() {
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        echo "[DRY-RUN] $*"
    else
        echo "[EXEC] $*"
        "$@"
    fi
}

echo "=== RDK X5 CAN-FD 接口初始化 (${IFACE}) ==="
echo "物理接线提醒: 请确认 CANH<->CANH, CANL<->CANL, GND<->GND 共地且总线两端 120Ω 终端电阻就绪。"

if [[ "${DRY_RUN}" -eq 0 ]]; then
    if ! ip link show "${IFACE}" >/dev/null 2>&1; then
        echo "[ERROR] 未检测到网卡 ${IFACE}，请检查 RDK X5 CAN 设备树或驱动加载。" >&2
        exit 1
    fi
fi

# 若网卡当前已 UP，必须先 down 再改 CAN-FD 时序参数，否则内核报 Device or resource busy
run_cmd sudo ip link set "${IFACE}" down
run_cmd sudo ip link set "${IFACE}" type can bitrate 1000000 dbitrate 5000000 fd on sample-point 0.875 dsample-point 0.75
run_cmd sudo ip link set "${IFACE}" txqueuelen 1024
run_cmd sudo ip link set "${IFACE}" up
run_cmd ip -details -statistics link show "${IFACE}"

echo "=== ${IFACE} CAN-FD 配置完成 (1M/5Mbps BRS) ==="

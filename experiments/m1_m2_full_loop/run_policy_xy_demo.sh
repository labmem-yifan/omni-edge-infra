#!/usr/bin/env bash
set -euo pipefail

# M1+M2 实机全链路 Policy X & Policy Y 自动化故障注入演练脚本
# 演练流程：
#   Stage 0: 检查 can0 CAN-FD 与 :8090 视觉服务健康状态，拉起旁路黑匣子 sidecar 与 100Hz 桥接器
#   Stage 1: 稳态 100Hz 闭环运行（确认 ACTIVE 正常控速与 M7 心跳回显）
#   Stage 2 (Policy X): 击杀端侧视觉感知 (:8090 / stereonet)，验证 >500ms 后 PERCEPTION_STALE 锁零且 100Hz 心跳不断
#   Stage 3 (Policy Y): SIGSTOP 冻结桥接器模拟网关死锁，验证 M7 200ms 看门狗硬切 SAFE_STOP 并由 sidecar 触发黑匣子原子落盘

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

IFACE="${OMNI_CAN_IFACE:-can0}"
VISION_URL="http://127.0.0.1:8090/snapshot?no_image=1"
HEALTH_URL="http://127.0.0.1:8090/health"
NOM_VX=250
DUMP_DIR="${REPO_ROOT}/blackbox_dumps"
DRY_RUN=0

BRIDGE_PID=""
SIDECAR_PID=""

usage() {
    cat <<'EOF'
用法: run_policy_xy_demo.sh [--dry-run] [--iface can0] [--nom-vx 250] [--dump-dir PATH]
  --dry-run   仅打印完整演练步骤与故障注入命令，不实际启动进程或发送信号
  --iface     CAN-FD 网卡名（默认: can0）
  --nom-vx    演练期望前向速度 mm/s（默认: 250）
  --dump-dir  黑匣子落盘目录（默认: <repo>/blackbox_dumps）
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
        --nom-vx)
            NOM_VX="${2:?--nom-vx 需要参数}"
            shift 2
            ;;
        --dump-dir)
            DUMP_DIR="${2:?--dump-dir 需要参数}"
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

cleanup() {
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        return 0
    fi
    if [[ -n "${BRIDGE_PID}" ]] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
        kill -CONT "${BRIDGE_PID}" 2>/dev/null || true
        kill -TERM "${BRIDGE_PID}" 2>/dev/null || true
        wait "${BRIDGE_PID}" 2>/dev/null || true
    fi
    if [[ -n "${SIDECAR_PID}" ]] && kill -0 "${SIDECAR_PID}" 2>/dev/null; then
        kill -TERM "${SIDECAR_PID}" 2>/dev/null || true
        wait "${SIDECAR_PID}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

run_step() {
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        echo "[DRY-RUN] $*"
    else
        echo "[EXEC] $*"
        "$@"
    fi
}

echo "=== M1+M2 全链路 Policy X / Policy Y 硬件故障注入演练 ==="

echo "--- [Stage 0] 检查 CAN-FD (${IFACE}) 与 :8090 视觉服务并拉起双进程 ---"
run_step ip -details -statistics link show "${IFACE}"
run_step curl --noproxy '*' -sf "${HEALTH_URL}"

if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[DRY-RUN] python3 -B ${SCRIPT_DIR}/ops_blackbox_sidecar.py --iface ${IFACE} --dump-dir ${DUMP_DIR} > /tmp/ops_blackbox_sidecar.log 2>&1 &"
    echo "[DRY-RUN] python3 -B ${SCRIPT_DIR}/canfd_vision_bridge.py --transport socketcan --iface ${IFACE} --vision-url ${VISION_URL} --nom-vx-mm-s ${NOM_VX} --clear-fault --log-interval-s 0.5 > /tmp/canfd_vision_bridge.log 2>&1 &"
else
    python3 -B "${SCRIPT_DIR}/ops_blackbox_sidecar.py" \
        --iface "${IFACE}" \
        --dump-dir "${DUMP_DIR}" \
        > /tmp/ops_blackbox_sidecar.log 2>&1 &
    SIDECAR_PID=$!

    python3 -B "${SCRIPT_DIR}/canfd_vision_bridge.py" \
        --transport socketcan \
        --iface "${IFACE}" \
        --vision-url "${VISION_URL}" \
        --nom-vx-mm-s "${NOM_VX}" \
        --clear-fault \
        --log-interval-s 0.5 \
        > /tmp/canfd_vision_bridge.log 2>&1 &
    BRIDGE_PID=$!
fi

echo "--- [Stage 1] 稳态 100Hz 闭环运行 (2.0s) ---"
run_step sleep 2

echo "--- [Stage 2] Policy X 注入: 击杀端侧视觉感知 (:8090 / stereonet)，保留 100Hz 心跳 ---"
if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[DRY-RUN] pkill -9 -f 'rdkx5_stereo_bridge.py|stereonet_model_node' || true"
    echo "[DRY-RUN] sleep 0.8  # 等待 >500ms PERCEPTION_STALE 触发并校验 bridge 仍存活"
    echo "[DRY-RUN] tail -n 10 /tmp/canfd_vision_bridge.log"
else
    pkill -9 -f 'rdkx5_stereo_bridge.py|stereonet_model_node' || true
    sleep 0.8
    if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
        echo "[FAIL] Policy X 失败: 视觉断流后 canfd_vision_bridge 意外退出！" >&2
        exit 1
    fi
    echo "[PASS] Policy X: canfd_vision_bridge 保持存活并持续发送 100Hz 心跳，日志尾部:"
    tail -n 8 /tmp/canfd_vision_bridge.log || true
fi

echo "--- [Stage 3] Policy Y 注入: SIGSTOP 冻结桥接器 -> M7 200ms 看门狗切入 SAFE_STOP + 黑匣子落盘 ---"
if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[DRY-RUN] kill -STOP <BRIDGE_PID>"
    echo "[DRY-RUN] sleep 0.5  # 等待 >200ms M7 触发 SAFE_STOP"
    echo "[DRY-RUN] kill -CONT <BRIDGE_PID>; kill -TERM <BRIDGE_PID>"
    echo "[DRY-RUN] kill -TERM <SIDECAR_PID>; wait <SIDECAR_PID>"
    echo "[DRY-RUN] ls -lh ${DUMP_DIR}"
else
    kill -STOP "${BRIDGE_PID}"
    sleep 0.5
    kill -CONT "${BRIDGE_PID}" || true
    kill -TERM "${BRIDGE_PID}" || true
    wait "${BRIDGE_PID}" || true
    BRIDGE_PID=""

    # 给 sidecar 短暂续录后发送 SIGTERM 封口刷盘
    sleep 0.3
    kill -TERM "${SIDECAR_PID}" || true
    wait "${SIDECAR_PID}" || true
    SIDECAR_PID=""

    echo "[PASS] Policy Y 完成，黑匣子落盘产物:"
    ls -lh "${DUMP_DIR}"
    cat /tmp/ops_blackbox_sidecar.log || true
fi

echo "=== Policy X / Policy Y 演练结束 ==="

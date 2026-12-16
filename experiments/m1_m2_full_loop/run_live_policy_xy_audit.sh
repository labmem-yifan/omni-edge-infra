#!/usr/bin/env bash
set -euo pipefail

# M1+M2 实机全链路 Policy X / Policy Y + STM32 UART 同步审计脚本（RDK X5 端执行）
# 说明：使用纯 LF 换行，从宿主机 scp 后直接执行，避免引号嵌套和超长串失控。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
DUMP_DIR="${REPO_ROOT}/blackbox_dumps_policy_xy"
LOG_DIR="${SCRIPT_DIR}/logs"
OUT_FILE="${LOG_DIR}/2026-12-16-policy-xy-live.txt"
mkdir -p "${LOG_DIR}" "${DUMP_DIR}"

echo "=== M1+M2 Live Policy X / Policy Y Hardware Audit ===" | tee "${OUT_FILE}"
date -Is | tee -a "${OUT_FILE}"

# 0. 确保 :8090 视觉桥接活着（stereonet 已运行）
if ! curl --noproxy '*' -sf http://127.0.0.1:8090/health > /dev/null; then
    echo "[INIT] :8090 未响应，正在重新拉起 rdkx5_stereo_bridge.py..." | tee -a "${OUT_FILE}"
    (
        set +u
        source /opt/tros/humble/setup.bash
        set -u
        nohup python3 -B "${REPO_ROOT}/experiments/m2_world_brain/rdkx5_stereo_bridge.py" \
            --host 0.0.0.0 --port 8090 --depth-interval-ms 90 \
            > /tmp/rdkx5_stereo_bridge.log 2>&1 < /dev/null &
    )
    sleep 3
fi

echo "--- [0] Initial :8090 /health & can0 stats ---" | tee -a "${OUT_FILE}"
curl --noproxy '*' -sf http://127.0.0.1:8090/health | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"
ip -details -statistics link show can0 | tee -a "${OUT_FILE}"

# 1. 清空旧 dump 与临时日志，拉起 STM32 /dev/ttyACM0 同步抓取（sudo 必须在 timeout 之前！）
rm -f "${DUMP_DIR}"/*.json "${DUMP_DIR}"/*.tmp 2>/dev/null || true
rm -f /tmp/m7_policy_xy_uart.log /tmp/canfd_vision_bridge.log /tmp/ops_blackbox_sidecar.log

sudo timeout -k 1 12 cat /dev/ttyACM0 > /tmp/m7_policy_xy_uart.log 2>&1 &
UART_WRAPPER_PID=$!

# 2. 执行标准化 Policy X -> Policy Y 故障注入（仅杀 :8090 桥接器，保留 stereonet 供后续快速复用）
echo "--- [1] Running Policy X -> Policy Y sequence ---" | tee -a "${OUT_FILE}"

python3 -B "${SCRIPT_DIR}/ops_blackbox_sidecar.py" \
    --iface can0 \
    --dump-dir "${DUMP_DIR}" \
    > /tmp/ops_blackbox_sidecar.log 2>&1 &
SIDECAR_PID=$!

python3 -B "${SCRIPT_DIR}/canfd_vision_bridge.py" \
    --transport socketcan \
    --iface can0 \
    --vision-url "http://127.0.0.1:8090/snapshot?no_image=1" \
    --nom-vx-mm-s 350 \
    --clear-fault \
    --log-interval-s 0.5 \
    > /tmp/canfd_vision_bridge.log 2>&1 &
BRIDGE_PID=$!

# Stage 1: 稳态 100Hz 闭环 (2.0s)
sleep 2.0
echo "--- [Stage 1 Steady] bridge tail ---" | tee -a "${OUT_FILE}"
tail -n 5 /tmp/canfd_vision_bridge.log | tee -a "${OUT_FILE}"

# Stage 2: Policy X 击杀视觉感知 :8090，观察 >500ms PERCEPTION_STALE 与 M7 保活
echo "--- [Stage 2 Policy X] Killing :8090 rdkx5_stereo_bridge.py ---" | tee -a "${OUT_FILE}"
pkill -9 -f 'rdkx5_stereo_bridge.py' || true
sleep 1.2
if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    echo "[FAIL] Policy X failed: bridge exited!" | tee -a "${OUT_FILE}"
    exit 1
fi
echo "[PASS] Policy X: bridge remained alive; tail log:" | tee -a "${OUT_FILE}"
tail -n 6 /tmp/canfd_vision_bridge.log | tee -a "${OUT_FILE}"

# Stage 3: Policy Y SIGSTOP 冻结桥接器 >200ms，验证 M7 SAFE_STOP + 黑匣子落盘
echo "--- [Stage 3 Policy Y] Sending SIGSTOP to bridge ---" | tee -a "${OUT_FILE}"
kill -STOP "${BRIDGE_PID}"
sleep 0.65
kill -CONT "${BRIDGE_PID}" || true
kill -TERM "${BRIDGE_PID}" || true
wait "${BRIDGE_PID}" || true
BRIDGE_PID=""

sleep 0.5
kill -TERM "${SIDECAR_PID}" || true
wait "${SIDECAR_PID}" || true
SIDECAR_PID=""

wait "${UART_WRAPPER_PID}" 2>/dev/null || true

echo "--- [3] canfd_vision_bridge full log ---" | tee -a "${OUT_FILE}"
cat /tmp/canfd_vision_bridge.log | tee -a "${OUT_FILE}"

echo "--- [4] ops_blackbox_sidecar summary ---" | tee -a "${OUT_FILE}"
cat /tmp/ops_blackbox_sidecar.log | tee -a "${OUT_FILE}"

echo "--- [5] STM32H723 /dev/ttyACM0 UART log ---" | tee -a "${OUT_FILE}"
cat /tmp/m7_policy_xy_uart.log | tee -a "${OUT_FILE}"

echo "--- [6] Post-test can0 stats & dump files ---" | tee -a "${OUT_FILE}"
ip -details -statistics link show can0 | tee -a "${OUT_FILE}"
ls -lh "${DUMP_DIR}" | tee -a "${OUT_FILE}"

# 4. 重启 :8090 恢复视觉服务
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    nohup python3 -B "${REPO_ROOT}/experiments/m2_world_brain/rdkx5_stereo_bridge.py" \
        --host 0.0.0.0 --port 8090 --depth-interval-ms 90 \
        > /tmp/rdkx5_stereo_bridge.log 2>&1 < /dev/null &
)
sleep 2
curl --noproxy '*' -sf http://127.0.0.1:8090/health | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"
echo "=== DONE Policy X / Y Live Audit ===" | tee -a "${OUT_FILE}"

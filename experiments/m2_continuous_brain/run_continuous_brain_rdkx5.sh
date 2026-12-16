#!/usr/bin/env bash
set -euo pipefail

# M2 端侧连续 BPU 双模型融合 (DStereoV2.4_int8 + YOLOv12n) + MPPI+ZCBF + 100Hz 物理 CAN-FD 闭环实测脚本
# 说明：支持 --dry-run 打印完整步骤；默认在 RDK X5 实板上拉起 :8091 连续大脑并由 Core 6-7 SCHED_FIFO 70 执行 100Hz 闭环。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${SCRIPT_DIR}/logs"
OUT_FILE="${LOG_DIR}/2026-12-16-continuous-brain-live.txt"
IFACE="${OMNI_CAN_IFACE:-can0}"
DRY_RUN=0
BRAIN_PID=""

if [[ "${1:-}" == "--dry-run" ]]; then
    DRY_RUN=1
fi

cleanup() {
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        return 0
    fi
    if [[ -n "${BRAIN_PID}" ]] && kill -0 "${BRAIN_PID}" 2>/dev/null; then
        kill -TERM "${BRAIN_PID}" 2>/dev/null || true
        wait "${BRAIN_PID}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[DRY-RUN] source /opt/tros/humble/setup.bash"
    echo "[DRY-RUN] python3 -B ${SCRIPT_DIR}/rdkx5_continuous_brain_node.py --port 8091 --det-topic /omni_yolo_det &"
    echo "[DRY-RUN] sudo chrt -f 70 taskset -c 6-7 python3 -B ${SCRIPT_DIR}/canfd_chunk_executor.py --transport socketcan --iface ${IFACE} --chunk-url http://127.0.0.1:8091/chunk --clear-fault --duration-s 10.0 --log-interval-s 0.5"
    echo "[DRY-RUN] POST http://127.0.0.1:8091/goal {\"mode\":\"track_semantic\",\"target_label\":\"person\",\"standoff_m\":0.90}"
    exit 0
fi

mkdir -p "${LOG_DIR}"
echo "=== M2 Live Dual-BPU Continuous Intelligence (MPPI + 2D ZCBF -> 5Mbps CAN-FD -> STM32H723) ===" | tee "${OUT_FILE}"
date -Is | tee -a "${OUT_FILE}"

# 0. 检查双 BPU 状态与 CAN-FD 网卡
echo "--- [0] Pre-check BPU / Thermal / can0 ---" | tee -a "${OUT_FILE}"
echo "bpu0_ratio=$(cat /sys/devices/system/bpu/bpu0/ratio 2>/dev/null || echo NA) temp_mC=$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo NA)" | tee -a "${OUT_FILE}"
ip -details -statistics link show "${IFACE}" | tee -a "${OUT_FILE}"

# 1. 启动 :8091 端侧连续大脑（订阅 /StereoNetNode/stereonet_depth + /omni_yolo_det）
pkill -f 'rdkx5_continuous_brain_node.py' 2>/dev/null || true
sleep 1
(
    set +u
    source /opt/tros/humble/setup.bash
    set -u
    nohup python3 -B "${SCRIPT_DIR}/rdkx5_continuous_brain_node.py" \
        --host 0.0.0.0 --port 8091 --det-topic /omni_yolo_det \
        > /tmp/continuous_brain_8091.log 2>&1 < /dev/null &
    echo $! > /tmp/continuous_brain_8091.pid
)
BRAIN_PID="$(cat /tmp/continuous_brain_8091.pid)"

# 等待 :8091/chunk 就绪（最多 8 秒）
for _ in $(seq 1 16); do
    if curl --noproxy '*' -sf http://127.0.0.1:8091/health | grep -q '"status": "ok"'; then
        break
    fi
    sleep 0.5
done

echo "--- [1] Initial :8091 /health & free_space /chunk ---" | tee -a "${OUT_FILE}"
curl --noproxy '*' -sf http://127.0.0.1:8091/health | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"
curl --noproxy '*' -sf http://127.0.0.1:8091/chunk | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"

# 2. 启动 Core 6-7 SCHED_FIFO 70 100Hz 连续动作块执行器（运行 10 秒）
echo "--- [2] Running 10s Live 100Hz Closed-Loop (free_space -> POST /goal track_semantic person) ---" | tee -a "${OUT_FILE}"
rm -f /tmp/chunk_executor_live.log
sudo chrt -f 70 taskset -c 6-7 python3 -B "${SCRIPT_DIR}/canfd_chunk_executor.py" \
    --transport socketcan \
    --iface "${IFACE}" \
    --chunk-url "http://127.0.0.1:8091/chunk" \
    --clear-fault \
    --duration-s 10.0 \
    --log-interval-s 0.5 \
    > /tmp/chunk_executor_live.log 2>&1 &
EXEC_PID=$!

# 前 4s 保持 free_space，第 4s 动态切换连续目标为 track_semantic (person, standoff=0.90m)
sleep 4.0
echo "--- [3] Switching Goal via POST /goal -> track_semantic (person @ 0.90m) ---" | tee -a "${OUT_FILE}"
curl --noproxy '*' -sf -X POST http://127.0.0.1:8091/goal \
    -H 'Content-Type: application/json' \
    -d '{"mode":"track_semantic","target_label":"person","standoff_m":0.90,"max_vx_m_s":0.45}' | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"

sleep 2.0
echo "--- [4] Mid-run :8091/chunk (track_semantic active) ---" | tee -a "${OUT_FILE}"
curl --noproxy '*' -sf http://127.0.0.1:8091/chunk | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"

wait "${EXEC_PID}"
echo "--- [5] 100Hz Chunk Executor Trace & JSON Summary ---" | tee -a "${OUT_FILE}"
cat /tmp/chunk_executor_live.log | tee -a "${OUT_FILE}"

echo "--- [6] Post-run Thermal / BPU / can0 ---" | tee -a "${OUT_FILE}"
echo "bpu0_ratio=$(cat /sys/devices/system/bpu/bpu0/ratio 2>/dev/null || echo NA) temp_mC=$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo NA)" | tee -a "${OUT_FILE}"
ip -details -statistics link show "${IFACE}" | tee -a "${OUT_FILE}"
echo "=== DONE Live Continuous Brain Closed-Loop ===" | tee -a "${OUT_FILE}"

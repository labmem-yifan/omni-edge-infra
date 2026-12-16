#!/usr/bin/env bash
set -euo pipefail

# M2 真实内核 cgroup v2 物理硬隔离 + 真实 Linux OOM Killer 击杀实证（RDK X5 端执行）
# 运行期间：
#   - Core 6-7 (SCHED_FIFO 70): canfd_vision_bridge.py 保持 100Hz physical 5Mbps can0 -> STM32H723 闭环；
#   - Core 0-1 (CPUWeight=25): 低优突发 20MB fdatasync 写盘，模拟 Ops-Agent 黑匣子落盘 I/O；
#   - Core 2-5 (MemoryMax=256M, MemorySwapMax=0): 独立内存泄漏进程触发真实内核 cgroup v2 OOM Killer (SIGKILL/137)。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
LOG_DIR="${SCRIPT_DIR}/logs"
OUT_FILE="${LOG_DIR}/2026-12-16-cgroup-oom-isolation-live.txt"
mkdir -p "${LOG_DIR}"

echo "=== M2 Kernel cgroup v2 Isolation + Real OOM Killer Stress Live Proof ===" | tee "${OUT_FILE}"
date -Is | tee -a "${OUT_FILE}"

# 确保 :8090 视觉服务在线
curl --noproxy '*' -sf http://127.0.0.1:8090/health | tee -a "${OUT_FILE}"
echo "" | tee -a "${OUT_FILE}"

rm -f /tmp/oom_bridge.log /tmp/oom_io.log /tmp/oom_stress.log /tmp/oom_stress_blob.bin

# 1. 启动 Core 6-7 SCHED_FIFO 70 100Hz 实时 CAN-FD 桥接（10 秒持续运行）
sudo chrt -f 70 taskset -c 6-7 python3 -B "${SCRIPT_DIR}/canfd_vision_bridge.py" \
    --transport socketcan \
    --iface can0 \
    --vision-url "http://127.0.0.1:8090/snapshot?no_image=1" \
    --nom-vx-mm-s 300 \
    --clear-fault \
    --duration-s 10.0 \
    --log-interval-s 1.0 \
    > /tmp/oom_bridge.log 2>&1 &
BRIDGE_PID=$!

# 等待 1.5s 让 100Hz 实时流稳定在 ACTIVE
sleep 1.5

# 2. 在 Core 0-1 低权重 cgroup v2 下执行 20MB fdatasync 突发写卡（模拟 Ops-Agent 落盘）
echo "--- [Step 2] Core 0-1 CPUWeight=25 20MB fdatasync blackbox I/O burst ---" | tee -a "${OUT_FILE}"
sudo systemd-run --quiet --scope --unit=omni-ops-io-test \
    -p AllowedCPUs=0-1 -p CPUWeight=25 -p MemoryMax=512M \
    python3 -B -c '
import os, time
p = "/tmp/oom_stress_blob.bin"
try:
    t0 = time.perf_counter()
    with open(p, "wb") as f:
        f.write(b"\x5a" * (20 * 1024 * 1024))
        f.flush()
        os.fsync(f.fileno())
    dt = (time.perf_counter() - t0) * 1000.0
    print(f"[ops-io] 20MB fsync finished in {dt:.1f} ms")
finally:
    if os.path.exists(p):
        os.remove(p)
' > /tmp/oom_io.log 2>&1 &
IO_PID=$!

# 3. 在 Core 2-5 MemoryMax=256M MemorySwapMax=0 隔离笼内触发真实 Linux OOM Killer
echo "--- [Step 3] Core 2-5 MemoryMax=256M OOM Killer trigger ---" | tee -a "${OUT_FILE}"
set +e
sudo systemd-run --scope --unit=omni-oom-test \
    -p AllowedCPUs=2-5 -p MemoryMax=256M -p MemorySwapMax=0 \
    python3 -B -c '
buf = []
for i in range(32):
    buf.append(bytearray(16 * 1024 * 1024))
    buf[-1][0] = 1
    buf[-1][-1] = 2
    print(f"alloc_mb={(i+1)*16}", flush=True)
' > /tmp/oom_stress.log 2>&1
OOM_RC=$?
set -e
echo "OOM scope exit_code=${OOM_RC}" | tee -a "${OUT_FILE}"
cat /tmp/oom_stress.log | tee -a "${OUT_FILE}"

wait "${IO_PID}" || true
cat /tmp/oom_io.log | tee -a "${OUT_FILE}"
sudo rm -f /tmp/oom_stress_blob.bin || true

# 4. 等待 10s 实时 CAN-FD 闭环正常结束并汇总
wait "${BRIDGE_PID}"
echo "--- [Step 4] Real-time Core 6-7 SCHED_FIFO 100Hz Bridge Log & Summary ---" | tee -a "${OUT_FILE}"
cat /tmp/oom_bridge.log | tee -a "${OUT_FILE}"

echo "--- [Step 5] Kernel dmesg OOM Killer Proof (omni-oom-test) ---" | tee -a "${OUT_FILE}"
sudo dmesg -T | grep -iE "oom|killed process|memory cgroup" | tail -n 25 | tee -a "${OUT_FILE}"

echo "--- [Step 6] Post-stress can0 stats ---" | tee -a "${OUT_FILE}"
ip -details -statistics link show can0 | tee -a "${OUT_FILE}"
echo "=== DONE cgroup v2 Isolation + Real OOM Proof ===" | tee -a "${OUT_FILE}"

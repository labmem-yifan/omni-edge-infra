#!/usr/bin/env bash
set -eu

# P2.2 RDK X5 真机硬核压测：Python 3.10 vs C++20 + SCHED_FIFO 70 / mlockall + 物理 1M/5Mbps CAN-FD
# 注意：故意不启用 pipefail，防止 | head 触发 SIGPIPE(141) 误杀脚本；严禁 pkill -f。

ROOT_DIR="/home/sunrise/omni-edge-infra"
STRESS_PID=""

cleanup() {
    if [ -n "${STRESS_PID}" ]; then
        kill -TERM "${STRESS_PID}" 2>/dev/null || true
        wait "${STRESS_PID}" 2>/dev/null || true
        STRESS_PID=""
    fi
}
trap cleanup EXIT INT TERM

print_hrut_summary() {
    if command -v hrut_somstatus >/dev/null 2>&1; then
        local out
        out="$(sudo hrut_somstatus 2>/dev/null || true)"
        printf '%s\n' "${out}" | head -n 22
    else
        echo "hrut_somstatus_unavailable"
    fi
}

echo "=== [0] RDK X5 Environment Baseline ==="
echo "DATE: $(date -Iseconds)"
uname -a
g++ --version | head -n 1
python3 --version
echo "CPU_COUNT: $(nproc)"
echo "SCALING_GOVERNOR: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo unknown)"
echo "SCHED_RT_RUNTIME_US: $(cat /proc/sys/kernel/sched_rt_runtime_us 2>/dev/null || echo unknown)"
print_hrut_summary

echo ""
echo "=== [1] Build C++20 RT-Gateway & Cross-Language Wire Parity ==="
bash "${ROOT_DIR}/edge-ros2/cpp_gateway/build_rdkx5.sh"
CPP_BIN="${ROOT_DIR}/edge-ros2/cpp_gateway/rt_gateway_bench"
VERIFY_HEX="$(python3 -c '
import sys
sys.path.insert(0, "/home/sunrise/omni-edge-infra/edge-ros2")
from omni_gateway.proto import CmdActuatorVec, CtrlSpace, EmbodimentType, ExecMode, FsmState
cmd = CmdActuatorVec(
    seq_id=77, a_ts_ms=123456,
    embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
    ctrl_space=int(CtrlSpace.POSITION_TICKS),
    dof_count=4, req_state=int(FsmState.ACTIVE), exec_mode=int(ExecMode.VLA),
    cmd_vec=(1200, 1800, 2400, 2900) + (0,) * 12, chunk_id=9,
)
print(cmd.pack().hex())
')"
echo "PY_HEX: ${VERIFY_HEX}"
CPP_VERIFY="$("${CPP_BIN}" --verify-hex "${VERIFY_HEX}")"
echo "CPP_VERIFY: ${CPP_VERIFY}"
python3 - "${VERIFY_HEX}" "${CPP_VERIFY}" <<'PY'
import json, sys
py_hex = sys.argv[1]
cpp_obj = json.loads(sys.argv[2])
assert cpp_obj["ok"] is True
assert cpp_obj["repacked_hex"] == py_hex, f"mismatch: {cpp_obj['repacked_hex']} != {py_hex}"
print("WIRE_PARITY_PASS")
PY

echo ""
echo "=== [2] Group 1: 100Hz Isolated RT (Core 6, SCHED_FIFO 70, Idle, N=2000) ==="
echo "G1_PY_100HZ_RT:"
sudo taskset -c 6 chrt -f 70 python3 "${ROOT_DIR}/harness/bench_py_vs_cpp.py" \
    --only python --frames 2000 --rate-hz 100 --inject-delay-ms 200
echo "G1_CPP_100HZ_RT:"
sudo taskset -c 6 "${CPP_BIN}" \
    --transport loopback --frames 2000 --rate-hz 100 --rtc on --inject-delay-ms 200 --rt-fifo 70 --mlock

echo ""
echo "=== [3] Group 2: 500Hz Isolated RT under 4-Core stress-ng (Core 2-5 load, Core 6 RT) ==="
taskset -c 2-5 stress-ng --cpu 4 --vm 2 --vm-bytes 256M --timeout 120s --quiet &
STRESS_PID="$!"
sleep 2
echo "STRESS_PID=${STRESS_PID}"
echo "G2_PY_500HZ_RT_STRESSED:"
sudo taskset -c 6 chrt -f 70 python3 "${ROOT_DIR}/harness/bench_py_vs_cpp.py" \
    --only python --frames 10000 --rate-hz 500 --inject-delay-ms 200
echo "G2_CPP_500HZ_RT_STRESSED_RTC_ON:"
sudo taskset -c 6 "${CPP_BIN}" \
    --transport loopback --frames 10000 --rate-hz 500 --rtc on --inject-delay-ms 200 --rt-fifo 70 --mlock
echo "G2_CPP_500HZ_RT_STRESSED_RTC_OFF:"
sudo taskset -c 6 "${CPP_BIN}" \
    --transport loopback --frames 2000 --rate-hz 500 --rtc off --inject-delay-ms 200 --rt-fifo 70 --mlock

echo ""
echo "=== [4] Group 3: 500Hz Co-located CFS Contention (Core 2-5 w/ stress-ng, no RT/no mlock, N=5000) ==="
echo "G3_PY_500HZ_CFS_STRESSED:"
taskset -c 2-5 python3 "${ROOT_DIR}/harness/bench_py_vs_cpp.py" \
    --only python --frames 5000 --rate-hz 500 --inject-delay-ms 200
echo "G3_CPP_500HZ_CFS_STRESSED:"
taskset -c 2-5 "${CPP_BIN}" \
    --transport loopback --frames 5000 --rate-hz 500 --rtc on --inject-delay-ms 200

cleanup
echo "THERMAL_POST_STRESS:"
print_hrut_summary

echo ""
echo "=== [5] Group 4: Physical 1M/5Mbps CAN-FD (can0, TCAN4550 20MHz clock, N=1000 @ 100Hz) ==="
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000 sample-point 0.850 dbitrate 5000000 dsample-point 0.750 fd on
sudo ip link set can0 txqueuelen 1024
sudo ip link set can0 up
echo "CAN0_BEFORE:"
ip -details -statistics link show can0
echo "MCORE_UART_SNAPSHOT:"
if [ -e /dev/ttyACM0 ]; then
    sudo timeout -k 1 2 cat /dev/ttyACM0 || true
else
    echo "NO_TTYACM0"
fi
echo ""
echo "CAN0_CANDUMP_PROBE:"
timeout 1.5 candump -n 5 can0 || true
echo "G4_CPP_100HZ_CAN0_RT:"
sudo taskset -c 6 "${CPP_BIN}" \
    --transport socketcan --iface can0 --frames 1000 --rate-hz 100 --rtc on --inject-delay-ms 200 --rt-fifo 70 --mlock
echo "CAN0_AFTER:"
ip -details -statistics link show can0
echo ""
echo "=== P2.2 RDK X5 BENCHMARK COMPLETE ==="

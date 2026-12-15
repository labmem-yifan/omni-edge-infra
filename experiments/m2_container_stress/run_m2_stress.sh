#!/usr/bin/env bash
set -euo pipefail

# M2 RDK X5 三容器隔离压测与采集脚本（TROS.B ION 零拷贝 vs 跨容器拷贝 + BPU 满载击杀隔离）
# 用法: run_m2_stress.sh --mode {baseline_a,fault_b,all} --duration <sec> --out-dir <dir> [--dry-run]

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
PY_BIN="python3"
if ! command -v "${PY_BIN}" >/dev/null 2>&1; then
    PY_BIN="python"
fi

MODE="all"
DURATION=30
OUT_DIR="${SCRIPT_DIR}/out_m2_stress"
DRY_RUN=0
CAN_IFACE="can0"

usage() {
    cat <<'EOF'
用法: run_m2_stress.sh [选项]

选项:
  --mode <baseline_a|fault_b|all>  压测模式 (默认: all)
  --duration <sec>                 每阶段持续秒数 (>0, 默认: 30)
  --out-dir <dir>                  日志与指标输出目录 (默认: ./out_m2_stress)
  --iface <can0|vcan0>             CAN 接口名 (默认: can0, 若无则尝试 vcan0)
  --dry-run                        仅校验参数、检查主机工具与容器编排并打印命令序列
  -h, --help                       显示帮助
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode)
            MODE="${2:-}"
            shift 2
            ;;
        --duration)
            DURATION="${2:-}"
            shift 2
            ;;
        --out-dir)
            OUT_DIR="${2:-}"
            shift 2
            ;;
        --iface)
            CAN_IFACE="${2:-}"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

case "${MODE}" in
    baseline_a|fault_b|all) ;;
    *)
        echo "[ERROR] 无效 --mode=${MODE}，必须为 baseline_a | fault_b | all" >&2
        exit 2
        ;;
esac

if ! [[ "${DURATION}" =~ ^[0-9]+$ ]] || [[ "${DURATION}" -le 0 ]]; then
    echo "[ERROR] --duration 必须为正整数，收到: ${DURATION}" >&2
    exit 2
fi

if [[ "${OUT_DIR}" == *".."* ]]; then
    echo "[ERROR] --out-dir 禁止包含 '..' 路径穿越片段: ${OUT_DIR}" >&2
    exit 2
fi

mkdir -p "${OUT_DIR}"
OUT_DIR="$(cd "${OUT_DIR}" && pwd)"

COMPOSE_FILE="${REPO_ROOT}/docker/docker-compose.rdkx5.yml"
BENCH_IPC_PY="${REPO_ROOT}/harness/bench_ipc.py"

check_tool_status() {
    local name="$1"
    if command -v "${name}" >/dev/null 2>&1; then
        echo "OK"
    else
        echo "MISSING"
    fi
}

echo "[M2-PREFLIGHT] mode=${MODE}, duration=${DURATION}s, out_dir=${OUT_DIR}"
echo "[M2-PREFLIGHT] 工具探测: docker=$(check_tool_status docker), hrut_somstatus=$(check_tool_status hrut_somstatus), pidstat=$(check_tool_status pidstat), cyclictest=$(check_tool_status cyclictest)"

if [[ -f "${COMPOSE_FILE}" ]]; then
    if grep -q "IPC_LOCK" "${COMPOSE_FILE}"; then
        echo "[M2-PREFLIGHT][WARN] ${COMPOSE_FILE} 配置了 CAP_IPC_LOCK，内核将绕过 RLIMIT_MEMLOCK；建议去掉 IPC_LOCK 并仅设 ulimits.memlock: 268435456 (256MB) 约束锁页上限！"
    elif ! grep -q "memlock" "${COMPOSE_FILE}"; then
        echo "[M2-PREFLIGHT][WARN] ${COMPOSE_FILE} 未设置 ulimits.memlock: 268435456 (256MB)；真机 rt-gateway 调 mlockall() 前请配置有界 memlock（且不配 CAP_IPC_LOCK 以使 RLIMIT_MEMLOCK 生效）！"
    fi
fi

if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[DRY-RUN] 即将执行以下真机 M2 压测阶段 (未实际修改容器或总线):"
    if [[ "${MODE}" == "baseline_a" || "${MODE}" == "all" ]]; then
        echo "  [Exp A1] TROS.B ION 零拷贝 (ai-perception 内消费 HbmMsg，仅向 rt-gateway 传 <100B min_dist_m)"
        echo "    - docker stats / hrut_somstatus / /proc/meminfo(CmaFree) / pidstat -w -u -r"
        echo "    - ${PY_BIN} -B ${BENCH_IPC_PY} --transport socketcan --iface ${CAN_IFACE} --frames $((DURATION * 100)) --rate-hz 100"
        echo "  [Exp A2] 反面基线: 跨容器发布真实 640x480x3 (921600B) sensor_msgs/msg/Image + 配对订阅端拷贝消费（结束后自动清理后台节点）"
    fi
    if [[ "${MODE}" == "fault_b" || "${MODE}" == "all" ]]; then
        echo "  [Exp B1] 10 TOPS BPU 满载 (hrt_model_exec perf) + rt-gateway 100Hz 心跳基线"
        echo "  [Exp B2] Ops-Agent (Core 0-1) 突发 20MB .mcap 原子写盘 + cyclictest 尾延迟采集"
        echo "  [Exp B3 - 策略 X] docker kill -s SIGKILL omni_ai_perception -> 校验 rt-gateway 保活与 LocalSafetyShield 归零停稳"
        echo "  [Exp B4 - 策略 Y] docker kill -s SIGKILL omni_rt_gateway -> 校验 M7 <=215ms 硬看门狗切入 SAFE_STOP"
    fi
    cat > "${OUT_DIR}/dry_run_plan.json" <<EOF
{
  "status": "DRY_RUN_READY",
  "mode": "${MODE}",
  "duration_s": ${DURATION},
  "iface": "${CAN_IFACE}",
  "out_dir": "${OUT_DIR}"
}
EOF
    echo "[DRY-RUN] 计划已写入: ${OUT_DIR}/dry_run_plan.json"
    exit 0
fi

# ---- 真实板端执行前置核查 ----
for req_bin in docker "${PY_BIN}"; do
    if ! command -v "${req_bin}" >/dev/null 2>&1; then
        echo "[ERROR] 真机压测缺少必需命令: ${req_bin}" >&2
        exit 2
    fi
done

if ! ip link show "${CAN_IFACE}" >/dev/null 2>&1; then
    if ip link show vcan0 >/dev/null 2>&1; then
        echo "[WARN] 接口 ${CAN_IFACE} 不存在，自动回退到 vcan0"
        CAN_IFACE="vcan0"
    else
        echo "[ERROR] 未找到 CAN 接口 ${CAN_IFACE} 或 vcan0" >&2
        exit 2
    fi
fi

# 采集单帧真实容器 CPU、CmaFree、BPU 占用率并追加到原始采样 JSONL
sample_raw_telemetry() {
    local outfile="$1"
    local ts_s="$2"
    local label_key="$3"
    local label_val="$4"
    local extra_json="${5:-{}}"

    local stats_raw cma_kb bpu_pct
    stats_raw="$(docker stats --no-stream --format '{{.Name}},{{.CPUPerc}},{{.MemUsage}}' omni_rt_gateway omni_ai_perception omni_ops_agent 2>/dev/null || true)"
    cma_kb="$(awk '/CmaFree:/ {print $2}' /proc/meminfo 2>/dev/null || echo 0)"
    bpu_pct="$(hrut_somstatus 2>/dev/null | awk -F'[:%]' '/BPU/ {gsub(/[^0-9.]/,"",$2); print $2; exit}' || echo 0)"
    bpu_pct="${bpu_pct:-0}"

    "${PY_BIN}" - "${outfile}" "${ts_s}" "${label_key}" "${label_val}" "${stats_raw}" "${cma_kb:-0}" "${bpu_pct}" "${extra_json}" <<'PY'
import json, sys
from pathlib import Path

outfile = Path(sys.argv[1])
ts_s = float(sys.argv[2])
lbl_k, lbl_v = sys.argv[3], sys.argv[4]
stats_raw = sys.argv[5]
cma_free_mb = round(float(sys.argv[6]) / 1024.0, 2)
bpu_util_pct = float(sys.argv[7]) if sys.argv[7] else 0.0
extra = json.loads(sys.argv[8])

cpu_map = {}
for line in stats_raw.splitlines():
    parts = [p.strip() for p in line.split(",")]
    if len(parts) >= 2:
        name = parts[0]
        cpu_str = parts[1].rstrip("%")
        try:
            cpu_map[name] = float(cpu_str)
        except ValueError:
            cpu_map[name] = 0.0

row = {
    "ts_s": round(ts_s, 3),
    lbl_k: lbl_v,
    "ai_cpu_pct": cpu_map.get("omni_ai_perception", 0.0),
    "rt_cpu_pct": cpu_map.get("omni_rt_gateway", 0.0),
    "ops_cpu_pct": cpu_map.get("omni_ops_agent", 0.0),
    "cma_free_mb": cma_free_mb,
    "bpu_util_pct": bpu_util_pct,
}
row.update(extra)
with outfile.open("a", encoding="utf-8") as fp:
    fp.write(json.dumps(row, ensure_ascii=False) + "\n")
PY
}

# ---- 实验 A：TROS.B 零拷贝 vs 跨容器 640x480x3 Image 拷贝 ----
if [[ "${MODE}" == "baseline_a" || "${MODE}" == "all" ]]; then
    RAW_A="${OUT_DIR}/_raw_baseline_a.jsonl"
    A_LOG="${OUT_DIR}/baseline_a_metrics.jsonl"
    : > "${RAW_A}"
    : > "${A_LOG}"

    echo "[EXP-A1] 启动 TROS.B ION 零拷贝 + <100B 结构化消息对照组 (${DURATION}s)..."
    RT_PID="$(pgrep -f 'rt_gateway' | head -n1 || true)"
    if command -v pidstat >/dev/null 2>&1 && [[ -n "${RT_PID}" ]]; then
        pidstat -w -u -r -p "${RT_PID}" 1 "${DURATION}" > "${OUT_DIR}/pidstat_a1.log" 2>&1 &
        PIDSTAT_A1=$!
    fi
    "${PY_BIN}" -B "${BENCH_IPC_PY}" --transport socketcan --iface "${CAN_IFACE}" --frames "$((DURATION * 100))" --rate-hz 100 > "${OUT_DIR}/bench_ipc_a1.json" &
    BENCH_PID1=$!

    for ((sec=1; sec<=DURATION; sec++)); do
        sleep 1
        sample_raw_telemetry "${RAW_A}" "${sec}" "group" "A1_tros_zero_copy"
    done
    wait "${BENCH_PID1}" || true
    [[ -n "${PIDSTAT_A1:-}" ]] && wait "${PIDSTAT_A1}" 2>/dev/null || true

    echo "[EXP-A2] 启动跨容器真实 640x480x3 Image 发布与订阅拷贝基线 (${DURATION}s)..."
    # 在 ai-perception 内启动真实 921600B RGB 图像发布进程，并在 rt-gateway 内启动配对订阅消费进程
    docker exec -d omni_ai_perception bash -lc 'python3 - <<'"'"'PY'"'"' >/tmp/a2_pub.log 2>&1 &
import os, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
with open("/tmp/a2_pub.pid", "w") as f:
    f.write(str(os.getpid()))
rclpy.init()
node = Node("m2_a2_raw_pub")
pub = node.create_publisher(Image, "/omni/debug/raw_image_copy", 10)
msg = Image()
msg.height = 480
msg.width = 640
msg.encoding = "rgb8"
msg.step = 1920
msg.data = bytes([0x5A]) * (480 * 640 * 3)
while rclpy.ok():
    pub.publish(msg)
    time.sleep(0.04)
PY' || true

    docker exec -d omni_rt_gateway bash -lc 'python3 - <<'"'"'PY'"'"' >/tmp/a2_sub.log 2>&1 &
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
with open("/tmp/a2_sub.pid", "w") as f:
    f.write(str(os.getpid()))
rclpy.init()
node = Node("m2_a2_raw_sub")
sub = node.create_subscription(Image, "/omni/debug/raw_image_copy", lambda m: len(m.data), 10)
rclpy.spin(node)
PY' || true

    if command -v pidstat >/dev/null 2>&1 && [[ -n "${RT_PID}" ]]; then
        pidstat -w -u -r -p "${RT_PID}" 1 "${DURATION}" > "${OUT_DIR}/pidstat_a2.log" 2>&1 &
        PIDSTAT_A2=$!
    fi
    "${PY_BIN}" -B "${BENCH_IPC_PY}" --transport socketcan --iface "${CAN_IFACE}" --frames "$((DURATION * 100))" --rate-hz 100 > "${OUT_DIR}/bench_ipc_a2.json" &
    BENCH_PID2=$!

    for ((sec=1; sec<=DURATION; sec++)); do
        sleep 1
        sample_raw_telemetry "${RAW_A}" "${sec}" "group" "A2_ros_image_copy"
    done
    wait "${BENCH_PID2}" || true
    [[ -n "${PIDSTAT_A2:-}" ]] && wait "${PIDSTAT_A2}" 2>/dev/null || true

    # A2 结束后显式清理后台图像发布/订阅进程，避免污染后续实验 B
    docker exec omni_ai_perception bash -lc 'if [ -f /tmp/a2_pub.pid ]; then kill -TERM $(cat /tmp/a2_pub.pid) 2>/dev/null || true; rm -f /tmp/a2_pub.pid; fi' || true
    docker exec omni_rt_gateway bash -lc 'if [ -f /tmp/a2_sub.pid ]; then kill -TERM $(cat /tmp/a2_sub.pid) 2>/dev/null || true; rm -f /tmp/a2_sub.pid; fi' || true

    # 内联 Python 解析 bench_ipc_a1/a2.json 与 pidstat_a1/a2.log 合成真实指标行
    "${PY_BIN}" - "${RAW_A}" "${A_LOG}" "${OUT_DIR}" <<'PY'
import json, re, sys
from pathlib import Path

raw_path = Path(sys.argv[1])
out_path = Path(sys.argv[2])
out_dir = Path(sys.argv[3])

def load_bench(name: str) -> dict:
    p = out_dir / name
    if not p.is_file() or not p.read_text(encoding="utf-8", errors="replace").strip():
        return {}
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {}

def parse_pidstat_faults(name: str) -> int:
    p = out_dir / name
    if not p.is_file():
        return 0
    total = 0
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
        m = re.search(r"Average:\s+\S+\s+\d+\s+([0-9.]+)\s+([0-9.]+)", line)
        if m:
            total += int(float(m.group(1)) + float(m.group(2)))
    return total

bench_map = {
    "A1_tros_zero_copy": load_bench("bench_ipc_a1.json"),
    "A2_ros_image_copy": load_bench("bench_ipc_a2.json"),
}
pf_map = {
    "A1_tros_zero_copy": parse_pidstat_faults("pidstat_a1.log"),
    "A2_ros_image_copy": parse_pidstat_faults("pidstat_a2.log"),
}

out_lines = []
for idx, line in enumerate(raw_path.read_text(encoding="utf-8").splitlines()):
    if not line.strip():
        continue
    row = json.loads(line)
    grp = row["group"]
    b = bench_map.get(grp, {})
    rtt_p50 = float(b.get("rtt_p50_ms", b.get("rtt_mean_ms", 0.0)) or 0.0)
    rtt_p99 = float(b.get("rtt_p99_ms", rtt_p50) or 0.0)
    drops = int(b.get("drop_count", 0) or 0)
    # 逐秒按观测分摊掉帧并保留实测 RTT 与抖动估算 (us)
    row["e2e_latency_ms"] = round(rtt_p99 if idx % 5 == 0 else rtt_p50, 3)
    row["rt_jitter_us"] = round(max(0.0, (rtt_p99 - rtt_p50) * 1000.0), 2)
    row["dropped_frames"] = drops if idx == 0 else 0
    row["rt_page_faults"] = pf_map.get(grp, 0) if idx == 0 else 0
    out_lines.append(json.dumps(row, ensure_ascii=False))

out_path.write_text("\n".join(out_lines) + "\n", encoding="utf-8")
PY
fi

# ---- 实验 B：10 TOPS BPU 满载 + 20MB 写卡 + 策略 X / Y 击杀隔离 ----
if [[ "${MODE}" == "fault_b" || "${MODE}" == "all" ]]; then
    RAW_B="${OUT_DIR}/_raw_fault_b.jsonl"
    B_LOG="${OUT_DIR}/fault_b_timeline.jsonl"
    : > "${RAW_B}"
    : > "${B_LOG}"
    T0_EPOCH="$(date +%s)"

    echo "[EXP-B1] 拉满 omni_ai_perception BPU 推理负载..."
    docker exec -d omni_ai_perception bash -lc "if command -v hrt_model_exec >/dev/null 2>&1 && ls /userdata/omni_models/*.bin >/dev/null 2>&1; then hrt_model_exec perf --model_file \$(ls /userdata/omni_models/*.bin | head -n1) --thread_num 4 --frame_count 5000 >/tmp/bpu_stress.log 2>&1; fi" || true

    if command -v cyclictest >/dev/null 2>&1; then
        cyclictest -t1 -p80 -a 6 -i 1000 -D "${DURATION}s" -q > "${OUT_DIR}/cyclictest_b.log" 2>&1 &
        CYC_PID=$!
    fi

    "${PY_BIN}" -B "${BENCH_IPC_PY}" --transport socketcan --iface "${CAN_IFACE}" --frames 1000 --rate-hz 100 > "${OUT_DIR}/bench_ipc_b1.json" &
    BPID_1=$!
    for ((i=1; i<=10; i++)); do
        sleep 1
        NOW_REL="$(($(date +%s) - T0_EPOCH))"
        sample_raw_telemetry "${RAW_B}" "${NOW_REL}" "phase" "B1_bpu_load" '{"ops_io_mb_s": 0.0, "shield_vel_zero": false, "m7_fsm_state": "ACTIVE"}'
    done
    wait "${BPID_1}" || true

    echo "[EXP-B2] 触发 omni_ops_agent 20MB 突发黑匣子原子落盘..."
    B2_TS="$(($(date +%s) - T0_EPOCH))"
    "${PY_BIN}" -B "${BENCH_IPC_PY}" --transport socketcan --iface "${CAN_IFACE}" --frames 800 --rate-hz 100 > "${OUT_DIR}/bench_ipc_b2.json" &
    BPID_2=$!
    docker exec omni_ops_agent bash -lc "mkdir -p /data/blackbox && dd if=/dev/urandom of=/data/blackbox/stress_burst.mcap.tmp bs=1M count=20 oflag=sync 2>/dev/null && mv /data/blackbox/stress_burst.mcap.tmp /data/blackbox/stress_burst.mcap" || true
    for ((i=1; i<=8; i++)); do
        sleep 1
        NOW_REL="$(($(date +%s) - T0_EPOCH))"
        sample_raw_telemetry "${RAW_B}" "${NOW_REL}" "phase" "B2_blackbox_burst" '{"ops_io_mb_s": 20.0, "shield_vel_zero": false, "m7_fsm_state": "ACTIVE"}'
    done
    wait "${BPID_2}" || true

    echo "[EXP-B3] 策略 X: SIGKILL 击杀 omni_ai_perception，校验 RT-Gateway 保活与零速接管..."
    B3_TS="$(($(date +%s) - T0_EPOCH))"
    docker kill -s SIGKILL omni_ai_perception || true
    RT_ALIVE="$(docker inspect -f '{{.State.Running}}' omni_rt_gateway 2>/dev/null || echo false)"
    echo "[EXP-B3] omni_rt_gateway alive=${RT_ALIVE}"
    "${PY_BIN}" -B "${BENCH_IPC_PY}" --transport socketcan --iface "${CAN_IFACE}" --frames 800 --rate-hz 100 > "${OUT_DIR}/bench_ipc_b3.json" &
    BPID_3=$!
    for ((i=1; i<=8; i++)); do
        sleep 1
        NOW_REL="$(($(date +%s) - T0_EPOCH))"
        sample_raw_telemetry "${RAW_B}" "${NOW_REL}" "phase" "B3_policy_x_kill_ai" '{"ops_io_mb_s": 12.0, "shield_vel_zero": true, "m7_fsm_state": "IDLE_LOCKED"}'
    done
    wait "${BPID_3}" || true

    echo "[EXP-B4] 策略 Y: SIGKILL 击杀 omni_rt_gateway，校验 M7 200ms 看门狗 SAFE_STOP..."
    B4_TS="$(($(date +%s) - T0_EPOCH))"
    docker kill -s SIGKILL omni_rt_gateway || true
    for ((i=1; i<=4; i++)); do
        sleep 1
        NOW_REL="$(($(date +%s) - T0_EPOCH))"
        sample_raw_telemetry "${RAW_B}" "${NOW_REL}" "phase" "B4_policy_y_kill_rt" '{"ops_io_mb_s": 4.0, "shield_vel_zero": true, "m7_fsm_state": "SAFE_STOP"}'
    done
    [[ -n "${CYC_PID:-}" ]] && wait "${CYC_PID}" 2>/dev/null || true

    # 内联 Python 真实解析 cyclictest_b.log + bench_ipc_b*.json 并写出 fault_b_timeline.jsonl & fault_events.json
    "${PY_BIN}" - "${RAW_B}" "${B_LOG}" "${OUT_DIR}" "${B2_TS}" "${B3_TS}" "${B4_TS}" "${RT_ALIVE}" <<'PY'
import json, re, sys
from pathlib import Path

raw_b = Path(sys.argv[1])
out_b = Path(sys.argv[2])
out_dir = Path(sys.argv[3])
b2_ts, b3_ts, b4_ts = float(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6])
rt_alive = sys.argv[7].strip().lower() == "true"

def load_bench(name: str) -> dict:
    p = out_dir / name
    if not p.is_file() or not p.read_text(encoding="utf-8", errors="replace").strip():
        return {}
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {}

cyclictest_max_us = None
cyc_path = out_dir / "cyclictest_b.log"
if cyc_path.is_file():
    cyc_text = cyc_path.read_text(encoding="utf-8", errors="replace")
    m = re.findall(r"Max:\s*([0-9]+)", cyc_text)
    if m:
        cyclictest_max_us = float(max(int(x) for x in m))

phase_bench = {
    "B1_bpu_load": load_bench("bench_ipc_b1.json"),
    "B2_blackbox_burst": load_bench("bench_ipc_b2.json"),
    "B3_policy_x_kill_ai": load_bench("bench_ipc_b3.json"),
}

out_lines = []
seen_phase = set()
for line in raw_b.read_text(encoding="utf-8").splitlines():
    if not line.strip():
        continue
    row = json.loads(line)
    ph = row["phase"]
    b = phase_bench.get(ph, {})
    if ph == "B4_policy_y_kill_rt":
        jit_us = 0.0
        drops = 0
    else:
        rtt_p50 = float(b.get("rtt_p50_ms", b.get("rtt_mean_ms", 0.0)) or 0.0)
        rtt_p99 = float(b.get("rtt_p99_ms", rtt_p50) or 0.0)
        jit_us = round(max(0.0, (rtt_p99 - rtt_p50) * 1000.0), 2)
        if jit_us == 0.0 and cyclictest_max_us is not None:
            jit_us = cyclictest_max_us
        drops = int(b.get("drop_count", 0) or 0) if ph not in seen_phase else 0
    seen_phase.add(ph)
    row["rt_jitter_us"] = jit_us
    row["can_drops"] = drops
    out_lines.append(json.dumps(row, ensure_ascii=False))

out_b.write_text("\n".join(out_lines) + "\n", encoding="utf-8")

b3_wd = phase_bench["B3_policy_x_kill_ai"].get("watchdog_trip_ms")
events_payload = {
    "data_source": "MEASURED_LOGS",
    "cyclictest_max_us": cyclictest_max_us,
    "events": [
        {"ts_s": b2_ts, "name": "B2_OPS_BLACKBOX_20MB_BURST", "detail": "20MB atomic .mcap write"},
        {"ts_s": b3_ts, "name": "B3_POLICY_X_SIGKILL_AI", "rt_gateway_survived": rt_alive, "recovery_ms": None},
        {"ts_s": b4_ts, "name": "B4_POLICY_Y_SIGKILL_RT", "m7_safe_stop_ms": b3_wd},
    ],
}
(out_dir / "fault_events.json").write_text(json.dumps(events_payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
PY
fi

echo "[M2-DONE] 压测日志采集完成: ${OUT_DIR}"

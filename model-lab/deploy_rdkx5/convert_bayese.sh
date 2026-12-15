#!/usr/bin/env bash
set -euo pipefail

# RDK X5 (Sunrise 5 / BPU bayes-e) OpenExplorer 一键离线验证与 .bin 编译脚本
# 支持两种执行模式：
#   1. 已身处 OpenExplorer Docker 容器内（或指定 --docker-image local）：直接执行 4 步编译流水线；
#   2. 在 WSL2 宿主机：自动校验 YAML 后通过 `docker run --rm -v ...` 拉起 OpenExplorer 容器执行。

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY_BIN="python3"
if ! command -v "${PY_BIN}" >/dev/null 2>&1; then
    PY_BIN="python"
fi

CONFIG_PATH=""
ONNX_PATH=""
BUNDLE_DIR=""
OUT_DIR=""
DOCKER_IMAGE="auto"
DRY_RUN=0
STRICT_CPU_GATE=0

usage() {
    cat <<'EOF'
用法: convert_bayese.sh --config <yaml> [选项]

必需参数:
  --config <yaml>           OpenExplorer YAML 配置文件路径

可选参数:
  --onnx <onnx>             覆盖 YAML 中的 onnx_model 路径
  --bundle-dir <dir>        包含 ONNX 与 calib_* 校准集的目录 (默认: YAML 所在目录)
  --out-dir <dir>           产物与 convert_report.json 输出目录 (默认: ./out_bayese)
  --docker-image <img|local>
                            OpenExplorer 镜像名或 'local' (默认: auto, 容器内直跑/宿主机 docker run)
  --strict-cpu-gate         若 checker 检出 CPU Fallback 算子则返回非零退出码
  --dry-run                 仅做离线 YAML/校准一致性门禁并打印即将执行的命令
  -h, --help                显示帮助
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --config)
            CONFIG_PATH="${2:-}"
            shift 2
            ;;
        --onnx)
            ONNX_PATH="${2:-}"
            shift 2
            ;;
        --bundle-dir)
            BUNDLE_DIR="${2:-}"
            shift 2
            ;;
        --out-dir)
            OUT_DIR="${2:-}"
            shift 2
            ;;
        --docker-image)
            DOCKER_IMAGE="${2:-}"
            shift 2
            ;;
        --strict-cpu-gate)
            STRICT_CPU_GATE=1
            shift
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

if [[ -z "${CONFIG_PATH}" ]]; then
    echo "[ERROR] 必须提供 --config <yaml>" >&2
    usage >&2
    exit 2
fi

if [[ ! -f "${CONFIG_PATH}" ]]; then
    echo "[ERROR] 找不到配置文件: ${CONFIG_PATH}" >&2
    exit 2
fi

if [[ -z "${BUNDLE_DIR}" ]]; then
    BUNDLE_DIR="$(cd "$(dirname "${CONFIG_PATH}")" && pwd)"
else
    BUNDLE_DIR="$(cd "${BUNDLE_DIR}" && pwd)"
fi

if [[ -z "${OUT_DIR}" ]]; then
    OUT_DIR="${BUNDLE_DIR}/out_bayese"
fi
mkdir -p "${OUT_DIR}"
OUT_DIR="$(cd "${OUT_DIR}" && pwd)"

# ---- 离线 YAML 强门禁校验（无 Docker 环境也可运行） ----
VALIDATOR_PY="${SCRIPT_DIR}/gen_ptq_calib.py"
if [[ ! -f "${VALIDATOR_PY}" ]]; then
    echo "[ERROR] 缺少校验脚本: ${VALIDATOR_PY}" >&2
    exit 2
fi

echo "[GATE] 校验 YAML 架构 (march: bayes-e) 与 PTQ preprocess_on 一致性..."
"${PY_BIN}" "${VALIDATOR_PY}" --validate-only --validate-yaml "${CONFIG_PATH}" >/dev/null

# 使用纯标准库提取 YAML 关键字段并核验严禁字样
CFG_KV="$("${PY_BIN}" - "${CONFIG_PATH}" "${ONNX_PATH}" "${SCRIPT_DIR}" <<'PY'
import json, sys
from pathlib import Path
sys.path.insert(0, sys.argv[3])
import gen_ptq_calib as gpc

cfg_path = Path(sys.argv[1]).resolve()
raw_text = cfg_path.read_text(encoding="utf-8")
for banned in ("nash-e", "bernoulli2"):
    # 仅扫描非注释行的配置值，避免注释中的防错提醒触发误报
    for line in raw_text.splitlines():
        code_part = line.split("#", 1)[0]
        if banned in code_part:
            raise SystemExit(f"[ERROR] {cfg_path} 配置值中检测到禁止架构 {banned!r}，RDK X5 仅允许 bayes-e")

cfg = gpc.parse_simple_yaml(cfg_path)
mp = cfg.get("model_parameters", {})
onnx_override = sys.argv[2].strip()
onnx_model = onnx_override if onnx_override else str(mp.get("onnx_model", "")).strip()
prefix = str(mp.get("output_model_file_prefix", "model_bayese")).strip()
print(json.dumps({"onnx_model": onnx_model, "prefix": prefix}))
PY
)"

EFFECTIVE_ONNX="$("${PY_BIN}" -c "import json,sys; print(json.loads(sys.argv[1])['onnx_model'])" "${CFG_KV}")"
MODEL_PREFIX="$("${PY_BIN}" -c "import json,sys; print(json.loads(sys.argv[1])['prefix'])" "${CFG_KV}")"

if [[ -z "${EFFECTIVE_ONNX}" ]]; then
    echo "[ERROR] YAML 未指定 onnx_model 且未传入 --onnx" >&2
    exit 2
fi

if [[ "${EFFECTIVE_ONNX}" != /* ]]; then
    EFFECTIVE_ONNX_ABS="${BUNDLE_DIR}/${EFFECTIVE_ONNX}"
else
    EFFECTIVE_ONNX_ABS="${EFFECTIVE_ONNX}"
fi

ONNX_BASENAME="$(basename "${EFFECTIVE_ONNX_ABS}")"
SIM_ONNX_NAME="${ONNX_BASENAME%.onnx}_sim.onnx"
SIM_ONNX_PATH="${OUT_DIR}/${SIM_ONNX_NAME}"
OUT_BIN_PATH="${OUT_DIR}/${MODEL_PREFIX}.bin"
EFFECTIVE_YAML="${OUT_DIR}/effective_bayese.yaml"

# 决定运行模式：local（已在容器内）或 docker run（WSL2 宿主机）
EXEC_MODE="local"
if [[ "${DOCKER_IMAGE}" == "auto" ]]; then
    if command -v hb_mapper >/dev/null 2>&1; then
        EXEC_MODE="local"
    else
        EXEC_MODE="docker"
        DOCKER_IMAGE="openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8"
    fi
elif [[ "${DOCKER_IMAGE}" == "local" ]]; then
    EXEC_MODE="local"
else
    EXEC_MODE="docker"
fi

# 生成运行期有效 YAML（将 working_dir 与 onnx_model 指向简化后路径，不污染源码仓原始 YAML）
"${PY_BIN}" - "${CONFIG_PATH}" "${EFFECTIVE_YAML}" "${SIM_ONNX_PATH}" "${OUT_DIR}" <<'PY'
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text(encoding="utf-8").splitlines()
dst_path = Path(sys.argv[2])
sim_onnx = sys.argv[3]
out_dir = sys.argv[4]

out_lines = []
for line in src:
    stripped = line.lstrip()
    if stripped.startswith("onnx_model:"):
        indent = line[: len(line) - len(stripped)]
        out_lines.append(f'{indent}onnx_model: "{sim_onnx}"')
    elif stripped.startswith("working_dir:"):
        indent = line[: len(line) - len(stripped)]
        out_lines.append(f'{indent}working_dir: "{out_dir}"')
    else:
        out_lines.append(line)
dst_path.write_text("\n".join(out_lines) + "\n", encoding="utf-8")
PY

CMD_STEP1="onnxsim \"${EFFECTIVE_ONNX_ABS}\" \"${SIM_ONNX_PATH}\""
CMD_STEP2="hb_mapper checker --model-type onnx --march bayes-e --model \"${SIM_ONNX_PATH}\""
CMD_STEP3="hb_mapper makertbin --model-type onnx --config \"${EFFECTIVE_YAML}\""
CMD_STEP4="hb_perf \"${OUT_BIN_PATH}\""

if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[DRY-RUN] YAML 校验通过 (${CONFIG_PATH})"
    echo "[DRY-RUN] exec_mode=${EXEC_MODE}, docker_image=${DOCKER_IMAGE}"
    if [[ ! -f "${EFFECTIVE_ONNX_ABS}" ]]; then
        echo "[DRY-RUN][INFO] 待转换 ONNX 尚未落盘 (${EFFECTIVE_ONNX_ABS})，真机转换前请放入 --bundle-dir"
    fi
    echo "[DRY-RUN] 即将执行的 4 步命令序列:"
    echo "  Step 1 (图简化):     ${CMD_STEP1}"
    echo "  Step 2 (算子检查):   ${CMD_STEP2}"
    echo "  Step 3 (INT8 编译):  ${CMD_STEP3}"
    echo "  Step 4 (离线剖析):   ${CMD_STEP4}"
    if [[ "${EXEC_MODE}" == "docker" ]]; then
        echo "  Docker 包装命令:"
        echo "    docker run --rm -v \"${BUNDLE_DIR}:${BUNDLE_DIR}\" -v \"${OUT_DIR}:${OUT_DIR}\" -w \"${BUNDLE_DIR}\" \"${DOCKER_IMAGE}\" bash -lc '<Step 1..4>'"
    fi

    "${PY_BIN}" - "${OUT_DIR}/convert_report.json" "${CONFIG_PATH}" "${EFFECTIVE_ONNX_ABS}" "${OUT_BIN_PATH}" "${EXEC_MODE}" "${DOCKER_IMAGE}" "${CMD_STEP1}" "${CMD_STEP2}" "${CMD_STEP3}" "${CMD_STEP4}" <<'PY'
import json, sys
from pathlib import Path

report = {
    "status": "DRY_RUN_VALIDATED",
    "march": "bayes-e",
    "config_path": sys.argv[2],
    "onnx_path": sys.argv[3],
    "expected_bin_path": sys.argv[4],
    "exec_mode": sys.argv[5],
    "docker_image": sys.argv[6],
    "yaml_gate_passed": True,
    "planned_steps": [
        {"step": 1, "name": "onnxsim", "cmd": sys.argv[7]},
        {"step": 2, "name": "hb_mapper_checker", "cmd": sys.argv[8]},
        {"step": 3, "name": "hb_mapper_makertbin", "cmd": sys.argv[9]},
        {"step": 4, "name": "hb_perf", "cmd": sys.argv[10]},
    ],
}
Path(sys.argv[1]).write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
PY
    echo "[DRY-RUN] 已写出报告: ${OUT_DIR}/convert_report.json"
    exit 0
fi

# ---- 真实执行模式 ----
if [[ ! -f "${EFFECTIVE_ONNX_ABS}" ]]; then
    echo "[ERROR] 找不到待转换的 ONNX 文件: ${EFFECTIVE_ONNX_ABS}" >&2
    exit 2
fi

if [[ "${EXEC_MODE}" == "docker" ]]; then
    if ! command -v docker >/dev/null 2>&1; then
        echo "[ERROR] 当前环境既无 hb_mapper 也无 docker CLI，请先安装 Docker 或使用 --dry-run" >&2
        exit 2
    fi
    echo "[DOCKER] 通过 ${DOCKER_IMAGE} 启动 OpenExplorer 编译..."
    INNER_SCRIPT="${OUT_DIR}/_run_inside_oe.sh"
    cat > "${INNER_SCRIPT}" <<EOF
#!/usr/bin/env bash
set -euo pipefail
cd "${BUNDLE_DIR}"
echo "[Step 1/4] onnxsim 图简化..."
onnxsim "${EFFECTIVE_ONNX_ABS}" "${SIM_ONNX_PATH}"
echo "[Step 2/4] hb_mapper checker (bayes-e)..."
hb_mapper checker --model-type onnx --march bayes-e --model "${SIM_ONNX_PATH}" | tee "${OUT_DIR}/checker.log"
echo "[Step 3/4] hb_mapper makertbin (INT8 PTQ)..."
hb_mapper makertbin --model-type onnx --config "${EFFECTIVE_YAML}" | tee "${OUT_DIR}/makertbin.log"
echo "[Step 4/4] hb_perf 离线剖析..."
hb_perf "${OUT_BIN_PATH}" | tee "${OUT_DIR}/hb_perf.log"
EOF
    chmod +x "${INNER_SCRIPT}"
    docker run --rm \
        -v "${BUNDLE_DIR}:${BUNDLE_DIR}" \
        -v "${OUT_DIR}:${OUT_DIR}" \
        -w "${BUNDLE_DIR}" \
        "${DOCKER_IMAGE}" \
        bash "${INNER_SCRIPT}"
else
    for tool_bin in onnxsim hb_mapper hb_perf; do
        if ! command -v "${tool_bin}" >/dev/null 2>&1; then
            echo "[ERROR] 容器/本机缺少工具: ${tool_bin}" >&2
            exit 2
        fi
    done
    cd "${BUNDLE_DIR}"
    echo "[Step 1/4] onnxsim 图简化..."
    onnxsim "${EFFECTIVE_ONNX_ABS}" "${SIM_ONNX_PATH}"
    echo "[Step 2/4] hb_mapper checker (bayes-e)..."
    hb_mapper checker --model-type onnx --march bayes-e --model "${SIM_ONNX_PATH}" | tee "${OUT_DIR}/checker.log"
    echo "[Step 3/4] hb_mapper makertbin (INT8 PTQ)..."
    hb_mapper makertbin --model-type onnx --config "${EFFECTIVE_YAML}" | tee "${OUT_DIR}/makertbin.log"
    echo "[Step 4/4] hb_perf 离线剖析..."
    hb_perf "${OUT_BIN_PATH}" | tee "${OUT_DIR}/hb_perf.log"
fi

# 解析 checker.log / hb_perf.log 并输出 CPU Fallback 门禁告警与 convert_report.json
"${PY_BIN}" - "${OUT_DIR}" "${CONFIG_PATH}" "${EFFECTIVE_ONNX_ABS}" "${OUT_BIN_PATH}" "${STRICT_CPU_GATE}" <<'PY'
import json, re, sys
from pathlib import Path

out_dir = Path(sys.argv[1])
cfg_path, onnx_path, bin_path = sys.argv[2], sys.argv[3], sys.argv[4]
strict_gate = int(sys.argv[5])

checker_log = (out_dir / "checker.log").read_text(encoding="utf-8", errors="replace") if (out_dir / "checker.log").is_file() else ""
perf_log = (out_dir / "hb_perf.log").read_text(encoding="utf-8", errors="replace") if (out_dir / "hb_perf.log").is_file() else ""

cpu_lines = [
    line.strip()
    for line in checker_log.splitlines()
    if re.search(r"\bCPU\b|fallback|not support", line, re.IGNORECASE)
]
cpu_fallback = len(cpu_lines) > 0

fps_match = re.search(r"(?:FPS|fps)\s*[:=]\s*([0-9]+(?:\.[0-9]+)?)", perf_log)
lat_match = re.search(r"(?:latency|time)\s*[:=]\s*([0-9]+(?:\.[0-9]+)?)\s*(?:ms|us)?", perf_log, re.IGNORECASE)

report = {
    "status": "CPU_FALLBACK_WARN" if cpu_fallback else "PASS",
    "march": "bayes-e",
    "config_path": cfg_path,
    "onnx_path": onnx_path,
    "bin_path": bin_path,
    "bin_exists": Path(bin_path).is_file(),
    "cpu_fallback_detected": cpu_fallback,
    "cpu_fallback_lines": cpu_lines[:20],
    "hb_perf_estimated_fps": float(fps_match.group(1)) if fps_match else None,
    "hb_perf_estimated_latency": float(lat_match.group(1)) if lat_match else None,
}
(out_dir / "convert_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

if cpu_fallback:
    print("[GATE][WARN] hb_mapper checker 检测到 CPU Fallback 算子，可能引发 BPU->DDR->CPU 拷贝抖动:")
    for ln in cpu_lines[:10]:
        print(f"  - {ln}")
    if strict_gate:
        raise SystemExit(3)
else:
    print("[GATE][PASS] hb_mapper checker 未发现 CPU Fallback，算子全量落入 BPU bayes-e。")
PY

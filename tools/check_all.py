#!/usr/bin/env python3
"""全仓只读确定性门禁脚本：契约同步、LF 换行、核心域零第三方依赖、RT-Gateway 隔离与 P0/Harness SLO 验证。"""

from __future__ import annotations

import ast
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Callable

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import gen_protocol  # noqa: E402

# 禁止 RT-Gateway 引入的磁盘持久化 / 重 IO 模块（铁律 #2：黑匣子落盘必须隔离在 Ops-Agent）
FORBIDDEN_RT_GATEWAY_MODULES = {
    "mcap",
    "mcap_blackbox",
    "blackbox_writer",
    "ops_agent",
    "foxglove_bridge",
}

# Body Adapter 安全铁笼静态禁令（ADR-0004 决策点 5：禁止动态分配、无限阻塞、阻塞 CAN、建线程/中断、写 Flash）
_C_COMMENT_RE = re.compile(r"/\*.*?\*/|//[^\n]*", re.DOTALL)
FORBIDDEN_ADAPTER_PATTERNS: list[tuple[str, re.Pattern[str]]] = [
    ("dynamic_alloc", re.compile(r"\b(?:malloc|calloc|realloc|free|k_malloc|k_calloc|k_free)\s*\(")),
    ("unbounded_block", re.compile(r"\bK_FOREVER\b")),
    ("blocking_can_send", re.compile(r"\bcan_send\s*\([^;]*,\s*NULL\s*,")),
    ("thread_or_irq_create", re.compile(r"\b(?:K_THREAD_DEFINE|k_thread_create|IRQ_CONNECT)\s*\(")),
    ("direct_flash_write", re.compile(r"\b(?:flash_write|flash_erase)\s*\(")),
]


def check_protocol_sync(root: Path) -> tuple[bool, str]:
    """只读校验 C11 / Python / C++20 / DBC 四端生成产物与 protocol.json 一致。"""
    contract_path = root / "docs" / "contracts" / "protocol.json"
    targets = [
        ("C11 头文件", root / "firmware-zephyr" / "include" / "omni_proto.h", gen_protocol.render_c_header),
        ("Python 编解码器", root / "edge-ros2" / "omni_gateway" / "proto.py", gen_protocol.render_python_codec),
        ("C++20 头文件", root / "edge-ros2" / "cpp_gateway" / "include" / "omni_proto_v2.hpp", gen_protocol.render_cpp_header),
        ("Vector DBC", root / "docs" / "contracts" / "omni_proto.dbc", gen_protocol.render_dbc),
    ]

    if not contract_path.is_file():
        return False, f"缺少契约文件: {contract_path.relative_to(root)}"
    contract = json.loads(contract_path.read_text(encoding="utf-8"))

    for label, out_path, renderer in targets:
        if not out_path.is_file():
            return False, f"缺少生成文件 ({label}): {out_path.relative_to(root)}"
        if out_path.read_text(encoding="utf-8") != renderer(contract):
            return False, f"{out_path.relative_to(root)} ({label}) 与 protocol.json 不同步，请先运行 gen_protocol.py"
    return True, "C11/Python/C++20/DBC 四端产物与 protocol.json 逐字同步"


def check_shell_lf(root: Path) -> tuple[bool, str]:
    """阻止 CRLF 混入 .sh 脚本，避免 WSL2/Linux 容器执行时因 \\r 报语法错误。"""
    crlf_files: list[str] = []
    checked = 0
    for sh_file in root.rglob("*.sh"):
        if ".git" in sh_file.parts:
            continue
        checked += 1
        if b"\r" in sh_file.read_bytes():
            crlf_files.append(str(sh_file.relative_to(root)))

    if crlf_files:
        return False, f"检测到 CRLF 换行脚本: {', '.join(crlf_files)}"
    return True, f"已检查 {checked} 个 .sh 脚本，均为纯 LF"


def _collect_allowed_local_roots(root: Path) -> set[str]:
    """收集仓库核心 Python 目录下的顶层包名与模块名，区分仓内自研模块与外部第三方依赖。"""
    allowed: set[str] = set()
    search_bases = [root / "tools", root / "harness", root / "edge-ros2", root / "ops-agent"]
    for base in search_bases:
        if not base.exists():
            continue
        for entry in base.iterdir():
            if entry.name == "__pycache__":
                continue
            if entry.is_file() and entry.suffix == ".py":
                allowed.add(entry.stem)
            elif entry.is_dir() and ((entry / "__init__.py").is_file() or any(entry.glob("*.py"))):
                allowed.add(entry.name)
    return allowed


def _extract_imports(py_file: Path) -> list[tuple[int, str, str]]:
    """提取文件内所有绝对 import，返回 (行号, 顶层根模块名, 完整模块路径)。"""
    tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
    found: list[tuple[int, str, str]] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                found.append((node.lineno, alias.name.split(".")[0], alias.name))
        elif isinstance(node, ast.ImportFrom):
            # 跳过相对导入（level > 0），其目标必位于当前包内部
            if node.level > 0 or not node.module:
                continue
            root_mod = node.module.split(".")[0]
            found.append((node.lineno, root_mod, node.module))
            for alias in node.names:
                found.append((node.lineno, root_mod, f"{node.module}.{alias.name}"))
    return found


def check_core_stdlib_only(root: Path) -> tuple[bool, str]:
    """守卫核心域零第三方依赖红线，防止外部包污染 RT-Gateway、Harness 与代码生成器。"""
    target_dirs = [
        root / "tools",
        root / "harness",
        root / "edge-ros2" / "omni_gateway",
        root / "ops-agent" / "ops_agent",
    ]
    allowed_roots = sys.stdlib_module_names | _collect_allowed_local_roots(root)
    violations: list[str] = []
    scanned = 0

    for target in target_dirs:
        if not target.exists():
            continue
        for py_file in sorted(target.rglob("*.py")):
            if "__pycache__" in py_file.parts:
                continue
            scanned += 1
            for lineno, root_mod, full_path in _extract_imports(py_file):
                if root_mod not in allowed_roots:
                    rel = py_file.relative_to(root)
                    violations.append(f"{rel}:{lineno} ({full_path})")

    if violations:
        return False, f"核心域发现非标准库/非仓内依赖: {'; '.join(violations)}"
    return True, f"已扫描 {scanned} 个核心域 Python 文件，全部仅使用标准库或仓内模块"


def check_rt_gateway_isolation(root: Path) -> tuple[bool, str]:
    """阻止 RT-Gateway 引入黑匣子磁盘落盘模块，避免突发 IO 拖垮 100Hz 实时心跳。"""
    gw_dir = root / "edge-ros2" / "omni_gateway"
    if not gw_dir.exists():
        return True, "edge-ros2/omni_gateway 目录不存在，跳过"

    violations: list[str] = []
    scanned = 0
    for py_file in sorted(gw_dir.rglob("*.py")):
        if "__pycache__" in py_file.parts:
            continue
        scanned += 1
        for lineno, root_mod, full_path in _extract_imports(py_file):
            tokens = {part.lower() for part in full_path.split(".")}
            if root_mod in FORBIDDEN_RT_GATEWAY_MODULES or (tokens & FORBIDDEN_RT_GATEWAY_MODULES):
                rel = py_file.relative_to(root)
                violations.append(f"{rel}:{lineno} ({full_path})")

    if violations:
        return False, f"RT-Gateway 违反隔离铁律，引入禁止模块: {'; '.join(violations)}"
    return True, f"已扫描 {scanned} 个 RT-Gateway 文件，未引入黑匣子落盘/Ops-Agent 模块"


def _strip_c_comments(source: str) -> str:
    """移除 C/C++ 注释并保留换行符，保证静态扫描不误伤注释且报错行号精确。"""
    def _blank(match: re.Match[str]) -> str:
        text = match.group(0)
        return "".join("\n" if ch == "\n" else " " for ch in text)

    return _C_COMMENT_RE.sub(_blank, source)


def check_body_adapter_safety_cage(
    root: Path,
    adapter_dir: Path | None = None,
) -> tuple[bool, str]:
    """扫描 firmware-zephyr/src/adapters 下所有 .c/.h，拦截违反安全铁笼的危险调用。"""
    target_dir = adapter_dir if adapter_dir is not None else (root / "firmware-zephyr" / "src" / "adapters")
    if not target_dir.exists():
        return True, "firmware-zephyr/src/adapters 目录不存在，跳过"

    violations: list[str] = []
    scanned = 0
    for c_file in sorted(target_dir.rglob("*")):
        if not c_file.is_file() or c_file.suffix not in (".c", ".h"):
            continue
        scanned += 1
        stripped = _strip_c_comments(c_file.read_text(encoding="utf-8"))
        try:
            display = str(c_file.relative_to(root))
        except ValueError:
            display = c_file.name
        for rule_name, pattern in FORBIDDEN_ADAPTER_PATTERNS:
            for match in pattern.finditer(stripped):
                lineno = stripped.count("\n", 0, match.start()) + 1
                violations.append(f"{display}:{lineno} ({rule_name}: {match.group(0).strip()})")

    if violations:
        return False, f"Body Adapter 违反安全铁笼禁令: {'; '.join(violations)}"
    return True, f"已扫描 {scanned} 个 adapter C/H 文件，未发现动态分配/无限阻塞/阻塞CAN/建线程/写Flash"


def run_unit_tests(root: Path) -> tuple[bool, str]:
    """执行 tests/ 下全量单元测试。"""
    proc = subprocess.run(
        [sys.executable, "-B", "-m", "unittest", "discover", "-s", "tests", "-v"],
        cwd=root,
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout).strip().splitlines()[-8:]
        return False, "单元测试失败:\n" + "\n".join(detail)
    summary_line = next(
        (line.strip() for line in reversed((proc.stderr or proc.stdout).splitlines()) if line.startswith("Ran ")),
        "tests passed",
    )
    return True, f"全量单元测试通过 ({summary_line})"


def run_mock_harness_slo(root: Path) -> tuple[bool, str]:
    """运行 Mode A Mock 100Hz 闭环与 200ms 看门狗基准，校验 SLO 门禁。"""
    proc = subprocess.run(
        [sys.executable, "-B", "harness/bench_ipc.py", "--transport", "mock", "--frames", "100", "--rate-hz", "100"],
        cwd=root,
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        return False, f"Mock Harness 返回非零退出码 {proc.returncode}: {(proc.stderr or proc.stdout).strip()}"
    try:
        report = json.loads(proc.stdout)
    except json.JSONDecodeError as exc:
        return False, f"无法解析 Mock Harness JSON 输出: {exc}"
    if not report.get("slo_passed", False):
        return False, f"Mock Harness SLO 未通过: {report.get('slo_violations')}"
    return (
        True,
        f"Mock Harness SLO 通过 (p99={report.get('rtt_p99_ms')}ms, "
        f"drop={report.get('drop_count')}, watchdog={report.get('watchdog_trip_ms')}ms)",
    )


def main(root: Path = ROOT) -> int:
    """顺序执行全部只读门禁与回归验证，任一失败立即标记并在汇总后返回 1。"""
    checks: list[tuple[str, Callable[[Path], tuple[bool, str]]]] = [
        ("契约生成同步检查", check_protocol_sync),
        ("Shell 脚本 LF 换行检查", check_shell_lf),
        ("核心域零第三方依赖检查", check_core_stdlib_only),
        ("RT-Gateway 隔离边界检查", check_rt_gateway_isolation),
        ("Body Adapter 安全铁笼静态检查", check_body_adapter_safety_cage),
        ("全量单元测试", run_unit_tests),
        ("Mock Harness SLO 门禁", run_mock_harness_slo),
    ]

    all_passed = True
    for name, fn in checks:
        ok, msg = fn(root)
        status = "PASS" if ok else "FAIL"
        print(f"[{status}] {name}: {msg}")
        if not ok:
            all_passed = False

    return 0 if all_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

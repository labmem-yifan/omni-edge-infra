#!/usr/bin/env python3
"""纯 Python 3.12 标准库 Docker Compose 硬隔离基线审计器（无 pyyaml 依赖）。

校验 RDK X5 三容器编排文件的 6 项隔离不变量：
  1. 必需服务齐备：services 必须包含 rt-gateway、ai-perception、ops-agent；
  2. 核绑定互斥：各服务 cpuset 合法且两两无 CPU 核重叠；
  3. 实时锁页受控：rt-gateway 禁止授予 CAP_IPC_LOCK（防止绕过 RLIMIT_MEMLOCK），
     且必须显式配置有界 ulimits.memlock（0 < value <= 268435456）；
  4. 严禁宿主机 IPC 混用：所有服务均禁止设置 ipc: host；
  5. 黑匣子写入隔离：rt-gateway 禁止挂载 blackbox / ops 写入目录；
  6. 运维域低权重：ops-agent 必须显式配置 cpu_shares 且 <= 256。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

REQUIRED_SERVICES = ("rt-gateway", "ai-perception", "ops-agent")
MAX_MEMLOCK_BYTES = 268_435_456  # 256 MiB
MAX_OPS_CPU_SHARES = 256


@dataclass(frozen=True)
class InvariantResult:
    name: str
    passed: bool
    detail: str


@dataclass(frozen=True)
class IsolationReport:
    passed: bool
    checks: list[InvariantResult]
    violations: list[str]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": self.passed,
            "checks": [asdict(c) for c in self.checks],
            "violations": list(self.violations),
        }


def _strip_inline_comment(line: str) -> str:
    """移除引号外的 # 注释，保留引号内部的 # 字符。"""
    in_single = False
    in_double = False
    escaped = False
    for idx, ch in enumerate(line):
        if escaped:
            escaped = False
            continue
        if ch == "\\" and in_double:
            escaped = True
            continue
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            return line[:idx].rstrip()
    return line.rstrip()


def _split_top_level_commas(text: str) -> list[str]:
    """按顶层逗号切分流式集合元素，忽略引号内逗号。"""
    parts: list[str] = []
    cur: list[str] = []
    in_single = False
    in_double = False
    for ch in text:
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "," and not in_single and not in_double:
            token = "".join(cur).strip()
            if token:
                parts.append(token)
            cur = []
            continue
        cur.append(ch)
    tail = "".join(cur).strip()
    if tail:
        parts.append(tail)
    return parts


def _split_key_value(content: str) -> tuple[str, str] | None:
    """切分 YAML 映射键与值，兼容值中包含冒号（如卷映射 ..:/workspace:ro）。"""
    in_single = False
    in_double = False
    for idx, ch in enumerate(content):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == ":" and not in_single and not in_double:
            if idx + 1 == len(content) or content[idx + 1] == " ":
                key = content[:idx].strip().strip("\"'")
                val = content[idx + 1 :].strip()
                return key, val
    return None


def _parse_scalar(raw: str) -> Any:
    """解析标量或流式集合（[...] / {...}）。"""
    val = raw.strip()
    if not val:
        return None
    if val.startswith("[") and val.endswith("]"):
        inner = val[1:-1].strip()
        if not inner:
            return []
        return [_parse_scalar(item) for item in _split_top_level_commas(inner)]
    if val.startswith("{") and val.endswith("}"):
        inner = val[1:-1].strip()
        out: dict[str, Any] = {}
        if not inner:
            return out
        for item in _split_top_level_commas(inner):
            kv = _split_key_value(item)
            if kv is None:
                raise ValueError(f"流式字典元素语法无效: {item!r}")
            out[kv[0]] = _parse_scalar(kv[1])
        return out
    if (val.startswith('"') and val.endswith('"')) or (val.startswith("'") and val.endswith("'")):
        return val[1:-1]
    lower = val.lower()
    if lower == "true":
        return True
    if lower == "false":
        return False
    if lower in ("null", "~"):
        return None
    try:
        return int(val, 10)
    except ValueError:
        return val


def _tokenize_yaml_lines(yaml_text: str) -> list[tuple[int, str]]:
    """预处理 YAML 文本，返回 (缩进空格数, 有效内容) 列表。"""
    tokens: list[tuple[int, str]] = []
    for lineno, raw_line in enumerate(yaml_text.splitlines(), start=1):
        if "\t" in raw_line[: len(raw_line) - len(raw_line.lstrip(" \t"))]:
            raise ValueError(f"第 {lineno} 行缩进包含 Tab，YAML 仅允许空格缩进")
        clean = _strip_inline_comment(raw_line)
        stripped = clean.strip()
        if not stripped or stripped in ("---", "..."):
            continue
        indent = len(clean) - len(clean.lstrip(" "))
        tokens.append((indent, stripped))
    return tokens


def _parse_block(tokens: list[tuple[int, str]], idx: int, expected_indent: int) -> tuple[Any, int]:
    """基于缩进递归解析 YAML 映射与序列子集。"""
    if idx >= len(tokens):
        return {}, idx

    first_indent, first_content = tokens[idx]
    if first_content == "-" or first_content.startswith("- "):
        items: list[Any] = []
        seq_indent = first_indent
        while idx < len(tokens):
            indent, content = tokens[idx]
            if indent < seq_indent:
                break
            if indent > seq_indent:
                raise ValueError(f"列表项缩进异常: {content!r}")
            if not (content == "-" or content.startswith("- ")):
                break

            rest = content[1:].strip() if content == "-" else content[2:].strip()
            idx += 1
            if not rest:
                if idx < len(tokens) and tokens[idx][0] > seq_indent:
                    child, idx = _parse_block(tokens, idx, tokens[idx][0])
                    items.append(child)
                else:
                    items.append(None)
                continue

            kv = _split_key_value(rest)
            if kv is not None:
                entry: dict[str, Any] = {}
                key, raw_val = kv
                if raw_val:
                    entry[key] = _parse_scalar(raw_val)
                elif idx < len(tokens) and tokens[idx][0] > seq_indent + 2:
                    child, idx = _parse_block(tokens, idx, tokens[idx][0])
                    entry[key] = child
                else:
                    entry[key] = None
                if idx < len(tokens) and tokens[idx][0] > seq_indent:
                    extra, idx = _parse_block(tokens, idx, tokens[idx][0])
                    if not isinstance(extra, dict):
                        raise ValueError(f"列表内映射后续字段类型异常: {extra!r}")
                    entry.update(extra)
                items.append(entry)
            else:
                items.append(_parse_scalar(rest))
        return items, idx

    mapping: dict[str, Any] = {}
    map_indent = expected_indent
    while idx < len(tokens):
        indent, content = tokens[idx]
        if indent < map_indent:
            break
        if indent > map_indent:
            raise ValueError(f"映射缩进不对齐: {content!r}")
        if content == "-" or content.startswith("- "):
            break

        kv = _split_key_value(content)
        if kv is None:
            raise ValueError(f"无法解析的 YAML 映射行: {content!r}")
        key, raw_val = kv
        idx += 1
        if raw_val:
            mapping[key] = _parse_scalar(raw_val)
        elif idx < len(tokens):
            next_indent, next_content = tokens[idx]
            if next_indent > map_indent or (
                next_indent == map_indent and (next_content == "-" or next_content.startswith("- "))
            ):
                child, idx = _parse_block(tokens, idx, next_indent)
                mapping[key] = child
            else:
                mapping[key] = None
        else:
            mapping[key] = None
    return mapping, idx


def parse_compose_yaml(yaml_text: str) -> dict[str, Any]:
    """将 docker-compose YAML 文本解析为嵌套字典（纯标准库实现）。"""
    tokens = _tokenize_yaml_lines(yaml_text)
    if not tokens:
        return {}
    doc, _ = _parse_block(tokens, 0, tokens[0][0])
    if not isinstance(doc, dict):
        raise ValueError("Compose 根节点必须为 YAML 映射")
    return doc


def parse_cpuset(spec: Any) -> set[int]:
    """将 cpuset 字符串或整数（如 '6-7'、'0,2-3'、6）解析为 CPU ID 集合。"""
    if isinstance(spec, bool) or spec is None:
        raise ValueError(f"缺少或无效的 cpuset 值: {spec!r}")
    text = str(spec).strip()
    if not text:
        raise ValueError("cpuset 不能为空")

    cpus: set[int] = set()
    for part in text.split(","):
        token = part.strip()
        if not token:
            raise ValueError(f"cpuset 含空片段: {spec!r}")
        if "-" in token:
            bounds = token.split("-")
            if len(bounds) != 2:
                raise ValueError(f"cpuset 范围语法无效: {token!r}")
            start = int(bounds[0].strip(), 10)
            end = int(bounds[1].strip(), 10)
            if start < 0 or end < start:
                raise ValueError(f"cpuset 范围越界: {token!r}")
            cpus.update(range(start, end + 1))
        else:
            cpu_id = int(token, 10)
            if cpu_id < 0:
                raise ValueError(f"cpuset CPU 编号不能为负: {token!r}")
            cpus.add(cpu_id)
    if not cpus:
        raise ValueError(f"cpuset 未解析出有效 CPU 核: {spec!r}")
    return cpus


def _normalize_caps(raw_caps: Any) -> list[str]:
    if raw_caps is None:
        return []
    if isinstance(raw_caps, str):
        items = [x.strip() for x in raw_caps.split(",") if x.strip()]
    elif isinstance(raw_caps, list):
        items = [str(x).strip() for x in raw_caps if str(x).strip()]
    else:
        raise ValueError(f"cap_add 字段格式无效: {raw_caps!r}")

    normalized: list[str] = []
    for item in items:
        upper = item.upper()
        normalized.append(upper[4:] if upper.startswith("CAP_") else upper)
    return normalized


def _parse_int_bound(raw: Any, field_name: str) -> int:
    if isinstance(raw, bool) or raw is None:
        raise ValueError(f"{field_name} 缺失或为布尔值: {raw!r}")
    if isinstance(raw, int):
        return raw
    if isinstance(raw, str):
        try:
            return int(raw.strip(), 10)
        except ValueError as exc:
            raise ValueError(f"{field_name} 必须为整数字节数，收到: {raw!r}") from exc
    raise ValueError(f"{field_name} 类型无效: {type(raw).__name__}")


def _extract_volume_endpoints(entry: Any) -> tuple[str, str, bool]:
    """提取卷挂载的 (源路径, 容器目标路径, 是否只读)。"""
    if isinstance(entry, str):
        parts = entry.split(":")
        if len(parts) == 1:
            return "", parts[0].strip(), False
        if len(parts) == 2:
            return parts[0].strip(), parts[1].strip(), False
        mode = parts[-1].strip().lower()
        target = parts[-2].strip()
        source = ":".join(parts[:-2]).strip()
        return source, target, ("ro" in mode.split(","))
    if isinstance(entry, dict):
        src = str(entry.get("source", "") or "").strip()
        dst = str(entry.get("target", "") or "").strip()
        ro = bool(entry.get("read_only", False))
        return src, dst, ro
    raise ValueError(f"无法识别的 volume 挂载项: {entry!r}")


def _is_forbidden_rt_mount(source: str, target: str, read_only: bool) -> bool:
    """判定 rt-gateway 挂载项是否触及黑匣子/Ops 写盘边界。"""
    src_l = source.lower()
    dst_l = target.lower()
    forbidden_tokens = ("blackbox", "ops-agent", "ops_agent")
    if any(tok in src_l or tok in dst_l for tok in forbidden_tokens):
        return True
    norm_dst = dst_l.rstrip("/")
    if norm_dst == "/data" or norm_dst.startswith("/data/"):
        return True
    if not read_only and (norm_dst == "/userdata/.roslog" or norm_dst.startswith("/var/log")):
        return True
    return False


def audit_compose_dict(doc: dict[str, Any]) -> IsolationReport:
    """对解析后的 Compose 字典执行全部 6 项隔离不变量校验。"""
    services = doc.get("services")
    if not isinstance(services, dict) or not services:
        err = "services 段缺失或为空"
        return IsolationReport(
            passed=False,
            checks=[InvariantResult("required_services", False, err)],
            violations=[err],
        )

    checks: list[InvariantResult] = []
    violations: list[str] = []

    def record(name: str, passed: bool, detail: str) -> None:
        checks.append(InvariantResult(name=name, passed=passed, detail=detail))
        if not passed:
            violations.append(f"[{name}] {detail}")

    # 1. 必需三服务存在性
    missing = [svc for svc in REQUIRED_SERVICES if not isinstance(services.get(svc), dict)]
    if missing:
        record("required_services", False, f"缺少必需服务定义: {', '.join(missing)}")
    else:
        record("required_services", True, "rt-gateway / ai-perception / ops-agent 全部存在")

    # 2. 各服务 cpuset 合法且两两互斥
    cpu_sets: dict[str, set[int]] = {}
    cpu_errors: list[str] = []
    for svc_name, svc_cfg in services.items():
        if not isinstance(svc_cfg, dict):
            continue
        raw_cpu = svc_cfg.get("cpuset")
        if raw_cpu is None:
            if svc_name in REQUIRED_SERVICES:
                cpu_errors.append(f"{svc_name} 未配置 cpuset")
            continue
        try:
            cpu_sets[svc_name] = parse_cpuset(raw_cpu)
        except ValueError as exc:
            cpu_errors.append(f"{svc_name}: {exc}")

    overlaps: list[str] = []
    svc_names = list(cpu_sets.keys())
    for i in range(len(svc_names)):
        for j in range(i + 1, len(svc_names)):
            s1, s2 = svc_names[i], svc_names[j]
            common = sorted(cpu_sets[s1] & cpu_sets[s2])
            if common:
                overlaps.append(f"{s1} 与 {s2} 重叠 CPU {common}")

    if cpu_errors or overlaps:
        record("disjoint_cpusets", False, "; ".join(cpu_errors + overlaps))
    else:
        summary = ", ".join(f"{k}={sorted(v)}" for k, v in cpu_sets.items())
        record("disjoint_cpusets", True, f"核绑定完全互斥 ({summary})")

    # 3. rt-gateway 禁止 IPC_LOCK 且配置有界 memlock <= 268435456
    rt_cfg = services.get("rt-gateway")
    if not isinstance(rt_cfg, dict):
        record("rt_gateway_memlock", False, "rt-gateway 服务缺失，无法校验 memlock 与能力集")
    else:
        rt_errs: list[str] = []
        if rt_cfg.get("privileged") is True:
            rt_errs.append("rt-gateway 禁止开启 privileged: true")
        try:
            caps = _normalize_caps(rt_cfg.get("cap_add"))
            if "IPC_LOCK" in caps:
                rt_errs.append("rt-gateway 禁止授予 IPC_LOCK（内核会跳过 RLIMIT_MEMLOCK 上限检查）")
        except ValueError as exc:
            rt_errs.append(str(exc))

        ulimits = rt_cfg.get("ulimits")
        if not isinstance(ulimits, dict) or "memlock" not in ulimits:
            rt_errs.append("rt-gateway 缺少有界 ulimits.memlock 配置")
        else:
            ml = ulimits["memlock"]
            try:
                if isinstance(ml, dict):
                    if "soft" not in ml or "hard" not in ml:
                        rt_errs.append("ulimits.memlock 必须同时明确 soft 与 hard 上限")
                    else:
                        soft = _parse_int_bound(ml["soft"], "ulimits.memlock.soft")
                        hard = _parse_int_bound(ml["hard"], "ulimits.memlock.hard")
                        if soft <= 0 or hard <= 0:
                            rt_errs.append(f"ulimits.memlock 禁止为无界或非正值 (soft={soft}, hard={hard})")
                        elif soft > hard:
                            rt_errs.append(f"ulimits.memlock.soft ({soft}) 不得大于 hard ({hard})")
                        elif hard > MAX_MEMLOCK_BYTES:
                            rt_errs.append(
                                f"ulimits.memlock.hard ({hard}) 超过上限 {MAX_MEMLOCK_BYTES}"
                            )
                else:
                    val = _parse_int_bound(ml, "ulimits.memlock")
                    if val <= 0 or val > MAX_MEMLOCK_BYTES:
                        rt_errs.append(
                            f"ulimits.memlock ({val}) 必须位于 (0, {MAX_MEMLOCK_BYTES}]"
                        )
            except ValueError as exc:
                rt_errs.append(str(exc))

        if rt_errs:
            record("rt_gateway_memlock", False, "; ".join(rt_errs))
        else:
            record("rt_gateway_memlock", True, "rt-gateway 未授 IPC_LOCK 且 memlock 有界 (<=256MB)")

    # 4. 禁止任何服务使用 ipc: host
    host_ipc_svcs = [
        name
        for name, cfg in services.items()
        if isinstance(cfg, dict) and str(cfg.get("ipc", "")).strip().lower() == "host"
    ]
    if host_ipc_svcs:
        record("no_host_ipc", False, f"以下服务禁止使用 ipc: host: {', '.join(host_ipc_svcs)}")
    else:
        record("no_host_ipc", True, "所有服务均使用独立 IPC 命名空间")

    # 5. rt-gateway 不得挂载 blackbox/ops 写盘目录
    if not isinstance(rt_cfg, dict):
        record("rt_gateway_no_blackbox_mount", False, "rt-gateway 服务缺失，无法校验挂载隔离")
    else:
        vols = rt_cfg.get("volumes") or []
        bad_mounts: list[str] = []
        if not isinstance(vols, list):
            bad_mounts.append(f"volumes 字段格式异常: {vols!r}")
        else:
            for item in vols:
                src, dst, ro = _extract_volume_endpoints(item)
                if _is_forbidden_rt_mount(src, dst, ro):
                    bad_mounts.append(f"{item!r}")
        if bad_mounts:
            record(
                "rt_gateway_no_blackbox_mount",
                False,
                f"rt-gateway 严禁挂载黑匣子或运维写盘目录: {', '.join(bad_mounts)}",
            )
        else:
            record("rt_gateway_no_blackbox_mount", True, "rt-gateway 未挂载任何黑匣子或写盘目录")

    # 6. ops-agent 必须配置 cpu_shares <= 256
    ops_cfg = services.get("ops-agent")
    if not isinstance(ops_cfg, dict):
        record("ops_agent_cpu_shares", False, "ops-agent 服务缺失，无法校验 cpu_shares")
    else:
        raw_shares = ops_cfg.get("cpu_shares")
        if raw_shares is None:
            record("ops_agent_cpu_shares", False, "ops-agent 缺少 cpu_shares（默认 1024 将突破 <=256 限制）")
        else:
            try:
                shares = _parse_int_bound(raw_shares, "ops-agent.cpu_shares")
                if shares <= 0 or shares > MAX_OPS_CPU_SHARES:
                    record(
                        "ops_agent_cpu_shares",
                        False,
                        f"ops-agent cpu_shares={shares} 超出允许范围 (0, {MAX_OPS_CPU_SHARES}]",
                    )
                else:
                    record("ops_agent_cpu_shares", True, f"ops-agent cpu_shares={shares} (<=256)")
            except ValueError as exc:
                record("ops_agent_cpu_shares", False, str(exc))

    return IsolationReport(passed=not violations, checks=checks, violations=violations)


def verify_compose_file(compose_path: Path) -> IsolationReport:
    """读取并审计指定 docker-compose YAML 文件。"""
    text = compose_path.read_text(encoding="utf-8")
    doc = parse_compose_yaml(text)
    return audit_compose_dict(doc)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="RDK X5 Docker Compose 隔离基线纯标准库审计工具")
    default_compose = Path(__file__).resolve().parent / "docker-compose.rdkx5.yml"
    parser.add_argument("--file", type=Path, default=default_compose, help="待检查的 compose YAML 路径")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出检查报告")
    args = parser.parse_args(argv)

    if not args.file.is_file():
        print(f"[ERROR] 找不到 Compose 文件: {args.file}", file=sys.stderr)
        return 2

    try:
        report = verify_compose_file(args.file)
    except ValueError as exc:
        print(f"[ERROR] YAML 解析失败: {exc}", file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(report.to_dict(), indent=2, ensure_ascii=False))
    else:
        for item in report.checks:
            tag = "PASS" if item.passed else "FAIL"
            print(f"[{tag}] {item.name}: {item.detail}")

    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

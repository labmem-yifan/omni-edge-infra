#!/usr/bin/env python3
"""严格控制变量的 Python vs C++17/20 实时网关 & RTC 边界平滑度对照基准（纯标准库）。

设计原则：
  - 同一份 protocol.json v0.2.0 (CmdActuatorVec 48B) 与相同 RTC (Frozen-Prefix + Soft-Mask) 数学逻辑；
  - 对比 compute_us (调度+编解码+CRC16 纯 CPU 耗时)、tick_jitter_us、GC 触发次数；
  - 同步输出 200ms 人工延迟下 RTC ON vs Hard-Switch (RTC OFF) 的 max_step_delta / max_accel / max_jerk 消融。
"""

from __future__ import annotations

import argparse
import gc
import json
import math
import shutil
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

try:
    import resource
except ImportError:  # Windows 无 POSIX resource 模块
    resource = None  # type: ignore[assignment]

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "edge-ros2") not in sys.path:
    sys.path.insert(0, str(ROOT / "edge-ros2"))

from omni_gateway.proto import (  # noqa: E402
    CmdActuatorVec,
    CtrlSpace,
    EmbodimentType,
    ExecMode,
    FsmState,
)

MAX_DOF = 16
MAX_HORIZON = 32


@dataclass(frozen=True)
class PyRtcConfig:
    dof_count: int = 4
    dt_ms: int = 100
    prefix_horizon_d: int = 1
    blend_tau_ms: float = 60.0
    max_chunk_age_ms: int = 800
    enable_rtc: bool = True
    neutral_cmd: tuple[int, ...] = (2048, 2048, 2048, 2048) + (0,) * 12
    cmd_min: tuple[int, ...] = (0,) * 16
    cmd_max: tuple[int, ...] = (4095,) * 16


@dataclass(frozen=True)
class PyActionChunk:
    chunk_id: int
    issued_ms: int
    steps: tuple[tuple[int, ...], ...]


@dataclass
class PyRtcStepOutput:
    cmd_vec: tuple[int, ...]
    chunk_id: int
    stale: bool
    blending: bool


class PyRtcNdofScheduler:
    """与 C++ RtcNdofScheduler 数学语义逐项对齐的 Python 对照实现。"""

    def __init__(self, cfg: PyRtcConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else PyRtcConfig()
        self._active: PyActionChunk | None = None
        self._pending: PyActionChunk | None = None
        self._freeze_until_ms: int = 0

    def submit_chunk(self, chunk: PyActionChunk, now_ms: int) -> None:
        if not chunk.steps or len(chunk.steps) > MAX_HORIZON:
            raise ValueError("Action chunk horizon must be in [1, 32]")
        if self._active is None or not self.cfg.enable_rtc:
            self._active = chunk
            self._pending = None
            return
        self._pending = chunk
        self._freeze_until_ms = now_ms + self.cfg.prefix_horizon_d * self.cfg.dt_ms

    def _is_stale(self, chunk: PyActionChunk, now_ms: int) -> bool:
        return now_ms >= chunk.issued_ms and (now_ms - chunk.issued_ms) > self.cfg.max_chunk_age_ms

    def _eval_f64(self, chunk: PyActionChunk, now_ms: int) -> list[float]:
        age_ms = float(now_ms - chunk.issued_ms) if now_ms > chunk.issued_ms else 0.0
        max_pos = float(len(chunk.steps) - 1)
        pos = max(0.0, min(max_pos, age_ms / float(self.cfg.dt_ms)))
        idx0 = int(math.floor(pos))
        idx1 = min(idx0 + 1, len(chunk.steps) - 1)
        alpha = pos - float(idx0)
        s0 = chunk.steps[idx0]
        s1 = chunk.steps[idx1]
        return [s0[i] + (s1[i] - s0[i]) * alpha for i in range(self.cfg.dof_count)]

    def _clamp_vec(self, vals: list[int]) -> tuple[int, ...]:
        out = [0] * MAX_DOF
        for i in range(self.cfg.dof_count):
            out[i] = max(self.cfg.cmd_min[i], min(self.cfg.cmd_max[i], vals[i]))
        return tuple(out)

    def step(self, now_ms: int) -> PyRtcStepOutput:
        if self._active is None or self._is_stale(self._active, now_ms):
            if self._pending is not None and not self._is_stale(self._pending, now_ms):
                self._active = self._pending
                self._pending = None
            else:
                neutral = list(self.cfg.neutral_cmd[: self.cfg.dof_count])
                return PyRtcStepOutput(self._clamp_vec(neutral), 0, stale=True, blending=False)

        if self._pending is not None and not self._is_stale(self._pending, now_ms):
            if now_ms < self._freeze_until_ms:
                vals = [int(round(v)) for v in self._eval_f64(self._active, now_ms)]
                return PyRtcStepOutput(self._clamp_vec(vals), self._active.chunk_id, stale=False, blending=False)
            elapsed = float(now_ms - self._freeze_until_ms)
            w = math.exp(-elapsed / max(1.0, self.cfg.blend_tau_ms))
            if w < 0.02:
                self._active = self._pending
                self._pending = None
                vals = [int(round(v)) for v in self._eval_f64(self._active, now_ms)]
                return PyRtcStepOutput(self._clamp_vec(vals), self._active.chunk_id, stale=False, blending=False)
            old_v = self._eval_f64(self._active, now_ms)
            new_v = self._eval_f64(self._pending, now_ms)
            blended = [int(round(w * old_v[i] + (1.0 - w) * new_v[i])) for i in range(self.cfg.dof_count)]
            return PyRtcStepOutput(self._clamp_vec(blended), self._pending.chunk_id, stale=False, blending=True)

        self._pending = None
        vals = [int(round(v)) for v in self._eval_f64(self._active, now_ms)]
        return PyRtcStepOutput(self._clamp_vec(vals), self._active.chunk_id, stale=False, blending=False)


def _percentiles(samples: list[float]) -> dict[str, float]:
    if not samples:
        return {"p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    ordered = sorted(samples)

    def _at(q: float) -> float:
        idx = min(len(ordered) - 1, int(math.floor(q * (len(ordered) - 1))))
        return round(ordered[idx], 2)

    return {"p50": _at(0.50), "p95": _at(0.95), "p99": _at(0.99), "max": round(ordered[-1], 2)}


def _make_step_chunk(chunk_id: int, issued_ms: int, target: int) -> PyActionChunk:
    row = (target, target, target, target) + (0,) * 12
    return PyActionChunk(chunk_id=chunk_id, issued_ms=issued_ms, steps=(row,) * 12)


def run_python_bench(
    frames: int = 200,
    rate_hz: int = 100,
    rtc_enabled: bool = True,
    inject_delay_ms: int = 200,
) -> dict[str, Any]:
    sched = PyRtcNdofScheduler(PyRtcConfig(enable_rtc=rtc_enabled))
    dt_s = 1.0 / float(rate_hz)
    dt_ms = max(1, int(round(1000.0 / float(rate_hz))))
    period_ns = int(round(1e9 / float(rate_hz)))

    jitter_us: list[float] = []
    compute_us: list[float] = []
    crc_errors = 0
    rx_count = 0
    chunk_id = 0
    prev_x = 1200.0
    prev_v = 0.0
    prev_a = 0.0
    max_step_delta = 0.0
    max_accel = 0.0
    max_jerk = 0.0

    chunk_every = max(1, int(round(0.4 * float(rate_hz))))
    ru_before = resource.getrusage(resource.RUSAGE_SELF) if resource is not None else None
    gc_before = sum(st["collections"] for st in gc.get_stats())
    start_ns = time.perf_counter_ns()
    for i in range(frames):
        wake_ns = time.perf_counter_ns()
        expected_ns = start_ns + i * period_ns
        jitter_us.append(abs(wake_ns - expected_ns) / 1000.0)

        t0 = time.perf_counter_ns()
        sim_now_ms = i * dt_ms
        if i % chunk_every == 0:
            chunk_id += 1
            target = 1200 if (chunk_id % 2 == 1) else 2900
            issued_ms = sim_now_ms - inject_delay_ms if sim_now_ms > inject_delay_ms else 0
            sched.submit_chunk(_make_step_chunk(chunk_id, issued_ms, target), sim_now_ms)

        step_out = sched.step(sim_now_ms)
        cmd = CmdActuatorVec(
            seq_id=i & 0xFFFF,
            a_ts_ms=sim_now_ms,
            embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
            ctrl_space=int(CtrlSpace.POSITION_TICKS),
            dof_count=4,
            req_state=int(FsmState.ACTIVE),
            exec_mode=int(ExecMode.VLA),
            cmd_vec=step_out.cmd_vec,
            chunk_id=step_out.chunk_id,
        )
        wire = cmd.pack()
        try:
            _ = CmdActuatorVec.unpack(wire)
            rx_count += 1
        except ValueError:
            crc_errors += 1
        t1 = time.perf_counter_ns()
        compute_us.append((t1 - t0) / 1000.0)

        cur_x = float(step_out.cmd_vec[0])
        if i >= 1:
            delta = abs(cur_x - prev_x)
            cur_v = (cur_x - prev_x) / dt_s
            if delta > max_step_delta:
                max_step_delta = delta
            if i >= 2:
                cur_a = (cur_v - prev_v) / dt_s
                if abs(cur_a) > max_accel:
                    max_accel = abs(cur_a)
                if i >= 3:
                    cur_j = (cur_a - prev_a) / dt_s
                    if abs(cur_j) > max_jerk:
                        max_jerk = abs(cur_j)
                prev_a = cur_a
            prev_v = cur_v
        prev_x = cur_x

        next_ns = start_ns + (i + 1) * period_ns
        rem_s = (next_ns - time.perf_counter_ns()) / 1e9
        if rem_s > 0.0:
            time.sleep(rem_s)

    gc_after = sum(st["collections"] for st in gc.get_stats())
    if resource is not None and ru_before is not None:
        ru_after = resource.getrusage(resource.RUSAGE_SELF)
        page_faults = {
            "minor": int(ru_after.ru_minflt),
            "major": int(ru_after.ru_majflt),
            "hot_minor": int(ru_after.ru_minflt - ru_before.ru_minflt),
            "hot_major": int(ru_after.ru_majflt - ru_before.ru_majflt),
            "max_rss_kb": int(ru_after.ru_maxrss),
        }
    else:
        page_faults = {"minor": 0, "major": 0, "hot_minor": 0, "hot_major": 0, "max_rss_kb": 0}
    return {
        "lang": "python",
        "transport": "loopback",
        "frames": frames,
        "rate_hz": rate_hz,
        "rtc_enabled": rtc_enabled,
        "inject_delay_ms": inject_delay_ms,
        "rx_count": rx_count,
        "crc_errors": crc_errors,
        "gc_collections": gc_after - gc_before,
        "tick_jitter_us": _percentiles(jitter_us),
        "compute_us": _percentiles(compute_us),
        "boundary_smoothness": {
            "max_step_delta_ticks": round(max_step_delta, 2),
            "max_accel_ticks_s2": round(max_accel, 2),
            "max_jerk_ticks_s3": round(max_jerk, 2),
        },
        "page_faults": page_faults,
    }


def compile_cpp_bench(out_dir: Path) -> Path:
    gpp = shutil.which("g++")
    if gpp is None:
        raise RuntimeError("g++ not found on PATH")
    out_bin = out_dir / ("rt_gateway_bench.exe" if sys.platform == "win32" else "rt_gateway_bench")
    std_flag = "-std=c++17" if sys.platform == "win32" else "-std=c++20"
    cmd = [
        gpp,
        "-O2",
        std_flag,
        "-Wall",
        "-Wextra",
        "-Werror",
        "-I",
        str(ROOT / "edge-ros2" / "cpp_gateway" / "include"),
        str(ROOT / "edge-ros2" / "cpp_gateway" / "src" / "rt_gateway_bench.cpp"),
        "-o",
        str(out_bin),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"g++ compile failed:\n{proc.stderr}\n{proc.stdout}")
    return out_bin


def run_cpp_bench(
    cpp_bin: Path,
    frames: int,
    rate_hz: int,
    rtc_enabled: bool,
    inject_delay_ms: int,
) -> dict[str, Any]:
    proc = subprocess.run(
        [
            str(cpp_bin),
            "--transport",
            "loopback",
            "--frames",
            str(frames),
            "--rate-hz",
            str(rate_hz),
            "--rtc",
            "on" if rtc_enabled else "off",
            "--inject-delay-ms",
            str(inject_delay_ms),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"cpp bench failed: {proc.stderr or proc.stdout}")
    return json.loads(proc.stdout)


def run_comparison(
    frames: int = 200,
    rate_hz: int = 100,
    inject_delay_ms: int = 200,
    cpp_bin: Path | None = None,
) -> dict[str, Any]:
    py_rtc = run_python_bench(frames=frames, rate_hz=rate_hz, rtc_enabled=True, inject_delay_ms=inject_delay_ms)
    with tempfile.TemporaryDirectory() as tmp:
        bin_path = cpp_bin if cpp_bin is not None else compile_cpp_bench(Path(tmp))
        cpp_rtc = run_cpp_bench(bin_path, frames=frames, rate_hz=rate_hz, rtc_enabled=True, inject_delay_ms=inject_delay_ms)
        cpp_hard = run_cpp_bench(bin_path, frames=frames, rate_hz=rate_hz, rtc_enabled=False, inject_delay_ms=inject_delay_ms)

    py_p99 = py_rtc["compute_us"]["p99"]
    cpp_p99 = max(0.01, cpp_rtc["compute_us"]["p99"])
    jerk_on = cpp_rtc["boundary_smoothness"]["max_jerk_ticks_s3"]
    jerk_off = max(1.0, cpp_hard["boundary_smoothness"]["max_jerk_ticks_s3"])
    return {
        "frames": frames,
        "rate_hz": rate_hz,
        "inject_delay_ms": inject_delay_ms,
        "python": py_rtc,
        "cpp": cpp_rtc,
        "rtc_ablation": {
            "rtc_on": cpp_rtc["boundary_smoothness"],
            "rtc_off": cpp_hard["boundary_smoothness"],
            "jerk_reduction_x": round(jerk_off / max(1.0, jerk_on), 2),
        },
        "speedup_compute_p99_x": round(py_p99 / cpp_p99, 2),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Python vs C++17/20 & RTC vs Hard-Switch 对照基准")
    parser.add_argument("--frames", type=int, default=200)
    parser.add_argument("--rate-hz", type=int, default=100)
    parser.add_argument("--inject-delay-ms", type=int, default=200)
    parser.add_argument("--cpp-bin", default=None)
    parser.add_argument("--only", choices=("both", "python", "cpp"), default="both")
    args = parser.parse_args(argv)

    cpp_path = Path(args.cpp_bin) if args.cpp_bin else None
    if args.only == "python":
        report = run_python_bench(
            frames=args.frames,
            rate_hz=args.rate_hz,
            rtc_enabled=True,
            inject_delay_ms=args.inject_delay_ms,
        )
    elif args.only == "cpp":
        with tempfile.TemporaryDirectory() as tmp:
            bin_path = cpp_path if cpp_path is not None else compile_cpp_bench(Path(tmp))
            report = run_cpp_bench(
                bin_path,
                frames=args.frames,
                rate_hz=args.rate_hz,
                rtc_enabled=True,
                inject_delay_ms=args.inject_delay_ms,
            )
    else:
        report = run_comparison(
            frames=args.frames,
            rate_hz=args.rate_hz,
            inject_delay_ms=args.inject_delay_ms,
            cpp_bin=cpp_path,
        )
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

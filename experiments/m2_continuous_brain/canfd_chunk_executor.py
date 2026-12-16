#!/usr/bin/env python3
"""M2 100Hz CAN-FD 连续轨迹块执行器（Domain B / Core 6-7 RT-Gateway 侧）。

职责边界（纯 Python 3.12 标准库，零外部依赖，零黑匣子磁盘写盘）：
  1. 后台线程以 20Hz 拉取 :8091/chunk 连续 MPPI+ZCBF Action Chunk；
  2. 主线程以 100Hz 严格节拍按 chunk_age_ms 线性插值当前连续期望速度 (vx, wz)；
  3. 经过冻结核心 RTGatewayCore / LocalSafetyShield (1D 硬底线) 与 M 核安全否决裁决，
     通过物理 5Mbps can0 (0x101) 驱动 STM32H723；
  4. 严格履行 Policy X（Chunk 超时 >500ms 触发 PERCEPTION_STALE 锁零且保 100Hz 心跳）
     与 M 核 SAFE_STOP 租约吊销（绝不静默复飞）。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time
from typing import Any, Callable, Sequence
import urllib.error
import urllib.request

_THIS_DIR = Path(__file__).resolve().parent
_ROOT = _THIS_DIR.parents[1]
for _p in (
    str(_ROOT / "edge-ros2"),
    str(_ROOT / "harness"),
    str(_ROOT / "experiments" / "m1_m2_full_loop"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from canfd_vision_bridge import CanTransport, SocketCanTransport, monotonic_ms  # noqa: E402
from omni_gateway.arbiter import ArbiterError  # noqa: E402
from omni_gateway.gateway_core import GatewayTickOutput, RTGatewayCore  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdMotionHb,
    ExecMode,
    FsmState,
    SysMgmtReq,
    SysMgmtRsp,
    TlmChassisFast,
)


@dataclass(frozen=True)
class ParsedChunkObservation:
    """经严格有限值与时效校验后的 10Hz Action Chunk 快照。"""

    steps: tuple[tuple[float, float], ...]
    dt_ms: int
    min_dist_m: float
    obs_ts_ms: int
    cbf_reason: str
    goal_mode: str
    solve_ms: float


def parse_chunk_payload(payload: Any, now_ms: int, max_age_ms: int = 500) -> ParsedChunkObservation | None:
    """校验 :8091/chunk JSON 载荷；未就绪/非有限数值/NaN/陈旧返回 None。"""
    if not isinstance(payload, dict) or not payload.get("ready", False):
        return None

    age_raw = payload.get("age_ms", 0)
    if isinstance(age_raw, bool) or not isinstance(age_raw, (int, float)):
        return None
    if not math.isfinite(age_raw) or age_raw < 0 or age_raw > max_age_ms:
        return None
    age_ms = int(age_raw)

    chunk = payload.get("chunk")
    if not isinstance(chunk, dict):
        return None

    dt_raw = chunk.get("dt_ms", 100)
    if isinstance(dt_raw, bool) or not isinstance(dt_raw, int) or dt_raw <= 0:
        return None

    min_dist = chunk.get("min_dist_m")
    if isinstance(min_dist, bool) or not isinstance(min_dist, (int, float)):
        return None
    if not math.isfinite(min_dist) or min_dist < 0.0:
        return None

    raw_steps = chunk.get("steps")
    if not isinstance(raw_steps, list) or not raw_steps:
        return None

    steps: list[tuple[float, float]] = []
    for item in raw_steps:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            return None
        vx, wz = item[0], item[1]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in (vx, wz)):
            return None
        steps.append((float(vx), float(wz)))

    solve_raw = chunk.get("solve_ms", 0.0)
    solve_ms = float(solve_raw) if isinstance(solve_raw, (int, float)) and math.isfinite(solve_raw) else 0.0

    return ParsedChunkObservation(
        steps=tuple(steps),
        dt_ms=dt_raw,
        min_dist_m=float(min_dist),
        obs_ts_ms=max(0, now_ms - age_ms),
        cbf_reason=str(chunk.get("cbf_reason", "")),
        goal_mode=str(chunk.get("goal_mode", "")),
        solve_ms=solve_ms,
    )


def sample_chunk_velocity(steps: Sequence[tuple[float, float]], dt_ms: int, age_ms: int) -> tuple[float, float]:
    """按 elapsed age_ms 在连续 Action Chunk 上执行分段线性插值（禁止阶跃跳变）。"""
    if not steps or dt_ms <= 0:
        return (0.0, 0.0)
    if age_ms <= 0 or len(steps) == 1:
        return (float(steps[0][0]), float(steps[0][1]))

    pos = age_ms / float(dt_ms)
    idx0 = int(pos)
    if idx0 >= len(steps) - 1:
        return (float(steps[-1][0]), float(steps[-1][1]))
    frac = pos - idx0
    v0, w0 = steps[idx0]
    v1, w1 = steps[idx0 + 1]
    return (v0 + frac * (v1 - v0), w0 + frac * (w1 - w0))


class ChunkPoller:
    """后台守护线程：周期拉取 :8091/chunk 并刷新线程安全快照，不阻塞 100Hz CAN 环。"""

    def __init__(
        self,
        url: str,
        poll_hz: float = 20.0,
        http_timeout_s: float = 0.2,
        max_age_ms: int = 500,
        clock_fn: Callable[[], int] = monotonic_ms,
    ) -> None:
        if poll_hz <= 0.0:
            raise ValueError("poll_hz must be > 0")
        self._url = url
        self._period_s = 1.0 / poll_hz
        self._http_timeout_s = http_timeout_s
        self._max_age_ms = max_age_ms
        self._clock_fn = clock_fn
        # 显式绕过 HTTP_PROXY 环境变量，保证 localhost / 局域网直连不被代理截断
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: ParsedChunkObservation | None = None

        self.poll_ok_count = 0
        self.poll_err_count = 0
        self.rejected_count = 0

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="chunk-http-poller", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def latest(self) -> ParsedChunkObservation | None:
        with self._lock:
            return self._latest

    def poll_once(self, now_ms: int | None = None) -> bool:
        req = urllib.request.Request(self._url, headers={"Accept": "application/json"})
        try:
            with self._opener.open(req, timeout=self._http_timeout_s) as resp:
                payload = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError, OSError, UnicodeDecodeError, json.JSONDecodeError):
            with self._lock:
                self.poll_err_count += 1
            return False

        ts_ms = self._clock_fn() if now_ms is None else now_ms
        parsed = parse_chunk_payload(payload, now_ms=ts_ms, max_age_ms=self._max_age_ms)
        if parsed is None:
            with self._lock:
                self.rejected_count += 1
            return False

        with self._lock:
            self._latest = parsed
            self.poll_ok_count += 1
        return True

    def _run(self) -> None:
        while not self._stop.is_set():
            t0 = time.perf_counter()
            self.poll_once()
            remain = self._period_s - (time.perf_counter() - t0)
            if remain > 0.0:
                self._stop.wait(remain)


@dataclass
class ExecutorStats:
    """100Hz 连续轨迹块执行器统计摘要。"""

    transport: str
    iface: str
    frames_sent: int
    tlm_rx_count: int
    crc_errors: int
    active_ticks: int
    perception_stale_ticks: int
    mcore_fault_ticks: int
    last_fsm_state: int | None
    last_fault_bits: int | None
    last_cmd_vx_mm_s: int | None
    last_cmd_wz_mrad_s: int | None
    last_echo_cmd_seq: int | None
    chunk_poll_ok: int
    chunk_poll_err: int
    chunk_rejected: int
    tick_jitter_p50_us: float
    tick_jitter_p99_us: float
    tick_jitter_max_us: float


class CanFdChunkExecutor:
    """100Hz CAN-FD 连续轨迹块执行器（复用 RTGatewayCore + LocalSafetyShield）。"""

    def __init__(
        self,
        transport: CanTransport,
        gateway: RTGatewayCore | None = None,
        poller: ChunkPoller | None = None,
        exec_mode: ExecMode = ExecMode.VLA,
        lease_ttl_ms: int = 500,
        chunk_timeout_ms: int = 500,
        transport_name: str = "socketcan",
        iface: str = "can0",
        clock_fn: Callable[[], int] = monotonic_ms,
    ) -> None:
        self.transport = transport
        self.gateway = gateway or RTGatewayCore()
        self.poller = poller
        self.exec_mode = exec_mode
        self.lease_ttl_ms = int(lease_ttl_ms)
        self.chunk_timeout_ms = int(chunk_timeout_ms)
        self._transport_name = transport_name
        self._iface = iface
        self._clock_fn = clock_fn

        self._lease_id: int | None = None
        self._lease_vetoed = False
        self._mgmt_seq = 0

        self.frames_sent = 0
        self.tlm_rx_count = 0
        self.crc_errors = 0
        self.active_ticks = 0
        self.perception_stale_ticks = 0
        self.mcore_fault_ticks = 0
        self.last_tlm: TlmChassisFast | None = None
        self.last_out: GatewayTickOutput | None = None
        self._tick_deltas_us: list[float] = []
        self._last_tick_perf: float | None = None
        self._manual_chunk: ParsedChunkObservation | None = None

    def inject_chunk_for_test(self, chunk: ParsedChunkObservation | None) -> None:
        self._manual_chunk = chunk

    def send_clear_fault(self, wait_clear_s: float = 0.15) -> bool:
        self._mgmt_seq = (self._mgmt_seq + 1) & 0xFFFF
        req = self.gateway.build_clear_fault_req(self._mgmt_seq)
        self.transport.send(SysMgmtReq.CAN_ID, req.pack())
        deadline = time.perf_counter() + max(0.0, wait_clear_s)
        cleared = False
        while time.perf_counter() < deadline:
            pkt = self.transport.recv(timeout_s=0.01)
            if pkt is None:
                continue
            self._handle_rx(pkt[0], pkt[1], self._clock_fn())
            if self.last_tlm is not None and (
                self.last_tlm.fsm_state != int(FsmState.SAFE_STOP) and self.last_tlm.fault_bits == 0
            ):
                cleared = True
                break
        if cleared:
            self._lease_vetoed = False
        return cleared

    def _handle_rx(self, can_id: int, data: bytes, now_ms: int) -> None:
        if can_id == TlmChassisFast.CAN_ID:
            try:
                tlm = TlmChassisFast.unpack(data)
            except ValueError:
                self.crc_errors += 1
                return
            self.last_tlm = tlm
            self.tlm_rx_count += 1
            self.gateway.on_mcore_telemetry(tlm, now_ms)
        elif can_id == SysMgmtRsp.CAN_ID:
            try:
                SysMgmtRsp.unpack(data)
            except ValueError:
                self.crc_errors += 1

    def drain_rx(self, now_ms: int) -> int:
        cnt = 0
        while True:
            pkt = self.transport.recv(timeout_s=0.0)
            if pkt is None:
                break
            cnt += 1
            self._handle_rx(pkt[0], pkt[1], now_ms)
        return cnt

    def tick_once(self, now_ms: int | None = None) -> GatewayTickOutput:
        ts_ms = self._clock_fn() if now_ms is None else now_ms
        self.drain_rx(ts_ms)

        obs = self.poller.latest() if self.poller is not None else self._manual_chunk
        nom_vx_mm_s = 0
        nom_wz_mrad_s = 0
        if obs is not None and (ts_ms - obs.obs_ts_ms) <= self.chunk_timeout_ms:
            self.gateway.shield.update_observation(obs.min_dist_m, obs.obs_ts_ms)
            vx_m_s, wz_rad_s = sample_chunk_velocity(obs.steps, obs.dt_ms, ts_ms - obs.obs_ts_ms)
            nom_vx_mm_s = int(round(vx_m_s * 1000.0))
            nom_wz_mrad_s = int(round(wz_rad_s * 1000.0))

        if self._lease_id is None and not self._lease_vetoed:
            acq = self.gateway.arbiter.acquire_lease(self.exec_mode, now_ms=ts_ms, ttl_ms=self.lease_ttl_ms)
            if acq.code == ArbiterError.OK and acq.lease is not None:
                self._lease_id = acq.lease.lease_id

        if self._lease_id is not None:
            err = self.gateway.arbiter.submit_command(
                self.exec_mode,
                self._lease_id,
                nom_vx_mm_s,
                nom_wz_mrad_s,
                now_ms=ts_ms,
                auto_renew_ttl_ms=self.lease_ttl_ms,
            )
            if err in (ArbiterError.ERR_INVALID_TOKEN, ArbiterError.ERR_LEASE_EXPIRED):
                self._lease_id = None
                self._lease_vetoed = True

        out = self.gateway.step(ts_ms)
        self.last_out = out
        if out.mcore_fault_active:
            self._lease_id = None
            self._lease_vetoed = True
            self.mcore_fault_ticks += 1
        elif "PERCEPTION_STALE" in out.shield_reasons:
            self.perception_stale_ticks += 1
        elif out.cmd_frame.req_state == int(FsmState.ACTIVE):
            self.active_ticks += 1

        self.transport.send(CmdMotionHb.CAN_ID, out.cmd_frame.pack())
        self.frames_sent += 1
        return out

    def stats(self) -> ExecutorStats:
        tlm = self.last_tlm
        out = self.last_out
        p50 = p99 = mx = 0.0
        if self._tick_deltas_us:
            j = sorted(abs(dt - 10_000.0) for dt in self._tick_deltas_us)
            n = len(j)
            p50 = round(j[int(0.50 * (n - 1))], 2)
            p99 = round(j[min(n - 1, int(0.99 * (n - 1)))], 2)
            mx = round(j[-1], 2)
        return ExecutorStats(
            transport=self._transport_name,
            iface=self._iface,
            frames_sent=self.frames_sent,
            tlm_rx_count=self.tlm_rx_count,
            crc_errors=self.crc_errors,
            active_ticks=self.active_ticks,
            perception_stale_ticks=self.perception_stale_ticks,
            mcore_fault_ticks=self.mcore_fault_ticks,
            last_fsm_state=tlm.fsm_state if tlm is not None else None,
            last_fault_bits=tlm.fault_bits if tlm is not None else None,
            last_cmd_vx_mm_s=out.cmd_frame.vx_mm_s if out is not None else None,
            last_cmd_wz_mrad_s=out.cmd_frame.wz_mrad_s if out is not None else None,
            last_echo_cmd_seq=tlm.echo_cmd_seq if tlm is not None else None,
            chunk_poll_ok=self.poller.poll_ok_count if self.poller else 0,
            chunk_poll_err=self.poller.poll_err_count if self.poller else 0,
            chunk_rejected=self.poller.rejected_count if self.poller else 0,
            tick_jitter_p50_us=p50,
            tick_jitter_p99_us=p99,
            tick_jitter_max_us=mx,
        )

    def run_loop(
        self,
        rate_hz: int = 100,
        duration_s: float = 0.0,
        stop_event: threading.Event | None = None,
        clear_fault: bool = False,
        log_interval_s: float = 0.0,
    ) -> ExecutorStats:
        if rate_hz <= 0:
            raise ValueError("rate_hz must be > 0")
        period_s = 1.0 / rate_hz

        if self.poller is not None:
            self.poller.start()

        try:
            if clear_fault:
                self.send_clear_fault(wait_clear_s=0.15)
            start_t = time.perf_counter()
            next_tick = start_t
            last_log_t = start_t

            while True:
                if stop_event is not None and stop_event.is_set():
                    break
                now_t = time.perf_counter()
                if duration_s > 0.0 and (now_t - start_t) >= duration_s:
                    break
                if self._last_tick_perf is not None:
                    self._tick_deltas_us.append((now_t - self._last_tick_perf) * 1_000_000.0)
                self._last_tick_perf = now_t

                out = self.tick_once()
                if log_interval_s > 0.0 and (now_t - last_log_t) >= log_interval_s:
                    last_log_t = now_t
                    obs = self.poller.latest() if self.poller else self._manual_chunk
                    goal_m = obs.goal_mode if obs else "none"
                    cbf_r = obs.cbf_reason if obs else "none"
                    fsm = self.last_tlm.fsm_state if self.last_tlm else -1
                    print(
                        f"[chunk-exec] sent={self.frames_sent} rx={self.tlm_rx_count} "
                        f"goal={goal_m} cbf={cbf_r} cmd=({out.cmd_frame.vx_mm_s}mm/s,{out.cmd_frame.wz_mrad_s}mrad/s) "
                        f"m7_fsm={fsm} reasons={out.shield_reasons}",
                        flush=True,
                    )

                next_tick += period_s
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    next_tick = time.perf_counter()
        finally:
            if self.poller is not None:
                self.poller.stop()

        return self.stats()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="100Hz CAN-FD 连续 MPPI+ZCBF 动作块执行器")
    parser.add_argument("--transport", choices=["socketcan", "mock"], default="socketcan")
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--chunk-url", default="http://127.0.0.1:8091/chunk")
    parser.add_argument("--rate-hz", type=int, default=100)
    parser.add_argument("--duration-s", type=float, default=0.0)
    parser.add_argument("--clear-fault", action="store_true")
    parser.add_argument("--log-interval-s", type=float, default=0.5)
    args = parser.parse_args(argv)

    stop_event = threading.Event()

    def _on_signal(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _on_signal)

    if args.transport == "mock":
        from bench_ipc import MockMCoreSimulator  # noqa: E402

        sim = MockMCoreSimulator()
        sim.start()
        transport: CanTransport = sim
    else:
        transport = SocketCanTransport(args.iface)

    poller = ChunkPoller(url=args.chunk_url, poll_hz=20.0)
    executor = CanFdChunkExecutor(
        transport=transport,
        poller=poller,
        transport_name=args.transport,
        iface=args.iface,
    )
    try:
        stats = executor.run_loop(
            rate_hz=args.rate_hz,
            duration_s=args.duration_s,
            stop_event=stop_event,
            clear_fault=args.clear_fault,
            log_interval_s=args.log_interval_s,
        )
    finally:
        transport.close()

    print(json.dumps(asdict(stats), indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

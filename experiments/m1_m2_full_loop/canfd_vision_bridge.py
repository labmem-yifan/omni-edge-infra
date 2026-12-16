#!/usr/bin/env python3
"""M1+M2 100Hz CAN-FD + 视觉感知全链路闭环网关桥接器（Domain B / Container 1）。

职责边界：
  1. 在主线程以 100Hz 确定性节拍执行：排空 SocketCAN RX -> RTGatewayCore.step() -> 发送 0x101 CAN-FD；
  2. 在独立守护线程以 ~20Hz 轮询端侧视觉桥接 :8090/snapshot?no_image=1（显式禁用代理），
     仅当收到合法有限且未陈旧的 min_dist_m 时更新 LocalSafetyShield；
  3. 严格执行 Policy X（视觉断流 >500ms 触发 PERCEPTION_STALE 锁零速度但保持 100Hz 心跳不断）
     与 M 核安全否决权（SAFE_STOP / fault_bits != 0 立即吊销租约并清零输出）；
  4. 零黑匣子磁盘写盘 I/O（黑匣子落盘由独立进程 ops_blackbox_sidecar.py 承担）。
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import socket
import struct
import sys
import threading
import time
import urllib.error
import urllib.request
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Protocol

_THIS_DIR = Path(__file__).resolve().parent
_ROOT = _THIS_DIR.parents[1]
for _extra_path in (str(_ROOT / "edge-ros2"), str(_ROOT / "harness")):
    if _extra_path not in sys.path:
        sys.path.insert(0, _extra_path)

from omni_gateway.arbiter import ArbiterError  # noqa: E402
from omni_gateway.gateway_core import GatewayTickOutput, RTGatewayCore  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdMotionHb,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SysMgmtReq,
    SysMgmtRsp,
    TlmChassisFast,
)
from omni_gateway.safety_shield import LocalSafetyShield  # noqa: E402


class CanTransport(Protocol):
    """最小化 CAN-FD 传输接口（兼容 SocketCAN 实网与内存 Mock 模拟器）。"""

    def send(self, can_id: int, payload: bytes) -> None: ...
    def recv(self, timeout_s: float) -> tuple[int, bytes] | None: ...
    def close(self) -> None: ...


def canfd_discrete_len(n: int) -> int:
    """将业务字节数向上对齐到 CAN-FD 物理协议允许的离散 DLC 档位（<= 64）。"""
    if n < 0 or n > 64:
        raise ValueError(f"CAN-FD payload length out of range: {n}")
    if n <= 8:
        return n
    for valid_len in (12, 16, 20, 24, 32, 48, 64):
        if n <= valid_len:
            return valid_len
    return 64


class SocketCanTransport:
    """基于纯标准库 AF_CAN 原始套接字的 Linux SocketCAN CAN-FD 传输后端。"""

    # Linux <linux/can/raw.h> 中 CAN_RAW_FD_FRAMES 选项编号为 5
    CAN_RAW_FD_FRAMES = 5
    # struct canfd_frame 内存布局 (72B): can_id(u32) + len(u8) + flags(u8) + 2B padding + data(64s)
    CANFD_FRAME_FMT = "<IBB2x64s"
    CANFD_FRAME_SIZE = struct.calcsize(CANFD_FRAME_FMT)
    # 兼容总线上可能混入的 16B 经典 struct can_frame，避免解包失败
    CAN_CLASSIC_FMT = "<IB3x8s"
    CAN_CLASSIC_SIZE = struct.calcsize(CAN_CLASSIC_FMT)
    CANFD_BRS_FLAG = 0x01

    def __init__(self, iface: str, sock: Any | None = None) -> None:
        self._iface = iface
        self._last_timeout: float | None = None
        if sock is not None:
            self._sock = sock
            return

        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("SocketCAN AF_CAN is only supported on Linux.")
        raw_sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        # 必须开启 CAN-FD 开关，否则内核拒收 72B canfd_frame
        raw_sock.setsockopt(socket.SOL_CAN_RAW, self.CAN_RAW_FD_FRAMES, 1)
        raw_sock.bind((iface,))
        self._sock = raw_sock

    def send(self, can_id: int, payload: bytes) -> None:
        fd_len = canfd_discrete_len(len(payload))
        padded = payload.ljust(64, b"\x00")
        frame = struct.pack(self.CANFD_FRAME_FMT, can_id, fd_len, self.CANFD_BRS_FLAG, padded)
        self._sock.send(frame)

    def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
        if self._last_timeout != timeout_s:
            self._sock.settimeout(timeout_s)
            self._last_timeout = timeout_s
        try:
            raw = self._sock.recv(self.CANFD_FRAME_SIZE)
        except (TimeoutError, BlockingIOError):
            # 非阻塞模式下缓冲区为空会触发 EAGAIN/BlockingIOError，直接返回 None 避免卡死 100Hz 主环
            return None

        if len(raw) == self.CANFD_FRAME_SIZE:
            can_id, length, _flags, data = struct.unpack(self.CANFD_FRAME_FMT, raw)
            return can_id & 0x1FFFFFFF, data[: min(length, 64)]
        if len(raw) == self.CAN_CLASSIC_SIZE:
            can_id, length, data = struct.unpack(self.CAN_CLASSIC_FMT, raw)
            return can_id & 0x1FFFFFFF, data[: min(length, 8)]
        return None

    def close(self) -> None:
        self._sock.close()


def monotonic_ms() -> int:
    """单调毫秒时钟（防 NTP/系统时间跳变污染看门狗与安全护栏）。"""
    return time.monotonic_ns() // 1_000_000


def parse_vision_snapshot(snapshot: Any, max_age_ms: int = 500) -> tuple[float, int] | None:
    """校验 :8090/snapshot JSON 载荷，返回 (min_dist_m, depth_age_ms)；非法/NaN/陈旧返回 None。"""
    if not isinstance(snapshot, dict):
        return None

    min_dist = snapshot.get("min_dist_m")
    if isinstance(min_dist, bool) or not isinstance(min_dist, (int, float)):
        return None
    if not math.isfinite(min_dist) or min_dist < 0.0:
        return None

    age_raw = snapshot.get("depth_age_ms")
    age_ms = 0
    if age_raw is not None:
        if isinstance(age_raw, bool) or not isinstance(age_raw, (int, float)):
            return None
        if not math.isfinite(age_raw) or age_raw < 0 or age_raw > max_age_ms:
            return None
        age_ms = int(age_raw)

    return float(min_dist), age_ms


class VisionSnapshotPoller:
    """独立后台守护线程：周期轮询 :8090/snapshot?no_image=1，绝不阻塞 100Hz CAN 主循环。"""

    def __init__(
        self,
        url: str,
        shield: LocalSafetyShield,
        poll_hz: float = 20.0,
        http_timeout_s: float = 0.2,
        max_age_ms: int = 500,
        clock_fn: Callable[[], int] = monotonic_ms,
    ) -> None:
        if poll_hz <= 0.0:
            raise ValueError("poll_hz must be > 0")
        self._url = url
        self._shield = shield
        self._period_s = 1.0 / poll_hz
        self._http_timeout_s = http_timeout_s
        self._max_age_ms = max_age_ms
        self._clock_fn = clock_fn

        # 显式传入空 ProxyHandler，防止终端 HTTP_PROXY/HTTPS_PROXY 环境变量劫持 localhost 回环请求
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self._lock = threading.Lock()
        self.poll_ok_count: int = 0
        self.poll_err_count: int = 0
        self.rejected_count: int = 0
        self.last_dist_m: float | None = None
        self.last_error: str = ""

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="vision-http-poller", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def poll_once(self, now_ms: int | None = None) -> bool:
        """执行单次 HTTP 拉取并注入合法深度观测；失败或数据异常时直接拒收，等待 500ms 自然过期。"""
        req = urllib.request.Request(self._url, headers={"Accept": "application/json"})
        try:
            with self._opener.open(req, timeout=self._http_timeout_s) as resp:
                raw_bytes = resp.read()
            payload = json.loads(raw_bytes.decode("utf-8"))
        except (urllib.error.URLError, TimeoutError, OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            with self._lock:
                self.poll_err_count += 1
                self.last_error = str(exc)
            return False

        parsed = parse_vision_snapshot(payload, max_age_ms=self._max_age_ms)
        if parsed is None:
            with self._lock:
                self.rejected_count += 1
            return False

        min_dist_m, age_ms = parsed
        ts_ms = self._clock_fn() if now_ms is None else now_ms
        obs_ts_ms = max(0, ts_ms - age_ms)
        if not self._shield.update_observation(min_dist_m, obs_ts_ms):
            with self._lock:
                self.rejected_count += 1
            return False

        with self._lock:
            self.poll_ok_count += 1
            self.last_dist_m = min_dist_m
            self.last_error = ""
        return True

    def _run(self) -> None:
        while not self._stop.is_set():
            t0 = time.perf_counter()
            self.poll_once()
            remain = self._period_s - (time.perf_counter() - t0)
            if remain > 0.0:
                self._stop.wait(remain)


@dataclass
class BridgeStats:
    """100Hz 闭环桥接运行统计摘要。"""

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
    last_vx_act_mm_s: int | None
    last_echo_cmd_seq: int | None
    vision_poll_ok: int
    vision_poll_err: int
    vision_rejected: int
    tick_jitter_p50_us: float = 0.0
    tick_jitter_p99_us: float = 0.0
    tick_jitter_max_us: float = 0.0


class CanFdVisionBridge:
    """100Hz RTGatewayCore + CAN-FD 闭环执行器（无黑匣子磁盘 I/O）。"""

    def __init__(
        self,
        transport: CanTransport,
        gateway: RTGatewayCore | None = None,
        nom_vx_mm_s: int = 0,
        nom_wz_mrad_s: int = 0,
        exec_mode: ExecMode = ExecMode.SCRIPT,
        lease_ttl_ms: int = 500,
        poller: VisionSnapshotPoller | None = None,
        transport_name: str = "socketcan",
        iface: str = "can0",
        clock_fn: Callable[[], int] = monotonic_ms,
    ) -> None:
        self.transport = transport
        self.gateway = gateway if gateway is not None else RTGatewayCore()
        self.nom_vx_mm_s = int(nom_vx_mm_s)
        self.nom_wz_mrad_s = int(nom_wz_mrad_s)
        self.exec_mode = exec_mode
        self.lease_ttl_ms = int(lease_ttl_ms)
        self.poller = poller
        self._transport_name = transport_name
        self._iface = iface
        self._clock_fn = clock_fn

        self._lease_id: int | None = None
        # 一旦 M 核 SAFE_STOP 吊销或被更高优先级抢占，禁止脚本静默自动复飞
        self._lease_vetoed: bool = False
        self._mgmt_seq: int = 0

        self.frames_sent: int = 0
        self.tlm_rx_count: int = 0
        self.crc_errors: int = 0
        self.active_ticks: int = 0
        self.perception_stale_ticks: int = 0
        self.mcore_fault_ticks: int = 0
        self.last_tlm: TlmChassisFast | None = None
        self.last_mgmt_rsp: SysMgmtRsp | None = None
        self._tick_deltas_us: list[float] = []
        self._last_tick_perf: float | None = None

    def send_clear_fault(self, wait_clear_s: float = 0.15) -> bool:
        """发送 0x301 CLEAR_FAULT 显式清故障请求，并短暂等待 M 核退出 SAFE_STOP。"""
        self._mgmt_seq = (self._mgmt_seq + 1) & 0xFFFF
        req = self.gateway.build_clear_fault_req(self._mgmt_seq)
        self.transport.send(SysMgmtReq.CAN_ID, req.pack())

        deadline = time.perf_counter() + max(0.0, wait_clear_s)
        cleared = False
        while time.perf_counter() < deadline:
            pkt = self.transport.recv(timeout_s=0.01)
            if pkt is None:
                continue
            now_ms = self._clock_fn()
            self._handle_rx_frame(pkt[0], pkt[1], now_ms)
            if self.last_tlm is not None and (
                self.last_tlm.fsm_state != int(FsmState.SAFE_STOP) and self.last_tlm.fault_bits == 0
            ):
                cleared = True
                break

        if cleared:
            self._lease_vetoed = False
        return cleared

    def _handle_rx_frame(self, can_id: int, data: bytes, now_ms: int) -> None:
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
                rsp = SysMgmtRsp.unpack(data)
            except ValueError:
                self.crc_errors += 1
                return
            self.last_mgmt_rsp = rsp

    def drain_rx(self, now_ms: int) -> int:
        """非阻塞排空当前所有已到达的 CAN-FD 接收帧，绝不阻塞 100Hz 控制节拍。"""
        count = 0
        while True:
            pkt = self.transport.recv(timeout_s=0.0)
            if pkt is None:
                break
            count += 1
            self._handle_rx_frame(pkt[0], pkt[1], now_ms)
        return count

    def tick_once(self, now_ms: int | None = None) -> GatewayTickOutput:
        """执行单个 100Hz 闭环周期：非阻塞收遥测 -> 仲裁与安全护栏 -> 下发 0x101 心跳帧。"""
        ts_ms = self._clock_fn() if now_ms is None else now_ms
        self.drain_rx(ts_ms)

        if self._lease_id is None and not self._lease_vetoed:
            acq = self.gateway.arbiter.acquire_lease(self.exec_mode, now_ms=ts_ms, ttl_ms=self.lease_ttl_ms)
            if acq.code == ArbiterError.OK and acq.lease is not None:
                self._lease_id = acq.lease.lease_id

        if self._lease_id is not None:
            err = self.gateway.arbiter.submit_command(
                self.exec_mode,
                self._lease_id,
                self.nom_vx_mm_s,
                self.nom_wz_mrad_s,
                now_ms=ts_ms,
                auto_renew_ttl_ms=self.lease_ttl_ms,
            )
            if err in (ArbiterError.ERR_INVALID_TOKEN, ArbiterError.ERR_LEASE_EXPIRED):
                self._lease_id = None
                self._lease_vetoed = True

        out = self.gateway.step(ts_ms)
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

    def stats(self) -> BridgeStats:
        tlm = self.last_tlm
        p50_us = p99_us = max_us = 0.0
        if self._tick_deltas_us:
            jitters = sorted(abs(dt_us - 10_000.0) for dt_us in self._tick_deltas_us)
            n = len(jitters)
            p50_us = round(jitters[int(0.50 * (n - 1))], 2)
            p99_us = round(jitters[min(n - 1, int(0.99 * (n - 1)))], 2)
            max_us = round(jitters[-1], 2)
        return BridgeStats(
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
            last_vx_act_mm_s=tlm.vx_act_mm_s if tlm is not None else None,
            last_echo_cmd_seq=tlm.echo_cmd_seq if tlm is not None else None,
            vision_poll_ok=self.poller.poll_ok_count if self.poller is not None else 0,
            vision_poll_err=self.poller.poll_err_count if self.poller is not None else 0,
            vision_rejected=self.poller.rejected_count if self.poller is not None else 0,
            tick_jitter_p50_us=p50_us,
            tick_jitter_p99_us=p99_us,
            tick_jitter_max_us=max_us,
        )

    def run_loop(
        self,
        rate_hz: int = 100,
        duration_s: float = 0.0,
        stop_event: threading.Event | None = None,
        clear_fault: bool = False,
        log_interval_s: float = 0.0,
    ) -> BridgeStats:
        """运行 100Hz 实时闭环主循环；duration_s <= 0 时持续运行直到收到停止信号。"""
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
                    tlm_state = self.last_tlm.fsm_state if self.last_tlm is not None else -1
                    tlm_fault = self.last_tlm.fault_bits if self.last_tlm is not None else -1
                    print(
                        f"[bridge] sent={self.frames_sent} rx={self.tlm_rx_count} "
                        f"cmd_req={out.cmd_frame.req_state} vx={out.cmd_frame.vx_mm_s} "
                        f"reasons={out.shield_reasons} m7_fsm={tlm_state} fault=0x{max(0, tlm_fault):x}",
                        flush=True,
                    )

                next_tick += period_s
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    # 发生系统调度滞后时重锚节拍，避免长时间追赶连发
                    next_tick = time.perf_counter()
        finally:
            if self.poller is not None:
                self.poller.stop()

        return self.stats()


def _parse_exec_mode(name: str) -> ExecMode:
    mapping = {
        "script": ExecMode.SCRIPT,
        "vla": ExecMode.VLA,
        "manual": ExecMode.MANUAL,
    }
    return mapping[name]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="omni-edge-infra M1+M2 100Hz CAN-FD + Vision Bridge")
    parser.add_argument("--transport", choices=["socketcan", "mock"], default="socketcan")
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--vision-url", default="http://127.0.0.1:8090/snapshot?no_image=1")
    parser.add_argument("--rate-hz", type=int, default=100)
    parser.add_argument("--duration-s", type=float, default=0.0, help="<=0 表示持续运行直到 Ctrl+C/SIGTERM")
    parser.add_argument("--nom-vx-mm-s", type=int, default=0)
    parser.add_argument("--nom-wz-mrad-s", type=int, default=0)
    parser.add_argument("--exec-mode", choices=["script", "vla", "manual"], default="script")
    parser.add_argument("--vision-poll-hz", type=float, default=20.0)
    parser.add_argument("--obs-timeout-ms", type=int, default=500)
    parser.add_argument("--clear-fault", action="store_true", help="启动时发送 0x301 CLEAR_FAULT")
    parser.add_argument("--log-interval-s", type=float, default=1.0)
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

    gateway = RTGatewayCore()
    poller = VisionSnapshotPoller(
        url=args.vision_url,
        shield=gateway.shield,
        poll_hz=args.vision_poll_hz,
        max_age_ms=args.obs_timeout_ms,
    )
    bridge = CanFdVisionBridge(
        transport=transport,
        gateway=gateway,
        nom_vx_mm_s=args.nom_vx_mm_s,
        nom_wz_mrad_s=args.nom_wz_mrad_s,
        exec_mode=_parse_exec_mode(args.exec_mode),
        poller=poller,
        transport_name=args.transport,
        iface=args.iface,
    )

    try:
        summary = bridge.run_loop(
            rate_hz=args.rate_hz,
            duration_s=args.duration_s,
            stop_event=stop_event,
            clear_fault=args.clear_fault,
            log_interval_s=args.log_interval_s,
        )
    finally:
        transport.close()

    print(json.dumps(asdict(summary), indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

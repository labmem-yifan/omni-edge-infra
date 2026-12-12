#!/usr/bin/env python3
"""P0 Agent Harness 基准压测工具：验证 A-core <-> M-core 100Hz IPC RTT 与 200ms 看门狗 SLO 门禁。

支持的两种运行模式：
  1. `--transport mock`      : 零依赖纯 Python 内存模拟器（Windows/任意环境直接验证协议与状态机逻辑）；
  2. `--transport socketcan` : 真实 Linux AF_CAN 原始套接字（WSL2 `vcan0` 对接 `sim_mcore_canfd` 或真机 `can0` 对接 STM32H723）。

三阶段自动化验收流程：
  Stage 1: 按指定频率（默认 100Hz）连续发送控制心跳 `0x101`，通过遥测回显 `echo_cmd_seq` 统计 P50/P95/P99 RTT；
  Stage 2: 主动停发心跳，测量 M-core 从最后一帧起多久切入 `SAFE_STOP` 并置位 `HEARTBEAT_TIMEOUT`；
  Stage 3: 发送 `CLEAR_FAULT` 管理请求 `0x301`，验证 M-core 安全恢复到 `IDLE_LOCKED` 状态。
"""

from __future__ import annotations

import argparse
import json
import queue
import socket
import struct
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Protocol

# 将 edge-ros2 加入搜索路径，直接复用由 protocol.json 生成的 omni_gateway.proto
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "edge-ros2"))

from omni_gateway.proto import (  # noqa: E402
    WATCHDOG_TIMEOUT_MS,
    CmdMotionHb,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SafetyVeto,
    SysMgmtReq,
    SysMgmtRsp,
    TlmChassisFast,
)


class CanTransport(Protocol):
    """最小化 CAN-FD 传输后端抽象接口（Mock 内存队列与真实 SocketCAN 共享同一套压测引擎）。"""

    def send(self, can_id: int, payload: bytes) -> None: ...
    def recv(self, timeout_s: float) -> tuple[int, bytes] | None: ...
    def close(self) -> None: ...


class MockMCoreSimulator:
    """纯 Python 内存态 M-core 模拟器：用于 Mode A 无硬件沙盒，行为与 firmware-zephyr/src/main.c 对齐。"""

    def __init__(self) -> None:
        # 两条线程安全的单向内存队列，分别模拟 A->M 与 M->A 两条 CAN 方向
        self._a_to_m: queue.Queue[tuple[int, bytes]] = queue.Queue()
        self._m_to_a: queue.Queue[tuple[int, bytes]] = queue.Queue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

        # 模拟器内部状态机（等价于 Zephyr 端 chan_motion_cmd 与 chan_safety_state）
        self._fsm_state = FsmState.IDLE_LOCKED
        self._veto_mask = 0
        self._last_cmd_seq = 0
        self._last_hb_ns = 0
        self._vx_act = 0
        self._wz_act = 0
        self._tx_seq = 0

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def send(self, can_id: int, payload: bytes) -> None:
        self._a_to_m.put((can_id, payload))

    def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
        try:
            return self._m_to_a.get(timeout=timeout_s)
        except queue.Empty:
            return None

    def _run(self) -> None:
        """100Hz 周期线程：先排空接收队列 -> 判 200ms 看门狗 -> 发布 0x201 遥测。"""
        next_tick = time.perf_counter()
        while not self._stop.is_set():
            next_tick += 0.01  # 10ms 绝对节拍
            self._drain_rx()
            now_ns = time.perf_counter_ns()
            if self._last_hb_ns > 0:
                elapsed_ms = (now_ns - self._last_hb_ns) / 1_000_000.0
                if elapsed_ms > WATCHDOG_TIMEOUT_MS:
                    self._veto_mask |= SafetyVeto.HEARTBEAT_TIMEOUT
                    self._fsm_state = FsmState.SAFE_STOP
                    self._vx_act = 0
                    self._wz_act = 0

            self._tx_seq = (self._tx_seq + 1) & 0xFFFF
            tlm = TlmChassisFast(
                seq_id=self._tx_seq,
                m_ts_ms=(now_ns // 1_000_000) & 0xFFFFFFFF,
                echo_cmd_seq=self._last_cmd_seq,
                vx_act_mm_s=self._vx_act,
                wz_act_mrad_s=self._wz_act,
                ticks_l=0,
                ticks_r=0,
                fsm_state=int(self._fsm_state),
                reserved=0,
                fault_bits=self._veto_mask,
            )
            self._m_to_a.put((TlmChassisFast.CAN_ID, tlm.pack()))

            sleep_s = next_tick - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)

    def _drain_rx(self) -> None:
        """排空当前周期内 A-core 发来的控制/管理报文（仅最后一条指令的序号生效）。"""
        while True:
            try:
                can_id, payload = self._a_to_m.get_nowait()
            except queue.Empty:
                break

            if can_id == CmdMotionHb.CAN_ID:
                try:
                    cmd = CmdMotionHb.unpack(payload)
                except ValueError:
                    # 校验失败绝不喂狗，且打标 CRC 异常位
                    self._veto_mask |= SafetyVeto.CRC_ERROR_BURST
                    continue
                self._last_cmd_seq = cmd.seq_id
                self._last_hb_ns = time.perf_counter_ns()
                if self._veto_mask == 0:
                    if cmd.req_state == FsmState.ACTIVE:
                        self._fsm_state = FsmState.ACTIVE
                        self._vx_act = cmd.vx_mm_s
                        self._wz_act = cmd.wz_mrad_s
                    else:
                        self._fsm_state = FsmState.IDLE_LOCKED
                        self._vx_act = 0
                        self._wz_act = 0
            elif can_id == SysMgmtReq.CAN_ID:
                req = SysMgmtReq.unpack(payload)
                if req.msg_type == MgmtMsgType.CLEAR_FAULT:
                    # 与真固件保持一致：清零安全否决位、回退 IDLE_LOCKED、刷新喂狗时间、回发 0x302 应答
                    self._veto_mask = 0
                    self._fsm_state = FsmState.IDLE_LOCKED
                    self._vx_act = 0
                    self._wz_act = 0
                    self._last_hb_ns = time.perf_counter_ns()
                    rsp = SysMgmtRsp(
                        msg_type=MgmtMsgType.CLEAR_FAULT,
                        status=0,
                        seq_id=req.seq_id,
                        arg_u32=0,
                    )
                    self._m_to_a.put((SysMgmtRsp.CAN_ID, rsp.pack()))


def _canfd_discrete_len(n: int) -> int:
    """将业务字节数向上对齐到 CAN-FD 物理协议允许的离散 DLC 档位（<= 64）。

    CAN-FD 不支持 26B、58B 等任意长度，超过 8B 后仅允许 12/16/20/24/32/48/64 这 7 个档位。
    """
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
    # struct canfd_frame 内存布局 (共 72 字节):
    #   can_id (u32, 4B) + len (u8, 1B) + flags (u8, 1B) + __res0/__res1 (2B padding) + data (64s)
    CANFD_FRAME_FMT = "<IBB2x64s"
    CANFD_FRAME_SIZE = struct.calcsize(CANFD_FRAME_FMT)

    def __init__(self, iface: str) -> None:
        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("SocketCAN AF_CAN is only supported on Linux.")
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        # 必须开启 CAN-FD 开关，否则内核只接收 16B 经典 struct can_frame 并拒收 72B CAN-FD 帧
        self._sock.setsockopt(socket.SOL_CAN_RAW, self.CAN_RAW_FD_FRAMES, 1)
        self._sock.bind((iface,))

    def send(self, can_id: int, payload: bytes) -> None:
        fd_len = _canfd_discrete_len(len(payload))
        padded = payload.ljust(64, b"\x00")  # 多余空间显式填 0，避免未初始化脏字节
        # flags=0x01 即 CANFD_BRS（数据段比特率切换）
        frame = struct.pack(self.CANFD_FRAME_FMT, can_id, fd_len, 0x01, padded)
        self._sock.send(frame)

    def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
        self._sock.settimeout(timeout_s)
        try:
            raw = self._sock.recv(self.CANFD_FRAME_SIZE)
        except (TimeoutError, BlockingIOError):
            # 当 timeout_s == 0.0 时 settimeout(0.0) 切为非阻塞模式，Linux SocketCAN 空队列返回 EAGAIN (BlockingIOError)
            return None
        can_id, length, _flags, data = struct.unpack(self.CANFD_FRAME_FMT, raw)
        # 屏蔽高位标准帧/错误帧/RTR 标志位，提取真实 11/29 位 CAN ID 并按 len 截取数据
        return can_id & 0x1FFFFFFF, data[:length]

    def close(self) -> None:
        self._sock.close()


@dataclass
class BenchReport:
    """Harness 输出的标准化 JSON 评估报告（供 CI 与 Tuning Agent 消费）。"""

    transport: str
    frames_sent: int
    frames_acked: int
    drop_count: int
    rtt_p50_ms: float
    rtt_p95_ms: float
    rtt_p99_ms: float
    watchdog_tripped: bool
    watchdog_trip_ms: float
    fault_cleared: bool
    slo_passed: bool
    slo_violations: list[str]


def percentile(sorted_vals: list[float], pct: float) -> float:
    """从升序列表中取百分位延迟值（保留 3 位小数，单位 ms）。"""
    if not sorted_vals:
        return 0.0
    idx = int((pct / 100.0) * (len(sorted_vals) - 1))
    return round(sorted_vals[idx], 3)


def run_benchmark(transport: CanTransport, transport_name: str, frames: int, rate_hz: int) -> BenchReport:
    """执行 100Hz 往返压测 + 200ms 看门狗安全急停 + CLEAR_FAULT 恢复验证。"""
    period_s = 1.0 / rate_hz
    send_times: dict[int, float] = {}
    rtts_ms: list[float] = []
    last_hb_sent = 0.0

    # ---- Stage 1: 100Hz 稳态控制心跳发收与应用层 RTT 采样 ----
    for seq in range(1, frames + 1):
        t0 = time.perf_counter()
        cmd = CmdMotionHb(
            seq_id=seq,
            a_ts_ms=int(t0 * 1000) & 0xFFFFFFFF,
            vx_mm_s=400,
            wz_mrad_s=0,
            req_state=int(FsmState.ACTIVE),
            exec_mode=int(ExecMode.SCRIPT),
        )
        send_times[seq] = t0
        last_hb_sent = t0
        transport.send(CmdMotionHb.CAN_ID, cmd.pack())

        # 在本 10ms 周期剩余窗口内等待 M-core 通过 echo_cmd_seq 回显本帧序号
        deadline = t0 + period_s
        while time.perf_counter() < deadline:
            remaining = deadline - time.perf_counter()
            pkt = transport.recv(timeout_s=min(0.005, max(0.0, remaining)))
            if pkt is None:
                continue
            cid, data = pkt
            if cid == TlmChassisFast.CAN_ID:
                tlm = TlmChassisFast.unpack(data)
                if tlm.echo_cmd_seq in send_times and tlm.echo_cmd_seq == seq:
                    rtt = (time.perf_counter() - send_times.pop(seq)) * 1000.0
                    rtts_ms.append(rtt)

    # 额外排空 50ms，回收最后一两帧尚未回到的 echo_cmd_seq
    drain_end = time.perf_counter() + 0.05
    while time.perf_counter() < drain_end and send_times:
        pkt = transport.recv(timeout_s=0.005)
        if pkt and pkt[0] == TlmChassisFast.CAN_ID:
            tlm = TlmChassisFast.unpack(pkt[1])
            if tlm.echo_cmd_seq in send_times:
                rtt = (time.perf_counter() - send_times.pop(tlm.echo_cmd_seq)) * 1000.0
                rtts_ms.append(rtt)

    # ---- Stage 2: 看门狗安全失效测试 —— 主动停发心跳，计时 M-core 多久切入 SAFE_STOP ----
    # 关键锚点：必须从最后一帧心跳发出时刻 last_hb_sent 起算（否则 50ms drain 会把计时少算几十毫秒）
    stop_t0 = last_hb_sent if last_hb_sent > 0.0 else time.perf_counter()
    watchdog_tripped = False
    watchdog_trip_ms = 0.0
    while time.perf_counter() - stop_t0 < 0.5:
        pkt = transport.recv(timeout_s=0.02)
        if pkt and pkt[0] == TlmChassisFast.CAN_ID:
            tlm = TlmChassisFast.unpack(pkt[1])
            if tlm.fsm_state == FsmState.SAFE_STOP and (tlm.fault_bits & SafetyVeto.HEARTBEAT_TIMEOUT):
                watchdog_tripped = True
                watchdog_trip_ms = round((time.perf_counter() - stop_t0) * 1000.0, 2)
                break

    # ---- Stage 3: 显式清故障恢复测试 —— 发送 0x301 CLEAR_FAULT 并验证退出 SAFE_STOP ----
    clear_req = SysMgmtReq(
        msg_type=int(MgmtMsgType.CLEAR_FAULT),
        payload_len=0,
        seq_id=1,
        arg_u32=0,
    )
    transport.send(SysMgmtReq.CAN_ID, clear_req.pack())
    fault_cleared = False
    rec_deadline = time.perf_counter() + 0.3
    while time.perf_counter() < rec_deadline:
        pkt = transport.recv(timeout_s=0.02)
        if pkt and pkt[0] == TlmChassisFast.CAN_ID:
            tlm = TlmChassisFast.unpack(pkt[1])
            if tlm.fsm_state == FsmState.IDLE_LOCKED and tlm.fault_bits == 0:
                fault_cleared = True
                break

    # ---- SLO 门禁判定（P0 沙盒阈值：P99<=15ms、丢包<=2%、看门狗<=280ms 且成功恢复） ----
    rtts_sorted = sorted(rtts_ms)
    drop_count = frames - len(rtts_sorted)
    p99 = percentile(rtts_sorted, 99.0)

    violations: list[str] = []
    if p99 > 15.0:
        violations.append(f"rtt_p99_ms {p99} > 15.0")
    if drop_count > max(2, int(frames * 0.02)):
        violations.append(f"drop_count {drop_count} exceeded 2% threshold")
    if not watchdog_tripped:
        violations.append("watchdog did not trip to SAFE_STOP within 500ms")
    elif watchdog_trip_ms > 280.0:
        violations.append(f"watchdog_trip_ms {watchdog_trip_ms} > 280.0")
    if not fault_cleared:
        violations.append("CLEAR_FAULT did not recover M-core to IDLE_LOCKED")

    return BenchReport(
        transport=transport_name,
        frames_sent=frames,
        frames_acked=len(rtts_sorted),
        drop_count=drop_count,
        rtt_p50_ms=percentile(rtts_sorted, 50.0),
        rtt_p95_ms=percentile(rtts_sorted, 95.0),
        rtt_p99_ms=p99,
        watchdog_tripped=watchdog_tripped,
        watchdog_trip_ms=watchdog_trip_ms,
        fault_cleared=fault_cleared,
        slo_passed=len(violations) == 0,
        slo_violations=violations,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="omni-edge-infra P0 IPC & Watchdog Harness")
    parser.add_argument("--transport", choices=["mock", "socketcan"], default="mock")
    parser.add_argument("--iface", default="vcan0")
    parser.add_argument("--frames", type=int, default=200)
    parser.add_argument("--rate-hz", type=int, default=100)
    args = parser.parse_args()

    if args.transport == "mock":
        sim = MockMCoreSimulator()
        sim.start()
        transport: CanTransport = sim
    else:
        transport = SocketCanTransport(args.iface)

    try:
        report = run_benchmark(transport, args.transport, args.frames, args.rate_hz)
    finally:
        transport.close()

    print(json.dumps(asdict(report), indent=2))
    return 0 if report.slo_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

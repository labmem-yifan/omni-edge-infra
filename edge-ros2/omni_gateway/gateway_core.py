"""RT-Gateway 统一 100Hz 控制中枢（Domain B / Container 1 核心）。

将「服务能力注册 + 租约仲裁 + 安全护栏 + 100Hz CMD_MOTION_HB 生成」收口在同一个控制节拍 step() 内：
  - 若 AI-Perception OOM 或超时，本中枢维持 100Hz 心跳不断并把期望速度安全归零（策略 X）；
  - 若 RT-Gateway 自身死锁导致 step() 停摆，M 核会在 200ms 后因断心跳硬切 SAFE_STOP（策略 Y），
    从架构上消除“独立喂狗线程在控制线程卡死后仍假活喂狗”的隐患。

红线约束：严禁在本文件及同目录引入任何磁盘黑匣子写入或重型第三方依赖。
"""

from __future__ import annotations

import threading
from dataclasses import dataclass

from omni_gateway.arbiter import MotionArbiter
from omni_gateway.proto import (
    CmdMotionHb,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SysMgmtReq,
    TlmChassisFast,
)
from omni_gateway.registry import ServiceRegistry
from omni_gateway.safety_shield import LocalSafetyShield


@dataclass(frozen=True)
class GatewayTickOutput:
    """单个 100Hz 节拍产出，可直接序列化下发 SocketCAN。"""

    cmd_frame: CmdMotionHb
    mcore_fault_active: bool
    shield_reasons: tuple[str, ...]
    lease_id: int
    cmd_stale: bool


class RTGatewayCore:
    """Container 1 [RT-Gateway] 核心编排器，严格执行硬优先级仲裁链。"""

    def __init__(
        self,
        registry: ServiceRegistry | None = None,
        arbiter: MotionArbiter | None = None,
        shield: LocalSafetyShield | None = None,
    ) -> None:
        self.registry = registry if registry is not None else ServiceRegistry()
        self.arbiter = arbiter if arbiter is not None else MotionArbiter()
        self.shield = shield if shield is not None else LocalSafetyShield()

        self._tlm_lock = threading.Lock()
        self._last_tlm: TlmChassisFast | None = None
        self._last_tlm_rx_ms: int | None = None
        self._tx_seq_id: int = 0

    def on_mcore_telemetry(self, tlm: TlmChassisFast, now_ms: int) -> None:
        """刷新最近收到的 M 核 0x201 遥测状态（高优一票否决源）。"""
        with self._tlm_lock:
            self._last_tlm = tlm
            self._last_tlm_rx_ms = now_ms

    def on_capability_report(self, capability_mask: int, now_ms: int) -> None:
        """响应 M 核 CAPABILITY_REPORT，更新 SOA 硬件能力表。"""
        self.registry.on_capability_report(capability_mask, now_ms)

    def build_clear_fault_req(self, seq_id: int) -> SysMgmtReq:
        """构造 0x301 CLEAR_FAULT 显式清故障报文（含自动校验与打包能力）。"""
        return SysMgmtReq(
            msg_type=int(MgmtMsgType.CLEAR_FAULT),
            payload_len=0,
            seq_id=seq_id & 0xFFFF,
            arg_u32=0,
        )

    def build_capability_query_req(self, seq_id: int) -> SysMgmtReq:
        """构造 0x301 CAPABILITY_QUERY 上电能力握手报文。"""
        return SysMgmtReq(
            msg_type=int(MgmtMsgType.CAPABILITY_QUERY),
            payload_len=0,
            seq_id=seq_id & 0xFFFF,
            arg_u32=0,
        )

    def _is_mcore_fault_active(self) -> bool:
        with self._tlm_lock:
            tlm = self._last_tlm
        if tlm is None:
            return False
        return tlm.fsm_state == int(FsmState.SAFE_STOP) or tlm.fault_bits != 0

    def step(self, now_ms: int) -> GatewayTickOutput:
        """执行单次 100Hz 仲裁与护栏过滤，生成待发 CAN-FD 心跳控制帧。

        硬优先级链（不可颠倒）：
          M 核硬安全 (SAFE_STOP / fault_bits != 0)
            > Local Safety Shield
            > 人工遥控 MANUAL > 当前租约 Owner (SCRIPT / VLA)
        """
        self._tx_seq_id = (self._tx_seq_id + 1) & 0xFFFF
        seq_id = self._tx_seq_id
        a_ts_ms = now_ms & 0xFFFFFFFF

        # 1. M 核硬安全最高优先级：一旦 M 核报错或进 SAFE_STOP，立即清权清零
        if self._is_mcore_fault_active():
            self.arbiter.revoke_all()
            frame = CmdMotionHb(
                seq_id=seq_id,
                a_ts_ms=a_ts_ms,
                vx_mm_s=0,
                wz_mrad_s=0,
                req_state=int(FsmState.IDLE_LOCKED),
                exec_mode=int(ExecMode.NONE),
                flags=0,
                reserved=0,
            )
            return GatewayTickOutput(
                cmd_frame=frame,
                mcore_fault_active=True,
                shield_reasons=("MCORE_FAULT_VETO",),
                lease_id=0,
                cmd_stale=False,
            )

        # 2. 租约仲裁（无等待队列 + 两级超时检查）
        resolved = self.arbiter.resolve(now_ms)
        if resolved.req_state != FsmState.ACTIVE:
            frame = CmdMotionHb(
                seq_id=seq_id,
                a_ts_ms=a_ts_ms,
                vx_mm_s=0,
                wz_mrad_s=0,
                req_state=int(FsmState.IDLE_LOCKED),
                exec_mode=int(resolved.exec_mode),
                flags=0,
                reserved=0,
            )
            return GatewayTickOutput(
                cmd_frame=frame,
                mcore_fault_active=False,
                shield_reasons=(),
                lease_id=resolved.lease_id,
                cmd_stale=resolved.cmd_stale,
            )

        # 3. 本地安全护栏（必须过副驾刹车；若感知失明则降级为 IDLE_LOCKED 但维持 100Hz 心跳不断）
        decision = self.shield.filter_command(resolved.vx_mm_s, resolved.wz_mrad_s, now_ms)
        if "PERCEPTION_STALE" in decision.reasons:
            frame = CmdMotionHb(
                seq_id=seq_id,
                a_ts_ms=a_ts_ms,
                vx_mm_s=0,
                wz_mrad_s=0,
                req_state=int(FsmState.IDLE_LOCKED),
                exec_mode=int(resolved.exec_mode),
                flags=0,
                reserved=0,
            )
            return GatewayTickOutput(
                cmd_frame=frame,
                mcore_fault_active=False,
                shield_reasons=decision.reasons,
                lease_id=resolved.lease_id,
                cmd_stale=False,
            )

        frame = CmdMotionHb(
            seq_id=seq_id,
            a_ts_ms=a_ts_ms,
            vx_mm_s=decision.vx_safe_mm_s,
            wz_mrad_s=decision.wz_safe_mrad_s,
            req_state=int(FsmState.ACTIVE),
            exec_mode=int(resolved.exec_mode),
            flags=0,
            reserved=0,
        )
        return GatewayTickOutput(
            cmd_frame=frame,
            mcore_fault_active=False,
            shield_reasons=decision.reasons,
            lease_id=resolved.lease_id,
            cmd_stale=False,
        )

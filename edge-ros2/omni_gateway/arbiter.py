"""双通道运动租约仲裁器（Domain B / RT-Gateway）。

核心约束：
  1. 同一时刻仅允许一个控制源（MANUAL / SCRIPT / VLA）持有排他性运动租约；
  2. 实时运动控制严禁排队：冲突时 Fail-Fast 立刻拒绝，绝不缓存过时指令延迟触发；
  3. 区分租约 TTL（控制权存活）与单帧指令超时（速度新鲜度），防止策略卡死后继续按老速度行驶；
  4. MANUAL 抢占并松手后统一退回 NONE / IDLE_LOCKED，绝不自动恢复先前被打断的 SCRIPT。
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from enum import IntEnum

from omni_gateway.proto import ExecMode, FsmState

_INT16_MIN = -32768
_INT16_MAX = 32767

# 仲裁静态优先级：MANUAL 严格高于自动化通道；SCRIPT 与 VLA 同级互斥，不可隐式互抢
_MODE_PRIORITY: dict[ExecMode, int] = {
    ExecMode.NONE: 0,
    ExecMode.VLA: 10,
    ExecMode.SCRIPT: 10,
    ExecMode.MANUAL: 100,
}


class ArbiterError(IntEnum):
    """仲裁操作返回码。"""

    OK = 0
    ERR_BUSY = 1
    ERR_INVALID_MODE = 2
    ERR_INVALID_TOKEN = 3
    ERR_LEASE_EXPIRED = 4
    ERR_INVALID_CMD = 5
    ERR_M_CORE_FAULT = 6


@dataclass(frozen=True)
class Lease:
    """单一职责运动租约令牌：单调递增 lease_id 防止被抢占前任穿透发帧。"""

    owner: ExecMode
    lease_id: int
    expires_at_ms: int


@dataclass(frozen=True)
class ArbiterResult:
    """租约申请/续约/释放的统一响应。"""

    code: ArbiterError
    lease: Lease | None
    reason: str


@dataclass(frozen=True)
class ResolvedMotion:
    """仲裁器输出给安全护栏的单帧运动决策快照。"""

    exec_mode: ExecMode
    req_state: FsmState
    vx_mm_s: int
    wz_mrad_s: int
    lease_id: int
    cmd_stale: bool


class MotionArbiter:
    """线程安全的无排队独占租约仲裁器（锁内纯内存计算，零阻塞）。"""

    def __init__(
        self,
        default_lease_ttl_ms: int = 500,
        cmd_timeout_ms: int = 200,
    ) -> None:
        if default_lease_ttl_ms <= 0 or cmd_timeout_ms <= 0:
            raise ValueError("default_lease_ttl_ms and cmd_timeout_ms must be > 0")
        self._lock = threading.Lock()
        self._default_lease_ttl_ms = default_lease_ttl_ms
        self._cmd_timeout_ms = cmd_timeout_ms

        self._next_lease_id = 0
        self._lease: Lease | None = None
        self._vx_mm_s = 0
        self._wz_mrad_s = 0
        self._cmd_updated_at_ms: int | None = None

    def _clear_lease_locked(self) -> None:
        """前置条件：调用方必须已持有 self._lock。立即清零速度防残留串帧。"""
        self._lease = None
        self._vx_mm_s = 0
        self._wz_mrad_s = 0
        self._cmd_updated_at_ms = None

    def _evict_if_expired_locked(self, now_ms: int) -> None:
        """前置条件：调用方必须已持有 self._lock。"""
        if self._lease is not None and now_ms >= self._lease.expires_at_ms:
            self._clear_lease_locked()

    def _validate_owner(self, owner: ExecMode) -> ExecMode | None:
        if isinstance(owner, bool):
            return None
        try:
            mode = ExecMode(owner)
        except ValueError:
            return None
        if mode == ExecMode.NONE:
            return None
        return mode

    def _validate_ts(self, now_ms: int) -> bool:
        return not isinstance(now_ms, bool) and now_ms >= 0

    def acquire_lease(
        self,
        owner: ExecMode,
        now_ms: int,
        ttl_ms: int | None = None,
        force: bool = False,
    ) -> ArbiterResult:
        """申请或按优先级抢占控制租约；同级并发碰撞立即返回 ERR_BUSY 而不排队。"""
        mode = self._validate_owner(owner)
        if mode is None:
            return ArbiterResult(ArbiterError.ERR_INVALID_MODE, None, "INVALID_EXEC_MODE")
        if not self._validate_ts(now_ms):
            return ArbiterResult(ArbiterError.ERR_INVALID_CMD, None, "INVALID_TIMESTAMP")

        effective_ttl = self._default_lease_ttl_ms if ttl_ms is None else ttl_ms
        if isinstance(effective_ttl, bool) or effective_ttl <= 0:
            return ArbiterResult(ArbiterError.ERR_INVALID_CMD, None, "INVALID_TTL")

        with self._lock:
            self._evict_if_expired_locked(now_ms)

            if self._lease is not None:
                if self._lease.owner == mode:
                    # 同一控制源重入视为刷新租约，但保留同一 lease_id 或顺延 TTL
                    refreshed = Lease(
                        owner=mode,
                        lease_id=self._lease.lease_id,
                        expires_at_ms=now_ms + effective_ttl,
                    )
                    self._lease = refreshed
                    return ArbiterResult(ArbiterError.OK, refreshed, "REACQUIRED")

                cur_prio = _MODE_PRIORITY[self._lease.owner]
                req_prio = _MODE_PRIORITY[mode]
                can_preempt = (req_prio > cur_prio) or (force and req_prio >= cur_prio)
                if not can_preempt:
                    return ArbiterResult(
                        ArbiterError.ERR_BUSY,
                        None,
                        f"HELD_BY_{self._lease.owner.name}",
                    )

            # 新控制源上任或抢占成功：必须清空前任速度状态，防止抢占首拍沿用旧速度
            self._next_lease_id += 1
            new_lease = Lease(
                owner=mode,
                lease_id=self._next_lease_id,
                expires_at_ms=now_ms + effective_ttl,
            )
            self._lease = new_lease
            self._vx_mm_s = 0
            self._wz_mrad_s = 0
            self._cmd_updated_at_ms = None
            return ArbiterResult(ArbiterError.OK, new_lease, "ACQUIRED")

    def renew_lease(
        self,
        owner: ExecMode,
        lease_id: int,
        now_ms: int,
        ttl_ms: int | None = None,
    ) -> ArbiterResult:
        """校验身份与令牌无误后顺延租约截止时刻。"""
        mode = self._validate_owner(owner)
        if mode is None:
            return ArbiterResult(ArbiterError.ERR_INVALID_MODE, None, "INVALID_EXEC_MODE")
        if not self._validate_ts(now_ms):
            return ArbiterResult(ArbiterError.ERR_INVALID_CMD, None, "INVALID_TIMESTAMP")

        effective_ttl = self._default_lease_ttl_ms if ttl_ms is None else ttl_ms
        if isinstance(effective_ttl, bool) or effective_ttl <= 0:
            return ArbiterResult(ArbiterError.ERR_INVALID_CMD, None, "INVALID_TTL")

        with self._lock:
            self._evict_if_expired_locked(now_ms)
            if self._lease is None:
                return ArbiterResult(ArbiterError.ERR_LEASE_EXPIRED, None, "NO_ACTIVE_LEASE")
            if self._lease.owner != mode or self._lease.lease_id != lease_id:
                return ArbiterResult(ArbiterError.ERR_INVALID_TOKEN, None, "TOKEN_MISMATCH")

            refreshed = Lease(
                owner=mode,
                lease_id=lease_id,
                expires_at_ms=now_ms + effective_ttl,
            )
            self._lease = refreshed
            return ArbiterResult(ArbiterError.OK, refreshed, "RENEWED")

    def release_lease(self, owner: ExecMode, lease_id: int, now_ms: int) -> ArbiterResult:
        """显式释放租约并强制归零速度退回 IDLE_LOCKED（绝不自动回弹给先前被抢占者）。"""
        mode = self._validate_owner(owner)
        if mode is None:
            return ArbiterResult(ArbiterError.ERR_INVALID_MODE, None, "INVALID_EXEC_MODE")
        if not self._validate_ts(now_ms):
            return ArbiterResult(ArbiterError.ERR_INVALID_CMD, None, "INVALID_TIMESTAMP")

        with self._lock:
            self._evict_if_expired_locked(now_ms)
            if self._lease is None:
                return ArbiterResult(ArbiterError.ERR_LEASE_EXPIRED, None, "NO_ACTIVE_LEASE")
            if self._lease.owner != mode or self._lease.lease_id != lease_id:
                return ArbiterResult(ArbiterError.ERR_INVALID_TOKEN, None, "TOKEN_MISMATCH")

            self._clear_lease_locked()
            return ArbiterResult(ArbiterError.OK, None, "RELEASED_TO_IDLE")

    def submit_command(
        self,
        owner: ExecMode,
        lease_id: int,
        vx_mm_s: float,
        wz_mrad_s: float,
        now_ms: int,
        auto_renew_ttl_ms: int | None = None,
    ) -> ArbiterError:
        """持卡者提交最新整车期望速度；必须严格匹配未过期的 (owner, lease_id)。"""
        mode = self._validate_owner(owner)
        if mode is None:
            return ArbiterError.ERR_INVALID_MODE
        if not self._validate_ts(now_ms):
            return ArbiterError.ERR_INVALID_CMD
        if isinstance(vx_mm_s, bool) or isinstance(wz_mrad_s, bool):
            return ArbiterError.ERR_INVALID_CMD
        if not (math.isfinite(vx_mm_s) and math.isfinite(wz_mrad_s)):
            return ArbiterError.ERR_INVALID_CMD
        if auto_renew_ttl_ms is not None and (isinstance(auto_renew_ttl_ms, bool) or auto_renew_ttl_ms <= 0):
            return ArbiterError.ERR_INVALID_CMD

        vx_int = int(round(vx_mm_s))
        wz_int = int(round(wz_mrad_s))
        if not (_INT16_MIN <= vx_int <= _INT16_MAX and _INT16_MIN <= wz_int <= _INT16_MAX):
            return ArbiterError.ERR_INVALID_CMD

        with self._lock:
            self._evict_if_expired_locked(now_ms)
            if self._lease is None:
                return ArbiterError.ERR_LEASE_EXPIRED
            if self._lease.owner != mode or self._lease.lease_id != lease_id:
                return ArbiterError.ERR_INVALID_TOKEN

            self._vx_mm_s = vx_int
            self._wz_mrad_s = wz_int
            self._cmd_updated_at_ms = now_ms
            if auto_renew_ttl_ms is not None:
                self._lease = Lease(
                    owner=mode,
                    lease_id=lease_id,
                    expires_at_ms=now_ms + auto_renew_ttl_ms,
                )
            return ArbiterError.OK

    def resolve(self, now_ms: int) -> ResolvedMotion:
        """100Hz 下发节拍调用：检查租约 TTL 与单帧速度新鲜度，输出唯一期望运动状态。"""
        if not self._validate_ts(now_ms):
            return ResolvedMotion(ExecMode.NONE, FsmState.IDLE_LOCKED, 0, 0, 0, True)

        with self._lock:
            self._evict_if_expired_locked(now_ms)
            if self._lease is None:
                return ResolvedMotion(ExecMode.NONE, FsmState.IDLE_LOCKED, 0, 0, 0, False)

            if self._cmd_updated_at_ms is None:
                return ResolvedMotion(
                    self._lease.owner,
                    FsmState.IDLE_LOCKED,
                    0,
                    0,
                    self._lease.lease_id,
                    True,
                )

            # 防时钟回拨：now_ms 倒退时按指令陈旧处理，禁止放行运动
            if now_ms < self._cmd_updated_at_ms or (now_ms - self._cmd_updated_at_ms) > self._cmd_timeout_ms:
                return ResolvedMotion(
                    self._lease.owner,
                    FsmState.IDLE_LOCKED,
                    0,
                    0,
                    self._lease.lease_id,
                    True,
                )

            return ResolvedMotion(
                self._lease.owner,
                FsmState.ACTIVE,
                self._vx_mm_s,
                self._wz_mrad_s,
                self._lease.lease_id,
                False,
            )

    def revoke_all(self) -> None:
        """M 核触发硬安全保护时立即吊销一切上层租约并归零控制指令。"""
        with self._lock:
            self._clear_lease_locked()

    def get_current_lease(self, now_ms: int) -> Lease | None:
        """读取当前有效租约快照（只读监控使用）。"""
        if not self._validate_ts(now_ms):
            return None
        with self._lock:
            self._evict_if_expired_locked(now_ms)
            return self._lease

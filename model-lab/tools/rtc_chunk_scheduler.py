#!/usr/bin/env python3
"""纯标准库 Real-Time Chunking (RTC) 异步动作块调度器原型。

工程作用：
  将慢速 AI 策略/世界模型推理（10~25Hz，单次推理耗时 d 拍）平滑桥接到
  100Hz 确定性 `RT-Gateway` 控制循环：
    1. 前缀冻结 (Prefix Freezing)：正在推理的 d 拍窗口内继续执行已承诺的旧动作前缀，绝不因等模型推理而停顿；
    2. 重叠边界融合 (Overlap Blending)：新动作块到达后，在重叠区间 [d .. d+blend] 用平滑斜坡融合新旧指令，消除边界阶跃抖动；
    3. 断流 Fail-Closed 收敛：一旦动作块耗尽或超时陈旧（stale），立刻输出 (0.0, 0.0) 悬停并标记 stale。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class ActionStep:
    """单步归一化或物理控制指令。"""

    vx_mm_s: float
    wz_mrad_s: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.vx_mm_s) and math.isfinite(self.wz_mrad_s)):
            raise ValueError("ActionStep values must be finite")


@dataclass(frozen=True)
class RTCOutput:
    """当前 10ms 控制拍输出的最终调度指令与白盒诊断标签。"""

    vx_mm_s: float
    wz_mrad_s: float
    source: str
    stale: bool
    blend_alpha: float


class RealTimeChunkScheduler:
    """异步动作块调度器（对齐 Physical Intelligence RTC 思路，纯 Python 零依赖）。"""

    def __init__(
        self,
        inference_delay_steps: int = 2,
        blend_steps: int = 3,
        max_dvx_per_step: float = 120.0,
        max_dwz_per_step: float = 300.0,
        max_chunk_age_ms: int = 400,
    ) -> None:
        if inference_delay_steps < 0:
            raise ValueError("inference_delay_steps must be >= 0")
        if blend_steps < 0:
            raise ValueError("blend_steps must be >= 0")
        if max_dvx_per_step <= 0 or max_dwz_per_step <= 0 or max_chunk_age_ms <= 0:
            raise ValueError("Rate limits and max_chunk_age_ms must be > 0")

        self.inference_delay_steps = inference_delay_steps
        self.blend_steps = blend_steps
        self.max_dvx_per_step = max_dvx_per_step
        self.max_dwz_per_step = max_dwz_per_step
        self.max_chunk_age_ms = max_chunk_age_ms

        self._active_chunk: list[ActionStep] = []
        self._chunk_issued_ms: int = 0
        self._cursor: int = 0
        self._pending_chunk: list[ActionStep] | None = None
        self._pending_issued_ms: int = 0
        self._last_out = ActionStep(0.0, 0.0)

    def submit_chunk(self, actions: Sequence[ActionStep], issued_at_ms: int) -> None:
        """提交 AI 容器异步算出的最新 Action Chunk（若包含非有限值或为空则拒收）。"""
        if not actions:
            raise ValueError("Action chunk cannot be empty")
        if isinstance(issued_at_ms, bool) or issued_at_ms < 0:
            raise ValueError("issued_at_ms must be a non-negative int")
        validated = [ActionStep(a.vx_mm_s, a.wz_mrad_s) for a in actions]

        if not self._active_chunk:
            self._active_chunk = validated
            self._chunk_issued_ms = issued_at_ms
            self._cursor = 0
            return

        # 存入待切换缓冲，保证推理延迟窗口内旧前缀平滑过渡
        self._pending_chunk = validated
        self._pending_issued_ms = issued_at_ms

    def _slew_clamp(self, target: ActionStep) -> ActionStep:
        dvx = max(-self.max_dvx_per_step, min(self.max_dvx_per_step, target.vx_mm_s - self._last_out.vx_mm_s))
        dwz = max(-self.max_dwz_per_step, min(self.max_dwz_per_step, target.wz_mrad_s - self._last_out.wz_mrad_s))
        return ActionStep(self._last_out.vx_mm_s + dvx, self._last_out.wz_mrad_s + dwz)

    def step(self, now_ms: int) -> RTCOutput:
        """在每个控制节拍执行：冻结前缀 -> 边界余弦融合 -> 限斜率 -> 断流归零。"""
        if isinstance(now_ms, bool) or now_ms < 0:
            raise ValueError("now_ms must be a non-negative int")

        if not self._active_chunk:
            self._last_out = ActionStep(0.0, 0.0)
            return RTCOutput(0.0, 0.0, "NO_CHUNK", True, 0.0)

        if now_ms < self._chunk_issued_ms or (now_ms - self._chunk_issued_ms) > self.max_chunk_age_ms:
            self._active_chunk = []
            self._pending_chunk = None
            self._last_out = ActionStep(0.0, 0.0)
            return RTCOutput(0.0, 0.0, "CHUNK_STALE", True, 0.0)

        # 若新 chunk 到达且已经过冻结前缀（或当前块即将耗尽），切入融合或直接切换
        if self._pending_chunk is not None:
            frozen_done = self._cursor >= self.inference_delay_steps
            if frozen_done or self._cursor >= len(self._active_chunk):
                overlap_idx = self._cursor - self.inference_delay_steps
                if self.blend_steps > 0 and 0 <= overlap_idx < self.blend_steps and self._cursor < len(self._active_chunk) and overlap_idx < len(self._pending_chunk):
                    alpha = 0.5 * (1.0 - math.cos(math.pi * (overlap_idx + 1) / (self.blend_steps + 1)))
                    old_a = self._active_chunk[self._cursor]
                    new_a = self._pending_chunk[overlap_idx]
                    blended = ActionStep(
                        (1.0 - alpha) * old_a.vx_mm_s + alpha * new_a.vx_mm_s,
                        (1.0 - alpha) * old_a.wz_mrad_s + alpha * new_a.wz_mrad_s,
                    )
                    self._cursor += 1
                    clamped = self._slew_clamp(blended)
                    self._last_out = clamped
                    return RTCOutput(clamped.vx_mm_s, clamped.wz_mrad_s, "RTC_BLENDED", False, round(alpha, 4))

                # 完成融合窗口，正式切管给新 chunk
                new_cursor = max(0, min(overlap_idx, len(self._pending_chunk) - 1))
                self._active_chunk = self._pending_chunk
                self._chunk_issued_ms = self._pending_issued_ms
                self._pending_chunk = None
                self._cursor = new_cursor

        if self._cursor >= len(self._active_chunk):
            self._last_out = ActionStep(0.0, 0.0)
            return RTCOutput(0.0, 0.0, "CHUNK_EXHAUSTED", True, 0.0)

        raw = self._active_chunk[self._cursor]
        src = "RTC_FROZEN_PREFIX" if (self._pending_chunk is not None and self._cursor < self.inference_delay_steps) else "ACTIVE_CHUNK"
        self._cursor += 1
        clamped = self._slew_clamp(raw)
        self._last_out = clamped
        return RTCOutput(clamped.vx_mm_s, clamped.wz_mrad_s, src, False, 0.0 if src == "RTC_FROZEN_PREFIX" else 1.0)

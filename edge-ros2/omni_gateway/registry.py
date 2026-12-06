"""SOA 服务与物理能力注册中心（Domain B / RT-Gateway）。

基于 M 核上报的 `capability_mask` 与 A 核业务服务心跳执行能力门禁，
为上层脚本引擎与 Incarnation 自适应受肉提供一致的能力清单。
"""

from __future__ import annotations

import threading
from dataclasses import dataclass
from typing import Any

from omni_gateway.proto import Capability


@dataclass(frozen=True)
class ServiceHealth:
    """单个 A 核服务或感知节点的实时健康快照。"""

    name: str
    healthy: bool
    updated_at_ms: int
    ttl_ms: int


@dataclass(frozen=True)
class BehaviorSpec:
    """行为技能加载声明：绑定所需 M 核硬件位掩码与 A 核依赖服务。"""

    name: str
    required_caps: int = 0
    required_services: tuple[str, ...] = ()


class ServiceRegistry:
    """线程安全的 SOA 能力与服务注册表（锁内零磁盘/网络 I/O）。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._capability_mask: int = 0
        self._cap_updated_at_ms: int | None = None
        self._manifest_version: int = 0
        self._services: dict[str, ServiceHealth] = {}
        self._behaviors: dict[str, BehaviorSpec] = {}

    def on_capability_report(self, capability_mask: int, now_ms: int) -> None:
        """更新 M 核物理能力位图；支持开机握手及 M7 复位重连后动态刷新。"""
        if isinstance(capability_mask, bool) or capability_mask < 0:
            raise ValueError(f"Invalid capability_mask: {capability_mask!r}")
        if isinstance(now_ms, bool) or now_ms < 0:
            raise ValueError(f"Invalid timestamp now_ms: {now_ms!r}")

        with self._lock:
            self._capability_mask = int(capability_mask)
            self._cap_updated_at_ms = now_ms
            self._manifest_version += 1

    def update_service_health(
        self,
        name: str,
        healthy: bool,
        now_ms: int,
        ttl_ms: int = 1000,
    ) -> None:
        """更新 A 核业务服务（如 ai_perception）健康状态及有效期。"""
        if not name or not name.strip():
            raise ValueError("Service name must not be empty")
        if isinstance(ttl_ms, bool) or ttl_ms <= 0:
            raise ValueError(f"ttl_ms must be positive, got {ttl_ms!r}")
        if isinstance(now_ms, bool) or now_ms < 0:
            raise ValueError(f"Invalid timestamp now_ms: {now_ms!r}")

        with self._lock:
            self._services[name] = ServiceHealth(
                name=name,
                healthy=bool(healthy),
                updated_at_ms=now_ms,
                ttl_ms=ttl_ms,
            )

    def _is_service_healthy_locked(self, name: str, now_ms: int) -> bool:
        """前置条件：调用方必须已持有 self._lock。"""
        svc = self._services.get(name)
        if svc is None or not svc.healthy:
            return False
        # 时钟回拨视同健康状态不可信，防止陈旧心跳长期冒充存活
        if now_ms < svc.updated_at_ms:
            return False
        return (now_ms - svc.updated_at_ms) <= svc.ttl_ms

    def is_service_healthy(self, name: str, now_ms: int) -> bool:
        """判断指定 A 核服务当前是否存活且未过期。"""
        with self._lock:
            return self._is_service_healthy_locked(name, now_ms)

    def _missing_caps_locked(self, required_caps: int) -> list[str]:
        """前置条件：调用方必须已持有 self._lock。"""
        missing_bits = required_caps & ~self._capability_mask
        if missing_bits == 0:
            return []
        names = [cap.name for cap in Capability if missing_bits & int(cap)]
        known_mask = 0
        for cap in Capability:
            known_mask |= int(cap)
        unknown_bits = missing_bits & ~known_mask
        if unknown_bits:
            names.append(f"0x{unknown_bits:x}")
        return names

    def register_behavior(self, spec: BehaviorSpec) -> tuple[bool, str]:
        """按当前已确认硬件能力执行静态加载门禁；缺失物理硬件时拒绝装载。"""
        if not spec.name or not spec.name.strip():
            return False, "INVALID_BEHAVIOR_NAME"
        if isinstance(spec.required_caps, bool) or spec.required_caps < 0:
            return False, "INVALID_REQUIRED_CAPS"

        with self._lock:
            missing = self._missing_caps_locked(spec.required_caps)
            if missing:
                return False, f"MISSING_CAPABILITY:{','.join(missing)}"
            self._behaviors[spec.name] = spec
            self._manifest_version += 1
            return True, "OK"

    def is_behavior_available(self, name: str, now_ms: int) -> tuple[bool, str]:
        """运行时复核已加载行为的硬件能力与依赖服务，服务 OOM/掉线时自动报 DEGRADED。"""
        with self._lock:
            spec = self._behaviors.get(name)
            if spec is None:
                return False, "NOT_REGISTERED"

            missing_caps = self._missing_caps_locked(spec.required_caps)
            if missing_caps:
                return False, f"DEGRADED_CAPABILITY:{','.join(missing_caps)}"

            unhealthy = [
                svc for svc in spec.required_services if not self._is_service_healthy_locked(svc, now_ms)
            ]
            if unhealthy:
                return False, f"DEGRADED_SERVICE:{','.join(unhealthy)}"

            return True, "OK"

    def get_capability_manifest(self, now_ms: int) -> dict[str, Any]:
        """导出供编排器、Incarnation 适配器与运维面读取的当前能力清单快照。"""
        with self._lock:
            caps = [cap.name for cap in Capability if self._capability_mask & int(cap)]
            services_snap = {
                name: {
                    "healthy": self._is_service_healthy_locked(name, now_ms),
                    "reported_healthy": svc.healthy,
                    "updated_at_ms": svc.updated_at_ms,
                    "ttl_ms": svc.ttl_ms,
                }
                for name, svc in self._services.items()
            }
            active_behaviors: list[str] = []
            degraded_behaviors: dict[str, str] = {}
            for bname, spec in self._behaviors.items():
                missing_caps = self._missing_caps_locked(spec.required_caps)
                if missing_caps:
                    degraded_behaviors[bname] = f"DEGRADED_CAPABILITY:{','.join(missing_caps)}"
                    continue
                unhealthy = [
                    s for s in spec.required_services if not self._is_service_healthy_locked(s, now_ms)
                ]
                if unhealthy:
                    degraded_behaviors[bname] = f"DEGRADED_SERVICE:{','.join(unhealthy)}"
                    continue
                active_behaviors.append(bname)

            return {
                "manifest_version": self._manifest_version,
                "capability_mask": self._capability_mask,
                "capabilities": caps,
                "cap_updated_at_ms": self._cap_updated_at_ms,
                "services": services_snap,
                "active_behaviors": active_behaviors,
                "degraded_behaviors": degraded_behaviors,
            }

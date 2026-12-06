"""A-core 边缘端 CAN-FD 编解码与 RT-Gateway 核心网关包（`omni_gateway`）。"""

from omni_gateway.arbiter import ArbiterError, ArbiterResult, Lease, MotionArbiter, ResolvedMotion
from omni_gateway.gateway_core import GatewayTickOutput, RTGatewayCore
from omni_gateway.registry import BehaviorSpec, ServiceHealth, ServiceRegistry
from omni_gateway.safety_shield import (
    LocalSafetyShield,
    ObstacleObservation,
    ShieldConfig,
    ShieldDecision,
)

__all__ = [
    "ArbiterError",
    "ArbiterResult",
    "BehaviorSpec",
    "GatewayTickOutput",
    "Lease",
    "LocalSafetyShield",
    "MotionArbiter",
    "ObstacleObservation",
    "RTGatewayCore",
    "ResolvedMotion",
    "ServiceHealth",
    "ServiceRegistry",
    "ShieldConfig",
    "ShieldDecision",
]

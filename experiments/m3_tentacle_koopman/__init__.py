"""M3 软体绳驱触手在线动力学建模、视-本体接触融合与三路消融实验包（纯 Python 3.12 标准库）。"""

from .koopman_mpc import (
    AnalyticPCCController,
    LocalBroydenController,
    RecursiveKoopmanMPC,
    RolloutCheck,
)
from .tentacle_plant import (
    NonlinearTentaclePlant,
    PlantTelemetry,
    TentacleParams,
    analytic_pcc_ik,
)
from .visuo_proprio_ukf import FusedTipState, VisuoProprioFusion

__all__ = [
    "AnalyticPCCController",
    "FusedTipState",
    "LocalBroydenController",
    "NonlinearTentaclePlant",
    "PlantTelemetry",
    "RecursiveKoopmanMPC",
    "RolloutCheck",
    "TentacleParams",
    "VisuoProprioFusion",
    "analytic_pcc_ik",
]

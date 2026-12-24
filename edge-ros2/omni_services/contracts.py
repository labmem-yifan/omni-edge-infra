"""System 1 进程内高性能模块化 SOA 窄契约（纯 Python 3.12 标准库）。"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Protocol


class BabbleStage(str, Enum):
    BASELINE = "BASELINE"
    ORTHOGONAL_BABBLE = "ORTHOGONAL_BABBLE"
    VALIDATE = "VALIDATE"
    CLOSED_LOOP = "CLOSED_LOOP"
    UNDERDETERMINED = "UNDERDETERMINED"


class ContactPolicy(str, Enum):
    AVOID = "AVOID"
    WRAP_GRASP = "WRAP_GRASP"


class GraspState(str, Enum):
    OPEN = "OPEN"
    COILING = "COILING"
    GRASP_LOCKED = "GRASP_LOCKED"
    SLIP_RECOVERING = "SLIP_RECOVERING"


@dataclass(frozen=True)
class BodyTelemetry:
    seq_id: int
    m_ts_ms: int
    embodiment_id: int
    dof_count: int
    fsm_state: int
    event_flags: int
    fault_bits: int
    max_load_pm: int
    bus_mv: int
    total_curr_ma: int
    max_temp_dc: int
    sensor_mask: int
    pos_vec: tuple[int, ...]
    imu_accel_mg: tuple[int, int, int] = (0, 0, 0)
    imu_gyro_ddeg_s: tuple[int, int, int] = (0, 0, 0)  # 0.1 dps/LSB

    @property
    def contact_detected(self) -> bool:
        return bool(self.event_flags & 0x01)

    @property
    def imu_valid(self) -> bool:
        return bool(self.sensor_mask & (1 << 4))


@dataclass(frozen=True)
class TactileFrame:
    ts_ms: int
    cells_raw: tuple[int, ...]  # 长度 32（4x8 行主序，0..4095）
    cells_net: tuple[int, ...]  # 去皮扣底噪后的净压力
    total_force: int
    max_cell: int
    centroid_rc: tuple[float, float] | None
    contact_detected: bool


@dataclass(frozen=True)
class TipObservation:
    ts_ms: int
    u_px: float
    v_px: float
    xyz_m: tuple[float, float, float]
    confidence: float


@dataclass(frozen=True)
class ActionChunkCmd:
    chunk_id: int
    issued_ms: int
    dt_ms: int
    dof_count: int
    req_state: int
    steps: tuple[tuple[int, ...], ...]


@dataclass(frozen=True)
class BabbleDiagnostics:
    stage: BabbleStage
    valid_samples: int
    deadzone_skipped: int
    noise_sigma_m: float
    val_rmse_m: float | None
    reason: str
    grasp_state: GraspState = GraspState.OPEN
    slip_detected: bool = False


@dataclass(frozen=True)
class System1Snapshot:
    ts_ms: int
    body: BodyTelemetry | None
    tip: TipObservation | None
    tactile: TactileFrame | None
    diagnostics: BabbleDiagnostics
    goal_xyz_m: tuple[float, float, float] | None


class GatewayClientProto(Protocol):
    def send_chunk(self, chunk: ActionChunkCmd) -> None: ...
    def poll_telemetry(self) -> BodyTelemetry | None: ...


class TactileSourceProto(Protocol):
    def poll_frame(self, now_ms: int) -> TactileFrame | None: ...


class TipTrackerProto(Protocol):
    def detect(self, ts_ms: int) -> TipObservation | None: ...

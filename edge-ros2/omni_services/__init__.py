"""System 1 进程内高性能模块化 SOA 契约与服务（纯 Python 3.12 标准库，零第三方依赖）。"""

from .contracts import (
    ActionChunkCmd,
    BabbleDiagnostics,
    BabbleStage,
    BodyTelemetry,
    GatewayClientProto,
    System1Snapshot,
    TactileFrame,
    TactileSourceProto,
    TipObservation,
    TipTrackerProto,
)
from .gateway_udp_client import (
    InMemoryGatewayClient,
    UdpGatewayClient,
    pack_udp_chunk,
    unpack_udp_chunk,
    pack_udp_telemetry,
    unpack_udp_telemetry,
)
from .self_babbling_brain import BabbleConfig, SelfBabblingBrain
from .stereo_tip_tracker import (
    CameraIntrinsics,
    GS130W_DEFAULT_INTRINSICS,
    StereoTipTracker,
    backproject_pixel_to_3d,
)
from .tactile_sen0705 import (
    MockModbusTactileBus,
    Sen0705Config,
    Sen0705Processor,
    modbus_crc16,
    probe_modbus_register,
)

__all__ = [
    "ActionChunkCmd",
    "BabbleConfig",
    "BabbleDiagnostics",
    "BabbleStage",
    "BodyTelemetry",
    "CameraIntrinsics",
    "GS130W_DEFAULT_INTRINSICS",
    "GatewayClientProto",
    "InMemoryGatewayClient",
    "MockModbusTactileBus",
    "SelfBabblingBrain",
    "Sen0705Config",
    "Sen0705Processor",
    "StereoTipTracker",
    "System1Snapshot",
    "TactileFrame",
    "TactileSourceProto",
    "TipObservation",
    "TipTrackerProto",
    "UdpGatewayClient",
    "backproject_pixel_to_3d",
    "modbus_crc16",
    "pack_udp_chunk",
    "pack_udp_telemetry",
    "probe_modbus_register",
    "unpack_udp_chunk",
    "unpack_udp_telemetry",
]

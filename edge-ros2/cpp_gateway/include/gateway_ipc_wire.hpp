// RT-Gateway (Core 6 C++17/20) ↔ System 1 Brain (Python) 零 JSON 固定尺寸二进制 UDP 线缆契约。
//
// 为什么不用 HTTP/JSON：
//   RDK X5 双 BPU 已占 ~65%，实时边界仅 1 条跨进程 IPC；固定尺寸二进制 UDP 零分配、零解析开销，
//   并与 omni_proto_v2.hpp 复用同一套 CRC-16/CCITT-FALSE 校验。
#ifndef OMNI_GATEWAY_IPC_WIRE_HPP_
#define OMNI_GATEWAY_IPC_WIRE_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "omni_proto_v2.hpp"

namespace omni::gateway::ipc {

inline constexpr std::uint32_t kChunkMagic = 0x4F4D434BU; // "OMCK"
inline constexpr std::uint32_t kTlmMagic = 0x4F4D544CU;   // "OMTL"
inline constexpr std::uint32_t kMgmtMagic = 0x4F4D4D47U;  // "OMMG"
inline constexpr std::uint8_t kWireVersion = 1U;
inline constexpr std::size_t kMaxUdpDof = 6U;
inline constexpr std::size_t kMaxUdpHorizon = 16U;

inline constexpr std::uint8_t kMgmtClearFault = 1U;
inline constexpr std::uint8_t kMgmtRehandshake = 2U;

struct __attribute__((packed)) UdpMgmtPacket {
    std::uint32_t magic;
    std::uint8_t version;
    std::uint8_t cmd_type;
    std::uint16_t seq_id;
    std::uint16_t arg_u16;
    std::uint16_t crc16;
};
static_assert(sizeof(UdpMgmtPacket) == 12U, "UdpMgmtPacket wire size mismatch");

struct __attribute__((packed)) UdpChunkPacket {
    std::uint32_t magic;
    std::uint8_t version;
    std::uint8_t dof_count;
    std::uint8_t horizon;
    std::uint8_t req_state;
    std::uint16_t chunk_id;
    std::uint16_t dt_ms;
    std::uint32_t issued_ms;
    std::int16_t steps[kMaxUdpHorizon][kMaxUdpDof];
    std::uint16_t crc16;
};
static_assert(sizeof(UdpChunkPacket) == 210U, "UdpChunkPacket wire size mismatch");

struct __attribute__((packed)) UdpTelemetryPacket {
    std::uint32_t magic;
    std::uint8_t version;
    std::uint8_t embodiment_id;
    std::uint8_t dof_count;
    std::uint8_t fsm_state;
    std::uint8_t event_flags;
    std::uint8_t reserved;
    std::uint16_t seq_id;
    std::uint32_t m_ts_ms;
    std::uint16_t fault_bits;
    std::uint16_t max_load_pm;
    std::uint16_t bus_mv;
    std::uint16_t total_curr_ma;
    std::int16_t max_temp_dc;
    std::uint16_t sensor_mask;
    std::int16_t pos_vec[kMaxUdpDof];
    std::int16_t imu_accel_mg[3];
    std::int16_t imu_gyro_mdps[3];
    std::uint16_t crc16;
};
static_assert(sizeof(UdpTelemetryPacket) == 54U, "UdpTelemetryPacket wire size mismatch");

inline void seal_chunk(UdpChunkPacket& pkt) noexcept {
    pkt.magic = kChunkMagic;
    pkt.version = kWireVersion;
    pkt.crc16 = omni::proto::crc16_ccitt(
        reinterpret_cast<const std::uint8_t*>(&pkt), sizeof(UdpChunkPacket) - sizeof(std::uint16_t));
}

inline bool verify_chunk(const std::uint8_t* data, std::size_t len, UdpChunkPacket& out) noexcept {
    if (data == nullptr || len != sizeof(UdpChunkPacket)) {
        return false;
    }
    std::memcpy(&out, data, sizeof(UdpChunkPacket));
    if (out.magic != kChunkMagic || out.version != kWireVersion) {
        return false;
    }
    if (out.dof_count == 0U || out.dof_count > kMaxUdpDof) {
        return false;
    }
    if (out.horizon == 0U || out.horizon > kMaxUdpHorizon) {
        return false;
    }
    const std::uint16_t expected = omni::proto::crc16_ccitt(
        reinterpret_cast<const std::uint8_t*>(&out), sizeof(UdpChunkPacket) - sizeof(std::uint16_t));
    return out.crc16 == expected;
}

inline void seal_telemetry(UdpTelemetryPacket& pkt) noexcept {
    pkt.magic = kTlmMagic;
    pkt.version = kWireVersion;
    pkt.crc16 = omni::proto::crc16_ccitt(
        reinterpret_cast<const std::uint8_t*>(&pkt), sizeof(UdpTelemetryPacket) - sizeof(std::uint16_t));
}

inline bool verify_telemetry(const std::uint8_t* data, std::size_t len, UdpTelemetryPacket& out) noexcept {
    if (data == nullptr || len != sizeof(UdpTelemetryPacket)) {
        return false;
    }
    std::memcpy(&out, data, sizeof(UdpTelemetryPacket));
    if (out.magic != kTlmMagic || out.version != kWireVersion) {
        return false;
    }
    const std::uint16_t expected = omni::proto::crc16_ccitt(
        reinterpret_cast<const std::uint8_t*>(&out), sizeof(UdpTelemetryPacket) - sizeof(std::uint16_t));
    return out.crc16 == expected;
}

inline void seal_mgmt(UdpMgmtPacket& pkt) noexcept {
    pkt.magic = kMgmtMagic;
    pkt.version = kWireVersion;
    pkt.crc16 = omni::proto::crc16_ccitt(
        reinterpret_cast<const std::uint8_t*>(&pkt), sizeof(UdpMgmtPacket) - sizeof(std::uint16_t));
}

inline bool verify_mgmt(const std::uint8_t* data, std::size_t len, UdpMgmtPacket& out) noexcept {
    if (data == nullptr || len != sizeof(UdpMgmtPacket)) {
        return false;
    }
    std::memcpy(&out, data, sizeof(UdpMgmtPacket));
    if (out.magic != kMgmtMagic || out.version != kWireVersion) {
        return false;
    }
    const std::uint16_t expected = omni::proto::crc16_ccitt(
        reinterpret_cast<const std::uint8_t*>(&out), sizeof(UdpMgmtPacket) - sizeof(std::uint16_t));
    return out.crc16 == expected;
}

} // namespace omni::gateway::ipc

#endif // OMNI_GATEWAY_IPC_WIRE_HPP_

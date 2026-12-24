// C++17/20 RT-Gateway 常驻守护进程（ARM64 严格内存序 Seqlock + 0x301/0x302 握手 + 0x211/0x212 CRC 合并）。
//
// 跨平台构建：
//   - Windows MinGW g++ -std=c++17 -mno-ms-bitfields: 支持 --selftest 与 --verify-udp-hex 线缆等价验证；
//   - Linux RDK X5 g++ -std=c++20 -pthread: 完整 SCHED_FIFO / mlockall / SocketCAN can0/vcan0 运行态。
#include <array>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "gateway_ipc_wire.hpp"
#include "omni_proto_v2.hpp"
#include "rtc_ndof_scheduler.hpp"
#include "seqlock_slot.hpp"

#ifdef __linux__
#include <arpa/inet.h>
#include <csignal>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <thread>
#include <time.h>
#include <unistd.h>
#endif

using omni::gateway::ActionChunkNdof;
using omni::gateway::RtcConfig;
using omni::gateway::RtcNdofScheduler;
using omni::gateway::SeqlockSlot;
using omni::gateway::ipc::UdpChunkPacket;
using omni::gateway::ipc::UdpMgmtPacket;
using omni::gateway::ipc::UdpTelemetryPacket;

namespace {

struct ManifestLimits {
    bool accepted = false;
    std::uint8_t embodiment_id = 0U;
    std::uint8_t dof_count = 0U;
    std::uint8_t ctrl_space = 0U;
    std::int16_t cmd_min = 0;
    std::int16_t cmd_max = 0;
    std::uint16_t max_load_pm = 0U;
    std::int16_t max_temp_dc = 0;
    std::uint16_t reject_veto_bits = 0U;
};

int hex_nibble(char c) noexcept {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool decode_hex_bytes(const char* hex, std::uint8_t* out, std::size_t expected_len) noexcept {
    if (hex == nullptr || std::strlen(hex) != expected_len * 2U) {
        return false;
    }
    for (std::size_t i = 0; i < expected_len; ++i) {
        const int hi = hex_nibble(hex[i * 2U]);
        const int lo = hex_nibble(hex[i * 2U + 1U]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return true;
}

void print_hex_bytes(const void* data, std::size_t len) noexcept {
    const auto* p = static_cast<const std::uint8_t*>(data);
    for (std::size_t i = 0; i < len; ++i) {
        std::printf("%02x", p[i]);
    }
}

ActionChunkNdof chunk_from_udp(const UdpChunkPacket& pkt) noexcept {
    ActionChunkNdof chunk{};
    chunk.chunk_id = pkt.chunk_id;
    chunk.issued_ms = pkt.issued_ms;
    chunk.horizon = pkt.horizon;
    chunk.dt_ms = pkt.dt_ms;
    for (std::size_t t = 0; t < pkt.horizon && t < omni::gateway::MAX_HORIZON; ++t) {
        for (std::size_t d = 0; d < pkt.dof_count && d < omni::gateway::ipc::kMaxUdpDof; ++d) {
            chunk.steps[t][d] = pkt.steps[t][d];
        }
    }
    return chunk;
}

omni::proto::SysMgmtReq make_handshake_req(std::uint16_t seq_id, std::uint8_t emb_id, std::uint8_t dof) noexcept {
    omni::proto::SysMgmtReq req{};
    req.msg_type = static_cast<std::uint8_t>(omni::proto::MgmtMsgType::MANIFEST_HANDSHAKE_REQ);
    req.payload_len = 9U;
    req.seq_id = seq_id;
    req.arg_u32 = omni::proto::PROTO_WIRE_HASH;
    /* 对齐 Python frame_sync.py _REQ_FMT = "<BBBBIB" (9B) */
    req.payload[0] = omni::proto::PROTO_MAJOR;
    req.payload[1] = omni::proto::PROTO_MINOR;
    req.payload[2] = omni::proto::PROTO_MIN_COMPAT_MINOR;
    req.payload[3] = emb_id;
    std::memcpy(&req.payload[4], &omni::proto::PROTO_WIRE_HASH, 4U);
    req.payload[8] = dof;
    return req;
}

bool unpack_handshake_rsp(const std::uint8_t* data, std::size_t len, ManifestLimits& out) noexcept {
    const auto rsp_opt = omni::proto::SysMgmtRsp::unpack(data, len);
    if (!rsp_opt.has_value()) {
        return false;
    }
    const auto& rsp = *rsp_opt;
    if (rsp.msg_type != static_cast<std::uint8_t>(omni::proto::MgmtMsgType::MANIFEST_HANDSHAKE_RSP)) {
        return false;
    }
    /* 对齐 Python frame_sync.py _RSP_FMT = "<BBBBIBBhhHhBH" (21B) */
    std::uint32_t peer_hash = 0U;
    std::memcpy(&peer_hash, &rsp.payload[4], 4U);
    if (!omni::proto::is_version_compatible(rsp.payload[0], rsp.payload[1], rsp.payload[2], peer_hash)) {
        return false;
    }
    out = ManifestLimits{};
    out.embodiment_id = rsp.payload[3];
    out.dof_count = rsp.payload[8];
    out.ctrl_space = rsp.payload[9];
    std::memcpy(&out.cmd_min, &rsp.payload[10], 2U);
    std::memcpy(&out.cmd_max, &rsp.payload[12], 2U);
    std::memcpy(&out.max_load_pm, &rsp.payload[14], 2U);
    std::memcpy(&out.max_temp_dc, &rsp.payload[16], 2U);
    out.accepted = (rsp.status == 0U && rsp.payload[18] == 1U);
    std::memcpy(&out.reject_veto_bits, &rsp.payload[19], 2U);
    return true;
}

bool merge_can_rx_into_tlm(
    std::uint32_t can_id,
    const std::uint8_t* data,
    std::size_t len,
    UdpTelemetryPacket& tlm) noexcept {
    if (can_id == omni::proto::TlmActuatorFast::CAN_ID) {
        const auto act = omni::proto::TlmActuatorFast::unpack(data, len);
        if (!act.has_value()) {
            return false;
        }
        tlm.seq_id = act->seq_id;
        tlm.m_ts_ms = act->m_ts_ms;
        tlm.embodiment_id = act->embodiment_id;
        tlm.dof_count = act->dof_count;
        tlm.fsm_state = act->fsm_state;
        tlm.event_flags = act->event_flags;
        tlm.fault_bits = act->fault_bits;
        tlm.max_load_pm = act->max_load_pm;
        const std::size_t copy_n = (act->dof_count < omni::gateway::ipc::kMaxUdpDof)
            ? static_cast<std::size_t>(act->dof_count)
            : omni::gateway::ipc::kMaxUdpDof;
        for (std::size_t i = 0; i < copy_n; ++i) {
            tlm.pos_vec[i] = act->pos_vec[i];
        }
        return true;
    }
    if (can_id == omni::proto::TlmSensorSync::CAN_ID) {
        const auto sen = omni::proto::TlmSensorSync::unpack(data, len);
        if (!sen.has_value()) {
            return false;
        }
        tlm.bus_mv = sen->bus_mv;
        tlm.total_curr_ma = sen->total_curr_ma;
        tlm.max_temp_dc = sen->max_temp_dc;
        tlm.sensor_mask = sen->sensor_mask;
        for (std::size_t i = 0; i < 3U; ++i) {
            tlm.imu_accel_mg[i] = sen->imu_accel_mg[i];
            tlm.imu_gyro_mdps[i] = sen->imu_gyro_mdps[i];
        }
        return true;
    }
    return false;
}

int run_selftest() {
    // 1. P0-6: 原子 SeqlockSlot 读写一致性
    SeqlockSlot<UdpChunkPacket> slot;
    UdpChunkPacket read_back{};
    if (slot.try_read(read_back)) return 1;
    UdpChunkPacket pkt{};
    pkt.dof_count = 3U;
    pkt.horizon = 2U;
    pkt.req_state = 2U;
    pkt.chunk_id = 42U;
    pkt.dt_ms = 100U;
    pkt.issued_ms = 0xFFFFFFF0U;
    pkt.steps[0][0] = 2050;
    pkt.steps[1][0] = 2150;
    omni::gateway::ipc::seal_chunk(pkt);
    slot.write(pkt);
    std::uint64_t ver = 0U;
    if (!slot.try_read(read_back, &ver) || ver != 2U || read_back.chunk_id != 42U) return 2;

    // 2. uint32_t 时间戳回绕安全
    RtcNdofScheduler sched(RtcConfig::default_tentacle_3dof(true));
    if (!sched.submit_chunk(chunk_from_udp(read_back), 0xFFFFFFF0U)) return 3;
    const auto out_wrap = sched.step(0x00000030U);
    if (out_wrap.stale || out_wrap.cmd_vec[0] <= 2050 || out_wrap.cmd_vec[0] >= 2150) return 4;

    // 3. P0-5 回归：即便 prefix_horizon_d=1，10Hz 连续新块也必须滚动前进，严禁 800ms 冻结饥饿
    RtcConfig cfg_p05 = RtcConfig::default_tentacle_3dof(true);
    cfg_p05.prefix_horizon_d = 1U;
    RtcNdofScheduler sched_p05(cfg_p05);
    std::int16_t max_seen = 2048;
    for (std::uint32_t k = 0U; k < 6U; ++k) {
        ActionChunkNdof c{};
        c.chunk_id = static_cast<std::uint16_t>(k + 1U);
        c.issued_ms = k * 100U;
        c.horizon = 2U;
        c.dt_ms = 100U;
        const std::int16_t target = static_cast<std::int16_t>(2048 + static_cast<int>(k) * 35);
        c.steps[0][0] = target;
        c.steps[1][0] = target;
        sched_p05.submit_chunk(c, k * 100U);
        const auto s = sched_p05.step(k * 100U + 50U);
        if (s.cmd_vec[0] > max_seen) max_seen = s.cmd_vec[0];
    }
    if (max_seen < 2140) {
        std::fprintf(stderr, "P0-5 RTC freeze starvation detected: max_seen=%d\n", max_seen);
        return 5;
    }

    // 4. P0-4 回归：0x301 打包 / 0x302 验签解包 / 0x211+0x212 CRC 合并与坏包拒绝
    auto hs_req = make_handshake_req(9U, 2U, 3U);
    auto hs_wire = hs_req.pack();
    if (hs_wire.size() != 58U) return 6;

    omni::proto::SysMgmtRsp fake_rsp{};
    fake_rsp.msg_type = static_cast<std::uint8_t>(omni::proto::MgmtMsgType::MANIFEST_HANDSHAKE_RSP);
    fake_rsp.status = 0U;
    fake_rsp.payload[0] = omni::proto::PROTO_MAJOR;
    fake_rsp.payload[1] = omni::proto::PROTO_MINOR;
    fake_rsp.payload[2] = omni::proto::PROTO_MIN_COMPAT_MINOR;
    fake_rsp.payload[3] = 2U;
    std::memcpy(&fake_rsp.payload[4], &omni::proto::PROTO_WIRE_HASH, 4U);
    fake_rsp.payload[8] = 3U;
    fake_rsp.payload[9] = 2U;
    const std::int16_t lo = 1400, hi = 1900;
    std::memcpy(&fake_rsp.payload[10], &lo, 2U);
    std::memcpy(&fake_rsp.payload[12], &hi, 2U);
    fake_rsp.payload[18] = 1U;
    auto rsp_wire = fake_rsp.pack();
    ManifestLimits lim{};
    if (!unpack_handshake_rsp(rsp_wire.data(), rsp_wire.size(), lim) || !lim.accepted || lim.cmd_min != 1400) return 7;

    UdpTelemetryPacket tlm{};
    omni::proto::TlmActuatorFast act{};
    act.seq_id = 12U; act.dof_count = 3U; act.pos_vec[0] = 1650; act.max_load_pm = 220U;
    auto act_wire = act.pack();
    if (!merge_can_rx_into_tlm(omni::proto::TlmActuatorFast::CAN_ID, act_wire.data(), act_wire.size(), tlm)) return 8;
    act_wire[act_wire.size() - 1U] ^= 0xFFU;
    if (merge_can_rx_into_tlm(omni::proto::TlmActuatorFast::CAN_ID, act_wire.data(), act_wire.size(), tlm)) return 9;

    omni::proto::TlmSensorSync sen{};
    sen.seq_id = 12U; sen.bus_mv = 12100U; sen.max_temp_dc = 330; sen.sensor_mask = 0x0017U;
    auto sen_wire = sen.pack();
    if (!merge_can_rx_into_tlm(omni::proto::TlmSensorSync::CAN_ID, sen_wire.data(), sen_wire.size(), tlm)) return 10;
    if (tlm.bus_mv != 12100U || tlm.sensor_mask != 0x0017U || tlm.pos_vec[0] != 1650) return 11;

    // 5. UdpMgmtPacket 编解码与坏 CRC 拦截
    UdpMgmtPacket mgmt{};
    mgmt.cmd_type = omni::gateway::ipc::kMgmtClearFault;
    mgmt.seq_id = 3U;
    omni::gateway::ipc::seal_mgmt(mgmt);
    std::uint8_t mgmt_raw[sizeof(mgmt)];
    std::memcpy(mgmt_raw, &mgmt, sizeof(mgmt_raw));
    UdpMgmtPacket mgmt_out{};
    if (!omni::gateway::ipc::verify_mgmt(mgmt_raw, sizeof(mgmt_raw), mgmt_out)) return 12;
    mgmt_raw[sizeof(mgmt_raw) - 1U] ^= 0xAAU;
    if (omni::gateway::ipc::verify_mgmt(mgmt_raw, sizeof(mgmt_raw), mgmt_out)) return 13;

    std::puts("RT_GATEWAY_DAEMON_SELFTEST_OK");
    return 0;
}

int run_verify_udp_hex(const char* hex) {
    std::uint8_t raw[sizeof(UdpChunkPacket)];
    if (!decode_hex_bytes(hex, raw, sizeof(raw))) {
        std::fprintf(stderr, "INVALID_HEX_LEN\n");
        return 2;
    }
    UdpChunkPacket pkt{};
    if (!omni::gateway::ipc::verify_chunk(raw, sizeof(raw), pkt)) {
        std::fprintf(stderr, "CHUNK_VERIFY_FAIL\n");
        return 3;
    }
    RtcNdofScheduler sched(RtcConfig::default_tentacle_3dof(true));
    sched.submit_chunk(chunk_from_udp(pkt), pkt.issued_ms);
    const auto step_out = sched.step(pkt.issued_ms);

    UdpTelemetryPacket tlm{};
    tlm.embodiment_id = 2U;
    tlm.dof_count = 3U;
    tlm.fsm_state = pkt.req_state;
    tlm.event_flags = 0x08U;
    tlm.seq_id = pkt.chunk_id;
    tlm.m_ts_ms = pkt.issued_ms;
    tlm.bus_mv = 12000U;
    tlm.total_curr_ma = 360U;
    tlm.max_temp_dc = 315;
    tlm.sensor_mask = 0x0017U;
    for (std::size_t i = 0; i < 3U; ++i) {
        tlm.pos_vec[i] = step_out.cmd_vec[i];
    }
    tlm.imu_accel_mg[2] = 1000;
    omni::gateway::ipc::seal_telemetry(tlm);

    std::printf("CMD %d %d %d\n", step_out.cmd_vec[0], step_out.cmd_vec[1], step_out.cmd_vec[2]);
    std::printf("TLM ");
    print_hex_bytes(&tlm, sizeof(tlm));
    std::printf("\n");
    return 0;
}

#ifdef __linux__
std::atomic<bool> g_stop{false};

void on_signal(int) noexcept {
    g_stop.store(true, std::memory_order_relaxed);
}

std::uint32_t monotonic_ms() noexcept {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint32_t>(ts.tv_sec * 1000ULL + ts.tv_nsec / 1000000ULL);
}

void send_can_fd(int can_fd, std::uint32_t id, const std::uint8_t* data, std::uint8_t len) noexcept {
    canfd_frame tx{};
    tx.can_id = id;
    tx.len = len;
    tx.flags = CANFD_BRS;
    std::memcpy(tx.data, data, len);
    (void)write(can_fd, &tx, sizeof(tx));
}

int run_linux_daemon(int argc, char** argv) {
    const char* can_if = "can0";
    int rx_port = 19091;
    int tx_port = 19092;
    int rate_hz = 100;
    int rt_cpu = 6;
    int rt_prio = 70;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--can" && i + 1 < argc) can_if = argv[++i];
        else if (arg == "--rx-port" && i + 1 < argc) rx_port = std::atoi(argv[++i]);
        else if (arg == "--tx-port" && i + 1 < argc) tx_port = std::atoi(argv[++i]);
        else if (arg == "--rate-hz" && i + 1 < argc) rate_hz = std::atoi(argv[++i]);
        else if (arg == "--rt-cpu" && i + 1 < argc) rt_cpu = std::atoi(argv[++i]);
        else if (arg == "--rt-prio" && i + 1 < argc) rt_prio = std::atoi(argv[++i]);
    }
    if (rate_hz <= 0) rate_hz = 100;

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    const int rx_fd = socket(AF_INET, SOCK_DGRAM, 0);
    const int tx_fd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bind_addr.sin_port = htons(static_cast<std::uint16_t>(rx_port));
    if (rx_fd < 0 || tx_fd < 0 || bind(rx_fd, reinterpret_cast<sockaddr*>(&bind_addr), sizeof(bind_addr)) != 0) {
        std::fprintf(stderr, "UDP socket setup failed\n");
        return 1;
    }

    sockaddr_in tx_addr{};
    tx_addr.sin_family = AF_INET;
    tx_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    tx_addr.sin_port = htons(static_cast<std::uint16_t>(tx_port));

    const int can_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_fd < 0) return 2;
    const int enable_fd = 1;
    setsockopt(can_fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd));
    can_filter filters[3]{
        {omni::proto::TlmActuatorFast::CAN_ID, CAN_SFF_MASK},
        {omni::proto::TlmSensorSync::CAN_ID, CAN_SFF_MASK},
        {omni::proto::SysMgmtRsp::CAN_ID, CAN_SFF_MASK},
    };
    setsockopt(can_fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters));

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_if, IFNAMSIZ - 1);
    sockaddr_can can_addr{};
    can_addr.can_family = AF_CAN;
    if (ioctl(can_fd, SIOCGIFINDEX, &ifr) != 0) return 3;
    can_addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(can_fd, reinterpret_cast<sockaddr*>(&can_addr), sizeof(can_addr)) != 0) return 4;
    fcntl(can_fd, F_SETFL, fcntl(can_fd, F_GETFL, 0) | O_NONBLOCK);

    SeqlockSlot<UdpChunkPacket> chunk_slot;
    std::atomic<std::uint32_t> mgmt_clear_seq{0U};
    std::atomic<std::uint32_t> mgmt_hs_seq{0U};
    const int helper_cpu = (rt_cpu == 6) ? 7 : 0;

    std::thread rx_thread([&]() {
        cpu_set_t helper_cpus;
        CPU_ZERO(&helper_cpus);
        CPU_SET(helper_cpu, &helper_cpus);
        (void)pthread_setaffinity_np(pthread_self(), sizeof(helper_cpus), &helper_cpus);

        std::uint8_t buf[256];
        timeval tv{0, 100000};
        setsockopt(rx_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        while (!g_stop.load(std::memory_order_relaxed)) {
            const ssize_t n = recv(rx_fd, buf, sizeof(buf), 0);
            if (n == static_cast<ssize_t>(sizeof(UdpChunkPacket))) {
                UdpChunkPacket pkt{};
                if (omni::gateway::ipc::verify_chunk(buf, static_cast<std::size_t>(n), pkt)) {
                    chunk_slot.write(pkt);
                }
            } else if (n == static_cast<ssize_t>(sizeof(UdpMgmtPacket))) {
                UdpMgmtPacket mgmt{};
                if (omni::gateway::ipc::verify_mgmt(buf, static_cast<std::size_t>(n), mgmt)) {
                    if (mgmt.cmd_type == omni::gateway::ipc::kMgmtClearFault) {
                        mgmt_clear_seq.fetch_add(1U, std::memory_order_release);
                    } else if (mgmt.cmd_type == omni::gateway::ipc::kMgmtRehandshake) {
                        mgmt_hs_seq.fetch_add(1U, std::memory_order_release);
                    }
                }
            }
        }
    });

    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        std::fprintf(stderr, "WARN: mlockall failed (errno=%d)\n", errno);
    }
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(rt_cpu, &cpus);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpus), &cpus) != 0) {
        std::fprintf(stderr, "WARN: pthread_setaffinity_np(%d) failed\n", rt_cpu);
    }
    sched_param sp{};
    sp.sched_priority = rt_prio;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        std::fprintf(stderr, "WARN: SCHED_FIFO(%d) failed (need CAP_SYS_NICE)\n", rt_prio);
    }

    RtcNdofScheduler sched(RtcConfig::default_tentacle_3dof(true));
    UdpTelemetryPacket persistent_tlm{};
    std::uint64_t last_ver = 0U;
    std::uint32_t last_clear_seq = 0U;
    std::uint32_t last_hs_seq = 0U;
    std::uint16_t tx_seq = 0U;
    std::uint16_t mgmt_tx_seq = 0U;
    std::uint8_t req_state = 1U;
    bool handshake_ok = false;
    bool limits_synced = false;
    std::uint32_t last_hs_tx_ms = 0U;

    const long period_ns = 1000000000L / rate_hz;
    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);

    while (!g_stop.load(std::memory_order_relaxed)) {
        next.tv_nsec += period_ns;
        while (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec += 1;
        }
        const std::uint32_t now_ms = monotonic_ms();

        const std::uint32_t hs_req_cur = mgmt_hs_seq.load(std::memory_order_acquire);
        if (hs_req_cur != last_hs_seq) {
            last_hs_seq = hs_req_cur;
            handshake_ok = false;
            limits_synced = false;
        }
        if (!handshake_ok && (last_hs_tx_ms == 0U || static_cast<std::int32_t>(now_ms - last_hs_tx_ms) >= 500)) {
            auto req = make_handshake_req(++mgmt_tx_seq, 2U, 3U);
            auto wire = req.pack();
            send_can_fd(can_fd, omni::proto::SysMgmtReq::CAN_ID, wire.data(), static_cast<std::uint8_t>(wire.size()));
            last_hs_tx_ms = now_ms;
        }
        const std::uint32_t clr_cur = mgmt_clear_seq.load(std::memory_order_acquire);
        if (clr_cur != last_clear_seq) {
            last_clear_seq = clr_cur;
            omni::proto::SysMgmtReq clr{};
            clr.msg_type = static_cast<std::uint8_t>(omni::proto::MgmtMsgType::CLEAR_FAULT);
            clr.seq_id = ++mgmt_tx_seq;
            auto wire = clr.pack();
            send_can_fd(can_fd, omni::proto::SysMgmtReq::CAN_ID, wire.data(), static_cast<std::uint8_t>(wire.size()));
        }

        UdpChunkPacket latest{};
        std::uint64_t ver = 0U;
        if (chunk_slot.try_read(latest, &ver) && ver != last_ver) {
            last_ver = ver;
            req_state = latest.req_state;
            sched.submit_chunk(chunk_from_udp(latest), latest.issued_ms);
        }

        const auto rtc_out = sched.step(now_ms);
        omni::proto::CmdActuatorVec cmd{};
        cmd.seq_id = ++tx_seq;
        cmd.a_ts_ms = now_ms;
        cmd.embodiment_id = 2U;
        cmd.ctrl_space = 2U;
        cmd.dof_count = 3U;
        cmd.req_state = (!handshake_ok || rtc_out.stale) ? 1U : req_state;
        cmd.exec_mode = 2U;
        cmd.chunk_id = rtc_out.chunk_id;
        for (std::size_t i = 0; i < 3U; ++i) {
            cmd.cmd_vec[i] = rtc_out.cmd_vec[i];
        }
        const auto wire = cmd.pack();
        send_can_fd(can_fd, omni::proto::CmdActuatorVec::CAN_ID, wire.data(), static_cast<std::uint8_t>(wire.size()));

        canfd_frame rx_frame{};
        bool got_act = false;
        while (true) {
            const ssize_t rn = read(can_fd, &rx_frame, sizeof(rx_frame));
            if (rn <= 0) {
                break;
            }
            if (rn != static_cast<ssize_t>(sizeof(canfd_frame)) && rn != static_cast<ssize_t>(sizeof(can_frame))) {
                continue;
            }
            if (rx_frame.can_id == omni::proto::SysMgmtRsp::CAN_ID) {
                ManifestLimits lim{};
                if (unpack_handshake_rsp(rx_frame.data, rx_frame.len, lim) && lim.accepted) {
                    handshake_ok = true;
                    if (!limits_synced && persistent_tlm.dof_count >= lim.dof_count) {
                        std::array<std::int16_t, omni::gateway::MAX_DOF> neutral{};
                        std::array<std::int16_t, omni::gateway::MAX_DOF> lo{};
                        std::array<std::int16_t, omni::gateway::MAX_DOF> hi{};
                        for (std::size_t i = 0; i < lim.dof_count && i < omni::gateway::MAX_DOF; ++i) {
                            lo[i] = lim.cmd_min;
                            hi[i] = lim.cmd_max;
                            /* 用首帧真实 0x211 各轴位置作为各自 neutral，防止全局并集中点猛拽外侧舵机 */
                            std::int16_t cur = persistent_tlm.pos_vec[i];
                            if (cur < lim.cmd_min) cur = lim.cmd_min;
                            if (cur > lim.cmd_max) cur = lim.cmd_max;
                            neutral[i] = cur;
                        }
                        sched.update_limits(neutral, lo, hi);
                        limits_synced = true;
                    }
                }
            } else if (merge_can_rx_into_tlm(rx_frame.can_id, rx_frame.data, rx_frame.len, persistent_tlm)) {
                if (rx_frame.can_id == omni::proto::TlmActuatorFast::CAN_ID) {
                    got_act = true;
                }
            }
        }
        if (got_act) {
            omni::gateway::ipc::seal_telemetry(persistent_tlm);
            (void)sendto(tx_fd, &persistent_tlm, sizeof(persistent_tlm), 0,
                         reinterpret_cast<sockaddr*>(&tx_addr), sizeof(tx_addr));
        }

        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr) == EINTR &&
               !g_stop.load(std::memory_order_relaxed)) {
        }
        timespec now_ts{};
        clock_gettime(CLOCK_MONOTONIC, &now_ts);
        if (now_ts.tv_sec > next.tv_sec || (now_ts.tv_sec == next.tv_sec && now_ts.tv_nsec > next.tv_nsec + period_ns)) {
            next = now_ts;
        }
    }

    rx_thread.join();
    close(can_fd);
    close(rx_fd);
    close(tx_fd);
    return 0;
}
#endif

} // namespace

int main(int argc, char** argv) {
    if (argc >= 2 && std::strcmp(argv[1], "--selftest") == 0) {
        return run_selftest();
    }
    if (argc >= 3 && std::strcmp(argv[1], "--verify-udp-hex") == 0) {
        return run_verify_udp_hex(argv[2]);
    }
#ifdef __linux__
    return run_linux_daemon(argc, argv);
#else
    std::fprintf(stderr, "Live CAN daemon mode is Linux-only; use --selftest or --verify-udp-hex\n");
    return 1;
#endif
}

// C++17/20 RT-Gateway 常驻守护进程（Seqlock 无锁动作块交接 + 固定二进制 UDP + SocketCAN CAN-FD）。
//
// 跨平台构建：
//   - Windows MinGW g++ -std=c++17 -mno-ms-bitfields: 支持 --selftest 与 --verify-udp-hex 线缆等价验证；
//   - Linux RDK X5 g++ -std=c++20 -pthread: 完整 SCHED_FIFO / mlockall / SocketCAN can0/vcan0 运行态。
#include <array>
#include <atomic>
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
using omni::gateway::ipc::UdpTelemetryPacket;

namespace {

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
    for (std::size_t t = 0; t < pkt.horizon && t < omni::gateway::MAX_HORIZON; ++t) {
        for (std::size_t d = 0; d < pkt.dof_count && d < omni::gateway::ipc::kMaxUdpDof; ++d) {
            chunk.steps[t][d] = pkt.steps[t][d];
        }
    }
    return chunk;
}

int run_selftest() {
    // 1. Seqlock 无锁读写一致性自检
    SeqlockSlot<UdpChunkPacket> slot;
    UdpChunkPacket read_back{};
    if (slot.try_read(read_back)) {
        std::fprintf(stderr, "Seqlock should be empty before first write\n");
        return 1;
    }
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
    if (!slot.try_read(read_back, &ver) || ver != 2U || read_back.chunk_id != 42U) {
        std::fprintf(stderr, "Seqlock readback failed\n");
        return 2;
    }

    // 2. uint32_t 时间戳回绕安全测试（0xFFFFFFF0 -> 0x00000030 = +64ms，严禁误判 stale）
    RtcNdofScheduler sched(RtcConfig::default_tentacle_3dof(true));
    if (!sched.submit_chunk(chunk_from_udp(read_back), 0xFFFFFFF0U)) {
        return 3;
    }
    const auto out_wrap = sched.step(0x00000030U);
    if (out_wrap.stale || out_wrap.cmd_vec[0] <= 2050 || out_wrap.cmd_vec[0] >= 2150) {
        std::fprintf(stderr, "Wraparound step failed: stale=%d v0=%d\n", out_wrap.stale ? 1 : 0, out_wrap.cmd_vec[0]);
        return 4;
    }

    // 3. 3-DOF 安全窗裁剪测试（绝不触及 0/4095 接缝）
    UdpChunkPacket bad_pos = pkt;
    bad_pos.steps[0][0] = 4095;
    bad_pos.steps[0][1] = 0;
    bad_pos.steps[0][2] = 2048;
    bad_pos.issued_ms = 100U;
    RtcNdofScheduler sched_clamp(RtcConfig::default_tentacle_3dof(false));
    sched_clamp.submit_chunk(chunk_from_udp(bad_pos), 100U);
    const auto out_clamp = sched_clamp.step(100U);
    if (out_clamp.cmd_vec[0] != 2298 || out_clamp.cmd_vec[1] != 1798 || out_clamp.cmd_vec[2] != 2048) {
        std::fprintf(stderr, "3-DOF clamp mismatch\n");
        return 5;
    }

    // 4. CRC 损坏拦截
    std::uint8_t raw[sizeof(UdpChunkPacket)];
    std::memcpy(raw, &pkt, sizeof(raw));
    raw[sizeof(raw) - 1U] ^= 0xFFU;
    UdpChunkPacket dummy{};
    if (omni::gateway::ipc::verify_chunk(raw, sizeof(raw), dummy)) {
        return 6;
    }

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
    if (can_fd < 0) {
        std::fprintf(stderr, "CAN socket open failed\n");
        return 2;
    }
    const int enable_fd = 1;
    setsockopt(can_fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd));
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_if, IFNAMSIZ - 1);
    sockaddr_can can_addr{};
    can_addr.can_family = AF_CAN;
    if (ioctl(can_fd, SIOCGIFINDEX, &ifr) != 0) {
        std::fprintf(stderr, "CAN interface %s not found\n", can_if);
        return 3;
    }
    can_addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(can_fd, reinterpret_cast<sockaddr*>(&can_addr), sizeof(can_addr)) != 0) {
        std::fprintf(stderr, "CAN bind failed\n");
        return 4;
    }
    const int flags = fcntl(can_fd, F_GETFL, 0);
    fcntl(can_fd, F_SETFL, flags | O_NONBLOCK);

    SeqlockSlot<UdpChunkPacket> chunk_slot;
    std::thread rx_thread([&]() {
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
            }
        }
    });

    (void)mlockall(MCL_CURRENT | MCL_FUTURE);
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    CPU_SET(rt_cpu, &cpus);
    (void)pthread_setaffinity_np(pthread_self(), sizeof(cpus), &cpus);
    sched_param sp{};
    sp.sched_priority = rt_prio;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    RtcNdofScheduler sched(RtcConfig::default_tentacle_3dof(true));
    std::uint64_t last_ver = 0U;
    std::uint16_t tx_seq = 0U;
    std::uint8_t req_state = 1U;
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
        cmd.req_state = rtc_out.stale ? 1U : req_state;
        cmd.exec_mode = 2U;
        cmd.chunk_id = rtc_out.chunk_id;
        for (std::size_t i = 0; i < 3U; ++i) {
            cmd.cmd_vec[i] = rtc_out.cmd_vec[i];
        }
        const auto wire = omni::proto::pack_cmd_actuator_vec(cmd);
        canfd_frame tx_frame{};
        tx_frame.can_id = 0x111U;
        tx_frame.len = 48U;
        tx_frame.flags = CANFD_BRS;
        std::memcpy(tx_frame.data, wire.data(), wire.size());
        (void)write(can_fd, &tx_frame, sizeof(tx_frame));

        canfd_frame rx_frame{};
        UdpTelemetryPacket tlm{};
        bool got_tlm = false;
        while (read(can_fd, &rx_frame, sizeof(rx_frame)) == static_cast<ssize_t>(sizeof(rx_frame))) {
            if (rx_frame.can_id == 0x211U && rx_frame.len >= 50U) {
                tlm.seq_id = static_cast<std::uint16_t>(rx_frame.data[0] | (rx_frame.data[1] << 8));
                std::memcpy(&tlm.m_ts_ms, &rx_frame.data[2], 4U);
                tlm.embodiment_id = rx_frame.data[8];
                tlm.dof_count = rx_frame.data[9];
                tlm.fsm_state = rx_frame.data[10];
                tlm.event_flags = rx_frame.data[11];
                std::memcpy(&tlm.fault_bits, &rx_frame.data[12], 2U);
                std::memcpy(tlm.pos_vec, &rx_frame.data[14], 6U);
                std::memcpy(&tlm.max_load_pm, &rx_frame.data[46], 2U);
                got_tlm = true;
            }
        }
        if (got_tlm) {
            omni::gateway::ipc::seal_telemetry(tlm);
            (void)sendto(tx_fd, &tlm, sizeof(tlm), 0, reinterpret_cast<sockaddr*>(&tx_addr), sizeof(tx_addr));
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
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

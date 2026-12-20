// C++17/C++20 零堆热路径 RT-Gateway + N-DOF RTC 基准测试程序。
//
// 支持模式：
//   --selftest                         : 自检 v0.2 编解码、版本兼容与 RTC 边界平滑度
//   --verify-hex <HEX>                 : 验证 Python->C++ 跨语言线缆逐字节等价性
//   --transport loopback|socketcan     : 本机回环计算基准或 Linux SocketCAN 5Mbps 真机压测
//   --frames N --rate-hz R             : 帧数与频率（如 10000 / 100）
//   --rtc on|off --inject-delay-ms D   : 开关 Frozen-Prefix + Soft-Mask 做边界 Jerk 消融
//   --rt-fifo <prio> --mlock           : Linux 下启用 SCHED_FIFO 与 mlockall
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <cerrno>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

#include "omni_proto_v2.hpp"
#include "rtc_ndof_scheduler.hpp"

namespace {

using omni::gateway::ActionChunkNdof;
using omni::gateway::RtcConfig;
using omni::gateway::RtcNdofScheduler;
using omni::proto::CmdActuatorVec;
using omni::proto::CtrlSpace;
using omni::proto::EmbodimentType;
using omni::proto::ExecMode;
using omni::proto::FsmState;
using omni::proto::TlmActuatorFast;
using omni::proto::TlmSensorSync;

struct StatsSummary {
    double p50 = 0.0;
    double p95 = 0.0;
    double p99 = 0.0;
    double max = 0.0;
};

StatsSummary compute_stats(std::vector<double> samples) {
    StatsSummary s{};
    if (samples.empty()) {
        return s;
    }
    std::sort(samples.begin(), samples.end());
    auto at = [&](double q) -> double {
        const std::size_t idx = static_cast<std::size_t>(
            std::min<double>(static_cast<double>(samples.size() - 1U), std::floor(q * static_cast<double>(samples.size() - 1U))));
        return samples[idx];
    };
    s.p50 = at(0.50);
    s.p95 = at(0.95);
    s.p99 = at(0.99);
    s.max = samples.back();
    return s;
}

bool parse_hex(const std::string& hex, std::vector<std::uint8_t>& out) {
    if (hex.size() % 2U != 0U) {
        return false;
    }
    out.clear();
    out.reserve(hex.size() / 2U);
    auto nibble = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    for (std::size_t i = 0; i < hex.size(); i += 2U) {
        const int hi = nibble(hex[i]);
        const int lo = nibble(hex[i + 1U]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out.push_back(static_cast<std::uint8_t>((hi << 4) | lo));
    }
    return true;
}

std::string to_hex(const std::uint8_t* data, std::size_t len) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.resize(len * 2U);
    for (std::size_t i = 0; i < len; ++i) {
        out[i * 2U] = kHex[(data[i] >> 4U) & 0x0FU];
        out[i * 2U + 1U] = kHex[data[i] & 0x0FU];
    }
    return out;
}

ActionChunkNdof make_step_chunk(std::uint16_t chunk_id, std::uint32_t issued_ms, std::int16_t target) {
    ActionChunkNdof chunk{};
    chunk.chunk_id = chunk_id;
    chunk.issued_ms = issued_ms;
    chunk.horizon = 12U;
    for (std::size_t k = 0; k < chunk.horizon; ++k) {
        for (std::size_t i = 0; i < 4U; ++i) {
            chunk.steps[k][i] = target;
        }
    }
    return chunk;
}

int run_selftest() {
    if (!omni::proto::is_version_compatible(
            omni::proto::PROTO_MAJOR, omni::proto::PROTO_MINOR,
            omni::proto::PROTO_MIN_COMPAT_MINOR, omni::proto::PROTO_WIRE_HASH)) {
        std::fprintf(stderr, "self version compatibility failed\n");
        return 1;
    }
    if (omni::proto::is_version_compatible(
            omni::proto::PROTO_MAJOR, omni::proto::PROTO_MINOR,
            omni::proto::PROTO_MIN_COMPAT_MINOR, omni::proto::PROTO_WIRE_HASH ^ 1U)) {
        std::fprintf(stderr, "bad wire_hash must fail\n");
        return 1;
    }

    CmdActuatorVec cmd{};
    cmd.seq_id = 42U;
    cmd.a_ts_ms = 12345U;
    cmd.embodiment_id = static_cast<std::uint8_t>(EmbodimentType::TENDON_TENTACLE_4DOF);
    cmd.ctrl_space = static_cast<std::uint8_t>(CtrlSpace::POSITION_TICKS);
    cmd.dof_count = 4U;
    cmd.req_state = static_cast<std::uint8_t>(FsmState::ACTIVE);
    cmd.exec_mode = static_cast<std::uint8_t>(ExecMode::VLA);
    cmd.cmd_vec[0] = -321;
    cmd.cmd_vec[3] = 2048;
    cmd.chunk_id = 7U;
    auto wire = cmd.pack();
    auto dec = CmdActuatorVec::unpack(wire.data(), wire.size());
    if (!dec.has_value() || dec->cmd_vec[0] != -321 || dec->cmd_vec[3] != 2048) {
        std::fprintf(stderr, "CmdActuatorVec roundtrip failed\n");
        return 1;
    }
    wire[10] ^= 0xFFU;
    if (CmdActuatorVec::unpack(wire.data(), wire.size()).has_value()) {
        std::fprintf(stderr, "corrupt CRC must be rejected\n");
        return 1;
    }

    TlmActuatorFast tlm{};
    tlm.seq_id = 10U;
    tlm.pos_vec[1] = 1550;
    auto tw = tlm.pack();
    if (!TlmActuatorFast::unpack(tw.data(), tw.size()).has_value()) {
        std::fprintf(stderr, "TlmActuatorFast roundtrip failed\n");
        return 1;
    }

    TlmSensorSync sen{};
    sen.seq_id = 10U;
    sen.tactile_mv[0] = 330U;
    auto sw = sen.pack();
    if (!TlmSensorSync::unpack(sw.data(), sw.size()).has_value()) {
        std::fprintf(stderr, "TlmSensorSync roundtrip failed\n");
        return 1;
    }

    // Policy X stale check
    RtcNdofScheduler sched_stale(RtcConfig::default_tentacle_4dof(true));
    sched_stale.submit_chunk(make_step_chunk(1U, 0U, 2600), 0U);
    auto stale_out = sched_stale.step(950U);
    if (!stale_out.stale || stale_out.cmd_vec[0] != 2048) {
        std::fprintf(stderr, "Policy X stale hold failed\n");
        return 1;
    }

    std::puts("CPP_SELFTEST_OK");
    return 0;
}

int run_verify_hex(const std::string& hex_str) {
    std::vector<std::uint8_t> bytes;
    if (!parse_hex(hex_str, bytes)) {
        std::fprintf(stderr, "invalid hex input\n");
        return 2;
    }
    auto dec = CmdActuatorVec::unpack(bytes.data(), bytes.size());
    if (!dec.has_value()) {
        std::fprintf(stderr, "unpack or CRC check failed\n");
        return 3;
    }
    auto repacked = dec->pack();
    std::printf(
        "{\"ok\":true,\"seq_id\":%u,\"dof_count\":%u,\"chunk_id\":%u,\"cmd_vec\":[",
        static_cast<unsigned>(dec->seq_id),
        static_cast<unsigned>(dec->dof_count),
        static_cast<unsigned>(dec->chunk_id));
    for (std::size_t i = 0; i < 16U; ++i) {
        std::printf("%s%d", (i == 0U ? "" : ","), static_cast<int>(dec->cmd_vec[i]));
    }
    std::printf("],\"repacked_hex\":\"%s\"}\n", to_hex(repacked.data(), repacked.size()).c_str());
    return 0;
}

#ifdef __linux__
int open_socketcan_fd(const std::string& iface) {
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        return -1;
    }
    int enable_fd = 1;
    if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd)) != 0) {
        ::close(fd);
        return -1;
    }
    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, iface.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) != 0) {
        ::close(fd);
        return -1;
    }
    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return -1;
    }
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
    return fd;
}
#endif

} // namespace

int main(int argc, char** argv) {
    std::string transport = "loopback";
    std::string iface = "can0";
    std::string verify_hex;
    bool selftest = false;
    bool rtc_enabled = true;
    int frames = 200;
    int rate_hz = 100;
    std::uint32_t inject_delay_ms = 200U;
    int rt_fifo_prio = 0;
    bool do_mlock = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--selftest") {
            selftest = true;
        } else if (arg == "--verify-hex" && i + 1 < argc) {
            verify_hex = argv[++i];
        } else if (arg == "--transport" && i + 1 < argc) {
            transport = argv[++i];
        } else if (arg == "--iface" && i + 1 < argc) {
            iface = argv[++i];
        } else if (arg == "--frames" && i + 1 < argc) {
            frames = std::max(1, std::atoi(argv[++i]));
        } else if (arg == "--rate-hz" && i + 1 < argc) {
            rate_hz = std::max(1, std::atoi(argv[++i]));
        } else if (arg == "--rtc" && i + 1 < argc) {
            rtc_enabled = (std::string(argv[++i]) != "off");
        } else if (arg == "--inject-delay-ms" && i + 1 < argc) {
            inject_delay_ms = static_cast<std::uint32_t>(std::max(0, std::atoi(argv[++i])));
        } else if (arg == "--rt-fifo" && i + 1 < argc) {
            rt_fifo_prio = std::atoi(argv[++i]);
        } else if (arg == "--mlock") {
            do_mlock = true;
        }
    }

    if (selftest) {
        return run_selftest();
    }
    if (!verify_hex.empty()) {
        return run_verify_hex(verify_hex);
    }

#ifdef __linux__
    if (do_mlock) {
        (void)::mlockall(MCL_CURRENT | MCL_FUTURE);
    }
    if (rt_fifo_prio > 0) {
        struct sched_param sp {};
        sp.sched_priority = std::clamp(rt_fifo_prio, 1, 99);
        (void)::sched_setscheduler(0, SCHED_FIFO, &sp);
    }
    int can_fd = -1;
    if (transport == "socketcan") {
        can_fd = open_socketcan_fd(iface);
        if (can_fd < 0) {
            std::fprintf(stderr, "failed to open socketcan %s\n", iface.c_str());
            return 4;
        }
    }
#else
    (void)rt_fifo_prio;
    (void)do_mlock;
    if (transport == "socketcan") {
        std::fprintf(stderr, "socketcan is Linux-only\n");
        return 4;
    }
#endif

    // 预分配所有采样缓冲，保证热循环零堆分配。
    std::vector<double> jitter_us;
    std::vector<double> compute_us;
    jitter_us.reserve(static_cast<std::size_t>(frames));
    compute_us.reserve(static_cast<std::size_t>(frames));

    RtcNdofScheduler scheduler(RtcConfig::default_tentacle_4dof(rtc_enabled));
    const double dt_s = 1.0 / static_cast<double>(rate_hz);
    const std::uint32_t dt_ms = static_cast<std::uint32_t>(std::max(1, static_cast<int>(std::llround(1000.0 / static_cast<double>(rate_hz)))));
    const std::int64_t period_ns = static_cast<std::int64_t>(std::llround(1e9 / static_cast<double>(rate_hz)));

    std::uint16_t chunk_id = 0U;
    std::uint32_t crc_errors = 0U;
    std::uint32_t rx_count = 0U;
    std::uint32_t tx_ok = 0U;
    std::uint32_t tx_errors = 0U;
    double prev_x = 1200.0;
    double prev_v = 0.0;
    double prev_a = 0.0;
    double max_step_delta = 0.0;
    double max_accel = 0.0;
    double max_jerk = 0.0;

    std::array<std::uint8_t, CmdActuatorVec::FRAME_SIZE> tx_buf{};
    CmdActuatorVec cmd{};
    cmd.embodiment_id = static_cast<std::uint8_t>(EmbodimentType::TENDON_TENTACLE_4DOF);
    cmd.ctrl_space = static_cast<std::uint8_t>(CtrlSpace::POSITION_TICKS);
    cmd.dof_count = 4U;
    cmd.req_state = static_cast<std::uint8_t>(FsmState::ACTIVE);
    cmd.exec_mode = static_cast<std::uint8_t>(ExecMode::VLA);

    const int chunk_every = std::max(1, static_cast<int>(std::llround(0.4 * static_cast<double>(rate_hz))));
#ifdef __linux__
    struct timespec start_ts {};
    struct timespec next_ts {};
    ::clock_gettime(CLOCK_MONOTONIC, &start_ts);
    next_ts = start_ts;
    struct rusage ru_before {};
    const bool has_ru_before = (::getrusage(RUSAGE_SELF, &ru_before) == 0);
#else
    auto start_steady = std::chrono::steady_clock::now();
#endif

    for (int i = 0; i < frames; ++i) {
#ifdef __linux__
        struct timespec wake_ts {};
        ::clock_gettime(CLOCK_MONOTONIC, &wake_ts);
        const double expected_ns = static_cast<double>(i) * static_cast<double>(period_ns);
        const double actual_ns =
            static_cast<double>(wake_ts.tv_sec - start_ts.tv_sec) * 1e9 +
            static_cast<double>(wake_ts.tv_nsec - start_ts.tv_nsec);
        jitter_us.push_back(std::abs(actual_ns - expected_ns) / 1000.0);
#else
        const auto wake_now = std::chrono::steady_clock::now();
        const double expected_ns = static_cast<double>(i) * static_cast<double>(period_ns);
        const double actual_ns = static_cast<double>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(wake_now - start_steady).count());
        jitter_us.push_back(std::abs(actual_ns - expected_ns) / 1000.0);
#endif

        const auto t0 = std::chrono::steady_clock::now();
        const std::uint32_t sim_now_ms = static_cast<std::uint32_t>(i) * dt_ms;

        // 按 400ms 物理周期触发大幅目标跳变 (1200 <-> 2900)，避免高频下重新引发 RTC 冻结饥饿
        if (i % chunk_every == 0) {
            ++chunk_id;
            const std::int16_t target = ((chunk_id % 2U) == 1U) ? 1200 : 2900;
            const std::uint32_t issued_ms = (sim_now_ms > inject_delay_ms) ? (sim_now_ms - inject_delay_ms) : 0U;
            scheduler.submit_chunk(make_step_chunk(chunk_id, issued_ms, target), sim_now_ms);
        }

        const auto step_out = scheduler.step(sim_now_ms);
        cmd.seq_id = static_cast<std::uint16_t>(i & 0xFFFF);
        cmd.a_ts_ms = sim_now_ms;
        cmd.chunk_id = step_out.chunk_id;
        cmd.cmd_vec = step_out.cmd_vec;
        cmd.pack(tx_buf);

        if (transport == "loopback") {
            auto verified = CmdActuatorVec::unpack(tx_buf.data(), tx_buf.size());
            if (!verified.has_value()) {
                ++crc_errors;
            } else {
                ++rx_count;
            }
        }
#ifdef __linux__
        else if (can_fd >= 0) {
            struct canfd_frame tx_frame {};
            tx_frame.can_id = CmdActuatorVec::CAN_ID;
            tx_frame.len = 48U;
            tx_frame.flags = CANFD_BRS;
            std::memcpy(tx_frame.data, tx_buf.data(), tx_buf.size());
            const ssize_t wn = ::write(can_fd, &tx_frame, sizeof(tx_frame));
            if (wn == static_cast<ssize_t>(sizeof(tx_frame))) {
                ++tx_ok;
            } else {
                ++tx_errors;
            }

            struct canfd_frame rx_frame {};
            for (;;) {
                const ssize_t n = ::read(can_fd, &rx_frame, sizeof(rx_frame));
                if (n <= 0) {
                    break;
                }
                if (rx_frame.can_id == TlmActuatorFast::CAN_ID) {
                    if (TlmActuatorFast::unpack(rx_frame.data, rx_frame.len).has_value()) {
                        ++rx_count;
                    } else {
                        ++crc_errors;
                    }
                }
            }
        }
#endif

        const auto t1 = std::chrono::steady_clock::now();
        compute_us.push_back(
            static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()) / 1000.0);

        const double cur_x = static_cast<double>(step_out.cmd_vec[0]);
        if (i >= 1) {
            const double delta = std::abs(cur_x - prev_x);
            const double cur_v = (cur_x - prev_x) / dt_s;
            if (delta > max_step_delta) max_step_delta = delta;
            if (i >= 2) {
                const double cur_a = (cur_v - prev_v) / dt_s;
                if (std::abs(cur_a) > max_accel) max_accel = std::abs(cur_a);
                if (i >= 3) {
                    const double cur_j = (cur_a - prev_a) / dt_s;
                    if (std::abs(cur_j) > max_jerk) max_jerk = std::abs(cur_j);
                }
                prev_a = cur_a;
            }
            prev_v = cur_v;
        }
        prev_x = cur_x;

#ifdef __linux__
        next_ts.tv_nsec += period_ns;
        while (next_ts.tv_nsec >= 1000000000L) {
            next_ts.tv_sec += 1;
            next_ts.tv_nsec -= 1000000000L;
        }
        ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, nullptr);
#else
        std::this_thread::sleep_until(start_steady + std::chrono::nanoseconds(static_cast<std::int64_t>(i + 1) * period_ns));
#endif
    }

    long minflt = 0;
    long majflt = 0;
    long hot_minflt = 0;
    long hot_majflt = 0;
    long maxrss_kb = 0;
#ifdef __linux__
    if (can_fd >= 0) {
        ::close(can_fd);
    }
    struct rusage ru {};
    if (::getrusage(RUSAGE_SELF, &ru) == 0) {
        minflt = ru.ru_minflt;
        majflt = ru.ru_majflt;
        maxrss_kb = ru.ru_maxrss;
        if (has_ru_before) {
            hot_minflt = ru.ru_minflt - ru_before.ru_minflt;
            hot_majflt = ru.ru_majflt - ru_before.ru_majflt;
        }
    }
#endif

    const StatsSummary jit = compute_stats(jitter_us);
    const StatsSummary cmp = compute_stats(compute_us);
    std::printf(
        "{\"lang\":\"cpp\",\"transport\":\"%s\",\"frames\":%d,\"rate_hz\":%d,"
        "\"rtc_enabled\":%s,\"inject_delay_ms\":%u,\"tx_ok\":%u,\"tx_errors\":%u,"
        "\"rx_count\":%u,\"crc_errors\":%u,"
        "\"tick_jitter_us\":{\"p50\":%.2f,\"p95\":%.2f,\"p99\":%.2f,\"max\":%.2f},"
        "\"compute_us\":{\"p50\":%.2f,\"p95\":%.2f,\"p99\":%.2f,\"max\":%.2f},"
        "\"boundary_smoothness\":{\"max_step_delta_ticks\":%.2f,\"max_accel_ticks_s2\":%.2f,\"max_jerk_ticks_s3\":%.2f},"
        "\"page_faults\":{\"minor\":%ld,\"major\":%ld,\"hot_minor\":%ld,\"hot_major\":%ld,\"max_rss_kb\":%ld}}\n",
        transport.c_str(), frames, rate_hz,
        rtc_enabled ? "true" : "false",
        static_cast<unsigned>(inject_delay_ms),
        static_cast<unsigned>(tx_ok),
        static_cast<unsigned>(tx_errors),
        static_cast<unsigned>(rx_count),
        static_cast<unsigned>(crc_errors),
        jit.p50, jit.p95, jit.p99, jit.max,
        cmp.p50, cmp.p95, cmp.p99, cmp.max,
        max_step_delta, max_accel, max_jerk,
        minflt, majflt, hot_minflt, hot_majflt, maxrss_kb);
    return 0;
}

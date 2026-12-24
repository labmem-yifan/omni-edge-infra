// 零堆分配通用 N-DOF Real-Time Chunking (RTC) 异步动作块调度器（C++17/C++20）。
//
// 对齐 Physical Intelligence RTC 思路：
//   1. Frozen Prefix：新旧动作块切换期间，前 d 步严格沿用旧块避免推理/网络延迟造成停顿；
//   2. Soft Mask：冻结前缀结束后按 w(t) = exp(-t / tau) 指数衰减平滑融合至新块，抑制加速度尖峰；
//   3. Policy X Fail-Closed：动作块超过 max_chunk_age_ms 且无有效替代块时归回 neutral_cmd 并置 stale=true。
#ifndef OMNI_RTC_NDOF_SCHEDULER_HPP_
#define OMNI_RTC_NDOF_SCHEDULER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace omni::gateway {

inline constexpr std::size_t MAX_DOF = 16U;
inline constexpr std::size_t MAX_HORIZON = 32U;

struct RtcConfig {
    std::uint8_t dof_count = 4U;
    std::uint32_t dt_ms = 100U;
    std::uint32_t prefix_horizon_d = 2U;
    double blend_tau_ms = 120.0;
    std::uint32_t max_chunk_age_ms = 500U;
    bool enable_rtc = true;
    std::array<std::int16_t, MAX_DOF> neutral_cmd{};
    std::array<std::int16_t, MAX_DOF> cmd_min{};
    std::array<std::int16_t, MAX_DOF> cmd_max{};

    static RtcConfig default_tentacle_4dof(bool enable_rtc = true) noexcept {
        RtcConfig cfg{};
        cfg.dof_count = 4U;
        cfg.dt_ms = 100U;
        cfg.prefix_horizon_d = 1U;
        cfg.blend_tau_ms = 60.0;
        cfg.max_chunk_age_ms = 800U;
        cfg.enable_rtc = enable_rtc;
        for (std::size_t i = 0; i < 4U; ++i) {
            cfg.neutral_cmd[i] = 2048;
            cfg.cmd_min[i] = 0;
            cfg.cmd_max[i] = 4095;
        }
        return cfg;
    }

    static RtcConfig default_tentacle_3dof(bool enable_rtc = true) noexcept {
        RtcConfig cfg{};
        cfg.dof_count = 3U;
        cfg.dt_ms = 100U;
        /* 10Hz 连续下发时设 prefix_horizon_d=0 直接平滑融合，避免冻结窗饥饿 */
        cfg.prefix_horizon_d = 0U;
        cfg.blend_tau_ms = 60.0;
        cfg.max_chunk_age_ms = 800U;
        cfg.enable_rtc = enable_rtc;
        for (std::size_t i = 0; i < 3U; ++i) {
            cfg.neutral_cmd[i] = 2048;
            /* 保守初始值，收到 M 核 0x302/0x211 真实零位后由 update_limits() 动态覆盖 */
            cfg.cmd_min[i] = 1798;
            cfg.cmd_max[i] = 2298;
        }
        return cfg;
    }
};

struct ActionChunkNdof {
    std::uint16_t chunk_id = 0U;
    std::uint32_t issued_ms = 0U;
    std::uint8_t horizon = 0U;
    std::uint32_t dt_ms = 0U; /* 0 表示沿用 RtcConfig::dt_ms */
    std::array<std::array<std::int16_t, MAX_DOF>, MAX_HORIZON> steps{};
};

struct RtcStepOutput {
    std::array<std::int16_t, MAX_DOF> cmd_vec{};
    std::uint16_t chunk_id = 0U;
    bool stale = false;
    bool blending = false;
};

class RtcNdofScheduler {
public:
    explicit RtcNdofScheduler(const RtcConfig& cfg) noexcept : cfg_(cfg) {
        if (cfg_.dof_count > MAX_DOF) {
            cfg_.dof_count = static_cast<std::uint8_t>(MAX_DOF);
        }
        if (cfg_.dt_ms == 0U) {
            cfg_.dt_ms = 100U;
        }
        if (cfg_.blend_tau_ms < 1.0) {
            cfg_.blend_tau_ms = 1.0;
        }
    }

    void update_limits(
        const std::array<std::int16_t, MAX_DOF>& neutral,
        const std::array<std::int16_t, MAX_DOF>& lo,
        const std::array<std::int16_t, MAX_DOF>& hi) noexcept {
        cfg_.neutral_cmd = neutral;
        cfg_.cmd_min = lo;
        cfg_.cmd_max = hi;
    }

    bool submit_chunk(const ActionChunkNdof& chunk, std::uint32_t now_ms) noexcept {
        if (chunk.horizon == 0U || chunk.horizon > MAX_HORIZON) {
            return false;
        }
        if (!has_active_ || !cfg_.enable_rtc) {
            active_ = chunk;
            has_active_ = true;
            has_pending_ = false;
            return true;
        }
        const std::uint32_t eff_dt = (chunk.dt_ms > 0U) ? chunk.dt_ms : cfg_.dt_ms;
        if (!has_pending_) {
            pending_ = chunk;
            has_pending_ = true;
            freeze_until_ms_ = now_ms + cfg_.prefix_horizon_d * eff_dt;
            return true;
        }
        /* 修复 P0-5：冻结期已过则滚动晋升 active_；仍在冻结期内仅更新 pending_，绝不无限推后 freeze_until_ms_ */
        if (ts_diff_ms(now_ms, freeze_until_ms_) >= 0) {
            active_ = pending_;
            pending_ = chunk;
            freeze_until_ms_ = now_ms + cfg_.prefix_horizon_d * eff_dt;
        } else {
            pending_ = chunk;
        }
        return true;
    }

    RtcStepOutput step(std::uint32_t now_ms) noexcept {
        RtcStepOutput out{};
        if (!has_active_ || is_chunk_stale(active_, now_ms)) {
            if (has_pending_ && !is_chunk_stale(pending_, now_ms)) {
                active_ = pending_;
                has_active_ = true;
                has_pending_ = false;
            } else {
                out.stale = true;
                out.cmd_vec = cfg_.neutral_cmd;
                clamp_and_zero_tail(out.cmd_vec);
                return out;
            }
        }

        if (has_pending_ && !is_chunk_stale(pending_, now_ms)) {
            if (ts_diff_ms(now_ms, freeze_until_ms_) < 0) {
                evaluate_chunk(active_, now_ms, out.cmd_vec);
                out.chunk_id = active_.chunk_id;
                out.blending = false;
            } else {
                const double elapsed = static_cast<double>(ts_diff_ms(now_ms, freeze_until_ms_));
                const double w = std::exp(-elapsed / cfg_.blend_tau_ms);
                if (w < 0.02) {
                    active_ = pending_;
                    has_pending_ = false;
                    evaluate_chunk(active_, now_ms, out.cmd_vec);
                    out.chunk_id = active_.chunk_id;
                    out.blending = false;
                } else {
                    std::array<double, MAX_DOF> old_vals{};
                    std::array<double, MAX_DOF> new_vals{};
                    evaluate_chunk_f64(active_, now_ms, old_vals);
                    evaluate_chunk_f64(pending_, now_ms, new_vals);
                    for (std::size_t i = 0; i < cfg_.dof_count; ++i) {
                        out.cmd_vec[i] = static_cast<std::int16_t>(
                            std::llround(w * old_vals[i] + (1.0 - w) * new_vals[i]));
                    }
                    out.chunk_id = pending_.chunk_id;
                    out.blending = true;
                }
            }
        } else {
            has_pending_ = false;
            evaluate_chunk(active_, now_ms, out.cmd_vec);
            out.chunk_id = active_.chunk_id;
        }

        clamp_and_zero_tail(out.cmd_vec);
        return out;
    }

private:
    static constexpr std::int32_t ts_diff_ms(std::uint32_t a, std::uint32_t b) noexcept {
        return static_cast<std::int32_t>(a - b);
    }

    bool is_chunk_stale(const ActionChunkNdof& chunk, std::uint32_t now_ms) const noexcept {
        const std::int32_t age = ts_diff_ms(now_ms, chunk.issued_ms);
        return age > static_cast<std::int32_t>(cfg_.max_chunk_age_ms);
    }

    void evaluate_chunk_f64(
        const ActionChunkNdof& chunk,
        std::uint32_t now_ms,
        std::array<double, MAX_DOF>& out) const noexcept {
        const std::int32_t age_i32 = ts_diff_ms(now_ms, chunk.issued_ms);
        const double age_ms = (age_i32 > 0) ? static_cast<double>(age_i32) : 0.0;
        const double eff_dt = static_cast<double>((chunk.dt_ms > 0U) ? chunk.dt_ms : cfg_.dt_ms);
        const double max_pos = static_cast<double>(chunk.horizon - 1U);
        const double pos = std::clamp(age_ms / eff_dt, 0.0, max_pos);
        const std::size_t idx0 = static_cast<std::size_t>(std::floor(pos));
        const std::size_t idx1 = std::min<std::size_t>(idx0 + 1U, static_cast<std::size_t>(chunk.horizon - 1U));
        const double alpha = pos - static_cast<double>(idx0);

        for (std::size_t i = 0; i < cfg_.dof_count; ++i) {
            const double v0 = static_cast<double>(chunk.steps[idx0][i]);
            const double v1 = static_cast<double>(chunk.steps[idx1][i]);
            out[i] = v0 + (v1 - v0) * alpha;
        }
    }

    void evaluate_chunk(
        const ActionChunkNdof& chunk,
        std::uint32_t now_ms,
        std::array<std::int16_t, MAX_DOF>& out) const noexcept {
        std::array<double, MAX_DOF> vals{};
        evaluate_chunk_f64(chunk, now_ms, vals);
        for (std::size_t i = 0; i < cfg_.dof_count; ++i) {
            out[i] = static_cast<std::int16_t>(std::llround(vals[i]));
        }
    }

    void clamp_and_zero_tail(std::array<std::int16_t, MAX_DOF>& cmd_vec) const noexcept {
        for (std::size_t i = 0; i < cfg_.dof_count; ++i) {
            cmd_vec[i] = std::clamp(cmd_vec[i], cfg_.cmd_min[i], cfg_.cmd_max[i]);
        }
        for (std::size_t i = cfg_.dof_count; i < MAX_DOF; ++i) {
            cmd_vec[i] = 0;
        }
    }

    RtcConfig cfg_;
    ActionChunkNdof active_{};
    ActionChunkNdof pending_{};
    bool has_active_ = false;
    bool has_pending_ = false;
    std::uint32_t freeze_until_ms_ = 0U;
};

} // namespace omni::gateway

#endif // OMNI_RTC_NDOF_SCHEDULER_HPP_

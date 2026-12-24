// 零互斥锁单写多读 Seqlock 槽位（C++17/C++20 通用）。
//
// 适用场景：非实时网络/UDP 接收线程向 Core 6 硬实时 100Hz/500Hz 控制线程传递固定尺寸动作块。
// 实时保障：
//   - 写者先将 seq_ 置奇数，拷贝完毕再置偶数（release 语义）；
//   - 读者最多重试 max_retries 次（默认 8 次），严禁在实时路径无限自旋阻塞。
#ifndef OMNI_SEQLOCK_SLOT_HPP_
#define OMNI_SEQLOCK_SLOT_HPP_

#include <atomic>
#include <cstdint>
#include <type_traits>

namespace omni::gateway {

template <typename T>
class SeqlockSlot {
    static_assert(std::is_trivially_copyable_v<T>, "SeqlockSlot requires trivially copyable payload");

public:
    SeqlockSlot() noexcept = default;

    void write(const T& value) noexcept {
        const std::uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1U, std::memory_order_release); // 奇数：写入中
        payload_ = value;
        seq_.store(s + 2U, std::memory_order_release); // 偶数：已提交
    }

    bool try_read(T& out, std::uint64_t* out_version = nullptr, int max_retries = 8) const noexcept {
        for (int attempt = 0; attempt < max_retries; ++attempt) {
            const std::uint64_t s1 = seq_.load(std::memory_order_acquire);
            if ((s1 & 1U) != 0U || s1 == 0U) {
                continue;
            }
            const T snap = payload_;
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                out = snap;
                if (out_version != nullptr) {
                    *out_version = s1;
                }
                return true;
            }
        }
        return false;
    }

    std::uint64_t version() const noexcept {
        return seq_.load(std::memory_order_acquire);
    }

private:
    std::atomic<std::uint64_t> seq_{0U};
    T payload_{};
};

} // namespace omni::gateway

#endif // OMNI_SEQLOCK_SLOT_HPP_

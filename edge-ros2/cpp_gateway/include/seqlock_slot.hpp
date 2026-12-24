// 零互斥锁单写多读 Seqlock 槽位（C++17/C++20 通用，ARM64 内存序严格安全）。
//
// 修复 P0-6：
//   - 数据载荷采用 std::atomic<uint64_t> 数组存储，消除非原子并发拷贝 UB；
//   - 写者在置 seq_=s+1 后显式插入 atomic_thread_fence(release)，阻止 ARMv8-A 将
//     载荷写入重排到 seq_ 更新之前；读者在载荷拷贝后插入 atomic_thread_fence(acquire)
//     再复核 seq_，杜绝 Cortex-A55 弱内存序读出撕裂舵机刻度。
#ifndef OMNI_SEQLOCK_SLOT_HPP_
#define OMNI_SEQLOCK_SLOT_HPP_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace omni::gateway {

template <typename T>
class SeqlockSlot {
    static_assert(std::is_trivially_copyable_v<T>, "SeqlockSlot requires trivially copyable payload");

    static constexpr std::size_t kWordCount = (sizeof(T) + sizeof(std::uint64_t) - 1U) / sizeof(std::uint64_t);

public:
    SeqlockSlot() noexcept {
        for (std::size_t i = 0; i < kWordCount; ++i) {
            words_[i].store(0U, std::memory_order_relaxed);
        }
    }

    void write(const T& value) noexcept {
        std::uint64_t tmp[kWordCount]{};
        std::memcpy(tmp, &value, sizeof(T));

        const std::uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1U, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        for (std::size_t i = 0; i < kWordCount; ++i) {
            words_[i].store(tmp[i], std::memory_order_relaxed);
        }
        seq_.store(s + 2U, std::memory_order_release);
    }

    bool try_read(T& out, std::uint64_t* out_version = nullptr, int max_retries = 8) const noexcept {
        std::uint64_t tmp[kWordCount]{};
        for (int attempt = 0; attempt < max_retries; ++attempt) {
            const std::uint64_t s1 = seq_.load(std::memory_order_acquire);
            if ((s1 & 1U) != 0U || s1 == 0U) {
                continue;
            }
            for (std::size_t i = 0; i < kWordCount; ++i) {
                tmp[i] = words_[i].load(std::memory_order_relaxed);
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                std::memcpy(&out, tmp, sizeof(T));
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
    std::atomic<std::uint64_t> words_[kWordCount];
};

} // namespace omni::gateway

#endif // OMNI_SEQLOCK_SLOT_HPP_

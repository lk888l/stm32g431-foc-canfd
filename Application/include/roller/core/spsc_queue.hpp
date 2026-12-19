#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <type_traits>

namespace roller {
// Single producer/single consumer ONLY. Publication is release/acquire; payload
// slots are never concurrently read and written. No seqlock over non-atomic data.
template <class T, std::uint32_t Capacity> class SpscQueue {
    static_assert(Capacity > 1 && (Capacity & (Capacity - 1)) == 0);
    static_assert(std::is_trivially_copyable_v<T>);
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free);

  public:
    [[nodiscard]] bool push(const T& value) noexcept {
        const auto head = head_.load(std::memory_order_relaxed);
        if (head - tail_.load(std::memory_order_acquire) == Capacity) {
            return false;
        }
        values_[head & (Capacity - 1)] = value;
        head_.store(head + 1, std::memory_order_release);
        return true;
    }
    [[nodiscard]] bool pop(T& value) noexcept {
        const auto tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        value = values_[tail & (Capacity - 1)];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }
    [[nodiscard]] bool latest(T& value) noexcept {
        return consume_latest([&](const T& newest) { value = newest; });
    }
    // Snapshot the published head once. The producer cannot reuse any of
    // these slots until the callback returns and the consumer releases tail.
    // The callback must not retain the reference or re-enter this queue.
    template <class Consumer> bool consume_latest(Consumer consume) noexcept {
        const auto head = head_.load(std::memory_order_acquire);
        if (head == tail_.load(std::memory_order_relaxed)) {
            return false;
        }
        const T& newest = values_[(head - 1U) & (Capacity - 1)];
        consume(newest);
        tail_.store(head, std::memory_order_release);
        return true;
    }

  private:
    std::array<T, Capacity> values_{};
    std::atomic<std::uint32_t> head_{}, tail_{};
};
} // namespace roller

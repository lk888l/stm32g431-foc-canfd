#pragma once
#include "co_transport.h"
#include "roller/core/channels.hpp"
#include "roller/core/module.hpp"
#include "roller/core/storage.hpp"
#include "roller/drivers/adc_frame.hpp"
#include "roller/drivers/current_zero.hpp"
#include "roller/drivers/mt6701.hpp"
#include "ssi_dma.hpp"
#include <atomic>
#include <expected>
namespace roller::platform {
struct HardwareDiagnostics {
    std::uint32_t sequence{}, frames{}, encoder_frames{}, encoder_errors{}, encoder_raw{}, encoder_status{};
    std::uint32_t adc_a{}, adc_b{}, adc_c{}, adc_bus{}, adc_ntc{}, current_mask{}, adc_errors{},
        missed_frames{};
    float angle{}, bus{}, vdda{}, temperature{}, offset_a{}, offset_b{}, offset_c{};
    std::uint32_t offsets_valid{}, driver_awake{}, no_motion{}, pwm_deferred{}, warnings{}, can_loopback{};
    std::uint32_t zero_state{}, zero_reason{}, zero_span{}, zero_elapsed{};
};
class Board final : public Module {
  public:
    explicit Board(Channels& channels) noexcept : channels_(channels) {}
    std::string_view name() const noexcept override {
        return "stm32-board-v2";
    }
    Result start_sampling() noexcept;
    void stop_sampling() noexcept;
    Result finish_zero_sampling() noexcept;
    const drive::Sample& sample() const noexcept {
        return prepared_sample_;
    }
#ifdef ROLLER_BENCH
    const auto& sampled_duty() const noexcept {
        return sampled_duty_;
    }
    const auto& sampled_ranks() const noexcept {
        return sampled_ranks_;
    }
#endif
    bool begin_sample(unsigned half) noexcept;
    void encoder_trigger() noexcept;
    void apply(drive::Output output) noexcept;
    static void gate_off() noexcept;
    RollerCanTransport can_transport() noexcept;
    bool receive(RollerCanFrame& frame) noexcept {
        return can_rx_.pop(frame);
    }
    void can_irq() noexcept;
    bool sampling() const noexcept {
        return sampling_.load(std::memory_order_acquire);
    }

  private:
    Result on_start() noexcept override;
    Result on_stop() noexcept override;
    static void encoder_complete(std::uint32_t frame, bool ok) noexcept;
    void preload_duty() noexcept;
    void housekeeping() noexcept;
    void current_sample(const drivers::AdcFrame& frame, const std::array<std::uint16_t, 3>& duty) noexcept;
    static Board* encoder_owner_;
    SsiDma encoder_;
    alignas(4) std::array<std::uint32_t, 2 * drivers::AdcRanks{}.size()> adc_dma_{};
    drive::Sample prepared_sample_{};
    bool encoder_ok_{};
    std::uint16_t encoder_counts_{};
    bool housekeeping_pending_{};
    Channels& channels_;
    // The SWD transport has its own mailbox. No physical CAN RX traffic
    // competes with the capture buffer in a Bench image.
#ifdef ROLLER_BENCH
    SpscQueue<RollerCanFrame, 2> can_rx_;
#else
    SpscQueue<RollerCanFrame, 32> can_rx_;
#endif
    std::atomic<bool> sampling_{};
    enum class AdcPhase { zero, switch_pending, running };
    std::atomic<AdcPhase> adc_phase_{AdcPhase::running};
    std::atomic<std::uint32_t> rx_errors_{};
    float vdda_{3.3F}, temperature_{25};
    drivers::CurrentZero current_zero_{};
    drivers::WakeZero wake_zero_{};
    bool duty_pending_{}, enable_pending_{}, driver_settled_{}, request_pending_{};
    volatile std::uint32_t pwm_period_{};
    std::uint32_t sampled_period_{};
    std::array<std::uint16_t, 3> active_duty_{}, pending_duty_{}, requested_duty_{};
#ifdef ROLLER_BENCH
    std::array<std::uint16_t, 3> sampled_duty_{};
    drivers::AdcRanks sampled_ranks_{};
#endif
    std::uint32_t housekeeping_ticks_{}, housekeeping_started_{}, wake_cycles_{};
    std::uint16_t bus_off_ticks_{};
    std::uint32_t synchronous_tx_mask_{};
};
class FlashStore final : public ParameterStore {
  public:
    explicit FlashStore(Board& board) noexcept : board_(board) {}
    bool read(std::span<std::byte> data) noexcept override;
    bool write(std::span<const std::byte> data) noexcept override;

  private:
    Board& board_;
};
} // namespace roller::platform
extern "C" {
extern volatile roller::platform::HardwareDiagnostics roller_hardware;
extern roller::platform::HardwareDiagnostics roller_hardware_snapshot;
extern volatile std::uint32_t roller_hardware_request, roller_hardware_ack;
}

#pragma once
#include "roller/core/spsc_queue.hpp"
#include "roller/drive/controller.hpp"
#include <atomic>
namespace roller {
struct Channels {
    SpscQueue<drive::ValidatedCommand, 4> commands;
    SpscQueue<drive::Telemetry, 4> telemetry;
    // Rare, immutable transfer at successful calibration only. Keep the
    // table out of every 20 kHz telemetry update and the 1 kHz queue.
    SpscQueue<control::EncoderTable, 2> encoder_tables;
    std::atomic<std::uint32_t> asynchronous_fault{}, communication_errors{};
    std::atomic<std::uint32_t> sample_count{}, can_task_ticks{}, isr_max_cycles{};
    std::atomic<std::uint32_t> sampling_epoch{};
    std::atomic<bool> inhibit{true};
};
} // namespace roller

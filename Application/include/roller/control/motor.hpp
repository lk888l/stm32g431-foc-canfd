#pragma once
#include <cstdint>

namespace roller::control {
// Dongxingwei G2208, 100T, 120 KV, 12 slots and 14 poles, star connected.
// The controller uses line current and phase-to-neutral voltage (peak dq).
inline constexpr std::uint32_t motor_model = 0x2208;
inline constexpr std::uint16_t motor_pole_pairs = 7;
inline constexpr float motor_resistance = 8.6F; // effective phase resistance in the drive model
inline constexpr float motor_inductance = 0.0015F;
inline constexpr float motor_back_emf = 0.044F;        // V per mechanical rad/s
inline constexpr float motor_torque_constant = 0.066F; // Nm/A, electromagnetic estimate
inline constexpr float motor_rated_current = 0.8F;
inline constexpr float motor_max_bus = 24.0F;
inline constexpr float calibration_current = 0.28F;
inline constexpr float calibration_voltage = 1.8F;
inline constexpr float current_bandwidth = 800.0F;
} // namespace roller::control

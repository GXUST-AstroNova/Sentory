#pragma once

#include <array>
#include <optional>

namespace imu_bias {
using GyroBias = std::array<float, 3>; // Sensor axes, rad/s.
inline constexpr float max_stationary_gyro_rad_s = 0.15f;

[[nodiscard]] std::optional<GyroBias> Load();
[[nodiscard]] bool Save(const GyroBias& bias);
}

#include "ImuCalibrationApp.hpp"

#include "BoardConfig/ImuBiasStore.hpp"
#include "bmi088.h"
#include <array>
#include <cstdint>

namespace ImuCalibrationApp {
namespace {
constexpr std::uint32_t calibration_ms = 10U * 60U * 1000U;
constexpr std::uint32_t max_sample_gap_ms = 20U;
constexpr float gravity_m_s2 = 9.80665f;
constexpr float max_gravity_error_m_s2 = 0.7f;
constexpr float max_accel_change_m_s2 = 0.5f;

Bmi088& imu() {
    static Bmi088 sensor{&hspi2};
    return sensor;
}

Status status = Status::Failed;
std::uint32_t last_request_ms{};
std::uint32_t first_sample_ms{};
std::uint32_t last_sample_ms{};
std::uint32_t sample_count{};
std::array<float, 3> reference_accel{};
std::array<double, 3> gyro_sum{};

float normSquared(const std::array<float, 3>& value) {
    return value[0] * value[0] + value[1] * value[1] + value[2] * value[2];
}

void resetWindow() {
    status = Status::Waiting;
    sample_count = 0;
    gyro_sum = {};
}

void collect(const ImuFeedback& sample) {
    constexpr float gyro_limit = imu_bias::max_stationary_gyro_rad_s;
    constexpr float min_accel = gravity_m_s2 - max_gravity_error_m_s2;
    constexpr float max_accel = gravity_m_s2 + max_gravity_error_m_s2;
    const float gyro_sq = normSquared(sample.gyro_rad_s);
    const float accel_sq = normSquared(sample.accel_m_s2);
    if (!sample.valid || !(gyro_sq <= gyro_limit * gyro_limit) ||
        !(accel_sq >= min_accel * min_accel && accel_sq <= max_accel * max_accel)) {
        resetWindow();
        return;
    }

    const auto sample_ms = sample.sample_time_ms;
    if (sample_count != 0) {
        const auto gap_ms = sample_ms - last_sample_ms;
        std::array<float, 3> accel_change{};
        for (std::size_t axis = 0; axis < accel_change.size(); ++axis) {
            accel_change[axis] = sample.accel_m_s2[axis] - reference_accel[axis];
        }
        if (gap_ms == 0 || gap_ms > max_sample_gap_ms ||
            normSquared(accel_change) > max_accel_change_m_s2 * max_accel_change_m_s2) {
            resetWindow();
            return;
        }
    } else {
        first_sample_ms = sample_ms;
        reference_accel = sample.accel_m_s2;
        status = Status::Collecting;
    }

    last_sample_ms = sample_ms;
    ++sample_count;
    for (std::size_t axis = 0; axis < gyro_sum.size(); ++axis) {
        gyro_sum[axis] += sample.gyro_rad_s[axis];
    }
    if (sample_ms - first_sample_ms < calibration_ms) return;

    imu_bias::GyroBias bias{};
    for (std::size_t axis = 0; axis < bias.size(); ++axis) {
        bias[axis] = static_cast<float>(gyro_sum[axis] / sample_count);
    }
    status = imu_bias::Save(bias) ? Status::Saved : Status::Failed;
}
}

Status Init() {
    if (!imu().init()) return status = Status::Failed;
    resetWindow();
    last_request_ms = HAL_GetTick() - 1U;
    return status;
}

Status Loop() {
    if (status == Status::Saved || status == Status::Failed) return status;

    switch (imu().process()) {
    case ProcessResult::Updated:
        collect(imu().feedback());
        if (status == Status::Saved || status == Status::Failed) return status;
        break;
    case ProcessResult::Error:
        resetWindow();
        break;
    case ProcessResult::Pending:
        break;
    }

    const auto now_ms = HAL_GetTick();
    if (sample_count != 0 && now_ms - last_sample_ms > max_sample_gap_ms) resetWindow();
    if (now_ms != last_request_ms) {
        last_request_ms = now_ms;
        if (imu().start() == StartResult::Error) resetWindow();
    }
    return status;
}
}

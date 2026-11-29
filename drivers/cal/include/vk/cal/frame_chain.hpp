// SPDX-License-Identifier: GPL-3.0-or-later
// Board-frame calibration and fine trim rotation (ADR-0030):
//
//   sensor -> mounting rotation -> SENS_BOARD_ROT -> board frame
//          -> y_cal = S * (y_raw - b)
//          -> SENS_TRIM_{ROLL,PITCH,YAW} (deg) -> body frame
#pragma once

#include <vk/estimation/math/quaternion.hpp>
#include <vk/estimation/math/vector3.hpp>

#include <array>
#include <numbers>

namespace vk::drivers::cal {

struct AxisCalibration {
    std::array<float, 3> offset{0.0F, 0.0F, 0.0F};
    std::array<float, 3> scale{1.0F, 1.0F, 1.0F};
};

struct TrimDeg {
    float roll = 0.0F;
    float pitch = 0.0F;
    float yaw = 0.0F;
};

[[nodiscard]] inline std::array<float, 3> apply_trim(const std::array<float, 3>& board, const TrimDeg& trim)
{
    if (trim.roll == 0.0F && trim.pitch == 0.0F && trim.yaw == 0.0F) {
        return board;
    }
    constexpr float deg_to_rad = std::numbers::pi_v<float> / 180.0F;
    const auto q = estimation::Quaternion::from_euler(
        {.roll = trim.roll * deg_to_rad, .pitch = trim.pitch * deg_to_rad, .yaw = trim.yaw * deg_to_rad});
    return q.rotate(estimation::Vector3::from(board)).array();
}

// Applies board-frame calibration `S * (y_raw - b)` and then the fine trim
// rotation from board frame to body frame.
[[nodiscard]] inline std::array<float, 3> to_body_frame(const std::array<float, 3>& board_sample,
                                                        const AxisCalibration& axis, const TrimDeg& trim)
{
    const std::array<float, 3> calibrated{
        (board_sample[0] - axis.offset[0]) * axis.scale[0],
        (board_sample[1] - axis.offset[1]) * axis.scale[1],
        (board_sample[2] - axis.offset[2]) * axis.scale[2],
    };
    return apply_trim(calibrated, trim);
}

}  // namespace vk::drivers::cal

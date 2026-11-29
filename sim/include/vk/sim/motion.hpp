// SPDX-License-Identifier: GPL-3.0-or-later
// Scripted motion of SITL's simulated IMU, with its true attitude (ADR-0018).
//
// A profile is a few segments of constant body rate, plus linear
// acceleration bursts, starting once the estimator has had time to align. The
// truth at any instant follows in closed form, so the simulated IMU and the
// ground truth topic agree exactly. Frames: body x forward, y right, z down;
// level frame north-east-down.
#pragma once

#include <vk/estimation/math/quaternion.hpp>
#include <vk/estimation/math/vector3.hpp>
#include <vk/sim/icm20948.hpp>

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string_view>

namespace vk::sim {

enum class MotionProfile : std::uint8_t {
    Still,       // level, at rest
    StillPoses,  // stationary attitude commanded at runtime
    Tilt,        // 20 deg of roll, then 20 deg of pitch
    Rotate,      // 90 deg turns about x, y and z in turn, at 45 deg/s
    Shake,       // level, with 6 m/s^2 bursts forward
};

std::optional<MotionProfile> motion_profile(std::string_view name);

struct MotionState {
    estimation::Quaternion attitude;         // body to level frame
    estimation::Vector3 rate;                // body rate [rad/s]
    estimation::Vector3 linear_acceleration; // in the body frame [m/s^2]
};

// Earth field in NED and board-frame distortions for the simulated magnetometer.
struct MagConfig {
    std::array<float, 3> offset{0.0F, 0.0F, 0.0F};
    std::array<float, 3> scale{1.0F, 1.0F, 1.0F};
    estimation::Vector3 earth_field{30.0F, 0.0F, 30.0F};
};

// Board-frame errors and mounting tilt for the simulated IMU and magnetometer.
struct ImuConfig {
    std::array<float, 3> accel_offset{0.0F, 0.0F, 0.0F};
    std::array<float, 3> accel_scale{1.0F, 1.0F, 1.0F};
    std::array<float, 3> gyro_offset{0.0F, 0.0F, 0.0F};
    // Small mounting rotation from board to body frame: roll, pitch, yaw [deg].
    std::array<float, 3> board_tilt_deg{0.0F, 0.0F, 0.0F};
};

// The truth `t_us` microseconds after boot.
MotionState motion_at(MotionProfile profile, std::uint64_t t_us);

// Drives `imu` from body-frame specific force and angular rate, applying board
// tilt, board-frame scale/offset errors, and the body-to-sensor frame flip.
void apply_imu_outputs(Icm20948& imu, const estimation::Vector3& accel_body,
                       const estimation::Vector3& gyro_body, const estimation::Vector3& gyro_bias,
                       const ImuConfig& config);

// Rotates a NED Earth field into the board frame (via body attitude and board
// tilt), applies magnetometer scale and offset, and converts to sensor frame.
std::array<float, 3> distorted_mag_field(const estimation::Quaternion& attitude, const MagConfig& mag,
                                         const ImuConfig& imu_config);

// Drives a simulated ICM20948 from a profile: the gyro reads the true rate
// plus a constant bias, the accelerometer the specific force of the true
// attitude plus the linear acceleration, both rotated into the board frame with
// configured errors, then converted to the sensor frame (x forward, y left, z up).
// The magnetometer field is the NED Earth field rotated by the true attitude and
// board tilt into the board frame, scaled, offset, and rotated into the sensor frame.
class MotionImu final : public Icm20948::OutputSource {
public:
    using Clock = std::uint64_t (*)() noexcept;

    MotionImu(MotionProfile profile, const estimation::Vector3& gyro_bias, Clock clock,
              const MagConfig& mag = {}, const ImuConfig& imu_config = {})
        : profile_(profile), gyro_bias_(gyro_bias), clock_(clock), mag_(mag), imu_config_(imu_config)
    {
    }

    MotionImu(const MotionImu&) = delete;
    MotionImu& operator=(const MotionImu&) = delete;
    MotionImu(MotionImu&&) = delete;
    MotionImu& operator=(MotionImu&&) = delete;
    ~MotionImu() = default;

    void update(Icm20948& imu) override;
    std::optional<std::array<float, 3>> field_at(std::uint64_t time_us) override;

    void set_mag_config(const MagConfig& mag) { mag_ = mag; }
    void set_imu_config(const ImuConfig& imu_config) { imu_config_ = imu_config; }
    void set_gyro_bias(const estimation::Vector3& gyro_bias) { gyro_bias_ = gyro_bias; }
    void set_still_pose(float roll_deg, float pitch_deg, float yaw_deg);

    [[nodiscard]] MotionState state_at(std::uint64_t time_us) const;
    [[nodiscard]] MotionProfile profile() const { return profile_; }

private:
    MotionProfile profile_;
    estimation::Vector3 gyro_bias_;
    Clock clock_;
    MagConfig mag_{};
    ImuConfig imu_config_{};
    mutable std::mutex pose_mutex_;
    estimation::Quaternion still_pose_{estimation::Quaternion::identity()};
};

}  // namespace vk::sim

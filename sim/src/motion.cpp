// SPDX-License-Identifier: GPL-3.0-or-later
#include <vk/sim/motion.hpp>

#include <vk/estimation/models/accelerometer_model.hpp>

#include <array>
#include <cstddef>
#include <numbers>
#include <span>

namespace vk::sim {
namespace {

using estimation::Quaternion;
using estimation::Vector3;

constexpr float deg = std::numbers::pi_v<float> / 180.0F;

// Constant body rate from `start` to `end` seconds after boot.
struct Segment {
    float start;
    float end;
    Vector3 rate;  // [rad/s]
};

// Motion starts at 3 s, after the estimator's 1 s alignment and some margin.
constexpr std::array<Segment, 2> tilt{{
    {.start = 3.0F, .end = 4.0F, .rate = {20.0F * deg, 0.0F, 0.0F}},
    {.start = 6.0F, .end = 7.0F, .rate = {0.0F, 20.0F * deg, 0.0F}},
}};

constexpr std::array<Segment, 3> rotate{{
    {.start = 3.0F, .end = 5.0F, .rate = {45.0F * deg, 0.0F, 0.0F}},
    {.start = 5.5F, .end = 7.5F, .rate = {0.0F, 45.0F * deg, 0.0F}},
    {.start = 8.0F, .end = 10.0F, .rate = {0.0F, 0.0F, 45.0F * deg}},
}};

std::span<const Segment> segments(MotionProfile profile)
{
    switch (profile) {
    case MotionProfile::Tilt:
        return tilt;
    case MotionProfile::Rotate:
        return rotate;
    case MotionProfile::Still:
    case MotionProfile::StillPoses:
    case MotionProfile::Shake:
        break;
    }
    return {};
}

Quaternion board_to_body_rotation(const ImuConfig& config)
{
    return Quaternion::from_euler({
        .roll = config.board_tilt_deg[0] * deg,
        .pitch = config.board_tilt_deg[1] * deg,
        .yaw = config.board_tilt_deg[2] * deg,
    });
}

// Shake: 0.5 s bursts every 1.5 s from 3 s to 10 s.
Vector3 shake_acceleration(float t)
{
    if (t < 3.0F || t >= 10.0F) {
        return {};
    }
    const float phase = (t - 3.0F) - 1.5F * static_cast<float>(static_cast<int>((t - 3.0F) / 1.5F));
    return phase < 0.5F ? Vector3{6.0F, 0.0F, 0.0F} : Vector3{};
}

}  // namespace

std::optional<MotionProfile> motion_profile(std::string_view name)
{
    if (name == "still") {
        return MotionProfile::Still;
    }
    if (name == "still_poses") {
        return MotionProfile::StillPoses;
    }
    if (name == "tilt") {
        return MotionProfile::Tilt;
    }
    if (name == "rotate") {
        return MotionProfile::Rotate;
    }
    if (name == "shake") {
        return MotionProfile::Shake;
    }
    return std::nullopt;
}

MotionState motion_at(MotionProfile profile, std::uint64_t t_us)
{
    const float t = static_cast<float>(t_us) * 1e-6F;
    MotionState state;
    for (const Segment& segment : segments(profile)) {
        if (t <= segment.start) {
            break;
        }
        const float until = t < segment.end ? t : segment.end;
        state.attitude = state.attitude * Quaternion::from_rotation_vector(segment.rate * (until - segment.start));
        if (t < segment.end) {
            state.rate = segment.rate;
        }
    }
    if (profile == MotionProfile::Shake) {
        state.linear_acceleration = shake_acceleration(t);
    }
    state.attitude = state.attitude.normalized();
    return state;
}

void apply_imu_outputs(Icm20948& imu, const estimation::Vector3& accel_body,
                       const estimation::Vector3& gyro_body, const estimation::Vector3& gyro_bias,
                       const ImuConfig& config)
{
    const Quaternion board_to_body = board_to_body_rotation(config);
    const Vector3 accel_board = board_to_body.inverse_rotate(accel_body);
    const Vector3 gyro_board = board_to_body.inverse_rotate(gyro_body);
    const Vector3 accel_err{
        accel_board.x * config.accel_scale[0] + config.accel_offset[0],
        accel_board.y * config.accel_scale[1] + config.accel_offset[1],
        accel_board.z * config.accel_scale[2] + config.accel_offset[2],
    };
    const Vector3 gyro_err = gyro_board + gyro_bias +
                             Vector3{config.gyro_offset[0], config.gyro_offset[1], config.gyro_offset[2]};
    // Board/body (x forward, y right, z down) to sensor (x forward, y left, z up).
    imu.set_gyro({gyro_err.x, -gyro_err.y, -gyro_err.z});
    imu.set_accel({accel_err.x, -accel_err.y, -accel_err.z});
}

std::array<float, 3> distorted_mag_field(const estimation::Quaternion& attitude, const MagConfig& mag,
                                         const ImuConfig& imu_config)
{
    const Vector3 body_field = attitude.inverse_rotate(mag.earth_field);
    const Vector3 board_field = board_to_body_rotation(imu_config).inverse_rotate(body_field);
    const Vector3 distorted{
        board_field.x * mag.scale[0] + mag.offset[0],
        board_field.y * mag.scale[1] + mag.offset[1],
        board_field.z * mag.scale[2] + mag.offset[2],
    };
    return std::array<float, 3>{distorted.x, -distorted.y, -distorted.z};
}

void MotionImu::set_still_pose(float roll_deg, float pitch_deg, float yaw_deg)
{
    const Quaternion pose = Quaternion::from_euler({
        .roll = roll_deg * deg,
        .pitch = pitch_deg * deg,
        .yaw = yaw_deg * deg,
    }).normalized();
    const std::scoped_lock lock(pose_mutex_);
    still_pose_ = pose;
}

MotionState MotionImu::state_at(std::uint64_t time_us) const
{
    if (profile_ == MotionProfile::StillPoses) {
        const std::scoped_lock lock(pose_mutex_);
        return {.attitude = still_pose_, .rate = {}, .linear_acceleration = {}};
    }
    return motion_at(profile_, time_us);
}

void MotionImu::update(Icm20948& imu)
{
    const MotionState truth = state_at(clock_());
    const Vector3 accel = estimation::AccelerometerModel::predict(truth.attitude) + truth.linear_acceleration;
    apply_imu_outputs(imu, accel, truth.rate, gyro_bias_, imu_config_);
}

std::optional<std::array<float, 3>> MotionImu::field_at(std::uint64_t time_us)
{
    const MotionState truth = state_at(time_us);
    return distorted_mag_field(truth.attitude, mag_, imu_config_);
}

}  // namespace vk::sim

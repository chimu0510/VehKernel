// SPDX-License-Identifier: GPL-3.0-or-later
// Calibration fingerprint verification against drivers/cal/fingerprint_vectors.toml
// and commander arming check integration (ADR-0030, spec 0019).
#include <vk/commander/commander_task.hpp>
#include <vk/core/bus.hpp>
#include <vk/core/calibration_fingerprint.hpp>
#include <vk/core/parameters.hpp>
#include <vk/core/vehicle_control.hpp>
#include <vk/core/work_queue.hpp>
#include <vk/msg/arming_checks.hpp>
#include <vk/msg/imu_sample.hpp>
#include <vk/msg/parameter_update.hpp>
#include <vk/msg/vehicle_command.hpp>
#include <vk/msg/vehicle_command_ack.hpp>
#include <vk/params/params.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

struct VectorCase {
    std::string name;
    std::string step;
    std::int32_t expected = 0;
    std::optional<std::int32_t> differs_from;
    std::vector<std::int32_t> upstream;
    std::vector<vk::core::FingerprintParam> params;
};

std::string trim(std::string_view s)
{
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = s.find_last_not_of(" \t\r\n");
    return std::string{s.substr(first, last - first + 1)};
}

std::vector<VectorCase> load_vectors(const std::string& path)
{
    std::ifstream in(path);
    EXPECT_TRUE(in.is_open()) << "cannot open " << path;
    std::vector<VectorCase> out;
    enum class Section : std::uint8_t { Root, IntParams, FloatParams };
    Section section = Section::Root;
    std::string line;
    while (std::getline(in, line)) {
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line = line.substr(0, comment);
        }
        line = trim(line);
        if (line.empty()) {
            continue;
        }
        if (line == "[[vector]]") {
            out.emplace_back();
            section = Section::Root;
            continue;
        }
        if (line == "[vector.int_params]") {
            section = Section::IntParams;
            continue;
        }
        if (line == "[vector.float_params]") {
            section = Section::FloatParams;
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos || out.empty()) {
            continue;
        }
        const std::string key = trim(line.substr(0, eq));
        std::string val = trim(line.substr(eq + 1));
        auto& cur = out.back();
        if (section == Section::Root) {
            if (key == "name" || key == "step") {
                if (val.size() >= 2 && val.front() == '"' && val.back() == '"') {
                    val = val.substr(1, val.size() - 2);
                }
                if (key == "name") {
                    cur.name = val;
                } else {
                    cur.step = val;
                }
            } else if (key == "expected") {
                cur.expected = std::stoi(val);
            } else if (key == "differs_from") {
                cur.differs_from = std::stoi(val);
            } else if (key == "upstream") {
                if (val.size() >= 2 && val.front() == '[' && val.back() == ']') {
                    std::istringstream ss(val.substr(1, val.size() - 2));
                    std::string item;
                    while (std::getline(ss, item, ',')) {
                        item = trim(item);
                        if (!item.empty()) {
                            cur.upstream.push_back(std::stoi(item));
                        }
                    }
                }
            }
        } else if (section == Section::IntParams) {
            cur.params.push_back(vk::core::FingerprintParam::from_int(key, std::stoi(val)));
        } else if (section == Section::FloatParams) {
            cur.params.push_back(vk::core::FingerprintParam::from_float(key, std::stof(val)));
        }
    }
    return out;
}

template <std::size_t N>
std::int32_t eval_dynamic(const std::vector<vk::core::FingerprintParam>& params,
                          const std::vector<std::int32_t>& upstream)
{
    std::array<vk::core::FingerprintParam, N> arr{};
    for (std::size_t i = 0; i < N; ++i) {
        arr[i] = params[i];
    }
    return vk::core::compute_fingerprint(arr, upstream);
}

std::int32_t eval_vector(const VectorCase& v)
{
    if (v.step == "CAL_GYR_FP") {
        EXPECT_EQ(v.params.size(), 4U);
        return eval_dynamic<4>(v.params, v.upstream);
    }
    if (v.step == "CAL_ACC_FP" || v.step == "CAL_MAG_FP") {
        EXPECT_EQ(v.params.size(), 7U);
        return eval_dynamic<7>(v.params, v.upstream);
    }
    if (v.step == "CAL_TRIM_FP") {
        EXPECT_EQ(v.params.size(), 3U);
        return eval_dynamic<3>(v.params, v.upstream);
    }
    if (v.step == "CAL_MOT_FP") {
        EXPECT_EQ(v.params.size(), 17U);
        return eval_dynamic<17>(v.params, v.upstream);
    }
    if (v.step == "CAL_RC_FP") {
        EXPECT_EQ(v.params.size(), 18U);
        return eval_dynamic<18>(v.params, v.upstream);
    }
    ADD_FAILURE() << "unknown step " << v.step;
    return 0;
}

TEST(CalibrationFingerprintTest, SharedTestVectorsMatch)
{
    const auto vectors = load_vectors(VK_CAL_VECTORS_FILE);
    ASSERT_EQ(vectors.size(), 14U);
    for (const auto& v : vectors) {
        const std::int32_t actual = eval_vector(v);
        EXPECT_EQ(actual, v.expected) << "vector=" << v.name;
        if (v.differs_from) {
            EXPECT_NE(actual, *v.differs_from) << "vector=" << v.name;
        }
    }
}

std::uint64_t fake_now = 1'000'000;
std::uint64_t fake_clock() noexcept
{
    return fake_now;
}

TEST(CalibrationFingerprintTest, CommanderTaskEnforcesAndRecomputesOnParameterUpdate)
{
    using vk::commander::CommanderTask;
    using vk::core::ArmingResult;
    using vk::core::Command;
    using vk::core::Mode;
    using vk::core::param_hash;
    namespace arm_checks = vk::core::arm_checks;

    fake_now = 1'000'000;
    vk::params::com.arm_check = static_cast<std::int32_t>(
        arm_checks::cal_imu | arm_checks::cal_mag | arm_checks::cal_mot | arm_checks::cal_rc);
    vk::params::ekf.mag_type = 2;  // HEADING: CAL_MAG applies
    vk::params::cal.gyr_fp = 0;
    vk::params::cal.acc_fp = 0;
    vk::params::cal.trim_fp = 0;
    vk::params::cal.mag_fp = 0;
    vk::params::cal.mot_fp = 0;
    vk::params::cal.rc_fp = 0;

    vk::core::WorkQueue queue{"wq:cal_test", 1, &fake_clock};
    CommanderTask task{{.interval_us = 5'000, .actuators_started = true}, queue};
    task.start();

    vk::core::Publication<vk::msg::ImuSample> imu{0};
    vk::core::Publication<vk::msg::ParameterUpdate> param_pub{0};
    vk::core::Publication<vk::msg::VehicleCommand> cmd_pub{0};
    vk::core::Subscription<vk::msg::VehicleCommandAck> ack_sub{0};
    vk::core::Subscription<vk::msg::ArmingChecks> checks_sub{0};

    imu.publish(vk::msg::ImuSample{.timestamp = fake_now});
    cmd_pub.publish({.timestamp = fake_now,
                     .source = 0,
                     .sequence = 1,
                     .command = static_cast<std::uint8_t>(Command::Mode),
                     .argument = static_cast<std::uint8_t>(Mode::Companion)});
    fake_now += 5'000;
    queue.process();

    // Arming fails CAL_IMU when fingerprints are 0.
    cmd_pub.publish({.timestamp = fake_now,
                     .source = 0,
                     .sequence = 2,
                     .command = static_cast<std::uint8_t>(Command::Arm),
                     .argument = 1});
    fake_now += 5'000;
    queue.process();
    vk::msg::VehicleCommandAck ack{};
    while (ack_sub.copy(ack)) {
    }
    EXPECT_EQ(ack.result, static_cast<std::uint8_t>(ArmingResult::ImuNotCalibrated));

    // Set valid default fingerprints from the shared test vectors.
    vk::params::cal.gyr_fp = 181923082;
    vk::params::cal.acc_fp = 477240214;
    vk::params::cal.mag_fp = 360923442;
    vk::params::cal.trim_fp = 1238407749;
    vk::params::cal.mot_fp = 2068661383;
    vk::params::cal.rc_fp = 2121865231;
    fake_now += 5'000;
    queue.process();

    cmd_pub.publish({.timestamp = fake_now,
                     .source = 0,
                     .sequence = 3,
                     .command = static_cast<std::uint8_t>(Command::Arm),
                     .argument = 1});
    fake_now += 5'000;
    queue.process();
    while (ack_sub.copy(ack)) {
    }
    EXPECT_EQ(ack.result, static_cast<std::uint8_t>(ArmingResult::Ok));
    EXPECT_TRUE(ack.armed);

    // Disarm, then tamper with CAL_ACC_XOFF and publish parameter_update.
    cmd_pub.publish({.timestamp = fake_now,
                     .source = 0,
                     .sequence = 4,
                     .command = static_cast<std::uint8_t>(Command::Arm),
                     .argument = 0});
    fake_now += 5'000;
    queue.process();

    vk::params::cal.acc_xoff = 0.25F;
    param_pub.publish({.timestamp = fake_now, .name_hash = param_hash("CAL_ACC_XOFF"), .change_count = 1});
    fake_now += 5'000;
    queue.process();

    vk::msg::ArmingChecks checks{};
    while (checks_sub.copy(checks)) {
    }
    EXPECT_NE(checks.failing & (1U << static_cast<std::uint8_t>(ArmingResult::ImuNotCalibrated)), 0U);
    EXPECT_NE(checks.failing & (1U << static_cast<std::uint8_t>(ArmingResult::MotNotCalibrated)), 0U);

    // EKF_MAG_TYPE == OFF skips CAL_MAG.
    vk::params::ekf.mag_type = 1;
    vk::params::cal.mag_fp = 0;
    fake_now += 5'000;
    queue.process();
    while (checks_sub.copy(checks)) {
    }
    EXPECT_NE(checks.skipped & (1U << static_cast<std::uint8_t>(ArmingResult::MagNotCalibrated)), 0U);
    EXPECT_EQ(checks.failing & (1U << static_cast<std::uint8_t>(ArmingResult::MagNotCalibrated)), 0U);
}

TEST(CalibrationArmingTest, TestModeSkipsCalMotCheckSoMotorIdCanRun)
{
    vk::commander::Commander commander;
    vk::commander::Inputs inputs{};
    inputs.board_verified = true;
    inputs.actuator_power = true;
    inputs.actuators_started = true;
    inputs.cal_imu_valid = true;
    inputs.cal_mag_valid = true;
    inputs.cal_mot_valid = false;
    inputs.cal_rc_valid = true;

    vk::commander::Settings settings{};
    settings.arm_check = vk::core::arm_checks::all;

    commander.update(1'000'000, inputs, settings);
    commander.update(2'000'000, inputs, settings);
    ASSERT_EQ(commander.request_mode(2'000'000, 0, vk::core::Mode::Companion), vk::core::ModeResult::Ok);
    EXPECT_EQ(commander.request_arming(2'000'000, 0, true), vk::core::ArmingResult::MotNotCalibrated);

    ASSERT_EQ(commander.request_mode(2'010'000, 0, vk::core::Mode::Test), vk::core::ModeResult::Ok);
    const auto checks = commander.evaluate_arming(2'010'000, 0);
    EXPECT_NE(checks.skipped & (1U << static_cast<std::uint8_t>(vk::core::ArmingResult::MotNotCalibrated)), 0U);
    EXPECT_EQ(checks.failing & (1U << static_cast<std::uint8_t>(vk::core::ArmingResult::MotNotCalibrated)), 0U);
    EXPECT_EQ(commander.request_arming(2'010'000, 0, true), vk::core::ArmingResult::Ok);
}

}  // namespace

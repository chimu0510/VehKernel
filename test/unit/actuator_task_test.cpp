// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests for ActuatorTask open-loop actuator_pulse (ADR-0005, ADR-0013,
// ADR-0030, spec 0019): arbitration refusals, duty/duration clamps,
// single-output isolation, duplicate sequence suppression, and cutoffs.
#include <vk/actuators/actuator_task.hpp>
#include <vk/core/bus.hpp>
#include <vk/core/vehicle_control.hpp>
#include <vk/core/work_queue.hpp>
#include <vk/hal/actuator.hpp>
#include <vk/msg/actuator_outputs.hpp>
#include <vk/msg/actuator_pulse.hpp>
#include <vk/msg/arming_state.hpp>
#include <vk/msg/vehicle_status.hpp>
#include <vk/params/params.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace {

using vk::actuators::ActuatorTask;
using vk::core::Mode;

constexpr std::uint32_t interval_us = 5'000;
constexpr vk::core::ControlSource link0 = 0;

std::uint64_t fake_now = 0;

std::uint64_t fake_clock() noexcept
{
    return fake_now;
}

class FakePwm final : public vk::hal::PwmOutput {
public:
    bool set_frequency(std::uint32_t /*hz*/) override { return true; }
    void set_duty(float value) override { duty = value; }
    float duty = 0.0F;
};

class FakeDir final : public vk::hal::DirectionLines {
public:
    void set(bool i1, bool i2) override
    {
        in1 = i1;
        in2 = i2;
    }
    bool in1 = false;
    bool in2 = false;
};

class FakeEncoder final : public vk::hal::QuadratureEncoder {
public:
    [[nodiscard]] std::uint16_t count() const override { return 0; }
};

class ActuatorTaskPulseTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        fake_now = 1'000'000;
        saved_out_max_ = vk::params::mot.out_max;
        vk::params::mot.out_max = 0.30F;
        for (std::size_t i = 0; i < 4; ++i) {
            channels_[i] = {.pwm = &pwms_[i], .direction = &dirs_[i], .encoder = &encoders_[i]};
        }
        task_.emplace(ActuatorTask::Config{.interval_us = interval_us, .channels = channels_}, queue_);
        task_->start();
        set_state(Mode::Standby, vk::core::no_source, false, false);
        step(interval_us);
    }

    void TearDown() override
    {
        vk::params::mot.out_max = saved_out_max_;
    }

    void set_state(Mode mode, vk::core::ControlSource source, bool armed, bool estop)
    {
        status_pub_.publish({.timestamp = fake_now,
                             .mode = static_cast<std::uint8_t>(mode),
                             .armed = armed,
                             .source = source,
                             .emergency_stop = estop});
        arming_pub_.publish({.timestamp = fake_now, .armed = armed});
    }

    void step(std::uint64_t duration_us)
    {
        for (std::uint64_t t = 0; t < duration_us; t += interval_us) {
            fake_now += interval_us;
            queue_.process();
        }
    }

    void send_pulse(std::uint8_t output_index, float duty, std::uint16_t duration_ms, std::uint16_t sequence,
                    vk::core::ControlSource source = link0)
    {
        pulse_pub_.publish({.timestamp = fake_now,
                            .source = source,
                            .output_index = output_index,
                            .duty = duty,
                            .duration_ms = duration_ms,
                            .sequence = sequence});
    }

    [[nodiscard]] vk::msg::ActuatorOutputs latest_outputs()
    {
        vk::msg::ActuatorOutputs out{};
        while (outputs_sub_.copy(out)) {
        }
        return out;
    }

    float saved_out_max_ = 0.30F;
    std::array<FakePwm, 4> pwms_{};
    std::array<FakeDir, 4> dirs_{};
    std::array<FakeEncoder, 4> encoders_{};
    std::array<vk::hal::MotorChannel, 4> channels_{};
    vk::core::WorkQueue queue_{"ctrl", 8, &fake_clock};
    std::optional<ActuatorTask> task_;
    vk::core::Publication<vk::msg::VehicleStatus> status_pub_{0};
    vk::core::Publication<vk::msg::ArmingState> arming_pub_{0};
    vk::core::Publication<vk::msg::ActuatorPulse> pulse_pub_{0};
    vk::core::Subscription<vk::msg::ActuatorOutputs> outputs_sub_{0};
};

TEST_F(ActuatorTaskPulseTest, RefusedOutsideTestOrWrongSourceOrDisarmedOrEstopped)
{
    // Disarmed in TEST.
    set_state(Mode::Test, link0, false, false);
    step(interval_us);
    send_pulse(1, 0.2F, 100, 1);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // Armed in COMPANION.
    set_state(Mode::Companion, link0, true, false);
    step(interval_us);
    send_pulse(1, 0.2F, 100, 2);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // Armed in TEST, wrong source.
    set_state(Mode::Test, link0, true, false);
    step(interval_us);
    send_pulse(1, 0.2F, 100, 3, /*source=*/1);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // Armed in TEST, E-stop engaged.
    set_state(Mode::Test, link0, true, true);
    step(interval_us);
    send_pulse(1, 0.2F, 100, 4);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);
}

TEST_F(ActuatorTaskPulseTest, ClampsDutyAndRejectsInvalidArgs)
{
    set_state(Mode::Test, link0, true, false);
    step(interval_us);

    // Invalid output_index (0 and 5) and NaN/inf duty are rejected.
    send_pulse(0, 0.2F, 100, 1);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    send_pulse(5, 0.2F, 100, 2);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    send_pulse(1, std::numeric_limits<float>::quiet_NaN(), 100, 3);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    send_pulse(1, std::numeric_limits<float>::infinity(), 100, 4);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // Duty clamped to min(MOT_OUT_MAX=0.30, 0.25) = 0.25.
    send_pulse(2, -0.8F, 100, 5);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[1].duty, 0.25F);
    EXPECT_FALSE(dirs_[1].in1);
    EXPECT_TRUE(dirs_[1].in2);
    EXPECT_FLOAT_EQ(latest_outputs().output[1], -0.25F);
    // Single-output isolation: all other outputs forced to 0.0.
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);
    EXPECT_FLOAT_EQ(pwms_[2].duty, 0.0F);
    EXPECT_FLOAT_EQ(pwms_[3].duty, 0.0F);

    step(100'000);
    EXPECT_FLOAT_EQ(pwms_[1].duty, 0.0F);

    // When MOT_OUT_MAX is lower (0.15), clamp to 0.15.
    vk::params::mot.out_max = 0.15F;
    send_pulse(3, 0.25F, 100, 6);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[2].duty, 0.15F);
    EXPECT_TRUE(dirs_[2].in1);
    EXPECT_FALSE(dirs_[2].in2);
}

TEST_F(ActuatorTaskPulseTest, ClampsDurationTo50Through600MsAndSuppressesDuplicates)
{
    set_state(Mode::Test, link0, true, false);
    step(interval_us);

    // 10 ms is clamped up to 50 ms (measured from the cycle the pulse starts).
    send_pulse(1, 0.2F, 10, 10);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.2F);
    step(45'000);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.2F);
    step(interval_us);  // 50 ms elapsed -> off
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // Duplicate sequence 10 is ignored.
    send_pulse(1, 0.2F, 100, 10);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // 1500 ms is clamped down to 600 ms (measured from the cycle the pulse starts).
    send_pulse(4, 0.2F, 1500, 11);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[3].duty, 0.2F);
    step(595'000);
    EXPECT_FLOAT_EQ(pwms_[3].duty, 0.2F);
    step(interval_us);  // 600 ms elapsed -> off
    EXPECT_FLOAT_EQ(pwms_[3].duty, 0.0F);
}

TEST_F(ActuatorTaskPulseTest, ImmediateCutoffOnEstopManualTakeoverModeExitAndDisarm)
{
    // 1. Emergency stop cutoff.
    set_state(Mode::Test, link0, true, false);
    step(interval_us);
    send_pulse(1, 0.2F, 300, 20);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.2F);
    set_state(Mode::Test, link0, true, true);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[0].duty, 0.0F);

    // 2. RC MANUAL takeover cutoff.
    set_state(Mode::Test, link0, true, false);
    step(interval_us);
    send_pulse(2, 0.2F, 300, 21);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[1].duty, 0.2F);
    set_state(Mode::Manual, vk::core::remote_control, true, false);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[1].duty, 0.0F);

    // 3. Mode exit (to STANDBY) cutoff.
    set_state(Mode::Test, link0, true, false);
    step(interval_us);
    send_pulse(3, 0.2F, 300, 22);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[2].duty, 0.2F);
    set_state(Mode::Standby, vk::core::no_source, true, false);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[2].duty, 0.0F);

    // 4. Disarm cutoff.
    set_state(Mode::Test, link0, true, false);
    step(interval_us);
    send_pulse(4, 0.2F, 300, 23);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[3].duty, 0.2F);
    set_state(Mode::Test, link0, false, false);
    step(interval_us);
    EXPECT_FLOAT_EQ(pwms_[3].duty, 0.0F);
}

}  // namespace

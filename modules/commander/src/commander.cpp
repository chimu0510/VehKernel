// SPDX-License-Identifier: GPL-3.0-or-later
#include <vk/commander/commander.hpp>

#include <algorithm>

namespace vk::commander {
namespace {

constexpr std::uint64_t to_us(float seconds)
{
    return static_cast<std::uint64_t>(seconds * 1e6F);
}

}  // namespace

void Commander::update(std::uint64_t now_us, const Inputs& inputs, const Settings& settings)
{
    inputs_ = inputs;
    settings_ = settings;
    state_.board_verified = inputs.board_verified;
    state_.output_watchdog_trips = inputs.output_watchdog_trips;
    state_.reset_report = inputs.reset_report;
    state_.skipped_checks = ~settings.arm_check & core::arm_checks::all;
    track_power(now_us, inputs.actuator_power);
    if (!state_.armed) {
        return;
    }
    if (state_.actuator_power == ActuatorPower::Unpowered && power_checked()) {
        disarm(core::DisarmReason::ActuatorPowerLost);
        return;
    }
    if (state_.emergency_stop && inputs.bringup_running) {
        disarm(core::DisarmReason::BringupAbort);
        return;
    }
    if (state_.emergency_stop && now_us - engaged_at_us_ >= emergency_stop_disarm_us) {
        disarm(core::DisarmReason::EmergencyStop);
        return;
    }
    // The remote control lost in a mode that needs it (spec 0010).
    if (core::mode_rules(state_.mode).needs_remote_control && !inputs.remote_control_connected) {
        disarm(core::DisarmReason::RcLost);
        return;
    }
    const bool setpoint_since_arming = inputs.last_setpoint_us != 0 && inputs.last_setpoint_us >= armed_at_us_;
    // Zero setpoints are activity where the mode says they do not count as idle (COMPANION).
    const bool active_setpoint = !inputs.setpoints_idle || !core::mode_rules(state_.mode).zero_setpoints_idle;
    if ((setpoint_since_arming && active_setpoint) || inputs.bringup_running) {
        active_at_us_ = now_us;
    }
    if (now_us - active_at_us_ >= to_us(settings.disarm_idle_s)) {
        disarm(core::DisarmReason::Idle);
        return;
    }
    // Neither the emergency stop nor a bring-up case counts against the source in control.
    if (state_.emergency_stop || inputs.bringup_running) {
        timeout_from_us_ = now_us;
    }
    if (setpoint_since_arming &&
        now_us - std::max(inputs.last_setpoint_us, timeout_from_us_) > to_us(settings.setpoint_timeout_s)) {
        disarm(core::DisarmReason::SetpointTimeout);
    }
}

core::ModeResult Commander::request_mode(std::uint64_t now_us, core::ControlSource source, core::Mode mode)
{
    if (!core::known_mode(static_cast<std::uint8_t>(mode))) {
        return core::ModeResult::UnknownMode;
    }
    if (!core::may_request(mode, source)) {
        return core::ModeResult::WrongSource;
    }
    const core::ControlSource in_control = mode == core::Mode::Standby ? core::no_source : source;
    if (state_.armed) {
        // A repeated request changes nothing, so it is not refused.
        const bool unchanged = mode == state_.mode && in_control == state_.source;
        if (unchanged) {
            return core::ModeResult::Ok;
        }
        if (!core::mode_rules(mode).enter_while_armed) {
            return core::ModeResult::Armed;
        }
        // Taking over while armed (ADR-0005): the new source is in control at
        // once, and its setpoints, not the old source's, keep the timeout.
        // A bring-up case drives the outputs open loop, so it ends with a
        // disarm rather than run on under the new source.
        timeout_from_us_ = now_us;
        if (inputs_.bringup_running) {
            disarm(core::DisarmReason::BringupAbort);
        }
    }
    state_.mode = mode;
    state_.source = in_control;
    return core::ModeResult::Ok;
}

core::ArmingResult Commander::request_arming(std::uint64_t now_us, core::ControlSource source, bool arm_request)
{
    if (!arm_request) {
        if (state_.armed) {
            disarm(core::DisarmReason::Request);
        }
        return core::ArmingResult::Ok;
    }
    if (state_.armed) {
        return core::ArmingResult::Ok;
    }
    const core::ArmingResult result = arming_check(now_us, source);
    state_.arming_refusal = result;
    if (result == core::ArmingResult::Ok) {
        arm(now_us);
    }
    return result;
}

bool Commander::request_emergency_stop(std::uint64_t now_us, bool engage)
{
    if (engage && !state_.emergency_stop) {
        engaged_at_us_ = now_us;
    }
    state_.emergency_stop = engage;
    return state_.emergency_stop;
}

core::BringupStart Commander::request_bringup(core::ControlSource source, std::uint8_t bringup_case) const
{
    if (!inputs_.bringup_available) {
        return core::BringupStart::NotAvailable;
    }
    if (bringup_case != static_cast<std::uint8_t>(core::BringupCase::Motors)) {
        return core::BringupStart::UnknownCase;
    }
    if (state_.mode != core::Mode::Test) {
        return core::BringupStart::WrongMode;
    }
    if (!state_.armed) {
        return core::BringupStart::NotArmed;
    }
    if (source != state_.source) {
        return core::BringupStart::NotInControl;
    }
    if (state_.emergency_stop) {
        return core::BringupStart::EmergencyStop;
    }
    if (inputs_.bringup_running) {
        return core::BringupStart::AlreadyRunning;
    }
    return core::BringupStart::Ok;
}

void Commander::source_lost(core::ControlSource source)
{
    if (state_.armed && inputs_.bringup_running && source == state_.source) {
        disarm(core::DisarmReason::BringupAbort);
    }
}

bool Commander::accepts_setpoint(core::ControlSource source, core::SetpointLevel level) const
{
    return state_.armed && !inputs_.bringup_running &&
           core::setpoint_accepted(state_.mode, state_.source, source, level);
}

ArmingChecks Commander::evaluate_arming(std::uint64_t now_us, core::ControlSource source) const
{
    ArmingChecks checks{};
    const auto fail = [&checks](core::ArmingResult check) { checks.failing |= bit(check); };
    const auto skip = [&checks](core::ArmingResult check) { checks.skipped |= bit(check); };
    const core::ModeRules rules = core::mode_rules(state_.mode);
    if (!state_.board_verified) {
        fail(core::ArmingResult::BoardNotVerified);
    }
    if (state_.emergency_stop) {
        fail(core::ArmingResult::EmergencyStop);
    }
    if (!rules.armable) {
        fail(core::ArmingResult::WrongMode);
    }
    if (source != state_.source) {
        fail(core::ArmingResult::NotInControl);
    }
    // The remote control's checks apply in the modes that need it only.
    if (!rules.needs_remote_control) {
        skip(core::ArmingResult::RcNotConnected);
        skip(core::ArmingResult::SticksNotCentred);
    } else {
        if (!inputs_.remote_control_connected) {
            fail(core::ArmingResult::RcNotConnected);
        }
        if (!inputs_.sticks_centred) {
            fail(core::ArmingResult::SticksNotCentred);
        }
    }
    const bool current = inputs_.last_setpoint_us != 0 &&
                         now_us - inputs_.last_setpoint_us <= to_us(settings_.setpoint_timeout_s);
    if (current && !inputs_.setpoints_idle) {
        fail(core::ArmingResult::SetpointsActive);
    }
    if (inputs_.bringup_running) {
        fail(core::ArmingResult::BringupRunning);
    }
    if (!power_checked()) {
        skip(core::ArmingResult::ActuatorPowerOff);
    } else if (state_.actuator_power == ActuatorPower::Unpowered || state_.actuator_power == ActuatorPower::Settling) {
        fail(core::ArmingResult::ActuatorPowerOff);
    }
    if (!inputs_.actuators_started) {
        fail(core::ArmingResult::ActuatorsNotStarted);
    }
    if (inputs_.local_menu_open) {
        fail(core::ArmingResult::LocalMenuOpen);
    }
    if (core::unexpected(state_.reset_report)) {
        fail(core::ArmingResult::UnexpectedReset);
    }
    if ((settings_.arm_check & core::arm_checks::cal_imu) == 0U) {
        skip(core::ArmingResult::ImuNotCalibrated);
    } else if (!inputs_.cal_imu_valid) {
        fail(core::ArmingResult::ImuNotCalibrated);
    }
    if ((settings_.arm_check & core::arm_checks::cal_mag) == 0U || !inputs_.mag_check_applicable) {
        skip(core::ArmingResult::MagNotCalibrated);
    } else if (!inputs_.cal_mag_valid) {
        fail(core::ArmingResult::MagNotCalibrated);
    }
    // TEST mode is where motor identification runs (bounded open-loop pulse, ADR-0030),
    // so CAL_MOT is skipped in TEST mode to avoid deadlocking motor_id when COM_ARM_CHECK enables CAL_MOT.
    if ((settings_.arm_check & core::arm_checks::cal_mot) == 0U || state_.mode == core::Mode::Test) {
        skip(core::ArmingResult::MotNotCalibrated);
    } else if (!inputs_.cal_mot_valid) {
        fail(core::ArmingResult::MotNotCalibrated);
    }
    if ((settings_.arm_check & core::arm_checks::cal_rc) == 0U) {
        skip(core::ArmingResult::RcNotCalibrated);
    } else if (!inputs_.cal_rc_valid) {
        fail(core::ArmingResult::RcNotCalibrated);
    }
    return checks;
}

core::ArmingResult Commander::arming_check(std::uint64_t now_us, core::ControlSource source) const
{
    return evaluate_arming(now_us, source).first_failing();
}

ArmingChecks Commander::arming_checks(std::uint64_t now_us) const
{
    // Nobody asks, so the source in control is the one that would ask.
    return evaluate_arming(now_us, state_.source);
}

bool Commander::power_checked() const
{
    return (settings_.arm_check & core::arm_checks::actuator_power) != 0U;
}

void Commander::track_power(std::uint64_t now_us, std::optional<bool> sample)
{
    if (!sample) {
        state_.actuator_power = ActuatorPower::NotAvailable;
        state_.actuator_power_raw = false;
        return;
    }
    state_.actuator_power_raw = *sample;
    if (!*sample) {
        state_.actuator_power = ActuatorPower::Unpowered;
        return;
    }
    if (state_.actuator_power == ActuatorPower::Unpowered || state_.actuator_power == ActuatorPower::NotAvailable) {
        state_.actuator_power = ActuatorPower::Settling;
        power_since_us_ = now_us;
    }
    if (state_.actuator_power == ActuatorPower::Settling && now_us - power_since_us_ >= power_settle_us) {
        state_.actuator_power = ActuatorPower::Powered;
    }
}

void Commander::arm(std::uint64_t now_us)
{
    state_.armed = true;
    armed_at_us_ = now_us;
    active_at_us_ = now_us;
    timeout_from_us_ = now_us;
}

void Commander::disarm(core::DisarmReason reason)
{
    state_.armed = false;
    state_.disarm_reason = reason;
}

}  // namespace vk::commander

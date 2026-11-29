// SPDX-License-Identifier: GPL-3.0-or-later
#include <vk/commander/commander_task.hpp>

#include <vk/config.h>
#include <vk/core/calibration_fingerprint.hpp>
#include <vk/core/manual_control.hpp>
#include <vk/core/parameters.hpp>
#include <vk/params/params.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

namespace vk::commander {
namespace {

bool is_fingerprint_input(std::uint32_t hash)
{
    using core::param_hash;
    constexpr std::array hashes{
        param_hash("CAL_GYR_XOFF"),   param_hash("CAL_GYR_YOFF"),   param_hash("CAL_GYR_ZOFF"),
        param_hash("CAL_ACC_XOFF"),   param_hash("CAL_ACC_YOFF"),   param_hash("CAL_ACC_ZOFF"),
        param_hash("CAL_ACC_XSCALE"), param_hash("CAL_ACC_YSCALE"), param_hash("CAL_ACC_ZSCALE"),
        param_hash("CAL_MAG_XOFF"),   param_hash("CAL_MAG_YOFF"),   param_hash("CAL_MAG_ZOFF"),
        param_hash("CAL_MAG_XSCALE"), param_hash("CAL_MAG_YSCALE"), param_hash("CAL_MAG_ZSCALE"),
        param_hash("SENS_BOARD_ROT"), param_hash("SENS_TRIM_ROLL"), param_hash("SENS_TRIM_PITCH"),
        param_hash("SENS_TRIM_YAW"),  param_hash("FRAME_TYPE"),     param_hash("WHL_LEFT_OUT"),
        param_hash("WHL_RIGHT_OUT"),  param_hash("WHL_REAR_L_OUT"), param_hash("WHL_REAR_R_OUT"),
        param_hash("MOT1_REV"),       param_hash("MOT2_REV"),       param_hash("MOT3_REV"),
        param_hash("MOT4_REV"),       param_hash("MOT1_ENC_REV"),   param_hash("MOT2_ENC_REV"),
        param_hash("MOT3_ENC_REV"),   param_hash("MOT4_ENC_REV"),   param_hash("MOT1_ENC_CH"),
        param_hash("MOT2_ENC_CH"),    param_hash("MOT3_ENC_CH"),    param_hash("MOT4_ENC_CH"),
        param_hash("RC1_MIN"),
        param_hash("RC1_TRIM"),       param_hash("RC1_MAX"),        param_hash("RC1_REV"),
        param_hash("RC2_MIN"),        param_hash("RC2_TRIM"),       param_hash("RC2_MAX"),
        param_hash("RC2_REV"),        param_hash("RC3_MIN"),        param_hash("RC3_TRIM"),
        param_hash("RC3_MAX"),        param_hash("RC3_REV"),        param_hash("RC4_MIN"),
        param_hash("RC4_TRIM"),       param_hash("RC4_MAX"),        param_hash("RC4_REV"),
        param_hash("RC_MAP_VX"),      param_hash("RC_MAP_YAW"),
    };
    return std::ranges::find(hashes, hash) != hashes.end();
}

}  // namespace

CommanderTask::CommanderTask(const Config& config, core::WorkQueue& queue)
    : WorkItem("commander", queue), config_(config)
{
    // Requests already queued were sent to no commander that exists.
    msg::VehicleCommand stale{};
    while (commands_.copy(stale)) {
    }
    recompute_fingerprints();
}

void CommanderTask::start()
{
    schedule_periodic(config_.interval_us);
}

void CommanderTask::run()
{
    const std::uint64_t now = queue().now_us();
    if (imu_.updated()) {
        imu_answered_ = true;
    }
    msg::VehicleAttitude att{};
    while (vehicle_attitude_.copy(att)) {
        if (att.estimator_id == 2) {
            mag_missing_ = att.mag_missing;
        }
    }
    msg::EstimatorAttitude est_att{};
    while (estimator_attitude_.copy(est_att)) {
        if (est_att.estimator_id == 2) {
            mag_missing_ = est_att.mag_missing;
        }
    }
    msg::ParameterUpdate param_update{};
    bool recompute = false;
    while (parameter_updates_.copy(param_update)) {
        if (is_fingerprint_input(param_update.name_hash)) {
            recompute = true;
        }
    }
    if (recompute) {
        recompute_fingerprints();
    }
    msg::VehicleCommand command{};
    while (commands_.copy(command)) {
        handle(now, command);
    }
    follow_setpoints(now);
    msg::BringupStatus bringup{};
    while (bringup_status_.copy(bringup)) {
        bringup_running_ = bringup.state == 1;  // running
    }
    msg::LocalMenu menu{};
    while (local_menu_.copy(menu)) {
        local_menu_open_ = menu.state != 0;  // groups, list or edit
    }
    while (manual_input_.copy(manual_input_message_)) {
    }
    const auto rc_timeout_us = static_cast<std::uint64_t>(params::rc.timeout * 1e6F);
    const bool rc_connected = core::rc_connected(manual_input_message_, now, rc_timeout_us);
    const std::array<core::RcAxisConfig, 4> rc_axes{{
        {.min = params::rc.rc1_min, .trim = params::rc.rc1_trim, .max = params::rc.rc1_max,
         .reversed = params::rc.rc1_rev != 0},
        {.min = params::rc.rc2_min, .trim = params::rc.rc2_trim, .max = params::rc.rc2_max,
         .reversed = params::rc.rc2_rev != 0},
        {.min = params::rc.rc3_min, .trim = params::rc.rc3_trim, .max = params::rc.rc3_max,
         .reversed = params::rc.rc3_rev != 0},
        {.min = params::rc.rc4_min, .trim = params::rc.rc4_trim, .max = params::rc.rc4_max,
         .reversed = params::rc.rc4_rev != 0},
    }};
    const std::array<float, 4> normalized_sticks = core::normalize_sticks(manual_input_message_.sticks, rc_axes);
    const State& current_state = commander_.state();
    if (!current_state.armed || current_state.emergency_stop || current_state.mode != core::Mode::Test ||
        bringup_running_) {
        pulse_end_us_ = 0;
    }
    const bool pulse_running = pulse_end_us_ != 0 && now < pulse_end_us_;
    if (pulse_running) {
        last_pulse_us_ = now;
    } else if (pulse_end_us_ != 0 && last_pulse_us_ < pulse_end_us_) {
        last_pulse_us_ = pulse_end_us_;
        pulse_end_us_ = 0;
    }
    // The setpoint level accepted last decides whether the targets are idle.
    const auto unset = [](float target) { return std::isnan(target) || target == 0.0F; };
    const std::uint64_t latest_setpoint_us =
        std::max({last_setpoint_.timestamp, last_body_setpoint_.timestamp, last_pulse_us_});
    const bool pulse_latest = last_pulse_us_ > std::max(last_setpoint_.timestamp, last_body_setpoint_.timestamp);
    const bool body = last_body_setpoint_.timestamp > last_setpoint_.timestamp;
    const bool idle = pulse_running ? false
                      : pulse_latest ? true
                      : (body ? unset(last_body_setpoint_.vx) && unset(last_body_setpoint_.vy) &&
                                    unset(last_body_setpoint_.yaw_rate)
                              : std::ranges::all_of(last_setpoint_.wheel_speed, unset));
    const auto& cal = params::cal;
    const bool cal_imu_valid = (cal.gyr_fp != 0 && cal.gyr_fp == recomputed_gyr_fp_) &&
                               (cal.acc_fp != 0 && cal.acc_fp == recomputed_acc_fp_) &&
                               (cal.trim_fp != 0 && cal.trim_fp == recomputed_trim_fp_);
    const bool cal_mag_valid = (cal.mag_fp != 0 && cal.mag_fp == recomputed_mag_fp_);
#if defined(CONFIG_ESTIMATOR_EKF)
    const bool mag_check_applicable = (params::ekf.mag_type != 1);  // EKF_MAG_TYPE != OFF
#else
    const bool mag_check_applicable = false;
#endif
    const bool cal_mot_valid = (cal.mot_fp != 0 && cal.mot_fp == recomputed_mot_fp_);
    const bool cal_rc_valid = (cal.rc_fp != 0 && cal.rc_fp == recomputed_rc_fp_);
    const Inputs inputs{
        .board_verified = config_.revision_ok && imu_answered_,
        .actuator_power = config_.actuator_power == nullptr ? std::nullopt
                                                             : std::optional<bool>(config_.actuator_power()),
        .actuators_started = config_.actuators_started,
        .setpoints_idle = idle,
        .bringup_running = bringup_running_,
        .bringup_available = config_.bringup,
        .local_menu_open = local_menu_open_,
        .remote_control_connected = rc_connected,
        .sticks_centred = rc_connected && core::sticks_centred(normalized_sticks, params::man.deadzone),
        .cal_imu_valid = cal_imu_valid,
        .cal_mag_valid = cal_mag_valid,
        .mag_check_applicable = mag_check_applicable,
        .cal_mot_valid = cal_mot_valid,
        .cal_rc_valid = cal_rc_valid,
        .last_setpoint_us = latest_setpoint_us,
        .output_watchdog_trips = config_.output_watchdog_trips == nullptr ? 0 : config_.output_watchdog_trips(),
        .reset_report = config_.reset_report,
    };
    const Settings settings{.arm_check = static_cast<std::uint32_t>(params::com.arm_check),
                            .setpoint_timeout_s = params::com.sp_timeout,
                            .disarm_idle_s = params::com.disarm_idle};
    commander_.update(now, inputs, settings);
    const State& state = commander_.state();
    publish(now, state);
    publish_checks(now);
    if (reboot_ && now >= reboot_->at_us && !state.armed) {
        config_.reset(reboot_->target);  // Does not return.
    }
}

void CommanderTask::recompute_fingerprints()
{
    using core::FingerprintParam;
    const auto& cal = params::cal;
    const auto& sens = params::sens;
    const auto& rc = params::rc;

    recomputed_gyr_fp_ = core::compute_fingerprint(std::array{
        FingerprintParam::from_float("CAL_GYR_XOFF", cal.gyr_xoff),
        FingerprintParam::from_float("CAL_GYR_YOFF", cal.gyr_yoff),
        FingerprintParam::from_float("CAL_GYR_ZOFF", cal.gyr_zoff),
        FingerprintParam::from_int("SENS_BOARD_ROT", sens.board_rot),
    });

    recomputed_acc_fp_ = core::compute_fingerprint(std::array{
        FingerprintParam::from_float("CAL_ACC_XOFF", cal.acc_xoff),
        FingerprintParam::from_float("CAL_ACC_YOFF", cal.acc_yoff),
        FingerprintParam::from_float("CAL_ACC_ZOFF", cal.acc_zoff),
        FingerprintParam::from_float("CAL_ACC_XSCALE", cal.acc_xscale),
        FingerprintParam::from_float("CAL_ACC_YSCALE", cal.acc_yscale),
        FingerprintParam::from_float("CAL_ACC_ZSCALE", cal.acc_zscale),
        FingerprintParam::from_int("SENS_BOARD_ROT", sens.board_rot),
    });

    recomputed_mag_fp_ = core::compute_fingerprint(std::array{
        FingerprintParam::from_float("CAL_MAG_XOFF", cal.mag_xoff),
        FingerprintParam::from_float("CAL_MAG_YOFF", cal.mag_yoff),
        FingerprintParam::from_float("CAL_MAG_ZOFF", cal.mag_zoff),
        FingerprintParam::from_float("CAL_MAG_XSCALE", cal.mag_xscale),
        FingerprintParam::from_float("CAL_MAG_YSCALE", cal.mag_yscale),
        FingerprintParam::from_float("CAL_MAG_ZSCALE", cal.mag_zscale),
        FingerprintParam::from_int("SENS_BOARD_ROT", sens.board_rot),
    });

    const std::array trim_upstream{recomputed_acc_fp_};
    recomputed_trim_fp_ = core::compute_fingerprint(
        std::array{
            FingerprintParam::from_float("SENS_TRIM_ROLL", sens.trim_roll),
            FingerprintParam::from_float("SENS_TRIM_PITCH", sens.trim_pitch),
            FingerprintParam::from_float("SENS_TRIM_YAW", sens.trim_yaw),
        },
        trim_upstream);

#if defined(CONFIG_VEHICLE_MODEL_WHEELED)
    const std::int32_t whl_left = params::whl.left_out;
    const std::int32_t whl_right = params::whl.right_out;
    const std::int32_t whl_rear_l = params::whl.rear_l_out;
    const std::int32_t whl_rear_r = params::whl.rear_r_out;
#else
    const std::int32_t whl_left = 0;
    const std::int32_t whl_right = 0;
    const std::int32_t whl_rear_l = 0;
    const std::int32_t whl_rear_r = 0;
#endif
#if defined(CONFIG_ACTUATOR_CONTROL)
    const std::int32_t mot1_rev = params::mot.mot1_rev;
    const std::int32_t mot2_rev = params::mot.mot2_rev;
    const std::int32_t mot3_rev = params::mot.mot3_rev;
    const std::int32_t mot4_rev = params::mot.mot4_rev;
    const std::int32_t mot1_enc_rev = params::mot.mot1_enc_rev;
    const std::int32_t mot2_enc_rev = params::mot.mot2_enc_rev;
    const std::int32_t mot3_enc_rev = params::mot.mot3_enc_rev;
    const std::int32_t mot4_enc_rev = params::mot.mot4_enc_rev;
    const std::int32_t mot1_enc_ch = params::mot.mot1_enc_ch;
    const std::int32_t mot2_enc_ch = params::mot.mot2_enc_ch;
    const std::int32_t mot3_enc_ch = params::mot.mot3_enc_ch;
    const std::int32_t mot4_enc_ch = params::mot.mot4_enc_ch;
#else
    const std::int32_t mot1_rev = 0;
    const std::int32_t mot2_rev = 0;
    const std::int32_t mot3_rev = 0;
    const std::int32_t mot4_rev = 0;
    const std::int32_t mot1_enc_rev = 0;
    const std::int32_t mot2_enc_rev = 0;
    const std::int32_t mot3_enc_rev = 0;
    const std::int32_t mot4_enc_rev = 0;
    const std::int32_t mot1_enc_ch = 1;
    const std::int32_t mot2_enc_ch = 2;
    const std::int32_t mot3_enc_ch = 3;
    const std::int32_t mot4_enc_ch = 4;
#endif
    const std::array mot_upstream{recomputed_gyr_fp_, recomputed_acc_fp_, recomputed_trim_fp_};
    recomputed_mot_fp_ = core::compute_fingerprint(
        std::array{
            FingerprintParam::from_int("FRAME_TYPE", params::frame.type),
            FingerprintParam::from_int("WHL_LEFT_OUT", whl_left),
            FingerprintParam::from_int("WHL_RIGHT_OUT", whl_right),
            FingerprintParam::from_int("WHL_REAR_L_OUT", whl_rear_l),
            FingerprintParam::from_int("WHL_REAR_R_OUT", whl_rear_r),
            FingerprintParam::from_int("MOT1_REV", mot1_rev),
            FingerprintParam::from_int("MOT2_REV", mot2_rev),
            FingerprintParam::from_int("MOT3_REV", mot3_rev),
            FingerprintParam::from_int("MOT4_REV", mot4_rev),
            FingerprintParam::from_int("MOT1_ENC_REV", mot1_enc_rev),
            FingerprintParam::from_int("MOT2_ENC_REV", mot2_enc_rev),
            FingerprintParam::from_int("MOT3_ENC_REV", mot3_enc_rev),
            FingerprintParam::from_int("MOT4_ENC_REV", mot4_enc_rev),
            FingerprintParam::from_int("MOT1_ENC_CH", mot1_enc_ch),
            FingerprintParam::from_int("MOT2_ENC_CH", mot2_enc_ch),
            FingerprintParam::from_int("MOT3_ENC_CH", mot3_enc_ch),
            FingerprintParam::from_int("MOT4_ENC_CH", mot4_enc_ch),
        },
        mot_upstream);

    recomputed_rc_fp_ = core::compute_fingerprint(std::array{
        FingerprintParam::from_float("RC1_MIN", rc.rc1_min),
        FingerprintParam::from_float("RC1_TRIM", rc.rc1_trim),
        FingerprintParam::from_float("RC1_MAX", rc.rc1_max),
        FingerprintParam::from_int("RC1_REV", rc.rc1_rev),
        FingerprintParam::from_float("RC2_MIN", rc.rc2_min),
        FingerprintParam::from_float("RC2_TRIM", rc.rc2_trim),
        FingerprintParam::from_float("RC2_MAX", rc.rc2_max),
        FingerprintParam::from_int("RC2_REV", rc.rc2_rev),
        FingerprintParam::from_float("RC3_MIN", rc.rc3_min),
        FingerprintParam::from_float("RC3_TRIM", rc.rc3_trim),
        FingerprintParam::from_float("RC3_MAX", rc.rc3_max),
        FingerprintParam::from_int("RC3_REV", rc.rc3_rev),
        FingerprintParam::from_float("RC4_MIN", rc.rc4_min),
        FingerprintParam::from_float("RC4_TRIM", rc.rc4_trim),
        FingerprintParam::from_float("RC4_MAX", rc.rc4_max),
        FingerprintParam::from_int("RC4_REV", rc.rc4_rev),
        FingerprintParam::from_int("RC_MAP_VX", rc.map_vx),
        FingerprintParam::from_int("RC_MAP_YAW", rc.map_yaw),
    });
}

// Setpoint arbitration (ADR-0005): setpoints from another source or at a level
// the mode does not accept are counted on vehicle_status. Setpoints from the
// source in control at an allowed level update the timeout and idle tracking
// while armed and outside a bring-up case, and are otherwise ignored without
// counting as rejected.
void CommanderTask::follow_setpoints(std::uint64_t now_us)
{
    const State& state = commander_.state();
    msg::ActuatorSetpoint direct{};
    while (setpoint_.copy(direct)) {
        if (!core::setpoint_accepted(state.mode, state.source, direct.source,
                                     core::SetpointLevel::DirectActuator)) {
            ++setpoints_rejected_;
        } else if (commander_.accepts_setpoint(direct.source, core::SetpointLevel::DirectActuator)) {
            last_setpoint_ = direct;
        }
    }
    msg::ActuatorPulse pulse{};
    while (pulse_.copy(pulse)) {
        if (!core::setpoint_accepted(state.mode, state.source, pulse.source,
                                     core::SetpointLevel::DirectActuator)) {
            ++setpoints_rejected_;
        } else if (state.mode == core::Mode::Test &&
                   commander_.accepts_setpoint(pulse.source, core::SetpointLevel::DirectActuator) &&
                   !state.emergency_stop) {
            const bool valid_args = pulse.output_index >= 1 && pulse.output_index <= 4 && std::isfinite(pulse.duty);
            const bool fresh_seq = !last_pulse_seq_.has_value() || pulse.sequence != *last_pulse_seq_;
            if (valid_args && fresh_seq) {
                last_pulse_seq_ = pulse.sequence;
                const std::uint16_t clamped_ms =
                    std::clamp(pulse.duration_ms, core::pulse_min_duration_ms, core::pulse_max_duration_ms);
                pulse_end_us_ = now_us + static_cast<std::uint64_t>(clamped_ms) * 1'000ULL;
                last_pulse_us_ = now_us;
            }
        }
    }
    msg::BodyVelocitySetpoint body{};
    while (body_setpoint_.copy(body)) {
        if (!core::setpoint_accepted(state.mode, state.source, body.source, core::SetpointLevel::BodyVelocity)) {
            ++setpoints_rejected_;
        } else if (commander_.accepts_setpoint(body.source, core::SetpointLevel::BodyVelocity)) {
            last_body_setpoint_ = body;
        }
    }
}

void CommanderTask::handle(std::uint64_t now_us, const msg::VehicleCommand& command)
{
    msg::VehicleCommandAck ack{};
    ack.source = command.source;
    ack.sequence = command.sequence;
    ack.command = command.command;
    switch (static_cast<core::Command>(command.command)) {
    case core::Command::Mode: {
        const bool known = core::known_mode(command.argument);
        ack.result = static_cast<std::uint8_t>(
            known ? commander_.request_mode(now_us, command.source, static_cast<core::Mode>(command.argument))
                  : core::ModeResult::UnknownMode);
        break;
    }
    case core::Command::Arm: {
        const bool arm = command.argument != 0;
        const core::ArmingResult result = arm && reboot_ ? core::ArmingResult::Rebooting
                                                         : commander_.request_arming(now_us, command.source, arm);
        ack.result = static_cast<std::uint8_t>(result);
        break;
    }
    case core::Command::EmergencyStop:
        static_cast<void>(commander_.request_emergency_stop(now_us, command.argument != 0));
        break;
    case core::Command::Bringup: {
        const core::BringupStart result = commander_.request_bringup(command.source, command.argument);
        if (result == core::BringupStart::Ok) {
            bringup_publication_.publish(msg::BringupCommand{
                .timestamp = now_us, .bringup_case = command.argument, .source = command.source});
        }
        ack.result = static_cast<std::uint8_t>(result);
        break;
    }
    case core::Command::Reboot:
        ack.result = static_cast<std::uint8_t>(request_reboot(now_us, command.argument));
        break;
    case core::Command::SourceLost:
        commander_.source_lost(command.source);
        break;
    case core::Command::RestartEstimators:
        ack.result = static_cast<std::uint8_t>(request_restart_estimators(now_us));
        break;
    default:
        return;  // Not a command this commander knows: no answer.
    }
    const State& state = commander_.state();
    ack.timestamp = now_us;
    ack.mode = static_cast<std::uint8_t>(state.mode);
    ack.armed = state.armed;
    ack.emergency_stop = state.emergency_stop;
    ack.skipped_checks = state.skipped_checks;
    ack_publication_.publish(ack);
}

core::RebootResult CommanderTask::request_reboot(std::uint64_t now_us, std::uint8_t action)
{
    const bool known = action == static_cast<std::uint8_t>(core::RebootAction::Reboot) ||
                       action == static_cast<std::uint8_t>(core::RebootAction::Bootloader);
    if (!known) {
        return core::RebootResult::UnknownAction;
    }
    if (config_.reset == nullptr) {
        return core::RebootResult::NotAvailable;
    }
    if (commander_.state().armed) {
        return core::RebootResult::Armed;
    }
    const hal::BootTarget target = action == static_cast<std::uint8_t>(core::RebootAction::Bootloader)
                                       ? hal::BootTarget::Bootloader
                                       : hal::BootTarget::Firmware;
    // A repeated request keeps the first deadline, so retries cannot postpone it.
    if (!reboot_) {
        reboot_ = PendingReboot{.target = target, .at_us = now_us + reboot_delay_us};
    } else {
        reboot_->target = target;
    }
    return core::RebootResult::Ok;
}

core::RestartEstimatorsResult CommanderTask::request_restart_estimators(std::uint64_t now_us)
{
    if (commander_.state().armed) {
        return core::RestartEstimatorsResult::Armed;
    }
    estimator_restart_publication_.publish(msg::EstimatorRestart{.timestamp = now_us});
    return core::RestartEstimatorsResult::Ok;
}

void CommanderTask::publish_checks(std::uint64_t now_us)
{
    const ArmingChecks checks = commander_.arming_checks(now_us);
    if (checks_published_ && checks == last_checks_ && now_us < next_checks_us_) {
        return;
    }
    checks_published_ = true;
    last_checks_ = checks;
    next_checks_us_ = now_us + status_interval_us;
    checks_publication_.publish(
        msg::ArmingChecks{.timestamp = now_us, .failing = checks.failing, .skipped = checks.skipped});
}

void CommanderTask::publish(std::uint64_t now_us, const State& state)
{
    if (!published_ || state.armed != last_state_.armed) {
        arming_publication_.publish(msg::ArmingState{.timestamp = now_us, .armed = state.armed});
    }
    if (published_ && state == last_state_ && mag_missing_ == last_mag_missing_ && now_us < next_status_us_) {
        return;
    }
    published_ = true;
    last_state_ = state;
    last_mag_missing_ = mag_missing_;
    next_status_us_ = now_us + status_interval_us;
    status_publication_.publish(msg::VehicleStatus{
        .timestamp = now_us,
        .mode = static_cast<std::uint8_t>(state.mode),
        .armed = state.armed,
        .source = state.source,
        .board_verified = state.board_verified,
        .emergency_stop = state.emergency_stop,
        .actuator_power = static_cast<std::uint8_t>(state.actuator_power),
        .actuator_power_raw = state.actuator_power_raw,
        .skipped_checks = state.skipped_checks,
        .arming_refusal = static_cast<std::uint8_t>(state.arming_refusal),
        .disarm_reason = static_cast<std::uint8_t>(state.disarm_reason),
        .output_watchdog_trips = state.output_watchdog_trips,
        .reset_cause = static_cast<std::uint8_t>(state.reset_report.cause),
        .fault = static_cast<std::uint8_t>(state.reset_report.fault),
        .fault_address = state.reset_report.fault_address,
        .setpoints_rejected = setpoints_rejected_,
        .mag_missing = mag_missing_,
    });
}

}  // namespace vk::commander

// SPDX-License-Identifier: GPL-3.0-or-later
// Pure escape maneuver planner for polygon-aware Nav2 recovery (ADR-0029).
#include "vehkernel_nav_behaviors/escape_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace vehkernel_nav_behaviors {

namespace {

struct CandidateSpec {
    EscapeKind kind;
    int tier;
    double linear_vel;
    double angular_vel;
    double max_duration;
    double grace_duration;
    double extra_duration;
    double min_duration;
};

struct EvaluatedCandidate {
    EscapePlan plan{};
    int tier{0};
    int k_free{0};
    int free_run{0};
    bool valid{false};
};

int steps_for(double duration, double dt) noexcept
{
    if (duration <= 0.0 || dt <= 0.0) {
        return 0;
    }
    return std::max(1, static_cast<int>(std::ceil(duration / dt)));
}

EvaluatedCandidate evaluate_grazing_candidate(
    const Pose2D& start_pose,
    const CandidateSpec& spec,
    double dt,
    const std::function<bool(const Pose2D&)>& is_collision_free)
{
    EvaluatedCandidate out{};
    out.tier = spec.tier;

    const int total_steps = steps_for(spec.max_duration, dt);
    const int grace_steps = std::min(total_steps, steps_for(spec.grace_duration, dt));
    const int extra_steps = steps_for(spec.extra_duration, dt);
    const int min_steps = std::min(total_steps, steps_for(spec.min_duration, dt));

    if (total_steps <= 0 || grace_steps <= 0) {
        return out;
    }

    Pose2D pose = start_pose;
    int k_free = 0;
    int k_last_free = 0;
    Pose2D target_pose = start_pose;
    int k_target = 0;

    for (int k = 1; k <= total_steps; ++k) {
        pose = step_pose(pose, spec.linear_vel, spec.angular_vel, dt);
        const bool free = is_collision_free(pose);

        if (k_free == 0) {
            if (free) {
                k_free = k;
                k_last_free = k;
                k_target = k;
                target_pose = pose;
            } else if (k >= grace_steps) {
                // Failed to exit collision within the safe grace window.
                return out;
            }
            continue;
        }

        if (!free) {
            // Stop extending once the maneuver approaches another obstacle.
            break;
        }

        k_last_free = k;
        const int desired_target = std::min(total_steps, std::max(k_free + extra_steps, min_steps));
        if (k <= desired_target) {
            k_target = k;
            target_pose = pose;
        }
    }

    if (k_free == 0) {
        return out;
    }

    const int free_run = k_last_free - k_free + 1;
    const double target_duration = static_cast<double>(k_target) * dt;
    const double grace_duration = static_cast<double>(std::max(k_free, grace_steps)) * dt;

    out.k_free = k_free;
    out.free_run = free_run;
    out.valid = true;
    out.plan.kind = spec.kind;
    out.plan.linear_vel = spec.linear_vel;
    out.plan.angular_vel = spec.angular_vel;
    out.plan.target_yaw = spec.angular_vel * target_duration;
    out.plan.target_dist = std::abs(spec.linear_vel) * target_duration;
    out.plan.grace_yaw = std::abs(spec.angular_vel) * grace_duration;
    out.plan.grace_dist = std::abs(spec.linear_vel) * grace_duration;
    out.plan.started_in_collision = true;
    out.plan.target_pose = target_pose;
    return out;
}

bool is_better_escape(const EvaluatedCandidate& lhs, const EvaluatedCandidate& rhs) noexcept
{
    if (!rhs.valid) {
        return lhs.valid;
    }
    if (!lhs.valid) {
        return false;
    }

    // Prefer pure rotation (tier 0) when it exits collision with at least two consecutive free steps.
    const bool lhs_clean_spin = (lhs.tier == 0 && lhs.free_run >= 2);
    const bool rhs_clean_spin = (rhs.tier == 0 && rhs.free_run >= 2);
    if (lhs_clean_spin != rhs_clean_spin) {
        return lhs_clean_spin;
    }

    // Prefer the maneuver that clears collision in the fewest steps (shortest motion while grazing).
    if (lhs.k_free != rhs.k_free) {
        return lhs.k_free < rhs.k_free;
    }

    // Tie-break by largest collision-free runway after clearing.
    if (lhs.free_run != rhs.free_run) {
        return lhs.free_run > rhs.free_run;
    }

    return lhs.tier < rhs.tier;
}

int count_free_spin_steps(
    const Pose2D& start_pose,
    double angular_vel,
    int total_steps,
    double dt,
    const std::function<bool(const Pose2D&)>& is_collision_free)
{
    Pose2D pose = start_pose;
    int free_steps = 0;
    for (int k = 1; k <= total_steps; ++k) {
        pose = step_pose(pose, 0.0, angular_vel, dt);
        if (!is_collision_free(pose)) {
            break;
        }
        free_steps = k;
    }
    return free_steps;
}

struct RepositionCandidate {
    EscapeKind kind;
    int tier;
    double linear_vel;
    double angular_vel;
};

struct EvaluatedReposition {
    EscapePlan plan{};
    int tier{0};
    int target_steps{0};
    int free_steps{0};
    bool valid{false};
};

EvaluatedReposition evaluate_reposition_candidate(
    const Pose2D& start_pose,
    const RepositionCandidate& cand,
    int max_move_steps,
    int probe_steps,
    int margin_steps,
    int min_move_steps,
    double dt,
    const std::function<bool(const Pose2D&)>& is_collision_free)
{
    EvaluatedReposition out{};
    out.tier = cand.tier;

    Pose2D pose = start_pose;
    int free_steps = 0;
    for (int k = 1; k <= probe_steps; ++k) {
        pose = step_pose(pose, cand.linear_vel, cand.angular_vel, dt);
        if (!is_collision_free(pose)) {
            break;
        }
        free_steps = k;
    }

    const int safe_steps = (free_steps >= probe_steps)
                               ? std::min(max_move_steps, free_steps)
                               : std::min(max_move_steps, std::max(0, free_steps - margin_steps));
    if (safe_steps < min_move_steps) {
        return out;
    }

    Pose2D target_pose = start_pose;
    for (int k = 0; k < safe_steps; ++k) {
        target_pose = step_pose(target_pose, cand.linear_vel, cand.angular_vel, dt);
    }

    const double duration = static_cast<double>(safe_steps) * dt;
    out.target_steps = safe_steps;
    out.free_steps = free_steps;
    out.valid = true;
    out.plan.kind = cand.kind;
    out.plan.linear_vel = cand.linear_vel;
    out.plan.angular_vel = cand.angular_vel;
    out.plan.target_yaw = cand.angular_vel * duration;
    out.plan.target_dist = std::abs(cand.linear_vel) * duration;
    out.plan.grace_yaw = 0.0;
    out.plan.grace_dist = 0.0;
    out.plan.started_in_collision = false;
    out.plan.target_pose = target_pose;
    return out;
}

bool is_better_reposition(const EvaluatedReposition& lhs, const EvaluatedReposition& rhs) noexcept
{
    if (!rhs.valid) {
        return lhs.valid;
    }
    if (!lhs.valid) {
        return false;
    }
    // Prefer straight translation (tier 0) over arcs (tier 1) when straight clears well.
    if (lhs.tier != rhs.tier) {
        return lhs.tier < rhs.tier;
    }
    // Prefer the direction with more collision-free runway ahead/behind.
    if (lhs.free_steps != rhs.free_steps) {
        return lhs.free_steps > rhs.free_steps;
    }
    if (lhs.target_steps != rhs.target_steps) {
        return lhs.target_steps > rhs.target_steps;
    }
    return false;
}

}  // namespace

std::string_view escape_kind_name(EscapeKind kind) noexcept
{
    switch (kind) {
        case EscapeKind::TurnRight:
            return "turn_right";
        case EscapeKind::TurnLeft:
            return "turn_left";
        case EscapeKind::ArcForwardRight:
            return "arc_forward_right";
        case EscapeKind::ArcForwardLeft:
            return "arc_forward_left";
        case EscapeKind::ArcBackRight:
            return "arc_back_right";
        case EscapeKind::ArcBackLeft:
            return "arc_back_left";
        case EscapeKind::Forward:
            return "forward";
        case EscapeKind::Backward:
            return "backward";
    }
    return "unknown";
}

Pose2D step_pose(const Pose2D& pose, double linear_vel, double angular_vel, double dt) noexcept
{
    Pose2D next = pose;
    if (std::abs(angular_vel) < 1e-6) {
        next.x += linear_vel * dt * std::cos(pose.theta);
        next.y += linear_vel * dt * std::sin(pose.theta);
        return next;
    }
    const double next_theta = pose.theta + angular_vel * dt;
    const double radius = linear_vel / angular_vel;
    next.x += radius * (std::sin(next_theta) - std::sin(pose.theta));
    next.y -= radius * (std::cos(next_theta) - std::cos(pose.theta));
    next.theta = next_theta;
    return next;
}

std::optional<EscapePlan> plan_escape(
    const Pose2D& start_pose,
    const std::function<bool(const Pose2D&)>& is_collision_free,
    const EscapeConfig& config)
{
    if (config.step_dt <= 0.0 || config.turn_angular_speed <= 0.0) {
        return std::nullopt;
    }

    const double dt = config.step_dt;
    const double w_spin = std::abs(config.turn_angular_speed);
    const double v_arc = std::abs(config.arc_linear_speed);
    const double w_arc = std::abs(config.arc_angular_speed);

    const double spin_max_dur = config.max_turn_rad / w_spin;
    const double spin_grace_dur = config.max_grace_turn_rad / w_spin;
    const double spin_extra_dur = config.extra_clearance_rad / w_spin;
    const double spin_min_dur = config.min_turn_rad / w_spin;

    const bool start_free = is_collision_free(start_pose);

    if (!start_free) {
        // Regime 1: robot footprint is already grazing an obstacle at t = 0.
        const double arc_max_dur = (v_arc > 0.0) ? (config.max_arc_dist / v_arc) : 0.0;
        const double arc_grace_dur = (v_arc > 0.0) ? (config.max_grace_dist / v_arc) : 0.0;
        const double arc_extra_dur = (v_arc > 0.0) ? (config.extra_clearance_dist / v_arc) : 0.0;
        const double arc_min_dur = arc_extra_dur;

        const std::array<CandidateSpec, 8> candidates{{
            {EscapeKind::TurnRight, 0, 0.0, -w_spin, spin_max_dur, spin_grace_dur, spin_extra_dur, spin_min_dur},
            {EscapeKind::TurnLeft, 0, 0.0, +w_spin, spin_max_dur, spin_grace_dur, spin_extra_dur, spin_min_dur},
            {EscapeKind::ArcForwardRight, 1, +v_arc, -w_arc, arc_max_dur, arc_grace_dur, arc_extra_dur, arc_min_dur},
            {EscapeKind::ArcForwardLeft, 1, +v_arc, +w_arc, arc_max_dur, arc_grace_dur, arc_extra_dur, arc_min_dur},
            {EscapeKind::ArcBackRight, 1, -v_arc, +w_arc, arc_max_dur, arc_grace_dur, arc_extra_dur, arc_min_dur},
            {EscapeKind::ArcBackLeft, 1, -v_arc, -w_arc, arc_max_dur, arc_grace_dur, arc_extra_dur, arc_min_dur},
            {EscapeKind::Forward, 2, +v_arc, 0.0, arc_max_dur, arc_grace_dur, arc_extra_dur, arc_min_dur},
            {EscapeKind::Backward, 2, -v_arc, 0.0, arc_max_dur, arc_grace_dur, arc_extra_dur, arc_min_dur},
        }};

        EvaluatedCandidate best{};
        for (const auto& spec : candidates) {
            if (spec.max_duration <= 0.0) {
                continue;
            }
            const EvaluatedCandidate evaluated = evaluate_grazing_candidate(start_pose, spec, dt, is_collision_free);
            if (is_better_escape(evaluated, best)) {
                best = evaluated;
            }
        }

        if (!best.valid) {
            return std::nullopt;
        }
        return best.plan;
    }

    // Regime 2: start pose is barely collision-free (e.g. RPP aborted looking ahead into a side wall).
    // Turn modestly toward whichever side has significantly more collision-free angular clearance.
    const int total_spin_steps = steps_for(spin_max_dur, dt);
    const int min_spin_steps = std::min(total_spin_steps, steps_for(spin_min_dur, dt));
    const int asymmetry_steps = steps_for(config.min_open_asymmetry_rad / w_spin, dt);

    const int free_right = count_free_spin_steps(start_pose, -w_spin, total_spin_steps, dt, is_collision_free);
    const int free_left = count_free_spin_steps(start_pose, +w_spin, total_spin_steps, dt, is_collision_free);

    if (std::abs(free_right - free_left) < asymmetry_steps) {
        return std::nullopt;
    }

    const bool choose_right = free_right > free_left;
    const int open_steps = choose_right ? free_right : free_left;
    if (open_steps < min_spin_steps) {
        return std::nullopt;
    }

    // Turn into half of the open clearance (capped at half of max_turn_rad) so we stay well clear of opposite walls.
    const int max_open_turn_steps = std::max(min_spin_steps, total_spin_steps / 2);
    const int target_steps = std::clamp(open_steps / 2, min_spin_steps, std::min(open_steps, max_open_turn_steps));
    const double w_cmd = choose_right ? -w_spin : +w_spin;
    const double duration = static_cast<double>(target_steps) * dt;

    Pose2D target_pose = start_pose;
    for (int k = 0; k < target_steps; ++k) {
        target_pose = step_pose(target_pose, 0.0, w_cmd, dt);
    }

    EscapePlan plan{};
    plan.kind = choose_right ? EscapeKind::TurnRight : EscapeKind::TurnLeft;
    plan.linear_vel = 0.0;
    plan.angular_vel = w_cmd;
    plan.target_yaw = w_cmd * duration;
    plan.target_dist = 0.0;
    plan.grace_yaw = 0.0;
    plan.grace_dist = 0.0;
    plan.started_in_collision = false;
    plan.target_pose = target_pose;
    return plan;
}

std::optional<EscapePlan> plan_reposition(
    const Pose2D& pose,
    const std::function<bool(const Pose2D&)>& is_collision_free,
    const EscapeConfig& config)
{
    if (config.step_dt <= 0.0 || config.reposition_linear_speed <= 0.0 || config.reposition_dist <= 0.0) {
        return std::nullopt;
    }
    if (!is_collision_free(pose)) {
        return std::nullopt;
    }

    const double dt = config.step_dt;
    const double v = std::abs(config.reposition_linear_speed);
    const double w_arc = std::abs(config.arc_angular_speed) * 0.5;

    const double probe_dist = std::max(config.reposition_probe_dist, config.reposition_dist + config.reposition_stop_margin);
    const int max_move_steps = steps_for(config.reposition_dist / v, dt);
    const int probe_steps = steps_for(probe_dist / v, dt);
    const int margin_steps = steps_for(config.reposition_stop_margin / v, dt);
    const int min_move_steps = std::min(max_move_steps, steps_for(config.min_reposition_dist / v, dt));

    if (max_move_steps <= 0 || min_move_steps <= 0) {
        return std::nullopt;
    }

    // Order Backward before Forward so an exact open-space tie pulls back out of the corner.
    const std::array<RepositionCandidate, 6> candidates{{
        {EscapeKind::Backward, 0, -v, 0.0},
        {EscapeKind::Forward, 0, +v, 0.0},
        {EscapeKind::ArcBackRight, 1, -v, +w_arc},
        {EscapeKind::ArcBackLeft, 1, -v, -w_arc},
        {EscapeKind::ArcForwardRight, 1, +v, -w_arc},
        {EscapeKind::ArcForwardLeft, 1, +v, +w_arc},
    }};

    EvaluatedReposition best{};
    for (const auto& cand : candidates) {
        const EvaluatedReposition evaluated = evaluate_reposition_candidate(
            pose, cand, max_move_steps, probe_steps, margin_steps, min_move_steps, dt, is_collision_free);
        if (is_better_reposition(evaluated, best)) {
            best = evaluated;
        }
    }

    if (!best.valid) {
        return std::nullopt;
    }
    return best.plan;
}

}  // namespace vehkernel_nav_behaviors

// SPDX-License-Identifier: GPL-3.0-or-later
// Pure escape maneuver planner for polygon-aware Nav2 recovery (ADR-0029).
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>

namespace vehkernel_nav_behaviors {

struct Pose2D {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
};

enum class EscapeKind : std::uint8_t {
    TurnRight,
    TurnLeft,
    ArcForwardRight,
    ArcForwardLeft,
    ArcBackRight,
    ArcBackLeft,
    Forward,
    Backward,
};

[[nodiscard]] std::string_view escape_kind_name(EscapeKind kind) noexcept;

struct EscapeConfig {
    // Stage 1: unpin / orient away from grazing or close obstacles.
    // Maximum pure-rotation angle evaluated for escape (rad).
    double max_turn_rad{0.60};
    // Extra angular margin rotated past the first collision-free pose (rad).
    double extra_clearance_rad{0.10};
    // Minimum meaningful escape rotation when enough free margin exists (rad).
    double min_turn_rad{0.08};
    // Maximum rotation allowed while exiting an initial grazing collision (rad).
    double max_grace_turn_rad{0.30};
    // Maximum linear travel distance for arc/straight fallback candidates (m).
    double max_arc_dist{0.25};
    // Extra linear travel past the first collision-free pose on arc candidates (m).
    double extra_clearance_dist{0.06};
    // Maximum linear travel allowed while exiting an initial grazing collision (m).
    double max_grace_dist{0.12};
    // Nominal speeds used to generate candidate trajectories.
    double turn_angular_speed{0.55};
    double arc_linear_speed{0.12};
    double arc_angular_speed{0.55};
    // Discrete integration step (s).
    double step_dt{0.05};
    // Minimum free-angle asymmetry between left and right spins when start pose is already free (rad).
    double min_open_asymmetry_rad{0.10};

    // Stage 2: translate away from the pinch point after Stage 1 clears rotation,
    // so the main controller does not immediately rotate back into the same corner.
    double reposition_dist{0.30};
    double reposition_probe_dist{0.80};
    double reposition_stop_margin{0.08};
    double min_reposition_dist{0.08};
    double reposition_linear_speed{0.16};
};

struct EscapePlan {
    EscapeKind kind{EscapeKind::TurnRight};
    // Signed command velocities for the selected maneuver.
    double linear_vel{0.0};
    double angular_vel{0.0};
    // Signed target yaw change (rad) and non-negative target travel distance (m).
    double target_yaw{0.0};
    double target_dist{0.0};
    // Maximum motion permitted before the live footprint must become collision-free.
    double grace_yaw{0.0};
    double grace_dist{0.0};
    // True when the start pose itself was already in collision (wall graze).
    bool started_in_collision{false};
    // Expected collision-free target pose at the end of the maneuver.
    Pose2D target_pose{};
};

// Advance a unicycle pose by (linear_vel, angular_vel) over dt seconds.
[[nodiscard]] Pose2D step_pose(const Pose2D& pose, double linear_vel, double angular_vel, double dt) noexcept;

// Stage 1: select a safe short escape maneuver from start_pose using a polygon collision oracle.
// Returns std::nullopt when no safe escape exists (or when the robot is already surrounded by open space).
[[nodiscard]] std::optional<EscapePlan> plan_escape(
    const Pose2D& start_pose,
    const std::function<bool(const Pose2D&)>& is_collision_free,
    const EscapeConfig& config = EscapeConfig{});

// Stage 2: from a collision-free pose reached after an in-place turn, plan a strictly collision-free
// translation (backward or forward, falling back to gentle arcs) to pull the vehicle out of the corner.
[[nodiscard]] std::optional<EscapePlan> plan_reposition(
    const Pose2D& pose,
    const std::function<bool(const Pose2D&)>& is_collision_free,
    const EscapeConfig& config = EscapeConfig{});

}  // namespace vehkernel_nav_behaviors

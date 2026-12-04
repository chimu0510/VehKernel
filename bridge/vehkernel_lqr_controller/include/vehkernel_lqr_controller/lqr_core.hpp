// SPDX-License-Identifier: GPL-3.0-or-later
// Pure C++20 gain-scheduled discrete-time LQR path-tracking core (Spec 0020, ADR-0029).
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace vehkernel_lqr_controller {

struct Pose2D {
    double x{0.0};
    double y{0.0};
    double theta{0.0};
};

struct Velocity2D {
    double linear_x{0.0};
    double angular_z{0.0};
};

struct LqrCommand {
    double linear_x{0.0};
    double angular_z{0.0};
};

struct LqrConfig {
    // Control loop period T_s (s).
    double control_dt{0.05};

    // Velocity and acceleration limits (differential-drive body frame).
    double vx_max{0.50};
    double vx_min{-0.30};
    double wz_max{1.50};
    double ax_max{1.00};
    double ax_min{-1.00};
    double az_max{2.00};

    // Discrete-time LQR weights: Q = diag(q_lateral, q_heading), R = r_angular.
    double q_lateral{15.0};
    double q_heading{3.0};
    double r_angular{1.0};

    // Spatial-domain gain scheduling reference speed v_ref (m/s).
    // 0.0 disables speed-scaled R (classic constant-R DARE).
    // When > 0.0, GainTable solves DARE with R_eff(v) = r_angular * (max(|v|, v_ref) / |v|)^2
    // and linearly tapers gains to zero below v_min_lqr.
    double gain_schedule_ref_speed{0.0};

    // Gain-scheduling lower speed floor (m/s) and goal/cusp approach speed floor (m/s).
    double v_min_lqr{0.08};
    double min_approach_linear_velocity{0.05};

    // Curvature speed regulation and curvature clamping limits.
    double max_lateral_accel{0.60};
    double min_turning_radius{0.30};
    // Fraction of wz_max allocated to curvature feedforward when bounding curve speed (0, 1],
    // reserving (1 - curvature_wz_fraction) * wz_max for LQR feedback authority.
    double curvature_wz_fraction{1.0};
    // Forward arc-length lookahead window (m) for pre-corner curvature speed reduction.
    double curvature_preview_dist{0.0};

    // Kinematic pose prediction horizon (s) compensating actuator, smoother, and odometry loop lag.
    double prediction_horizon_s{0.0};

    // Angular slew-rate clamping toggle (disable when Nav2 velocity_smoother enforces acc_lim_theta
    // downstream to avoid double slew-limiting phase lag).
    bool enable_angular_slew_limit{true};

    // Remaining arc length threshold to decelerate to zero and switch Reeds-Shepp segments (m).
    double cusp_tolerance{0.08};

    // Large-error linearization guard thresholds (rad, m).
    double slowdown_heading_error{0.35};
    double slowdown_lateral_error{0.20};

    // Angular-rate tracking lag threshold (rad/s): when |w_raw - w_odom| exceeds this threshold
    // (e.g., across an S-curve inflection), linear speed scales down toward v_min_lqr until
    // chassis yaw rate catches up. Set to 0.0 to disable.
    double yaw_rate_lag_threshold{0.35};

    // Goal-arrival in-place heading alignment proportional gain (1/s) and XY tolerance (m).
    double goal_heading_kp{1.8};
    double xy_goal_tolerance{0.25};

    // Direction-aware in-place heading alignment hysteresis thresholds (rad) and minimum angular rate (rad/s)
    // to overcome 4WD tire turning static friction while settling cleanly inside the deadband.
    double heading_align_enter_rad{0.65};
    double heading_align_exit_rad{0.25};
    double min_in_place_angular_vel{0.25};

    // Minimum arc length (m) for a Reeds-Shepp reversal sub-segment; shorter smoother-induced flips are merged.
    double min_reversal_segment_length{0.08};

    // Gain table grid resolution and curvature smoothing half-window (points).
    std::size_t gain_table_bins{32};
    std::size_t curvature_window{3};

    // Curvature feedforward toggle (enabled in normal operation; configurable for A/B tests).
    bool enable_curvature_feedforward{true};
};

struct LqrGains {
    double k_y{0.0};
    double k_theta{0.0};
};

struct DareSolution {
    LqrGains gains{};
    // Symmetric 2x2 Riccati matrix P = [[p00, p01], [p01, p11]].
    double p00{0.0};
    double p01{0.0};
    double p11{0.0};
    double residual{0.0};
    std::size_t iterations{0};
    bool converged{false};
};

enum class SegmentDirection : std::uint8_t {
    Forward,
    Reverse,
};

struct PathPoint {
    Pose2D pose{};
    double arc_length{0.0};     // Cumulative arc length from segment start (m).
    double curvature{0.0};      // Signed kinematic curvature kappa_ref = d(theta)/d(s_signed) (1/m).
    double tangent_theta{0.0};  // Geometric path tangent heading (rad, shifted by pi on reverse segments).
};

struct PathSegment {
    SegmentDirection direction{SegmentDirection::Forward};
    std::vector<PathPoint> points{};
    std::size_t source_start_index{0};
    std::size_t source_end_index{0};
    double total_length{0.0};

    [[nodiscard]] bool is_reverse() const noexcept { return direction == SegmentDirection::Reverse; }
};

struct FrenetProjection {
    Pose2D reference_pose{};
    double e_y{0.0};
    double e_theta{0.0};
    double kappa_ref{0.0};
    double arc_length{0.0};
    double remaining_arc_length{0.0};
    std::size_t point_index{0};
    double segment_t{0.0};
    bool valid{false};
};

struct LqrDebugState {
    double e_y{0.0};
    double e_theta{0.0};
    double kappa_ref{0.0};
    double v_cmd{0.0};
    double w_ff{0.0};
    double w_fb{0.0};
    double w_cmd{0.0};
    std::size_t segment_index{0};
    bool segment_reverse{false};
    double remaining_segment_length{0.0};
    bool goal_heading_aligning{false};
    bool path_heading_aligning{false};
};

struct LqrStepResult {
    LqrCommand command{};
    LqrDebugState debug{};
    bool valid{false};
};

// Optional obstacle speed-regulation override passed into LqrControllerCore::compute_command().
struct LqrObstacleRegulation {
    bool has_speed_cap{false};
    double max_speed{0.0};  // Non-negative speed ceiling (m/s) applied before slew_clamp_linear().
    bool hold_stop{false};  // When true, slews v_target -> 0.0 (preserving curvature while moving, zeroing w_target once stopped).
};

// Wrap an angle in radians to [-pi, pi].
[[nodiscard]] double wrap_angle(double angle) noexcept;

// Advance a unicycle pose by (linear_x, angular_z) over dt seconds (exact arc integration).
[[nodiscard]] Pose2D step_unicycle(const Pose2D& pose, double linear_x, double angular_z, double dt) noexcept;

// Signed geometric three-point Menger curvature for ordered points a -> b -> c (1/m).
// Positive for counter-clockwise (left) turns along the a -> b -> c traversal.
[[nodiscard]] double compute_menger_curvature(const Pose2D& a, const Pose2D& b, const Pose2D& c) noexcept;

// Solve the 2x2 discrete-time algebraic Riccati equation for the linearized Frenet plant:
//   A(v) = [[1, v * dt], [0, 1]], B = [[0], [dt]], Q = diag(q_lateral, q_heading), R = r_angular.
// Uses fixed-tolerance Riccati iteration with zero heap allocation.
[[nodiscard]] DareSolution solve_dare_2x2(
    double speed,
    double dt,
    double q_lateral,
    double q_heading,
    double r_angular,
    double tolerance = 1e-12,
    std::size_t max_iterations = 50000) noexcept;

// Precomputed uniform speed gain table over [v_min_lqr, max(|vx_max|, |vx_min|)] with O(1)
// linear interpolation and zero heap allocation during lookup.
class GainTable {
public:
    [[nodiscard]] bool build(const LqrConfig& config);
    [[nodiscard]] LqrGains lookup(double speed_magnitude) const noexcept;

    [[nodiscard]] bool empty() const noexcept { return gains_.empty(); }
    [[nodiscard]] std::size_t size() const noexcept { return gains_.size(); }
    [[nodiscard]] double min_speed() const noexcept { return min_speed_; }
    [[nodiscard]] double max_speed() const noexcept { return max_speed_; }
    [[nodiscard]] double speed_at(std::size_t index) const noexcept;
    [[nodiscard]] const LqrGains& gains_at(std::size_t index) const noexcept;

private:
    double min_speed_{0.0};
    double max_speed_{0.0};
    double speed_step_{0.0};
    bool scale_below_min_speed_{false};
    std::vector<LqrGains> gains_{};
};

// Splits oriented global paths (e.g. Reeds-Shepp from SmacPlannerHybrid) into contiguous
// monotonic Forward / Reverse segments at direction reversals (cusps), precomputing arc length
// and smoothed clamped Menger curvature along each segment.
class PathSegmenter {
public:
    [[nodiscard]] static std::vector<PathSegment> segment(
        std::span<const Pose2D> path,
        double min_turning_radius,
        std::size_t curvature_window,
        double min_reversal_segment_length = 0.08);

    [[nodiscard]] static std::vector<PathSegment> segment(
        std::span<const Pose2D> path,
        const LqrConfig& config);
};

// Project a robot pose onto a monotonic path segment in the reference Frenet frame.
// When max_forward_arc > 0, limits the search to edges starting at or after start_index
// within max_forward_arc meters of segment[start_index].arc_length.
[[nodiscard]] FrenetProjection project_onto_segment(
    const Pose2D& pose,
    const PathSegment& segment,
    std::size_t start_index = 0,
    double max_forward_arc = 0.0) noexcept;

// Compute the deterministic, slew-rate-clamped longitudinal velocity command for one step.
[[nodiscard]] double compute_longitudinal_speed(
    const LqrConfig& config,
    bool reverse,
    double kappa_ref,
    double remaining_arc_length,
    double abs_e_y,
    double abs_e_theta,
    double prev_linear_x,
    bool stop_at_end) noexcept;

// Stateful pure-C++20 LQR path controller core.
// Configuration and path segmentation allocate during configure() / set_path();
// compute_command() performs zero heap allocations.
class LqrControllerCore {
public:
    LqrControllerCore() = default;
    explicit LqrControllerCore(const LqrConfig& config);

    [[nodiscard]] bool configure(const LqrConfig& config);
    [[nodiscard]] bool is_configured() const noexcept { return configured_; }
    [[nodiscard]] const LqrConfig& config() const noexcept { return config_; }

    [[nodiscard]] const GainTable& gain_table() const noexcept { return gain_table_; }
    [[nodiscard]] LqrGains lookup_gains(double speed_magnitude) const noexcept;

    [[nodiscard]] bool set_path(std::span<const Pose2D> path);
    void reset() noexcept;
    void reset_command_state() noexcept;

    [[nodiscard]] bool has_path() const noexcept { return !segments_.empty(); }
    [[nodiscard]] std::size_t segment_count() const noexcept { return segments_.size(); }
    [[nodiscard]] std::size_t active_segment_index() const noexcept { return state_.active_segment_index; }
    [[nodiscard]] const std::vector<PathSegment>& segments() const noexcept { return segments_; }

    // Compute nominal pre-slew command without mutating tracking or command state.
    [[nodiscard]] LqrStepResult preview_nominal_command(
        const Pose2D& current_pose,
        const Velocity2D& current_velocity) const noexcept;

    [[nodiscard]] LqrStepResult compute_command(
        const Pose2D& current_pose,
        const Velocity2D& current_velocity,
        const LqrObstacleRegulation& regulation = LqrObstacleRegulation{}) noexcept;

private:
    struct TrackingState {
        std::size_t active_segment_index{0};
        std::size_t active_point_index{0};
        bool has_projection{false};
        bool cusp_stopping{false};
        bool goal_xy_reached{false};
        bool path_heading_aligning{false};
    };

    [[nodiscard]] LqrStepResult evaluate_step(
        const Pose2D& current_pose,
        const Velocity2D& current_velocity,
        TrackingState& state,
        bool commit_state,
        const LqrObstacleRegulation& regulation) const noexcept;

    void reset_tracking_state() noexcept;

    LqrConfig config_{};
    GainTable gain_table_{};
    bool configured_{false};

    std::vector<PathSegment> segments_{};
    TrackingState state_{};
    Velocity2D last_cmd_{};
    bool has_last_cmd_{false};
};

}  // namespace vehkernel_lqr_controller

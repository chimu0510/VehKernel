// SPDX-License-Identifier: GPL-3.0-or-later
// Pure C++20 gain-scheduled discrete-time LQR path-tracking core (Spec 0020, ADR-0029).
#include "vehkernel_lqr_controller/lqr_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <tuple>

namespace vehkernel_lqr_controller {

namespace {

constexpr double kMinPointSpacing = 1e-6;
constexpr double kCurvatureEpsilon = 1e-6;
constexpr double kZeroSpeedTolerance = 1e-6;
constexpr double kLocalSearchForwardArc = 2.0;
constexpr double kLocalSearchFallbackDist = 1.0;
constexpr double kInPlaceDeadbandLowRad = 0.02;
constexpr double kInPlaceDeadbandHighRad = 0.05;
constexpr double kGoalOvershootMarginM = 0.02;
constexpr double kGoalApproachMarginRatio = 0.35;
constexpr double kYawRateLagDecaySpan = 0.65;
constexpr double kHoldStopZeroAngularVelMps = 0.05;

[[nodiscard]] bool is_valid_config(const LqrConfig& config) noexcept
{
    const bool all_finite =
        std::isfinite(config.control_dt) && std::isfinite(config.vx_max) && std::isfinite(config.vx_min) &&
        std::isfinite(config.wz_max) && std::isfinite(config.ax_max) && std::isfinite(config.ax_min) &&
        std::isfinite(config.az_max) && std::isfinite(config.q_lateral) && std::isfinite(config.q_heading) &&
        std::isfinite(config.r_angular) && std::isfinite(config.gain_schedule_ref_speed) &&
        std::isfinite(config.v_min_lqr) &&
        std::isfinite(config.min_approach_linear_velocity) && std::isfinite(config.max_lateral_accel) &&
        std::isfinite(config.min_turning_radius) && std::isfinite(config.curvature_wz_fraction) &&
        std::isfinite(config.curvature_preview_dist) && std::isfinite(config.prediction_horizon_s) &&
        std::isfinite(config.cusp_tolerance) &&
        std::isfinite(config.slowdown_heading_error) && std::isfinite(config.slowdown_lateral_error) &&
        std::isfinite(config.yaw_rate_lag_threshold) &&
        std::isfinite(config.goal_heading_kp) && std::isfinite(config.xy_goal_tolerance) &&
        std::isfinite(config.heading_align_enter_rad) && std::isfinite(config.heading_align_exit_rad) &&
        std::isfinite(config.min_in_place_angular_vel) && std::isfinite(config.min_reversal_segment_length);
    if (!all_finite) {
        return false;
    }

    if (config.control_dt <= 0.0) {
        return false;
    }
    if (config.vx_max < 0.0 || config.vx_min > 0.0 || std::max(config.vx_max, -config.vx_min) <= 0.0) {
        return false;
    }
    if (config.wz_max <= 0.0 || config.ax_max <= 0.0 || config.ax_min >= 0.0 || config.az_max <= 0.0) {
        return false;
    }
    if (config.q_lateral <= 0.0 || config.q_heading <= 0.0 || config.r_angular <= 0.0 ||
        config.gain_schedule_ref_speed < 0.0) {
        return false;
    }
    if (config.v_min_lqr <= 0.0 || config.min_approach_linear_velocity < 0.0) {
        return false;
    }
    if (config.max_lateral_accel <= 0.0 || config.min_turning_radius <= 0.0) {
        return false;
    }
    if (config.curvature_wz_fraction <= 0.0 || config.curvature_wz_fraction > 1.0) {
        return false;
    }
    if (config.curvature_preview_dist < 0.0 || config.prediction_horizon_s < 0.0) {
        return false;
    }
    if (config.cusp_tolerance < 0.0 || config.slowdown_heading_error <= 0.0 || config.slowdown_lateral_error <= 0.0 ||
        config.yaw_rate_lag_threshold < 0.0) {
        return false;
    }
    if (config.goal_heading_kp < 0.0 || config.xy_goal_tolerance < 0.0) {
        return false;
    }
    if (config.heading_align_exit_rad <= 0.0 || config.heading_align_enter_rad < config.heading_align_exit_rad) {
        return false;
    }
    if (config.min_in_place_angular_vel < 0.0 || config.min_reversal_segment_length < 0.0) {
        return false;
    }
    if (config.gain_table_bins < 2 || config.curvature_window < 1) {
        return false;
    }
    return true;
}

[[nodiscard]] double slew_clamp_linear(double target_v, double prev_v, const LqrConfig& config) noexcept
{
    const double dt = config.control_dt;
    const double accel_mag = std::abs(config.ax_max);
    const double decel_mag = std::abs(config.ax_min);
    const double max_increase = (prev_v < 0.0 ? decel_mag : accel_mag) * dt;
    const double max_decrease = (prev_v > 0.0 ? decel_mag : accel_mag) * dt;
    const double slewed = std::clamp(target_v, prev_v - max_decrease, prev_v + max_increase);
    return std::clamp(slewed, config.vx_min, config.vx_max);
}

[[nodiscard]] double slew_clamp_angular(double target_w, double prev_w, const LqrConfig& config) noexcept
{
    if (!config.enable_angular_slew_limit) {
        return std::clamp(target_w, -config.wz_max, config.wz_max);
    }
    const double max_delta = std::abs(config.az_max) * config.control_dt;
    const double slewed = std::clamp(target_w, prev_w - max_delta, prev_w + max_delta);
    return std::clamp(slewed, -config.wz_max, config.wz_max);
}

[[nodiscard]] double compute_hold_stop_angular_target(
    double v_cmd,
    const Velocity2D& prev_cmd,
    const LqrConfig& config) noexcept
{
    // Preserve turning curvature while still translating above kHoldStopZeroAngularVelMps so curved
    // forward/reverse braking does not straighten into an obstacle; zero w_target once stopped.
    if (std::abs(v_cmd) > kHoldStopZeroAngularVelMps && std::abs(prev_cmd.linear_x) > 1e-4) {
        return std::clamp(prev_cmd.angular_z * (v_cmd / prev_cmd.linear_x), -config.wz_max, config.wz_max);
    }
    return 0.0;
}

[[nodiscard]] double linear_error_scale(double abs_error, double threshold) noexcept
{
    if (abs_error <= threshold) {
        return 1.0;
    }
    // Linearly decay from 1.0 at threshold down to 0.0 at 2 * threshold.
    const double ratio = (abs_error - threshold) / threshold;
    return std::clamp(1.0 - ratio, 0.0, 1.0);
}

[[nodiscard]] double compute_curvature_speed_limit(const LqrConfig& config, double abs_kappa) noexcept
{
    const double v_curv_ay = std::sqrt(std::max(0.0, config.max_lateral_accel) / (abs_kappa + kCurvatureEpsilon));
    const double wz_budget = std::max(0.0, config.wz_max * config.curvature_wz_fraction);
    const double v_curv_wz = wz_budget / (abs_kappa + kCurvatureEpsilon);
    return std::min(v_curv_ay, v_curv_wz);
}

[[nodiscard]] double compute_longitudinal_speed_target(
    const LqrConfig& config,
    bool reverse,
    double v_curv_limit,
    double remaining_arc_length,
    double abs_e_y,
    double abs_e_theta,
    double v_obstacle_cap,
    bool has_obstacle_cap,
    bool stop_at_end) noexcept
{
    if (stop_at_end) {
        return 0.0;
    }

    const double v_max_dir = reverse ? std::max(0.0, -config.vx_min) : std::max(0.0, config.vx_max);
    if (v_max_dir <= 0.0) {
        return 0.0;
    }

    // 1. Curvature bound (from local curvature or braking-envelope preview).
    double v_mag = std::min(v_max_dir, std::max(0.0, v_curv_limit));

    // 2. Stop / cusp deceleration ramp from remaining arc length.
    const double decel_mag = std::abs(config.ax_min);
    const double d_rem = std::max(0.0, remaining_arc_length);
    const double v_stop = std::max(config.min_approach_linear_velocity, std::sqrt(2.0 * decel_mag * d_rem));
    v_mag = std::min(v_mag, v_stop);

    // 3. Large-error linearization guard: scale speed linearly toward v_min_lqr under large errors.
    const double scale_theta = linear_error_scale(std::abs(abs_e_theta), config.slowdown_heading_error);
    const double scale_y = linear_error_scale(std::abs(abs_e_y), config.slowdown_lateral_error);
    const double error_scale = std::min(scale_theta, scale_y);
    if (v_mag > config.v_min_lqr) {
        v_mag = config.v_min_lqr + (error_scale * (v_mag - config.v_min_lqr));
    }

    // 4. Optional obstacle speed ceiling applied before slew-rate clamping so last_cmd_ stays
    //    synchronized with the regulated command and GainTable / w_ff track the reduced speed.
    if (has_obstacle_cap) {
        v_mag = std::min(v_mag, std::max(0.0, v_obstacle_cap));
    }

    return reverse ? -v_mag : v_mag;
}

[[nodiscard]] double compute_in_place_angular_target(
    double e_theta,
    double kp,
    double min_vel,
    double wz_max) noexcept
{
    const double abs_err = std::abs(e_theta);
    double w_mag = std::min(kp * abs_err, wz_max);
    if (min_vel > 0.0 && abs_err > kInPlaceDeadbandLowRad) {
        const double blend = std::clamp(
            (abs_err - kInPlaceDeadbandLowRad) / (kInPlaceDeadbandHighRad - kInPlaceDeadbandLowRad), 0.0, 1.0);
        const double floor_vel = std::min(min_vel * blend, wz_max);
        w_mag = std::max(w_mag, floor_vel);
    }
    return (e_theta >= 0.0) ? -w_mag : w_mag;
}

struct IndexedPose {
    Pose2D pose{};
    std::size_t source_index{0};
};

void populate_segment_geometry(PathSegment& segment, double min_turning_radius, std::size_t curvature_window)
{
    const std::size_t count = segment.points.size();
    if (count == 0) {
        segment.total_length = 0.0;
        return;
    }

    segment.points[0].arc_length = 0.0;
    for (std::size_t i = 1; i < count; ++i) {
        const double dx = segment.points[i].pose.x - segment.points[i - 1].pose.x;
        const double dy = segment.points[i].pose.y - segment.points[i - 1].pose.y;
        segment.points[i].arc_length = segment.points[i - 1].arc_length + std::hypot(dx, dy);
    }
    segment.total_length = segment.points.back().arc_length;

    const double reverse_offset = segment.is_reverse() ? std::numbers::pi : 0.0;
    if (count == 1) {
        segment.points[0].tangent_theta = wrap_angle(segment.points[0].pose.theta);
        segment.points[0].curvature = 0.0;
        return;
    }

    auto chord_heading = [reverse_offset](const Pose2D& from, const Pose2D& to, double fallback) noexcept {
        const double dx = to.x - from.x;
        const double dy = to.y - from.y;
        if (std::hypot(dx, dy) < kMinPointSpacing) {
            return wrap_angle(fallback);
        }
        return wrap_angle(std::atan2(dy, dx) + reverse_offset);
    };

    if (count == 2) {
        const double edge = chord_heading(segment.points[0].pose, segment.points[1].pose, segment.points[0].pose.theta);
        segment.points[0].tangent_theta = edge;
        segment.points[1].tangent_theta = edge;
        segment.points[0].curvature = 0.0;
        segment.points[1].curvature = 0.0;
        return;
    }

    const std::size_t stride_cap = std::max<std::size_t>(1, curvature_window);
    const std::size_t tangent_stride_cap = std::max<std::size_t>(1, stride_cap / 2);

    for (std::size_t i = 1; i + 1 < count; ++i) {
        const std::size_t t_stride = std::min({tangent_stride_cap, i, count - 1 - i});
        segment.points[i].tangent_theta = chord_heading(
            segment.points[i - t_stride].pose, segment.points[i + t_stride].pose, segment.points[i].pose.theta);
    }
    const double start_edge =
        chord_heading(segment.points[0].pose, segment.points[1].pose, segment.points[0].pose.theta);
    segment.points[0].tangent_theta =
        wrap_angle(start_edge + wrap_angle(start_edge - segment.points[1].tangent_theta));
    const double end_edge = chord_heading(
        segment.points[count - 2].pose, segment.points[count - 1].pose, segment.points[count - 1].pose.theta);
    segment.points[count - 1].tangent_theta =
        wrap_angle(end_edge + wrap_angle(end_edge - segment.points[count - 2].tangent_theta));

    std::vector<double> raw_kappa(count, 0.0);
    for (std::size_t i = 1; i + 1 < count; ++i) {
        const std::size_t stride = std::min({stride_cap, i, count - 1 - i});
        raw_kappa[i] = compute_menger_curvature(
            segment.points[i - stride].pose, segment.points[i].pose, segment.points[i + stride].pose);
    }
    raw_kappa[0] = raw_kappa[1];
    raw_kappa[count - 1] = raw_kappa[count - 2];

    const std::size_t smooth_radius = stride_cap / 2;
    const double max_kappa = (min_turning_radius > kCurvatureEpsilon) ? (1.0 / min_turning_radius) : 1e6;
    const double direction_sign = segment.is_reverse() ? -1.0 : 1.0;

    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t lo = (i > smooth_radius) ? (i - smooth_radius) : 0;
        const std::size_t hi = std::min(count - 1, i + smooth_radius);
        double sum = 0.0;
        for (std::size_t j = lo; j <= hi; ++j) {
            sum += raw_kappa[j];
        }
        const double smoothed = sum / static_cast<double>(hi - lo + 1);
        segment.points[i].curvature = std::clamp(direction_sign * smoothed, -max_kappa, max_kappa);
    }
}

}  // namespace

double wrap_angle(double angle) noexcept
{
    if (!std::isfinite(angle)) {
        return 0.0;
    }
    return std::remainder(angle, 2.0 * std::numbers::pi);
}

Pose2D step_unicycle(const Pose2D& pose, double linear_x, double angular_z, double dt) noexcept
{
    Pose2D next = pose;
    if (std::abs(angular_z) < 1e-6) {
        next.x += linear_x * dt * std::cos(pose.theta);
        next.y += linear_x * dt * std::sin(pose.theta);
        next.theta = wrap_angle(pose.theta);
        return next;
    }
    const double next_theta = pose.theta + angular_z * dt;
    const double radius = linear_x / angular_z;
    next.x += radius * (std::sin(next_theta) - std::sin(pose.theta));
    next.y -= radius * (std::cos(next_theta) - std::cos(pose.theta));
    next.theta = wrap_angle(next_theta);
    return next;
}

double compute_menger_curvature(const Pose2D& a, const Pose2D& b, const Pose2D& c) noexcept
{
    const double v1x = b.x - a.x;
    const double v1y = b.y - a.y;
    const double v2x = c.x - b.x;
    const double v2y = c.y - b.y;
    const double v3x = c.x - a.x;
    const double v3y = c.y - a.y;

    const double l1 = std::hypot(v1x, v1y);
    const double l2 = std::hypot(v2x, v2y);
    const double l3 = std::hypot(v3x, v3y);
    const double denom = l1 * l2 * l3;
    if (denom < 1e-12) {
        return 0.0;
    }

    const double twice_signed_area = (v1x * v2y) - (v1y * v2x);
    return (2.0 * twice_signed_area) / denom;
}

DareSolution solve_dare_2x2(
    double speed,
    double dt,
    double q_lateral,
    double q_heading,
    double r_angular,
    double tolerance,
    std::size_t max_iterations) noexcept
{
    DareSolution sol{};
    const bool valid = std::isfinite(speed) && std::isfinite(dt) && std::isfinite(q_lateral) &&
                       std::isfinite(q_heading) && std::isfinite(r_angular) && std::isfinite(tolerance) &&
                       std::abs(speed) > 0.0 && dt > 0.0 && q_lateral > 0.0 && q_heading > 0.0 && r_angular > 0.0 &&
                       tolerance > 0.0 && max_iterations > 0;
    if (!valid) {
        return sol;
    }

    const double a = speed * dt;
    const double b = dt;

    double p00 = q_lateral;
    double p01 = 0.0;
    double p11 = q_heading;

    for (std::size_t iter = 1; iter <= max_iterations; ++iter) {
        const double s = r_angular + (b * b * p11);
        const double g0 = b * p01;
        const double g1 = b * ((a * p01) + p11);

        const double p00_next = p00 - ((g0 * g0) / s) + q_lateral;
        const double p01_next = ((a * p00) + p01) - ((g0 * g1) / s);
        const double p11_next = ((a * a * p00) + (2.0 * a * p01) + p11) - ((g1 * g1) / s) + q_heading;

        if (!std::isfinite(p00_next) || !std::isfinite(p01_next) || !std::isfinite(p11_next)) {
            sol.iterations = iter;
            return sol;
        }

        const double residual = std::max({
            std::abs(p00_next - p00),
            std::abs(p01_next - p01),
            std::abs(p11_next - p11),
        });

        p00 = p00_next;
        p01 = p01_next;
        p11 = p11_next;
        sol.iterations = iter;
        sol.residual = residual;

        if (residual <= tolerance) {
            const double s_final = r_angular + (b * b * p11);
            sol.gains.k_y = (b * p01) / s_final;
            sol.gains.k_theta = (b * ((a * p01) + p11)) / s_final;
            sol.p00 = p00;
            sol.p01 = p01;
            sol.p11 = p11;
            sol.converged = true;
            return sol;
        }
    }

    const double s_final = r_angular + (b * b * p11);
    sol.gains.k_y = (b * p01) / s_final;
    sol.gains.k_theta = (b * ((a * p01) + p11)) / s_final;
    sol.p00 = p00;
    sol.p01 = p01;
    sol.p11 = p11;
    sol.converged = false;
    return sol;
}

bool GainTable::build(const LqrConfig& config)
{
    if (!is_valid_config(config)) {
        return false;
    }

    const double v_min = config.v_min_lqr;
    const double v_peak = std::max(std::abs(config.vx_max), std::abs(config.vx_min));
    const double v_max = std::max(v_min, v_peak);
    const std::size_t bins = config.gain_table_bins;
    const double step = (v_max - v_min) / static_cast<double>(bins - 1);

    std::vector<LqrGains> next_gains;
    next_gains.reserve(bins);

    for (std::size_t i = 0; i < bins; ++i) {
        const double speed = (i + 1 == bins) ? v_max : (v_min + (step * static_cast<double>(i)));
        double r_eff = config.r_angular;
        if (config.gain_schedule_ref_speed > 0.0) {
            const double ratio = std::max(speed, config.gain_schedule_ref_speed) / speed;
            r_eff *= ratio * ratio;
        }
        const DareSolution sol =
            solve_dare_2x2(speed, config.control_dt, config.q_lateral, config.q_heading, r_eff);
        if (!sol.converged) {
            return false;
        }
        next_gains.push_back(sol.gains);
    }

    min_speed_ = v_min;
    max_speed_ = v_max;
    speed_step_ = step;
    scale_below_min_speed_ = (config.gain_schedule_ref_speed > 0.0);
    gains_ = std::move(next_gains);
    return true;
}

LqrGains GainTable::lookup(double speed_magnitude) const noexcept
{
    if (gains_.empty()) {
        return LqrGains{};
    }
    const double abs_v = std::abs(speed_magnitude);
    if (scale_below_min_speed_ && min_speed_ > 0.0 && abs_v < min_speed_) {
        const double scale = abs_v / min_speed_;
        return LqrGains{
            .k_y = gains_.front().k_y * scale,
            .k_theta = gains_.front().k_theta * scale,
        };
    }
    if (gains_.size() == 1 || speed_step_ <= 1e-12) {
        return gains_.front();
    }

    const double v = std::clamp(abs_v, min_speed_, max_speed_);
    const double pos = (v - min_speed_) / speed_step_;
    const std::size_t max_lo = gains_.size() - 2;
    const auto lo = std::min(max_lo, static_cast<std::size_t>(pos));
    const double alpha = std::clamp(pos - static_cast<double>(lo), 0.0, 1.0);

    const LqrGains& g0 = gains_[lo];
    const LqrGains& g1 = gains_[lo + 1];
    return LqrGains{
        .k_y = g0.k_y + (alpha * (g1.k_y - g0.k_y)),
        .k_theta = g0.k_theta + (alpha * (g1.k_theta - g0.k_theta)),
    };
}

double GainTable::speed_at(std::size_t index) const noexcept
{
    if (gains_.empty() || index >= gains_.size()) {
        return 0.0;
    }
    if (index + 1 == gains_.size()) {
        return max_speed_;
    }
    return min_speed_ + (speed_step_ * static_cast<double>(index));
}

const LqrGains& GainTable::gains_at(std::size_t index) const noexcept
{
    static constexpr LqrGains kEmptyGains{};
    if (index >= gains_.size()) {
        return kEmptyGains;
    }
    return gains_[index];
}

std::vector<PathSegment> PathSegmenter::segment(
    std::span<const Pose2D> path,
    double min_turning_radius,
    std::size_t curvature_window,
    double min_reversal_segment_length)
{
    std::vector<PathSegment> segments;
    if (path.empty()) {
        return segments;
    }

    std::vector<IndexedPose> unique;
    unique.reserve(path.size());
    unique.push_back(IndexedPose{.pose = path[0], .source_index = 0});
    unique.back().pose.theta = wrap_angle(unique.back().pose.theta);

    for (std::size_t i = 1; i < path.size(); ++i) {
        const double dx = path[i].x - unique.back().pose.x;
        const double dy = path[i].y - unique.back().pose.y;
        if (std::hypot(dx, dy) >= kMinPointSpacing) {
            Pose2D pose = path[i];
            pose.theta = wrap_angle(pose.theta);
            unique.push_back(IndexedPose{.pose = pose, .source_index = i});
        } else if (i + 1 == path.size()) {
            // Preserve the final pose heading and source index if the last pose duplicates the previous XY.
            unique.back().pose.theta = wrap_angle(path[i].theta);
            unique.back().source_index = i;
        }
    }

    if (unique.size() == 1) {
        PathSegment seg{};
        seg.direction = SegmentDirection::Forward;
        seg.source_start_index = 0;
        seg.source_end_index = path.size() - 1;
        seg.points.push_back(PathPoint{
            .pose = unique[0].pose,
            .arc_length = 0.0,
            .curvature = 0.0,
            .tangent_theta = unique[0].pose.theta,
        });
        seg.total_length = 0.0;
        segments.push_back(std::move(seg));
        return segments;
    }

    const std::size_t step_count = unique.size() - 1;
    std::vector<SegmentDirection> step_dirs(step_count, SegmentDirection::Forward);
    std::vector<double> step_lengths(step_count, 0.0);
    for (std::size_t k = 0; k < step_count; ++k) {
        const double dx = unique[k + 1].pose.x - unique[k].pose.x;
        const double dy = unique[k + 1].pose.y - unique[k].pose.y;
        step_lengths[k] = std::hypot(dx, dy);
        const double dot_start = (dx * std::cos(unique[k].pose.theta)) + (dy * std::sin(unique[k].pose.theta));
        const double dot_end = (dx * std::cos(unique[k + 1].pose.theta)) + (dy * std::sin(unique[k + 1].pose.theta));
        const double dot_avg = 0.5 * (dot_start + dot_end);

        if (std::abs(dot_avg) > 1e-9) {
            step_dirs[k] = (dot_avg >= 0.0) ? SegmentDirection::Forward : SegmentDirection::Reverse;
        } else if (std::abs(dot_start) > 1e-9) {
            step_dirs[k] = (dot_start >= 0.0) ? SegmentDirection::Forward : SegmentDirection::Reverse;
        } else if (k > 0) {
            step_dirs[k] = step_dirs[k - 1];
        } else {
            step_dirs[k] = SegmentDirection::Forward;
        }
    }

    struct DirRun {
        SegmentDirection direction{SegmentDirection::Forward};
        std::size_t start{0};
        std::size_t end{0};
        double length{0.0};
    };

    std::vector<DirRun> runs;
    std::size_t run_start = 0;
    while (run_start < step_count) {
        std::size_t run_end = run_start;
        double run_len = step_lengths[run_start];
        while (run_end + 1 < step_count && step_dirs[run_end + 1] == step_dirs[run_start]) {
            ++run_end;
            run_len += step_lengths[run_end];
        }
        runs.push_back(DirRun{
            .direction = step_dirs[run_start],
            .start = run_start,
            .end = run_end,
            .length = run_len,
        });
        run_start = run_end + 1;
    }

    // Absorb spurious micro-segments caused by planner path smoothing into their longer neighbor
    // so the vehicle never rocks back and forth at noisy direction flips.
    if (min_reversal_segment_length > 0.0) {
        while (runs.size() > 1) {
            std::size_t shortest_idx = runs.size();
            double shortest_len = min_reversal_segment_length;
            for (std::size_t i = 0; i < runs.size(); ++i) {
                if (runs[i].length < shortest_len) {
                    shortest_len = runs[i].length;
                    shortest_idx = i;
                }
            }
            if (shortest_idx == runs.size()) {
                break;
            }

            const bool has_prev = shortest_idx > 0;
            const bool has_next = (shortest_idx + 1) < runs.size();
            SegmentDirection absorbed_dir = runs[shortest_idx].direction;
            if (has_prev && has_next) {
                absorbed_dir = (runs[shortest_idx - 1].length >= runs[shortest_idx + 1].length)
                                   ? runs[shortest_idx - 1].direction
                                   : runs[shortest_idx + 1].direction;
            } else if (has_prev) {
                absorbed_dir = runs[shortest_idx - 1].direction;
            } else if (has_next) {
                absorbed_dir = runs[shortest_idx + 1].direction;
            }
            runs[shortest_idx].direction = absorbed_dir;

            std::vector<DirRun> merged;
            merged.reserve(runs.size());
            for (const auto& run : runs) {
                if (!merged.empty() && merged.back().direction == run.direction) {
                    merged.back().end = run.end;
                    merged.back().length += run.length;
                } else {
                    merged.push_back(run);
                }
            }
            runs = std::move(merged);
        }
    }

    segments.reserve(runs.size());
    for (const auto& run : runs) {
        PathSegment seg{};
        seg.direction = run.direction;
        seg.source_start_index = unique[run.start].source_index;
        seg.source_end_index = unique[run.end + 1].source_index;
        seg.points.reserve(run.end - run.start + 2);
        // Drop absorbed opposite-direction jitter steps so chord tangents stay monotonic
        // (avoiding single-point ~180 deg heading glitches at absorbed micro-reversals).
        for (std::size_t idx = run.start; idx <= run.end + 1; ++idx) {
            const bool is_last = (idx == run.end + 1);
            if (!is_last && step_dirs[idx] != run.direction) {
                continue;
            }
            if (!seg.points.empty()) {
                const double dx = unique[idx].pose.x - seg.points.back().pose.x;
                const double dy = unique[idx].pose.y - seg.points.back().pose.y;
                if (std::hypot(dx, dy) < kMinPointSpacing) {
                    if (is_last) {
                        seg.points.back().pose = unique[idx].pose;
                    }
                    continue;
                }
            }
            seg.points.push_back(PathPoint{.pose = unique[idx].pose, .arc_length = 0.0, .curvature = 0.0});
        }
        if (seg.points.empty()) {
            seg.points.push_back(PathPoint{.pose = unique[run.end + 1].pose, .arc_length = 0.0, .curvature = 0.0});
        }
        populate_segment_geometry(seg, min_turning_radius, curvature_window);
        segments.push_back(std::move(seg));
    }

    return segments;
}

std::vector<PathSegment> PathSegmenter::segment(std::span<const Pose2D> path, const LqrConfig& config)
{
    return segment(path, config.min_turning_radius, config.curvature_window, config.min_reversal_segment_length);
}

FrenetProjection project_onto_segment(
    const Pose2D& pose,
    const PathSegment& segment,
    std::size_t start_index,
    double max_forward_arc) noexcept
{
    FrenetProjection out{};
    const std::size_t count = segment.points.size();
    if (count == 0) {
        return out;
    }

    if (count == 1) {
        const Pose2D& ref = segment.points[0].pose;
        const double dx = pose.x - ref.x;
        const double dy = pose.y - ref.y;
        out.reference_pose = ref;
        out.e_y = (-std::sin(ref.theta) * dx) + (std::cos(ref.theta) * dy);
        out.e_theta = wrap_angle(pose.theta - ref.theta);
        out.kappa_ref = segment.points[0].curvature;
        out.arc_length = 0.0;
        out.remaining_arc_length = 0.0;
        out.point_index = 0;
        out.segment_t = 0.0;
        out.valid = true;
        return out;
    }

    const std::size_t begin_idx = std::min(start_index, count - 2);
    const double origin_arc = segment.points[begin_idx].arc_length;

    double best_dist_sq = std::numeric_limits<double>::infinity();
    std::size_t best_idx = begin_idx;
    double best_t = 0.0;

    for (std::size_t i = begin_idx; i + 1 < count; ++i) {
        if (max_forward_arc > 0.0 && i > begin_idx && (segment.points[i].arc_length - origin_arc) > max_forward_arc) {
            break;
        }

        const Pose2D& p0 = segment.points[i].pose;
        const Pose2D& p1 = segment.points[i + 1].pose;
        const double ex = p1.x - p0.x;
        const double ey = p1.y - p0.y;
        const double edge_len_sq = (ex * ex) + (ey * ey);

        double t = 0.0;
        if (edge_len_sq > 1e-12) {
            const double px = pose.x - p0.x;
            const double py = pose.y - p0.y;
            t = std::clamp(((px * ex) + (py * ey)) / edge_len_sq, 0.0, 1.0);
        }

        const double proj_x = p0.x + (t * ex);
        const double proj_y = p0.y + (t * ey);
        const double dx = pose.x - proj_x;
        const double dy = pose.y - proj_y;
        const double dist_sq = (dx * dx) + (dy * dy);

        if (dist_sq < best_dist_sq) {
            best_dist_sq = dist_sq;
            best_idx = i;
            best_t = t;
        }
    }

    const PathPoint& a = segment.points[best_idx];
    const PathPoint& b = segment.points[best_idx + 1];

    Pose2D ref{};
    ref.x = a.pose.x + (best_t * (b.pose.x - a.pose.x));
    ref.y = a.pose.y + (best_t * (b.pose.y - a.pose.y));
    ref.theta = wrap_angle(a.tangent_theta + (best_t * wrap_angle(b.tangent_theta - a.tangent_theta)));

    const double arc_s = a.arc_length + (best_t * (b.arc_length - a.arc_length));
    const double dx = pose.x - ref.x;
    const double dy = pose.y - ref.y;

    out.reference_pose = ref;
    out.e_y = (-std::sin(ref.theta) * dx) + (std::cos(ref.theta) * dy);
    out.e_theta = wrap_angle(pose.theta - ref.theta);
    out.kappa_ref = a.curvature + (best_t * (b.curvature - a.curvature));
    out.arc_length = arc_s;
    out.remaining_arc_length = std::max(0.0, segment.total_length - arc_s);
    out.point_index = best_idx;
    out.segment_t = best_t;
    out.valid = true;
    return out;
}

double compute_longitudinal_speed(
    const LqrConfig& config,
    bool reverse,
    double kappa_ref,
    double remaining_arc_length,
    double abs_e_y,
    double abs_e_theta,
    double prev_linear_x,
    bool stop_at_end) noexcept
{
    const double v_curv_limit = compute_curvature_speed_limit(config, std::abs(kappa_ref));
    const double v_target = compute_longitudinal_speed_target(
        config,
        reverse,
        v_curv_limit,
        remaining_arc_length,
        abs_e_y,
        abs_e_theta,
        0.0,
        false,
        stop_at_end);
    return slew_clamp_linear(v_target, prev_linear_x, config);
}

LqrControllerCore::LqrControllerCore(const LqrConfig& config)
{
    (void)configure(config);
}

bool LqrControllerCore::configure(const LqrConfig& config)
{
    GainTable next_table;
    if (!next_table.build(config)) {
        return false;
    }

    config_ = config;
    gain_table_ = std::move(next_table);
    configured_ = true;
    return true;
}

LqrGains LqrControllerCore::lookup_gains(double speed_magnitude) const noexcept
{
    return gain_table_.lookup(speed_magnitude);
}

bool LqrControllerCore::set_path(std::span<const Pose2D> path)
{
    segments_ = PathSegmenter::segment(path, config_);
    if (segments_.empty()) {
        reset();
        return false;
    }
    reset_tracking_state();
    return true;
}

void LqrControllerCore::reset_tracking_state() noexcept
{
    state_ = TrackingState{};
}

void LqrControllerCore::reset_command_state() noexcept
{
    last_cmd_ = Velocity2D{};
    has_last_cmd_ = false;
}

void LqrControllerCore::reset() noexcept
{
    reset_tracking_state();
    reset_command_state();
}

LqrStepResult LqrControllerCore::preview_nominal_command(
    const Pose2D& current_pose,
    const Velocity2D& current_velocity) const noexcept
{
    TrackingState local_state = state_;
    return evaluate_step(current_pose, current_velocity, local_state, false, LqrObstacleRegulation{});
}

LqrStepResult LqrControllerCore::compute_command(
    const Pose2D& current_pose,
    const Velocity2D& current_velocity,
    const LqrObstacleRegulation& regulation) noexcept
{
    LqrStepResult result = evaluate_step(current_pose, current_velocity, state_, true, regulation);
    if (result.valid) {
        last_cmd_ = Velocity2D{.linear_x = result.command.linear_x, .angular_z = result.command.angular_z};
        has_last_cmd_ = true;
    }
    return result;
}

LqrStepResult LqrControllerCore::evaluate_step(
    const Pose2D& current_pose,
    const Velocity2D& current_velocity,
    TrackingState& state,
    bool commit_state,
    const LqrObstacleRegulation& regulation) const noexcept
{
    LqrStepResult result{};
    if (!configured_ || segments_.empty() || state.active_segment_index >= segments_.size()) {
        return result;
    }

    // Slew-clamp against our own prior command (seeded from measured velocity only on the first tick
    // after reset) so wheel stiction, actuator lag, or external scaling can never trap the
    // controller at a low-speed fixed point.
    const Velocity2D prev_cmd = has_last_cmd_ ? last_cmd_ : current_velocity;
    const PathSegment& seg = segments_[state.active_segment_index];
    const bool is_final_segment = (state.active_segment_index + 1 == segments_.size());

    // Project actual current pose for goal/cusp distance checks.
    auto project_pose = [&](const Pose2D& query_pose) noexcept -> FrenetProjection {
        if (state.has_projection) {
            const std::size_t search_start = (state.active_point_index > 1) ? (state.active_point_index - 1) : 0;
            FrenetProjection local = project_onto_segment(query_pose, seg, search_start, kLocalSearchForwardArc);
            const double dist = std::hypot(
                query_pose.x - local.reference_pose.x, query_pose.y - local.reference_pose.y);
            if (local.valid && dist <= kLocalSearchFallbackDist) {
                return local;
            }
        }
        return project_onto_segment(query_pose, seg, 0, 0.0);
    };

    const FrenetProjection proj = project_pose(current_pose);
    if (!proj.valid) {
        return result;
    }

    state.active_point_index = proj.point_index;
    state.has_projection = true;

    // Goal-arrival in-place heading alignment and overshoot recovery (final segment only).
    if (is_final_segment) {
        const Pose2D& goal_pose = seg.points.back().pose;
        const double dist_to_goal = std::hypot(current_pose.x - goal_pose.x, current_pose.y - goal_pose.y);
        const double enter_tol = std::max(config_.xy_goal_tolerance, 1e-3);
        const double exit_tol = enter_tol * 1.25;

        if (dist_to_goal <= enter_tol || (state.goal_xy_reached && dist_to_goal <= exit_tol)) {
            state.goal_xy_reached = true;
            state.path_heading_aligning = false;
            const double v_cmd = commit_state ? slew_clamp_linear(0.0, prev_cmd.linear_x, config_) : 0.0;
            const double e_theta_goal = wrap_angle(current_pose.theta - goal_pose.theta);
            const double w_target = compute_in_place_angular_target(
                e_theta_goal, config_.goal_heading_kp, config_.min_in_place_angular_vel, config_.wz_max);
            const double w_cmd = commit_state ? slew_clamp_angular(w_target, prev_cmd.angular_z, config_) : w_target;

            result.command.linear_x = v_cmd;
            result.command.angular_z = w_cmd;
            result.debug.e_y = proj.e_y;
            result.debug.e_theta = e_theta_goal;
            result.debug.kappa_ref = 0.0;
            result.debug.v_cmd = v_cmd;
            result.debug.w_ff = 0.0;
            result.debug.w_fb = w_cmd;
            result.debug.w_cmd = w_cmd;
            result.debug.segment_index = state.active_segment_index;
            result.debug.segment_reverse = seg.is_reverse();
            result.debug.remaining_segment_length = proj.remaining_arc_length;
            result.debug.goal_heading_aligning = true;
            result.debug.path_heading_aligning = false;
            result.valid = true;
            return result;
        }
        state.goal_xy_reached = false;

        // If the vehicle slightly overshot past the final waypoint, gently pull back toward the
        // goal rather than continuing away at min_approach_linear_velocity.
        if (proj.remaining_arc_length <= 1e-3) {
            const double dx_goal = goal_pose.x - current_pose.x;
            const double dy_goal = goal_pose.y - current_pose.y;
            const double along = (dx_goal * std::cos(current_pose.theta)) + (dy_goal * std::sin(current_pose.theta));
            const bool overshot = (!seg.is_reverse() && along < -kGoalOvershootMarginM) ||
                                  (seg.is_reverse() && along > kGoalOvershootMarginM);
            if (overshot) {
                state.path_heading_aligning = false;
                if (commit_state && regulation.hold_stop) {
                    const double v_cmd = slew_clamp_linear(0.0, prev_cmd.linear_x, config_);
                    const double w_target = compute_hold_stop_angular_target(v_cmd, prev_cmd, config_);
                    const double w_cmd = slew_clamp_angular(w_target, prev_cmd.angular_z, config_);
                    result.command.linear_x = v_cmd;
                    result.command.angular_z = w_cmd;
                    result.debug.e_y = proj.e_y;
                    result.debug.e_theta = wrap_angle(current_pose.theta - goal_pose.theta);
                    result.debug.kappa_ref = 0.0;
                    result.debug.v_cmd = v_cmd;
                    result.debug.w_ff = 0.0;
                    result.debug.w_fb = 0.0;
                    result.debug.w_cmd = w_cmd;
                    result.debug.segment_index = state.active_segment_index;
                    result.debug.segment_reverse = seg.is_reverse();
                    result.debug.remaining_segment_length = 0.0;
                    result.debug.goal_heading_aligning = false;
                    result.debug.path_heading_aligning = false;
                    result.valid = true;
                    return result;
                }
                double pull_speed = std::min(config_.min_approach_linear_velocity, std::abs(along));
                if (regulation.has_speed_cap) {
                    pull_speed = std::min(pull_speed, std::max(0.0, regulation.max_speed));
                }
                const double v_target = std::clamp(
                    (along >= 0.0) ? pull_speed : -pull_speed, config_.vx_min, config_.vx_max);
                const double v_cmd = commit_state ? slew_clamp_linear(v_target, prev_cmd.linear_x, config_) : v_target;
                const double e_theta_goal = wrap_angle(current_pose.theta - goal_pose.theta);
                const double w_target = compute_in_place_angular_target(
                    e_theta_goal, config_.goal_heading_kp, config_.min_in_place_angular_vel, config_.wz_max);
                const double w_cmd = commit_state ? slew_clamp_angular(w_target, prev_cmd.angular_z, config_) : w_target;

                result.command.linear_x = v_cmd;
                result.command.angular_z = w_cmd;
                result.debug.e_y = proj.e_y;
                result.debug.e_theta = e_theta_goal;
                result.debug.kappa_ref = 0.0;
                result.debug.v_cmd = v_cmd;
                result.debug.w_ff = 0.0;
                result.debug.w_fb = w_cmd;
                result.debug.w_cmd = w_cmd;
                result.debug.segment_index = state.active_segment_index;
                result.debug.segment_reverse = seg.is_reverse();
                result.debug.remaining_segment_length = 0.0;
                result.debug.goal_heading_aligning = false;
                result.debug.path_heading_aligning = false;
                result.valid = true;
                return result;
            }
        }
    }

    // Cusp stop and segment handoff (non-final segments only).
    if (!is_final_segment) {
        const double cusp_stop_dist = std::max(config_.cusp_tolerance, 1e-3);
        if (proj.remaining_arc_length <= cusp_stop_dist) {
            state.cusp_stopping = true;
            state.path_heading_aligning = false;
        }
    }

    // Direction-aware in-place heading alignment at v -> 0 (handles forward and reverse segments).
    if (!state.cusp_stopping) {
        const double abs_e_theta = std::abs(proj.e_theta);
        if (!state.path_heading_aligning && abs_e_theta >= config_.heading_align_enter_rad) {
            state.path_heading_aligning = true;
        } else if (state.path_heading_aligning && abs_e_theta <= config_.heading_align_exit_rad) {
            state.path_heading_aligning = false;
        }

        if (state.path_heading_aligning) {
            const double v_cmd = commit_state ? slew_clamp_linear(0.0, prev_cmd.linear_x, config_) : 0.0;
            const double w_target = compute_in_place_angular_target(
                proj.e_theta, config_.goal_heading_kp, config_.min_in_place_angular_vel, config_.wz_max);
            const double w_cmd = commit_state ? slew_clamp_angular(w_target, prev_cmd.angular_z, config_) : w_target;

            result.command.linear_x = v_cmd;
            result.command.angular_z = w_cmd;
            result.debug.e_y = proj.e_y;
            result.debug.e_theta = proj.e_theta;
            result.debug.kappa_ref = 0.0;
            result.debug.v_cmd = v_cmd;
            result.debug.w_ff = 0.0;
            result.debug.w_fb = w_cmd;
            result.debug.w_cmd = w_cmd;
            result.debug.segment_index = state.active_segment_index;
            result.debug.segment_reverse = seg.is_reverse();
            result.debug.remaining_segment_length = proj.remaining_arc_length;
            result.debug.goal_heading_aligning = false;
            result.debug.path_heading_aligning = true;
            result.valid = true;
            return result;
        }
    }

    // Obstacle hold: preserve turning curvature while decelerating above kHoldStopZeroAngularVelMps,
    // then zero w_target once stopped so lateral feedback w_fb never spins the rear overhang in place.
    if (commit_state && regulation.hold_stop && !state.cusp_stopping) {
        const double v_cmd = slew_clamp_linear(0.0, prev_cmd.linear_x, config_);
        const double w_target = compute_hold_stop_angular_target(v_cmd, prev_cmd, config_);
        const double w_cmd = slew_clamp_angular(w_target, prev_cmd.angular_z, config_);

        result.command.linear_x = v_cmd;
        result.command.angular_z = w_cmd;
        result.debug.e_y = proj.e_y;
        result.debug.e_theta = proj.e_theta;
        result.debug.kappa_ref = 0.0;
        result.debug.v_cmd = v_cmd;
        result.debug.w_ff = 0.0;
        result.debug.w_fb = 0.0;
        result.debug.w_cmd = w_cmd;
        result.debug.segment_index = state.active_segment_index;
        result.debug.segment_reverse = seg.is_reverse();
        result.debug.remaining_segment_length = proj.remaining_arc_length;
        result.debug.goal_heading_aligning = false;
        result.debug.path_heading_aligning = false;
        result.valid = true;
        return result;
    }

    // Compensate closed-loop actuator/odometry lag by evaluating Frenet feedback and curvature
    // feedforward at the kinematically predicted pose prediction_horizon_s ahead.
    FrenetProjection ctrl_proj = proj;
    if (!state.cusp_stopping && config_.prediction_horizon_s > 0.0) {
        const double pred_v = std::clamp(current_velocity.linear_x, config_.vx_min, config_.vx_max);
        const double pred_w = std::clamp(current_velocity.angular_z, -config_.wz_max, config_.wz_max);
        const Pose2D pred_pose = step_unicycle(current_pose, pred_v, pred_w, config_.prediction_horizon_s);
        const FrenetProjection predicted = project_pose(pred_pose);
        if (predicted.valid) {
            ctrl_proj = predicted;
        }
    }

    // Braking-envelope curvature preview: bound speed by sqrt(v_curv(kappa_i)^2 + 2*|ax_min|*ds)
    // across the lookahead window so the vehicle decelerates smoothly before tight turns without
    // unnecessarily slowing far ahead of an upcoming corner.
    double v_curv_limit = compute_curvature_speed_limit(config_, std::abs(ctrl_proj.kappa_ref));
    if (config_.curvature_preview_dist > 0.0 && seg.points.size() > 1) {
        const double decel_mag = std::abs(config_.ax_min);
        const double v_prev_abs = std::abs(prev_cmd.linear_x);
        const double braking_preview =
            ((v_prev_abs * v_prev_abs) / (2.0 * decel_mag)) + (v_prev_abs * config_.prediction_horizon_s);
        const double preview_arc = std::max(config_.curvature_preview_dist, braking_preview);
        const double arc_limit = ctrl_proj.arc_length + preview_arc;
        for (std::size_t i = ctrl_proj.point_index; i < seg.points.size(); ++i) {
            if (i > ctrl_proj.point_index && seg.points[i].arc_length > arc_limit) {
                break;
            }
            const double ds = std::max(0.0, seg.points[i].arc_length - ctrl_proj.arc_length);
            const double v_corner = compute_curvature_speed_limit(config_, std::abs(seg.points[i].curvature));
            const double v_entry = std::sqrt((v_corner * v_corner) + (2.0 * decel_mag * ds));
            v_curv_limit = std::min(v_curv_limit, v_entry);
        }
    }

    const double effective_remaining_arc =
        is_final_segment ? std::max(0.0, proj.remaining_arc_length - (kGoalApproachMarginRatio * config_.xy_goal_tolerance))
                         : proj.remaining_arc_length;

    const double v_target = compute_longitudinal_speed_target(
        config_,
        seg.is_reverse(),
        v_curv_limit,
        effective_remaining_arc,
        std::abs(ctrl_proj.e_y),
        std::abs(ctrl_proj.e_theta),
        regulation.max_speed,
        regulation.has_speed_cap,
        state.cusp_stopping);
    double v_cmd = commit_state ? slew_clamp_linear(v_target, prev_cmd.linear_x, config_) : v_target;

    if (commit_state && state.cusp_stopping && std::abs(v_cmd) <= kZeroSpeedTolerance) {
        ++state.active_segment_index;
        state.active_point_index = 0;
        state.has_projection = false;
        state.cusp_stopping = false;
        state.path_heading_aligning = false;

        const double w_cmd = slew_clamp_angular(0.0, prev_cmd.angular_z, config_);
        result.command.linear_x = 0.0;
        result.command.angular_z = w_cmd;
        result.debug.e_y = proj.e_y;
        result.debug.e_theta = proj.e_theta;
        result.debug.kappa_ref = 0.0;
        result.debug.v_cmd = 0.0;
        result.debug.w_ff = 0.0;
        result.debug.w_fb = 0.0;
        result.debug.w_cmd = w_cmd;
        result.debug.segment_index = state.active_segment_index;
        result.debug.segment_reverse = segments_[state.active_segment_index].is_reverse();
        result.debug.remaining_segment_length = segments_[state.active_segment_index].total_length;
        result.debug.goal_heading_aligning = false;
        result.debug.path_heading_aligning = false;
        result.valid = true;
        return result;
    }

    auto compute_steering = [&](double linear_v) noexcept {
        const LqrGains gains = gain_table_.lookup(std::abs(linear_v));
        const double w_ff_val = config_.enable_curvature_feedforward ? (linear_v * ctrl_proj.kappa_ref) : 0.0;
        const double v_sign = (std::abs(linear_v) > kZeroSpeedTolerance)
                                  ? ((linear_v > 0.0) ? 1.0 : -1.0)
                                  : (seg.is_reverse() ? -1.0 : 1.0);
        const double w_fb_val = (-v_sign * gains.k_y * ctrl_proj.e_y) - (gains.k_theta * ctrl_proj.e_theta);
        const double w_raw_val = std::clamp(w_ff_val + w_fb_val, -config_.wz_max, config_.wz_max);
        return std::tuple<double, double, double>{w_ff_val, w_fb_val, w_raw_val};
    };

    auto [w_ff, w_fb, w_raw] = compute_steering(v_cmd);

    // Yaw-rate tracking lag guard: across an S-curve inflection where measured angular velocity
    // still lags behind commanded steering, hold linear speed down toward v_min_lqr until
    // chassis yaw rate catches up, preventing wide overshoot into obstacles.
    if (!state.cusp_stopping && config_.yaw_rate_lag_threshold > 0.0 && std::abs(v_cmd) > config_.v_min_lqr) {
        const double w_actual = std::clamp(current_velocity.angular_z, -config_.wz_max, config_.wz_max);
        const double w_lag = std::abs(w_raw - w_actual);
        if (w_lag > config_.yaw_rate_lag_threshold) {
            const double lag_scale = std::clamp(
                1.0 - ((w_lag - config_.yaw_rate_lag_threshold) / kYawRateLagDecaySpan), 0.0, 1.0);
            const double target_mag =
                config_.v_min_lqr + (lag_scale * (std::abs(v_cmd) - config_.v_min_lqr));
            const double guarded_target = seg.is_reverse() ? -target_mag : target_mag;
            v_cmd = commit_state ? slew_clamp_linear(guarded_target, prev_cmd.linear_x, config_) : guarded_target;
            std::tie(w_ff, w_fb, w_raw) = compute_steering(v_cmd);
        }
    }

    const double w_cmd = commit_state ? slew_clamp_angular(w_raw, prev_cmd.angular_z, config_) : w_raw;

    result.command.linear_x = v_cmd;
    result.command.angular_z = w_cmd;
    result.debug.e_y = proj.e_y;
    result.debug.e_theta = proj.e_theta;
    result.debug.kappa_ref = ctrl_proj.kappa_ref;
    result.debug.v_cmd = v_cmd;
    result.debug.w_ff = w_ff;
    result.debug.w_fb = w_fb;
    result.debug.w_cmd = w_cmd;
    result.debug.segment_index = state.active_segment_index;
    result.debug.segment_reverse = seg.is_reverse();
    result.debug.remaining_segment_length = proj.remaining_arc_length;
    result.debug.goal_heading_aligning = false;
    result.debug.path_heading_aligning = false;
    result.valid = true;
    return result;
}

}  // namespace vehkernel_lqr_controller

// SPDX-License-Identifier: GPL-3.0-or-later
// Pure C++20 gain-scheduled discrete-time LQR path-tracking core (Spec 0020, ADR-0029).
#include "vehkernel_lqr_controller/lqr_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace vehkernel_lqr_controller {

namespace {

constexpr double kMinPointSpacing = 1e-6;
constexpr double kCurvatureEpsilon = 1e-6;
constexpr double kZeroSpeedTolerance = 1e-6;
constexpr double kLocalSearchForwardArc = 2.0;
constexpr double kLocalSearchFallbackDist = 1.0;

[[nodiscard]] bool is_valid_config(const LqrConfig& config) noexcept
{
    const bool all_finite =
        std::isfinite(config.control_dt) && std::isfinite(config.vx_max) && std::isfinite(config.vx_min) &&
        std::isfinite(config.wz_max) && std::isfinite(config.ax_max) && std::isfinite(config.ax_min) &&
        std::isfinite(config.az_max) && std::isfinite(config.q_lateral) && std::isfinite(config.q_heading) &&
        std::isfinite(config.r_angular) && std::isfinite(config.v_min_lqr) &&
        std::isfinite(config.min_approach_linear_velocity) && std::isfinite(config.max_lateral_accel) &&
        std::isfinite(config.min_turning_radius) && std::isfinite(config.cusp_tolerance) &&
        std::isfinite(config.slowdown_heading_error) && std::isfinite(config.slowdown_lateral_error) &&
        std::isfinite(config.goal_heading_kp) && std::isfinite(config.xy_goal_tolerance);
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
    if (config.q_lateral <= 0.0 || config.q_heading <= 0.0 || config.r_angular <= 0.0) {
        return false;
    }
    if (config.v_min_lqr <= 0.0 || config.min_approach_linear_velocity < 0.0) {
        return false;
    }
    if (config.max_lateral_accel <= 0.0 || config.min_turning_radius <= 0.0) {
        return false;
    }
    if (config.cusp_tolerance < 0.0 || config.slowdown_heading_error <= 0.0 || config.slowdown_lateral_error <= 0.0) {
        return false;
    }
    if (config.goal_heading_kp < 0.0 || config.xy_goal_tolerance < 0.0) {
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
    const double max_delta = std::abs(config.az_max) * config.control_dt;
    const double slewed = std::clamp(target_w, prev_w - max_delta, prev_w + max_delta);
    return std::clamp(slewed, -config.wz_max, config.wz_max);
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

    for (std::size_t i = 1; i + 1 < count; ++i) {
        segment.points[i].tangent_theta = chord_heading(
            segment.points[i - 1].pose, segment.points[i + 1].pose, segment.points[i].pose.theta);
    }
    const double start_edge =
        chord_heading(segment.points[0].pose, segment.points[1].pose, segment.points[0].pose.theta);
    segment.points[0].tangent_theta =
        wrap_angle(start_edge + wrap_angle(start_edge - segment.points[1].tangent_theta));
    const double end_edge = chord_heading(
        segment.points[count - 2].pose, segment.points[count - 1].pose, segment.points[count - 1].pose.theta);
    segment.points[count - 1].tangent_theta =
        wrap_angle(end_edge + wrap_angle(end_edge - segment.points[count - 2].tangent_theta));

    const std::size_t stride_cap = std::max<std::size_t>(1, curvature_window);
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
        const DareSolution sol =
            solve_dare_2x2(speed, config.control_dt, config.q_lateral, config.q_heading, config.r_angular);
        if (!sol.converged) {
            return false;
        }
        next_gains.push_back(sol.gains);
    }

    min_speed_ = v_min;
    max_speed_ = v_max;
    speed_step_ = step;
    gains_ = std::move(next_gains);
    return true;
}

LqrGains GainTable::lookup(double speed_magnitude) const noexcept
{
    if (gains_.empty()) {
        return LqrGains{};
    }
    if (gains_.size() == 1 || speed_step_ <= 1e-12) {
        return gains_.front();
    }

    const double v = std::clamp(std::abs(speed_magnitude), min_speed_, max_speed_);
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
    std::size_t curvature_window)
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
    for (std::size_t k = 0; k < step_count; ++k) {
        const double dx = unique[k + 1].pose.x - unique[k].pose.x;
        const double dy = unique[k + 1].pose.y - unique[k].pose.y;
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

    std::size_t run_start = 0;
    while (run_start < step_count) {
        std::size_t run_end = run_start;
        while (run_end + 1 < step_count && step_dirs[run_end + 1] == step_dirs[run_start]) {
            ++run_end;
        }

        PathSegment seg{};
        seg.direction = step_dirs[run_start];
        seg.source_start_index = unique[run_start].source_index;
        seg.source_end_index = unique[run_end + 1].source_index;
        seg.points.reserve(run_end - run_start + 2);
        for (std::size_t idx = run_start; idx <= run_end + 1; ++idx) {
            seg.points.push_back(PathPoint{.pose = unique[idx].pose, .arc_length = 0.0, .curvature = 0.0});
        }
        populate_segment_geometry(seg, min_turning_radius, curvature_window);
        segments.push_back(std::move(seg));

        run_start = run_end + 1;
    }

    return segments;
}

std::vector<PathSegment> PathSegmenter::segment(std::span<const Pose2D> path, const LqrConfig& config)
{
    return segment(path, config.min_turning_radius, config.curvature_window);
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
    if (stop_at_end) {
        return slew_clamp_linear(0.0, prev_linear_x, config);
    }

    const double v_max_dir = reverse ? std::max(0.0, -config.vx_min) : std::max(0.0, config.vx_max);
    if (v_max_dir <= 0.0) {
        return slew_clamp_linear(0.0, prev_linear_x, config);
    }

    // 1. Curvature bound: enforce lateral acceleration and angular-rate tracking limits.
    const double abs_kappa = std::abs(kappa_ref);
    const double v_curv_ay = std::sqrt(std::max(0.0, config.max_lateral_accel) / (abs_kappa + kCurvatureEpsilon));
    const double v_curv_wz = std::max(0.0, config.wz_max) / (abs_kappa + kCurvatureEpsilon);
    double v_mag = std::min({v_max_dir, v_curv_ay, v_curv_wz});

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

    // 4. Slew-rate clamp against ax_max / ax_min.
    const double v_target = reverse ? -v_mag : v_mag;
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
    reset();
    return !segments_.empty();
}

void LqrControllerCore::reset() noexcept
{
    active_segment_index_ = 0;
    active_point_index_ = 0;
    has_projection_ = false;
    cusp_stopping_ = false;
    goal_xy_reached_ = false;
}

LqrStepResult LqrControllerCore::compute_command(
    const Pose2D& current_pose,
    const Velocity2D& current_velocity) noexcept
{
    LqrStepResult result{};
    if (!configured_ || segments_.empty() || active_segment_index_ >= segments_.size()) {
        return result;
    }

    const PathSegment& seg = segments_[active_segment_index_];
    const bool is_final_segment = (active_segment_index_ + 1 == segments_.size());

    FrenetProjection proj{};
    if (has_projection_) {
        const std::size_t search_start = (active_point_index_ > 1) ? (active_point_index_ - 1) : 0;
        proj = project_onto_segment(current_pose, seg, search_start, kLocalSearchForwardArc);
        const double dist = std::hypot(
            current_pose.x - proj.reference_pose.x, current_pose.y - proj.reference_pose.y);
        if (!proj.valid || dist > kLocalSearchFallbackDist) {
            proj = project_onto_segment(current_pose, seg, 0, 0.0);
        }
    } else {
        proj = project_onto_segment(current_pose, seg, 0, 0.0);
    }

    if (!proj.valid) {
        return result;
    }

    active_point_index_ = proj.point_index;
    has_projection_ = true;

    // Goal-arrival in-place heading alignment (final segment only).
    if (is_final_segment) {
        const Pose2D& goal_pose = seg.points.back().pose;
        const double dist_to_goal = std::hypot(current_pose.x - goal_pose.x, current_pose.y - goal_pose.y);
        const double enter_tol = std::max(config_.xy_goal_tolerance, 1e-3);
        const double exit_tol = enter_tol * 1.25;

        if (dist_to_goal <= enter_tol || (goal_xy_reached_ && dist_to_goal <= exit_tol)) {
            goal_xy_reached_ = true;
            const double v_cmd = slew_clamp_linear(0.0, current_velocity.linear_x, config_);
            const double e_theta_goal = wrap_angle(current_pose.theta - goal_pose.theta);
            const double w_target =
                std::clamp(-config_.goal_heading_kp * e_theta_goal, -config_.wz_max, config_.wz_max);
            const double w_cmd = slew_clamp_angular(w_target, current_velocity.angular_z, config_);

            result.command.linear_x = v_cmd;
            result.command.angular_z = w_cmd;
            result.debug.e_y = proj.e_y;
            result.debug.e_theta = e_theta_goal;
            result.debug.kappa_ref = 0.0;
            result.debug.v_cmd = v_cmd;
            result.debug.w_ff = 0.0;
            result.debug.w_fb = w_cmd;
            result.debug.w_cmd = w_cmd;
            result.debug.segment_index = active_segment_index_;
            result.debug.segment_reverse = seg.is_reverse();
            result.debug.remaining_segment_length = proj.remaining_arc_length;
            result.debug.goal_heading_aligning = true;
            result.valid = true;
            return result;
        }
        goal_xy_reached_ = false;
    }

    // Cusp stop and segment handoff (non-final segments only).
    if (!is_final_segment) {
        const double cusp_stop_dist = std::max(config_.cusp_tolerance, 1e-3);
        if (proj.remaining_arc_length <= cusp_stop_dist) {
            cusp_stopping_ = true;
        }
    }

    const double v_cmd = compute_longitudinal_speed(
        config_,
        seg.is_reverse(),
        proj.kappa_ref,
        proj.remaining_arc_length,
        std::abs(proj.e_y),
        std::abs(proj.e_theta),
        current_velocity.linear_x,
        cusp_stopping_);

    if (cusp_stopping_ && std::abs(v_cmd) <= kZeroSpeedTolerance) {
        ++active_segment_index_;
        active_point_index_ = 0;
        has_projection_ = false;
        cusp_stopping_ = false;

        const double w_cmd = slew_clamp_angular(0.0, current_velocity.angular_z, config_);
        result.command.linear_x = 0.0;
        result.command.angular_z = w_cmd;
        result.debug.e_y = proj.e_y;
        result.debug.e_theta = proj.e_theta;
        result.debug.kappa_ref = 0.0;
        result.debug.v_cmd = 0.0;
        result.debug.w_ff = 0.0;
        result.debug.w_fb = 0.0;
        result.debug.w_cmd = w_cmd;
        result.debug.segment_index = active_segment_index_;
        result.debug.segment_reverse = segments_[active_segment_index_].is_reverse();
        result.debug.remaining_segment_length = segments_[active_segment_index_].total_length;
        result.debug.goal_heading_aligning = false;
        result.valid = true;
        return result;
    }

    const LqrGains gains = gain_table_.lookup(std::abs(v_cmd));
    const double w_ff = config_.enable_curvature_feedforward ? (v_cmd * proj.kappa_ref) : 0.0;
    const double v_sign = (std::abs(v_cmd) > kZeroSpeedTolerance)
                              ? ((v_cmd > 0.0) ? 1.0 : -1.0)
                              : (seg.is_reverse() ? -1.0 : 1.0);
    const double w_fb = (-v_sign * gains.k_y * proj.e_y) - (gains.k_theta * proj.e_theta);
    const double w_raw = std::clamp(w_ff + w_fb, -config_.wz_max, config_.wz_max);
    const double w_cmd = slew_clamp_angular(w_raw, current_velocity.angular_z, config_);

    result.command.linear_x = v_cmd;
    result.command.angular_z = w_cmd;
    result.debug.e_y = proj.e_y;
    result.debug.e_theta = proj.e_theta;
    result.debug.kappa_ref = proj.kappa_ref;
    result.debug.v_cmd = v_cmd;
    result.debug.w_ff = w_ff;
    result.debug.w_fb = w_fb;
    result.debug.w_cmd = w_cmd;
    result.debug.segment_index = active_segment_index_;
    result.debug.segment_reverse = seg.is_reverse();
    result.debug.remaining_segment_length = proj.remaining_arc_length;
    result.debug.goal_heading_aligning = false;
    result.valid = true;
    return result;
}

}  // namespace vehkernel_lqr_controller

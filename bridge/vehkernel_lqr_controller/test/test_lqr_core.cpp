// SPDX-License-Identifier: GPL-3.0-or-later
// Unit and closed-loop kinematic simulation tests for vehkernel_lqr_controller_core (Spec 0020).
#include "vehkernel_lqr_controller/lqr_core.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace vehkernel_lqr_controller {
namespace {

double compute_riccati_residual(
    const DareSolution& sol,
    double speed,
    double dt,
    double q_lateral,
    double q_heading,
    double r_angular) noexcept
{
    const double a = speed * dt;
    const double b = dt;
    const double p00 = sol.p00;
    const double p01 = sol.p01;
    const double p11 = sol.p11;

    const double s = r_angular + (b * b * p11);
    const double g0 = b * p01;
    const double g1 = b * ((a * p01) + p11);

    const double rhs00 = p00 - ((g0 * g0) / s) + q_lateral;
    const double rhs01 = ((a * p00) + p01) - ((g0 * g1) / s);
    const double rhs11 = ((a * a * p00) + (2.0 * a * p01) + p11) - ((g1 * g1) / s) + q_heading;

    return std::max({std::abs(rhs00 - p00), std::abs(rhs01 - p01), std::abs(rhs11 - p11)});
}

double compute_closed_loop_spectral_radius(const LqrGains& gains, double speed, double dt) noexcept
{
    // A_cl = A - B * K = [[1, v*dt], [-dt*k_y, 1 - dt*k_theta]]
    const double m00 = 1.0;
    const double m01 = speed * dt;
    const double m10 = -dt * gains.k_y;
    const double m11 = 1.0 - (dt * gains.k_theta);

    const double trace = m00 + m11;
    const double det = (m00 * m11) - (m01 * m10);
    const double disc = (trace * trace) - (4.0 * det);

    if (disc >= 0.0) {
        const double root = std::sqrt(disc);
        const double l1 = 0.5 * (trace + root);
        const double l2 = 0.5 * (trace - root);
        return std::max(std::abs(l1), std::abs(l2));
    }
    // Complex conjugate pair: |lambda| = sqrt(det)
    return std::sqrt(std::max(0.0, det));
}

std::vector<Pose2D> make_straight_path(
    const Pose2D& start,
    double length,
    double spacing,
    bool reverse)
{
    const auto steps = std::max<std::size_t>(1, static_cast<std::size_t>(std::round(length / spacing)));
    const double dir = reverse ? -1.0 : 1.0;
    std::vector<Pose2D> path;
    path.reserve(steps + 1);
    for (std::size_t i = 0; i <= steps; ++i) {
        const double s = (length * static_cast<double>(i)) / static_cast<double>(steps);
        path.push_back(Pose2D{
            .x = start.x + (dir * s * std::cos(start.theta)),
            .y = start.y + (dir * s * std::sin(start.theta)),
            .theta = wrap_angle(start.theta),
        });
    }
    return path;
}

std::vector<Pose2D> make_arc_path(
    const Pose2D& start,
    double radius,
    double sweep_angle,
    double spacing,
    bool reverse,
    bool curve_left)
{
    // curve_left refers to kinematic curvature sign kappa_ref > 0 (d(theta)/d(s_signed) > 0).
    // For forward motion (v > 0), kappa_ref > 0 turns CCW (theta increases).
    // For reverse motion (v < 0), kappa_ref > 0 turns CW (theta decreases), following the same circle backwards.
    const double arc_len = std::abs(radius * sweep_angle);
    const auto steps = std::max<std::size_t>(2, static_cast<std::size_t>(std::round(arc_len / spacing)));
    const double kappa = curve_left ? (1.0 / radius) : (-1.0 / radius);
    const double dir = reverse ? -1.0 : 1.0;
    const double v_unit = dir;
    const double w_unit = v_unit * kappa;
    const double ds = arc_len / static_cast<double>(steps);

    std::vector<Pose2D> path;
    path.reserve(steps + 1);
    Pose2D pose = start;
    pose.theta = wrap_angle(pose.theta);
    path.push_back(pose);
    for (std::size_t i = 0; i < steps; ++i) {
        pose = step_unicycle(pose, v_unit, w_unit, ds);
        path.push_back(pose);
    }
    return path;
}

TEST(DareSolverTest, ResidualAndSpectralRadiusAcrossSpeedTableAndWeights)
{
    struct WeightSet {
        double q_lateral;
        double q_heading;
        double r_angular;
    };
    const std::array<WeightSet, 4> weight_sets{{
        {15.0, 3.0, 1.0},
        {40.0, 2.0, 0.5},
        {5.0, 10.0, 2.0},
        {80.0, 8.0, 0.25},
    }};

    for (const auto& weights : weight_sets) {
        LqrConfig cfg{};
        cfg.control_dt = 0.05;
        cfg.vx_max = 0.80;
        cfg.vx_min = -0.40;
        cfg.v_min_lqr = 0.08;
        cfg.q_lateral = weights.q_lateral;
        cfg.q_heading = weights.q_heading;
        cfg.r_angular = weights.r_angular;
        cfg.gain_table_bins = 32;

        GainTable table;
        ASSERT_TRUE(table.build(cfg));
        ASSERT_EQ(table.size(), 32U);

        for (std::size_t i = 0; i < table.size(); ++i) {
            const double speed = table.speed_at(i);
            const DareSolution sol =
                solve_dare_2x2(speed, cfg.control_dt, cfg.q_lateral, cfg.q_heading, cfg.r_angular);
            ASSERT_TRUE(sol.converged) << "Failed to converge at speed=" << speed;

            const double residual =
                compute_riccati_residual(sol, speed, cfg.control_dt, cfg.q_lateral, cfg.q_heading, cfg.r_angular);
            EXPECT_LT(residual, 1e-9);
            EXPECT_LT(sol.residual, 1e-9);

            // Verify P is symmetric positive definite.
            EXPECT_GT(sol.p00, 0.0);
            EXPECT_GT(sol.p11, 0.0);
            EXPECT_GT((sol.p00 * sol.p11) - (sol.p01 * sol.p01), 0.0);

            // Verify positive gains for positive speed and strict discrete-time stability.
            EXPECT_GT(sol.gains.k_y, 0.0);
            EXPECT_GT(sol.gains.k_theta, 0.0);
            const double rho = compute_closed_loop_spectral_radius(sol.gains, speed, cfg.control_dt);
            EXPECT_LT(rho, 1.0) << "Unstable closed-loop poles at speed=" << speed;
        }
    }
}

TEST(DareSolverTest, RejectsInvalidInputs)
{
    EXPECT_FALSE(solve_dare_2x2(0.0, 0.05, 15.0, 3.0, 1.0).converged);
    EXPECT_FALSE(solve_dare_2x2(0.5, 0.0, 15.0, 3.0, 1.0).converged);
    EXPECT_FALSE(solve_dare_2x2(0.5, 0.05, 0.0, 3.0, 1.0).converged);
    EXPECT_FALSE(solve_dare_2x2(0.5, 0.05, 15.0, -1.0, 1.0).converged);
    EXPECT_FALSE(solve_dare_2x2(0.5, 0.05, 15.0, 3.0, 0.0).converged);
}

TEST(GainTableTest, LinearInterpolationAndEndpointClamping)
{
    LqrConfig cfg{};
    cfg.vx_max = 0.60;
    cfg.vx_min = -0.30;
    cfg.v_min_lqr = 0.08;
    cfg.gain_table_bins = 27;

    GainTable table;
    ASSERT_TRUE(table.build(cfg));
    EXPECT_DOUBLE_EQ(table.min_speed(), 0.08);
    EXPECT_DOUBLE_EQ(table.max_speed(), 0.60);

    // Clamping below min_speed and above max_speed.
    const LqrGains below = table.lookup(0.01);
    const LqrGains at_min = table.gains_at(0);
    EXPECT_DOUBLE_EQ(below.k_y, at_min.k_y);
    EXPECT_DOUBLE_EQ(below.k_theta, at_min.k_theta);

    const LqrGains above = table.lookup(2.50);
    const LqrGains at_max = table.gains_at(table.size() - 1);
    EXPECT_DOUBLE_EQ(above.k_y, at_max.k_y);
    EXPECT_DOUBLE_EQ(above.k_theta, at_max.k_theta);

    // Symmetry with respect to sign of speed argument.
    const LqrGains neg = table.lookup(-0.35);
    const LqrGains pos = table.lookup(0.35);
    EXPECT_DOUBLE_EQ(neg.k_y, pos.k_y);
    EXPECT_DOUBLE_EQ(neg.k_theta, pos.k_theta);

    // Exact midpoint interpolation between bins 5 and 6.
    const double v_mid = 0.5 * (table.speed_at(5) + table.speed_at(6));
    const LqrGains g_mid = table.lookup(v_mid);
    const LqrGains& g5 = table.gains_at(5);
    const LqrGains& g6 = table.gains_at(6);
    EXPECT_NEAR(g_mid.k_y, 0.5 * (g5.k_y + g6.k_y), 1e-12);
    EXPECT_NEAR(g_mid.k_theta, 0.5 * (g5.k_theta + g6.k_theta), 1e-12);

    // Interpolated gain closely tracks the exact DARE solution at v_mid.
    const DareSolution exact = solve_dare_2x2(v_mid, cfg.control_dt, cfg.q_lateral, cfg.q_heading, cfg.r_angular);
    ASSERT_TRUE(exact.converged);
    EXPECT_NEAR(g_mid.k_y, exact.gains.k_y, 1e-3);
    EXPECT_NEAR(g_mid.k_theta, exact.gains.k_theta, 1e-3);
}

TEST(GainTableTest, SpatialGainSchedulingScalesProportionallyWithSpeed)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.70;
    cfg.vx_min = -0.30;
    cfg.v_min_lqr = 0.10;
    cfg.q_lateral = 14.0;
    cfg.q_heading = 5.0;
    cfg.r_angular = 1.0;
    cfg.gain_schedule_ref_speed = 0.50;
    cfg.gain_table_bins = 61;  // 0.01 m/s grid: 0.15, 0.25, 0.35, 0.50, 0.65 are exact bins.

    GainTable table;
    ASSERT_TRUE(table.build(cfg));

    const LqrGains g_ref = table.lookup(0.50);
    const double ref_stiffness = g_ref.k_y / 0.50;
    const double ref_ktheta_over_v = g_ref.k_theta / 0.50;
    const double ref_zeta = g_ref.k_theta / (2.0 * std::sqrt(g_ref.k_y * 0.50));

    // For |v| <= v_ref, k_y(v) and k_theta(v) scale proportionally with v (constant spatial
    // stiffness k_y / v and constant damping ratio zeta within discrete-time tolerance).
    for (const double v : {0.15, 0.25, 0.35}) {
        const LqrGains g = table.lookup(v);
        const double stiffness = g.k_y / v;
        const double ktheta_over_v = g.k_theta / v;
        const double zeta = g.k_theta / (2.0 * std::sqrt(g.k_y * v));
        EXPECT_NEAR(stiffness, ref_stiffness, 0.08 * ref_stiffness);
        EXPECT_NEAR(ktheta_over_v, ref_ktheta_over_v, 0.08 * ref_ktheta_over_v);
        EXPECT_NEAR(zeta, ref_zeta, 0.03 * ref_zeta);
    }

    // At v == v_ref, R_eff == r_angular (matches constant-R DARE).
    const DareSolution exact_ref =
        solve_dare_2x2(0.50, cfg.control_dt, cfg.q_lateral, cfg.q_heading, cfg.r_angular);
    ASSERT_TRUE(exact_ref.converged);
    EXPECT_NEAR(g_ref.k_y, exact_ref.gains.k_y, 1e-12);
    EXPECT_NEAR(g_ref.k_theta, exact_ref.gains.k_theta, 1e-12);

    // For v > v_ref, R_eff is capped at r_angular (matches constant-R DARE).
    const double v_high = 0.65;
    const LqrGains g_high = table.lookup(v_high);
    const DareSolution exact_high =
        solve_dare_2x2(v_high, cfg.control_dt, cfg.q_lateral, cfg.q_heading, cfg.r_angular);
    ASSERT_TRUE(exact_high.converged);
    EXPECT_NEAR(g_high.k_y, exact_high.gains.k_y, 1e-12);
    EXPECT_NEAR(g_high.k_theta, exact_high.gains.k_theta, 1e-12);

    // Negative or non-finite gain_schedule_ref_speed must fail validation.
    LqrConfig invalid_neg = cfg;
    invalid_neg.gain_schedule_ref_speed = -0.1;
    EXPECT_FALSE(table.build(invalid_neg));

    LqrConfig invalid_nan = cfg;
    invalid_nan.gain_schedule_ref_speed = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(table.build(invalid_nan));
}

TEST(GainTableTest, SubMinSpeedLinearTaperWhenGainScheduled)
{
    LqrConfig cfg{};
    cfg.vx_max = 0.60;
    cfg.vx_min = -0.30;
    cfg.v_min_lqr = 0.12;
    cfg.gain_schedule_ref_speed = 0.50;
    cfg.gain_table_bins = 32;

    GainTable table;
    ASSERT_TRUE(table.build(cfg));

    const LqrGains at_zero = table.lookup(0.0);
    EXPECT_DOUBLE_EQ(at_zero.k_y, 0.0);
    EXPECT_DOUBLE_EQ(at_zero.k_theta, 0.0);

    const LqrGains at_min = table.lookup(0.12);
    const LqrGains at_half = table.lookup(0.06);
    EXPECT_NEAR(at_half.k_y, 0.5 * at_min.k_y, 1e-12);
    EXPECT_NEAR(at_half.k_theta, 0.5 * at_min.k_theta, 1e-12);

    const LqrGains at_neg_half = table.lookup(-0.06);
    EXPECT_NEAR(at_neg_half.k_y, 0.5 * at_min.k_y, 1e-12);
    EXPECT_NEAR(at_neg_half.k_theta, 0.5 * at_min.k_theta, 1e-12);

    const LqrGains at_quarter = table.lookup(0.03);
    EXPECT_NEAR(at_quarter.k_y, 0.25 * at_min.k_y, 1e-12);
    EXPECT_NEAR(at_quarter.k_theta, 0.25 * at_min.k_theta, 1e-12);
}

TEST(PathSegmenterTest, SplitsMultiCuspPathAtExactIndices)
{
    // Segment 0: Forward straight (0..20), length 1.0 m.
    auto seg0 = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.0, 0.05, false);
    ASSERT_EQ(seg0.size(), 21U);

    // Segment 1: Reverse arc (20..40), starting from seg0.back().
    auto seg1 = make_arc_path(seg0.back(), 1.5, 0.60, 0.045, true, true);
    const std::size_t cusp1_idx = seg0.size() - 1;  // 20
    const std::size_t cusp2_idx = cusp1_idx + (seg1.size() - 1);

    // Segment 2: Forward straight from seg1.back().
    auto seg2 = make_straight_path(seg1.back(), 0.8, 0.05, false);
    const std::size_t end_idx = cusp2_idx + (seg2.size() - 1);

    std::vector<Pose2D> combined = seg0;
    combined.insert(combined.end(), seg1.begin() + 1, seg1.end());
    combined.insert(combined.end(), seg2.begin() + 1, seg2.end());

    LqrConfig cfg{};
    const auto segments = PathSegmenter::segment(combined, cfg);
    ASSERT_EQ(segments.size(), 3U);

    EXPECT_EQ(segments[0].direction, SegmentDirection::Forward);
    EXPECT_EQ(segments[0].source_start_index, 0U);
    EXPECT_EQ(segments[0].source_end_index, cusp1_idx);
    EXPECT_NEAR(segments[0].total_length, 1.0, 1e-6);

    EXPECT_EQ(segments[1].direction, SegmentDirection::Reverse);
    EXPECT_EQ(segments[1].source_start_index, cusp1_idx);
    EXPECT_EQ(segments[1].source_end_index, cusp2_idx);
    EXPECT_GT(segments[1].total_length, 0.8);

    EXPECT_EQ(segments[2].direction, SegmentDirection::Forward);
    EXPECT_EQ(segments[2].source_start_index, cusp2_idx);
    EXPECT_EQ(segments[2].source_end_index, end_idx);
    EXPECT_NEAR(segments[2].total_length, 0.8, 1e-6);
}

TEST(PathSegmenterTest, MengerCurvatureMatchesCircleWithinTwoPercent)
{
    const std::array<double, 3> radii{0.50, 1.00, 2.00};

    for (double radius : radii) {
        const double expected_abs_kappa = 1.0 / radius;

        for (bool reverse : {false, true}) {
            for (bool curve_left : {true, false}) {
                const auto path = make_arc_path(
                    Pose2D{0.0, 0.0, 0.2}, radius, 1.2, 0.03, reverse, curve_left);
                LqrConfig cfg{};
                cfg.min_turning_radius = 0.25;
                cfg.curvature_window = 3;

                const auto segments = PathSegmenter::segment(path, cfg);
                ASSERT_EQ(segments.size(), 1U);
                EXPECT_EQ(segments[0].is_reverse(), reverse);

                const double expected_kappa = curve_left ? expected_abs_kappa : -expected_abs_kappa;
                for (const auto& pt : segments[0].points) {
                    const double rel_err = std::abs(pt.curvature - expected_kappa) / expected_abs_kappa;
                    EXPECT_LT(rel_err, 0.02)
                        << "radius=" << radius << " reverse=" << reverse << " curve_left=" << curve_left;
                }
            }
        }
    }

    // Verify curvature clamping when arc radius < min_turning_radius.
    const auto tight_arc = make_arc_path(Pose2D{0.0, 0.0, 0.0}, 0.20, 1.0, 0.02, false, true);
    const auto clamped_segs = PathSegmenter::segment(tight_arc, 0.40, 2);
    ASSERT_EQ(clamped_segs.size(), 1U);
    for (const auto& pt : clamped_segs[0].points) {
        EXPECT_NEAR(pt.curvature, 2.5, 1e-9);
    }
}

TEST(PathSegmenterTest, HandlesEmptySingleAndDuplicatePoses)
{
    LqrConfig cfg{};
    EXPECT_TRUE(PathSegmenter::segment({}, cfg).empty());

    const std::vector<Pose2D> single{{1.0, 2.0, 0.5}};
    const auto single_segs = PathSegmenter::segment(single, cfg);
    ASSERT_EQ(single_segs.size(), 1U);
    EXPECT_DOUBLE_EQ(single_segs[0].total_length, 0.0);
    EXPECT_EQ(single_segs[0].points.size(), 1U);

    // Consecutive duplicates inside a straight forward path should not create bogus cusps.
    const std::vector<Pose2D> with_dups{
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0},
        {0.1, 0.0, 0.0},
        {0.1, 0.0, 0.0},
        {0.2, 0.0, 0.0},
    };
    const auto dup_segs = PathSegmenter::segment(with_dups, cfg);
    ASSERT_EQ(dup_segs.size(), 1U);
    EXPECT_EQ(dup_segs[0].direction, SegmentDirection::Forward);
    EXPECT_EQ(dup_segs[0].points.size(), 3U);
    EXPECT_NEAR(dup_segs[0].total_length, 0.2, 1e-9);
}

TEST(FrenetProjectionTest, SignConventionsAngleWrapAndInterpolation)
{
    const auto path = make_straight_path(Pose2D{0.0, 0.0, std::numbers::pi}, 2.0, 0.5, false);
    const auto segs = PathSegmenter::segment(path, 0.30, 2);
    ASSERT_EQ(segs.size(), 1U);

    // Path runs in -x with theta = +pi; left normal of theta = pi is (0, -1).
    // So a point at y = -0.12 lies +0.12 m to the left of the reference tangent.
    const FrenetProjection left_proj =
        project_onto_segment(Pose2D{-0.75, -0.12, -std::numbers::pi + 0.05}, segs[0]);
    ASSERT_TRUE(left_proj.valid);
    EXPECT_NEAR(left_proj.reference_pose.x, -0.75, 1e-9);
    EXPECT_NEAR(left_proj.reference_pose.y, 0.0, 1e-9);
    EXPECT_NEAR(left_proj.e_y, 0.12, 1e-9);
    EXPECT_NEAR(left_proj.e_theta, 0.05, 1e-9);
    EXPECT_NEAR(left_proj.arc_length, 0.75, 1e-9);
    EXPECT_NEAR(left_proj.remaining_arc_length, 1.25, 1e-9);
    EXPECT_EQ(left_proj.point_index, 1U);
    EXPECT_NEAR(left_proj.segment_t, 0.5, 1e-9);

    // Point on the opposite side (y = +0.08) has negative e_y.
    const FrenetProjection right_proj =
        project_onto_segment(Pose2D{-0.75, 0.08, std::numbers::pi - 0.10}, segs[0]);
    ASSERT_TRUE(right_proj.valid);
    EXPECT_NEAR(right_proj.e_y, -0.08, 1e-9);
    EXPECT_NEAR(right_proj.e_theta, -0.10, 1e-9);
}

TEST(LongitudinalProfilerTest, EnforcesCurvatureStopErrorGuardAndSlewBounds)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.80;
    cfg.vx_min = -0.40;
    cfg.wz_max = 1.00;
    cfg.ax_max = 10.0;   // Relaxed slew to inspect static bounds first.
    cfg.ax_min = -10.0;
    cfg.max_lateral_accel = 0.50;
    cfg.v_min_lqr = 0.08;
    cfg.min_approach_linear_velocity = 0.05;
    cfg.slowdown_heading_error = 0.35;
    cfg.slowdown_lateral_error = 0.20;

    // 1. Curvature bound: kappa = 2.0 -> sqrt(0.5/2.0) = 0.50, wz_max/2.0 = 0.50.
    const double v_curv = compute_longitudinal_speed(cfg, false, 2.0, 5.0, 0.0, 0.0, 0.50, false);
    EXPECT_NEAR(v_curv, 0.50, 1e-3);

    // 2. Stop deceleration ramp: d_rem = 0.005, |a_decel| = 10 -> sqrt(0.1) = 0.3162.
    cfg.ax_min = -1.0;
    const double v_ramp = compute_longitudinal_speed(cfg, false, 0.0, 0.08, 0.0, 0.0, 0.40, false);
    EXPECT_NEAR(v_ramp, std::sqrt(2.0 * 1.0 * 0.08), 1e-3);

    // 3. Large-error linearization guard scales speed linearly down toward v_min_lqr.
    const double v_clear = compute_longitudinal_speed(cfg, false, 0.0, 5.0, 0.0, 0.0, 0.80, false);
    const double v_large_err = compute_longitudinal_speed(cfg, false, 0.0, 5.0, 0.45, 0.0, 0.80, false);
    EXPECT_GT(v_clear, 0.70);
    EXPECT_LT(v_large_err, v_clear);
    EXPECT_GE(v_large_err, cfg.v_min_lqr - 1e-6);

    // 4. Slew-rate clamp against ax_max and ax_min.
    cfg.ax_max = 1.0;
    cfg.ax_min = -1.0;
    const double v_accel = compute_longitudinal_speed(cfg, false, 0.0, 5.0, 0.0, 0.0, 0.10, false);
    EXPECT_NEAR(v_accel, 0.15, 1e-9);
    const double v_brake = compute_longitudinal_speed(cfg, false, 0.0, 5.0, 0.0, 0.0, 0.40, true);
    EXPECT_NEAR(v_brake, 0.35, 1e-9);
    const double v_rev_accel = compute_longitudinal_speed(cfg, true, 0.0, 5.0, 0.0, 0.0, -0.10, false);
    EXPECT_NEAR(v_rev_accel, -0.15, 1e-9);
}

TEST(LqrControllerCoreTest, ClosedLoopStraightLineLateralStepConvergesMonotonically)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.wz_max = 1.50;
    cfg.xy_goal_tolerance = 0.10;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 4.5, 0.05, false);
    ASSERT_TRUE(controller.set_path(path));

    Pose2D pose{0.0, 0.15, 0.0};
    Velocity2D vel{0.25, 0.0};

    double min_e_y = pose.y;
    double settled_e_y = pose.y;
    bool observed_settled = false;

    for (int step = 0; step < 220; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);

        min_e_y = std::min(min_e_y, res.debug.e_y);
        if (pose.x >= 2.5 && pose.x <= 4.0) {
            settled_e_y = res.debug.e_y;
            observed_settled = true;
        }

        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    ASSERT_TRUE(observed_settled);
    EXPECT_LT(std::abs(settled_e_y), 0.01);
    // Bounded overshoot (< 0.02 m opposite sign for a 0.15 m initial step).
    EXPECT_GT(min_e_y, -0.02);
    // Reaches final pose cleanly.
    const double dist_to_goal = std::hypot(pose.x - path.back().x, pose.y - path.back().y);
    EXPECT_LE(dist_to_goal, cfg.xy_goal_tolerance * 1.25);
    EXPECT_NEAR(vel.linear_x, 0.0, 1e-6);
}

TEST(LqrControllerCoreTest, ClosedLoopConstantCurvatureArcNeedsFeedforward)
{
    auto run_arc_sim = [](bool enable_ff, double& max_steady_ey, double& mean_abs_wff) {
        LqrConfig cfg{};
        cfg.control_dt = 0.05;
        cfg.vx_max = 0.45;
        cfg.wz_max = 1.50;
        cfg.max_lateral_accel = 0.60;
        cfg.min_turning_radius = 0.30;
        cfg.xy_goal_tolerance = 0.08;
        cfg.enable_curvature_feedforward = enable_ff;

        LqrControllerCore controller;
        ASSERT_TRUE(controller.configure(cfg));

        const double radius = 0.50;
        const auto path = make_arc_path(
            Pose2D{0.0, 0.0, 0.0}, radius, 1.5 * std::numbers::pi, 0.02, false, true);
        ASSERT_TRUE(controller.set_path(path));

        Pose2D pose = path.front();
        Velocity2D vel{0.40, 0.40 / radius};

        max_steady_ey = 0.0;
        double sum_abs_wff = 0.0;
        int steady_samples = 0;

        for (int step = 0; step < 120; ++step) {
            const LqrStepResult res = controller.compute_command(pose, vel);
            ASSERT_TRUE(res.valid);

            if (step >= 25 && !res.debug.goal_heading_aligning && res.debug.remaining_segment_length > 0.30) {
                max_steady_ey = std::max(max_steady_ey, std::abs(res.debug.e_y));
                sum_abs_wff += std::abs(res.debug.w_ff);
                ++steady_samples;
            }

            pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
            vel = Velocity2D{res.command.linear_x, res.command.angular_z};
        }

        ASSERT_GT(steady_samples, 20);
        mean_abs_wff = sum_abs_wff / static_cast<double>(steady_samples);
    };

    double max_ey_with_ff = 0.0;
    double mean_wff_enabled = 0.0;
    run_arc_sim(true, max_ey_with_ff, mean_wff_enabled);

    double max_ey_without_ff = 0.0;
    double mean_wff_disabled = 0.0;
    run_arc_sim(false, max_ey_without_ff, mean_wff_disabled);

    EXPECT_LT(max_ey_with_ff, 0.01);
    EXPECT_GT(mean_wff_enabled, 0.50);
    EXPECT_DOUBLE_EQ(mean_wff_disabled, 0.0);
    // Without curvature feedforward, lateral feedback alone must carry the full yaw rate, degrading error severely.
    EXPECT_GT(max_ey_without_ff, 0.05);
    EXPECT_GT(max_ey_without_ff, 5.0 * max_ey_with_ff);
}

TEST(LqrControllerCoreTest, ClosedLoopReverseSegmentConvergesStably)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.35;
    cfg.wz_max = 1.50;
    cfg.xy_goal_tolerance = 0.10;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // Straight reverse segment from (0, 0) to (-3.5, 0) while robot faces +x (theta = 0).
    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 3.5, 0.05, true);
    ASSERT_TRUE(controller.set_path(path));
    ASSERT_EQ(controller.segment_count(), 1U);
    ASSERT_TRUE(controller.segments()[0].is_reverse());

    Pose2D pose{0.0, 0.10, 0.0};
    Velocity2D vel{-0.20, 0.0};

    double max_abs_ey = 0.0;
    double settled_ey = 1.0;
    bool saw_negative_v = false;

    for (int step = 0; step < 260; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        EXPECT_TRUE(res.debug.segment_reverse);

        if (res.command.linear_x < -0.05) {
            saw_negative_v = true;
        }
        max_abs_ey = std::max(max_abs_ey, std::abs(res.debug.e_y));
        if (pose.x <= -2.0 && pose.x >= -3.1) {
            settled_ey = res.debug.e_y;
        }

        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    EXPECT_TRUE(saw_negative_v);
    EXPECT_LT(max_abs_ey, 0.15);
    EXPECT_LT(std::abs(settled_ey), 0.01);
    const double dist_to_goal = std::hypot(pose.x - path.back().x, pose.y - path.back().y);
    EXPECT_LE(dist_to_goal, cfg.xy_goal_tolerance * 1.25);
}

TEST(LqrControllerCoreTest, ClosedLoopReverseArcTracksCurvatureStably)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.35;
    cfg.wz_max = 1.50;
    cfg.max_lateral_accel = 0.60;
    cfg.min_turning_radius = 0.30;
    cfg.xy_goal_tolerance = 0.08;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    const double radius = 0.80;
    const auto path = make_arc_path(Pose2D{0.0, 0.0, 0.0}, radius, 2.8, 0.03, true, true);
    ASSERT_TRUE(controller.set_path(path));
    ASSERT_EQ(controller.segment_count(), 1U);
    ASSERT_TRUE(controller.segments()[0].is_reverse());

    Pose2D pose = path.front();
    pose.y += 0.06;  // Small initial cross-track perturbation on a curved reverse arc.
    Velocity2D vel{-0.30, -0.30 / radius};

    double max_steady_ey = 0.0;
    int steady_samples = 0;

    for (int step = 0; step < 180; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        EXPECT_TRUE(res.debug.segment_reverse);

        if (step >= 65 && !res.debug.goal_heading_aligning && res.debug.remaining_segment_length > 0.25) {
            max_steady_ey = std::max(max_steady_ey, std::abs(res.debug.e_y));
            // For reverse motion with kappa_ref = +1/R, feedforward w_ff = v_cmd * kappa_ref must be negative.
            EXPECT_LT(res.debug.w_ff, -0.25);
            ++steady_samples;
        }

        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    ASSERT_GT(steady_samples, 20);
    EXPECT_LT(max_steady_ey, 0.01);
}

TEST(LqrControllerCoreTest, ClosedLoopForwardToReverseCuspManeuver)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.45;
    cfg.vx_min = -0.35;
    cfg.wz_max = 1.50;
    cfg.ax_max = 1.00;
    cfg.ax_min = -1.00;
    cfg.az_max = 2.00;
    cfg.cusp_tolerance = 0.08;
    cfg.xy_goal_tolerance = 0.08;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // Segment 0: Forward straight from (0, 0, 0) to cusp at (1.5, 0, 0).
    const auto fwd = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.5, 0.04, false);
    // Segment 1: Reverse arc from cusp (1.5, 0, 0) curving smoothly to the right rear.
    const auto rev = make_arc_path(fwd.back(), 1.2, 0.90, 0.04, true, true);

    std::vector<Pose2D> path = fwd;
    path.insert(path.end(), rev.begin() + 1, rev.end());
    ASSERT_TRUE(controller.set_path(path));
    ASSERT_EQ(controller.segment_count(), 2U);
    EXPECT_FALSE(controller.segments()[0].is_reverse());
    EXPECT_TRUE(controller.segments()[1].is_reverse());

    Pose2D pose{0.0, 0.05, 0.0};
    Velocity2D vel{0.0, 0.0};

    bool saw_forward_segment = false;
    bool saw_cusp_zero_stop = false;
    bool saw_reverse_segment = false;
    std::size_t prev_seg = 0;

    for (int step = 0; step < 360; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);

        // Verify linear slew rate is respected on every tick.
        const double max_dv = std::max(cfg.ax_max, std::abs(cfg.ax_min)) * cfg.control_dt + 1e-9;
        EXPECT_LE(std::abs(res.command.linear_x - vel.linear_x), max_dv);

        if (res.debug.segment_index == 0 && res.command.linear_x > 0.10) {
            saw_forward_segment = true;
            EXPECT_FALSE(res.debug.segment_reverse);
        }
        if (prev_seg == 0 && res.debug.segment_index == 1) {
            // Segment transition must happen cleanly at zero linear velocity.
            EXPECT_NEAR(res.command.linear_x, 0.0, 1e-6);
            saw_cusp_zero_stop = true;
        }
        if (res.debug.segment_index == 1 && res.command.linear_x < -0.10) {
            saw_reverse_segment = true;
            EXPECT_TRUE(res.debug.segment_reverse);
        }

        prev_seg = res.debug.segment_index;
        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    EXPECT_TRUE(saw_forward_segment);
    EXPECT_TRUE(saw_cusp_zero_stop);
    EXPECT_TRUE(saw_reverse_segment);
    EXPECT_EQ(controller.active_segment_index(), 1U);

    const Pose2D& goal = path.back();
    const double dist_to_goal = std::hypot(pose.x - goal.x, pose.y - goal.y);
    const double heading_err = std::abs(wrap_angle(pose.theta - goal.theta));
    EXPECT_LE(dist_to_goal, cfg.xy_goal_tolerance * 1.25);
    EXPECT_LT(heading_err, 0.05);
    EXPECT_NEAR(vel.linear_x, 0.0, 1e-6);
}

TEST(LqrControllerCoreTest, GoalArrivalInPlaceHeadingAlignment)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.wz_max = 1.20;
    cfg.az_max = 2.00;
    cfg.goal_heading_kp = 2.0;
    cfg.xy_goal_tolerance = 0.25;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.0, 0.1, false);
    ASSERT_TRUE(controller.set_path(path));

    // Start inside xy_goal_tolerance of (1.0, 0.0, 0.0) with 0.8 rad heading error.
    Pose2D pose{0.92, 0.04, 0.80};
    Velocity2D vel{0.0, 0.0};

    for (int step = 0; step < 80; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        EXPECT_TRUE(res.debug.goal_heading_aligning);
        EXPECT_DOUBLE_EQ(res.command.linear_x, 0.0);
        EXPECT_LE(std::abs(res.command.angular_z), cfg.wz_max + 1e-9);

        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    EXPECT_LT(std::abs(wrap_angle(pose.theta - path.back().theta)), 0.01);
    EXPECT_NEAR(vel.linear_x, 0.0, 1e-9);
}

TEST(LqrControllerCoreTest, ConfigureValidationPreservesPreviousValidState)
{
    LqrControllerCore controller;
    EXPECT_FALSE(controller.is_configured());
    EXPECT_FALSE(controller.compute_command(Pose2D{}, Velocity2D{}).valid);

    LqrConfig valid_cfg{};
    ASSERT_TRUE(controller.configure(valid_cfg));
    EXPECT_TRUE(controller.is_configured());

    LqrConfig bad_cfg = valid_cfg;
    bad_cfg.q_lateral = -1.0;
    EXPECT_FALSE(controller.configure(bad_cfg));
    EXPECT_TRUE(controller.is_configured());
    EXPECT_DOUBLE_EQ(controller.config().q_lateral, valid_cfg.q_lateral);
}

TEST(LqrControllerCoreTest, QuantizedPlannerHeadingHasZeroSteadyStateLateralBias)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.wz_max = 1.50;
    cfg.q_lateral = 12.0;
    cfg.q_heading = 4.0;
    cfg.r_angular = 1.0;
    cfg.xy_goal_tolerance = 0.10;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // Straight path at true geometric heading 1.72 rad, with pose.theta biased by -0.06 rad
    // (mimicking SmacPlannerHybrid 72-bin angle quantization on off-grid straight segments).
    const double true_heading = 1.72;
    const double quantized_heading = true_heading - 0.06;
    std::vector<Pose2D> path;
    for (int i = 0; i <= 60; ++i) {
        const double s = 0.05 * static_cast<double>(i);
        path.push_back(Pose2D{
            .x = s * std::cos(true_heading),
            .y = s * std::sin(true_heading),
            .theta = quantized_heading,
        });
    }
    ASSERT_TRUE(controller.set_path(path));

    Pose2D pose{0.0, 0.0, true_heading};
    Velocity2D vel{0.50, 0.0};
    double max_abs_ey = 0.0;
    for (int step = 0; step < 80; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        max_abs_ey = std::max(max_abs_ey, std::abs(res.debug.e_y));
        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    EXPECT_LT(max_abs_ey, 1e-3);
}

TEST(LqrControllerCoreTest, StictionAndExternalSlowdownDoNotDeadlockSlewClamp)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.wz_max = 1.00;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.az_max = 1.50;
    cfg.yaw_rate_lag_threshold = 0.0;  // Isolate slew-clamp behavior from yaw-rate lag throttling.
    cfg.xy_goal_tolerance = 0.10;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 3.0, 0.05, false);
    ASSERT_TRUE(controller.set_path(path));

    // Measured /odom stays pinned at zero (simulating tire static friction or external slowdown).
    const Pose2D pose{0.0, 0.12, 0.0};
    const Velocity2D stalled_odom{0.0, 0.0};

    double max_v_cmd = 0.0;
    double max_abs_w_cmd = 0.0;
    for (int step = 0; step < 25; ++step) {
        const LqrStepResult res = controller.compute_command(pose, stalled_odom);
        ASSERT_TRUE(res.valid);
        max_v_cmd = std::max(max_v_cmd, res.command.linear_x);
        max_abs_w_cmd = std::max(max_abs_w_cmd, std::abs(res.command.angular_z));
    }

    // Without internal last_cmd_ slew tracking, v_cmd would stay trapped at ax_max * dt = 0.04 m/s.
    EXPECT_GT(max_v_cmd, 0.45);
    EXPECT_GT(max_abs_w_cmd, 0.30);
}

TEST(PathSegmenterTest, AbsorbsSpuriousMicroReversalsFromPlannerSmoothing)
{
    // Forward path with a noisy 1-step (0.04 m) backward blip in the middle and at the start.
    std::vector<Pose2D> path;
    path.push_back(Pose2D{0.04, 0.0, 0.0});
    path.push_back(Pose2D{0.00, 0.0, 0.0});  // 0.04 m leading reverse jitter
    for (int i = 1; i <= 20; ++i) {
        path.push_back(Pose2D{0.05 * static_cast<double>(i), 0.0, 0.0});
    }
    path.push_back(Pose2D{0.96, 0.0, 0.0});  // 0.04 m interior reverse jitter
    for (int i = 21; i <= 40; ++i) {
        path.push_back(Pose2D{0.05 * static_cast<double>(i), 0.0, 0.0});
    }

    LqrConfig cfg{};
    cfg.min_reversal_segment_length = 0.08;
    const auto segments = PathSegmenter::segment(path, cfg);
    ASSERT_EQ(segments.size(), 1U);
    EXPECT_EQ(segments[0].direction, SegmentDirection::Forward);
    // Every point tangent must stay aligned with forward (+x) travel (no 180 deg single-point flip).
    for (const auto& pt : segments[0].points) {
        EXPECT_LT(std::abs(wrap_angle(pt.tangent_theta)), 0.25);
    }
}

TEST(LqrControllerCoreTest, DirectionAwareInPlaceHeadingAlignmentHandlesForwardAndReverse)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.30;
    cfg.wz_max = 1.00;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.az_max = 1.50;
    cfg.goal_heading_kp = 2.0;
    cfg.heading_align_enter_rad = 0.65;
    cfg.heading_align_exit_rad = 0.25;
    cfg.min_in_place_angular_vel = 0.25;
    cfg.xy_goal_tolerance = 0.15;

    // Case A: Forward path running in -x while robot initially faces +x (180 deg heading error).
    {
        LqrControllerCore controller;
        ASSERT_TRUE(controller.configure(cfg));
        const auto fwd_path = make_straight_path(Pose2D{0.0, 0.0, std::numbers::pi}, 2.0, 0.05, false);
        ASSERT_TRUE(controller.set_path(fwd_path));

        Pose2D pose{0.0, 0.0, 0.0};
        Velocity2D vel{0.0, 0.0};
        bool saw_in_place_align = false;
        bool saw_forward_cruise = false;

        for (int step = 0; step < 260; ++step) {
            const LqrStepResult res = controller.compute_command(pose, vel);
            ASSERT_TRUE(res.valid);
            if (res.debug.path_heading_aligning) {
                saw_in_place_align = true;
                EXPECT_NEAR(res.command.linear_x, 0.0, 1e-6);
            } else if (res.command.linear_x > 0.20) {
                saw_forward_cruise = true;
            }
            pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
            vel = Velocity2D{res.command.linear_x, res.command.angular_z};
        }

        EXPECT_TRUE(saw_in_place_align);
        EXPECT_TRUE(saw_forward_cruise);
        EXPECT_LE(std::hypot(pose.x - fwd_path.back().x, pose.y - fwd_path.back().y), cfg.xy_goal_tolerance * 1.25);
    }

    // Case B: Reverse path running in -x while robot faces +x (already aligned for reversing).
    {
        LqrControllerCore controller;
        ASSERT_TRUE(controller.configure(cfg));
        const auto rev_path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.5, 0.05, true);
        ASSERT_TRUE(controller.set_path(rev_path));

        Pose2D pose{0.0, 0.0, 0.0};
        Velocity2D vel{0.0, 0.0};
        bool saw_reverse_cruise = false;
        for (int step = 0; step < 200; ++step) {
            const LqrStepResult res = controller.compute_command(pose, vel);
            ASSERT_TRUE(res.valid);
            EXPECT_FALSE(res.debug.path_heading_aligning);
            if (res.command.linear_x < -0.15) {
                saw_reverse_cruise = true;
            }
            pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
            vel = Velocity2D{res.command.linear_x, res.command.angular_z};
        }

        EXPECT_TRUE(saw_reverse_cruise);
        EXPECT_LE(std::hypot(pose.x - rev_path.back().x, pose.y - rev_path.back().y), cfg.xy_goal_tolerance * 1.25);
    }
}

TEST(LqrControllerCoreTest, GoalOvershootRecoversIntoToleranceCircle)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.25;
    cfg.wz_max = 1.00;
    cfg.min_approach_linear_velocity = 0.10;
    cfg.xy_goal_tolerance = 0.20;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));
    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.0, 0.05, false);
    ASSERT_TRUE(controller.set_path(path));

    // Robot overshot 0.35 m past goal (1.0, 0.0).
    Pose2D pose{1.35, 0.0, 0.0};
    Velocity2D vel{0.0, 0.0};
    bool saw_pullback = false;
    for (int step = 0; step < 120; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        if (res.command.linear_x < -0.02) {
            saw_pullback = true;
        }
        pose = step_unicycle(pose, res.command.linear_x, res.command.angular_z, cfg.control_dt);
        vel = Velocity2D{res.command.linear_x, res.command.angular_z};
    }

    EXPECT_TRUE(saw_pullback);
    EXPECT_LE(std::hypot(pose.x - path.back().x, pose.y - path.back().y), cfg.xy_goal_tolerance);
}

TEST(LqrControllerCoreTest, PredictiveHorizonAndCurvePreviewStabilizeDelayedCornerTracking)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.25;
    cfg.wz_max = 1.00;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.az_max = 1.50;
    cfg.q_lateral = 10.0;
    cfg.q_heading = 4.0;
    cfg.r_angular = 1.0;
    cfg.max_lateral_accel = 0.30;
    cfg.curvature_wz_fraction = 0.65;
    cfg.curvature_preview_dist = 0.45;
    cfg.prediction_horizon_s = 0.25;
    cfg.enable_angular_slew_limit = false;
    cfg.curvature_window = 5;
    cfg.xy_goal_tolerance = 0.15;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // Straight (1.5 m) -> 90 deg left corner (R = 0.60 m) -> Straight (2.0 m).
    const auto s0 = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.5, 0.05, false);
    const auto arc = make_arc_path(s0.back(), 0.60, 0.5 * std::numbers::pi, 0.05, false, true);
    const auto s1 = make_straight_path(arc.back(), 2.0, 0.05, false);
    std::vector<Pose2D> path = s0;
    path.insert(path.end(), arc.begin() + 1, arc.end());
    path.insert(path.end(), s1.begin() + 1, s1.end());
    ASSERT_TRUE(controller.set_path(path));

    // Simulate realistic Wheeltec plant: single 1.5 rad/s^2 vehicle smoother + 250 ms dead time
    // + 80 ms first-order lag + 0.87 yaw gain (vehicle acc_lim_theta=1.5 unchanged).
    Pose2D pose{0.0, 0.0, 0.0};
    Velocity2D vel{0.40, 0.0};
    double smoothed_w = 0.0;
    std::array<double, 5> w_delay{0.0, 0.0, 0.0, 0.0, 0.0};
    std::size_t delay_head = 0;

    double max_abs_ey = 0.0;
    bool slowed_before_corner = false;

    for (int step = 0; step < 220; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        if (pose.x > 1.1 && pose.x < 1.5 && res.command.linear_x < 0.45) {
            slowed_before_corner = true;
        }
        max_abs_ey = std::max(max_abs_ey, std::abs(res.debug.e_y));

        // Downstream velocity_smoother enforcing vehicle acc_lim_theta = 1.5 rad/s^2.
        const double max_dw = cfg.az_max * cfg.control_dt;
        smoothed_w = std::clamp(res.command.angular_z, smoothed_w - max_dw, smoothed_w + max_dw);

        const double delayed_w = w_delay[delay_head];
        w_delay[delay_head] = smoothed_w;
        delay_head = (delay_head + 1) % w_delay.size();

        vel.linear_x += (cfg.control_dt / 0.15) * (res.command.linear_x - vel.linear_x);
        vel.angular_z += (cfg.control_dt / 0.08) * ((0.87 * delayed_w) - vel.angular_z);
        pose = step_unicycle(pose, vel.linear_x, vel.angular_z, cfg.control_dt);
    }

    EXPECT_TRUE(slowed_before_corner);
    EXPECT_LT(max_abs_ey, 0.05);
}

TEST(LqrControllerCoreTest, YawRateLagGuardPreventsSCurveInflectionOvershoot)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.25;
    cfg.wz_max = 1.00;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.az_max = 1.50;
    cfg.q_lateral = 10.0;
    cfg.q_heading = 4.0;
    cfg.r_angular = 1.0;
    cfg.v_min_lqr = 0.12;
    cfg.max_lateral_accel = 0.30;
    cfg.curvature_wz_fraction = 0.65;
    cfg.curvature_preview_dist = 0.45;
    cfg.prediction_horizon_s = 0.25;
    cfg.yaw_rate_lag_threshold = 0.35;
    cfg.enable_angular_slew_limit = false;
    cfg.curvature_window = 5;
    cfg.xy_goal_tolerance = 0.15;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // Tight S-curve: R = 0.35 m right turn -> immediate R = 0.70 m left turn -> straight.
    const auto arc1 = make_arc_path(Pose2D{0.0, 0.0, 0.0}, 0.35, 1.05, 0.05, false, false);
    const auto arc2 = make_arc_path(arc1.back(), 0.70, 1.05, 0.05, false, true);
    const auto straight = make_straight_path(arc2.back(), 1.5, 0.05, false);
    std::vector<Pose2D> path = arc1;
    path.insert(path.end(), arc2.begin() + 1, arc2.end());
    path.insert(path.end(), straight.begin() + 1, straight.end());
    ASSERT_TRUE(controller.set_path(path));

    Pose2D pose{0.0, 0.0, 0.0};
    Velocity2D vel{0.0, 0.0};
    double smoothed_w = 0.0;
    std::array<double, 5> w_delay{0.0, 0.0, 0.0, 0.0, 0.0};
    std::size_t delay_head = 0;

    double max_abs_ey = 0.0;
    for (int step = 0; step < 260; ++step) {
        const LqrStepResult res = controller.compute_command(pose, vel);
        ASSERT_TRUE(res.valid);
        max_abs_ey = std::max(max_abs_ey, std::abs(res.debug.e_y));

        const double max_dw = cfg.az_max * cfg.control_dt;
        smoothed_w = std::clamp(res.command.angular_z, smoothed_w - max_dw, smoothed_w + max_dw);

        const double delayed_w = w_delay[delay_head];
        w_delay[delay_head] = smoothed_w;
        delay_head = (delay_head + 1) % w_delay.size();

        vel.linear_x += (cfg.control_dt / 0.15) * (res.command.linear_x - vel.linear_x);
        vel.angular_z += (cfg.control_dt / 0.08) * ((0.87 * delayed_w) - vel.angular_z);
        pose = step_unicycle(pose, vel.linear_x, vel.angular_z, cfg.control_dt);
    }

    EXPECT_LT(max_abs_ey, 0.05);
}

TEST(LqrControllerCoreTest, DynamicSpeedCapAppliesBeforeSlewAndRecoversCleanly)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.40;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.yaw_rate_lag_threshold = 0.0;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));
    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 5.0, 0.05, false);
    ASSERT_TRUE(controller.set_path(path));

    // Seed cruise at 0.40 m/s.
    LqrStepResult res = controller.compute_command(Pose2D{0.5, 0.0, 0.0}, Velocity2D{0.40, 0.0});
    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.command.linear_x, 0.40, 1e-6);

    // Apply obstacle speed cap of 0.14 m/s: must slew down by |ax_min| * dt = 0.04 m/s per tick.
    const LqrObstacleRegulation cap{.has_speed_cap = true, .max_speed = 0.14, .hold_stop = false};
    res = controller.compute_command(Pose2D{0.52, 0.0, 0.0}, Velocity2D{0.40, 0.0}, cap);
    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.command.linear_x, 0.36, 1e-6);

    for (int i = 0; i < 8; ++i) {
        res = controller.compute_command(Pose2D{0.55 + (0.01 * i), 0.0, 0.0}, Velocity2D{0.10, 0.0}, cap);
        ASSERT_TRUE(res.valid);
    }
    EXPECT_NEAR(res.command.linear_x, 0.14, 1e-6);

    // Lift cap: even if measured odom velocity is still 0.05 m/s (stiction), last_cmd_ slews up
    // cleanly at ax_max * dt = 0.04 m/s per tick without v0-style deadlock.
    res = controller.compute_command(Pose2D{0.70, 0.0, 0.0}, Velocity2D{0.05, 0.0});
    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.command.linear_x, 0.18, 1e-6);
}

TEST(LqrControllerCoreTest, ObstacleHoldZeroesAngularTargetDespiteLargeLateralOffset)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.35;
    cfg.wz_max = 1.00;
    cfg.ax_min = -0.60;
    cfg.az_max = 1.20;
    cfg.enable_angular_slew_limit = true;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));
    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 5.0, 0.05, false);
    ASSERT_TRUE(controller.set_path(path));

    // Pose has significant lateral offset (e_y = 0.15 m) and heading error (0.20 rad),
    // which would normally induce large w_fb != 0.
    const Pose2D offset_pose{1.0, 0.15, 0.20};
    const LqrStepResult nominal = controller.preview_nominal_command(offset_pose, Velocity2D{0.25, 0.30});
    ASSERT_TRUE(nominal.valid);
    EXPECT_GT(std::abs(nominal.command.angular_z), 0.15);

    const LqrObstacleRegulation hold{.has_speed_cap = true, .max_speed = 0.0, .hold_stop = true};
    LqrStepResult res{};
    for (int i = 0; i < 15; ++i) {
        res = controller.compute_command(offset_pose, Velocity2D{0.25, 0.30}, hold);
        ASSERT_TRUE(res.valid);
    }
    EXPECT_NEAR(res.command.linear_x, 0.0, 1e-6);
    EXPECT_NEAR(res.command.angular_z, 0.0, 1e-6);
    EXPECT_NEAR(res.debug.w_ff, 0.0, 1e-6);
    EXPECT_NEAR(res.debug.w_fb, 0.0, 1e-6);
}

TEST(LqrControllerCoreTest, PreviewNominalCommandDoesNotMutateControllerState)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.ax_max = 0.80;
    cfg.cusp_tolerance = 0.10;

    auto make_cusp_path = []() {
        auto seg1 = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.0, 0.05, false);
        auto seg2 = make_straight_path(Pose2D{1.0, 0.0, 0.0}, 1.0, 0.05, true);
        seg1.insert(seg1.end(), seg2.begin() + 1, seg2.end());
        return seg1;
    };

    LqrControllerCore baseline;
    LqrControllerCore with_previews;
    ASSERT_TRUE(baseline.configure(cfg));
    ASSERT_TRUE(with_previews.configure(cfg));
    const auto path = make_cusp_path();
    ASSERT_TRUE(baseline.set_path(path));
    ASSERT_TRUE(with_previews.set_path(path));

    // Advance near cusp, then preview multiple times at different poses (including past cusp).
    const Pose2D p1{0.40, 0.05, 0.05};
    const Velocity2D v1{0.20, 0.0};
    const LqrStepResult b1 = baseline.compute_command(p1, v1);

    const LqrStepResult pre_cruise = with_previews.preview_nominal_command(Pose2D{0.50, 0.0, 0.0}, Velocity2D{0.50, 0.0});
    EXPECT_TRUE(pre_cruise.valid);
    EXPECT_GT(pre_cruise.command.linear_x, 0.25);

    const LqrStepResult pre_cusp = with_previews.preview_nominal_command(Pose2D{0.98, 0.0, 0.0}, Velocity2D{0.50, 0.0});
    EXPECT_TRUE(pre_cusp.valid);
    EXPECT_NEAR(pre_cusp.command.linear_x, 0.0, 1e-6);
    EXPECT_EQ(with_previews.active_segment_index(), 0u);

    const LqrStepResult w1 = with_previews.compute_command(p1, v1);
    EXPECT_NEAR(w1.command.linear_x, b1.command.linear_x, 1e-9);
    EXPECT_NEAR(w1.command.angular_z, b1.command.angular_z, 1e-9);
    EXPECT_EQ(with_previews.active_segment_index(), baseline.active_segment_index());
}

TEST(LqrControllerCoreTest, BrakingEnvelopeCurvaturePreviewDeceleratesSmoothlyBeforeTurn)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.wz_max = 1.00;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.max_lateral_accel = 0.30;
    cfg.min_turning_radius = 0.30;
    cfg.curvature_wz_fraction = 0.65;
    cfg.curvature_preview_dist = 0.45;
    cfg.prediction_horizon_s = 0.0;
    cfg.yaw_rate_lag_threshold = 0.0;
    cfg.curvature_window = 3;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // 2.0 m straight followed by a tight R = 0.30 m left turn (kappa = 3.333/m, v_corner ~ 0.195 m/s).
    const auto straight = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 2.0, 0.05, false);
    const auto arc = make_arc_path(straight.back(), 0.30, 1.57, 0.05, false, true);
    std::vector<Pose2D> path = straight;
    path.insert(path.end(), arc.begin() + 1, arc.end());
    ASSERT_TRUE(controller.set_path(path));

    // Far from corner (ds ~ 1.4 m): braking envelope allows full vx_max = 0.50 m/s.
    const LqrStepResult far_preview =
        controller.preview_nominal_command(Pose2D{0.60, 0.0, 0.0}, Velocity2D{0.50, 0.0});
    ASSERT_TRUE(far_preview.valid);
    EXPECT_NEAR(far_preview.command.linear_x, 0.50, 1e-3);

    // Entering braking envelope right before the corner (x = 1.98 m, ds = 0.02..0.15 m to full
    // corner curvature): speed tapers smoothly below vx_max without premature clamping far away.
    const LqrStepResult near_preview =
        controller.preview_nominal_command(Pose2D{1.98, 0.0, 0.0}, Velocity2D{0.50, 0.0});
    ASSERT_TRUE(near_preview.valid);
    EXPECT_LT(near_preview.command.linear_x, 0.48);
    EXPECT_GT(near_preview.command.linear_x, 0.18);

    // With prediction_horizon_s = 0.20 s (and Shipped TOML ax_min = -0.60, vx = 0.35),
    // ctrl_proj sits 0.07 m ahead (at 2.02 m when robot is at 1.95 m), so braking begins
    // prediction_horizon_s early and tapers smoothly before the unpredicted pose reaches it.
    cfg.vx_max = 0.35;
    cfg.ax_min = -0.60;
    cfg.prediction_horizon_s = 0.20;
    ASSERT_TRUE(controller.configure(cfg));
    ASSERT_TRUE(controller.set_path(path));
    const LqrStepResult pred_near =
        controller.preview_nominal_command(Pose2D{1.95, 0.0, 0.0}, Velocity2D{0.35, 0.0});
    ASSERT_TRUE(pred_near.valid);
    EXPECT_LT(pred_near.command.linear_x, 0.34);
    EXPECT_GT(pred_near.command.linear_x, 0.18);
}

TEST(LqrControllerCoreTest, GoalOvershootPullBackRespectsObstacleHold)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.35;
    cfg.vx_min = -0.20;
    cfg.ax_min = -0.60;
    cfg.az_max = 1.20;
    cfg.enable_angular_slew_limit = true;
    cfg.xy_goal_tolerance = 0.10;
    cfg.min_approach_linear_velocity = 0.10;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));
    const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 1.0, 0.05, false);
    ASSERT_TRUE(controller.set_path(path));

    // Overshot 0.15 m past goal (outside xy_goal_tolerance = 0.10 m) with heading error.
    const Pose2D overshot_pose{1.15, 0.0, 0.25};
    const LqrObstacleRegulation hold{.has_speed_cap = true, .max_speed = 0.0, .hold_stop = true};
    LqrStepResult res{};
    for (int i = 0; i < 15; ++i) {
        res = controller.compute_command(overshot_pose, Velocity2D{-0.10, 0.20}, hold);
        ASSERT_TRUE(res.valid);
    }
    EXPECT_NEAR(res.command.linear_x, 0.0, 1e-6);
    EXPECT_NEAR(res.command.angular_z, 0.0, 1e-6);
}

TEST(LqrControllerCoreTest, ObstacleHoldPreservesCurvatureWhileBrakingAndZeroesWhenStopped)
{
    LqrConfig cfg{};
    cfg.control_dt = 0.05;
    cfg.vx_max = 0.50;
    cfg.vx_min = -0.30;
    cfg.wz_max = 1.50;
    cfg.ax_max = 0.80;
    cfg.ax_min = -0.80;
    cfg.enable_angular_slew_limit = false;

    LqrControllerCore controller;
    ASSERT_TRUE(controller.configure(cfg));

    // Curved reverse path with large lateral offset so w_fb would normally be non-zero.
    const auto rev_arc = make_arc_path(Pose2D{0.0, 0.0, 0.0}, 0.50, 1.0, 0.05, true, true);
    ASSERT_TRUE(controller.set_path(rev_arc));

    // Seed last_cmd_ with a curved reverse command: v = -0.13 m/s, w = 0.39 rad/s (kappa = -3.0 / m).
    const Pose2D offset_pose{0.0, 0.15, 0.10};
    const LqrObstacleRegulation hold{.has_speed_cap = true, .max_speed = 0.0, .hold_stop = true};

    // Tick 1: seeded at v = -0.13, w = 0.39 -> slews v by +0.04 to -0.09 m/s (|v_cmd| > 0.05).
    // Curvature w / v = 0.39 / -0.13 = -3.0 must be preserved: w_cmd = 0.39 * (-0.09 / -0.13) = 0.27.
    LqrStepResult res = controller.compute_command(offset_pose, Velocity2D{-0.13, 0.39}, hold);
    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.command.linear_x, -0.09, 1e-6);
    EXPECT_NEAR(res.command.angular_z, 0.27, 1e-6);

    // Tick 2: prev_cmd = (-0.09, 0.27) -> slews v by +0.04 to -0.05 m/s (|v_cmd| <= 0.05).
    // Now w_target must drop to 0.0 to prevent in-place rear-overhang spin.
    res = controller.compute_command(offset_pose, Velocity2D{-0.09, 0.27}, hold);
    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.command.linear_x, -0.05, 1e-6);
    EXPECT_NEAR(res.command.angular_z, 0.0, 1e-6);

    // Forward curve deceleration also preserves curvature while |v_cmd| > 0.05 and zeroes w once stopped.
    LqrControllerCore fwd_controller;
    ASSERT_TRUE(fwd_controller.configure(cfg));
    const auto fwd_arc = make_arc_path(Pose2D{0.0, 0.0, 0.0}, 0.50, 1.0, 0.05, false, true);
    ASSERT_TRUE(fwd_controller.set_path(fwd_arc));

    res = fwd_controller.compute_command(offset_pose, Velocity2D{0.14, 0.28}, hold);
    ASSERT_TRUE(res.valid);
    EXPECT_NEAR(res.command.linear_x, 0.10, 1e-6);
    EXPECT_NEAR(res.command.angular_z, 0.20, 1e-6);

    for (int i = 0; i < 4; ++i) {
        res = fwd_controller.compute_command(offset_pose, Velocity2D{0.02, 0.05}, hold);
        ASSERT_TRUE(res.valid);
    }
    EXPECT_NEAR(res.command.linear_x, 0.0, 1e-6);
    EXPECT_NEAR(res.command.angular_z, 0.0, 1e-6);
}

TEST(LqrControllerCoreTest, SpatialGainSchedulingReducesLowSpeedFeedbackEffort)
{
    auto run_tracking = [](double vx_max, double gain_schedule_ref_speed) {
        LqrConfig cfg{};
        cfg.control_dt = 0.05;
        cfg.vx_max = vx_max;
        cfg.vx_min = -0.30;
        cfg.wz_max = 1.50;
        cfg.ax_max = 1.00;
        cfg.ax_min = -1.00;
        cfg.q_lateral = 14.0;
        cfg.q_heading = 5.0;
        cfg.r_angular = 1.0;
        cfg.gain_schedule_ref_speed = gain_schedule_ref_speed;
        cfg.v_min_lqr = 0.12;
        cfg.enable_angular_slew_limit = false;
        cfg.xy_goal_tolerance = 0.10;

        LqrControllerCore controller;
        EXPECT_TRUE(controller.configure(cfg));
        const auto path = make_straight_path(Pose2D{0.0, 0.0, 0.0}, 4.0, 0.05, false);
        EXPECT_TRUE(controller.set_path(path));

        Pose2D pose{0.0, 0.10, 0.0};
        Velocity2D vel{vx_max, 0.0};
        double peak_abs_w_fb = 0.0;
        LqrStepResult last{};
        for (int step = 0; step < 300; ++step) {
            last = controller.compute_command(pose, vel);
            EXPECT_TRUE(last.valid);
            peak_abs_w_fb = std::max(peak_abs_w_fb, std::abs(last.debug.w_fb));
            vel = Velocity2D{last.command.linear_x, last.command.angular_z};
            pose = step_unicycle(pose, vel.linear_x, vel.angular_z, cfg.control_dt);
            if (pose.x >= 3.5) {
                break;
            }
        }
        return std::pair<double, LqrDebugState>{peak_abs_w_fb, last.debug};
    };

    const auto [peak_wfb_const_low, end_const_low] = run_tracking(0.15, 0.0);
    const auto [peak_wfb_spatial_low, end_spatial_low] = run_tracking(0.15, 0.50);
    const auto [peak_wfb_spatial_cruise, end_spatial_cruise] = run_tracking(0.50, 0.50);

    EXPECT_LT(peak_wfb_spatial_low, 0.5 * peak_wfb_const_low);
    EXPECT_LT(std::abs(end_spatial_low.e_y), 0.01);
    EXPECT_LT(std::abs(end_spatial_low.e_theta), 0.02);
    EXPECT_LT(std::abs(end_spatial_cruise.e_y), 0.01);
    EXPECT_LT(std::abs(end_spatial_cruise.e_theta), 0.02);
    (void)end_const_low;
    (void)peak_wfb_spatial_cruise;
}

}  // namespace
}  // namespace vehkernel_lqr_controller

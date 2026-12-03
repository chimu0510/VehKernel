// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests for the polygon-aware EscapeObstacle maneuver planner (ADR-0029).
#include "vehkernel_nav_behaviors/escape_planner.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

namespace vehkernel_nav_behaviors {
namespace {

struct Point2D {
    double x;
    double y;
};

// Wheeltec four_wheel_diff_bs asymmetric polygon (base_link on front driven axle).
constexpr std::array<Point2D, 4> kWheeltecFootprint{{
    {0.15, 0.315},
    {0.15, -0.315},
    {-0.46, -0.315},
    {-0.46, 0.315},
}};

// Check if a world-frame point lies inside or on the robot's oriented rectangular footprint.
bool point_in_footprint(const Pose2D& pose, const Point2D& obstacle) noexcept
{
    const double dx = obstacle.x - pose.x;
    const double dy = obstacle.y - pose.y;
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    // Transform obstacle into robot body frame.
    const double bx = c * dx + s * dy;
    const double by = -s * dx + c * dy;

    constexpr double kMinX = -0.46;
    constexpr double kMaxX = 0.15;
    constexpr double kMinY = -0.315;
    constexpr double kMaxY = 0.315;
    return bx >= kMinX && bx <= kMaxX && by >= kMinY && by <= kMaxY;
}

std::function<bool(const Pose2D&)> make_obstacle_oracle(std::vector<Point2D> obstacles)
{
    return [obs = std::move(obstacles)](const Pose2D& pose) {
        for (const auto& pt : obs) {
            if (point_in_footprint(pose, pt)) {
                return false;
            }
        }
        return true;
    };
}

TEST(EscapePlannerTest, FrontLeftCornerGrazeTurnsRightToClear)
{
    // Wall corner grazing the front-left of the yellow footprint while the right side is open.
    const auto oracle = make_obstacle_oracle({{0.12, 0.305}, {0.10, 0.33}, {0.08, 0.36}});
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_FALSE(oracle(start));

    const auto plan = plan_escape(start, oracle);
    ASSERT_TRUE(plan.has_value());
    if (!plan.has_value()) {
        return;
    }
    EXPECT_EQ(plan->kind, EscapeKind::TurnRight);
    EXPECT_TRUE(plan->started_in_collision);
    EXPECT_DOUBLE_EQ(plan->linear_vel, 0.0);
    EXPECT_LT(plan->angular_vel, 0.0);
    EXPECT_LT(plan->target_yaw, 0.0);
    EXPECT_TRUE(oracle(plan->target_pose));
}

TEST(EscapePlannerTest, FrontRightCornerGrazeTurnsLeftToClear)
{
    // Symmetric mirror: wall corner grazing the front-right of the footprint.
    const auto oracle = make_obstacle_oracle({{0.12, -0.305}, {0.10, -0.33}, {0.08, -0.36}});
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_FALSE(oracle(start));

    const auto plan = plan_escape(start, oracle);
    ASSERT_TRUE(plan.has_value());
    if (!plan.has_value()) {
        return;
    }
    EXPECT_EQ(plan->kind, EscapeKind::TurnLeft);
    EXPECT_TRUE(plan->started_in_collision);
    EXPECT_DOUBLE_EQ(plan->linear_vel, 0.0);
    EXPECT_GT(plan->angular_vel, 0.0);
    EXPECT_GT(plan->target_yaw, 0.0);
    EXPECT_TRUE(oracle(plan->target_pose));
}

TEST(EscapePlannerTest, RearLeftTailPinchRespectsOppositeWall)
{
    // Rear-left corner grazes a left wall while a wall on the right constrains how far the tail may swing.
    // Turning left swings the rear tail right (toward -y, clearing the left wall), whereas turning right
    // swings the rear tail deeper into the left wall.
    const auto oracle = make_obstacle_oracle({
        {-0.44, 0.305},
        {-0.44, 0.34},
        {0.10, -0.38},  // Close right-front obstacle limiting how far left the nose can swing
    });
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_FALSE(oracle(start));

    const auto plan = plan_escape(start, oracle);
    ASSERT_TRUE(plan.has_value());
    if (!plan.has_value()) {
        return;
    }
    EXPECT_EQ(plan->kind, EscapeKind::TurnLeft);
    EXPECT_GT(plan->target_yaw, 0.0);
    EXPECT_TRUE(oracle(plan->target_pose));
}

TEST(EscapePlannerTest, FrontBumperGrazeFallsBackToBackwardEscape)
{
    // A continuous wall directly across the front bumper prevents both pure spins from clearing quickly,
    // so the planner falls back to backing away.
    std::vector<Point2D> wall;
    for (int i = 0; i <= 25; ++i) {
        const double y = -0.50 + 0.04 * static_cast<double>(i);
        wall.push_back({0.13, y});
        wall.push_back({0.18, y});
    }
    const auto oracle = make_obstacle_oracle(std::move(wall));
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_FALSE(oracle(start));

    const auto plan = plan_escape(start, oracle);
    ASSERT_TRUE(plan.has_value());
    if (!plan.has_value()) {
        return;
    }
    EXPECT_LT(plan->linear_vel, 0.0);
    EXPECT_GT(plan->target_dist, 0.0);
    EXPECT_TRUE(oracle(plan->target_pose));
}

TEST(EscapePlannerTest, BarelyFreeWithLeftObstacleTurnsRightIntoOpenSpace)
{
    // Robot is 1 cm clear of a front-left wall corner (start pose is free), so turning left immediately
    // clips the wall while turning right has full clearance.
    const auto oracle = make_obstacle_oracle({{0.10, 0.325}, {0.06, 0.325}, {0.10, 0.35}});
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_TRUE(oracle(start));

    const auto plan = plan_escape(start, oracle);
    ASSERT_TRUE(plan.has_value());
    if (!plan.has_value()) {
        return;
    }
    EXPECT_EQ(plan->kind, EscapeKind::TurnRight);
    EXPECT_FALSE(plan->started_in_collision);
    EXPECT_LT(plan->target_yaw, 0.0);
    EXPECT_TRUE(oracle(plan->target_pose));
}

TEST(EscapePlannerTest, WideOpenSpaceReturnsNoEscapeNeeded)
{
    const auto oracle = [](const Pose2D&) { return true; };
    const auto plan = plan_escape(Pose2D{0.0, 0.0, 0.0}, oracle);
    EXPECT_FALSE(plan.has_value());
}

TEST(EscapePlannerTest, CompletelyBoxedInReturnsNullopt)
{
    const auto oracle = [](const Pose2D&) { return false; };
    const auto plan = plan_escape(Pose2D{0.0, 0.0, 0.0}, oracle);
    EXPECT_FALSE(plan.has_value());
}

TEST(EscapePlannerTest, RepositionBacksOutWhenCorridorBehindIsOpen)
{
    // Obstacle sits 0.20 m ahead of the front bumper while behind is wide open.
    std::vector<Point2D> wall;
    for (int i = 0; i <= 25; ++i) {
        const double y = -0.50 + 0.04 * static_cast<double>(i);
        wall.push_back({0.35, y});
    }
    const auto oracle = make_obstacle_oracle(std::move(wall));
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_TRUE(oracle(start));

    const auto repo = plan_reposition(start, oracle);
    ASSERT_TRUE(repo.has_value());
    if (!repo.has_value()) {
        return;
    }
    EXPECT_EQ(repo->kind, EscapeKind::Backward);
    EXPECT_LT(repo->linear_vel, 0.0);
    EXPECT_GE(repo->target_dist, 0.25);
    EXPECT_TRUE(oracle(repo->target_pose));
}

TEST(EscapePlannerTest, RepositionDrivesForwardWhenWallIsBehind)
{
    // Obstacle sits 0.15 m behind the rear bumper while ahead is wide open.
    std::vector<Point2D> wall;
    for (int i = 0; i <= 25; ++i) {
        const double y = -0.50 + 0.04 * static_cast<double>(i);
        wall.push_back({-0.61, y});
    }
    const auto oracle = make_obstacle_oracle(std::move(wall));
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_TRUE(oracle(start));

    const auto repo = plan_reposition(start, oracle);
    ASSERT_TRUE(repo.has_value());
    if (!repo.has_value()) {
        return;
    }
    EXPECT_EQ(repo->kind, EscapeKind::Forward);
    EXPECT_GT(repo->linear_vel, 0.0);
    EXPECT_GE(repo->target_dist, 0.25);
    EXPECT_TRUE(oracle(repo->target_pose));
}

TEST(EscapePlannerTest, TwoStageEscapeRotatesRightThenBacksClearOfCorner)
{
    // Corner grazing front-left plus a wall further ahead; open corridor behind.
    std::vector<Point2D> obstacles{{0.12, 0.305}, {0.10, 0.33}, {0.08, 0.36}};
    for (int i = 0; i <= 16; ++i) {
        const double y = -0.40 + 0.05 * static_cast<double>(i);
        obstacles.push_back({0.32, y});
    }
    const auto oracle = make_obstacle_oracle(std::move(obstacles));
    const Pose2D start{0.0, 0.0, 0.0};
    ASSERT_FALSE(oracle(start));

    // Stage 1: rotate right to unpin front-left corner.
    const auto stage1 = plan_escape(start, oracle);
    ASSERT_TRUE(stage1.has_value());
    if (!stage1.has_value()) {
        return;
    }
    EXPECT_EQ(stage1->kind, EscapeKind::TurnRight);
    ASSERT_TRUE(oracle(stage1->target_pose));

    // Stage 2: immediately back out from the rotated pose so (x, y) leaves the corner.
    const auto stage2 = plan_reposition(stage1->target_pose, oracle);
    ASSERT_TRUE(stage2.has_value());
    if (!stage2.has_value()) {
        return;
    }
    EXPECT_EQ(stage2->kind, EscapeKind::Backward);
    EXPECT_LT(stage2->linear_vel, 0.0);
    EXPECT_GE(stage2->target_dist, 0.25);
    EXPECT_TRUE(oracle(stage2->target_pose));
}

TEST(EscapePlannerTest, FootprintCornersRemainConsistent)
{
    // Sanity-check step_pose pure rotation and straight motion.
    const Pose2D straight = step_pose(Pose2D{1.0, 2.0, 0.0}, 0.5, 0.0, 0.2);
    EXPECT_NEAR(straight.x, 1.1, 1e-9);
    EXPECT_NEAR(straight.y, 2.0, 1e-9);
    EXPECT_NEAR(straight.theta, 0.0, 1e-9);

    const Pose2D spin = step_pose(Pose2D{1.0, 2.0, 0.25}, 0.0, -0.5, 0.2);
    EXPECT_NEAR(spin.x, 1.0, 1e-9);
    EXPECT_NEAR(spin.y, 2.0, 1e-9);
    EXPECT_NEAR(spin.theta, 0.15, 1e-9);

    EXPECT_EQ(kWheeltecFootprint.size(), 4U);
}

}  // namespace
}  // namespace vehkernel_nav_behaviors

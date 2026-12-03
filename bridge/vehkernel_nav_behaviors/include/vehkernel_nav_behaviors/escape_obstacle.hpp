// SPDX-License-Identifier: GPL-3.0-or-later
// Nav2 TimedBehavior plugin that escapes grazing wall collisions (ADR-0029).
#pragma once

#include <cstdint>
#include <memory>

#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "vehkernel_nav_behaviors/escape_planner.hpp"

namespace vehkernel_nav_behaviors {

class EscapeObstacle : public nav2_behaviors::TimedBehavior<nav2_msgs::action::Spin> {
public:
    EscapeObstacle();
    ~EscapeObstacle() override = default;

    nav2_behaviors::ResultStatus onRun(const std::shared_ptr<const nav2_msgs::action::Spin::Goal> command) override;
    nav2_behaviors::ResultStatus onCycleUpdate() override;
    void onConfigure() override;
    nav2_core::CostmapInfoType getResourceInfo() override { return nav2_core::CostmapInfoType::LOCAL; }

private:
    enum class Stage : std::uint8_t {
        Unpin,
        Reposition,
    };

    bool check_remaining_safety(const Pose2D& current_pose, double remaining_time, bool current_free);
    bool try_start_reposition(const Pose2D& current_pose);

    nav2_msgs::action::Spin::Feedback::SharedPtr feedback_;

    // Shared behavior_server limits.
    double min_rotational_vel_{0.4};
    double max_rotational_vel_{1.0};
    double rotational_acc_lim_{3.2};
    double simulate_ahead_time_{1.0};

    // Escape-specific configuration.
    EscapeConfig config_{};

    // Active execution state.
    Stage stage_{Stage::Unpin};
    EscapePlan plan_{};
    Pose2D start_pose_{};
    double prev_yaw_{0.0};
    double relative_yaw_{0.0};
    double traveled_dist_{0.0};
    bool exited_collision_{false};
    rclcpp::Duration command_time_allowance_{0, 0};
    rclcpp::Time end_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace vehkernel_nav_behaviors

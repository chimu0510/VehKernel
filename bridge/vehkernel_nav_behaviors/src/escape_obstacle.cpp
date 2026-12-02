// SPDX-License-Identifier: GPL-3.0-or-later
// Nav2 TimedBehavior plugin that escapes grazing wall collisions (ADR-0029).
#include "vehkernel_nav_behaviors/escape_obstacle.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace vehkernel_nav_behaviors {

namespace {

geometry_msgs::msg::Pose2D to_ros_pose2d(const Pose2D& pose) noexcept
{
    geometry_msgs::msg::Pose2D out;
    out.x = pose.x;
    out.y = pose.y;
    out.theta = pose.theta;
    return out;
}

double wrap_angle_delta(double delta) noexcept
{
    if (std::abs(delta) > std::numbers::pi) {
        return std::copysign(2.0 * std::numbers::pi - std::abs(delta), -delta);
    }
    return delta;
}

}  // namespace

EscapeObstacle::EscapeObstacle()
    : feedback_(std::make_shared<nav2_msgs::action::Spin::Feedback>())
{
}

void EscapeObstacle::onConfigure()
{
    auto node = node_.lock();
    if (!node) {
        throw std::runtime_error{"Failed to lock node"};
    }

    nav2_util::declare_parameter_if_not_declared(node, "simulate_ahead_time", rclcpp::ParameterValue(1.0));
    node->get_parameter("simulate_ahead_time", simulate_ahead_time_);

    nav2_util::declare_parameter_if_not_declared(node, "max_rotational_vel", rclcpp::ParameterValue(1.0));
    node->get_parameter("max_rotational_vel", max_rotational_vel_);

    nav2_util::declare_parameter_if_not_declared(node, "min_rotational_vel", rclcpp::ParameterValue(0.4));
    node->get_parameter("min_rotational_vel", min_rotational_vel_);

    nav2_util::declare_parameter_if_not_declared(node, "rotational_acc_lim", rclcpp::ParameterValue(3.2));
    node->get_parameter("rotational_acc_lim", rotational_acc_lim_);

    const std::string prefix = behavior_name_ + ".";
    auto load_double = [&](std::string_view suffix, double& field) {
        std::string key = prefix;
        key.append(suffix);
        nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(field));
        node->get_parameter(key, field);
    };

    load_double("max_turn_rad", config_.max_turn_rad);
    load_double("extra_clearance_rad", config_.extra_clearance_rad);
    load_double("min_turn_rad", config_.min_turn_rad);
    load_double("max_grace_turn_rad", config_.max_grace_turn_rad);
    load_double("max_arc_dist", config_.max_arc_dist);
    load_double("extra_clearance_dist", config_.extra_clearance_dist);
    load_double("max_grace_dist", config_.max_grace_dist);
    load_double("turn_angular_speed", config_.turn_angular_speed);
    load_double("arc_linear_speed", config_.arc_linear_speed);
    load_double("arc_angular_speed", config_.arc_angular_speed);
    load_double("step_dt", config_.step_dt);
    load_double("min_open_asymmetry_rad", config_.min_open_asymmetry_rad);
    load_double("reposition_dist", config_.reposition_dist);
    load_double("reposition_probe_dist", config_.reposition_probe_dist);
    load_double("reposition_stop_margin", config_.reposition_stop_margin);
    load_double("min_reposition_dist", config_.min_reposition_dist);
    load_double("reposition_linear_speed", config_.reposition_linear_speed);

    config_.turn_angular_speed = std::clamp(std::abs(config_.turn_angular_speed), min_rotational_vel_, max_rotational_vel_);
    config_.arc_angular_speed = std::clamp(std::abs(config_.arc_angular_speed), min_rotational_vel_, max_rotational_vel_);
}

nav2_behaviors::ResultStatus EscapeObstacle::onRun(
    const std::shared_ptr<const nav2_msgs::action::Spin::Goal> command)
{
    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav2_util::getCurrentPose(
            current_pose, *tf_, local_frame_, robot_base_frame_, transform_tolerance_)) {
        RCLCPP_ERROR(logger_, "Current robot pose is not available.");
        return nav2_behaviors::ResultStatus{
            nav2_behaviors::Status::FAILED, nav2_msgs::action::Spin::Result::TF_ERROR};
    }

    start_pose_.x = current_pose.pose.position.x;
    start_pose_.y = current_pose.pose.position.y;
    start_pose_.theta = tf2::getYaw(current_pose.pose.orientation);
    prev_yaw_ = start_pose_.theta;
    relative_yaw_ = 0.0;
    traveled_dist_ = 0.0;
    stage_ = Stage::Unpin;

    EscapeConfig run_cfg = config_;
    if (std::abs(command->target_yaw) > 1e-3) {
        run_cfg.max_turn_rad = std::abs(command->target_yaw);
    }

    bool fetch_data = true;
    auto oracle = [&](const Pose2D& pose) {
        const bool free = local_collision_checker_->isCollisionFree(to_ros_pose2d(pose), fetch_data);
        fetch_data = false;
        return free;
    };

    const auto planned = plan_escape(start_pose_, oracle, run_cfg);
    if (!planned.has_value()) {
        RCLCPP_WARN(logger_, "EscapeObstacle: no safe escape maneuver found");
        return nav2_behaviors::ResultStatus{
            nav2_behaviors::Status::FAILED, nav2_msgs::action::Spin::Result::COLLISION_AHEAD};
    }

    plan_ = *planned;
    exited_collision_ = !plan_.started_in_collision;
    command_time_allowance_ = command->time_allowance;
    end_time_ = clock_->now() + command_time_allowance_;

    RCLCPP_INFO(
        logger_,
        "EscapeObstacle: stage 1 selected %.*s (v=%.2f m/s, w=%.2f rad/s, target_dist=%.2f m, target_yaw=%.2f rad, grazing=%s)",
        static_cast<int>(escape_kind_name(plan_.kind).size()),
        escape_kind_name(plan_.kind).data(),
        plan_.linear_vel,
        plan_.angular_vel,
        plan_.target_dist,
        plan_.target_yaw,
        plan_.started_in_collision ? "true" : "false");

    return nav2_behaviors::ResultStatus{
        nav2_behaviors::Status::SUCCEEDED, nav2_msgs::action::Spin::Result::NONE};
}

bool EscapeObstacle::try_start_reposition(const Pose2D& current_pose)
{
    if (stage_ != Stage::Unpin || plan_.target_dist >= config_.min_reposition_dist) {
        return false;
    }

    auto cached_oracle = [&](const Pose2D& pose) {
        return local_collision_checker_->isCollisionFree(to_ros_pose2d(pose), false);
    };

    const auto reposition = plan_reposition(current_pose, cached_oracle, config_);
    if (!reposition.has_value()) {
        return false;
    }

    stage_ = Stage::Reposition;
    plan_ = *reposition;
    start_pose_ = current_pose;
    prev_yaw_ = current_pose.theta;
    relative_yaw_ = 0.0;
    traveled_dist_ = 0.0;
    exited_collision_ = true;

    RCLCPP_INFO(
        logger_,
        "EscapeObstacle: stage 2 reposition selected %.*s (v=%.2f m/s, w=%.2f rad/s, target_dist=%.2f m, target_yaw=%.2f rad)",
        static_cast<int>(escape_kind_name(plan_.kind).size()),
        escape_kind_name(plan_.kind).data(),
        plan_.linear_vel,
        plan_.angular_vel,
        plan_.target_dist,
        plan_.target_yaw);
    return true;
}

bool EscapeObstacle::check_remaining_safety(
    const Pose2D& current_pose,
    double remaining_time,
    bool current_free)
{
    if (!exited_collision_) {
        // Still clearing the initial grazing overlap: abort if we exceed the grace allowance
        // or if the planned escape target itself becomes obstructed.
        constexpr double kGraceTolerance = 0.03;
        if (plan_.grace_yaw > 0.0 && std::abs(relative_yaw_) > plan_.grace_yaw + kGraceTolerance) {
            return false;
        }
        if (plan_.grace_dist > 0.0 && traveled_dist_ > plan_.grace_dist + kGraceTolerance) {
            return false;
        }
        return local_collision_checker_->isCollisionFree(to_ros_pose2d(plan_.target_pose), false);
    }

    if (!current_free) {
        return false;
    }

    // Already clear of the initial graze: check strictly within remaining_time so we never
    // overshoot past the planned target pose into an obstacle beyond it.
    const double check_horizon = std::min(remaining_time, simulate_ahead_time_);
    if (check_horizon <= 1e-4) {
        return true;
    }

    const double dt = (cycle_frequency_ > 0.0) ? (1.0 / cycle_frequency_) : 0.1;
    double elapsed = 0.0;
    Pose2D sim_pose = current_pose;
    while (elapsed < check_horizon - 1e-6) {
        const double step = std::min(dt, check_horizon - elapsed);
        sim_pose = step_pose(sim_pose, plan_.linear_vel, plan_.angular_vel, step);
        if (!local_collision_checker_->isCollisionFree(to_ros_pose2d(sim_pose), false)) {
            return false;
        }
        elapsed += step;
    }
    return true;
}

nav2_behaviors::ResultStatus EscapeObstacle::onCycleUpdate()
{
    const rclcpp::Duration time_remaining = end_time_ - clock_->now();
    if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0) {
        stopRobot();
        RCLCPP_WARN(logger_, "EscapeObstacle: timed out before completing escape");
        return nav2_behaviors::ResultStatus{
            nav2_behaviors::Status::FAILED, nav2_msgs::action::Spin::Result::TIMEOUT};
    }

    geometry_msgs::msg::PoseStamped current_pose_msg;
    if (!nav2_util::getCurrentPose(
            current_pose_msg, *tf_, local_frame_, robot_base_frame_, transform_tolerance_)) {
        stopRobot();
        RCLCPP_ERROR(logger_, "Current robot pose is not available.");
        return nav2_behaviors::ResultStatus{
            nav2_behaviors::Status::FAILED, nav2_msgs::action::Spin::Result::TF_ERROR};
    }

    Pose2D current_pose{};
    current_pose.x = current_pose_msg.pose.position.x;
    current_pose.y = current_pose_msg.pose.position.y;
    current_pose.theta = tf2::getYaw(current_pose_msg.pose.orientation);

    const double delta_yaw = wrap_angle_delta(current_pose.theta - prev_yaw_);
    relative_yaw_ += delta_yaw;
    prev_yaw_ = current_pose.theta;
    traveled_dist_ = std::hypot(current_pose.x - start_pose_.x, current_pose.y - start_pose_.y);

    feedback_->angular_distance_traveled = static_cast<float>(relative_yaw_);
    action_server_->publish_feedback(feedback_);

    const bool current_free = local_collision_checker_->isCollisionFree(to_ros_pose2d(current_pose), true);
    if (current_free) {
        exited_collision_ = true;
    }

    const double remaining_yaw = std::max(0.0, std::abs(plan_.target_yaw) - std::abs(relative_yaw_));
    const double remaining_dist = std::max(0.0, plan_.target_dist - traveled_dist_);

    const bool yaw_done = (std::abs(plan_.target_yaw) < 1e-4) || (remaining_yaw < 1e-3);
    const bool dist_done = (plan_.target_dist < 1e-4) || (remaining_dist < 1e-3);
    if (yaw_done && dist_done) {
        stopRobot();
        if (!current_free) {
            RCLCPP_WARN(logger_, "EscapeObstacle: reached target motion but footprint is still in collision");
            return nav2_behaviors::ResultStatus{
                nav2_behaviors::Status::FAILED, nav2_msgs::action::Spin::Result::COLLISION_AHEAD};
        }
        if (try_start_reposition(current_pose)) {
            return nav2_behaviors::ResultStatus{
                nav2_behaviors::Status::RUNNING, nav2_msgs::action::Spin::Result::NONE};
        }
        RCLCPP_INFO(logger_, "EscapeObstacle: cleared obstacle cleanly");
        return nav2_behaviors::ResultStatus{
            nav2_behaviors::Status::SUCCEEDED, nav2_msgs::action::Spin::Result::NONE};
    }

    double remaining_time = 0.0;
    if (std::abs(plan_.angular_vel) > 1e-4) {
        remaining_time = std::max(remaining_time, remaining_yaw / std::abs(plan_.angular_vel));
    }
    if (std::abs(plan_.linear_vel) > 1e-4) {
        remaining_time = std::max(remaining_time, remaining_dist / std::abs(plan_.linear_vel));
    }

    if (!check_remaining_safety(current_pose, remaining_time, current_free)) {
        stopRobot();
        if (exited_collision_ && current_free) {
            if (stage_ == Stage::Unpin && std::abs(relative_yaw_) >= config_.min_turn_rad * 0.5) {
                if (try_start_reposition(current_pose)) {
                    return nav2_behaviors::ResultStatus{
                        nav2_behaviors::Status::RUNNING, nav2_msgs::action::Spin::Result::NONE};
                }
                RCLCPP_INFO(logger_, "EscapeObstacle: stopped stage 1 early in collision-free pose");
                return nav2_behaviors::ResultStatus{
                    nav2_behaviors::Status::SUCCEEDED, nav2_msgs::action::Spin::Result::NONE};
            }
            if (stage_ == Stage::Reposition && traveled_dist_ >= config_.min_reposition_dist) {
                RCLCPP_INFO(
                    logger_,
                    "EscapeObstacle: stopped stage 2 early in collision-free pose (dist=%.2f m)",
                    traveled_dist_);
                return nav2_behaviors::ResultStatus{
                    nav2_behaviors::Status::SUCCEEDED, nav2_msgs::action::Spin::Result::NONE};
            }
            if (plan_.started_in_collision) {
                RCLCPP_INFO(logger_, "EscapeObstacle: stopped early in collision-free pose before opposite obstacle");
                return nav2_behaviors::ResultStatus{
                    nav2_behaviors::Status::SUCCEEDED, nav2_msgs::action::Spin::Result::NONE};
            }
        }
        RCLCPP_WARN(logger_, "EscapeObstacle: collision ahead - aborting");
        return nav2_behaviors::ResultStatus{
            nav2_behaviors::Status::FAILED, nav2_msgs::action::Spin::Result::COLLISION_AHEAD};
    }

    auto cmd_vel = std::make_unique<geometry_msgs::msg::TwistStamped>();
    cmd_vel->header.frame_id = robot_base_frame_;
    cmd_vel->header.stamp = clock_->now();

    if (std::abs(plan_.linear_vel) < 1e-4) {
        // Pure rotation: smooth deceleration toward target yaw.
        double w_mag = std::sqrt(2.0 * rotational_acc_lim_ * remaining_yaw);
        w_mag = std::clamp(w_mag, min_rotational_vel_, std::min(max_rotational_vel_, std::abs(plan_.angular_vel)));
        cmd_vel->twist.angular.z = std::copysign(w_mag, plan_.angular_vel);
    } else {
        cmd_vel->twist.linear.x = plan_.linear_vel;
        cmd_vel->twist.angular.z = plan_.angular_vel;
    }

    vel_pub_->publish(std::move(cmd_vel));
    return nav2_behaviors::ResultStatus{
        nav2_behaviors::Status::RUNNING, nav2_msgs::action::Spin::Result::NONE};
}

}  // namespace vehkernel_nav_behaviors

PLUGINLIB_EXPORT_CLASS(vehkernel_nav_behaviors::EscapeObstacle, nav2_core::Behavior)

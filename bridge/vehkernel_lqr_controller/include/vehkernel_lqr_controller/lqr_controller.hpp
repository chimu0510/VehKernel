// SPDX-License-Identifier: GPL-3.0-or-later
// Nav2 controller plugin adapter for the gain-scheduled discrete-time LQR core (Spec 0020, ADR-0029).
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/buffer.h"
#include "vehkernel_lqr_controller/lqr_core.hpp"

namespace vehkernel_lqr_controller {

class LqrController : public nav2_core::Controller {
public:
    LqrController() = default;
    ~LqrController() override = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
        std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    void cleanup() override;
    void activate() override;
    void deactivate() override;

    void setPlan(const nav_msgs::msg::Path& path) override;

    geometry_msgs::msg::TwistStamped computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped& pose,
        const geometry_msgs::msg::Twist& velocity,
        nav2_core::GoalChecker* goal_checker) override;

    void setSpeedLimit(const double& speed_limit, const bool& percentage) override;

    void reset() override;

private:
    [[nodiscard]] LqrConfig apply_speed_limit(const LqrConfig& base) const noexcept;

    [[nodiscard]] bool is_command_collision_free(
        const geometry_msgs::msg::PoseStamped& pose,
        double linear_x,
        double angular_z,
        double tf_tolerance,
        double horizon_s,
        double step_dt) const;

    rcl_interfaces::msg::SetParametersResult dynamic_parameters_callback(
        const std::vector<rclcpp::Parameter>& parameters);

    rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
    std::string plugin_name_;
    rclcpp::Logger logger_{rclcpp::get_logger("LqrController")};

    rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;

    std::mutex mutex_;
    LqrControllerCore core_{};
    LqrConfig base_config_{};
    std::string plan_frame_;
    double transform_tolerance_{0.25};
    bool publish_debug_{true};
    bool use_collision_detection_{true};
    double collision_check_horizon_s_{0.50};
    double collision_check_dt_{0.05};

    bool speed_limit_active_{false};
    double speed_limit_value_{0.0};
    bool speed_limit_percentage_{false};

    rclcpp::Clock::SharedPtr clock_;
    rclcpp::Time last_compute_time_{0, 0, RCL_ROS_TIME};
    bool has_last_compute_time_{false};
};

}  // namespace vehkernel_lqr_controller

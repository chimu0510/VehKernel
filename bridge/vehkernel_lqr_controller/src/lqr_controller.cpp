// SPDX-License-Identifier: GPL-3.0-or-later
// Nav2 controller plugin adapter for the gain-scheduled discrete-time LQR core (Spec 0020, ADR-0029).
#include "vehkernel_lqr_controller/lqr_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace vehkernel_lqr_controller {

namespace {

constexpr double kDefaultControllerFrequency = 20.0;
constexpr double kDefaultXyGoalTolerance = 0.25;
constexpr const char* kDebugTopic = "/vehkernel/lqr_debug";

[[nodiscard]] Pose2D to_pose2d(const geometry_msgs::msg::Pose& pose) noexcept
{
    return Pose2D{
        .x = pose.position.x,
        .y = pose.position.y,
        .theta = tf2::getYaw(pose.orientation),
    };
}

[[nodiscard]] bool is_zero_stamp(const builtin_interfaces::msg::Time& stamp) noexcept
{
    return stamp.sec == 0 && stamp.nanosec == 0;
}

[[nodiscard]] double read_general_xy_goal_tolerance(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node)
{
    constexpr const char* kKey = "general_goal_checker.xy_goal_tolerance";
    if (node->has_parameter(kKey)) {
        double value = kDefaultXyGoalTolerance;
        if (node->get_parameter(kKey, value) && std::isfinite(value) && value >= 0.0) {
            return value;
        }
    }

    const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    if (const auto it = overrides.find(kKey); it != overrides.end()) {
        if (it->second.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            const double value = it->second.get<double>();
            if (std::isfinite(value) && value >= 0.0) {
                return value;
            }
        }
    }
    return kDefaultXyGoalTolerance;
}

[[nodiscard]] bool lookup_frame_transform(
    const std::shared_ptr<tf2_ros::Buffer>& tf,
    const std::string& target_frame,
    const std::string& source_frame,
    const builtin_interfaces::msg::Time& stamp,
    double tolerance_sec,
    geometry_msgs::msg::TransformStamped& out)
{
    if (!tf) {
        return false;
    }

    const auto timeout = tf2::durationFromSec(std::max(0.0, tolerance_sec));
    auto lookup_latest = [&]() {
        try {
            out = tf->lookupTransform(target_frame, source_frame, tf2::TimePointZero, timeout);
            return true;
        } catch (const tf2::TransformException&) {
            return false;
        }
    };

    if (!is_zero_stamp(stamp)) {
        try {
            out = tf->lookupTransform(target_frame, source_frame, stamp, timeout);
            return true;
        } catch (const tf2::ExtrapolationException&) {
            // Fall back to latest available transform if the global plan timestamp is slightly stale.
            return lookup_latest();
        } catch (const tf2::TransformException&) {
            return false;
        }
    }

    return lookup_latest();
}

}  // namespace

void LqrController::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    auto node = parent.lock();
    if (!node) {
        throw std::runtime_error{"Failed to lock parent lifecycle node"};
    }

    node_ = parent;
    plugin_name_ = std::move(name);
    tf_ = std::move(tf);
    costmap_ros_ = std::move(costmap_ros);
    logger_ = node->get_logger();

    LqrConfig config{};

    double controller_frequency = kDefaultControllerFrequency;
    nav2_util::declare_parameter_if_not_declared(
        node, "controller_frequency", rclcpp::ParameterValue(controller_frequency));
    node->get_parameter("controller_frequency", controller_frequency);
    if (!std::isfinite(controller_frequency) || controller_frequency <= 0.0) {
        throw std::runtime_error{"LqrController: controller_frequency must be positive and finite"};
    }
    config.control_dt = 1.0 / controller_frequency;

    config.xy_goal_tolerance = read_general_xy_goal_tolerance(node);

    const std::string prefix = plugin_name_ + ".";
    auto load_double = [&](std::string_view suffix, double& field) {
        std::string key = prefix;
        key.append(suffix);
        nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(field));
        node->get_parameter(key, field);
    };
    auto load_bool = [&](std::string_view suffix, bool& field) {
        std::string key = prefix;
        key.append(suffix);
        nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(field));
        node->get_parameter(key, field);
    };
    auto load_size = [&](std::string_view suffix, std::size_t& field, std::int64_t min_value) {
        std::string key = prefix;
        key.append(suffix);
        auto raw = static_cast<std::int64_t>(field);
        nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(raw));
        node->get_parameter(key, raw);
        if (raw < min_value) {
            throw std::runtime_error{"LqrController: parameter '" + key + "' is below minimum"};
        }
        field = static_cast<std::size_t>(raw);
    };

    load_double("vx_max", config.vx_max);
    load_double("vx_min", config.vx_min);
    load_double("wz_max", config.wz_max);
    load_double("ax_max", config.ax_max);
    load_double("ax_min", config.ax_min);
    load_double("az_max", config.az_max);
    load_double("q_lateral", config.q_lateral);
    load_double("q_heading", config.q_heading);
    load_double("r_angular", config.r_angular);
    load_double("v_min_lqr", config.v_min_lqr);
    load_double("min_approach_linear_velocity", config.min_approach_linear_velocity);
    load_double("max_lateral_accel", config.max_lateral_accel);
    load_double("min_turning_radius", config.min_turning_radius);
    load_double("cusp_tolerance", config.cusp_tolerance);
    load_double("slowdown_heading_error", config.slowdown_heading_error);
    load_double("slowdown_lateral_error", config.slowdown_lateral_error);
    load_double("goal_heading_kp", config.goal_heading_kp);
    load_double("xy_goal_tolerance", config.xy_goal_tolerance);
    load_size("gain_table_bins", config.gain_table_bins, 2);
    load_size("curvature_window", config.curvature_window, 1);
    load_bool("enable_curvature_feedforward", config.enable_curvature_feedforward);

    double tf_tolerance = transform_tolerance_;
    load_double("transform_tolerance", tf_tolerance);
    if (!std::isfinite(tf_tolerance) || tf_tolerance < 0.0) {
        throw std::runtime_error{"LqrController: transform_tolerance must be finite and non-negative"};
    }

    bool publish_debug = publish_debug_;
    load_bool("publish_debug", publish_debug);

    {
        std::scoped_lock lock(mutex_);
        if (!core_.configure(config)) {
            throw std::runtime_error{"LqrController: invalid LQR configuration or DARE failed to converge"};
        }
        base_config_ = config;
        transform_tolerance_ = tf_tolerance;
        publish_debug_ = publish_debug;
        speed_limit_active_ = false;
        speed_limit_value_ = 0.0;
        speed_limit_percentage_ = false;
    }

    debug_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
        kDebugTopic, rclcpp::QoS(10));

    dyn_params_handler_ = node->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
            return dynamic_parameters_callback(parameters);
        });

    RCLCPP_INFO(
        logger_,
        "Configured LqrController '%s' (dt=%.4f s, vx=[%.2f, %.2f] m/s, wz_max=%.2f rad/s, "
        "Q=diag(%.2f, %.2f), R=%.2f, bins=%zu, publish_debug=%s)",
        plugin_name_.c_str(),
        config.control_dt,
        config.vx_min,
        config.vx_max,
        config.wz_max,
        config.q_lateral,
        config.q_heading,
        config.r_angular,
        config.gain_table_bins,
        publish_debug ? "true" : "false");
}

void LqrController::cleanup()
{
    if (dyn_params_handler_) {
        if (auto node = node_.lock()) {
            node->remove_on_set_parameters_callback(dyn_params_handler_.get());
        }
        dyn_params_handler_.reset();
    }

    std::scoped_lock lock(mutex_);
    (void)core_.set_path({});
    core_.reset();
    speed_limit_active_ = false;
    speed_limit_value_ = 0.0;
    speed_limit_percentage_ = false;
    debug_pub_.reset();
}

void LqrController::activate()
{
    if (debug_pub_) {
        debug_pub_->on_activate();
    }
}

void LqrController::deactivate()
{
    if (debug_pub_) {
        debug_pub_->on_deactivate();
    }
}

void LqrController::reset()
{
    std::scoped_lock lock(mutex_);
    core_.reset();
}

void LqrController::setPlan(const nav_msgs::msg::Path& path)
{
    if (path.poses.empty()) {
        std::scoped_lock lock(mutex_);
        (void)core_.set_path({});
        throw nav2_core::InvalidPath{"LqrController received an empty path"};
    }

    const std::string tracking_frame = costmap_ros_ ? costmap_ros_->getGlobalFrameID() : std::string{};
    double tf_tolerance = 0.0;
    {
        std::scoped_lock lock(mutex_);
        tf_tolerance = transform_tolerance_;
    }

    std::vector<Pose2D> poses;
    poses.reserve(path.poses.size());

    std::string cached_source_frame;
    geometry_msgs::msg::TransformStamped cached_transform;
    bool has_cached_transform = false;

    for (const auto& pose_stamped : path.poses) {
        const std::string& source_frame =
            pose_stamped.header.frame_id.empty() ? path.header.frame_id : pose_stamped.header.frame_id;

        if (tracking_frame.empty() || source_frame.empty() || source_frame == tracking_frame) {
            poses.push_back(to_pose2d(pose_stamped.pose));
            continue;
        }

        if (!has_cached_transform || cached_source_frame != source_frame) {
            const auto& stamp =
                is_zero_stamp(pose_stamped.header.stamp) ? path.header.stamp : pose_stamped.header.stamp;
            if (!lookup_frame_transform(tf_, tracking_frame, source_frame, stamp, tf_tolerance, cached_transform)) {
                RCLCPP_ERROR(
                    logger_,
                    "LqrController: failed to transform path from '%s' to '%s'",
                    source_frame.c_str(),
                    tracking_frame.c_str());
                std::string message = "LqrController failed to transform path from '";
                message += source_frame;
                message += "' to '";
                message += tracking_frame;
                message += '\'';
                throw nav2_core::ControllerTFError{message};
            }
            cached_source_frame = source_frame;
            has_cached_transform = true;
        }

        geometry_msgs::msg::PoseStamped transformed;
        tf2::doTransform(pose_stamped, transformed, cached_transform);
        poses.push_back(to_pose2d(transformed.pose));
    }

    std::scoped_lock lock(mutex_);
    if (!core_.set_path(poses)) {
        throw nav2_core::InvalidPath{"LqrController could not segment path"};
    }
}

geometry_msgs::msg::TwistStamped LqrController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,
    nav2_core::GoalChecker* /*goal_checker*/)
{
    double tf_tolerance = 0.0;
    {
        std::scoped_lock lock(mutex_);
        if (!core_.has_path()) {
            throw nav2_core::InvalidPath{"LqrController has no active path"};
        }
        tf_tolerance = transform_tolerance_;
    }

    const std::string tracking_frame = costmap_ros_ ? costmap_ros_->getGlobalFrameID() : std::string{};
    geometry_msgs::msg::PoseStamped tracking_pose = pose;

    if (!tracking_frame.empty() && !pose.header.frame_id.empty() && pose.header.frame_id != tracking_frame) {
        if (!tf_ || !nav2_util::transformPoseInTargetFrame(pose, tracking_pose, *tf_, tracking_frame, tf_tolerance)) {
            RCLCPP_ERROR(
                logger_,
                "LqrController: failed to transform robot pose from '%s' to '%s'",
                pose.header.frame_id.c_str(),
                tracking_frame.c_str());
            throw nav2_core::NoValidControl{
                "LqrController failed to transform robot pose from '" + pose.header.frame_id + "' to '" +
                tracking_frame + "'"};
        }
    }

    const Pose2D current_pose = to_pose2d(tracking_pose.pose);
    const Velocity2D current_velocity{
        .linear_x = velocity.linear.x,
        .angular_z = velocity.angular.z,
    };

    LqrStepResult step{};
    bool should_publish_debug = false;
    {
        std::scoped_lock lock(mutex_);
        if (!core_.has_path()) {
            throw nav2_core::InvalidPath{"LqrController has no active path"};
        }
        step = core_.compute_command(current_pose, current_velocity);
        should_publish_debug = publish_debug_;
    }

    if (!step.valid) {
        throw nav2_core::NoValidControl{"LqrController core failed to compute a valid command"};
    }

    if (should_publish_debug && debug_pub_ && debug_pub_->is_activated()) {
        std_msgs::msg::Float64MultiArray msg;
        msg.data = {
            step.debug.e_y,
            step.debug.e_theta,
            step.debug.kappa_ref,
            step.debug.v_cmd,
            step.debug.w_ff,
            step.debug.w_fb,
            step.debug.w_cmd,
            static_cast<double>(step.debug.segment_index),
            step.debug.segment_reverse ? 1.0 : 0.0,
        };
        debug_pub_->publish(msg);
    }

    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header = pose.header;
    const std::string base_frame = costmap_ros_ ? costmap_ros_->getBaseFrameID() : std::string{};
    cmd_vel.header.frame_id = base_frame.empty() ? std::string{"base_link"} : base_frame;
    cmd_vel.twist.linear.x = step.command.linear_x;
    cmd_vel.twist.angular.z = step.command.angular_z;
    return cmd_vel;
}

void LqrController::setSpeedLimit(const double& speed_limit, const bool& percentage)
{
    std::scoped_lock lock(mutex_);
    if (!std::isfinite(speed_limit) || speed_limit < 0.0) {
        RCLCPP_WARN(logger_, "LqrController: ignoring invalid speed limit %.4f", speed_limit);
        return;
    }

    if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
        speed_limit_active_ = false;
        speed_limit_value_ = 0.0;
        speed_limit_percentage_ = false;
        if (!core_.configure(base_config_)) {
            RCLCPP_ERROR(logger_, "LqrController: failed to restore base limits after clearing speed limit");
        }
        return;
    }

    const bool prev_active = speed_limit_active_;
    const double prev_value = speed_limit_value_;
    const bool prev_percentage = speed_limit_percentage_;

    speed_limit_active_ = true;
    speed_limit_value_ = speed_limit;
    speed_limit_percentage_ = percentage;

    const LqrConfig limited_config = apply_speed_limit(base_config_);
    if (!core_.configure(limited_config)) {
        speed_limit_active_ = prev_active;
        speed_limit_value_ = prev_value;
        speed_limit_percentage_ = prev_percentage;
        RCLCPP_WARN(
            logger_,
            "LqrController: rejected speed limit %.4f (percentage=%s)",
            speed_limit,
            percentage ? "true" : "false");
    }
}

LqrConfig LqrController::apply_speed_limit(const LqrConfig& base) const noexcept
{
    if (!speed_limit_active_) {
        return base;
    }

    LqrConfig limited = base;
    if (speed_limit_percentage_) {
        const double ratio = std::clamp(speed_limit_value_ / 100.0, 0.0, 1.0);
        limited.vx_max = base.vx_max * ratio;
        limited.vx_min = base.vx_min * ratio;
    } else {
        const double cap = std::max(0.0, speed_limit_value_);
        limited.vx_max = std::min(base.vx_max, cap);
        limited.vx_min = std::max(base.vx_min, -cap);
    }
    return limited;
}

rcl_interfaces::msg::SetParametersResult LqrController::dynamic_parameters_callback(
    const std::vector<rclcpp::Parameter>& parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    std::scoped_lock lock(mutex_);
    LqrConfig candidate_base = base_config_;
    double candidate_tf_tolerance = transform_tolerance_;
    bool candidate_publish_debug = publish_debug_;
    bool core_changed = false;

    const std::string prefix = plugin_name_ + ".";

    for (const auto& param : parameters) {
        const std::string& full_name = param.get_name();
        const auto type = param.get_type();

        if (full_name == "controller_frequency") {
            if (type != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                result.successful = false;
                result.reason = "controller_frequency must be a double";
                return result;
            }
            const double freq = param.as_double();
            if (!std::isfinite(freq) || freq <= 0.0) {
                result.successful = false;
                result.reason = "controller_frequency must be positive and finite";
                return result;
            }
            candidate_base.control_dt = 1.0 / freq;
            core_changed = true;
            continue;
        }

        if (!full_name.starts_with(prefix) || full_name.size() == prefix.size()) {
            continue;
        }

        const std::string_view suffix = std::string_view{full_name}.substr(prefix.size());

        auto read_double_param = [&](double& target) -> bool {
            if (type != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                result.successful = false;
                result.reason = full_name + " must be a double";
                return false;
            }
            target = param.as_double();
            return true;
        };

        if (suffix == "vx_max") {
            if (!read_double_param(candidate_base.vx_max)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "vx_min") {
            if (!read_double_param(candidate_base.vx_min)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "wz_max") {
            if (!read_double_param(candidate_base.wz_max)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "ax_max") {
            if (!read_double_param(candidate_base.ax_max)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "ax_min") {
            if (!read_double_param(candidate_base.ax_min)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "az_max") {
            if (!read_double_param(candidate_base.az_max)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "q_lateral") {
            if (!read_double_param(candidate_base.q_lateral)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "q_heading") {
            if (!read_double_param(candidate_base.q_heading)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "r_angular") {
            if (!read_double_param(candidate_base.r_angular)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "v_min_lqr") {
            if (!read_double_param(candidate_base.v_min_lqr)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "min_approach_linear_velocity") {
            if (!read_double_param(candidate_base.min_approach_linear_velocity)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "max_lateral_accel") {
            if (!read_double_param(candidate_base.max_lateral_accel)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "min_turning_radius") {
            if (!read_double_param(candidate_base.min_turning_radius)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "cusp_tolerance") {
            if (!read_double_param(candidate_base.cusp_tolerance)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "slowdown_heading_error") {
            if (!read_double_param(candidate_base.slowdown_heading_error)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "slowdown_lateral_error") {
            if (!read_double_param(candidate_base.slowdown_lateral_error)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "goal_heading_kp") {
            if (!read_double_param(candidate_base.goal_heading_kp)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "xy_goal_tolerance") {
            if (!read_double_param(candidate_base.xy_goal_tolerance)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "gain_table_bins") {
            if (type != rclcpp::ParameterType::PARAMETER_INTEGER) {
                result.successful = false;
                result.reason = full_name + " must be an integer";
                return result;
            }
            const std::int64_t bins = param.as_int();
            if (bins < 2) {
                result.successful = false;
                result.reason = full_name + " must be >= 2";
                return result;
            }
            candidate_base.gain_table_bins = static_cast<std::size_t>(bins);
            core_changed = true;
        } else if (suffix == "curvature_window") {
            if (type != rclcpp::ParameterType::PARAMETER_INTEGER) {
                result.successful = false;
                result.reason = full_name + " must be an integer";
                return result;
            }
            const std::int64_t window = param.as_int();
            if (window < 1) {
                result.successful = false;
                result.reason = full_name + " must be >= 1";
                return result;
            }
            candidate_base.curvature_window = static_cast<std::size_t>(window);
            core_changed = true;
        } else if (suffix == "enable_curvature_feedforward") {
            if (type != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = full_name + " must be a bool";
                return result;
            }
            candidate_base.enable_curvature_feedforward = param.as_bool();
            core_changed = true;
        } else if (suffix == "transform_tolerance") {
            if (!read_double_param(candidate_tf_tolerance)) {
                return result;
            }
            if (!std::isfinite(candidate_tf_tolerance) || candidate_tf_tolerance < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
        } else if (suffix == "publish_debug") {
            if (type != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = full_name + " must be a bool";
                return result;
            }
            candidate_publish_debug = param.as_bool();
        }
    }

    if (core_changed) {
        if (speed_limit_active_) {
            GainTable base_validation_table;
            if (!base_validation_table.build(candidate_base)) {
                result.successful = false;
                result.reason = "Invalid LqrController base configuration or DARE failed to converge";
                return result;
            }
        }

        const LqrConfig candidate_effective = apply_speed_limit(candidate_base);
        if (!core_.configure(candidate_effective)) {
            result.successful = false;
            result.reason = "Invalid LqrController configuration or DARE failed to converge";
            return result;
        }
        base_config_ = candidate_base;
    }

    transform_tolerance_ = candidate_tf_tolerance;
    publish_debug_ = candidate_publish_debug;
    return result;
}

}  // namespace vehkernel_lqr_controller

PLUGINLIB_EXPORT_CLASS(vehkernel_lqr_controller::LqrController, nav2_core::Controller)

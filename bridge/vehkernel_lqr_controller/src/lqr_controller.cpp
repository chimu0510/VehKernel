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
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace vehkernel_lqr_controller {

namespace {

constexpr double kDefaultControllerFrequency = 20.0;
constexpr double kDefaultXyGoalTolerance = 0.25;
constexpr double kCommandStateIdleResetSec = 0.5;
constexpr double kEscapeProbeMinLinearM = 0.25;
constexpr double kEscapeProbeMinAngularRad = 0.35;
constexpr int kEscapeProbeSteps = 12;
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
    clock_ = node->get_clock();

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
    load_double("gain_schedule_ref_speed", config.gain_schedule_ref_speed);
    load_double("v_min_lqr", config.v_min_lqr);
    load_double("min_approach_linear_velocity", config.min_approach_linear_velocity);
    load_double("max_lateral_accel", config.max_lateral_accel);
    load_double("min_turning_radius", config.min_turning_radius);
    load_double("curvature_wz_fraction", config.curvature_wz_fraction);
    load_double("curvature_preview_dist", config.curvature_preview_dist);
    load_double("prediction_horizon_s", config.prediction_horizon_s);
    load_bool("enable_angular_slew_limit", config.enable_angular_slew_limit);
    load_double("cusp_tolerance", config.cusp_tolerance);
    load_double("slowdown_heading_error", config.slowdown_heading_error);
    load_double("slowdown_lateral_error", config.slowdown_lateral_error);
    load_double("yaw_rate_lag_threshold", config.yaw_rate_lag_threshold);
    load_double("goal_heading_kp", config.goal_heading_kp);
    load_double("xy_goal_tolerance", config.xy_goal_tolerance);
    load_double("heading_align_enter_rad", config.heading_align_enter_rad);
    load_double("heading_align_exit_rad", config.heading_align_exit_rad);
    load_double("min_in_place_angular_vel", config.min_in_place_angular_vel);
    load_double("min_reversal_segment_length", config.min_reversal_segment_length);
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

    bool use_collision_detection = use_collision_detection_;
    load_bool("use_collision_detection", use_collision_detection);

    bool use_dynamic_speed_regulation = use_dynamic_speed_regulation_;
    load_bool("use_dynamic_speed_regulation", use_dynamic_speed_regulation);

    auto load_non_negative_double = [&](std::string_view suffix, double& target) {
        load_double(suffix, target);
        if (!std::isfinite(target) || target < 0.0) {
            throw std::runtime_error{
                "LqrController: " + std::string{suffix} + " must be finite and non-negative"};
        }
    };

    double collision_check_horizon_s = collision_check_horizon_s_;
    load_non_negative_double("collision_check_horizon_s", collision_check_horizon_s);

    double obstacle_probe_horizon_s = obstacle_probe_horizon_s_;
    load_non_negative_double("obstacle_probe_horizon_s", obstacle_probe_horizon_s);

    double collision_check_dt = collision_check_dt_;
    load_double("collision_check_dt", collision_check_dt);
    if (!std::isfinite(collision_check_dt) || collision_check_dt <= 0.0) {
        throw std::runtime_error{"LqrController: collision_check_dt must be finite and positive"};
    }

    double braking_lag_time_s = braking_lag_time_s_;
    load_non_negative_double("braking_lag_time_s", braking_lag_time_s);

    double braking_cell_margin_m = braking_cell_margin_m_;
    load_non_negative_double("braking_cell_margin_m", braking_cell_margin_m);

    double min_regulated_linear_vel = min_regulated_linear_vel_;
    load_non_negative_double("min_regulated_linear_vel", min_regulated_linear_vel);

    double obstacle_stop_grace_s = obstacle_stop_grace_s_;
    load_non_negative_double("obstacle_stop_grace_s", obstacle_stop_grace_s);

    {
        std::scoped_lock lock(mutex_);
        if (!core_.configure(config)) {
            throw std::runtime_error{"LqrController: invalid LQR configuration or DARE failed to converge"};
        }
        base_config_ = config;
        transform_tolerance_ = tf_tolerance;
        publish_debug_ = publish_debug;
        use_collision_detection_ = use_collision_detection;
        use_dynamic_speed_regulation_ = use_dynamic_speed_regulation;
        collision_check_horizon_s_ = collision_check_horizon_s;
        obstacle_probe_horizon_s_ = obstacle_probe_horizon_s;
        collision_check_dt_ = collision_check_dt;
        braking_lag_time_s_ = braking_lag_time_s;
        braking_cell_margin_m_ = braking_cell_margin_m;
        min_regulated_linear_vel_ = min_regulated_linear_vel;
        obstacle_stop_grace_s_ = obstacle_stop_grace_s;
        speed_limit_active_ = false;
        speed_limit_value_ = 0.0;
        speed_limit_percentage_ = false;
        obstacle_hold_active_ = false;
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
        "Q=diag(%.2f, %.2f), R=%.2f, v_ref=%.2f m/s, bins=%zu, publish_debug=%s)",
        plugin_name_.c_str(),
        config.control_dt,
        config.vx_min,
        config.vx_max,
        config.wz_max,
        config.q_lateral,
        config.q_heading,
        config.r_angular,
        config.gain_schedule_ref_speed,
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
    plan_frame_.clear();
    speed_limit_active_ = false;
    speed_limit_value_ = 0.0;
    speed_limit_percentage_ = false;
    has_last_compute_time_ = false;
    obstacle_hold_active_ = false;
    debug_pub_.reset();
    clock_.reset();
}

void LqrController::activate()
{
    if (debug_pub_) {
        debug_pub_->on_activate();
    }
}

void LqrController::deactivate()
{
    {
        std::scoped_lock lock(mutex_);
        core_.reset_command_state();
        has_last_compute_time_ = false;
        obstacle_hold_active_ = false;
    }
    if (debug_pub_) {
        debug_pub_->on_deactivate();
    }
}

void LqrController::reset()
{
    std::scoped_lock lock(mutex_);
    core_.reset();
    has_last_compute_time_ = false;
    obstacle_hold_active_ = false;
}

void LqrController::setPlan(const nav_msgs::msg::Path& path)
{
    if (path.poses.empty()) {
        std::scoped_lock lock(mutex_);
        (void)core_.set_path({});
        plan_frame_.clear();
        throw nav2_core::InvalidPath{"LqrController received an empty path"};
    }

    // Track directly in the global plan frame (typically 'map') rather than freezing the path
    // in local_costmap's odom/icp_odom frame, so RTAB-Map localization corrections stay aligned
    // with the planned path between replans.
    std::string tracking_frame = path.header.frame_id;
    if (tracking_frame.empty() && !path.poses.front().header.frame_id.empty()) {
        tracking_frame = path.poses.front().header.frame_id;
    }
    if (tracking_frame.empty() && costmap_ros_) {
        tracking_frame = costmap_ros_->getGlobalFrameID();
    }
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
        plan_frame_.clear();
        obstacle_hold_active_ = false;
        throw nav2_core::InvalidPath{"LqrController could not segment path"};
    }
    plan_frame_ = std::move(tracking_frame);
    obstacle_hold_active_ = false;
}

geometry_msgs::msg::TwistStamped LqrController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,
    nav2_core::GoalChecker* /*goal_checker*/)
{
    double tf_tolerance = 0.0;
    std::string tracking_frame;
    {
        std::scoped_lock lock(mutex_);
        if (!core_.has_path()) {
            throw nav2_core::InvalidPath{"LqrController has no active path"};
        }
        tf_tolerance = transform_tolerance_;
        tracking_frame = plan_frame_;
    }

    if (tracking_frame.empty() && costmap_ros_) {
        tracking_frame = costmap_ros_->getGlobalFrameID();
    }
    geometry_msgs::msg::PoseStamped tracking_pose = pose;

    if (!tracking_frame.empty() && !pose.header.frame_id.empty() && pose.header.frame_id != tracking_frame) {
        geometry_msgs::msg::TransformStamped tf_stamped;
        if (!lookup_frame_transform(
                tf_, tracking_frame, pose.header.frame_id, pose.header.stamp, tf_tolerance, tf_stamped)) {
            RCLCPP_ERROR(
                logger_,
                "LqrController: failed to transform robot pose from '%s' to '%s'",
                pose.header.frame_id.c_str(),
                tracking_frame.c_str());
            throw nav2_core::NoValidControl{
                "LqrController failed to transform robot pose from '" + pose.header.frame_id + "' to '" +
                tracking_frame + "'"};
        }
        tf2::doTransform(pose, tracking_pose, tf_stamped);
    }

    const Pose2D current_pose = to_pose2d(tracking_pose.pose);
    const Velocity2D current_velocity{
        .linear_x = velocity.linear.x,
        .angular_z = velocity.angular.z,
    };

    LqrStepResult step{};
    bool should_publish_debug = false;
    bool check_collision = false;
    bool use_dynamic_reg = false;
    double check_horizon_s = 0.0;
    double probe_horizon_s = 0.55;
    double check_dt = 0.05;
    double braking_lag_s = 0.20;
    double braking_cell_margin = 0.025;
    double min_reg_vel = 0.05;
    double stop_grace_s = 1.2;
    double decel_mag = 1.0;
    rclcpp::Time now_time{0, 0, RCL_ROS_TIME};
    bool has_now = false;
    LqrStepResult nominal_preview{};
    {
        std::scoped_lock lock(mutex_);
        if (!core_.has_path()) {
            throw nav2_core::InvalidPath{"LqrController has no active path"};
        }
        if (clock_) {
            now_time = clock_->now();
            has_now = true;
            if (has_last_compute_time_) {
                const double elapsed = (now_time - last_compute_time_).seconds();
                if (elapsed > kCommandStateIdleResetSec || elapsed < 0.0) {
                    core_.reset_command_state();
                    obstacle_hold_active_ = false;
                }
            }
            last_compute_time_ = now_time;
            has_last_compute_time_ = true;
        }
        should_publish_debug = publish_debug_;
        check_collision = use_collision_detection_;
        use_dynamic_reg = use_dynamic_speed_regulation_;
        check_horizon_s = collision_check_horizon_s_;
        probe_horizon_s = obstacle_probe_horizon_s_;
        check_dt = collision_check_dt_;
        braking_lag_s = braking_lag_time_s_;
        braking_cell_margin = braking_cell_margin_m_;
        min_reg_vel = min_regulated_linear_vel_;
        stop_grace_s = obstacle_stop_grace_s_;
        decel_mag = std::abs(core_.config().ax_min);

        if (check_collision && use_dynamic_reg) {
            // Stage 1: Compute nominal pre-slew command without mutating state.
            nominal_preview = core_.preview_nominal_command(current_pose, current_velocity);
        } else {
            step = core_.compute_command(current_pose, current_velocity);
        }
    }

    auto abort_for_collision = [&](const char* reason) -> void {
        {
            std::scoped_lock lock(mutex_);
            core_.reset_command_state();
            obstacle_hold_active_ = false;
        }
        if (clock_) {
            RCLCPP_WARN_THROTTLE(
                logger_,
                *clock_,
                500,
                "%s (vx=%.3f m/s, wz=%.3f rad/s)",
                reason,
                step.valid ? step.command.linear_x : nominal_preview.command.linear_x,
                step.valid ? step.command.angular_z : nominal_preview.command.angular_z);
        }
        throw nav2_core::NoValidControl{reason};
    };

    if (check_collision && use_dynamic_reg) {
        if (!nominal_preview.valid) {
            throw nav2_core::NoValidControl{"LqrController core failed to compute a valid nominal command"};
        }

        // Stage 2: Directional rollout probe for escape or distance-to-collision braking cap.
        const ObstacleProbeResult probe = evaluate_obstacle_regulation(
            pose,
            nominal_preview.command.linear_x,
            nominal_preview.command.angular_z,
            current_velocity.linear_x,
            decel_mag,
            tf_tolerance,
            check_horizon_s,
            probe_horizon_s,
            check_dt,
            braking_lag_s,
            braking_cell_margin,
            min_reg_vel);

        if (!probe.allow) {
            abort_for_collision("LqrController: predicted collision along nominal trajectory");
        }

        // Stage 3: Apply braking cap / obstacle-hold inside LqrControllerCore and commit state.
        {
            std::scoped_lock lock(mutex_);
            if (probe.regulation.hold_stop && has_now) {
                if (!obstacle_hold_active_) {
                    obstacle_hold_active_ = true;
                    obstacle_hold_start_time_ = now_time;
                } else {
                    const double hold_elapsed = (now_time - obstacle_hold_start_time_).seconds();
                    if (hold_elapsed < 0.0) {
                        obstacle_hold_start_time_ = now_time;
                    } else if (hold_elapsed > stop_grace_s) {
                        obstacle_hold_active_ = false;
                        core_.reset_command_state();
                        RCLCPP_WARN(
                            logger_,
                            "LqrController: obstacle hold grace timeout (%.2f s) exceeded; triggering recovery",
                            stop_grace_s);
                        throw nav2_core::NoValidControl{"LqrController: obstacle hold grace timeout exceeded"};
                    }
                }
            } else {
                obstacle_hold_active_ = false;
            }
            step = core_.compute_command(current_pose, current_velocity, probe.regulation);
        }

        if (!step.valid) {
            throw nav2_core::NoValidControl{"LqrController core failed to compute a valid regulated command"};
        }

        // Stage 4: Mandatory post-regulation hard collision check on actual emitted (v_cmd, w_cmd).
        if (!is_command_collision_free(
                pose, step.command.linear_x, step.command.angular_z, tf_tolerance, check_horizon_s, check_dt)) {
            abort_for_collision("LqrController: predicted collision along regulated trajectory");
        }
    } else {
        if (!step.valid) {
            throw nav2_core::NoValidControl{"LqrController core failed to compute a valid command"};
        }

        if (check_collision &&
            !is_command_collision_free(
                pose, step.command.linear_x, step.command.angular_z, tf_tolerance, check_horizon_s, check_dt)) {
            abort_for_collision("LqrController: predicted collision along commanded trajectory");
        }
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

bool LqrController::is_command_collision_free(
    const geometry_msgs::msg::PoseStamped& pose,
    double linear_x,
    double angular_z,
    double tf_tolerance,
    double horizon_s,
    double step_dt) const
{
    if (!costmap_ros_ || horizon_s <= 0.0 || step_dt <= 0.0) {
        return true;
    }
    if (std::abs(linear_x) < 1e-4 && std::abs(angular_z) < 1e-4) {
        return true;
    }

    const std::string costmap_frame = costmap_ros_->getGlobalFrameID();
    geometry_msgs::msg::PoseStamped local_pose_msg = pose;
    if (!costmap_frame.empty() && !pose.header.frame_id.empty() && pose.header.frame_id != costmap_frame) {
        geometry_msgs::msg::TransformStamped tf_stamped;
        if (!lookup_frame_transform(
                tf_, costmap_frame, pose.header.frame_id, pose.header.stamp, tf_tolerance, tf_stamped)) {
            return true;
        }
        tf2::doTransform(pose, local_pose_msg, tf_stamped);
    }

    nav2_costmap_2d::Costmap2D* const costmap = costmap_ros_->getCostmap();
    if (costmap == nullptr) {
        return true;
    }

    const auto footprint = costmap_ros_->getRobotFootprint();
    const bool use_radius = costmap_ros_->getUseRadius();
    const Pose2D start_pose = to_pose2d(local_pose_msg.pose);

    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*> checker(costmap);

    auto is_colliding = [&](const Pose2D& candidate) -> bool {
        unsigned int mx = 0;
        unsigned int my = 0;
        if (!costmap->worldToMap(candidate.x, candidate.y, mx, my)) {
            return false;
        }
        const double cost = checker.footprintCostAtPose(candidate.x, candidate.y, candidate.theta, footprint);
        if (cost == static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)) {
            return true;
        }
        return use_radius && cost == static_cast<double>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    };

    const bool colliding_now = is_colliding(start_pose);
    if (!colliding_now) {
        const int steps = std::max(1, static_cast<int>(std::ceil(horizon_s / step_dt)));
        const double dt = horizon_s / static_cast<double>(steps);
        Pose2D sim = start_pose;
        for (int i = 0; i < steps; ++i) {
            sim = step_unicycle(sim, linear_x, angular_z, dt);
            if (is_colliding(sim)) {
                return false;
            }
        }
        return true;
    }

    // Currently grazing an obstacle: allow escape motions that actually clear the obstacle along
    // the commanded direction/curvature, while blocking commands that drive deeper into collision.
    const double lin_travel = std::abs(linear_x) * horizon_s;
    const double ang_travel = std::abs(angular_z) * horizon_s;
    double scale = 1.0;
    if (lin_travel > 1e-4 && lin_travel < kEscapeProbeMinLinearM) {
        scale = std::max(scale, kEscapeProbeMinLinearM / lin_travel);
    } else if (lin_travel <= 1e-4 && ang_travel > 1e-4 && ang_travel < kEscapeProbeMinAngularRad) {
        scale = std::max(scale, kEscapeProbeMinAngularRad / ang_travel);
    }

    const double probe_dt = (horizon_s * scale) / static_cast<double>(kEscapeProbeSteps);
    Pose2D sim = start_pose;
    bool exited_collision = false;
    for (int i = 0; i < kEscapeProbeSteps; ++i) {
        sim = step_unicycle(sim, linear_x, angular_z, probe_dt);
        const bool hit = is_colliding(sim);
        if (!hit) {
            exited_collision = true;
        } else if (exited_collision) {
            return false;
        }
    }
    return exited_collision;
}

LqrController::ObstacleProbeResult LqrController::evaluate_obstacle_regulation(
    const geometry_msgs::msg::PoseStamped& pose,
    double nominal_linear_x,
    double nominal_angular_z,
    double actual_linear_x,
    double decel_mag,
    double tf_tolerance,
    double hard_horizon_s,
    double probe_horizon_s,
    double step_dt,
    double braking_lag_time_s,
    double braking_cell_margin_m,
    double min_regulated_linear_vel) const
{
    ObstacleProbeResult out{};
    if (!costmap_ros_ || step_dt <= 0.0) {
        return out;
    }
    if (std::abs(nominal_linear_x) < 1e-4 && std::abs(nominal_angular_z) < 1e-4) {
        return out;
    }

    const std::string costmap_frame = costmap_ros_->getGlobalFrameID();
    geometry_msgs::msg::PoseStamped local_pose_msg = pose;
    if (!costmap_frame.empty() && !pose.header.frame_id.empty() && pose.header.frame_id != costmap_frame) {
        geometry_msgs::msg::TransformStamped tf_stamped;
        if (!lookup_frame_transform(
                tf_, costmap_frame, pose.header.frame_id, pose.header.stamp, tf_tolerance, tf_stamped)) {
            return out;
        }
        tf2::doTransform(pose, local_pose_msg, tf_stamped);
    }

    nav2_costmap_2d::Costmap2D* const costmap = costmap_ros_->getCostmap();
    if (costmap == nullptr) {
        return out;
    }

    const auto footprint = costmap_ros_->getRobotFootprint();
    const bool use_radius = costmap_ros_->getUseRadius();
    const Pose2D start_pose = to_pose2d(local_pose_msg.pose);

    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*> checker(costmap);

    auto is_colliding = [&](const Pose2D& candidate) -> bool {
        unsigned int mx = 0;
        unsigned int my = 0;
        if (!costmap->worldToMap(candidate.x, candidate.y, mx, my)) {
            return false;
        }
        const double cost = checker.footprintCostAtPose(candidate.x, candidate.y, candidate.theta, footprint);
        if (cost == static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)) {
            return true;
        }
        return use_radius && cost == static_cast<double>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    };

    const bool colliding_now = is_colliding(start_pose);
    if (colliding_now) {
        // Grazing an obstacle: preserve v3 escape-safe behavior and bypass slowdown if exiting.
        const double lin_travel = std::abs(nominal_linear_x) * hard_horizon_s;
        const double ang_travel = std::abs(nominal_angular_z) * hard_horizon_s;
        double scale = 1.0;
        if (lin_travel > 1e-4 && lin_travel < kEscapeProbeMinLinearM) {
            scale = std::max(scale, kEscapeProbeMinLinearM / lin_travel);
        } else if (lin_travel <= 1e-4 && ang_travel > 1e-4 && ang_travel < kEscapeProbeMinAngularRad) {
            scale = std::max(scale, kEscapeProbeMinAngularRad / ang_travel);
        }

        const double probe_dt = (hard_horizon_s * scale) / static_cast<double>(kEscapeProbeSteps);
        Pose2D sim = start_pose;
        bool exited_collision = false;
        for (int i = 0; i < kEscapeProbeSteps; ++i) {
            sim = step_unicycle(sim, nominal_linear_x, nominal_angular_z, probe_dt);
            const bool hit = is_colliding(sim);
            if (!hit) {
                exited_collision = true;
            } else if (exited_collision) {
                out.allow = false;
                return out;
            }
        }
        out.allow = exited_collision;
        return out;
    }

    // Pure in-place spin: linear braking does not apply; check short horizon and abort immediately on hit.
    const double v_abs = std::abs(nominal_linear_x);
    if (v_abs < 1e-4) {
        if (hard_horizon_s <= 0.0) {
            return out;
        }
        const int steps = std::max(1, static_cast<int>(std::ceil(hard_horizon_s / step_dt)));
        const double dt = hard_horizon_s / static_cast<double>(steps);
        Pose2D sim = start_pose;
        for (int i = 0; i < steps; ++i) {
            sim = step_unicycle(sim, 0.0, nominal_angular_z, dt);
            if (is_colliding(sim)) {
                out.allow = false;
                return out;
            }
        }
        return out;
    }

    // Translating motion: speed-aware rollout probe and exact quadratic braking law.
    const double safe_decel = std::max(decel_mag, 1e-3);
    const double v_actual_abs = std::abs(actual_linear_x);
    const double v_ref = std::clamp(v_actual_abs, std::min(0.25, v_abs), v_abs);
    const double d_stop_ref =
        braking_cell_margin_m + (v_ref * braking_lag_time_s) + ((v_ref * v_ref) / (2.0 * safe_decel));
    const double d_probe_min = std::max(0.20, v_actual_abs * probe_horizon_s);
    const double d_probe = std::max(d_probe_min, d_stop_ref + 0.05);
    const double adaptive_horizon = std::max(step_dt, d_probe / std::max(v_abs, 0.1));

    const int steps = std::max(1, static_cast<int>(std::ceil(adaptive_horizon / step_dt)));
    const double dt = adaptive_horizon / static_cast<double>(steps);
    Pose2D sim = start_pose;
    for (int i = 0; i < steps; ++i) {
        sim = step_unicycle(sim, nominal_linear_x, nominal_angular_z, dt);
        if (is_colliding(sim)) {
            const double d_col = static_cast<double>(i) * v_abs * dt;
            const double d_net = std::max(0.0, d_col - braking_cell_margin_m);
            const double v_cap =
                (d_net <= 0.0)
                    ? 0.0
                    : (2.0 * d_net) /
                          (braking_lag_time_s +
                           std::sqrt((braking_lag_time_s * braking_lag_time_s) + ((2.0 * d_net) / safe_decel)));
            out.regulation.has_speed_cap = true;
            if (d_net <= 0.0 || v_cap < min_regulated_linear_vel) {
                out.regulation.max_speed = 0.0;
                out.regulation.hold_stop = true;
            } else {
                out.regulation.max_speed = v_cap;
                out.regulation.hold_stop = false;
            }
            return out;
        }
    }

    return out;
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
    bool candidate_use_collision_detection = use_collision_detection_;
    bool candidate_use_dynamic_speed_regulation = use_dynamic_speed_regulation_;
    double candidate_collision_horizon = collision_check_horizon_s_;
    double candidate_obstacle_probe_horizon = obstacle_probe_horizon_s_;
    double candidate_collision_dt = collision_check_dt_;
    double candidate_braking_lag_time = braking_lag_time_s_;
    double candidate_braking_cell_margin = braking_cell_margin_m_;
    double candidate_min_regulated_vel = min_regulated_linear_vel_;
    double candidate_obstacle_stop_grace = obstacle_stop_grace_s_;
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
        } else if (suffix == "gain_schedule_ref_speed") {
            if (!read_double_param(candidate_base.gain_schedule_ref_speed)) {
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
        } else if (suffix == "curvature_wz_fraction") {
            if (!read_double_param(candidate_base.curvature_wz_fraction)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "curvature_preview_dist") {
            if (!read_double_param(candidate_base.curvature_preview_dist)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "prediction_horizon_s") {
            if (!read_double_param(candidate_base.prediction_horizon_s)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "enable_angular_slew_limit") {
            if (type != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = full_name + " must be a bool";
                return result;
            }
            candidate_base.enable_angular_slew_limit = param.as_bool();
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
        } else if (suffix == "yaw_rate_lag_threshold") {
            if (!read_double_param(candidate_base.yaw_rate_lag_threshold)) {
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
        } else if (suffix == "heading_align_enter_rad") {
            if (!read_double_param(candidate_base.heading_align_enter_rad)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "heading_align_exit_rad") {
            if (!read_double_param(candidate_base.heading_align_exit_rad)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "min_in_place_angular_vel") {
            if (!read_double_param(candidate_base.min_in_place_angular_vel)) {
                return result;
            }
            core_changed = true;
        } else if (suffix == "min_reversal_segment_length") {
            if (!read_double_param(candidate_base.min_reversal_segment_length)) {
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
        } else if (suffix == "use_collision_detection") {
            if (type != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = full_name + " must be a bool";
                return result;
            }
            candidate_use_collision_detection = param.as_bool();
        } else if (suffix == "use_dynamic_speed_regulation") {
            if (type != rclcpp::ParameterType::PARAMETER_BOOL) {
                result.successful = false;
                result.reason = full_name + " must be a bool";
                return result;
            }
            candidate_use_dynamic_speed_regulation = param.as_bool();
        } else if (suffix == "collision_check_horizon_s") {
            if (!read_double_param(candidate_collision_horizon)) {
                return result;
            }
            if (!std::isfinite(candidate_collision_horizon) || candidate_collision_horizon < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
        } else if (suffix == "obstacle_probe_horizon_s") {
            if (!read_double_param(candidate_obstacle_probe_horizon)) {
                return result;
            }
            if (!std::isfinite(candidate_obstacle_probe_horizon) || candidate_obstacle_probe_horizon < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
        } else if (suffix == "collision_check_dt") {
            if (!read_double_param(candidate_collision_dt)) {
                return result;
            }
            if (!std::isfinite(candidate_collision_dt) || candidate_collision_dt <= 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and positive";
                return result;
            }
        } else if (suffix == "braking_lag_time_s") {
            if (!read_double_param(candidate_braking_lag_time)) {
                return result;
            }
            if (!std::isfinite(candidate_braking_lag_time) || candidate_braking_lag_time < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
        } else if (suffix == "braking_cell_margin_m") {
            if (!read_double_param(candidate_braking_cell_margin)) {
                return result;
            }
            if (!std::isfinite(candidate_braking_cell_margin) || candidate_braking_cell_margin < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
        } else if (suffix == "min_regulated_linear_vel") {
            if (!read_double_param(candidate_min_regulated_vel)) {
                return result;
            }
            if (!std::isfinite(candidate_min_regulated_vel) || candidate_min_regulated_vel < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
        } else if (suffix == "obstacle_stop_grace_s") {
            if (!read_double_param(candidate_obstacle_stop_grace)) {
                return result;
            }
            if (!std::isfinite(candidate_obstacle_stop_grace) || candidate_obstacle_stop_grace < 0.0) {
                result.successful = false;
                result.reason = full_name + " must be finite and non-negative";
                return result;
            }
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
    use_collision_detection_ = candidate_use_collision_detection;
    use_dynamic_speed_regulation_ = candidate_use_dynamic_speed_regulation;
    collision_check_horizon_s_ = candidate_collision_horizon;
    obstacle_probe_horizon_s_ = candidate_obstacle_probe_horizon;
    collision_check_dt_ = candidate_collision_dt;
    braking_lag_time_s_ = candidate_braking_lag_time;
    braking_cell_margin_m_ = candidate_braking_cell_margin;
    min_regulated_linear_vel_ = candidate_min_regulated_vel;
    obstacle_stop_grace_s_ = candidate_obstacle_stop_grace;
    if (!use_dynamic_speed_regulation_ || !use_collision_detection_) {
        obstacle_hold_active_ = false;
    }
    return result;
}

}  // namespace vehkernel_lqr_controller

PLUGINLIB_EXPORT_CLASS(vehkernel_lqr_controller::LqrController, nav2_core::Controller)

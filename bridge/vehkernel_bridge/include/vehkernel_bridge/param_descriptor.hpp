// SPDX-License-Identifier: GPL-3.0-or-later
// Converts MCU parameter entries and metadata into ROS2 ParameterValue and
// ParameterDescriptor (ADR-0012, spec 0019).
#pragma once

#include <vehkernel_bridge/param_client.hpp>
#include <vehkernel_bridge/param_metadata.hpp>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/parameter_value.hpp>

namespace vk::bridge {

[[nodiscard]] rclcpp::ParameterValue make_ros_param_value(const ParamEntry& entry);

[[nodiscard]] rcl_interfaces::msg::ParameterDescriptor make_ros_param_descriptor(const ParamEntry& entry,
                                                                                 const ParamMeta* meta);

}  // namespace vk::bridge

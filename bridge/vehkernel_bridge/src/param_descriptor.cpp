// SPDX-License-Identifier: GPL-3.0-or-later
// Converts MCU parameter entries and metadata into ROS2 ParameterValue and
// ParameterDescriptor (ADR-0012, spec 0019).
#include <vehkernel_bridge/param_descriptor.hpp>

#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>

#include <cmath>
#include <string>

namespace vk::bridge {
namespace {

void append_constraint(std::string& out, const std::string& item)
{
    if (item.empty()) {
        return;
    }
    if (!out.empty()) {
        out += "; ";
    }
    out += item;
}

}  // namespace

rclcpp::ParameterValue make_ros_param_value(const ParamEntry& entry)
{
    if (entry.type == ParamType::Int32) {
        return rclcpp::ParameterValue(static_cast<std::int64_t>(entry.as_int32()));
    }
    return rclcpp::ParameterValue(static_cast<double>(entry.as_float()));
}

rcl_interfaces::msg::ParameterDescriptor make_ros_param_descriptor(const ParamEntry& entry, const ParamMeta* meta)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.name = entry.name;
    descriptor.type = entry.type == ParamType::Int32 ? rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER
                                                     : rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    descriptor.read_only = false;

    if (meta == nullptr) {
        descriptor.description = "MCU parameter (metadata unavailable)";
        descriptor.additional_constraints = "type from MCU";
        return descriptor;
    }

    descriptor.description = meta->description;

    std::string constraints;
    if (!meta->unit.empty()) {
        append_constraint(constraints, "unit: " + meta->unit);
    }
    if (meta->locked_when_armed) {
        append_constraint(constraints, "locked_when_armed");
    }
    if (meta->reboot_required) {
        append_constraint(constraints, "reboot_required");
    }
    if (!meta->values.empty()) {
        std::string list = "values: ";
        for (std::size_t i = 0; i < meta->values.size(); ++i) {
            if (i > 0) {
                list += ", ";
            }
            list += meta->values[i].name + "=" + std::to_string(meta->values[i].value);
        }
        append_constraint(constraints, list);
    }
    if (!meta->bits.empty()) {
        std::string list = "bits: ";
        for (std::size_t i = 0; i < meta->bits.size(); ++i) {
            if (i > 0) {
                list += ", ";
            }
            list += meta->bits[i].name + "(bit " + std::to_string(meta->bits[i].bit) + ")";
        }
        append_constraint(constraints, list);
    }
    descriptor.additional_constraints = constraints;

    if (meta->has_range) {
        if (entry.type == ParamType::Int32 && meta->type == ParamType::Int32) {
            const std::int32_t value = entry.as_int32();
            if (value >= meta->min_int && value <= meta->max_int) {
                rcl_interfaces::msg::IntegerRange range;
                range.from_value = meta->min_int;
                range.to_value = meta->max_int;
                range.step = 1;
                descriptor.integer_range.push_back(range);
            }
        } else if (entry.type == ParamType::Float && meta->type == ParamType::Float) {
            const float value = entry.as_float();
            if (std::isfinite(value) && value >= meta->min_float && value <= meta->max_float) {
                rcl_interfaces::msg::FloatingPointRange range;
                range.from_value = static_cast<double>(meta->min_float);
                range.to_value = static_cast<double>(meta->max_float);
                range.step = 0.0;
                descriptor.floating_point_range.push_back(range);
            }
        }
    }

    return descriptor;
}

}  // namespace vk::bridge

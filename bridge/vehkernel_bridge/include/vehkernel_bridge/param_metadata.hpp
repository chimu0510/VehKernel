// SPDX-License-Identifier: GPL-3.0-or-later
// Loads and parses parameter metadata from params.json (ADR-0012, spec 0019).
// Free of rclcpp so unit tests can exercise it directly.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vk::bridge {

enum class ParamType : std::uint8_t {
    Int32 = 1,
    Float = 2,
};

struct ParamEnumValue {
    std::string name;
    std::int32_t value = 0;
};

struct ParamBit {
    std::string name;
    std::uint8_t bit = 0;
};

struct ParamMeta {
    std::string name;
    std::uint32_t hash = 0;
    ParamType type = ParamType::Int32;
    std::int32_t default_int = 0;
    float default_float = 0.0F;
    bool has_range = false;
    std::int32_t min_int = 0;
    std::int32_t max_int = 0;
    float min_float = 0.0F;
    float max_float = 0.0F;
    std::string unit;
    std::string description;
    bool reboot_required = false;
    bool locked_when_armed = false;
    std::vector<ParamEnumValue> values;
    std::vector<ParamBit> bits;
};

struct ParamMetadataSet {
    std::uint64_t set_hash = 0;
    std::unordered_map<std::string, ParamMeta> by_name;

    [[nodiscard]] const ParamMeta* find(std::string_view name) const;
};

// Parses a params.json document. Returns nullopt and sets `error` on invalid JSON
// or missing required fields.
[[nodiscard]] std::optional<ParamMetadataSet> parse_param_metadata(std::string_view json, std::string& error);

// Reads and parses `path` as params.json. Returns nullopt and sets `error` if the
// file cannot be opened or fails parsing.
[[nodiscard]] std::optional<ParamMetadataSet> load_param_metadata(const std::string& path, std::string& error);

}  // namespace vk::bridge

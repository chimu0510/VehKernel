// SPDX-License-Identifier: GPL-3.0-or-later
// How the remote control's input is judged (spec 0010), shared by the remote
// control, which drives from it, and the commander, which arms on it and
// fails safe without it.
#pragma once

#include <vk/msg/manual_control_input.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace vk::core {

struct RcAxisConfig {
    float min = -1.0F;
    float trim = 0.0F;
    float max = 1.0F;
    bool reversed = false;
};

// Normalizes a raw stick sample around `cfg.trim` to [-1, 1], applying reversal.
[[nodiscard]] inline float normalize_stick(float raw, const RcAxisConfig& cfg)
{
    if (!std::isfinite(raw)) {
        return 0.0F;
    }
    const float span = raw >= cfg.trim ? (cfg.max - cfg.trim) : (cfg.trim - cfg.min);
    if (span <= 0.0F) {
        return 0.0F;
    }
    const float normalized = std::clamp((raw - cfg.trim) / span, -1.0F, 1.0F);
    return cfg.reversed ? -normalized : normalized;
}

[[nodiscard]] inline std::array<float, 4> normalize_sticks(const std::array<float, 4>& raw,
                                                           const std::array<RcAxisConfig, 4>& axes)
{
    return {
        normalize_stick(raw[0], axes[0]),
        normalize_stick(raw[1], axes[1]),
        normalize_stick(raw[2], axes[2]),
        normalize_stick(raw[3], axes[3]),
    };
}

// Reads a 1-based stick axis (1..4) from `sticks`, returning 0 if out of range.
[[nodiscard]] constexpr float mapped_stick(const std::array<float, 4>& sticks, std::int32_t axis_1based)
{
    if (axis_1based < 1 || axis_1based > 4) {
        return 0.0F;
    }
    return sticks[static_cast<std::size_t>(axis_1based - 1)];
}

// Whether `input` counts as connected at `now_us`: it says so and is no older
// than `timeout_us` (RC_TIMEOUT).
constexpr bool rc_connected(const msg::ManualControlInput& input, std::uint64_t now_us, std::uint64_t timeout_us)
{
    return input.connected && input.timestamp != 0 && now_us >= input.timestamp &&
           now_us - input.timestamp <= timeout_us;
}

// `value` after the deadzone (MAN_DEADZONE): 0 inside it, rescaled to reach
// ±1 at full travel.
inline float apply_deadzone(float value, float deadzone)
{
    if (!std::isfinite(value)) {
        return 0.0F;
    }
    const float magnitude = std::fabs(value);
    if (magnitude <= deadzone || deadzone >= 1.0F) {
        return 0.0F;
    }
    return std::copysign(std::min((magnitude - deadzone) / (1.0F - deadzone), 1.0F), value);
}

// Whether every stick is inside the deadzone.
inline bool sticks_centred(const std::array<float, 4>& sticks, float deadzone)
{
    return std::ranges::all_of(sticks, [deadzone](float s) { return apply_deadzone(s, deadzone) == 0.0F; });
}

}  // namespace vk::core

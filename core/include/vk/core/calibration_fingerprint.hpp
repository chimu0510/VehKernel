// SPDX-License-Identifier: GPL-3.0-or-later
// Calibration fingerprint computation (ADR-0030).
//
// Each fingerprint hashes its parameter inputs (sorted ascending by 32-bit
// FNV-1a name hash, each encoded as uint32 name_hash LE + uint32 value_bits LE)
// followed by its upstream fingerprints in listed order (uint32 LE), using
// 32-bit FNV-1a masked to 31 bits, with 0 mapped to 1 so 0 means uncalibrated.
#pragma once

#include <vk/core/parameters.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace vk::core {

struct FingerprintParam {
    std::uint32_t name_hash = 0;
    std::uint32_t value_bits = 0;

    static constexpr FingerprintParam from_int(std::string_view name, std::int32_t value)
    {
        return {.name_hash = param_hash(name), .value_bits = std::bit_cast<std::uint32_t>(value)};
    }

    static constexpr FingerprintParam from_float(std::string_view name, float value)
    {
        return {.name_hash = param_hash(name), .value_bits = std::bit_cast<std::uint32_t>(value)};
    }
};

namespace detail {

constexpr void fnv1a_u32_le(std::uint32_t& hash, std::uint32_t value)
{
    for (std::size_t i = 0; i < 4; ++i) {
        const auto byte = static_cast<std::uint8_t>((value >> (i * 8U)) & 0xFFU);
        hash ^= byte;
        hash *= 0x01000193U;
    }
}

}  // namespace detail

template <std::size_t N>
[[nodiscard]] constexpr std::int32_t compute_fingerprint(std::array<FingerprintParam, N> params,
                                                         std::span<const std::int32_t> upstream_fps = {})
{
    std::ranges::sort(params, [](const FingerprintParam& a, const FingerprintParam& b) {
        return a.name_hash < b.name_hash;
    });
    std::uint32_t hash = 0x811C9DC5U;
    for (const auto& p : params) {
        detail::fnv1a_u32_le(hash, p.name_hash);
        detail::fnv1a_u32_le(hash, p.value_bits);
    }
    for (const std::int32_t fp : upstream_fps) {
        detail::fnv1a_u32_le(hash, std::bit_cast<std::uint32_t>(fp));
    }
    const std::uint32_t masked = hash & 0x7FFFFFFFU;
    return static_cast<std::int32_t>(masked == 0U ? 1U : masked);
}

}  // namespace vk::core

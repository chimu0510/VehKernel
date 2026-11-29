// SPDX-License-Identifier: GPL-3.0-or-later
// Host-side client for the MCU parameter service (ADR-0012, spec 0019):
// lists all parameters on handshake, forwards parameter set requests with
// retry/timeout and clear rejection reasons, and re-reads parameters when
// parameter_update arrives. Free of rclcpp so unit tests drive it with fakes.
#pragma once

#include <vehkernel_bridge/param_metadata.hpp>

#include <vk/link/frame.hpp>

#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vk::bridge {

// FNV-1a 32-bit hash over a parameter name, matching vk::core::param_hash (ADR-0012).
[[nodiscard]] constexpr std::uint32_t param_hash(std::string_view name)
{
    std::uint32_t hash = 0x811C9DC5U;
    for (const char ch : name) {
        hash ^= static_cast<std::uint8_t>(ch);
        hash *= 0x01000193U;
    }
    return hash;
}

struct ParamEntry {
    std::uint16_t index = 0;
    std::string name;
    std::uint32_t hash = 0;
    ParamType type = ParamType::Int32;
    std::uint32_t bits = 0;
    std::uint8_t flags = 0;

    [[nodiscard]] std::int32_t as_int32() const { return std::bit_cast<std::int32_t>(bits); }
    [[nodiscard]] float as_float() const { return std::bit_cast<float>(bits); }
};

enum class ParamSetOutcome : std::uint8_t {
    Accepted,
    Refused,
    TimedOut,
    NotSent,
    Busy,
    LinkLost,
};

struct ParamSetResult {
    ParamSetOutcome outcome = ParamSetOutcome::TimedOut;
    std::string reason;
    std::optional<ParamEntry> entry;

    [[nodiscard]] bool accepted() const { return outcome == ParamSetOutcome::Accepted; }
};

struct ParamClientEvents {
    std::function<void(const std::vector<ParamEntry>&)> on_list_complete;
    std::function<void(const ParamEntry&)> on_param_updated;
};

class ParamClient {
public:
    using Send = std::function<bool(vk::link::FrameType, std::span<const std::uint8_t>)>;

    explicit ParamClient(Send send, std::uint64_t retry_interval_us = 250'000)
        : send_(std::move(send)), retry_interval_us_(retry_interval_us)
    {
    }

    ParamClientEvents events;

    // Starts listing all `param_count` parameters on a new Link connection.
    void restart(std::uint16_t param_count, std::uint64_t now_us);

    // Ends any in-flight operations on disconnect.
    void fail_all();

    // Sends retries and checks timeouts; call periodically.
    void poll(std::uint64_t now_us);

    // Inspects ParamValue / ParamReject frames; returns true if the frame was one of those.
    bool on_frame(const vk::link::Frame& frame, std::uint64_t now_us);

    // Called when parameter_update arrives over the Link; triggers ParamGet for that parameter.
    void on_parameter_update(std::uint32_t name_hash, std::uint64_t now_us);

    // Starts a parameter set request. Returns an immediate result if it could not be started
    // (unknown name, not connected, busy); otherwise returns nullopt and set_result() becomes
    // populated when the MCU replies, times out, or the link drops.
    std::optional<ParamSetResult> start_set(std::string_view name, ParamType type, std::uint32_t bits,
                                            std::uint64_t now_us, std::uint64_t timeout_us);

    // Consumes and returns the finished result of the in-flight start_set(), if ready.
    [[nodiscard]] std::optional<ParamSetResult> take_set_result();

    [[nodiscard]] bool active() const { return active_; }
    [[nodiscard]] bool list_complete() const { return list_complete_; }
    [[nodiscard]] bool set_pending() const { return pending_set_.has_value() && !finished_set_.has_value(); }
    [[nodiscard]] const ParamEntry* find(std::string_view name) const;
    [[nodiscard]] std::size_t size() const { return by_name_.size(); }

private:
    struct PendingGet {
        std::string name;
        std::uint64_t next_send_us = 0;
    };

    struct PendingSet {
        std::string name;
        ParamType type = ParamType::Int32;
        std::uint32_t bits = 0;
        std::uint64_t deadline_us = 0;
        std::uint64_t next_send_us = 0;
    };

    bool send_list_request(std::uint16_t first_index);
    bool send_get(std::string_view name);
    bool send_set(std::string_view name, ParamType type, std::uint32_t bits);
    void finish_set(ParamSetResult result);

    Send send_;
    std::uint64_t retry_interval_us_;
    bool active_ = false;
    std::uint16_t expected_count_ = 0;
    std::vector<std::optional<ParamEntry>> list_slots_;
    std::size_t received_slots_ = 0;
    bool list_complete_ = false;
    std::uint64_t next_list_request_us_ = 0;

    std::unordered_map<std::string, ParamEntry> by_name_;
    std::unordered_map<std::uint32_t, std::string> hash_to_name_;
    std::unordered_map<std::string, PendingGet> pending_gets_;
    std::optional<PendingSet> pending_set_;
    std::optional<ParamSetResult> finished_set_;
};

}  // namespace vk::bridge

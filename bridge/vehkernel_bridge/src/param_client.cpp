// SPDX-License-Identifier: GPL-3.0-or-later
// Host-side client for the MCU parameter service (ADR-0012, spec 0019).
#include <vehkernel_bridge/param_client.hpp>

#include <vk/msg/enums.hpp>

#include <array>
#include <utility>

namespace vk::bridge {
namespace {

std::string_view read_name(vk::link::BodyReader& reader)
{
    const std::uint8_t length = reader.u8();
    const auto bytes = reader.bytes(length);
    return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

void write_name(vk::link::BodyWriter& writer, std::string_view name)
{
    writer.u8(static_cast<std::uint8_t>(name.size()));
    writer.bytes({reinterpret_cast<const std::uint8_t*>(name.data()), name.size()});
}

std::string reject_reason_text(std::uint8_t raw_reason)
{
    switch (static_cast<vk::msg::ParamResult>(raw_reason)) {
    case vk::msg::ParamResult::UnknownName:
        return "unknown parameter name";
    case vk::msg::ParamResult::WrongType:
        return "wrong parameter type";
    case vk::msg::ParamResult::OutOfRange:
        return "out of range";
    case vk::msg::ParamResult::LockedWhileArmed:
        return "locked while armed";
    case vk::msg::ParamResult::Ok:
        return "ok";
    }
    return "refused by MCU (reason " + std::to_string(raw_reason) + ")";
}

}  // namespace

void ParamClient::restart(std::uint16_t param_count, std::uint64_t now_us)
{
    if (pending_set_.has_value() && !finished_set_.has_value()) {
        finish_set(ParamSetResult{.outcome = ParamSetOutcome::LinkLost, .reason = "link restarted", .entry = std::nullopt});
    }
    active_ = true;
    expected_count_ = param_count;
    list_slots_.assign(param_count, std::nullopt);
    received_slots_ = 0;
    list_complete_ = (param_count == 0);
    next_list_request_us_ = now_us;
    by_name_.clear();
    hash_to_name_.clear();
    pending_gets_.clear();

    if (list_complete_) {
        if (events.on_list_complete) {
            events.on_list_complete({});
        }
        return;
    }
    poll(now_us);
}

void ParamClient::fail_all()
{
    active_ = false;
    pending_gets_.clear();
    if (pending_set_.has_value() && !finished_set_.has_value()) {
        finish_set(ParamSetResult{.outcome = ParamSetOutcome::LinkLost, .reason = "link down", .entry = std::nullopt});
    }
}

void ParamClient::poll(std::uint64_t now_us)
{
    if (!active_) {
        return;
    }
    if (!list_complete_ && now_us >= next_list_request_us_) {
        std::uint16_t first_missing = 0;
        for (std::size_t i = 0; i < list_slots_.size(); ++i) {
            if (!list_slots_[i].has_value()) {
                first_missing = static_cast<std::uint16_t>(i);
                break;
            }
        }
        send_list_request(first_missing);
        next_list_request_us_ = now_us + retry_interval_us_;
    }

    for (auto& [name, pending] : pending_gets_) {
        if (now_us >= pending.next_send_us) {
            send_get(name);
            pending.next_send_us = now_us + retry_interval_us_;
        }
    }

    if (pending_set_.has_value() && !finished_set_.has_value()) {
        if (now_us >= pending_set_->deadline_us) {
            finish_set(
                ParamSetResult{.outcome = ParamSetOutcome::TimedOut, .reason = "timed out waiting for MCU", .entry = std::nullopt});
        } else if (now_us >= pending_set_->next_send_us) {
            send_set(pending_set_->name, pending_set_->type, pending_set_->bits);
            pending_set_->next_send_us = now_us + retry_interval_us_;
        }
    }
}

bool ParamClient::on_frame(const vk::link::Frame& frame, std::uint64_t /*now_us*/)
{
    if (!active_) {
        return false;
    }
    if (frame.type == vk::link::FrameType::ParamValue) {
        vk::link::BodyReader reader(frame.body);
        const std::uint16_t index = reader.u16();
        const std::uint16_t count = reader.u16();
        const std::uint8_t raw_type = reader.u8();
        const std::uint32_t bits = reader.u32();
        const std::uint8_t flags = reader.u8();
        const std::string_view name = read_name(reader);
        if (!reader.ok() || name.empty() ||
            (raw_type != static_cast<std::uint8_t>(ParamType::Int32) &&
             raw_type != static_cast<std::uint8_t>(ParamType::Float))) {
            return false;
        }

        ParamEntry entry{
            .index = index,
            .name = std::string(name),
            .hash = param_hash(name),
            .type = static_cast<ParamType>(raw_type),
            .bits = bits,
            .flags = flags,
        };
        by_name_.insert_or_assign(entry.name, entry);
        hash_to_name_.insert_or_assign(entry.hash, entry.name);

        if (!list_complete_ && count == expected_count_ && index < expected_count_) {
            if (!list_slots_[index].has_value()) {
                ++received_slots_;
            }
            list_slots_[index] = entry;
            if (received_slots_ == expected_count_) {
                list_complete_ = true;
                if (events.on_list_complete) {
                    std::vector<ParamEntry> ordered;
                    ordered.reserve(expected_count_);
                    for (const auto& slot : list_slots_) {
                        if (slot.has_value()) {
                            ordered.push_back(*slot);
                        }
                    }
                    events.on_list_complete(ordered);
                }
            }
        }

        if (pending_set_.has_value() && !finished_set_.has_value() && pending_set_->name == entry.name) {
            pending_gets_.erase(entry.name);
            finish_set(ParamSetResult{.outcome = ParamSetOutcome::Accepted, .reason = "", .entry = entry});
        } else if (pending_gets_.erase(entry.name) > 0) {
            if (events.on_param_updated) {
                events.on_param_updated(entry);
            }
        }
        return true;
    }

    if (frame.type == vk::link::FrameType::ParamReject) {
        vk::link::BodyReader reader(frame.body);
        const std::uint8_t reason = reader.u8();
        const std::string_view name = read_name(reader);
        if (!reader.ok()) {
            return false;
        }
        const std::string name_str(name);
        if (pending_set_.has_value() && !finished_set_.has_value() && pending_set_->name == name_str) {
            finish_set(ParamSetResult{
                .outcome = ParamSetOutcome::Refused, .reason = reject_reason_text(reason), .entry = std::nullopt});
        } else {
            pending_gets_.erase(name_str);
        }
        return true;
    }

    return false;
}

void ParamClient::on_parameter_update(std::uint32_t name_hash, std::uint64_t now_us)
{
    if (!active_ || !list_complete_) {
        return;
    }
    const auto it = hash_to_name_.find(name_hash);
    if (it == hash_to_name_.end()) {
        return;
    }
    const std::string& name = it->second;
    if (pending_set_.has_value() && !finished_set_.has_value() && pending_set_->name == name) {
        return;
    }
    if (!pending_gets_.contains(name)) {
        pending_gets_.emplace(name, PendingGet{.name = name, .next_send_us = now_us + retry_interval_us_});
        send_get(name);
    }
}

std::optional<ParamSetResult> ParamClient::start_set(std::string_view name, ParamType type, std::uint32_t bits,
                                                     std::uint64_t now_us, std::uint64_t timeout_us)
{
    if (pending_set_.has_value() && !finished_set_.has_value()) {
        return ParamSetResult{
            .outcome = ParamSetOutcome::Busy, .reason = "another parameter set is in flight", .entry = std::nullopt};
    }
    if (!active_) {
        return ParamSetResult{
            .outcome = ParamSetOutcome::NotSent, .reason = "not connected to MCU", .entry = std::nullopt};
    }
    if (!by_name_.contains(std::string(name))) {
        return ParamSetResult{
            .outcome = ParamSetOutcome::Refused, .reason = "unknown parameter name", .entry = std::nullopt};
    }
    finished_set_.reset();
    if (!send_set(name, type, bits)) {
        return ParamSetResult{
            .outcome = ParamSetOutcome::NotSent, .reason = "not connected to MCU", .entry = std::nullopt};
    }
    pending_set_ = PendingSet{
        .name = std::string(name),
        .type = type,
        .bits = bits,
        .deadline_us = now_us + timeout_us,
        .next_send_us = now_us + retry_interval_us_,
    };
    return std::nullopt;
}

std::optional<ParamSetResult> ParamClient::take_set_result()
{
    if (!finished_set_.has_value()) {
        return std::nullopt;
    }
    std::optional<ParamSetResult> out = std::move(finished_set_);
    finished_set_.reset();
    pending_set_.reset();
    return out;
}

const ParamEntry* ParamClient::find(std::string_view name) const
{
    const auto it = by_name_.find(std::string(name));
    return it == by_name_.end() ? nullptr : &it->second;
}

bool ParamClient::send_list_request(std::uint16_t first_index)
{
    std::array<std::uint8_t, 4> body{};
    vk::link::BodyWriter writer(body);
    writer.u16(first_index);
    return writer.ok() && send_ && send_(vk::link::FrameType::ParamListRequest, writer.written());
}

bool ParamClient::send_get(std::string_view name)
{
    std::array<std::uint8_t, vk::link::max_body_size> body{};
    vk::link::BodyWriter writer(body);
    write_name(writer, name);
    return writer.ok() && send_ && send_(vk::link::FrameType::ParamGet, writer.written());
}

bool ParamClient::send_set(std::string_view name, ParamType type, std::uint32_t bits)
{
    std::array<std::uint8_t, vk::link::max_body_size> body{};
    vk::link::BodyWriter writer(body);
    write_name(writer, name);
    writer.u8(static_cast<std::uint8_t>(type));
    writer.u32(bits);
    return writer.ok() && send_ && send_(vk::link::FrameType::ParamSet, writer.written());
}

void ParamClient::finish_set(ParamSetResult result)
{
    finished_set_ = std::move(result);
}

}  // namespace vk::bridge

// SPDX-License-Identifier: GPL-3.0-or-later
// L1 tests of MCU parameter metadata loading and the parameter service client
// (ADR-0012, ADR-0018, spec 0019).
#include <vehkernel_bridge/param_client.hpp>
#include <vehkernel_bridge/param_metadata.hpp>

#include <vk/msg/enums.hpp>

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstdint>
#include <string>
#include <vector>

namespace vk::bridge {
namespace {

using vk::link::BodyWriter;
using vk::link::Frame;
using vk::link::FrameType;

constexpr std::uint64_t ms = 1000;

struct Sent {
    FrameType type;
    std::vector<std::uint8_t> body;
};

class ParamClientTest : public ::testing::Test {
protected:
    ParamClientTest()
        : client([this](FrameType type, std::span<const std::uint8_t> body) {
              if (!can_send) {
                  return false;
              }
              sent.push_back(Sent{type, std::vector<std::uint8_t>(body.begin(), body.end())});
              return true;
          })
    {
    }

    Frame make_param_value(std::uint16_t index, std::uint16_t count, ParamType type, std::uint32_t bits,
                           std::uint8_t flags, std::string_view name)
    {
        BodyWriter writer(scratch);
        writer.u16(index);
        writer.u16(count);
        writer.u8(static_cast<std::uint8_t>(type));
        writer.u32(bits);
        writer.u8(flags);
        writer.u8(static_cast<std::uint8_t>(name.size()));
        writer.bytes({reinterpret_cast<const std::uint8_t*>(name.data()), name.size()});
        return Frame{.version = 5, .type = FrameType::ParamValue, .sequence = 0, .body = writer.written()};
    }

    Frame make_param_reject(vk::msg::ParamResult reason, std::string_view name)
    {
        BodyWriter writer(scratch);
        writer.u8(static_cast<std::uint8_t>(reason));
        writer.u8(static_cast<std::uint8_t>(name.size()));
        writer.bytes({reinterpret_cast<const std::uint8_t*>(name.data()), name.size()});
        return Frame{.version = 5, .type = FrameType::ParamReject, .sequence = 0, .body = writer.written()};
    }

    void seed_two_params()
    {
        client.restart(2, 0);
        ASSERT_EQ(sent.size(), 1U);
        EXPECT_EQ(sent[0].type, FrameType::ParamListRequest);
        sent.clear();
        EXPECT_TRUE(client.on_frame(
            make_param_value(0, 2, ParamType::Int32, std::bit_cast<std::uint32_t>(std::int32_t{42}), 0, "COM_TEST_INT"),
            10 * ms));
        EXPECT_TRUE(client.on_frame(
            make_param_value(1, 2, ParamType::Float, std::bit_cast<std::uint32_t>(1.5F), 0, "COM_TEST_FLT"),
            11 * ms));
        ASSERT_TRUE(client.list_complete());
    }

    bool can_send = true;
    std::vector<Sent> sent;
    std::array<std::uint8_t, vk::link::max_body_size> scratch{};
    ParamClient client;
};

TEST(ParamMetadataTest, ParsesIntAndFloatMetadataWithConstraints)
{
    const std::string json = R"({
        "generator": "tools/generators/generate_params.py",
        "set_hash": "0x0123456789ABCDEF",
        "parameters": [
            {
                "name": "COM_ARM_CHECK",
                "hash": 111,
                "type": "INT32",
                "default": 1,
                "min": 0,
                "max": 31,
                "unit": null,
                "description": "Arming check bitmask",
                "reboot_required": false,
                "locked_when_armed": true,
                "bits": [
                    {"name": "ACT_POWER", "bit": 0},
                    {"name": "CAL_IMU", "bit": 1}
                ]
            },
            {
                "name": "COM_SP_TIMEOUT",
                "hash": 222,
                "type": "FLOAT",
                "default": 0.5,
                "min": 0.1,
                "max": 5.0,
                "unit": "s",
                "description": "Setpoint timeout",
                "reboot_required": true,
                "locked_when_armed": false
            }
        ]
    })";
    std::string error;
    const std::optional<ParamMetadataSet> meta = parse_param_metadata(json, error);
    if (!meta.has_value()) {
        FAIL() << error;
    }
    const ParamMetadataSet& parsed = *meta;
    EXPECT_EQ(parsed.set_hash, 0x0123456789ABCDEFULL);
    ASSERT_EQ(parsed.by_name.size(), 2U);

    const ParamMeta* arm = parsed.find("COM_ARM_CHECK");
    ASSERT_NE(arm, nullptr);
    EXPECT_EQ(arm->type, ParamType::Int32);
    EXPECT_TRUE(arm->has_range);
    EXPECT_EQ(arm->min_int, 0);
    EXPECT_EQ(arm->max_int, 31);
    EXPECT_TRUE(arm->locked_when_armed);
    EXPECT_FALSE(arm->reboot_required);
    ASSERT_EQ(arm->bits.size(), 2U);
    EXPECT_EQ(arm->bits[1].name, "CAL_IMU");
    EXPECT_EQ(arm->bits[1].bit, 1);

    const ParamMeta* sp = parsed.find("COM_SP_TIMEOUT");
    ASSERT_NE(sp, nullptr);
    EXPECT_EQ(sp->type, ParamType::Float);
    EXPECT_TRUE(sp->has_range);
    EXPECT_FLOAT_EQ(sp->min_float, 0.1F);
    EXPECT_FLOAT_EQ(sp->max_float, 5.0F);
    EXPECT_EQ(sp->unit, "s");
    EXPECT_TRUE(sp->reboot_required);
    EXPECT_FALSE(sp->locked_when_armed);
}

TEST(ParamMetadataTest, HandlesMissingFileAndInvalidJsonGracefully)
{
    std::string error;
    EXPECT_FALSE(load_param_metadata("/nonexistent/path/params.json", error).has_value());
    EXPECT_FALSE(error.empty());

    error.clear();
    EXPECT_FALSE(parse_param_metadata("{bad json", error).has_value());
    EXPECT_FALSE(error.empty());
}

TEST_F(ParamClientTest, ListsAllParametersAndRetriesMissingIndex)
{
    std::vector<ParamEntry> listed;
    client.events.on_list_complete = [&](const std::vector<ParamEntry>& entries) { listed = entries; };

    client.restart(2, 0);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].type, FrameType::ParamListRequest);
    EXPECT_EQ(sent[0].body[0], 0);
    EXPECT_EQ(sent[0].body[1], 0);

    // Deliver index 1 first (simulate index 0 dropped).
    EXPECT_TRUE(client.on_frame(
        make_param_value(1, 2, ParamType::Float, std::bit_cast<std::uint32_t>(2.5F), 0, "COM_TEST_FLT"), 10 * ms));
    EXPECT_FALSE(client.list_complete());

    // After retry interval, it should request from first missing index (0).
    client.poll(300 * ms);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent[1].type, FrameType::ParamListRequest);

    EXPECT_TRUE(client.on_frame(
        make_param_value(0, 2, ParamType::Int32, std::bit_cast<std::uint32_t>(std::int32_t{-7}), 0, "COM_TEST_INT"),
        310 * ms));
    EXPECT_TRUE(client.list_complete());
    ASSERT_EQ(listed.size(), 2U);
    EXPECT_EQ(listed[0].name, "COM_TEST_INT");
    EXPECT_EQ(listed[0].as_int32(), -7);
    EXPECT_EQ(listed[1].name, "COM_TEST_FLT");
    EXPECT_FLOAT_EQ(listed[1].as_float(), 2.5F);
}

TEST_F(ParamClientTest, ForwardsValidIntAndFloatSets)
{
    seed_two_params();

    const auto imm = client.start_set("COM_TEST_INT", ParamType::Int32,
                                      std::bit_cast<std::uint32_t>(std::int32_t{99}), 100 * ms, 2000 * ms);
    EXPECT_FALSE(imm.has_value());
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].type, FrameType::ParamSet);

    EXPECT_TRUE(client.on_frame(
        make_param_value(0, 2, ParamType::Int32, std::bit_cast<std::uint32_t>(std::int32_t{99}), 2, "COM_TEST_INT"),
        110 * ms));
    const auto res = client.take_set_result();
    if (!res.has_value()) {
        FAIL() << "missing set result";
    }
    const ParamSetResult& set_result = *res;
    EXPECT_TRUE(set_result.accepted());
    if (!set_result.entry.has_value()) {
        FAIL() << "missing param entry";
    }
    EXPECT_EQ(set_result.entry->as_int32(), 99);
    const ParamEntry* updated = client.find("COM_TEST_INT");
    ASSERT_NE(updated, nullptr);
    EXPECT_EQ(updated->as_int32(), 99);
}

TEST_F(ParamClientTest, ForwardsRejectionReasonsAndUnknownNames)
{
    seed_two_params();

    // Unknown name rejected locally without sending.
    const auto unknown = client.start_set("NO_SUCH_PARAM", ParamType::Int32, 1, 100 * ms, 2000 * ms);
    if (!unknown.has_value()) {
        FAIL() << "expected immediate rejection for unknown parameter";
    }
    const ParamSetResult& unknown_result = *unknown;
    EXPECT_EQ(unknown_result.outcome, ParamSetOutcome::Refused);
    EXPECT_EQ(unknown_result.reason, "unknown parameter name");
    EXPECT_TRUE(sent.empty());

    // OutOfRange from MCU.
    EXPECT_FALSE(client.start_set("COM_TEST_FLT", ParamType::Float, std::bit_cast<std::uint32_t>(999.0F), 100 * ms,
                                  2000 * ms)
                     .has_value());
    EXPECT_TRUE(client.on_frame(make_param_reject(vk::msg::ParamResult::OutOfRange, "COM_TEST_FLT"), 110 * ms));
    auto res = client.take_set_result();
    if (!res.has_value()) {
        FAIL() << "missing out-of-range result";
    }
    const ParamSetResult out_of_range = *res;
    EXPECT_EQ(out_of_range.outcome, ParamSetOutcome::Refused);
    EXPECT_EQ(out_of_range.reason, "out of range");

    // LockedWhileArmed from MCU.
    EXPECT_FALSE(client.start_set("COM_TEST_INT", ParamType::Int32, 5, 200 * ms, 2000 * ms).has_value());
    EXPECT_TRUE(client.on_frame(make_param_reject(vk::msg::ParamResult::LockedWhileArmed, "COM_TEST_INT"), 210 * ms));
    res = client.take_set_result();
    if (!res.has_value()) {
        FAIL() << "missing locked-while-armed result";
    }
    const ParamSetResult locked = *res;
    EXPECT_EQ(locked.outcome, ParamSetOutcome::Refused);
    EXPECT_EQ(locked.reason, "locked while armed");

    // Timeout when MCU does not reply.
    EXPECT_FALSE(client.start_set("COM_TEST_INT", ParamType::Int32, 6, 300 * ms, 500 * ms).has_value());
    client.poll(800 * ms);
    res = client.take_set_result();
    if (!res.has_value()) {
        FAIL() << "missing timeout result";
    }
    const ParamSetResult timed_out = *res;
    EXPECT_EQ(timed_out.outcome, ParamSetOutcome::TimedOut);
}

TEST_F(ParamClientTest, ResyncsOnParameterUpdateWithoutEchoLoop)
{
    seed_two_params();

    std::vector<ParamEntry> updates;
    client.events.on_param_updated = [&](const ParamEntry& entry) { updates.push_back(entry); };

    // Unknown hash is ignored.
    client.on_parameter_update(0xDEADBEEFU, 100 * ms);
    EXPECT_TRUE(sent.empty());

    // Known hash triggers ParamGet, and ParamValue fires on_param_updated without sending ParamSet.
    client.on_parameter_update(param_hash("COM_TEST_FLT"), 100 * ms);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent[0].type, FrameType::ParamGet);
    sent.clear();

    EXPECT_TRUE(client.on_frame(
        make_param_value(1, 2, ParamType::Float, std::bit_cast<std::uint32_t>(3.25F), 0, "COM_TEST_FLT"), 110 * ms));
    ASSERT_EQ(updates.size(), 1U);
    EXPECT_EQ(updates[0].name, "COM_TEST_FLT");
    EXPECT_FLOAT_EQ(updates[0].as_float(), 3.25F);
    EXPECT_TRUE(sent.empty());
}

}  // namespace
}  // namespace vk::bridge

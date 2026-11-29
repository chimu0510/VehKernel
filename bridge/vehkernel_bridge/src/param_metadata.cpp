// SPDX-License-Identifier: GPL-3.0-or-later
// Lightweight JSON parser for params.json (ADR-0012, spec 0019).
#include <vehkernel_bridge/param_metadata.hpp>

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <utility>
#include <variant>

namespace vk::bridge {
namespace {

struct JsonValue;
using JsonArray = std::vector<JsonValue>;
using JsonObject = std::unordered_map<std::string, JsonValue>;

struct JsonValue {
    std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject> data;

    [[nodiscard]] bool is_null() const { return std::holds_alternative<std::nullptr_t>(data); }
    [[nodiscard]] const bool* as_bool() const { return std::get_if<bool>(&data); }
    [[nodiscard]] const double* as_number() const { return std::get_if<double>(&data); }
    [[nodiscard]] const std::string* as_string() const { return std::get_if<std::string>(&data); }
    [[nodiscard]] const JsonArray* as_array() const { return std::get_if<JsonArray>(&data); }
    [[nodiscard]] const JsonObject* as_object() const { return std::get_if<JsonObject>(&data); }
};

class JsonParser {
public:
    explicit JsonParser(std::string_view input) : in_(input) {}

    [[nodiscard]] std::optional<JsonValue> parse(std::string& error)
    {
        skip_ws();
        std::optional<JsonValue> value = parse_value(error);
        if (!value.has_value()) {
            return std::nullopt;
        }
        skip_ws();
        if (pos_ != in_.size()) {
            error = "unexpected trailing characters in JSON";
            return std::nullopt;
        }
        return value;
    }

private:
    void skip_ws()
    {
        while (pos_ < in_.size() && std::isspace(static_cast<unsigned char>(in_[pos_])) != 0) {
            ++pos_;
        }
    }

    [[nodiscard]] bool consume(char ch)
    {
        if (pos_ < in_.size() && in_[pos_] == ch) {
            ++pos_;
            return true;
        }
        return false;
    }

    [[nodiscard]] std::optional<JsonValue> parse_value(std::string& error)
    {
        skip_ws();
        if (pos_ >= in_.size()) {
            error = "unexpected end of JSON";
            return std::nullopt;
        }
        const char ch = in_[pos_];
        if (ch == '{') {
            return parse_object(error);
        }
        if (ch == '[') {
            return parse_array(error);
        }
        if (ch == '"') {
            std::optional<std::string> str = parse_string(error);
            if (!str.has_value()) {
                return std::nullopt;
            }
            return JsonValue{std::move(*str)};
        }
        if (ch == 't' && in_.substr(pos_, 4) == "true") {
            pos_ += 4;
            return JsonValue{true};
        }
        if (ch == 'f' && in_.substr(pos_, 5) == "false") {
            pos_ += 5;
            return JsonValue{false};
        }
        if (ch == 'n' && in_.substr(pos_, 4) == "null") {
            pos_ += 4;
            return JsonValue{nullptr};
        }
        if (ch == '-' || std::isdigit(static_cast<unsigned char>(ch)) != 0) {
            return parse_number(error);
        }
        error = std::string("unexpected character '") + ch + "' in JSON";
        return std::nullopt;
    }

    [[nodiscard]] std::optional<std::string> parse_string(std::string& error)
    {
        if (!consume('"')) {
            error = "expected '\"'";
            return std::nullopt;
        }
        std::string out;
        while (pos_ < in_.size()) {
            const char ch = in_[pos_++];
            if (ch == '"') {
                return out;
            }
            if (ch == '\\') {
                if (pos_ >= in_.size()) {
                    error = "unterminated escape sequence in JSON string";
                    return std::nullopt;
                }
                const char esc = in_[pos_++];
                switch (esc) {
                case '"':
                case '\\':
                case '/':
                    out.push_back(esc);
                    break;
                case 'b':
                    out.push_back('\b');
                    break;
                case 'f':
                    out.push_back('\f');
                    break;
                case 'n':
                    out.push_back('\n');
                    break;
                case 'r':
                    out.push_back('\r');
                    break;
                case 't':
                    out.push_back('\t');
                    break;
                case 'u': {
                    if (pos_ + 4 > in_.size()) {
                        error = "invalid unicode escape in JSON string";
                        return std::nullopt;
                    }
                    std::uint32_t cp = 0;
                    const auto [ptr, ec] = std::from_chars(in_.data() + pos_, in_.data() + pos_ + 4, cp, 16);
                    if (ec != std::errc{} || ptr != in_.data() + pos_ + 4) {
                        error = "invalid hex digits in unicode escape";
                        return std::nullopt;
                    }
                    pos_ += 4;
                    if (cp < 0x80U) {
                        out.push_back(static_cast<char>(cp));
                    } else if (cp < 0x800U) {
                        out.push_back(static_cast<char>(0xC0U | (cp >> 6U)));
                        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
                    } else {
                        out.push_back(static_cast<char>(0xE0U | (cp >> 12U)));
                        out.push_back(static_cast<char>(0x80U | ((cp >> 6U) & 0x3FU)));
                        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
                    }
                    break;
                }
                default:
                    error = "unknown escape sequence in JSON string";
                    return std::nullopt;
                }
            } else {
                out.push_back(ch);
            }
        }
        error = "unterminated JSON string";
        return std::nullopt;
    }

    [[nodiscard]] std::optional<JsonValue> parse_number(std::string& error)
    {
        const std::size_t start = pos_;
        if (in_[pos_] == '-') {
            ++pos_;
        }
        if (pos_ >= in_.size() || std::isdigit(static_cast<unsigned char>(in_[pos_])) == 0) {
            error = "invalid number in JSON";
            return std::nullopt;
        }
        while (pos_ < in_.size() && std::isdigit(static_cast<unsigned char>(in_[pos_])) != 0) {
            ++pos_;
        }
        if (pos_ < in_.size() && in_[pos_] == '.') {
            ++pos_;
            if (pos_ >= in_.size() || std::isdigit(static_cast<unsigned char>(in_[pos_])) == 0) {
                error = "invalid fraction in JSON number";
                return std::nullopt;
            }
            while (pos_ < in_.size() && std::isdigit(static_cast<unsigned char>(in_[pos_])) != 0) {
                ++pos_;
            }
        }
        if (pos_ < in_.size() && (in_[pos_] == 'e' || in_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < in_.size() && (in_[pos_] == '+' || in_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= in_.size() || std::isdigit(static_cast<unsigned char>(in_[pos_])) == 0) {
                error = "invalid exponent in JSON number";
                return std::nullopt;
            }
            while (pos_ < in_.size() && std::isdigit(static_cast<unsigned char>(in_[pos_])) != 0) {
                ++pos_;
            }
        }
        const std::string token(in_.substr(start, pos_ - start));
        char* end_ptr = nullptr;
        const double val = std::strtod(token.c_str(), &end_ptr);
        if (end_ptr != token.c_str() + token.size() || !std::isfinite(val)) {
            error = "number out of range in JSON";
            return std::nullopt;
        }
        return JsonValue{val};
    }

    [[nodiscard]] std::optional<JsonValue> parse_array(std::string& error)
    {
        if (!consume('[')) {
            error = "expected '['";
            return std::nullopt;
        }
        JsonArray items;
        skip_ws();
        if (consume(']')) {
            return JsonValue{std::move(items)};
        }
        while (true) {
            std::optional<JsonValue> elem = parse_value(error);
            if (!elem.has_value()) {
                return std::nullopt;
            }
            items.emplace_back(std::move(*elem));
            skip_ws();
            if (consume(']')) {
                return JsonValue{std::move(items)};
            }
            if (!consume(',')) {
                error = "expected ',' or ']' in JSON array";
                return std::nullopt;
            }
        }
    }

    [[nodiscard]] std::optional<JsonValue> parse_object(std::string& error)
    {
        if (!consume('{')) {
            error = "expected '{'";
            return std::nullopt;
        }
        JsonObject obj;
        skip_ws();
        if (consume('}')) {
            return JsonValue{std::move(obj)};
        }
        while (true) {
            skip_ws();
            std::optional<std::string> key = parse_string(error);
            if (!key.has_value()) {
                return std::nullopt;
            }
            skip_ws();
            if (!consume(':')) {
                error = "expected ':' in JSON object";
                return std::nullopt;
            }
            std::optional<JsonValue> val = parse_value(error);
            if (!val.has_value()) {
                return std::nullopt;
            }
            obj.insert_or_assign(std::move(*key), std::move(*val));
            skip_ws();
            if (consume('}')) {
                return JsonValue{std::move(obj)};
            }
            if (!consume(',')) {
                error = "expected ',' or '}' in JSON object";
                return std::nullopt;
            }
        }
    }

    std::string_view in_;
    std::size_t pos_ = 0;
};

const JsonValue* find_field(const JsonObject& obj, const char* key)
{
    const auto it = obj.find(key);
    return it == obj.end() ? nullptr : &it->second;
}

bool parse_hex_u64(std::string_view text, std::uint64_t& out)
{
    if (text.size() > 2 && text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        text.remove_prefix(2);
    }
    if (text.empty()) {
        return false;
    }
    const auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), out, 16);
    return ec == std::errc{} && ptr == text.data() + text.size();
}

std::optional<std::int32_t> to_int32(double value)
{
    if (!std::isfinite(value) || value < static_cast<double>(std::numeric_limits<std::int32_t>::min()) ||
        value > static_cast<double>(std::numeric_limits<std::int32_t>::max())) {
        return std::nullopt;
    }
    return static_cast<std::int32_t>(value);
}

std::optional<ParamMeta> parse_entry(const JsonObject& obj, std::string& error)
{
    ParamMeta meta;
    const JsonValue* name_val = find_field(obj, "name");
    if (name_val == nullptr || name_val->as_string() == nullptr || name_val->as_string()->empty()) {
        error = "parameter entry missing non-empty 'name'";
        return std::nullopt;
    }
    meta.name = *name_val->as_string();

    if (const JsonValue* hash_val = find_field(obj, "hash"); hash_val != nullptr && hash_val->as_number() != nullptr) {
        meta.hash = static_cast<std::uint32_t>(*hash_val->as_number());
    }

    const JsonValue* type_val = find_field(obj, "type");
    if (type_val == nullptr || type_val->as_string() == nullptr) {
        error = meta.name + ": missing 'type'";
        return std::nullopt;
    }
    if (*type_val->as_string() == "INT32") {
        meta.type = ParamType::Int32;
    } else if (*type_val->as_string() == "FLOAT") {
        meta.type = ParamType::Float;
    } else {
        error = meta.name + ": unknown type '" + *type_val->as_string() + "'";
        return std::nullopt;
    }

    if (const JsonValue* def_val = find_field(obj, "default"); def_val != nullptr && def_val->as_number() != nullptr) {
        if (meta.type == ParamType::Int32) {
            meta.default_int = to_int32(*def_val->as_number()).value_or(0);
        } else {
            meta.default_float = static_cast<float>(*def_val->as_number());
        }
    }

    const JsonValue* min_val = find_field(obj, "min");
    const JsonValue* max_val = find_field(obj, "max");
    if (min_val != nullptr && max_val != nullptr && !min_val->is_null() && !max_val->is_null() &&
        min_val->as_number() != nullptr && max_val->as_number() != nullptr) {
        if (meta.type == ParamType::Int32) {
            const auto min_i = to_int32(*min_val->as_number());
            const auto max_i = to_int32(*max_val->as_number());
            if (min_i.has_value() && max_i.has_value() && *min_i <= *max_i) {
                meta.has_range = true;
                meta.min_int = *min_i;
                meta.max_int = *max_i;
            }
        } else {
            const float min_f = static_cast<float>(*min_val->as_number());
            const float max_f = static_cast<float>(*max_val->as_number());
            if (std::isfinite(min_f) && std::isfinite(max_f) && min_f <= max_f) {
                meta.has_range = true;
                meta.min_float = min_f;
                meta.max_float = max_f;
            }
        }
    }

    if (const JsonValue* unit_val = find_field(obj, "unit"); unit_val != nullptr && unit_val->as_string() != nullptr) {
        meta.unit = *unit_val->as_string();
    }
    if (const JsonValue* desc_val = find_field(obj, "description");
        desc_val != nullptr && desc_val->as_string() != nullptr) {
        meta.description = *desc_val->as_string();
    }
    if (const JsonValue* reboot_val = find_field(obj, "reboot_required");
        reboot_val != nullptr && reboot_val->as_bool() != nullptr) {
        meta.reboot_required = *reboot_val->as_bool();
    }
    if (const JsonValue* locked_val = find_field(obj, "locked_when_armed");
        locked_val != nullptr && locked_val->as_bool() != nullptr) {
        meta.locked_when_armed = *locked_val->as_bool();
    }

    if (const JsonValue* values_val = find_field(obj, "values");
        values_val != nullptr && values_val->as_array() != nullptr) {
        for (const JsonValue& item : *values_val->as_array()) {
            const JsonObject* item_obj = item.as_object();
            if (item_obj == nullptr) {
                continue;
            }
            const JsonValue* v_name = find_field(*item_obj, "name");
            const JsonValue* v_num = find_field(*item_obj, "value");
            if (v_name != nullptr && v_name->as_string() != nullptr && v_num != nullptr &&
                v_num->as_number() != nullptr) {
                if (const auto iv = to_int32(*v_num->as_number()); iv.has_value()) {
                    meta.values.push_back(ParamEnumValue{.name = *v_name->as_string(), .value = *iv});
                }
            }
        }
    }

    if (const JsonValue* bits_val = find_field(obj, "bits"); bits_val != nullptr && bits_val->as_array() != nullptr) {
        for (const JsonValue& item : *bits_val->as_array()) {
            const JsonObject* item_obj = item.as_object();
            if (item_obj == nullptr) {
                continue;
            }
            const JsonValue* b_name = find_field(*item_obj, "name");
            const JsonValue* b_num = find_field(*item_obj, "bit");
            if (b_name != nullptr && b_name->as_string() != nullptr && b_num != nullptr &&
                b_num->as_number() != nullptr) {
                const auto bit_num = to_int32(*b_num->as_number());
                if (bit_num.has_value() && *bit_num >= 0 && *bit_num <= 31) {
                    meta.bits.push_back(
                        ParamBit{.name = *b_name->as_string(), .bit = static_cast<std::uint8_t>(*bit_num)});
                }
            }
        }
    }

    return meta;
}

}  // namespace

const ParamMeta* ParamMetadataSet::find(std::string_view name) const
{
    const auto it = by_name.find(std::string(name));
    return it == by_name.end() ? nullptr : &it->second;
}

std::optional<ParamMetadataSet> parse_param_metadata(std::string_view json, std::string& error)
{
    JsonParser parser(json);
    const std::optional<JsonValue> root = parser.parse(error);
    if (!root.has_value()) {
        return std::nullopt;
    }
    const JsonObject* root_obj = root->as_object();
    if (root_obj == nullptr) {
        error = "params.json root must be an object";
        return std::nullopt;
    }

    ParamMetadataSet result;
    if (const JsonValue* hash_val = find_field(*root_obj, "set_hash");
        hash_val != nullptr && hash_val->as_string() != nullptr) {
        if (!parse_hex_u64(*hash_val->as_string(), result.set_hash)) {
            error = "invalid 'set_hash' in params.json";
            return std::nullopt;
        }
    }

    const JsonValue* params_val = find_field(*root_obj, "parameters");
    if (params_val == nullptr || params_val->as_array() == nullptr) {
        error = "params.json missing 'parameters' array";
        return std::nullopt;
    }

    for (const JsonValue& item : *params_val->as_array()) {
        const JsonObject* obj = item.as_object();
        if (obj == nullptr) {
            error = "parameter entry in params.json must be an object";
            return std::nullopt;
        }
        std::optional<ParamMeta> meta = parse_entry(*obj, error);
        if (!meta.has_value()) {
            return std::nullopt;
        }
        result.by_name.insert_or_assign(meta->name, std::move(*meta));
    }

    return result;
}

std::optional<ParamMetadataSet> load_param_metadata(const std::string& path, std::string& error)
{
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        error = "cannot open parameter metadata file: " + path;
        return std::nullopt;
    }
    std::ostringstream contents;
    contents << file.rdbuf();
    if (!file.good() && !file.eof()) {
        error = "failed reading parameter metadata file: " + path;
        return std::nullopt;
    }
    return parse_param_metadata(contents.str(), error);
}

}  // namespace vk::bridge

// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include "../symmetric_key.h"
#include <array>
#include <cstring>
#include <span>
#include <string_view>

namespace webui
{
inline constexpr size_t key_limit = 4;
inline constexpr size_t key_size = 32;

struct KeyRing
{
    std::array<symmetric_key_t, key_limit> keys{};
    uint8_t count = 0;

    bool operator==(const KeyRing &other) const
    {
        if (count != other.count)
            return false;
        for (size_t i = 0; i < count; ++i)
        {
            if (keys[i].key_id != other.keys[i].key_id ||
                std::memcmp(keys[i].key_value, other.keys[i].key_value, key_size) != 0)
                return false;
        }
        return true;
    }
    std::span<const symmetric_key_t> entries() const { return {keys.data(), count}; }

    const symmetric_key_t *find(uint32_t id) const
    {
        for (const auto &key : entries())
            if (key.key_id == id)
                return &key;
        return nullptr;
    }

    bool add(uint32_t id, std::string_view value)
    {
        if (count >= key_limit || id == 0 || value.size() != key_size || find(id) != nullptr)
            return false;
        for (char c : value)
            if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
                return false;
        auto &key = keys[count++];
        key.key_id = id;
        std::memcpy(key.key_value, value.data(), value.size());
        return true;
    }
};

struct KeySettings
{
    KeyRing ntp;
    KeyRing ptp;
    uint32_t ptp_active = 0;

    bool operator==(const KeySettings &) const = default;
};

inline bool parse_key_id(std::string_view text, uint32_t &id)
{
    if (text.empty() || text.size() > 10)
        return false;
    uint64_t value = 0;
    for (char c : text)
    {
        if (c < '0' || c > '9')
            return false;
        value = value * 10 + (c - '0');
    }
    if (value > UINT32_MAX)
        return false;
    id = static_cast<uint32_t>(value);
    return true;
}

// Empty values retain by ID; new@old: renames a retained key without disclosing its value.
inline bool replace_keys(std::string_view proposal, const KeyRing &previous, KeyRing &next, uint32_t max_id,
                         bool allow_rename = false)
{
    next = {};
    while (!proposal.empty())
    {
        const auto separator = proposal.find(',');
        const auto entry = proposal.substr(0, separator);
        const auto colon = entry.find(':');
        uint32_t id = 0;
        const auto identity = entry.substr(0, colon);
        const auto retain = identity.find('@');
        if (colon == entry.npos || !parse_key_id(identity.substr(0, retain), id) || id == 0 || id > max_id)
            return false;
        auto value = entry.substr(colon + 1);
        uint32_t previous_id = id;
        if (retain != identity.npos &&
            (!allow_rename || !value.empty() || !parse_key_id(identity.substr(retain + 1), previous_id) ||
             previous_id == 0 || previous_id > max_id))
            return false;
        if (value.empty())
        {
            const auto *retained = previous.find(previous_id);
            if (retained == nullptr)
                return false;
            value = {retained->key_value, key_size};
        }
        if (!next.add(id, value))
            return false;
        if (separator == proposal.npos)
            return true;
        proposal.remove_prefix(separator + 1);
        if (proposal.empty())
            return false;
    }
    return true;
}

inline const char *validate_keys(const KeySettings &keys, bool ntp_required, bool ptp_required)
{
    if (ntp_required && keys.ntp.count == 0)
        return "Required NTP authentication needs at least one key.";
    if (ptp_required && keys.ptp.count == 0)
        return "Required PTP authentication needs at least one key.";
    if (keys.ptp.count == 0 ? keys.ptp_active != 0 : keys.ptp.find(keys.ptp_active) == nullptr)
        return "Choose an active PTP key ID from the ring, or zero when it is empty.";
    return nullptr;
}

const KeySettings &effective_keys();
uint32_t effective_ptp_active_key();
void publish_ptp_active_key(uint32_t id);
}

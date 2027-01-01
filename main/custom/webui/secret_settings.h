// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstring>
#include <string_view>

namespace webui
{
    enum class SecretField
    {
        mqtt_username,
        mqtt_password,
        ote_password
    };
    inline constexpr size_t secret_value_limit = 127;
    inline constexpr size_t secret_field_count = 3;

    struct SecretSetting
    {
        const char *id;
        const char *label;
        const char *group;
        SecretField field;
    };

    inline constexpr SecretSetting secret_fields[] = {
        {"MQTTUsername", "Broker Username", "MQTT", SecretField::mqtt_username},
        {"MQTTPassword", "Broker Password", "MQTT", SecretField::mqtt_password},
        {"OTEPassword", "OTE Password", "OTE Updates", SecretField::ote_password},
    };

    struct SecretSettings
    {
        std::array<std::array<char, secret_value_limit + 1>, secret_field_count> values{};

        const char *get(SecretField field) const { return values[static_cast<size_t>(field)].data(); }
        bool operator==(const SecretSettings &) const = default;
    };

    inline bool assign_secret(SecretSettings &settings, SecretField field, std::string_view value)
    {
        if (value.size() > secret_value_limit)
            return false;
        const unsigned char minimum = field == SecretField::ote_password ? 0x21 : 0x20;
        for (unsigned char character : value)
            if (character < minimum || character > 0x7e)
                return false;
        auto &output = settings.values[static_cast<size_t>(field)];
        output.fill('\0');
        if (!value.empty())
            std::memcpy(output.data(), value.data(), value.size());
        return true;
    }

    const char *effective_secret(SecretField field);

    struct OteSettings
    {
        std::array<char, secret_value_limit + 1> password{};
        bool enabled = false;
        bool operator==(const OteSettings &) const = default;
    };

    void ote_settings_snapshot(OteSettings &out);
}

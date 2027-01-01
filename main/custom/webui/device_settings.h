// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include "network_settings.h"
#include "secret_settings.h"

namespace webui
{
struct DeviceSettings
{
    std::array<char, 50> mqtt_broker{};
    std::array<char, 121> mqtt_topic{};
    std::array<char, 18> lcd_title{};
    uint16_t mqtt_port = 1883;
    bool mqtt_retain = true;

    bool operator==(const DeviceSettings &) const = default;
};

struct DeviceTextField
{
    const char *id;
    size_t min_length;
    std::span<char> (*value)(DeviceSettings &);
    std::span<const char> (*read)(const DeviceSettings &);
};

template <auto Member>
constexpr DeviceTextField device_text_field(const char *id, size_t min_length)
{
    return {id, min_length, [](DeviceSettings &settings) -> std::span<char> { return settings.*Member; },
        [](const DeviceSettings &settings) -> std::span<const char> { return settings.*Member; }};
}

inline constexpr auto mqtt_broker_field = device_text_field<&DeviceSettings::mqtt_broker>("MQTTServerIPAddress", 0);
inline constexpr auto mqtt_topic_field = device_text_field<&DeviceSettings::mqtt_topic>("MQTTTopic", 0);
inline constexpr auto lcd_title_field = device_text_field<&DeviceSettings::lcd_title>("lcdTopLineTitle", 1);
inline constexpr std::array device_text_fields{mqtt_broker_field, mqtt_topic_field, lcd_title_field};

inline bool assign_device_text(DeviceSettings &settings, const DeviceTextField &field, std::string_view value)
{
    auto destination = field.value(settings);
    if (value.size() < field.min_length || value.size() >= destination.size())
        return false;
    for (const unsigned char c : value)
        if (c < 0x20 || c > 0x7e || (field.value == mqtt_topic_field.value && (c == '+' || c == '#')))
            return false;
    for (size_t i = 0; i < value.size(); ++i)
        destination[i] = value[i];
    for (size_t i = value.size(); i < destination.size(); ++i)
        destination[i] = '\0';
    return true;
}

template <typename ParseIpv6>
bool valid_mqtt_broker(std::string_view value, const ParseIpv6 &parse_ipv6)
{
    if (value.empty())
        return true;
    if (value.front() == '[' && value.back() == ']')
        return parse_ipv6(value.substr(1, value.size() - 2));
    if (value.find_first_not_of("0123456789.") == std::string_view::npos)
    {
        char text[16]{};
        if (value.size() >= sizeof(text))
            return false;
        value.copy(text, value.size());
        uint32_t address = 0;
        return parse_ipv4(text, address) && address != 0 && address < 0xe0000000U;
    }
    if (value.back() == '.')
        value.remove_suffix(1);
    for (;;)
    {
        const auto dot = value.find('.');
        const auto label = value.substr(0, dot);
        if (label.empty() || label.front() == '-' || label.back() == '-')
            return false;
        for (const char c : label)
            if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-'))
                return false;
        if (dot == std::string_view::npos)
            return true;
        value.remove_prefix(dot + 1);
    }
}

const DeviceSettings *effective_mqtt();
struct MqttSettings
{
    DeviceSettings device;
    SecretSettings secrets;
    uint32_t report_seconds = 900;
    uint32_t qos = 1;
    uint32_t ntp_client_limit = 256;
    uint32_t generation = 0;
    uint16_t features = 0;

    bool operator==(const MqttSettings &) const = default;
};
bool mqtt_settings_snapshot(MqttSettings &out);
// Copies the running LCD top-line title (live; at most 17 characters) into out.
void copy_lcd_title(std::array<char, 18> &out);
bool effective_lcd_centre_display();
bool effective_show_date_before_time();
}

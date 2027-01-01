// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstdint>

namespace mqtt_runtime
{
struct Settings
{
    std::array<char, 50> broker{};
    std::array<char, 121> topic{};
    std::array<char, 128> username{};
    std::array<char, 128> password{};
    uint32_t generation = 0;
    uint32_t report_seconds = 60;
    uint32_t ntp_client_limit = 1;
    uint16_t port = 1883;
    uint8_t qos = 0;
    bool enabled = false;
    bool retain = true;
    bool clients = false;
    bool memory = false;
    bool historical = false;
    bool distinguish_authenticated = false;

    bool connection_differs(const Settings &other) const
    {
        return broker != other.broker || topic != other.topic ||
               username != other.username || password != other.password ||
               port != other.port || qos != other.qos;
    }

    bool destination_differs(const Settings &other) const
    {
        return broker != other.broker || topic != other.topic || port != other.port;
    }
};
}

namespace webui
{
void set_mqtt_ready(bool ready);
}

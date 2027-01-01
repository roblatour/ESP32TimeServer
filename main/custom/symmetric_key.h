// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <cstdint>

struct symmetric_key_t
{
    uint32_t key_id;
    char key_value[33];
};

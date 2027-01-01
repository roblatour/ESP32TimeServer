// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// MQTT JSON report snapshot and rendering.
#pragma once

#include <atomic>

bool mqtt_build_report_alloc(char **payload, size_t *payload_length);

void mqtt_publish_final_report();

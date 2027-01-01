// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// System services: NVS initialization, controlled restart, delayed PSRAM start and OTA image confirmation.
#pragma once

#include <atomic>

static constexpr uint32_t MQTT_RESTART_PUBLISH_TIMEOUT_MS = 1000;
inline constexpr char restart_NVS_NAMESPACE[] = "restart_evt";
inline constexpr char restart_NVS_KEY_PENDING[] = "pending";
bool initialize_nvs_storage();

bool parse_mac_id_string(const char *text, uint8_t mac[6]);

void restart_deadline_callback(void *);

void controlled_restart(const char *reason);

void initialize_delayed_psram();

void confirm_ota_image_is_good();

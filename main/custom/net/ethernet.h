// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Ethernet driver, PHY, MAC address, event handlers and startup readiness.
#pragma once

#include <atomic>
#include "custom/ntp_cache.h"
#include "custom/native_ote.h"
#include "esp_eth_clock.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_netif.h"

extern esp_eth_handle_t s_eth_handle;
extern esp_netif_t *s_eth_netif;
static constexpr EventBits_t ETH_CONNECTED_BIT = BIT0;
static constexpr EventBits_t ETH_GOT_IP_BIT = BIT1;
static constexpr EventBits_t ETH_GOT_IP6_BIT = BIT2;
static constexpr EventBits_t ETH_GOT_ROUTABLE_IP6_BIT = BIT3;
extern EventGroupHandle_t s_net_event_group;
extern std::atomic<uint32_t> s_eth_byte_time_ns;
extern std::atomic<bool> s_ethernet_connected;
extern std::atomic<bool> s_ipv4_ever_acquired;
extern std::atomic<int64_t> s_last_physical_link_down_us;
extern std::atomic<bool> s_ethernet_recovery_in_progress;
extern std::atomic<uint32_t> s_ethernet_rx_frames;
extern std::atomic<bool> s_startup_network_gate_met;
esp_err_t read_active_ethernet_mac(uint8_t mac[6]);

void format_mac_address(const uint8_t mac[6], char *text, size_t text_size);

esp_err_t log_active_ethernet_mac();

bool start_ethernet_setup_task(TaskHandle_t startup_task);

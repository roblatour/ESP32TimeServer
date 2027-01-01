// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Periodic health check.
#include "custom/app/health.h"
#include "custom/core/sync_state.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "custom/health_check.h"
#include "esp_log.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

#if STARTUP_HEALTH_TEST_ENABLED
const startup_health_context_t s_startup_health_context{
    get_current_time_in_ntp64_format,
    read_ntp_timestamp,
    write_ntp_timestamp,
    []()
    {
        const network_address_snapshot_t addresses = get_network_address_snapshot();
        startup_health_addresses_t result{};
        memcpy(result.ipv4, addresses.ipv4, sizeof(result.ipv4));
        memcpy(result.ipv6, addresses.ipv6, sizeof(result.ipv6));
        return result;
    },
    []()
    {
        const EventBits_t ready = xEventGroupGetBits(s_net_event_group);
        return (ready & ETH_CONNECTED_BIT) != 0 && has_usable_network_address(ready);
    },
    []()
    {
        return s_time_has_been_set.load(std::memory_order_acquire) &&
               s_pps_discipline_active.load(std::memory_order_acquire);
    },
    []()
    { return esp_netif_get_netif_impl_index(s_eth_netif); },
    s_mqtt_ntp_event_queue,
    s_mqtt_stats_mutex,
    MQTT_QUEUED_PUBLISH_DELAY_MS,
    s_ntp_telemetry_events_dropped,
    s_mqtt_client_table_overflown,
    s_ntp_authenticated_valid_requests,
    s_ntp_unauthenticated_valid_requests,
    s_ntp_authenticated_invalid_requests,
    s_ntp_valid_requests,
    s_ntp_invalid_requests,
    s_ntp_responses_synchronized_and_disciplined,
    s_ntp_responses,
    [](const char *address_text, sa_family_t address_family, uint32_t expected_requests)
    {
        if (expected_requests == 0)
            return true;
        uint8_t expected_address[sizeof(struct in6_addr)] = {};
        const int address_size = address_family == AF_INET ? sizeof(struct in_addr) : sizeof(struct in6_addr);
        if (inet_pton(address_family, address_text, expected_address) != 1)
            return false;
        for (size_t index = 0; index < s_mqtt_client_count; ++index)
        {
            if (s_mqtt_clients[index].address_family == address_family &&
                memcmp(s_mqtt_clients[index].address, expected_address, address_size) == 0)
                return s_mqtt_clients[index].requests >= expected_requests;
        }
        return false;
    },
};

#endif
void perform_health_check()
{
#if STARTUP_HEALTH_TEST_ENABLED
    start_startup_health_check();
    if (ptpL2ServerEnabled || ptpL3ServerEnabled)
        report_startup_health_ntp_readiness(s_ptp_clock_ready.load(std::memory_order_acquire) &&
                                            (!ptpL2ServerEnabled || s_ptp_l2_worker_ready.load(std::memory_order_acquire)) &&
                                            (!ptpL3ServerEnabled || s_ptp_l3_udp_worker_ready.load(std::memory_order_acquire)));
    if (!ntpServerEnabled)
    {
        report_startup_health_check_header();
        ESP_LOGI(TAG, "NTP startup check skipped: NTP is disabled");
        return;
    }
    if (xTaskCreatePinnedToCore(startup_health_test_task, "startup_health", Startup_Health_Test_Task_Stack_Size,
                                xTaskGetCurrentTaskHandle(), 5, nullptr, tskNO_AFFINITY) != pdPASS)
    {
        report_startup_health_check_header();
        ESP_LOGE(TAG, "Health Check could not start");
    }
    else
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#endif
}

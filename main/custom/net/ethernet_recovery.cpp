// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Ethernet transport fault detection and recovery.
#include "custom/net/ethernet_recovery.h"
#include "custom/core/sync_state.h"
#include "custom/core/system.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_clock.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include "custom/determine_stack_sizes.h"
#include "custom/ptp_l3_udp.h"
#include "custom/webui/network_settings.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

std::atomic<ntp_transport_health_t> s_ntp_transport_health{ntp_transport_health_t::idle};

static constexpr uint32_t ETHERNET_RECOVERY_DELAY_MS = 100;

static constexpr uint32_t ETHERNET_RECOVERY_STOP_TIMEOUT_MS = 1000;

static constexpr uint32_t ETHERNET_RECOVERY_IP_TIMEOUT_MS = 10000;

// Preempt the default EMAC RX task (15) without blocking its receive callback.
static constexpr uint32_t ETHERNET_RECOVERY_TASK_PRIORITY = 16;

static constexpr uint32_t ETHERNET_RECOVERY_TIMEOUT_MS = 45000;

static constexpr int64_t NTP_TRANSPORT_STALL_TIMEOUT_US = 35000000LL;

enum class ethernet_recovery_result_t : uint8_t
{
    recovered,
    retry_later,
    link_unavailable,
    no_ip,
    receive_unavailable,
    driver_failed,
    timestamp_failed
};

enum class physical_link_status_t : uint8_t
{
    up,
    down,
    unknown
};

static physical_link_status_t physical_ethernet_link_status()
{
    uint32_t status = 0;
    esp_eth_phy_reg_rw_data_t reg{1, &status}; // IEEE 802.3 Basic Status Register
    // Link status is latch-low: the second read reports the current physical link.
    if (s_eth_handle == nullptr ||
        esp_eth_ioctl(s_eth_handle, ETH_CMD_READ_PHY_REG, &reg) != ESP_OK ||
        esp_eth_ioctl(s_eth_handle, ETH_CMD_READ_PHY_REG, &reg) != ESP_OK ||
        status == 0 || status == 0xFFFF)
    {
        ESP_LOGE(TAG, "Unable to read Ethernet PHY link status");
        return physical_link_status_t::unknown;
    }
    return (status & (1U << 2)) != 0 ? physical_link_status_t::up : physical_link_status_t::down;
}

static ethernet_recovery_result_t restart_ethernet_transport()
{
    const esp_eth_handle_t handle = s_eth_handle;
    if (handle == nullptr || s_hardware_ntp_transmit_mutex == nullptr ||
        xSemaphoreTake(s_hardware_ntp_transmit_mutex, pdMS_TO_TICKS(ETHERNET_RECOVERY_STOP_TIMEOUT_MS)) != pdTRUE)
        return ethernet_recovery_result_t::retry_later;

    s_ethernet_recovery_in_progress.store(true, std::memory_order_release);
    ptp_invalidate_service();
    s_hardware_ntp_accepting.store(false, std::memory_order_release);
    esp_err_t result = esp_eth_stop(handle);
    xSemaphoreGive(s_hardware_ntp_transmit_mutex);
    if (result != ESP_OK)
    {
        s_hardware_ntp_accepting.store(true, std::memory_order_release);
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::driver_failed;
    }

    xEventGroupClearBits(s_net_event_group, ETH_CONNECTED_BIT | ETH_GOT_IP_BIT | ETH_GOT_IP6_BIT | ETH_GOT_ROUTABLE_IP6_BIT);
    vTaskDelay(pdMS_TO_TICKS(ETHERNET_RECOVERY_DELAY_MS));
    const uint32_t rx_before_recovery = s_ethernet_rx_frames.load(std::memory_order_relaxed);
    result = esp_eth_start(handle);
    if (result != ESP_OK)
    {
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::driver_failed;
    }
    result = log_active_ethernet_mac();
    if (result != ESP_OK)
    {
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::driver_failed;
    }

    esp_eth_mac_t *mac = nullptr;
    const eth_mac_ptp_config_t ptp_config = ETH_MAC_ESP_PTP_DEFAULT_CONFIG();
    if (xSemaphoreTake(s_time_mutex, pdMS_TO_TICKS(ETHERNET_RECOVERY_STOP_TIMEOUT_MS)) != pdTRUE)
    {
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::timestamp_failed;
    }
    s_ptp_clock_ready.store(false, std::memory_order_release);
    if (esp_eth_get_mac_instance(handle, &mac) != ESP_OK || mac == nullptr)
    {
        xSemaphoreGive(s_time_mutex);
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::timestamp_failed;
    }
    if (s_ptp_l2_worker_ready.load(std::memory_order_acquire))
        mac->rm_mac_filter(mac, const_cast<uint8_t *>(PTP_L2_MULTICAST_MAC));
    if (IPV6_ENABLED && s_ptp_l3_udp_worker_ready.load(std::memory_order_acquire))
        mac->rm_mac_filter(mac, const_cast<uint8_t *>(ptp_l3_udp::IPV6_ALL_NODES_MAC));
    if (esp_eth_mac_ptp_enable(mac, &ptp_config) != ESP_OK ||
        (s_ptp_l2_worker_ready.load(std::memory_order_acquire) &&
         mac->add_mac_filter(mac, const_cast<uint8_t *>(PTP_L2_MULTICAST_MAC)) != ESP_OK) ||
        (IPV6_ENABLED && s_ptp_l3_udp_worker_ready.load(std::memory_order_acquire) &&
         mac->add_mac_filter(mac, const_cast<uint8_t *>(ptp_l3_udp::IPV6_ALL_NODES_MAC)) != ESP_OK) ||
        esp_eth_mac_enable_ts4all(mac, true) != ESP_OK ||
        esp_eth_update_input_path_info(handle, ntp_ethernet_input, s_eth_netif) != ESP_OK)
    {
        xSemaphoreGive(s_time_mutex);
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::timestamp_failed;
    }

    struct timeval system_time{};
    gettimeofday(&system_time, nullptr);
    const struct timespec ptp_time{system_time.tv_sec, static_cast<long>(system_time.tv_usec) * 1000L};
    s_ptp_comp_valid.store(false, std::memory_order_release);
    ESP_LOGW(TAG, "Ethernet recovery reset PTP compensation before clock reinitialization");
#if PTP_FREE_RUNNING
    // esp_eth_mac_ptp_enable() set the EMAC frequency back to its base value and the clock was set again
    s_ptp_mac = mac;
    s_ptp_addend_reset.store(true, std::memory_order_release);
#endif
    if (clock_settime(CLOCK_PTP_SYSTEM, &ptp_time) != 0)
    {
        xSemaphoreGive(s_time_mutex);
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::timestamp_failed;
    }
#if PTP_FREE_RUNNING
    s_ptp_epoch.fetch_add(1, std::memory_order_acq_rel);
    setup_ptp_pps_loopback(mac);
#endif

    eth_mac_time_t first_time{};
    eth_mac_time_t second_time{};
    const bool first_read_ok = esp_eth_mac_get_ptp_time(mac, &first_time) == ESP_OK;
    vTaskDelay(pdMS_TO_TICKS(ETHERNET_RECOVERY_DELAY_MS));
    if (!first_read_ok || esp_eth_mac_get_ptp_time(mac, &second_time) != ESP_OK ||
        (second_time.seconds < first_time.seconds ||
         (second_time.seconds == first_time.seconds && second_time.nanoseconds <= first_time.nanoseconds)))
    {
        xSemaphoreGive(s_time_mutex);
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return ethernet_recovery_result_t::timestamp_failed;
    }

    s_ptp_clock_ready.store(true, std::memory_order_release);
    xSemaphoreGive(s_time_mutex);
    record_hw_tx_timestamp_result(true);
    s_ptp_l2_tx_healthy.store(true, std::memory_order_release);
    s_ptp_l2_rx_healthy.store(true, std::memory_order_release);
    s_hardware_ntp_accepting.store(true, std::memory_order_release);
    if ((xEventGroupWaitBits(s_net_event_group, ETH_CONNECTED_BIT, pdFALSE, pdFALSE,
                             pdMS_TO_TICKS(ETHERNET_RECOVERY_IP_TIMEOUT_MS)) &
         ETH_CONNECTED_BIT) == 0)
    {
        s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
        return physical_ethernet_link_status() == physical_link_status_t::down
                   ? ethernet_recovery_result_t::link_unavailable
                   : ethernet_recovery_result_t::driver_failed;
    }
    const auto PreferIPvX = webui::effective_ip_mode();
    const EventBits_t needed_ip = PreferIPvX == 1   ? ETH_GOT_IP_BIT
                                  : PreferIPvX == 2 ? ETH_GOT_ROUTABLE_IP6_BIT
                                  : PreferIPvX == 4 && s_ipv4_ever_acquired.load(std::memory_order_relaxed)
                                      ? ETH_GOT_IP_BIT
                                      : ETH_GOT_IP_BIT | ETH_GOT_ROUTABLE_IP6_BIT;
    if (ntpServerEnabled)
    {
        if (!L2_ONLY)
            xEventGroupWaitBits(s_net_event_group, needed_ip, pdFALSE, pdFALSE,
                                pdMS_TO_TICKS(ETHERNET_RECOVERY_IP_TIMEOUT_MS));
        const int64_t receive_deadline_us = esp_timer_get_time() + ETHERNET_RECOVERY_IP_TIMEOUT_MS * 1000LL;
        while (s_ethernet_rx_frames.load(std::memory_order_relaxed) == rx_before_recovery &&
               s_ethernet_connected.load(std::memory_order_acquire) &&
               esp_timer_get_time() < receive_deadline_us)
            vTaskDelay(pdMS_TO_TICKS(100));
    }
    const bool linked = s_ethernet_connected.load(std::memory_order_acquire);
    const bool received_frame = s_ethernet_rx_frames.load(std::memory_order_relaxed) != rx_before_recovery;
    s_ethernet_recovery_in_progress.store(false, std::memory_order_release);
    if (!linked)
    {
        return physical_ethernet_link_status() == physical_link_status_t::down
                   ? ethernet_recovery_result_t::link_unavailable
                   : ethernet_recovery_result_t::driver_failed;
    }
    if (!received_frame)
        return ethernet_recovery_result_t::receive_unavailable;
    if (!ntpServerEnabled || L2_ONLY)
        return ethernet_recovery_result_t::recovered;
    return (xEventGroupGetBits(s_net_event_group) & needed_ip) != 0
               ? ethernet_recovery_result_t::recovered
               : ethernet_recovery_result_t::no_ip;
}

static void ethernet_recovery_worker_task(void *parameter)
{
    const TaskHandle_t supervisor = static_cast<TaskHandle_t>(parameter);
    const auto result = restart_ethernet_transport();
    if (calculateStackSizesEnabled)
        report_current_task_stack_usage(Ethernet_Transport_Recovery);

    xTaskNotify(supervisor, static_cast<uint32_t>(result) + 1, eSetValueWithOverwrite);
    vTaskDelete(nullptr);
}

static ethernet_recovery_result_t recover_ethernet_with_timeout()
{
    uint32_t result = 0;
    xTaskNotifyWait(0, UINT32_MAX, &result, 0);
    if (xTaskCreatePinnedToCore(ethernet_recovery_worker_task, "eth_recover_work",
                                Ethernet_Transport_Recovery_Task_Stack_Size,
                                xTaskGetCurrentTaskHandle(), ETHERNET_RECOVERY_TASK_PRIORITY, nullptr, 0) != pdPASS)
    {
        ESP_LOGE(TAG, "Unable to start Ethernet recovery worker");
        return ethernet_recovery_result_t::driver_failed;
    }
    if (xTaskNotifyWait(0, UINT32_MAX, &result, pdMS_TO_TICKS(ETHERNET_RECOVERY_TIMEOUT_MS)) != pdTRUE)
    {
        controlled_restart("ethernet_recovery_timeout");
        return ethernet_recovery_result_t::driver_failed;
    }
    return static_cast<ethernet_recovery_result_t>(result - 1);
}

static void ethernet_transport_recovery_task(void *parameter)
{
    (void)parameter;
    uint32_t previous_input = 0;
    uint32_t previous_rx_frames = s_ethernet_rx_frames.load(std::memory_order_relaxed);
    int8_t previous_ntp_timing_state = -1;
    int8_t previous_ptp_l2_timing_state = -1;
    int8_t previous_ptp_l3_timing_state = -1;
    int64_t last_rx_progress_us = esp_timer_get_time();
    int64_t address_missing_since_us = 0;
    int64_t link_missing_since_us = 0;
    int64_t last_recovery_attempt_us = 0;
    int64_t recovery_verification_us = 0;
    bool logged_verification_deferred = false;
    int64_t last_watchdog_deferral_log_us = -60000000LL;
    int64_t next_transport_check_us = 0;
    for (;;)
    {
        const int64_t now_us = esp_timer_get_time();
        if (ntpServerEnabled)
            log_timing_state_transition("NTP", ntpHoldoverDurationUs, previous_ntp_timing_state, true);
        if (ptpL2ServerEnabled)
            log_timing_state_transition("PTP L2", ptpL2HoldoverDurationUs, previous_ptp_l2_timing_state);
        if (ptpL3ServerEnabled)
            log_timing_state_transition("PTP L3 UDP", ptpL3UdpHoldoverDurationUs, previous_ptp_l3_timing_state);
        if (now_us < next_transport_check_us)
        {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        next_transport_check_us = now_us + 1000000;
        const int64_t last_timing_drop_us = s_last_ntp_timing_drop_us.load(std::memory_order_relaxed);
        const bool recent_timing_drop = last_timing_drop_us > 0 &&
                                        now_us - last_timing_drop_us < NTP_TRANSPORT_STALL_TIMEOUT_US;
        bool timing_drop_masked_stall = false;
        const uint32_t input = s_ntp_input_count.load(std::memory_order_relaxed);
        const uint32_t interval_input = input - previous_input;
        previous_input = input;
        const uint32_t rx_frames = s_ethernet_rx_frames.load(std::memory_order_relaxed);
        if (rx_frames != previous_rx_frames)
            last_rx_progress_us = now_us;
        previous_rx_frames = rx_frames;

        ntp_transport_health_t health = ntp_transport_health_t::idle;
        if (!s_ethernet_connected.load(std::memory_order_acquire))
            health = ntp_transport_health_t::link_down;
        else if (!has_usable_network_address(xEventGroupGetBits(s_net_event_group)))
            health = ntp_transport_health_t::no_ip;
        else if (s_ntp_external_responses_enabled.load(std::memory_order_acquire) && interval_input > 0)
        {
            const int64_t last_reply = s_last_ntp_response_us.load(std::memory_order_relaxed);
            const int64_t first_input = s_first_ntp_input_us.load(std::memory_order_relaxed);
            if (first_input > 0 && now_us - (last_reply > 0 ? last_reply : first_input) >= NTP_TRANSPORT_STALL_TIMEOUT_US)
            {
                timing_drop_masked_stall = recent_timing_drop;
                health = recent_timing_drop ? ntp_transport_health_t::healthy : ntp_transport_health_t::stalled;
            }
            else
                health = ntp_transport_health_t::healthy;
        }
        const ntp_transport_health_t old_health = s_ntp_transport_health.exchange(health, std::memory_order_relaxed);
        const int64_t last_input_us = s_last_ntp_input_us.load(std::memory_order_relaxed);
        const int64_t last_shedding_us = s_last_load_shedding_us.load(std::memory_order_relaxed);
        const bool link_up = s_ethernet_connected.load(std::memory_order_acquire);
        const int64_t last_physical_link_down_us = s_last_physical_link_down_us.load(std::memory_order_relaxed);
        if (last_recovery_attempt_us > 0 && last_physical_link_down_us >= last_recovery_attempt_us &&
            physical_ethernet_link_status() == physical_link_status_t::down)
        {
            recovery_verification_us = 0;
        }
        const bool ipv4_missing = s_ipv4_ever_acquired.load(std::memory_order_relaxed) &&
                                  (xEventGroupGetBits(s_net_event_group) & ETH_GOT_IP_BIT) == 0;
        const bool address_missing = ipv4_missing || !has_usable_network_address(xEventGroupGetBits(s_net_event_group));
        if (!link_up || !address_missing)
            address_missing_since_us = 0;
        else if (address_missing_since_us == 0)
            address_missing_since_us = now_us;
        if (link_up)
            link_missing_since_us = 0;
        else if (link_missing_since_us == 0)
            link_missing_since_us = now_us;
        bool mqtt_unavailable = false;
        if (mqttEnabled)
        {
            mqtt_unavailable = s_mqtt_has_connected.load(std::memory_order_relaxed) &&
                               !s_mqtt_connected.load(std::memory_order_relaxed);
        }
        if (recovery_verification_us > 0)
        {
            if (s_last_hardware_ntp_response_us.load(std::memory_order_acquire) > recovery_verification_us)
                recovery_verification_us = 0;
            else if (link_up &&
                     s_last_physical_link_down_us.load(std::memory_order_relaxed) < recovery_verification_us &&
                     last_input_us > recovery_verification_us &&
                     now_us - recovery_verification_us >= NTP_TRANSPORT_STALL_TIMEOUT_US &&
                     now_us - last_input_us < 2000000LL &&
                     has_usable_network_address(xEventGroupGetBits(s_net_event_group)))
            {
                if (recent_timing_drop)
                {
                    if (!logged_verification_deferred)
                        ESP_LOGW(TAG, "Ethernet recovery verification deferred: timing-state drops");
                    logged_verification_deferred = true;
                }
                // A recent fallback reply proves that Ethernet is serving despite unavailable PHC mapping.
                else if (now_us - s_last_ntp_software_reply_us.load(std::memory_order_relaxed) >= NTP_TRANSPORT_STALL_TIMEOUT_US)
                    controlled_restart("ethernet_recovery_timestamp_unverified");
            }
        }
        const bool timestamp_failure = s_hw_tx_timestamp_recovery_requested.load(std::memory_order_acquire) || (ptpL3ServerEnabled && link_up && s_ptp_l3_udp_worker_ready.load(std::memory_order_acquire) && (s_ptp_l3_udp_timestamp_fault.load(std::memory_order_acquire) || !s_ptp_clock_ready.load(std::memory_order_acquire))) || (ptpL2ServerEnabled && link_up && s_ptp_l2_worker_ready.load(std::memory_order_acquire) && (!s_ptp_l2_tx_healthy.load(std::memory_order_acquire) || !s_ptp_l2_rx_healthy.load(std::memory_order_acquire) || !s_ptp_clock_ready.load(std::memory_order_acquire)));
        const bool confirmed_stall = health == ntp_transport_health_t::stalled &&
                                     old_health == ntp_transport_health_t::stalled && link_up &&
                                     now_us - last_input_us < 2000000LL;
        const bool silent_transport_candidate = link_up && ntpServerEnabled && s_ntp_external_responses_enabled.load(std::memory_order_acquire) &&
                                                last_input_us > s_last_physical_link_down_us.load(std::memory_order_relaxed) &&
                                                now_us - last_input_us >= NTP_TRANSPORT_STALL_TIMEOUT_US &&
                                                now_us - last_rx_progress_us >= NTP_TRANSPORT_STALL_TIMEOUT_US &&
                                                (ipv4_missing || mqtt_unavailable ||
                                                 (last_shedding_us > last_physical_link_down_us &&
                                                  last_shedding_us >= last_input_us - 1500000LL));
        const bool silent_transport_failure = silent_transport_candidate && !recent_timing_drop;
        if ((timing_drop_masked_stall || (silent_transport_candidate && recent_timing_drop)) &&
            now_us - last_watchdog_deferral_log_us >= 60000000LL)
        {
            ESP_LOGW(TAG, "Ethernet watchdog recovery deferred: timing-state drops");
            last_watchdog_deferral_log_us = now_us;
        }
        const bool address_failure = link_up && ntpServerEnabled && s_ntp_external_responses_enabled.load(std::memory_order_acquire) &&
                                     address_missing_since_us > 0 &&
                                     now_us - address_missing_since_us >= NTP_TRANSPORT_STALL_TIMEOUT_US;
        const bool link_state_failure = !link_up && ntpServerEnabled && s_ntp_external_responses_enabled.load(std::memory_order_acquire) &&
                                        link_missing_since_us > 0 &&
                                        now_us - link_missing_since_us >= NTP_TRANSPORT_STALL_TIMEOUT_US &&
                                        physical_ethernet_link_status() != physical_link_status_t::down;
        if ((link_up || link_state_failure) &&
            (confirmed_stall || silent_transport_failure || address_failure || link_state_failure ||
             timestamp_failure) &&
            (last_recovery_attempt_us == 0 ||
             now_us - last_recovery_attempt_us >= 60000000LL))
        {
            last_recovery_attempt_us = now_us;
            recovery_verification_us = 0;
            ESP_LOGW(TAG, "Recovering Ethernet: stalled=%d silent=%d no_ip=%d link_state=%d timestamp=%d",
                     confirmed_stall, silent_transport_failure, address_failure, link_state_failure,
                     timestamp_failure);
            if (ntpServerEnabled)
                ESP_LOGW(TAG, "Ethernet ingress snapshot: frames=%" PRIu32 " NTP=%" PRIu32 " pending=%u free_buffers=%u",
                         rx_frames, input,
                         s_hardware_ntp_request_queue != nullptr
                             ? static_cast<unsigned>(uxQueueMessagesWaiting(s_hardware_ntp_request_queue))
                             : 0U,
                         s_hardware_ntp_request_buffer_queue != nullptr
                             ? static_cast<unsigned>(uxQueueMessagesWaiting(s_hardware_ntp_request_buffer_queue))
                             : 0U);
            const ethernet_recovery_result_t result = recover_ethernet_with_timeout();
            ESP_LOGW(TAG, "Ethernet recovery complete: result=%u (0=recovered)", static_cast<unsigned>(result));
            if (result == ethernet_recovery_result_t::recovered)
            {
                recovery_verification_us = esp_timer_get_time();
                logged_verification_deferred = false;
            }
            else if (result != ethernet_recovery_result_t::link_unavailable &&
                     physical_ethernet_link_status() != physical_link_status_t::down)
            {
                controlled_restart("ethernet_recovery_failed");
            }
        }
        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(Ethernet_Transport_Recovery);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void setup_recovery_task()
{

    if (xTaskCreatePinnedToCore(ethernet_transport_recovery_task, "eth_recovery", Ethernet_Transport_Recovery_Task_Stack_Size,
                                nullptr, ETHERNET_RECOVERY_TASK_PRIORITY, nullptr, 0) != pdPASS)
    {
        ESP_LOGE(TAG, "Unable to start Ethernet transport health monitoring");
        controlled_restart("ethernet_monitor_start_failed");
    }
}

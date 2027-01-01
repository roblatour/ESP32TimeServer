// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Console, opening messages, mutex creation and open-for-business reporting.
#include "custom/app/startup.h"
#include "ESP32TimeServerSettings.h"
#include "sdkconfig.h"
#include "custom/app/ote_service.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ntp/ntp_socket_server.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "custom/ptp/ptp_latency_calibration.h"
#include "custom/timing/pps_capture.h"
#include "custom/ui/lcd.h"
#include <string>
#include "custom/app_metadata.h"
#include "custom/determine_stack_sizes.h"
#include "custom/webui/webui.h"
#include "custom/webui/network_settings.h"
#include "driver/uart.h"
#include "esp_log.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

std::atomic<bool> s_open_for_business_message_written{false};

static esp_err_t configure_console()
{
#if CONFIG_ESP_CONSOLE_UART
    static_assert(serialMonitorSpeed > 0, "serialMonitorSpeed must be positive");
    return uart_set_baudrate(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM),
                             static_cast<uint32_t>(serialMonitorSpeed));
#else
    return ESP_OK;
#endif
}

void write_opening_messages_to_the_console(bool webui_ready_to_start)
{

    // Note: the console writes in the routine are purposefully not guarded by a DEBUG_ENABLE check - they should always be written

    ESP_ERROR_CHECK(configure_console());
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "******************* Application Startup *******************");

    // the values below are drawn from the CMakeLists.txt files (one in the root folder and one in the /main folder)
    const app_metadata_t *meta = get_app_metadata();
    ESP_LOGI(TAG, "%s v%s", meta->project_name, meta->version);
    ESP_LOGI(TAG, "%s", meta->copyright);
    ESP_LOGI(TAG, "License: %s", meta->license);
    ESP_LOGI(TAG, "Website: %s", meta->homepage);
    ESP_LOGI(TAG, " ");

    const auto log_feature = [](const char *name, bool enabled)
    {
        if (enabled)
            ESP_LOGI(TAG, "%s: Enabled", name);
        else
            ESP_LOGW(TAG, "%s: Disabled", name);
    };

    if (webui_ready_to_start && webui::external_switch_requested())
        ESP_LOGI(TAG, "WebUI access mode: Controlled by external switch");
    else
        log_feature("WebUI access mode", webui_ready_to_start && webui::boot_access_enabled());

    log_feature("NTP server", ntpServerEnabled);
    if (ntpServerEnabled)
    {
        log_feature("NTP authentication", ntpAuthenticationEnabled);
        log_feature("NTP authentication required", ntpAuthenticationRequired);
    }

    log_feature("PTP L2 server", ptpL2ServerEnabled);
    if (ptpL2ServerEnabled)
    {
        log_feature("PTP authentication", ptpL2AuthenticationEnabled);
        log_feature("PTP authentication required", ptpL2AuthenticationRequired);
    }

    log_feature("PTP L3 UDP Multicast", ptpL3ServerEnabled);

    log_feature("Debug", debugEnabled);

    log_feature("LED", rgbLedModule != 0);

    log_feature("LCD", lcdEnabled);

    log_feature("Uptime / Reset button", uptimeRestartButtonEnabled);

    log_feature("Over the Ethernet update", oteUpdatesEnabled);

    log_feature("MQTT", mqttEnabled);
    if (mqttEnabled)
    {
        log_feature("MQTT client reporting", mqttClientReportingEnabled);
        log_feature("MQTT memory reporting", mqttMemoryReportingEnabled);
        log_feature("MQTT historical reporting", mqttHistoricalReportingEnabled);
        log_feature("MQTT distinguish authenticated and unauthenticated reporting", mqttDistinguishAuthenticatedReportingEnabled);
    }

    if (mqttEnabled)
    {
#if CONFIG_IDF_TARGET_ESP32P4
        ESP_LOGI(TAG, "TF card reader: Available (onboard SDMMC)");
#elif CONFIG_IDF_TARGET_ESP32S31
#if S31_EXTERNAL_TF_CARD_ENABLED
        ESP_LOGI(TAG, "TF card reader: Configured (external SPI)");
#else
        ESP_LOGW(TAG, "TF card reader: Unavailable (external SPI reader disabled)");
#endif
#endif

        if (L2_ONLY)
            ESP_LOGW(TAG, "TF card MQTT queue: Disabled (Layer 2-only networking)");
        else if (!s_mqtt_settings.enabled)
            ESP_LOGW(TAG, "TF card MQTT queue: Disabled (MQTT configuration unavailable)");
        else if (s_mqtt_settings.qos == 0)
            ESP_LOGW(TAG, "TF card MQTT queue: Disabled (MQTT QoS 0)");
        else
        {
            const char *ram_status = s_mqtt_ram_queue != nullptr ? "using RAM queue" : "RAM queue unavailable";
#if TIME_SERVER_BOARD_HAS_TF_CARD
            if (!mqttUseTFCard)
                ESP_LOGW(TAG, "TF card MQTT queue: Disabled by configuration; %s", ram_status);
            else if (s_tf_queue_available.load())
                ESP_LOGI(TAG, "TF card MQTT queue: Enabled; startup FAT32 and read/write checks passed");
            else
                ESP_LOGW(TAG, "TF card MQTT queue: Unavailable or startup checks failed; %s", ram_status);
#else
            ESP_LOGW(TAG, "TF card MQTT queue: Disabled (TF card support disabled); %s", ram_status);
#endif
        }
    }

    ESP_LOGI(TAG, "");
}

void setup_NVS_storage(bool initialized)
{
    if (!initialized)
    {
        ESP_LOGE(TAG, "NVS initialization failed. GNSS module settings persistence is unavailable.");
        return;
    }

#if PPS_ISR_LATENCY_AUTO
    load_pps_isr_latency_from_nvs();
#endif
#if PTP_LATENCY_AUTO
    load_ptp_write_latency_from_nvs();
#endif
}

void setup_mutexes_and_semaphores(void)
{

    s_time_mutex = xSemaphoreCreateMutex();
    s_pps_semaphore = xSemaphoreCreateBinary();
    s_pps_timestamp_queue = xQueueCreate(1, sizeof(PpsCaptureEvent));
    s_pps_sync_timestamp_queue = xQueueCreate(1, sizeof(PpsCaptureEvent));
    s_ote_mutex = xSemaphoreCreateMutex();
    s_sync_state_mutex = xSemaphoreCreateMutex();
    s_network_address_mutex = xSemaphoreCreateMutex();

    s_lcd_mutex = xSemaphoreCreateMutex();

    if (calculateStackSizesEnabled)
        setup_task_stack_usage_mutex();
}

void write_open_for_business_messages_to_the_console()
{

    // The line of code below 'opens the gate' for external NTP responses to be processed.
    //
    // Gating criteria:
    //  - An IPv4 or IPv6 address has been acquired; either one is sufficient to facilitate external NTP responses to be processed
    //  - The time has been synchronized and the PPS disciplined
    //  - All enable servers ('NTP' / 'PTP L2' / 'PTP L3 UDP Multicast') are ready to respond to external NTP requests
    //
    // Exception:
    //  - In Layer 2 only mode no IP interface exists, so no address can be acquired;
    //    the Ethernet link being up replaces the IPv4 or IPv6 address criterion
    //
    // Non-gating criteria:
    //  - MQTT need not be connected to its broker
    //    if its broker connection is unavailable, MQTT messages will be queued if the QOS > 0
    //  - IPv4 and IPv6 addresses need not be currently available;
    //    although at least one has been recently available as evidence by at least one acquired IP address
    //  - The IPv6 address acquired may be a Link-Local address (LLA) - which will be used as the least preferred address type.
    //    If afterwards a Unique Local Address (ULA) is acquired, it will be used as a more preferred address type over the LLA.
    //    If afterwards a Global Unicast Address (GUA) is acquired, it will be used as a more preferred address type over the LLA and ULA.
    //

    ESP_LOGI(TAG, " ");
    const char *const HostName = webui::effective_network().get(webui::NetworkField::host);
    ESP_LOGI(TAG, "Host name: %s", HostName);

    ESP_LOGI(TAG, " ");
    ESP_ERROR_CHECK(log_active_ethernet_mac());
    ESP_LOGI(TAG, " ");

    refresh_network_ipv6_addresses();
    log_network_ipv6_addresses();
    const network_address_snapshot_t addresses = get_network_address_snapshot();
    if (IPV4_ENABLED)
    {
        if (addresses.ipv4[0] != '\0')
            ESP_LOGI(TAG, "The IPv4 connection is up ( %s )", addresses.ipv4);
        else
            ESP_LOGW(TAG, "The IPv4 connection is down");
    }

    if (IPV6_ENABLED)
    {
        if (addresses.ipv6[0] != '\0')
            ESP_LOGI(TAG, "The IPv6 connection is up ( %s )", addresses.ipv6);
        else
            ESP_LOGW(TAG, "The IPv6 connection is down");
    }

    if (L2_ONLY)
        ESP_LOGI(TAG, "L2 Ethernet only; IPv4 and IPv6 disabled");

    s_ntp_external_responses_enabled.store(!L2_ONLY, std::memory_order_release);
    webui::set_ready_services(
        (s_ntp_server_ready.load(std::memory_order_acquire) && s_hardware_ntp_server_task_handle != nullptr ? webui::ntp_service : 0) |
        (s_ptp_l2_worker_ready.load(std::memory_order_acquire) ? webui::ptp_l2_service : 0) |
        (s_ptp_l3_udp_worker_ready.load(std::memory_order_acquire) ? webui::ptp_l3_service : 0));

    ESP_LOGI(TAG, " ");

    if (webUIEnabled)
    {
        std::string lower_host_name(HostName);
        for (char &c : lower_host_name)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        ESP_LOGI(TAG, "To access the Web User Interface browse to https://%s.local", lower_host_name.c_str());
        ESP_LOGI(TAG, " ");
    }

    // Note: 'Open for business' message is purposefully not guarded by a DEBUG_ENABLE check - it should always be written to the console.
    char s_open_for_business_date_and_time[25] = "";
    format_time_to_ISO8601(utc_now(), s_open_for_business_date_and_time, sizeof(s_open_for_business_date_and_time));
    ESP_LOGI(TAG, " ");
    ESP_LOGI(TAG, "***********************************************");
    ESP_LOGI(TAG, "* Open for business: %s *", s_open_for_business_date_and_time);
    ESP_LOGI(TAG, "***********************************************");
    ESP_LOGI(TAG, " ");

    s_open_for_business_message_written.store(true, std::memory_order_release);
    webui::notify_startup_complete();

    if constexpr (!debugEnabled)
    {
        ESP_LOGW(TAG, "debugEnabled is disabled; routine main_cpp logging stops here (recovery/errors remain enabled)");
    }
}

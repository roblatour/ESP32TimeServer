// ESP32 Time Server v4.2.7
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer

// ESP32TimeServer application entry point: startup orchestration only.
// Subsystems live in main/custom (see main/custom/README.md).
#include "custom/core/build_requirements.h"
#include "esp_log.h"
#include "custom/app/health.h"
#include "custom/app/ote_service.h"
#include "custom/app/startup.h"
#include "custom/app/webui_bridge.h"
#include "custom/core/system.h"
#include "custom/gnss/gnss_time_sync.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/ethernet.h"
#include "custom/net/ethernet_recovery.h"
#include "custom/ntp/ntp_socket_server.h"
#include "custom/timing/pps_capture.h"
#include "custom/ui/lcd.h"
#include "custom/ui/status_display.h"

void setup_log_levels()
{

    if constexpr (!debugEnabled)
    {
        esp_log_level_set("esp_https_server", ESP_LOG_NONE);
        esp_log_level_set("esp-tls-mbedtls", ESP_LOG_NONE);
        esp_log_level_set("httpd", ESP_LOG_NONE);
    }
}

extern "C" void app_main()
{

    setup_log_levels();

    setup_pps_input(); // keep this near the very beginning of the setup sequence

    initialize_delayed_psram();

    confirm_ota_image_is_good();

    const bool nvs_initialized = initialize_nvs_storage();

    const bool webui_ready_to_start = get_webui_ready_to_start(nvs_initialized);

    setup_mqtt_tf_queue(); // done here to ensure the TF card reader status is shown in the opening messages

    write_opening_messages_to_the_console(webui_ready_to_start);

    setup_NVS_storage(nvs_initialized);

    setup_mutexes_and_semaphores();

    setup_the_RGB_LED();

    setup_the_LCD();

    setup_the_button();

    start_RGB_LED_LCD_and_Button_refresh();

    start_webui(webui_ready_to_start);

    const bool ethernet_setup_started = start_ethernet_setup_task(xTaskGetCurrentTaskHandle()); // also starts the PTP server if enabled

    // Wait only for the Ethernet driver and hardware clock; GNSS acquisition and PPS disciplining
    // then proceed in parallel with the network connection.
    if (ethernet_setup_started)
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

    setup_the_gnss();

    if (ethernet_setup_started)
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

    setup_for_ote_updates();

    setup_mqtt();

    setup_ntp_server();

    setup_recovery_task();

    perform_health_check();

    write_open_for_business_messages_to_the_console();
}

// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// System services: NVS initialization, controlled restart, delayed PSRAM start and OTA image confirmation.
#include "custom/core/system.h"
#include "sdkconfig.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_report.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#if CONFIG_SPIRAM && !CONFIG_SPIRAM_BOOT_INIT
#include "esp_psram.h"
#include "esp_private/esp_psram_extram.h"
#endif

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr uint32_t MQTT_RESTART_LOCK_TIMEOUT_MS = 1500;

bool initialize_nvs_storage()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGE(TAG, "NVS recovery requires operator action; automatic erase is disabled to preserve authentication storage");
        return false;
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

bool parse_mac_id_string(const char *text, uint8_t mac[6])
{
    if (text == nullptr || mac == nullptr || text[0] == '\0' || std::strlen(text) != 17)
        return false;

    if (text[2] != ':' || text[5] != ':' || text[8] != ':' || text[11] != ':' || text[14] != ':')
        return false;

    unsigned int values[6] = {};
    if (std::sscanf(text,
                    "%2x:%2x:%2x:%2x:%2x:%2x",
                    &values[0],
                    &values[1],
                    &values[2],
                    &values[3],
                    &values[4],
                    &values[5]) != 6)
        return false;

    for (size_t index = 0; index < 6; ++index)
        mac[index] = static_cast<uint8_t>(values[index]);

    return true;
}

void restart_deadline_callback(void *)
{
    esp_restart();
}

void controlled_restart(const char *reason)
// Publish a controlled restart notification via MQTT or queue it if not connected.
{
    ESP_LOGW(TAG, "Controlled restart requested: %s", reason);
    esp_timer_create_args_t deadline_args{};
    deadline_args.callback = restart_deadline_callback;
    deadline_args.name = "restart_deadline";
    esp_timer_handle_t deadline_timer = nullptr;
    esp_err_t deadline_result = esp_timer_create(&deadline_args, &deadline_timer);
    if (deadline_result == ESP_OK)
        deadline_result = esp_timer_start_once(deadline_timer, 5000000ULL);
    if (deadline_result != ESP_OK)
    {
        TIMING_LOGE(TAG, "Unable to arm restart deadline: %s", esp_err_to_name(deadline_result));
        esp_restart();
        return;
    }

    if (debugEnabled)
    {
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    if (mqttEnabled)
    {

        // The MQTT task may be using the shared report buffer and queue; wait briefly rather than block the restart.
        const bool reports_locked = s_mqtt_report_mutex != nullptr &&
                                    xSemaphoreTake(s_mqtt_report_mutex, pdMS_TO_TICKS(MQTT_RESTART_LOCK_TIMEOUT_MS)) == pdTRUE;
        if (reports_locked)
            mqtt_publish_final_report();

        char payload[128] = "";
        snprintf(payload, sizeof(payload), "{\"event\":\"controlled_restart\",\"reason\":\"%s\"}", reason);

        bool published = false;
        if (s_mqtt_connected.load())
        {
            if (s_mqtt_settings.qos == 0)
            {
                published = esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, 0, s_mqtt_settings.qos, s_mqtt_report_retain) >= 0;
                if (published)
                    vTaskDelay(pdMS_TO_TICKS(MQTT_RESTART_PUBLISH_TIMEOUT_MS));
            }
            else
            {
                s_mqtt_restart_publish_id.store(-1);
                s_mqtt_restart_publish_completed.store(false);
                int message_id = esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, 0, s_mqtt_settings.qos, s_mqtt_report_retain);
                if (message_id >= 0)
                {
                    s_mqtt_restart_publish_id.store(message_id);
                    TickType_t wait_started = xTaskGetTickCount();
                    while (!s_mqtt_restart_publish_completed.load() && s_mqtt_connected.load() &&
                           (xTaskGetTickCount() - wait_started) < pdMS_TO_TICKS(MQTT_RESTART_PUBLISH_TIMEOUT_MS))
                        vTaskDelay(pdMS_TO_TICKS(10));
                    published = s_mqtt_restart_publish_completed.load();
                }
                s_mqtt_restart_publish_id.store(-1);
            }
        }

        if (published)
        {
            if (debugEnabled)
            {
                ESP_LOGI(TAG, "Published from controlled restart:");
                ESP_LOGI(TAG, "%s", payload);
                vTaskDelay(pdMS_TO_TICKS(200));
            }
        }
        else
        {

            if (s_mqtt_settings.qos > 0)
            {
                if (!reports_locked || !mqtt_enqueue_report(payload))
                {
                    if (debugEnabled)
                    {
                        ESP_LOGW(TAG, "Failed to enqueue restart report, falling back to NVS storage");
                        vTaskDelay(pdMS_TO_TICKS(200));
                    }

                    nvs_handle_t handle = 0;
                    esp_err_t result = nvs_open(restart_NVS_NAMESPACE, NVS_READWRITE, &handle);
                    if (result == ESP_OK)
                    {
                        result = nvs_set_str(handle, restart_NVS_KEY_PENDING, payload);
                        if (result == ESP_OK)
                            result = nvs_commit(handle);
                        nvs_close(handle);
                    }

                    if (debugEnabled)
                    {

                        if (result != ESP_OK)
                        {
                            ESP_LOGE(TAG, "Restart notification could not be published or queued:");
                            ESP_LOGE(TAG, "%s", payload);
                            vTaskDelay(pdMS_TO_TICKS(200));
                        }
                    }
                }
            }
        }
        if (reports_locked)
            xSemaphoreGive(s_mqtt_report_mutex);
    }

    if (debugEnabled)
    {
        ESP_LOGI(TAG, "Restarting now.");
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    esp_restart();

    return;
}

void initialize_delayed_psram()
{
#if CONFIG_SPIRAM && !CONFIG_SPIRAM_BOOT_INIT
    if (!esp_psram_is_initialized())
    {
        const esp_err_t err = esp_psram_init();
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Unable to initialize PSRAM: %s", esp_err_to_name(err));
            return;
        }
    }
    if (!esp_psram_extram_test())
    {
        ESP_LOGE(TAG, "PSRAM memory test failed");
        return;
    }

    const esp_err_t err = esp_psram_extram_add_to_heap_allocator();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Unable to add PSRAM to the heap: %s", esp_err_to_name(err));
        return;
    }
#if CONFIG_SPIRAM_USE_MALLOC
    heap_caps_malloc_extmem_enable(CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);
#endif
#endif
}

void confirm_ota_image_is_good()
{

    // iI this is a newly installed OTA update still on its trial boot then
    // tells the ESP-IDF bootloader to keep the firmware that’s now running.
    //
    // Doing this ensures a failure later in startup won’t trigger OTA rollback once the image is marked valid.
    //
    // Of note: this runs before NVS initialization and before the network and time services start.
    // Also, while it confirms that the firmware reached this point in startup, it doesn't confirm NTP or PTP are working.

#if CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == nullptr)
    {
        ESP_LOGE(TAG, "Unable to identify the running OTA partition");
        return;
    }

    esp_ota_img_states_t state;
    esp_err_t err = esp_ota_get_state_partition(running, &state);
    if (err == ESP_ERR_NOT_SUPPORTED)
        return; // Factory images do not have an OTA state.
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Unable to read the running OTA image state: %s", esp_err_to_name(err));
        return;
    }
    if (state == ESP_OTA_IMG_PENDING_VERIFY)
    {
        err = esp_ota_mark_app_valid_cancel_rollback();
        if (err != ESP_OK)
            ESP_LOGE(TAG, "Unable to confirm the running OTA image: %s", esp_err_to_name(err));
    }
#endif
}

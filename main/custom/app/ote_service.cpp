// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Over-the-Ethernet firmware update listener and progress display.
#include "custom/app/ote_service.h"
#include "custom/core/system.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ui/lcd.h"
#include "custom/determine_stack_sizes.h"
#include "custom/webui/webui.h"
#include "custom/webui/secret_settings.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr uint32_t OTE_Failure_Display_Time_Ms = 10000;

static constexpr uint32_t OTE_Reboot_Delay_Ms = 5000;

SemaphoreHandle_t s_ote_mutex = nullptr;

static bool s_ote_in_progress = false;

static bool s_ote_failed = false;

static bool s_ote_success = false;

static int s_ote_progress_percent = -1;

static int64_t s_ote_failure_display_until_us = 0;

static int64_t s_ote_reboot_at_us = 0;

static char s_ote_error_reason[lcdColumns + 1] = "";

static std::atomic<bool> s_ote_listener_setup_complete{false};

static bool s_ote_listener_running = false;

static void OTE_copy_reason(char *destination, size_t destination_size, const char *reason)
{
    if (destination_size == 0)
        return;

    if (reason == nullptr || reason[0] == '\0')
    {
        destination[0] = '\0';
        return;
    }

    snprintf(destination, destination_size, "%s", reason);
}

static void OTE_set_running_state(unsigned int progress, unsigned int total)
{
    if (xSemaphoreTake(s_ote_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_ote_in_progress = true;
        s_ote_failed = false;
        s_ote_success = false;
        s_ote_failure_display_until_us = 0;
        s_ote_reboot_at_us = 0;
        s_ote_error_reason[0] = '\0';
        s_ote_progress_percent = total == 0 ? 0 : static_cast<int>((progress * 100U) / total);
        xSemaphoreGive(s_ote_mutex);
    }
}

static void OTE_set_failure_state(const char *reason)
{
    if (xSemaphoreTake(s_ote_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_ote_in_progress = false;
        s_ote_failed = true;
        s_ote_success = false;
        s_ote_failure_display_until_us = esp_timer_get_time() + static_cast<int64_t>(OTE_Failure_Display_Time_Ms) * 1000LL;
        s_ote_reboot_at_us = 0;
        OTE_copy_reason(s_ote_error_reason, sizeof(s_ote_error_reason), reason);
        xSemaphoreGive(s_ote_mutex);
    }
}

static void OTE_set_success_state()
{
    if (xSemaphoreTake(s_ote_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_ote_in_progress = false;
        s_ote_failed = false;
        s_ote_success = true;
        s_ote_progress_percent = 100;
        s_ote_failure_display_until_us = 0;
        s_ote_reboot_at_us = esp_timer_get_time() + static_cast<int64_t>(OTE_Reboot_Delay_Ms) * 1000LL;
        s_ote_error_reason[0] = '\0';
        xSemaphoreGive(s_ote_mutex);
    }

    if (xTaskCreatePinnedToCore(
            [](void *)
            {
                vTaskDelay(pdMS_TO_TICKS(OTE_Reboot_Delay_Ms));
                controlled_restart("over_the_ethernet_update");
                vTaskDelete(nullptr);
            },
            "ote_reboot", OTE_Reboot_Task_Stack_Size, nullptr, 5, nullptr, 0) != pdPASS)
    {
        esp_timer_create_args_t timer_args{};
        timer_args.callback = restart_deadline_callback;
        timer_args.name = "ote_reboot";
        esp_timer_handle_t timer = nullptr;
        esp_err_t result = esp_timer_create(&timer_args, &timer);
        if (result == ESP_OK)
            result = esp_timer_start_once(timer, static_cast<uint64_t>(OTE_Reboot_Delay_Ms) * 1000ULL);
        if (result != ESP_OK)
        {
            if (timer != nullptr)
                (void)esp_timer_delete(timer);
            ESP_LOGE(TAG, "Unable to schedule OTE reboot: %s", esp_err_to_name(result));
            esp_restart();
        }
    }
}

static void OTE_update_listener(bool startup = false)
{
    if (!startup && !s_ote_listener_setup_complete.load(std::memory_order_acquire))
        return;

    webui::OteSettings settings;
    webui::ote_settings_snapshot(settings);
    const bool wanted = settings.enabled && settings.password[0] != '\0';

    bool upload_in_progress = false;
    if (xSemaphoreTake(s_ote_mutex, portMAX_DELAY) != pdTRUE)
    {
        ESP_LOGE(TAG, "Unable to inspect OTE upload state");
        return;
    }
    upload_in_progress = s_ote_in_progress;
    xSemaphoreGive(s_ote_mutex);

    if (!wanted && s_ote_listener_running && upload_in_progress)
        return;
    if (wanted == s_ote_listener_running)
        return;

    const native_ote_callbacks_t callbacks{OTE_set_running_state, OTE_set_failure_state, OTE_set_success_state};
    const esp_err_t result = wanted ? native_ote_start(s_eth_netif, callbacks) : native_ote_stop();
    if (result == ESP_OK)
        s_ote_listener_running = wanted;
    else
    {
        webui::set_ote_ready(false);
        ESP_LOGE(TAG, "Unable to %s native OTE: %s", wanted ? "start" : "stop", esp_err_to_name(result));
        OTE_set_failure_state("OTE listener update failed");
    }
}

void OTE_update_listener_callback()
{
    OTE_update_listener();
}

bool render_ote_display()
{

    bool OTE_in_progress = false;
    bool OTE_failed = false;
    bool OTE_success = false;
    int OTE_progress_percent = -1;
    int64_t OTE_failure_display_until_us = 0;
    int64_t OTE_reboot_at_us = 0;
    char ote_error_reason[lcdColumns + 1] = "";

    if (xSemaphoreTake(s_ote_mutex, portMAX_DELAY) != pdTRUE)
        return false;

    OTE_in_progress = s_ote_in_progress;
    OTE_failed = s_ote_failed;
    OTE_success = s_ote_success;
    OTE_progress_percent = s_ote_progress_percent;
    OTE_failure_display_until_us = s_ote_failure_display_until_us;
    OTE_reboot_at_us = s_ote_reboot_at_us;
    OTE_copy_reason(ote_error_reason, sizeof(ote_error_reason), s_ote_error_reason);
    xSemaphoreGive(s_ote_mutex);

    int64_t now_us = esp_timer_get_time();
    if (!OTE_in_progress && !OTE_failed && !OTE_success)
        return false;

    if (OTE_failed && OTE_failure_display_until_us > 0 && now_us >= OTE_failure_display_until_us)
    {
        if (xSemaphoreTake(s_ote_mutex, portMAX_DELAY) == pdTRUE)
        {
            s_ote_failed = false;
            s_ote_progress_percent = -1;
            s_ote_error_reason[0] = '\0';
            s_ote_failure_display_until_us = 0;
            xSemaphoreGive(s_ote_mutex);
        }
        return false;
    }

    if (OTE_in_progress)
    {
        char progress_line[lcdColumns + 1];
        snprintf(progress_line, sizeof(progress_line), "%d%% complete", OTE_progress_percent < 0 ? 0 : OTE_progress_percent);
        display_line(1, "OTE update started", true);
        display_line(2, progress_line, true);
        display_line(3, "Uploading firmware", true);
        return true;
    }

    if (OTE_success)
    {
        (void)OTE_reboot_at_us;

        int display_seconds_remaining = static_cast<int>((OTE_reboot_at_us - now_us) / 1000000LL);
        char time_remaining[21];
        snprintf(time_remaining, sizeof(time_remaining), "Restarting in %d secs", display_seconds_remaining);

        display_line(1, "OTE successful", true);
        display_line(2, "100% complete", true);
        display_line(3, time_remaining, true);

        return true;
    }

    int display_seconds_remaining = static_cast<int>((OTE_failure_display_until_us - now_us) / 1000000LL);
    char time_remaining[21];
    snprintf(time_remaining, sizeof(time_remaining), "Resuming in %d secs", display_seconds_remaining);

    display_line(1, "OTE failed", true);
    display_line(2, ote_error_reason[0] == '\0' ? "Unknown reason" : ote_error_reason, true);
    display_line(3, time_remaining, true);

    return true;
}

void setup_for_ote_updates()
{
    if (!L2_ONLY)
    {
        display_line(1, "Setup OTE");
        display_line(2, "");
        if (s_ote_mutex == nullptr)
        {
            ESP_LOGE(TAG, "Unable to initialize OTE service state");
            display_line(2, "OTE setup failed");
            return;
        }
        webui::set_ote_ready(true);
        OTE_update_listener(true);
        s_ote_listener_setup_complete.store(true, std::memory_order_release);
    }
}

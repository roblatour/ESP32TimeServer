// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Shared WebUI state and live application of saved settings.
#include "internal.h"

namespace webui::detail
{
    const char *s_storage_partition = NVS_DEFAULT_PART_NAME;

    State s_state;
    StaticSemaphore_t s_request_mutex_memory;
    SemaphoreHandle_t s_request_mutex = nullptr;
    std::atomic<bool> s_startup_complete{false};

    std::atomic<bool> s_collect_rate{false};
    std::atomic<int64_t> s_live_action_until_us{0};
    std::atomic<bool> s_webui_enabled{false};
    std::atomic<int32_t> s_last_rate{-1};
    std::atomic<uint32_t> s_ntp_requests_this_second{0};
    std::atomic<uint32_t> s_history_ntp_requests{0};
    portMUX_TYPE s_recent_requests_mux = portMUX_INITIALIZER_UNLOCKED;
    Recent<NtpRequest, 50> s_recent_requests;

    std::atomic<uint8_t> s_ready_services{0};
    std::atomic<uint32_t> s_service_generations[3]{};
    std::atomic<bool> s_ptp_policy_updating[2]{};

    void apply_live_services(uint8_t services)
    {
        std::atomic<bool> *const switches[] = {&ntpServerEnabled, &ptpL2ServerEnabled, &ptpL3ServerEnabled};
        for (unsigned index = 0; index < 3; ++index)
        {
            const bool enabled = (services & (1u << index)) != 0;
            if (switches[index]->load() != enabled)
            {
                // Invalidate queued work even if an off/on pair occurs between worker iterations.
                s_service_generations[index].fetch_add(1, std::memory_order_acq_rel);
                switches[index]->store(enabled, std::memory_order_release);
            }
        }
    }

    std::atomic<uint32_t> s_ptp_active_key{0};
    bool s_ptp_holdover_supported = true;

    // The header values are the firmware defaults; read them before saved settings are applied at startup.
    uint16_t firmware_feature_defaults()
    {
        const bool values[] = {mqttEnabled, mqttClientReportingEnabled, mqttMemoryReportingEnabled,
                               mqttHistoricalReportingEnabled, mqttDistinguishAuthenticatedReportingEnabled, mqttUseTFCard,
                               oteUpdatesEnabled, lcdEnabled,
                               uptimeRestartButtonEnabled};
        static_assert(std::size(values) == std::size(feature_fields));
        uint16_t features = 0;
        for (size_t i = 0; i < std::size(values); ++i)
            if (values[i])
                features |= feature_fields[i].feature;
        return features;
    }

    bool s_mqtt_defaults_valid = false;
    portMUX_TYPE s_mqtt_settings_mux = portMUX_INITIALIZER_UNLOCKED;
    MqttSettings s_mqtt_settings;
    std::atomic<uint16_t> s_live_features{0};
    std::atomic<bool> s_mqtt_ready{false};
    std::atomic<bool> s_ote_ready{false};
    void (*s_ote_service_callback)() = nullptr;
    portMUX_TYPE s_ote_settings_mux = portMUX_INITIALIZER_UNLOCKED;
    OteSettings s_ote_settings;
    std::atomic<uint8_t> s_display_format{0};
    portMUX_TYPE s_lcd_title_mux = portMUX_INITIALIZER_UNLOCKED;
    std::array<char, 18> s_lcd_title{};

    namespace
    {
        StaticSemaphore_t s_timezone_mutex_memory;
    }

    SemaphoreHandle_t s_timezone_mutex = xSemaphoreCreateMutexStatic(&s_timezone_mutex_memory);

    namespace
    {
        decltype(Settings::time_zone) s_applied_time_zone{};
    }

    bool apply_live_display(const Settings &next)
    {
        portENTER_CRITICAL(&s_lcd_title_mux);
        s_lcd_title = next.device.lcd_title;
        portEXIT_CRITICAL(&s_lcd_title_mux);
        s_state.boot_settings.device.lcd_title = next.device.lcd_title;
        if (xSemaphoreTake(s_timezone_mutex, portMAX_DELAY) != pdTRUE)
        {
            ESP_LOGE(tag, "Could not lock local time settings");
            return false;
        }
        const int result = next.time_zone == s_applied_time_zone
                               ? 0
                               : setenv("TZ", next.time_zone.data(), 1);
        if (result == 0)
        {
            tzset();
            s_applied_time_zone = next.time_zone;
        }
        xSemaphoreGive(s_timezone_mutex);
        if (result != 0)
        {
            ESP_LOGE(tag, "Could not apply local time zone: errno=%d", errno);
            return false;
        }
        s_display_format.store((next.display_24_hour ? 1 : 0) | (next.display_padded_hour ? 2 : 0) |
                                   (next.display_time_zone ? 4 : 0) | (next.lcd_centre_display ? 8 : 0) |
                                   (next.lcd_show_date_before_time ? 0 : 16),
                               std::memory_order_release);
        s_state.boot_settings.time_zone = next.time_zone;
        s_state.boot_settings.display_24_hour = next.display_24_hour;
        s_state.boot_settings.display_padded_hour = next.display_padded_hour;
        s_state.boot_settings.display_time_zone = next.display_time_zone;
        s_state.boot_settings.lcd_centre_display = next.lcd_centre_display;
        s_state.boot_settings.lcd_show_date_before_time = next.lcd_show_date_before_time;
        return true;
    }

    void apply_live_ote(const Settings &next)
    {
        OteSettings snapshot;
        snapshot.password = next.secrets.values[static_cast<size_t>(SecretField::ote_password)];
        snapshot.enabled = (next.features & feature_ote) != 0;
        portENTER_CRITICAL(&s_ote_settings_mux);
        s_ote_settings = snapshot;
        portEXIT_CRITICAL(&s_ote_settings_mux);
        s_state.boot_settings.secrets.values[static_cast<size_t>(SecretField::ote_password)] = snapshot.password;
        s_state.boot_settings.features = (s_state.boot_settings.features & ~feature_ote) | (next.features & feature_ote);
        if (snapshot.enabled)
            s_live_features.fetch_or(feature_ote, std::memory_order_release);
        else
            s_live_features.fetch_and(static_cast<uint16_t>(~feature_ote), std::memory_order_release);
    }

    void apply_live_mqtt(const Settings &next)
    {
        MqttSettings snapshot;
        snapshot.device = next.device;
        snapshot.device.lcd_title = {}; // MQTT does not use the title; it is published by apply_live_display
        snapshot.secrets = next.secrets;
        snapshot.secrets.values[static_cast<size_t>(SecretField::ote_password)] =
            {}; // OTE has its own live snapshot.
        snapshot.report_seconds = next.timing.mqtt_report_seconds;
        snapshot.qos = next.timing.mqtt_qos;
        snapshot.ntp_client_limit = next.timing.mqtt_ntp_client_limit;
        constexpr uint16_t mask = feature_mqtt | feature_mqtt_client_reporting | feature_mqtt_memory_reporting |
                                  feature_mqtt_historical_reporting | feature_mqtt_distinguish_authenticated;
        const uint16_t running_features = (s_state.boot_settings.features & ~mask) | (next.features & mask);
        snapshot.features = running_features & ~feature_ote;
        portENTER_CRITICAL(&s_mqtt_settings_mux);
        snapshot.generation = s_mqtt_settings.generation;
        if (snapshot != s_mqtt_settings)
            ++snapshot.generation;
        s_mqtt_settings = snapshot;
        portEXIT_CRITICAL(&s_mqtt_settings_mux);
        s_live_features.store(running_features, std::memory_order_release);
        if ((snapshot.features & feature_mqtt) == 0)
            mqttEnabled.store(false, std::memory_order_release);
        mqttClientReportingEnabled = (snapshot.features & feature_mqtt_client_reporting) != 0;
        mqttMemoryReportingEnabled = (snapshot.features & feature_mqtt_memory_reporting) != 0;
        mqttHistoricalReportingEnabled = (snapshot.features & feature_mqtt_historical_reporting) != 0;
        mqttDistinguishAuthenticatedReportingEnabled = (snapshot.features & feature_mqtt_distinguish_authenticated) != 0;
        if ((snapshot.features & feature_mqtt) != 0)
            mqttEnabled.store(true, std::memory_order_release);
        s_state.boot_settings.features = running_features;
        const auto running_title = s_state.boot_settings.device.lcd_title;
        s_state.boot_settings.device = snapshot.device;
        s_state.boot_settings.device.lcd_title = running_title;
        for (const auto field : {SecretField::mqtt_username, SecretField::mqtt_password})
            s_state.boot_settings.secrets.values[static_cast<size_t>(field)] = snapshot.secrets.values[static_cast<size_t>(field)];
        s_state.boot_settings.timing.mqtt_report_seconds = snapshot.report_seconds;
        s_state.boot_settings.timing.mqtt_qos = snapshot.qos;
        s_state.boot_settings.timing.mqtt_ntp_client_limit = snapshot.ntp_client_limit;
    }

    bool webui_firmware_enabled()
    {
        return webUIEnabled == webui_enabled || webUIEnabled == webui_external_switch;
    }
}

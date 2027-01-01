// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#include "internal.h"

namespace webui
{
    using namespace detail;


    void enable_entropy()
    {
        // Both supported targets need a continuous entropy source for TLS and session credentials.
        // This application does not use ADC or on-chip RF.
        if (webui_firmware_enabled() && PreferIPvX != 7)
            bootloader_random_enable();
    }

    uint8_t effective_rgb_led_module()
    {
        return s_state.boot_settings.rgb_led_module;
    }

    const NetworkSettings &effective_network()
    {
        return s_state.boot_settings.network;
    }

    uint8_t effective_ip_mode()
    {
        return s_state.boot_settings.ip_mode;
    }

    const KeySettings &effective_keys()
    {
        return s_state.boot_settings.keys;
    }

    uint32_t effective_ptp_active_key()
    {
        return s_ptp_active_key.load(std::memory_order_acquire);
    }

    void publish_ptp_active_key(uint32_t id)
    {
        s_ptp_active_key.store(id, std::memory_order_release);
    }

    void set_ptp_holdover_supported(bool supported)
    {
        s_ptp_holdover_supported = supported;
    }

    const char *effective_secret(SecretField field)
    {
        const auto index = static_cast<size_t>(field);
        if (s_state.defaults.secrets.get(field)[0] == '\0' && compiled_secrets[index][0] != '\0')
            return compiled_secrets[index];
        return s_state.boot_settings.secrets.get(field);
    }

    void ote_settings_snapshot(OteSettings &out)
    {
        portENTER_CRITICAL(&s_ote_settings_mux);
        out = s_ote_settings;
        portEXIT_CRITICAL(&s_ote_settings_mux);
    }

    void set_ote_ready(bool ready)
    {
        s_ote_ready.store(ready, std::memory_order_release);
    }

    void set_ote_service_callback(void (*callback)())
    {
        s_ote_service_callback = callback;
    }

    const TimingSettings &effective_timing()
    {
        return s_state.boot_settings.timing;
    }

    const DeviceSettings *effective_mqtt()
    {
        return s_mqtt_defaults_valid ? &s_state.boot_settings.device : nullptr;
    }

    bool mqtt_settings_snapshot(MqttSettings &out)
    {
        if (!s_mqtt_defaults_valid)
            return false;
        portENTER_CRITICAL(&s_mqtt_settings_mux);
        out = s_mqtt_settings;
        portEXIT_CRITICAL(&s_mqtt_settings_mux);
        return true;
    }

    bool local_time(std::time_t utc, std::tm &out, char *zone, size_t zone_size, bool numeric_offset)
    {
        if (xSemaphoreTake(s_timezone_mutex, portMAX_DELAY) != pdTRUE)
        {
            ESP_LOGE(tag, "Could not lock local time conversion");
            return false;
        }
        bool ok = localtime_r(&utc, &out) != nullptr;
        if (zone != nullptr && zone_size != 0)
        {
            zone[0] = '\0';
            if (ok)
                ok = strftime(zone, zone_size, numeric_offset ? "%z" : "%Z", &out) != 0;
        }
        xSemaphoreGive(s_timezone_mutex);
        if (!ok)
        {
            ESP_LOGE(tag, "Local time conversion failed");
        }
        return ok;
    }

    void copy_lcd_title(std::array<char, 18> &out)
    {
        portENTER_CRITICAL(&s_lcd_title_mux);
        out = s_lcd_title;
        portEXIT_CRITICAL(&s_lcd_title_mux);
        if (out.front() == '\0')
            std::snprintf(out.data(), out.size(), "%s", lcdTopLineTitle);
    }

    bool effective_lcd_centre_display()
    {
        return (s_display_format.load(std::memory_order_acquire) & 8) != 0;
    }

    bool effective_show_date_before_time()
    {
        return (s_display_format.load(std::memory_order_acquire) & 16) == 0;
    }

    bool service_enabled(Service service)
    {
        switch (service)
        {
        case ntp_service:
            return ntpServerEnabled.load(std::memory_order_acquire);
        case ptp_l2_service:
            return ptpL2ServerEnabled.load(std::memory_order_acquire);
        case ptp_l3_service:
            return ptpL3ServerEnabled.load(std::memory_order_acquire);
        }
        return false;
    }

    uint32_t service_generation(Service service)
    {
        const unsigned index = service == ntp_service ? 0 : service == ptp_l2_service ? 1
                                                                                      : 2;
        return s_service_generations[index].load(std::memory_order_acquire);
    }

    bool ptp_policy_update_in_progress(Service service)
    {
        return service != ntp_service && s_ptp_policy_updating[service == ptp_l2_service ? 0 : 1].load(std::memory_order_acquire);
    }

    void set_ready_services(uint8_t services)
    {
        s_ready_services.store(services, std::memory_order_release);
    }

    void set_mqtt_ready(bool ready)
    {
        s_mqtt_ready.store(ready, std::memory_order_release);
    }

    bool feature_enabled(Feature feature)
    {
        return (s_live_features.load(std::memory_order_acquire) & feature) != 0;
    }

    bool collecting_status()
    {
        return s_collect_rate.load(std::memory_order_relaxed);
    }

    bool live_action_active(int64_t now_us)
    {
        return now_us < s_live_action_until_us.load(std::memory_order_relaxed);
    }

    bool is_enabled()
    {
        return s_webui_enabled.load(std::memory_order_acquire);
    }

    DisplayFormat effective_display_format()
    {
        const uint8_t flags = s_display_format.load(std::memory_order_acquire);
        return {(flags & 1) != 0, (flags & 2) != 0, (flags & 4) != 0};
    }

    bool load_boot_settings(bool nvs_ready)
    {
        auto &defaults = s_state.defaults;
        const bool defaults_valid = load_firmware_defaults(defaults);
        s_state.record.settings = defaults;
        s_state.boot_settings = defaults;
        apply_live_mqtt(defaults);
        apply_live_ote(defaults);
        if (!apply_live_display(defaults))
            return false;
        s_ptp_active_key.store(defaults.keys.ptp_active, std::memory_order_release);
        if (!webui_firmware_enabled())
        {
            if (webUIEnabled > webui_external_switch)
                ESP_LOGE(tag, "Invalid webUIEnabled value %u in ESP32TimeServerSettings.h (use 0, 1 or 2); WebUI disabled",
                         static_cast<unsigned>(webUIEnabled));
            else
                ESP_LOGI(tag, "WebUI disabled by webUIEnabled in ESP32TimeServerSettings.h; saved WebUI settings are not applied");
            return false;
        }
        if (PreferIPvX == 7)
            return false;
        if (!nvs_ready || !prepare_storage())
        {
            ESP_LOGE(tag, "WebUI disabled: configuration storage is unavailable");
            return false;
        }
        if (const char *problem = validate_network(defaults.network); problem != nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: invalid compiled network defaults. %s", problem);
            return false;
        }
        if (!defaults_valid || key_problem(defaults) != nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: invalid compiled credential or symmetric-key configuration");
            return false;
        }
        for (const auto &field : timing_fields)
        {
            const auto value = defaults.timing.*field.value;
            if (value < field.min || value > field.max)
            {
                ESP_LOGE(tag, "WebUI disabled: compiled timing setting %s is outside supported bounds", field.id);
                return false;
            }
        }
        return read_boot_settings(defaults);
    }

    void notify_startup_complete()
    {
        s_startup_complete.store(true, std::memory_order_release);
    }

    bool boot_access_enabled()
    {
        return s_state.boot_settings.enabled != webui_disabled;
    }

    bool external_switch_requested()
    {
        return s_state.boot_settings.enabled == webui_external_switch;
    }

    void start(bool configuration_ready, int external_switch_gpio, esp_netif_obj *(*ready_ethernet)(), Status (*status)(),
               std::time_t (*utc_now)(), size_t (*followers)(int64_t &, ptp::ActiveFollower *, size_t),
               void (*format_date_time)(std::time_t, char *, size_t, bool), uint32_t chip_revision,
               void (*controlled_restart)(const char *))
    {
        if (!configuration_ready)
            return;
        if (controlled_restart == nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: controlled restart callback is missing");
            return;
        }
        s_state.controlled_restart = controlled_restart;
        s_state.external_switch_gpio = external_switch_gpio;
        std::snprintf(s_state.chip_revision, sizeof(s_state.chip_revision), "%u.%u",
                      static_cast<unsigned>(chip_revision / 100), static_cast<unsigned>(chip_revision % 100));
        // Read before the Ethernet setup task applies any custom MAC override with esp_iface_mac_addr_set.
        uint8_t mac[6]{};
        if (esp_read_mac(mac, ESP_MAC_ETH) == ESP_OK)
            std::snprintf(s_state.hardware_mac, sizeof(s_state.hardware_mac), "%02X:%02X:%02X:%02X:%02X:%02X",
                          mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        else
            std::snprintf(s_state.hardware_mac, sizeof(s_state.hardware_mac), "Unavailable");
        s_state.format_date_time = format_date_time;
        s_state.ready_ethernet = ready_ethernet;
        s_state.status = status;
        s_state.utc_now = utc_now;
        s_state.followers = followers;
        s_request_mutex = xSemaphoreCreateMutexStatic(&s_request_mutex_memory);
        if (xTaskCreate(supervise, "webui_control", 10240, nullptr, tskIDLE_PRIORITY + 1, nullptr) != pdPASS)
            ESP_LOGE(tag, "WebUI disabled: could not allocate control task");
        else
            s_webui_enabled.store(boot_access_enabled(), std::memory_order_release);
    }

    void note_ntp_rate(uint32_t rate)
    {
        if (s_collect_rate.load(std::memory_order_relaxed))
        {
            s_last_rate.store(static_cast<int32_t>(rate), std::memory_order_relaxed);
            s_history_ntp_requests.fetch_add(rate, std::memory_order_relaxed);
        }
    }

    void finish_ntp_sample_second()
    {
        if (!mqttEnabled && s_collect_rate.load(std::memory_order_relaxed))
            note_ntp_rate(s_ntp_requests_this_second.exchange(0, std::memory_order_relaxed));
    }

    int32_t last_ntp_rate()
    {
        return s_last_rate.load(std::memory_order_relaxed);
    }

    void note_ntp_client(const sockaddr_storage &address, uint8_t stratum)
    {
        if (address.ss_family == AF_INET)
            note_ntp_client(AF_INET, &reinterpret_cast<const sockaddr_in &>(address).sin_addr, stratum);
        else if (address.ss_family == AF_INET6)
            note_ntp_client(AF_INET6, &reinterpret_cast<const sockaddr_in6 &>(address).sin6_addr, stratum);
    }

    void note_ntp_client(int family, const void *address, uint8_t stratum)
    {
        if (!s_collect_rate.load(std::memory_order_relaxed))
            return;
        NtpRequest request;
        request.family = family;
        request.stratum = stratum;
        std::memcpy(request.address, address, family == AF_INET ? 4 : 16);
        if (!mqttEnabled)
            s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
        request.sample_us = esp_timer_get_time();
        // Wait for the short reader copy so every request is recorded as its own newest row.
        portENTER_CRITICAL(&s_recent_requests_mux);
        if (s_collect_rate.load(std::memory_order_relaxed))
            s_recent_requests.push(request);
        portEXIT_CRITICAL(&s_recent_requests_mux);
    }
}

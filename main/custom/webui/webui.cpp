#include "webui.h"
#include "identity.h"
#include "inventory.h"
#include "recent.h"
#include "settings.h"
#include "custom/ntp_auth.h"
#include "custom/ptp_l2_auth.h"
#include "custom/ptp_followers.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <sys/time.h>
#include <fcntl.h>
#include <memory>
#include <new>
#include <unistd.h>
#include "bootloader_random.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_https_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
extern "C"
{
#include "mbedtls/constant_time.h"
}
#include "mbedtls/platform_util.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "esp_netif.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "psa/crypto.h"
#if CONFIG_IDF_TARGET_ESP32S31 && CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
// The S31 board's USB port is the secondary (output-only) console; also read commands from it.
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#define WEBUI_USB_SERIAL_JTAG_INPUT 1
#else
#define WEBUI_USB_SERIAL_JTAG_INPUT 0
#endif

extern const char webui_html[] asm("_binary_index_html_start");
extern const char webui_css[] asm("_binary_style_css_start");
extern const char webui_js[] asm("_binary_app_js_start");
extern const char webui_favicon[] asm("_binary_favicon_svg_start");
extern const char webui_help[] asm("_binary_WebUI_md_start");

// Defined in main.cpp.
extern std::atomic<uint32_t> webuiRgbLedBrightnessPercent;
extern std::atomic<uint32_t> webuiButtonRestartHoldSeconds;
extern std::atomic<uint32_t> webuiButtonUptimeDisplaySeconds;

namespace webui
{
    namespace
    {
        constexpr char tag[] = "webui";
        constexpr char storage_namespace[] = "time_webui";
        // WebUI records live in their own partition; devices updated over the air keep the original
        // partition table and therefore keep using the shared nvs partition.
        constexpr char storage_partition[] = "webui_nvs";
        constexpr char moved_key[] = "moved_from_nvs";
        // Kept in the shared nvs partition, outside storage_namespace (the move erases that namespace).
        // Once set, a webui_nvs partition this firmware cannot read is reported, never formatted.
        constexpr char partition_marker_namespace[] = "webui_part";
        constexpr char partition_marker_key[] = "in_use";
        const char *s_storage_partition = NVS_DEFAULT_PART_NAME;
        constexpr const char *settings_keys[] = {"settings_a", "settings_b"};
        constexpr char settings_selector[] = "active_slot";
        constexpr char identity_key[] = "identity";
        constexpr const char *certificate_keys[] = {"tls_a", "tls_b"};
        // Uncommitted proposals are opaque browser text kept until applied or cancelled. Index 1
        // holds credential, key and other HTTPS-only proposals, which HTTP sessions cannot access.
        constexpr const char *draft_keys[] = {"drafts", "drafts_secret"};
        constexpr const char *draft_fields[] = {"drafts", "secretDrafts"};
        constexpr size_t max_draft_sizes[] = {2048, 1536};
        constexpr int64_t second = 1000000;
        // Software PBKDF2 runs inside the HTTPS handler; 600000 rounds took over 16 s on
        // the P4, starving the idle-task watchdog and exceeding the browser's 8 s timeout.
        constexpr uint32_t password_cost = 10000;
        constexpr char content_type[] = "application/x-www-form-urlencoded";
        constexpr size_t max_form_body = 6144;
        constexpr size_t max_form_fields = 88;
        constexpr char ntp_key_field[] = "ntp_symmetric_keys";
        constexpr char ptp_key_field[] = "ptp_l2_symmetric_keys";
        constexpr char ptp_active_field[] = "PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID";
        constexpr char https_cookie[] = "__Host-webui=";
        constexpr char http_cookie[] = "webui-http=";
        constexpr char https_login_cookie[] = "__Host-webui-login=";
        constexpr char http_login_cookie[] = "webui-login-http=";
        constexpr char cookie_flags[] = "; Path=/; HttpOnly; SameSite=Strict";

        enum class Transport
        {
            http,
            https
        };

        struct Session
        {
            char token[65]{};
            char csrf[65]{};
            int64_t issued = 0;
            int64_t used = 0;
            Transport transport = Transport::https;
        };

        // A sign-in from another browser while a session is active must be confirmed with this ticket. After
        // confirmation the old page gets handoff_grace to save its proposals before it is signed out.
        struct Takeover
        {
            char ticket[65]{};
            char target[65]{};
            Transport transport = Transport::https;
            int64_t expires = 0;
            int64_t handoff_until = 0;
        };
        constexpr int64_t takeover_confirm_window = 60 * 1000000LL;
        constexpr int64_t takeover_poll_window = 30 * 1000000LL;
        constexpr int64_t handoff_grace = 5 * 1000000LL;

        struct EditableField
        {
            const char *id;
            const char *label;
            const char *group;
            Field field;
            uint8_t Settings::*value;
            uint8_t min;
            uint8_t max;
            const char *unit;
            bool restart = false;
        };

        constexpr EditableField editable[] = {
            {"webuiMode", "Web UI Enabled", "Web User Interface", Field::enabled, &Settings::enabled, webui_disabled, webui_external_switch, nullptr},
            {"webUIAutomaticTimeoutMinutes", "Web UI Automatic Timeout", "Web User Interface", Field::automatic_timeout_minutes,
             &Settings::automatic_timeout_minutes, 0, 60, "minutes"},
            {"webuiDarkMode", "Web UI Dark Mode", "Web User Interface", Field::dark, &Settings::dark, 0, 1, nullptr},
            {"webuiShowReferenceNumbers", "Web UI Show Reference Numbers", "Web User Interface", Field::reference_numbers,
             &Settings::reference_numbers, 0, 1, nullptr},
            {"NTP_AUTHENTICATION_ENABLED", "NTP Authentication", "NTP", Field::ntp_authentication_enabled,
             &Settings::ntp_authentication_enabled, 0, 1, nullptr},
            {"NTP_AUTHENTICATION_REQUIRED", "NTP Authentication Required", "NTP", Field::ntp_authentication_required,
             &Settings::ntp_authentication_required, 0, 1, nullptr},
            {"rgbLedModule", "RGB LED Module", "LCD/LED/Button/TF Card Reader", Field::rgb_led_module,
             &Settings::rgb_led_module, 0, 3, nullptr, true},
            {"WebUILiveActionRefreshRate", "Web UI Live Action Refresh Rate", "Web User Interface", Field::refresh_seconds,
             &Settings::refresh_seconds, 1, 60, "s"},
            {"webuiSatelliteDistanceUnit", "Web UI Satellite Unit Of Distance", "Web User Interface", Field::satellite_distance_unit,
             &Settings::satellite_distance_unit, distance_km, distance_miles, nullptr},
            {"WebUILiveActionHistoryCount", "Web UI Live Action History Table Entries", "Web User Interface", Field::history_count,
             &Settings::history_count, 1, max_history_count, "entries"},
            {"WebUILiveActionNTPCount", "Web UI Live Action NTP Request Count", "Web User Interface", Field::ntp_count,
             &Settings::ntp_count, 1, 50, "requests"},
            {"lcdCentreDisplay", "LCD Centre Display", "LCD/LED/Button/TF Card Reader", Field::lcd_centre_display,
             &Settings::lcd_centre_display, 0, 1, nullptr},
            {"lcdShowDateBeforeTime", "LCD Show Date Before Time", "LCD/LED/Button/TF Card Reader", Field::lcd_show_date_before_time,
             &Settings::lcd_show_date_before_time, 0, 1, nullptr},
            {"display24HourFormat", "LCD Show Time In 24-Hour Format", "LCD/LED/Button/TF Card Reader", Field::display_24_hour,
             &Settings::display_24_hour, 0, 1, nullptr},
            {"displayHoursWithPaddedZero", "LCD Pad Hours With Zero", "LCD/LED/Button/TF Card Reader", Field::display_padded_hour,
             &Settings::display_padded_hour, 0, 1, nullptr},
            {"displayTimeZone", "LCD Show Time Zone", "LCD/LED/Button/TF Card Reader", Field::display_time_zone,
             &Settings::display_time_zone, 0, 1, nullptr},
            {"httpEnabled", "Web UI HTTP Enabled", "Web User Interface", Field::http_enabled,
             &Settings::http_enabled, 0, 1, nullptr, true},
            {"httpsEnabled", "Web UI HTTPS Enabled", "Web User Interface", Field::https_enabled,
             &Settings::https_enabled, 0, 1, nullptr, true},
            {"loginRequired", "Web UI Login Required", "Web User Interface", Field::login_required,
             &Settings::login_required, 0, 1, nullptr, true},
        };

        struct NtpRequest
        {
            uint8_t address[16]{};
            sa_family_t family = AF_UNSPEC;
            int64_t sample_us = 0;
            std::time_t utc_epoch = 0;
            uint8_t stratum = 0;
        };

        struct HistorySample
        {
            int64_t sample_us;
            std::time_t utc_epoch;
            // NTP requests since the previous history sample, or -1 when unavailable.
            int64_t ntp_requests;
            bool synchronized;
            int32_t follower_count_l2;
            int32_t follower_count_l3;
            int32_t satellites;
        };

        struct State
        {
            Record record{};
            Settings defaults{};
            Settings boot_settings{};
            bool fresh = false;
            bool record_rewrite_pending = false;
            void (*format_date_time)(std::time_t, char *, size_t, bool) = nullptr;
            Identity identity{};
            UploadedIdentity uploaded{};
            CertificateInfo certificate{};
            bool certificate_ready = false;
            bool identity_pending = false;
            // Only one browser may be signed in at a time.
            Session sessions[1]{};
            Takeover takeover{};
            char replaced[65]{};
            Transport replaced_transport = Transport::https;
            char revision[33]{};
            char chip_revision[16]{};
            char hardware_mac[18]{};
            uint8_t active_slot = no_active_slot;
            uint8_t failed_logins = 0;
            int64_t next_login = 0;
            int64_t recover_until = 0;
            enum class Recovery
            {
                password,
                network,
                access,
                http_bypass,
                factory_reset
            } recovery = Recovery::password;
            char recover_code[17]{};
            int64_t authorize_until = 0;
            char authorize_code[25]{};
            std::atomic<int64_t> reboot_at{0};
            const char *restart_reason = nullptr;
            void (*controlled_restart)(const char *) = nullptr;
            std::atomic<bool> reload_certificate{false};
            // A saved new self-signed identity, installed by the supervisor once the listeners stop using the old one.
            std::atomic<Identity *> staged_identity{nullptr};
            std::atomic<bool> stopping{false};
            std::atomic<bool> storage_fault{false};
            int external_switch_gpio = -1;
            esp_netif_t *(*ready_ethernet)() = nullptr;
            Status (*status)() = nullptr;
            std::time_t (*utc_now)() = nullptr;
            size_t (*followers)(int64_t &, ptp::ActiveFollower *, size_t) = nullptr;
            Recent<HistorySample, max_history_count> history;
            std::array<ptp::ActiveFollower, MQTT_PTP_CLIENT_REPORT_LIMIT> follower_scratch{};
            struct ifreq ethernet_interface{};
        };

        State s_state;
        StaticSemaphore_t s_request_mutex_memory;
        SemaphoreHandle_t s_request_mutex = nullptr;
        std::atomic<bool> s_startup_complete{false};
        bool external_switch_on();

        struct RequestLock
        {
            bool acquired = xSemaphoreTake(s_request_mutex, 0) == pdTRUE;
            ~RequestLock()
            {
                if (acquired)
                    xSemaphoreGive(s_request_mutex);
            }
        };
        std::atomic<bool> s_collect_rate{false};
        std::atomic<int64_t> s_live_action_until_us{0};
        std::atomic<bool> s_webui_enabled{false};
        std::atomic<int32_t> s_last_rate{-1};
        std::atomic<uint32_t> s_ntp_requests_this_second{0};
        std::atomic<uint32_t> s_history_ntp_requests{0};
        portMUX_TYPE s_recent_requests_mux = portMUX_INITIALIZER_UNLOCKED;
        Recent<NtpRequest, 50> s_recent_requests;

        // Every time service is compiled in; the selection is a runtime setting.
        constexpr uint8_t compiled_services = ntp_service | ptp_l2_service | ptp_l3_service;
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
        // Layer 2 only is accepted when the same proposal also disables MQTT and OTE Updates.
        constexpr bool l2_only_supported = true;

        constexpr bool editable_ip_mode = PreferIPvX != 7 && (l2_only_supported || (PreferIPvX != 1 && PreferIPvX != 2));

        struct ServiceField
        {
            const char *id;
            Service service;
        };

        constexpr ServiceField service_fields[] = {
            {"NTP_SERVER_ENABLED", ntp_service},
            {"PTP_L2_SERVER_ENABLED", ptp_l2_service},
            {"PTP_L3_SERVER_ENABLED", ptp_l3_service},
        };
        struct FeatureField
        {
            const char *id;
            Feature feature;
        };

        constexpr FeatureField feature_fields[] = {
            {"MQTT_ENABLED", feature_mqtt},
            {"MQTT_CLIENT_REPORTING_ENABLED", feature_mqtt_client_reporting},
            {"MQTT_MEMORY_REPORTING_ENABLED", feature_mqtt_memory_reporting},
            {"MQTT_HISTORICAL_REPORTING_ENABLED", feature_mqtt_historical_reporting},
            {"MQTT_DISTINGUISH_AUTHENTICATED_REPORTING_ENABLED", feature_mqtt_distinguish_authenticated},
            {"MQTT_USE_TF_CARD", feature_mqtt_tf_card},
            {"OTE_UPDATES_ENABLED", feature_ote},
            {"LIQUID_CRYSTAL_DISPLAY_ENABLED", feature_lcd},
            {"UPTIME_RESTART_BUTTON_ENABLED", feature_button},
        };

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

        constexpr const char *compiled_secrets[] = {MQTTUsername, MQTTPassword, OTEPassword};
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
        StaticSemaphore_t s_timezone_mutex_memory;
        SemaphoreHandle_t s_timezone_mutex = xSemaphoreCreateMutexStatic(&s_timezone_mutex_memory);
        decltype(Settings::time_zone) s_applied_time_zone{};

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

        bool valid_mqtt_broker(std::string_view value)
        {
            return webui::valid_mqtt_broker(value, [](std::string_view value)
                                            {
        char text[INET6_ADDRSTRLEN]{};
        if (value.size() >= sizeof(text))
            return false;
        value.copy(text, value.size());
        in6_addr address{};
        return inet_pton(AF_INET6, text, &address) == 1; });
        }

        const char *service_problem(const Settings &settings)
        {
            if (const char *problem = validate_features(settings); problem != nullptr)
                return problem;
            return validate_services(settings, compiled_services, (settings.features & (feature_mqtt | feature_ote)) != 0);
        }

        bool webui_firmware_enabled()
        {
            return webUIEnabled == webui_enabled || webUIEnabled == webui_external_switch;
        }

        bool load_firmware_defaults(Settings &result)
        {
            static_assert(sizeof(HostName) <= 64 && sizeof(MACAddress) <= 18 &&
                              sizeof(StaticIPAddress) <= 16 && sizeof(Gateway) <= 16 && sizeof(SubnetMask) <= 16 &&
                              sizeof(PrimaryDNS) <= 16 && sizeof(SecondaryDNS) <= 16,
                          "Compiled network defaults must fit the WebUI settings schema");
            if (PreferIPvX == 7)
            {
                result.enabled = webui_disabled;
                result.https_enabled = 0;
            }
            else
                result.enabled = webUIEnabled == webui_external_switch ? webui_external_switch : webui_enabled;
            result.services = firmware_time_defaults.services;
            result.ntp_authentication_enabled = firmware_time_defaults.ntp_authentication_enabled;
            result.ntp_authentication_required = firmware_time_defaults.ntp_authentication_required;
            result.features = firmware_feature_defaults();
            result.rgb_led_module = rgbLedModule;
            result.automatic_timeout_minutes = webUIAutomaticTimeoutMinutes;
            const bool ui_defaults_valid = set_field(result, Field::rgb_led_module, rgbLedModule) &&
                                           set_field(result, Field::automatic_timeout_minutes, webUIAutomaticTimeoutMinutes);
            if (!ui_defaults_valid)
                ESP_LOGE(tag, "Invalid compiled RGB LED module or Web UI Automatic Timeout");
            result.ip_mode = PreferIPvX;
            result.display_24_hour = display24HourFormat;
            result.display_padded_hour = displayHoursWithPaddedZero;
            result.display_time_zone = displayTimeZone;
            result.lcd_centre_display = lcdCentreDisplay;
            result.lcd_show_date_before_time = lcdShowDateBeforeTime;
            const bool zone_valid = assign_time_zone(result, timeZoneSpec);
            result.timing = firmware_time_defaults.timing;
            result.timing.allow_gnss_fallback = allowFallbackProcessing;
            result.timing.reboot_on_gnss_sanity_failure = rebootIfSanityCheckFails;
            result.timing.gnss_nmea_baud = baudRateForUbloxNonCompliantGNSSReceiver;
            result.timing.gnss_safeguard_seconds = static_cast<uint32_t>(safeguardThresholdInSeconds);
            result.timing.ote_port = OTEPort;
            result.timing.ote_receive_seconds = OTEReceiveTimeoutSeconds;
            result.timing.ote_upload_seconds = OTEMaxUploadTimeSeconds;
            result.timing.mqtt_report_seconds = MQTTReportingPeriod;
            result.timing.mqtt_qos = MQTT_QOS;
            result.timing.mqtt_ntp_client_limit = MQTT_NTP_CLIENT_REPORT_LIMIT;
            result.timing.rgb_led_brightness_percent = RGB_LED_Brightness_Percent;
            result.timing.button_restart_hold_seconds = holdUpTimeRestartButtonForThisManySecondsToTriggerAReset;
            result.timing.button_uptime_display_seconds = upTimeDisplayWillStayActiveForThisManySeconds;
            result.device.mqtt_port = MQTTPort;
            result.device.mqtt_retain = MQTTBrokerRetain != 0;
            const bool device_valid = assign_device_text(result.device, mqtt_broker_field, MQTTServerIPAddress) &&
                                      valid_mqtt_broker(MQTTServerIPAddress) &&
                                      assign_device_text(result.device, mqtt_topic_field, MQTTTopic) &&
                                      MQTTPort != 0 && MQTTBrokerRetain <= 1;
            s_mqtt_defaults_valid = device_valid;
            const bool title_valid = assign_device_text(result.device, lcd_title_field, lcdTopLineTitle);
            if (!device_valid || !title_valid)
                ESP_LOGE(tag, "Compiled WebUI MQTT or LCD settings exceed supported bounds");
            const char *defaults[] = {HostName, MACAddress, StaticIPAddress, Gateway, SubnetMask, PrimaryDNS, SecondaryDNS};
            for (size_t i = 0; i < std::size(defaults); ++i)
            {
                if (!assign_network_value(result.network, i, defaults[i], std::strlen(defaults[i])))
                    ESP_LOGE(tag, "Compiled WebUI default for %s exceeds its supported length", network_fields[i].id);
            }
            const auto copy_keys = [](KeyRing &ring, std::span<const symmetric_key_t> source, uint32_t max_id, bool skip_empty = false)
            {
                for (const auto &key : source)
                {
                    const size_t length = strnlen(key.key_value, sizeof(key.key_value));
                    if (skip_empty && length == 0)
                        continue;
                    if (key.key_id > max_id || !ring.add(key.key_id, {key.key_value, length}))
                        return false;
                }
                return true;
            };
            const bool ntp_valid = copy_keys(result.keys.ntp, ntp_symmetric_keys, UINT16_MAX, true);
            const bool ptp_valid = copy_keys(result.keys.ptp, ptp_l2_symmetric_keys, UINT32_MAX);
            result.keys.ptp_active = result.keys.ptp.count == 0 ? 0 : firmware_time_defaults.ptp_l2_active_key_id;
            bool secrets_valid = true;
            for (size_t i = 0; i < secret_field_count; ++i)
            {
                if (!assign_secret(result.secrets, secret_fields[i].field, compiled_secrets[i]))
                {
                    ESP_LOGE(tag, "Compiled WebUI default for %s does not fit its secret field", secret_fields[i].id);
                    secrets_valid = false;
                }
            }
            return ntp_valid && ptp_valid && secrets_valid && device_valid && title_valid && ui_defaults_valid && zone_valid;
        }

        const char *key_problem(const Settings &settings)
        {
            if (settings.ntp_authentication_required && !settings.ntp_authentication_enabled)
                return "Required NTP authentication needs NTP Authentication.";
            if (settings.timing.ptp_l2_auth_required && !settings.timing.ptp_l2_auth_enabled)
                return "Required PTP authentication needs PTP authentication enabled.";
            return validate_keys(settings.keys, settings.ntp_authentication_required,
                                 settings.timing.ptp_l2_auth_required != 0);
        }

        struct TimingAvailability
        {
            bool editable;
            const char *dependency;
        };

        TimingAvailability timing_availability(const TimingField &field)
        {
            if (field.value == &TimingSettings::ntp_dispersion_ppm || field.value == &TimingSettings::gnss_safeguard_seconds)
                return {false, "Firmware rebuild required."};
            if (field.value == &TimingSettings::gnss_nmea_baud)
                return {true, "Used when GNSS u-blox Compliant Receiver is disabled. Changes require a restart."};
            return {true, nullptr};
        }

        uint32_t timing_maximum(const TimingField &field)
        {
            if (load_shedding_field(field) || field.value == &TimingSettings::mqtt_ntp_client_limit)
                return s_state.defaults.timing.*field.value;
            return field.max;
        }

        bool editable_secret_field(SecretField field)
        {
            (void)field;
            return true;
        }

        bool editable_device_text(const DeviceTextField &field, bool https)
        {
            return field.value != mqtt_broker_field.value || https;
        }

        const char *access_problem(const Record &record)
        {
            const bool ote_enabled = (record.settings.features & feature_ote) != 0 && record.settings.secrets.get(SecretField::ote_password)[0] != '\0';
            const auto port = record.settings.timing.ote_port;
            return validate_access(record.settings, record.credential.bootstrap != 0,
                                   ote_enabled && port == 80, ote_enabled && port == 443);
        }

        template <size_t N>
        void random_hex(char (&output)[N])
        {
            static_assert(N % 2 == 1);
            uint8_t bytes[N / 2];
            esp_fill_random(bytes, sizeof(bytes));
            encode_hex(bytes, sizeof(bytes), output);
            mbedtls_platform_zeroize(bytes, sizeof(bytes));
        }

        psa_status_t hash_password(const char *password, const Credential &credential, std::array<uint8_t, 32> &hash)
        {
            psa_key_derivation_operation_t op = PSA_KEY_DERIVATION_OPERATION_INIT;
            auto result = psa_key_derivation_setup(&op, PSA_ALG_PBKDF2_HMAC(PSA_ALG_SHA_256));
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_input_integer(&op, PSA_KEY_DERIVATION_INPUT_COST, password_cost);
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_input_bytes(&op, PSA_KEY_DERIVATION_INPUT_SALT, credential.salt.data(), credential.salt.size());
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_input_bytes(&op, PSA_KEY_DERIVATION_INPUT_PASSWORD,
                                                        reinterpret_cast<const uint8_t *>(password), std::strlen(password));
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_output_bytes(&op, hash.data(), hash.size());
            psa_key_derivation_abort(&op);
            if (result != PSA_SUCCESS)
                ESP_LOGE(tag, "WebUI password derivation failed (%ld)", static_cast<long>(result));
            return result;
        }

        bool make_credential(const char *password, bool bootstrap, Credential &credential)
        {
            esp_fill_random(credential.salt.data(), credential.salt.size());
            credential.bootstrap = bootstrap;
            return hash_password(password, credential, credential.hash) == PSA_SUCCESS;
        }

        bool verify_password(const char *password)
        {
            if (password == nullptr || std::strlen(password) < min_password_length ||
                std::strlen(password) > max_password_length)
                return false;
            std::array<uint8_t, 32> hash{};
            const Credential &credential = s_state.record.credential;
            const bool match = hash_password(password, credential, hash) == PSA_SUCCESS &&
                               mbedtls_ct_memcmp(hash.data(), credential.hash.data(), hash.size()) == 0;
            mbedtls_platform_zeroize(hash.data(), hash.size());
            return match;
        }

        esp_err_t open_storage(nvs_open_mode_t mode, nvs_handle_t &nvs)
        {
            return nvs_open_from_partition(s_storage_partition, storage_namespace, mode, &nvs);
        }

        bool old_storage_exists()
        {
            nvs_iterator_t entry = nullptr;
            const bool found = nvs_entry_find(NVS_DEFAULT_PART_NAME, storage_namespace, NVS_TYPE_ANY, &entry) == ESP_OK;
            nvs_release_iterator(entry);
            return found;
        }

        // Copies the WebUI records from the shared nvs partition once; the marker stops a later boot
        // from replacing newer records with old copies if removing those copies fails.
        esp_err_t copy_old_storage(nvs_handle_t to)
        {
            nvs_handle_t from = 0;
            nvs_iterator_t entry = nullptr;
            auto result = nvs_entry_find(NVS_DEFAULT_PART_NAME, storage_namespace, NVS_TYPE_ANY, &entry);
            if (result == ESP_ERR_NVS_NOT_FOUND)
                return ESP_OK;
            if (result == ESP_OK)
                result = nvs_open(storage_namespace, NVS_READONLY, &from);
            while (result == ESP_OK)
            {
                nvs_entry_info_t info{};
                result = nvs_entry_info(entry, &info);
                if (result == ESP_OK && info.type != NVS_TYPE_BLOB)
                    ESP_LOGW(tag, "Unused WebUI record %s was not moved", info.key);
                else if (result == ESP_OK)
                {
                    size_t size = 0;
                    result = nvs_get_blob(from, info.key, nullptr, &size);
                    const std::unique_ptr<uint8_t[]> value{result == ESP_OK ? new (std::nothrow) uint8_t[size + 1] : nullptr};
                    if (result == ESP_OK && !value)
                        result = ESP_ERR_NO_MEM;
                    if (result == ESP_OK)
                        result = nvs_get_blob(from, info.key, value.get(), &size);
                    if (result == ESP_OK)
                        result = nvs_set_blob(to, info.key, value.get(), size);
                    if (value)
                        mbedtls_platform_zeroize(value.get(), size + 1);
                    if (result != ESP_OK)
                        break;
                }
                result = nvs_entry_next(&entry);
            }
            nvs_release_iterator(entry);
            if (from != 0)
                nvs_close(from);
            return result == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : result;
        }

        bool partition_marker_present()
        {
            nvs_handle_t nvs = 0;
            uint8_t value = 0;
            const bool present = nvs_open(partition_marker_namespace, NVS_READONLY, &nvs) == ESP_OK &&
                                 nvs_get_u8(nvs, partition_marker_key, &value) == ESP_OK && value != 0;
            if (nvs != 0)
                nvs_close(nvs);
            return present;
        }

        void save_partition_marker()
        {
            nvs_handle_t nvs = 0;
            auto result = nvs_open(partition_marker_namespace, NVS_READWRITE, &nvs);
            if (result == ESP_OK)
            {
                result = nvs_set_u8(nvs, partition_marker_key, 1);
                if (result == ESP_OK)
                    result = nvs_commit(nvs);
                nvs_close(nvs);
            }
            if (result != ESP_OK)
                ESP_LOGW(tag, "Could not record that the %s partition is in use: %s", storage_partition, esp_err_to_name(result));
        }

        bool prepare_storage()
        {
            auto result = nvs_flash_init_partition(storage_partition);
            if (result == ESP_ERR_NOT_FOUND)
            {
                ESP_LOGW(tag, "No %s partition: WebUI records stay in the smaller nvs partition until a serial flash installs the new partition table",
                         storage_partition);
                return true;
            }
            const bool old_records = old_storage_exists();
            const bool in_use = partition_marker_present();
            // Until this firmware has used the partition it holds nothing of value (for example, data left in that
            // flash region by an older partition layout), so unusable contents may be cleared.
            if ((result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) && !in_use)
            {
                ESP_LOGW(tag, "Formatting the %s partition before first use", storage_partition);
                result = nvs_flash_erase_partition(storage_partition);
                if (result == ESP_OK)
                    result = nvs_flash_init_partition(storage_partition);
            }
            if (result != ESP_OK)
            {
                ESP_LOGE(tag, "WebUI storage partition %s unavailable: %s%s", storage_partition, esp_err_to_name(result),
                         in_use ? "; its records were retained" : "");
                return false;
            }
            nvs_handle_t to = 0;
            result = nvs_open_from_partition(storage_partition, storage_namespace, NVS_READWRITE, &to);
            if (result != ESP_OK)
            {
                ESP_LOGE(tag, "WebUI storage partition %s unavailable: %s", storage_partition, esp_err_to_name(result));
                return false;
            }
            uint8_t moved = 0;
            size_t size = sizeof(moved);
            if (nvs_get_blob(to, moved_key, &moved, &size) != ESP_OK)
            {
                moved = 1;
                result = copy_old_storage(to);
                if (result == ESP_OK)
                    result = nvs_set_blob(to, moved_key, &moved, sizeof(moved));
                if (result == ESP_OK)
                    result = nvs_commit(to);
                if (result != ESP_OK)
                {
                    nvs_close(to);
                    // The originals are intact; keep using them and retry the move at the next boot.
                    ESP_LOGE(tag, "Could not move WebUI records to %s (%s); using the nvs partition", storage_partition,
                             esp_err_to_name(result));
                    return true;
                }
                if (old_records)
                    ESP_LOGI(tag, "WebUI records moved to the %s partition", storage_partition);
            }
            nvs_close(to);
            s_storage_partition = storage_partition;
            if (!in_use)
                save_partition_marker();
            if (old_records)
            {
                nvs_handle_t from = 0;
                result = nvs_open(storage_namespace, NVS_READWRITE, &from);
                if (result == ESP_OK)
                {
                    result = nvs_erase_all(from);
                    if (result == ESP_OK)
                        result = nvs_commit(from);
                    nvs_close(from);
                }
                if (result != ESP_OK)
                    ESP_LOGW(tag, "Could not remove the old WebUI records from nvs: %s", esp_err_to_name(result));
            }
            return true;
        }

        esp_err_t write_blob(const char *key, const void *value, size_t size)
        {
            nvs_handle_t nvs = 0;
            auto result = open_storage(NVS_READWRITE, nvs);
            if (result == ESP_OK)
            {
                result = nvs_set_blob(nvs, key, value, size);
                if (result == ESP_OK)
                    result = nvs_commit(nvs);
                nvs_close(nvs);
            }
            if (result != ESP_OK)
                ESP_LOGE(tag, "WebUI record write failed (%s): %s", key, esp_err_to_name(result));
            return result;
        }

        esp_err_t read_blob(const char *key, void *value, size_t &size)
        {
            nvs_handle_t nvs = 0;
            auto result = open_storage(NVS_READONLY, nvs);
            if (result == ESP_OK)
            {
                result = nvs_get_blob(nvs, key, value, &size);
                nvs_close(nvs);
            }
            return result;
        }

        esp_err_t read_drafts(size_t index, char *value, size_t &size)
        {
            const auto result = read_blob(draft_keys[index], value, size);
            if (result == ESP_ERR_NVS_NOT_FOUND)
                size = 0;
            return result == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : result;
        }

        // NVS skips rewriting an unchanged blob, so repeated saves of the same proposals do not wear flash.
        esp_err_t store_drafts(size_t index, const char *value)
        {
            nvs_handle_t nvs = 0;
            auto result = open_storage(NVS_READWRITE, nvs);
            if (result != ESP_OK)
                return result;
            if (*value == '\0')
            {
                result = nvs_erase_key(nvs, draft_keys[index]);
                result = result == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : result == ESP_OK ? nvs_commit(nvs)
                                                                                     : result;
            }
            else
            {
                result = nvs_set_blob(nvs, draft_keys[index], value, std::strlen(value));
                if (result == ESP_OK)
                    result = nvs_commit(nvs);
            }
            nvs_close(nvs);
            if (result != ESP_OK)
                ESP_LOGE(tag, "WebUI proposal storage failed (%s): %s", draft_keys[index], esp_err_to_name(result));
            return result;
        }

        void erase_drafts(bool secret)
        {
            for (size_t index = 0; index < (secret ? std::size(draft_keys) : 1); ++index)
                store_drafts(index, "");
        }

        // Leaves storage as a first boot finds it. The move marker is kept so records left in the
        // shared nvs partition by an earlier layout are never copied back.
        bool erase_all_records()
        {
            nvs_handle_t nvs = 0;
            auto result = open_storage(NVS_READWRITE, nvs);
            if (result == ESP_OK)
            {
                result = nvs_erase_all(nvs);
                if (result == ESP_OK && std::strcmp(s_storage_partition, storage_partition) == 0)
                {
                    const uint8_t moved = 1;
                    result = nvs_set_blob(nvs, moved_key, &moved, sizeof(moved));
                }
                if (result == ESP_OK)
                    result = nvs_commit(nvs);
                nvs_close(nvs);
            }
            if (result != ESP_OK)
                ESP_LOGE(tag, "WebUI factory reset could not erase its records: %s", esp_err_to_name(result));
            return result == ESP_OK;
        }

        bool commit(const Record &candidate)
        {
            if (s_state.storage_fault.load())
                return false;
            const auto stage = [](uint8_t slot, EncodedRecord &&bytes)
            {
                const auto result = write_blob(settings_keys[slot], bytes.data(), bytes.size());
                mbedtls_platform_zeroize(bytes.data(), bytes.size());
                return result == ESP_OK;
            };
            const auto activate = [](uint8_t slot)
            {
                return write_blob(settings_selector, &slot, sizeof(slot)) == ESP_OK;
            };
            const auto result = commit_record(s_state.active_slot, s_state.record, candidate, stage, activate);
            if (result == CommitResult::activation_failed)
            {
                // A flash failure can leave either selector visible. Keep both records
                // intact and refuse further writes until reloading the selector at boot.
                s_state.storage_fault.store(true);
                ESP_LOGE(tag, "WebUI configuration fault: restart from the physical console to reload the committed slot");
            }
            if (result != CommitResult::ok)
                return false;
            random_hex(s_state.revision);
            return true;
        }

        bool provision_password(Record candidate)
        {
            // The first-use password is fixed and documented; the bootstrap flag forces a change at first sign-in.
            const bool success = make_credential(default_password, true, candidate.credential) && commit(candidate);
            if (success)
            {
                std::printf("\nLocal WebUI password set to the default '%s'; change it at first sign-in.\n", default_password);
                std::fflush(stdout);
            }
            mbedtls_platform_zeroize(&candidate.credential, sizeof(candidate.credential));
            return success;
        }

        bool read_boot_settings(const Settings &defaults)
        {
            uint8_t active = no_active_slot;
            size_t size = sizeof(active);
            const auto selector_result = read_blob(settings_selector, &active, size);
            if (selector_result == ESP_ERR_NVS_NOT_FOUND)
            {
                s_state.fresh = true;
                return true;
            }
            if (selector_result != ESP_OK || size != sizeof(active) || active >= std::size(settings_keys))
            {
                ESP_LOGE(tag, "WebUI disabled: configuration selector missing or unreadable (%s)", esp_err_to_name(selector_result));
                return false;
            }
            // Runs on the small app_main stack, where decode() already needs a full Record candidate.
            const std::unique_ptr<uint8_t[]> buffer{new (std::nothrow) uint8_t[max_record_size]};
            if (!buffer)
            {
                ESP_LOGE(tag, "WebUI disabled: no memory to read the saved configuration");
                return false;
            }
            uint8_t *const bytes = buffer.get();
            size = max_record_size;
            const auto settings_result = read_blob(settings_keys[active], bytes, size);
            if (settings_result != ESP_OK)
            {
                mbedtls_platform_zeroize(bytes, max_record_size);
                ESP_LOGE(tag, "WebUI disabled: selected configuration missing or unreadable (%s)", esp_err_to_name(settings_result));
                return false;
            }
            const auto result = decode(bytes, size, defaults, s_state.record);
            // Set when a later firmware's decoder accepts an older schema; initialize() then rewrites it.
            s_state.record_rewrite_pending = result == DecodeResult::ok && bytes[3] != schema_version;
            mbedtls_platform_zeroize(bytes, max_record_size);
            if (result != DecodeResult::ok)
            {
                ESP_LOGE(tag, "WebUI disabled: %s settings schema; record retained",
                         result == DecodeResult::unsupported ? "unsupported" : "corrupt");
                return false;
            }
            if (const char *problem = validate_network(s_state.record.settings.network); problem != nullptr)
            {
                ESP_LOGE(tag, "WebUI disabled: invalid saved network settings; record retained. %s", problem);
                return false;
            }
            if (!valid_mqtt_broker(s_state.record.settings.device.mqtt_broker.data()))
            {
                ESP_LOGE(tag, "WebUI disabled: invalid saved MQTT broker; record retained");
                return false;
            }
            for (const auto &field : timing_fields)
                if (!load_shedding_field(field) && s_state.record.settings.timing.*field.value > timing_maximum(field))
                {
                    ESP_LOGE(tag, "WebUI disabled: saved %s exceeds this firmware's limit; record retained", field.id);
                    return false;
                }
            if (!supported_ip_mode(s_state.record.settings.ip_mode, PreferIPvX, l2_only_supported))
            {
                ESP_LOGE(tag, "WebUI disabled: saved IP mode exceeds this build's network options; record retained");
                return false;
            }
            if (const char *problem = access_problem(s_state.record); problem != nullptr)
            {
                ESP_LOGE(tag, "WebUI disabled: invalid saved access settings; record retained. %s", problem);
                return false;
            }
            if (const char *problem = key_problem(s_state.record.settings); problem != nullptr)
            {
                ESP_LOGE(tag, "WebUI disabled: invalid saved key configuration; record retained. %s", problem);
                return false;
            }
            if (const char *problem = service_problem(s_state.record.settings); problem != nullptr)
            {
                ESP_LOGE(tag, "WebUI disabled: invalid saved service settings; record retained. %s", problem);
                return false;
            }
            for (const auto &field : timing_fields)
            {
                if (!load_shedding_field(field))
                    continue;
                auto &saved = s_state.record.settings.timing.*field.value;
                const auto limit = timing_maximum(field);
                if (saved <= limit)
                    continue;
                ESP_LOGW(tag, "Saved %s (%lu requests/s) exceeds this firmware's limit; "
                              "the stored value will be lowered to %lu requests/s",
                         field.id, static_cast<unsigned long>(saved), static_cast<unsigned long>(limit));
                saved = limit;
                s_state.record_rewrite_pending = true;
            }
            s_state.active_slot = active;
            s_state.boot_settings = s_state.record.settings;
            s_ptp_active_key.store(s_state.boot_settings.keys.ptp_active, std::memory_order_release);
            ntpAuthenticationRequired = s_state.boot_settings.ntp_authentication_required != 0;
            ntpAuthenticationEnabled = s_state.boot_settings.ntp_authentication_enabled != 0;
            apply_live_services(s_state.boot_settings.services);
            apply_live_mqtt(s_state.boot_settings);
            apply_live_ote(s_state.boot_settings);
            if (!apply_live_display(s_state.boot_settings))
                return false;
            return true;
        }

        bool load_certificate()
        {
            const uint8_t slot = s_state.record.settings.certificate_slot;
            mbedtls_platform_zeroize(&s_state.uploaded, sizeof(s_state.uploaded));
            if (slot != 0)
            {
                size_t size = sizeof(s_state.uploaded);
                const auto result = read_blob(certificate_keys[slot - 1], &s_state.uploaded, size);
                if (result != ESP_OK || size != sizeof(s_state.uploaded) ||
                    inspect_identity(s_state.uploaded.certificate, s_state.uploaded.private_key, 0, s_state.certificate) != ESP_OK)
                {
                    mbedtls_platform_zeroize(&s_state.uploaded, sizeof(s_state.uploaded));
                    ESP_LOGE(tag, "WebUI disabled: selected TLS identity is invalid or unreadable; use webui self-signed-certificate-reset");
                    return false;
                }
            }
            else if (inspect_identity(s_state.identity.certificate, s_state.identity.private_key, 0, s_state.certificate) != ESP_OK)
            {
                ESP_LOGE(tag, "WebUI disabled: self-signed TLS identity could not be verified");
                return false;
            }
            std::printf("\nWebUI %s certificate SHA-256: %s\n", slot == 0 ? "self-signed" : "uploaded",
                        s_state.certificate.fingerprint);
            std::fflush(stdout);
            return true;
        }

        bool initialize()
        {
            if (psa_crypto_init() != PSA_SUCCESS)
            {
                ESP_LOGE(tag, "WebUI disabled: could not initialize cryptography");
                return false;
            }
            size_t size = sizeof(s_state.identity);
            auto identity_result = read_blob(identity_key, &s_state.identity, size);
            if ((identity_result != ESP_OK && identity_result != ESP_ERR_NVS_NOT_FOUND) ||
                (identity_result == ESP_OK && size != sizeof(s_state.identity)))
            {
                ESP_LOGE(tag, "Web UI HTTPS disabled: unreadable TLS identity (%s)", esp_err_to_name(identity_result));
                if (s_state.fresh)
                    return false;
                identity_result = ESP_ERR_INVALID_STATE;
            }
            if (s_state.fresh)
            {
                if (identity_result != ESP_ERR_NVS_NOT_FOUND)
                {
                    ESP_LOGE(tag, "WebUI disabled: settings record missing beside an existing TLS identity");
                    return false;
                }
                if (!provision_password(s_state.record))
                    return false;
            }
            if (s_state.record_rewrite_pending)
            {
                if (!commit(s_state.record))
                {
                    ESP_LOGE(tag, "WebUI disabled: could not persist the updated settings record");
                    return false;
                }
                s_state.record_rewrite_pending = false;
            }

            if (identity_result == ESP_ERR_NVS_NOT_FOUND)
            {
                s_state.identity_pending = true;
                std::printf("\nWebUI self-signed HTTPS certificate will be created when Ethernet is ready and GNSS time is available.\n");
            }
            if (identity_result == ESP_OK ||
                (identity_result == ESP_ERR_NVS_NOT_FOUND && s_state.record.settings.certificate_slot != 0))
                s_state.certificate_ready = load_certificate();
            else if (identity_result != ESP_ERR_NVS_NOT_FOUND)
                mbedtls_platform_zeroize(&s_state.identity, sizeof(s_state.identity));
            std::printf("WebUI serial commands: webui recover, webui network-defaults, webui access-defaults, webui self-signed-certificate-reset, webui http-bypass, webui enable, webui authorize, webui factory-reset\n");
            if (s_state.boot_settings.enabled != webui_disabled && s_state.boot_settings.login_required &&
                s_state.record.credential.bootstrap != 0)
                ESP_LOGW(tag, "WebUI password is the default '%s'; change it at first sign-in.", default_password);
            random_hex(s_state.revision);
            return true;
        }

        void invalidate_sessions()
        {
            for (auto &session : s_state.sessions)
                session = {};
            s_state.takeover = {};
        }

        void secure_headers(httpd_req_t *request)
        {
            httpd_resp_set_hdr(request, "Cache-Control", "no-store");
            httpd_resp_set_hdr(request, "X-Content-Type-Options", "nosniff");
            httpd_resp_set_hdr(request, "X-Frame-Options", "DENY");
            httpd_resp_set_hdr(request, "Referrer-Policy", "no-referrer");
            httpd_resp_set_hdr(request, "Content-Security-Policy",
                               "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self'; "
                               "connect-src 'self'; frame-ancestors 'none'; form-action 'self'; base-uri 'none'");
        }

        esp_err_t json_response(httpd_req_t *request, const char *body)
        {
            secure_headers(request);
            httpd_resp_set_type(request, "application/json");
            return httpd_resp_sendstr(request, body);
        }

        esp_err_t error(httpd_req_t *request, const char *code, const char *message)
        {
            char body[224];
            std::snprintf(body, sizeof(body), "{\"error\":\"%s\"}", message);
            httpd_resp_set_status(request, code);
            return json_response(request, body);
        }

        // Marks an error the WebUI reports in a dialog because it depends on the device's GNSS date and time.
        esp_err_t gnss_time_error(httpd_req_t *request, const char *code, const char *message)
        {
            char body[320];
            std::snprintf(body, sizeof(body), "{\"error\":\"%s\",\"gnssTime\":true}", message);
            httpd_resp_set_status(request, code);
            return json_response(request, body);
        }

        esp_err_t reject_without_draining(httpd_req_t *request, const char *code, const char *message)
        {
            if (request->content_len == 0)
                return error(request, code, message);
            // A successful HTTPD handler would try to drain the unread request body.
            httpd_resp_set_hdr(request, "Connection", "close");
            error(request, code, message);
            return ESP_FAIL;
        }

        const char *cookie_name(Transport transport)
        {
            return transport == Transport::https ? https_cookie : http_cookie;
        }

        bool read_cookie_token(httpd_req_t *request, const char *name, char (&token)[sizeof(Session::token)])
        {
            char cookie[256];
            const size_t name_length = std::strlen(name);
            if (httpd_req_get_hdr_value_str(request, "Cookie", cookie, sizeof(cookie)) != ESP_OK)
                return false;
            for (char *item = cookie; item != nullptr;)
            {
                char *end = std::strchr(item, ';');
                if (end != nullptr)
                    *end++ = '\0';
                while (*item == ' ')
                    ++item;
                if (std::strncmp(item, name, name_length) == 0)
                {
                    const char *value = item + name_length;
                    if (std::strlen(value) != sizeof(token) - 1)
                        return false;
                    std::memcpy(token, value, sizeof(token));
                    return true;
                }
                item = end;
            }
            return false;
        }

        bool session_expired(const Session &session, int64_t now)
        {
            const auto timeout = s_state.record.settings.automatic_timeout_minutes;
            return session.token[0] == '\0' || (timeout != 0 && now - session.used >= timeout * 60 * second);
        }

        Session *get_session(httpd_req_t *request, Transport transport)
        {
            char token[sizeof(Session::token)];
            if (!read_cookie_token(request, cookie_name(transport), token))
                return nullptr;
            const int64_t now = esp_timer_get_time();
            for (auto &session : s_state.sessions)
            {
                if (session_expired(session, now))
                {
                    session = {};
                    continue;
                }
                if (session.transport == transport && mbedtls_ct_memcmp(token, session.token, sizeof(token) - 1) == 0)
                    return &session;
            }
            return nullptr;
        }

        Session &new_session(Transport transport)
        {
            Session *slot = &s_state.sessions[0];
            for (auto &session : s_state.sessions)
            {
                if (session.used < slot->used)
                    slot = &session;
            }
            random_hex(slot->token);
            random_hex(slot->csrf);
            slot->issued = slot->used = esp_timer_get_time();
            slot->transport = transport;
            return *slot;
        }

        void set_session_cookie(httpd_req_t *request, Transport transport, const Session *session, char (&cookie)[128])
        {
            std::snprintf(cookie, sizeof(cookie), "%s%s%s%s", cookie_name(transport),
                          session != nullptr ? session->token : "; Max-Age=0", cookie_flags,
                          transport == Transport::https ? "; Secure" : "");
            httpd_resp_set_hdr(request, "Set-Cookie", cookie);
        }

        esp_err_t session_response(httpd_req_t *request, const Session *session)
        {
            if (session == nullptr)
                return json_response(request, "{\"authenticated\":false}");
            const auto timeout = s_state.record.settings.automatic_timeout_minutes;
            const int64_t remaining_ms = timeout == 0 ? 0 : std::max<int64_t>(0, timeout * 60 * second - (esp_timer_get_time() - session->used)) / 1000;
            char body[256];
            std::snprintf(body, sizeof(body), "{\"authenticated\":true,\"csrf\":\"%s\",\"bootstrap\":%s,\"loginBypass\":%s,"
                                              "\"automaticTimeoutMinutes\":%u,\"idleRemainingMs\":%lld}",
                          session->csrf, s_state.record.credential.bootstrap ? "true" : "false",
                          s_state.boot_settings.login_required ? "false" : "true",
                          static_cast<unsigned>(timeout), static_cast<long long>(remaining_ms));
            return json_response(request, body);
        }

        esp_err_t logout(httpd_req_t *request, Transport transport, Session &session)
        {
            session = {};
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            return session_response(request, nullptr);
        }

        Session *active_session()
        {
            const int64_t now = esp_timer_get_time();
            for (auto &session : s_state.sessions)
            {
                if (!session_expired(session, now))
                    return &session;
                session = {};
            }
            return nullptr;
        }

        // The session a confirmed takeover is waiting to sign out, while that handoff is under way.
        bool handoff_target(const Session &session)
        {
            const auto &takeover = s_state.takeover;
            return takeover.handoff_until != 0 && esp_timer_get_time() < takeover.expires && session.token[0] != '\0' &&
                   mbedtls_ct_memcmp(session.token, takeover.target, sizeof(takeover.target) - 1) == 0;
        }

        void replace_session(Session &session)
        {
            std::memcpy(s_state.replaced, session.token, sizeof(s_state.replaced));
            s_state.replaced_transport = session.transport;
            session = {};
        }

        bool replaced_session(httpd_req_t *request, Transport transport)
        {
            char token[sizeof(Session::token)];
            return s_state.replaced[0] != '\0' && s_state.replaced_transport == transport &&
                   read_cookie_token(request, cookie_name(transport), token) &&
                   mbedtls_ct_memcmp(token, s_state.replaced, sizeof(token) - 1) == 0;
        }

        // A periodic check from a signed-in page must never create a session or start a takeover.
        bool session_check(httpd_req_t *request)
        {
            char value[2];
            return httpd_req_get_hdr_value_str(request, "X-WebUI-Check", value, sizeof(value)) == ESP_OK &&
                   std::strcmp(value, "1") == 0;
        }

        esp_err_t start_session(httpd_req_t *request, Transport transport)
        {
            mbedtls_platform_zeroize(&s_state.takeover, sizeof(s_state.takeover));
            s_state.takeover = {};
            const auto &session = new_session(transport);
            char cookie[128];
            set_session_cookie(request, transport, &session, cookie);
            return session_response(request, &session);
        }

        bool same_origin(httpd_req_t *request, Transport transport)
        {
            char host[128];
            char origin[144];
            if (httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) != ESP_OK ||
                httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK || host[0] == '\0')
                return false;
            for (const char *p = host; *p; ++p)
            {
                const char c = *p;
                if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                      c == '-' || c == '.' || c == ':' || c == '[' || c == ']'))
                    return false;
            }
            const char *scheme = transport == Transport::https ? "https://" : "http://";
            const size_t length = std::strlen(scheme);
            return std::strncmp(origin, scheme, length) == 0 && strcasecmp(origin + length, host) == 0;
        }

        bool valid_bypass_host(httpd_req_t *request, Transport transport)
        {
            char host[128];
            if (httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) != ESP_OK)
                return false;
            const bool bracketed = *host == '[';
            char *start = host + (bracketed ? 1 : 0);
            char *end = std::strchr(start, bracketed ? ']' : ':');
            const char *port = transport == Transport::https ? "443" : "80";
            if (end != nullptr)
            {
                const char *suffix = end + (bracketed ? 1 : 0);
                if (*suffix != '\0' && (*suffix != ':' || std::strcmp(suffix + 1, port) != 0))
                    return false;
                *end = '\0';
            }
            else if (bracketed)
                return false;
            char mdns[70];
            std::snprintf(mdns, sizeof(mdns), "%s.local", effective_network().get(NetworkField::host));
            if (!bracketed && strcasecmp(start, mdns) == 0)
                return true;

            sockaddr_storage local{};
            socklen_t address_length = sizeof(local);
            if (getsockname(httpd_req_to_sockfd(request), reinterpret_cast<sockaddr *>(&local), &address_length) != 0)
                return false;
            in_addr ipv4{};
            if (!bracketed && inet_pton(AF_INET, start, &ipv4) == 1)
            {
                if (local.ss_family == AF_INET)
                    return ipv4.s_addr == reinterpret_cast<const sockaddr_in &>(local).sin_addr.s_addr;
                if (local.ss_family == AF_INET6)
                {
                    const auto &v6 = reinterpret_cast<const sockaddr_in6 &>(local).sin6_addr;
                    return IN6_IS_ADDR_V4MAPPED(&v6) && std::memcmp(v6.s6_addr + 12, &ipv4, sizeof(ipv4)) == 0;
                }
            }
            in6_addr ipv6{};
            return bracketed && local.ss_family == AF_INET6 && inet_pton(AF_INET6, start, &ipv6) == 1 &&
                   std::memcmp(&ipv6, &reinterpret_cast<const sockaddr_in6 &>(local).sin6_addr, sizeof(ipv6)) == 0;
        }

        bool valid_csrf(httpd_req_t *request, const Session &session)
        {
            char token[sizeof(Session::csrf)];
            return httpd_req_get_hdr_value_str(request, "X-CSRF-Token", token, sizeof(token)) == ESP_OK &&
                   std::strlen(token) == sizeof(token) - 1 &&
                   mbedtls_ct_memcmp(token, session.csrf, sizeof(token) - 1) == 0;
        }

        const char *login_cookie_name(Transport transport)
        {
            return transport == Transport::https ? https_login_cookie : http_login_cookie;
        }

        bool valid_login_csrf(httpd_req_t *request, Transport transport)
        {
            char cookie[sizeof(Session::token)];
            char header[sizeof(cookie)];
            return read_cookie_token(request, login_cookie_name(transport), cookie) &&
                   httpd_req_get_hdr_value_str(request, "X-CSRF-Token", header, sizeof(header)) == ESP_OK &&
                   std::strlen(header) == sizeof(header) - 1 && mbedtls_ct_memcmp(header, cookie, sizeof(cookie) - 1) == 0;
        }

        esp_err_t login_challenge_response(httpd_req_t *request, Transport transport, const char *ticket = nullptr,
                                           bool replaced = false)
        {
            // Keep anonymous challenges out of the authenticated session pool.
            char token[sizeof(Session::token)];
            random_hex(token);
            char cookie[160];
            std::snprintf(cookie, sizeof(cookie), "%s%s%s; Max-Age=120%s", login_cookie_name(transport), token,
                          cookie_flags, transport == Transport::https ? "; Secure" : "");
            httpd_resp_set_hdr(request, "Set-Cookie", cookie);
            char body[200];
            std::snprintf(body, sizeof(body), "{\"authenticated\":false,\"csrf\":\"%s\"%s%s%s%s}", token,
                          ticket != nullptr ? ",\"takeover\":\"" : "", ticket != nullptr ? ticket : "",
                          ticket != nullptr ? "\"" : "", replaced ? ",\"replaced\":true" : "");
            return json_response(request, body);
        }

        esp_err_t offer_takeover(httpd_req_t *request, Transport transport, const Session &other)
        {
            auto &takeover = s_state.takeover;
            const int64_t now = esp_timer_get_time();
            if (takeover.handoff_until != 0 && now < takeover.expires)
            {
                httpd_resp_set_hdr(request, "Retry-After", "1");
                return error(request, "503 Service Unavailable", "Another sign-in is taking over. Retry shortly.");
            }
            // A newer offer replaces an unconfirmed one.
            takeover = {};
            random_hex(takeover.ticket);
            std::memcpy(takeover.target, other.token, sizeof(takeover.target));
            takeover.transport = transport;
            takeover.expires = now + takeover_confirm_window;
            return login_challenge_response(request, transport, takeover.ticket);
        }

        esp_err_t sign_in(httpd_req_t *request, Transport transport, const Session *own)
        {
            const Session *other = active_session();
            if (other != nullptr && other != own)
                return offer_takeover(request, transport, *other);
            return start_session(request, transport);
        }

        esp_err_t continue_takeover(httpd_req_t *request, Transport transport, const char *ticket)
        {
            auto &takeover = s_state.takeover;
            const int64_t now = esp_timer_get_time();
            if (takeover.ticket[0] == '\0' || takeover.transport != transport || now >= takeover.expires ||
                std::strlen(ticket) != sizeof(takeover.ticket) - 1 ||
                mbedtls_ct_memcmp(ticket, takeover.ticket, sizeof(takeover.ticket) - 1) != 0)
                return error(request, "409 Conflict", "This sign-in request expired or was replaced. Sign in again.");
            Session *active = active_session();
            if (active != nullptr && mbedtls_ct_memcmp(active->token, takeover.target, sizeof(takeover.target) - 1) != 0)
                return error(request, "409 Conflict", "This sign-in request expired or was replaced. Sign in again.");
            if (active != nullptr && takeover.handoff_until == 0)
                takeover.handoff_until = now + handoff_grace;
            if (active != nullptr && now < takeover.handoff_until)
            {
                takeover.expires = now + takeover_poll_window;
                return json_response(request, "{\"authenticated\":false,\"takeoverPending\":true}");
            }
            // The old page did not confirm in time; it keeps whatever proposals it had already saved.
            if (active != nullptr)
                replace_session(*active);
            return start_session(request, transport);
        }

        int hex_digit(char c)
        {
            if (c >= '0' && c <= '9')
                return c - '0';
            if (c >= 'a' && c <= 'f')
                return c - 'a' + 10;
            if (c >= 'A' && c <= 'F')
                return c - 'A' + 10;
            return -1;
        }

        bool decode_form_value(char *text)
        {
            char *out = text;
            while (*text)
            {
                unsigned char c = *text++;
                if (c == '+')
                    c = ' ';
                else if (c == '%')
                {
                    if (text[0] == '\0' || text[1] == '\0')
                        return false;
                    const int hi = hex_digit(text[0]);
                    const int lo = hex_digit(text[1]);
                    if (hi < 0 || lo < 0)
                        return false;
                    c = static_cast<unsigned char>((hi << 4) | lo);
                    text += 2;
                }
                if (c < 0x20 || c == 0x7f)
                    return false;
                *out++ = c;
            }
            *out = '\0';
            return true;
        }

        struct Form
        {
            struct Pair
            {
                const char *name;
                const char *value;
            };
            char body[max_form_body + 1]{};
            Pair fields[max_form_fields]{};
            size_t count = 0;

            void clear()
            {
                mbedtls_platform_zeroize(body, sizeof(body));
                count = 0;
            }

            const char *find(const char *name) const
            {
                for (size_t i = 0; i < count; ++i)
                {
                    if (std::strcmp(fields[i].name, name) == 0)
                        return fields[i].value;
                }
                return nullptr;
            }

            bool read(httpd_req_t *request)
            {
                char type[48];
                if (httpd_req_get_hdr_value_str(request, "Content-Type", type, sizeof(type)) != ESP_OK ||
                    std::strcmp(type, content_type) != 0 || request->content_len >= sizeof(body))
                    return false;
                size_t received = 0;
                const int64_t deadline = esp_timer_get_time() + 4 * second;
                while (received < request->content_len)
                {
                    if (esp_timer_get_time() >= deadline)
                        return false;
                    const int result = httpd_req_recv(request, body + received, request->content_len - received);
                    if (result <= 0)
                        return false;
                    received += result;
                }
                if (std::memchr(body, '\0', received) != nullptr)
                    return false;
                for (char *name = body; *name;)
                {
                    char *end = std::strchr(name, '&');
                    if (end != nullptr)
                        *end++ = '\0';
                    char *value = std::strchr(name, '=');
                    if (value == nullptr || value == name || count == sizeof(fields) / sizeof(*fields))
                        return false;
                    *value++ = '\0';
                    if (!decode_form_value(name) || !decode_form_value(value) || find(name) != nullptr)
                        return false;
                    fields[count++] = {name, value};
                    if (end == nullptr)
                        break;
                    if (*end == '\0')
                        return false;
                    name = end;
                }
                return true;
            }
        };

        // Also count four control fields, three key fields, IP mode, MQTT port and retain.
        static_assert(std::size(editable) + timing_fields.size() + network_field_count + secret_field_count +
                              device_text_fields.size() + std::size(service_fields) + 11 <=
                          max_form_fields,
                      "The form must fit every setting and the four control fields in one commit");

        // The request gate serializes both transports and lets them share form storage.
        Form s_form;

        struct ClearForm
        {
            ~ClearForm() { s_form.clear(); }
        };

        struct CertificateBody
        {
            char bytes[max_certificate_body + 1]{};
            ~CertificateBody() { mbedtls_platform_zeroize(bytes, sizeof(bytes)); }
        };

        bool check_password_with_throttle(httpd_req_t *request, const char *password, esp_err_t &response, bool reauthentication = false,
                                          const char *rejection = nullptr)
        {
            const int64_t now = esp_timer_get_time();
            if (now < s_state.next_login)
            {
                httpd_resp_set_hdr(request, "Retry-After", "30");
                response = error(request, "429 Too Many Requests", "Too many password attempts. Retry shortly.");
                return false;
            }
            if (!verify_password(password))
            {
                if (s_state.failed_logins < 5)
                    ++s_state.failed_logins;
                s_state.next_login = esp_timer_get_time() + (s_state.failed_logins == 5 ? 30 : 1) * second;
                response = error(request, reauthentication ? "403 Forbidden" : "401 Unauthorized",
                                 rejection != nullptr ? rejection : "Password not accepted. If it is lost, use webui recover on the serial console.");
                return false;
            }
            s_state.failed_logins = 0;
            s_state.next_login = 0;
            return true;
        }

        bool authorize_sensitive(httpd_req_t *request, Transport transport, const char *proof, esp_err_t &response)
        {
            if (!s_state.boot_settings.login_required && transport == Transport::https && proof != nullptr &&
                s_state.authorize_until > esp_timer_get_time() &&
                std::strlen(proof) == sizeof(s_state.authorize_code) - 1 &&
                mbedtls_ct_memcmp(proof, s_state.authorize_code, sizeof(s_state.authorize_code) - 1) == 0)
            {
                s_state.authorize_until = 0;
                mbedtls_platform_zeroize(s_state.authorize_code, sizeof(s_state.authorize_code));
                return true;
            }
            // Login bypass only skips sign-in; the remembered administrator password still authorizes changes.
            return check_password_with_throttle(request, proof, response, true,
                                                s_state.boot_settings.login_required ? nullptr
                                                                                     : "Administrator password or webui authorize code not accepted. "
                                                                                       "Serial codes are single-use, expire after 60 seconds and require HTTPS.");
        }

        esp_err_t login(httpd_req_t *request, Transport transport, const Form &form, const Session *own)
        {
            if (form.count != 1 || form.find("password") == nullptr)
                return error(request, "400 Bad Request", "Expected one password field.");
            esp_err_t response = ESP_OK;
            // The password is checked before another session is disclosed or offered for takeover.
            if (!check_password_with_throttle(request, form.find("password"), response))
                return response;
            return sign_in(request, transport, own);
        }

        esp_err_t change_password(httpd_req_t *request, Transport transport, const Form &form)
        {
            const char *password = form.find("password");
            const char *old = form.find("oldPassword");
            if (form.count != 2 || password == nullptr || old == nullptr ||
                std::strlen(password) < min_password_length || std::strlen(password) > max_password_length ||
                std::strcmp(password, old) == 0)
                return error(request, "400 Bad Request", "Choose a different password of 6 to 128 bytes.");
            if (std::strcmp(password, default_password) == 0)
                return error(request, "400 Bad Request", "That password is reserved for system use. Choose a different password.");
            esp_err_t response = ESP_OK;
            if (!authorize_sensitive(request, transport, old, response))
                return response;
            Record candidate = s_state.record;
            const bool success = make_credential(password, false, candidate.credential) && commit(candidate);
            mbedtls_platform_zeroize(&candidate.credential, sizeof(candidate.credential));
            if (!success)
                return error(request, "500 Internal Server Error", "Could not save password. Check the physical console for recovery instructions.");
            invalidate_sessions();
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            return session_response(request, nullptr);
        }

        // Generates a self-signed identity from GNSS time and saves it as the built-in identity. The caller installs it.
        bool save_builtin_identity(Identity &fresh)
        {
            const std::time_t now = s_state.status().utc_epoch;
            if (now == 0)
                return false;
            const bool saved = generate_identity(fresh, s_state.boot_settings.network.get(NetworkField::host), now) == ESP_OK &&
                               write_blob(identity_key, &fresh, sizeof(fresh)) == ESP_OK;
            if (!saved)
                ESP_LOGE(tag, "WebUI could not generate or save the self-signed TLS identity");
            return saved;
        }

        void discard_identity(Identity *identity)
        {
            if (identity == nullptr)
                return;
            mbedtls_platform_zeroize(identity, sizeof(*identity));
            delete identity;
        }

        // Replaces the device self-signed certificate and enables HTTP so the new certificate can be
        // fetched and verified before it is trusted. The caller has authorized the request.
        esp_err_t reset_self_signed_certificate(httpd_req_t *request, Transport transport)
        {
            if (s_state.record.settings.certificate_slot != 0)
                return error(request, "409 Conflict", "Reset applies only while the device self-signed certificate is in use.");
            if (s_state.status().utc_epoch == 0)
                return gnss_time_error(request, "503 Service Unavailable",
                                       "The self-signed certificate cannot be reset until a valid GNSS date and time have been established.");
            if (!s_startup_complete.load(std::memory_order_acquire))
                return error(request, "503 Service Unavailable",
                             "A new self-signed certificate needs the WebUI to finish starting. Wait until the device is Open for Business, then try again.");
            Record candidate = s_state.record;
            candidate.settings.http_enabled = 1;
            if (const char *problem = access_problem(candidate); problem != nullptr)
            {
                char message[160];
                std::snprintf(message, sizeof(message), "Certificate not reset: %s", problem);
                return error(request, "400 Bad Request", message);
            }
            const Settings &running = s_state.boot_settings;
            if (!running.http_enabled && (running.features & feature_ote) != 0 &&
                running.secrets.get(SecretField::ote_password)[0] != '\0' && running.timing.ote_port == 80)
                return error(request, "400 Bad Request",
                             "Certificate not reset: the running OTE port conflicts with HTTP. Restart with a different OTE port first.");

            Identity *fresh = new (std::nothrow) Identity{};
            if (fresh == nullptr)
                return error(request, "503 Service Unavailable", "Insufficient memory. Retry shortly.");
            if (!save_builtin_identity(*fresh))
            {
                discard_identity(fresh);
                return error(request, "500 Internal Server Error", "Could not create or save a new self-signed certificate; the certificate was not changed.");
            }
            discard_identity(s_state.staged_identity.exchange(fresh));
            const bool http_saved = candidate.settings == s_state.record.settings || commit(candidate);
            if (http_saved)
                s_state.boot_settings.http_enabled = 1;
            invalidate_sessions();
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            const auto result = http_saved ? json_response(request, "{\"saved\":true,\"reconnect\":true}")
                                           : error(request, "500 Internal Server Error",
                                                   "New self-signed certificate saved, but HTTP access could not be enabled.");
            s_state.reload_certificate.store(true);
            return result;
        }

        esp_err_t change_certificate(httpd_req_t *request, Transport transport)
        {
            char type[32];
            if (httpd_req_get_hdr_value_str(request, "Content-Type", type, sizeof(type)) != ESP_OK ||
                std::strcmp(type, "application/octet-stream") != 0)
                return reject_without_draining(request, "415 Unsupported Media Type", "Expected a binary certificate request.");
            const std::unique_ptr<CertificateBody> payload{new (std::nothrow) CertificateBody};
            if (!payload)
                return reject_without_draining(request, "503 Service Unavailable", "Insufficient memory. Retry shortly.");
            size_t received = 0;
            const int64_t deadline = esp_timer_get_time() + 4 * second;
            while (received < request->content_len)
            {
                if (esp_timer_get_time() >= deadline)
                    return reject_without_draining(request, "408 Request Timeout", "Certificate request timed out.");
                const int length = httpd_req_recv(request, payload->bytes + received, request->content_len - received);
                if (length <= 0)
                    return reject_without_draining(request, "400 Bad Request", "Incomplete certificate request.");
                received += length;
            }
            CertificateRequest input;
            if (!parse_certificate_request(payload->bytes, received, input))
                return error(request, "400 Bad Request", "Invalid certificate request, password length or bundle size.");
            if (std::strcmp(input.revision, s_state.revision) != 0)
                return error(request, "409 Conflict", "Settings changed in another session. Refresh before retrying.");
            esp_err_t response = ESP_OK;
            if (!authorize_sensitive(request, transport, input.password, response))
                return response;
            if (input.reset)
                return reset_self_signed_certificate(request, transport);

            Record candidate = s_state.record;
            if (!input.revert)
            {
                const std::time_t now = s_state.status().utc_epoch;
                if (now == 0)
                    return gnss_time_error(request, "503 Service Unavailable",
                                           "The HTTPS certificate cannot be imported until a valid GNSS date and time have been established.");
                struct ClearIdentity
                {
                    void operator()(UploadedIdentity *value) const
                    {
                        mbedtls_platform_zeroize(value, sizeof(*value));
                        delete value;
                    }
                };
                const std::unique_ptr<UploadedIdentity, ClearIdentity> upload{new (std::nothrow) UploadedIdentity};
                if (!upload)
                    return error(request, "503 Service Unavailable", "Insufficient memory. Retry shortly.");
                std::memcpy(upload->certificate, input.chain.data(), input.chain.size());
                std::memcpy(upload->private_key, input.key.data(), input.key.size());
                CertificateInfo info;
                CertificatePeriod period = CertificatePeriod::valid;
                const esp_err_t inspected = inspect_identity(upload->certificate, upload->private_key, now, info, &period);
                if (inspected == ESP_ERR_INVALID_STATE && period != CertificatePeriod::valid)
                {
                    std::tm utc{};
                    char gnss[80] = "unknown";
                    if (gmtime_r(&now, &utc) != nullptr)
                        std::snprintf(gnss, sizeof(gnss), "%04d-%02d-%02d %02d:%02d UTC", (utc.tm_year + 1900) % 10000,
                                      utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min);
                    char message[256];
                    std::snprintf(message, sizeof(message),
                                  "Certificate not imported: the current GNSS date and time (%s) is %s its validity period (%s to %s).",
                                  gnss, period == CertificatePeriod::not_yet_valid ? "before" : "after",
                                  info.valid_from, info.valid_until);
                    return gnss_time_error(request, "400 Bad Request", message);
                }
                if (inspected != ESP_OK)
                    return error(request, "400 Bad Request", "Certificate or private key is invalid, unsupported, or outside its validity period.");
                if (s_state.record.settings.certificate_slot != 0 &&
                    std::memcmp(upload.get(), &s_state.uploaded, sizeof(*upload)) == 0)
                    return json_response(request, "{\"saved\":false}");

                candidate.settings.certificate_slot = s_state.record.settings.certificate_slot == 1 ? 2 : 1;
                if (write_blob(certificate_keys[candidate.settings.certificate_slot - 1], upload.get(), sizeof(*upload)) != ESP_OK)
                    return error(request, "500 Internal Server Error", "Could not stage certificate and private key.");
            }
            else
            {
                if (candidate.settings.certificate_slot == 0)
                    return json_response(request, "{\"saved\":false}");
                CertificateInfo info;
                if (inspect_identity(s_state.identity.certificate, s_state.identity.private_key, 0, info) != ESP_OK)
                    return error(request, "500 Internal Server Error", "The retained self-signed identity could not be verified.");
                candidate.settings.certificate_slot = 0;
            }

            if (!commit(candidate))
                return error(request, "500 Internal Server Error", "Could not select the new certificate.");
            invalidate_sessions();
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            const auto result = json_response(request, "{\"saved\":true,\"reconnect\":true}");
            s_state.reload_certificate.store(true);
            return result;
        }

        class JsonBuffer
        {
            char data[1024]{};
            size_t size = 0;
            bool valid = true;

        public:
            void append(const char *format, ...) __attribute__((format(printf, 2, 3)))
            {
                if (!valid)
                    return;
                va_list args;
                va_start(args, format);
                const int length = std::vsnprintf(data + size, sizeof(data) - size, format, args);
                va_end(args);
                valid = length >= 0 && static_cast<size_t>(length) < sizeof(data) - size;
                if (valid)
                    size += length;
            }

            void string(const char *value)
            {
                append("\"");
                for (const unsigned char *p = reinterpret_cast<const unsigned char *>(value); *p && valid; ++p)
                {
                    const unsigned c = *p;
                    if (c == '"' || c == '\\')
                        append("\\%c", static_cast<int>(c));
                    else if (c < 32)
                        append("\\u%04x", c);
                    else
                        append("%c", static_cast<int>(c));
                }
                append("\"");
            }

            esp_err_t send(httpd_req_t *request) const
            {
                if (!valid)
                {
                    ESP_LOGE(tag, "WebUI JSON response exceeded its bounded buffer");
                    return ESP_ERR_INVALID_SIZE;
                }
                return httpd_resp_send_chunk(request, data, size);
            }

            esp_err_t send_sensitive_response(httpd_req_t *request)
            {
                if (!valid)
                {
                    ESP_LOGE(tag, "WebUI JSON response exceeded its bounded buffer");
                    mbedtls_platform_zeroize(data, sizeof(data));
                    return ESP_ERR_INVALID_SIZE;
                }
                const esp_err_t response = json_response(request, data);
                mbedtls_platform_zeroize(data, sizeof(data));
                return response;
            }
        };

        void field_header(JsonBuffer &json, const char *id, const char *label, const char *group, const char *mode, const char *type,
                          const char *source = nullptr)
        {
            json.append("{\"id\":");
            json.string(id);
            json.append(",\"label\":");
            json.string(label);
            json.append(",\"group\":");
            json.string(group);
            if (source == nullptr)
                source = std::strcmp(mode, "live") == 0 ? "stored" : std::strcmp(mode, "restart") == 0 ? "boot"
                                                                                                       : "firmware";
            json.append(",\"mode\":\"%s\",\"type\":\"%s\",\"effectiveSource\":\"%s\",\"secret\":%s", mode, type, source,
                        (std::strcmp(type, "secret") == 0 || std::strcmp(type, "keyring") == 0) ? "true" : "false");
        }

        void field_text(JsonBuffer &row, const char *key, const char *value)
        {
            if (value != nullptr)
            {
                row.append(",\"%s\":", key);
                row.string(value);
            }
        }

        void key_ring_fields(JsonBuffer &row, const KeyRing &defaults, const KeyRing &stored, const KeyRing &running, bool https)
        {
            const auto write_ids = [&](const char *name, const KeyRing &ring)
            {
                row.append(",\"%sCount\":%u", name, ring.count);
                if (!https)
                    return;
                row.append(",\"%sIds\":[", name);
                bool first = true;
                for (const auto &key : ring.entries())
                {
                    row.append("%s%lu", first ? "" : ",", static_cast<unsigned long>(key.key_id));
                    first = false;
                }
                row.append("]");
            };
            write_ids("default", defaults);
            write_ids("stored", stored);
            write_ids("effective", running);
            row.append(",\"pendingRestart\":%s", stored != running ? "true" : "false");
        }

        esp_err_t assigned_addresses_response(httpd_req_t *request, esp_netif_t *netif)
        {
            JsonBuffer row;
            field_header(row, "assignedAddresses", "Network Assigned Addresses", "Network/Ethernet", "build-only", "addresses", "hardware");
            field_text(row, "description", "Assigned Addresses are influenced by the settings below and network configuration items beyond the scope of this program.");
            row.append(",\"addresses\":{\"ipv4\":");
            esp_netif_ip_info_t ipv4{};
            char text[INET6_ADDRSTRLEN]{};
            const bool has_ipv4 = netif != nullptr && esp_netif_get_ip_info(netif, &ipv4) == ESP_OK && ipv4.ip.addr != 0;
            if (has_ipv4 && inet_ntop(AF_INET, &ipv4.ip.addr, text, sizeof(text)) == nullptr)
            {
                ESP_LOGE(tag, "Could not format the assigned IPv4 address");
                return ESP_FAIL;
            }
            row.string(has_ipv4 ? text : "unassigned");
            esp_ip6_addr_t addresses[CONFIG_LWIP_IPV6_NUM_ADDRESSES]{};
            const int count = netif == nullptr ? 0 : esp_netif_get_all_ip6(netif, addresses);
            const char *names[] = {"lla", "ula", "gua"};
            for (size_t scope = 0; scope < std::size(names); ++scope)
            {
                row.append(",\"%s\":", names[scope]);
                bool found = false;
                for (int i = 0; i < count; ++i)
                {
                    in6_addr address{};
                    std::memcpy(&address, addresses[i].addr, sizeof(address));
                    const auto *bytes = reinterpret_cast<const uint8_t *>(&address);
                    const bool matches = scope == 0 ? IN6_IS_ADDR_LINKLOCAL(&address) : scope == 1 ? (bytes[0] & 0xfe) == 0xfc
                                                                                                   : (bytes[0] & 0xe0) == 0x20;
                    if (!matches)
                        continue;
                    if (inet_ntop(AF_INET6, &address, text, sizeof(text)) == nullptr)
                    {
                        ESP_LOGE(tag, "Could not format an assigned IPv6 address");
                        return ESP_FAIL;
                    }
                    if (found)
                        row.append(", ");
                    else
                        row.append("\"");
                    row.append("%s", text);
                    found = true;
                }
                if (found)
                    row.append("\"");
                else
                    row.string("unassigned");
            }
            row.append("}}");
            return row.send(request);
        }

        esp_err_t settings_response(httpd_req_t *request, Transport transport)
        {
            secure_headers(request);
            httpd_resp_set_type(request, "application/json");
            JsonBuffer header;
            const Settings &running = s_state.boot_settings;
            const bool https = transport == Transport::https;
            header.append("{\"revision\":\"%s\",\"pendingRestart\":%s,\"capabilities\":{\"defaults\":%s,\"changePassword\":%s,\"certificate\":%s},"
                          "\"fingerprint\":\"%s\",\"certificate\":{\"mode\":\"%s\",\"subject\":",
                          s_state.revision, s_state.record.settings.differs_at_restart(running) ? "true" : "false",
                          https ? "true" : "false", https || running.login_required ? "true" : "false", https ? "true" : "false",
                          s_state.certificate_ready ? s_state.certificate.fingerprint : "",
                          !running.https_enabled ? "HTTPS disabled" : s_state.record.settings.certificate_slot == 0 ? "Self-signed"
                                                                                                                    : "Uploaded");
            header.string(s_state.certificate.subject);
            header.append(",\"san\":");
            header.string(s_state.certificate.dns_name);
            header.append(",\"validFrom\":");
            header.string(s_state.certificate.valid_from);
            header.append(",\"validUntil\":");
            header.string(s_state.certificate.valid_until);
            const auto now = s_state.status().utc_epoch;
            std::tm utc{};
            const bool expired = now != 0 && gmtime_r(&now, &utc) != nullptr &&
                                 certificate_time_key(utc) > s_state.certificate.expiry_utc;
            const auto expiry = certificate_expiry(now, s_state.certificate.expiry_epoch);
            const bool warn = running.https_enabled && s_state.certificate_ready &&
                              (expiry == CertificateExpiry::warning || expiry == CertificateExpiry::urgent);
            char expires_at[48]{};
            if (s_state.certificate_ready && s_state.certificate.expiry_epoch > 0 && s_state.format_date_time != nullptr)
                s_state.format_date_time(s_state.certificate.expiry_epoch, expires_at, sizeof(expires_at), true);
            header.append(",\"expiresAt\":");
            header.string(expires_at);
            header.append(",\"expired\":%s,\"expiryWarning\":%s},\"fields\":[", expired ? "true" : "false",
                          warn ? "true" : "false");
            if (header.send(request) != ESP_OK)
                return ESP_FAIL;

            const auto &defaults = s_state.defaults;
            bool first = true;
            const auto prefix = [&first](JsonBuffer &row)
            {
                if (!first)
                    row.append(",");
                first = false;
            };
            // Rows defined outside inventory.h are emitted where its WEBUI_SLOT markers place them.
            const auto send_addresses = [&]
            {
                if (!first && httpd_resp_sendstr_chunk(request, ",") != ESP_OK)
                    return false;
                first = false;
                return assigned_addresses_response(request, s_state.ready_ethernet()) == ESP_OK;
            };
            const auto send_editable = [&](const EditableField &field)
            {
                JsonBuffer row;
                prefix(row);
                const bool mode_field = field.field == Field::enabled;
                const bool rgb_field = field.field == Field::rgb_led_module;
                const bool distance_field = field.field == Field::satellite_distance_unit;
                const bool boolean = !mode_field && !rgb_field && !distance_field && field.unit == nullptr;
                field_header(row, field.id, field.label, field.group, (mode_field || field.restart) ? "restart" : "live",
                             (mode_field || rgb_field || distance_field) ? "enum" : (boolean ? "bool" : "integer"));
                const auto current = s_state.record.settings.*field.value;
                if (mode_field)
                    row.append(",\"requiresConfirmation\":true,\"choices\":[{\"value\":%u,\"label\":\"Enabled\"},"
                               "{\"value\":%u,\"label\":\"Enabled by external switch\"},{\"value\":%u,\"label\":\"Disabled\"}],"
                               "\"default\":%u,\"stored\":%u,\"effective\":%u",
                               webui_enabled, webui_external_switch, webui_disabled,
                               defaults.enabled, current, running.enabled);
                else if (rgb_field)
                    row.append(",\"choices\":[{\"value\":0,\"label\":\"None\"},{\"value\":1,\"label\":\"WS2812\"},"
                               "{\"value\":2,\"label\":\"KY-016 Cathode\"},{\"value\":3,\"label\":\"KY-016 Anode\"}],"
                               "\"default\":%u,\"stored\":%u,\"effective\":%u",
                               defaults.rgb_led_module, current, running.rgb_led_module);
                else if (distance_field)
                    row.append(",\"choices\":[{\"value\":%u,\"label\":\"km\"},{\"value\":%u,\"label\":\"miles\"}],"
                               "\"default\":%u,\"stored\":%u,\"effective\":%u",
                               distance_km, distance_miles, defaults.satellite_distance_unit, current, current);
                else if (boolean)
                {
                    if (field.field == Field::http_enabled || field.field == Field::https_enabled || field.field == Field::login_required)
                        row.append(",\"requiresConfirmation\":true");
                    row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s", defaults.*field.value ? "true" : "false",
                               current ? "true" : "false", (field.restart ? running.*field.value : current) ? "true" : "false");
                }
                else
                    row.append(",\"min\":%u,\"max\":%u,\"unit\":\"%s\",\"default\":%u,\"stored\":%u,\"effective\":%u",
                               field.min, field.max, field.unit, defaults.*field.value, current, current);
                if (mode_field || field.field == Field::http_enabled || field.field == Field::https_enabled ||
                    field.field == Field::login_required)
                    row.append(",\"linkedIds\":[\"webuiMode\",\"httpEnabled\",\"httpsEnabled\",\"loginRequired\"]");
                if (mode_field)
                    field_text(row, "description", "Switch mode allows access only while the external switch is closed. "
                                                   "Both enabled modes require HTTP or HTTPS and an IP-enabled network mode.");
                if (field.field == Field::automatic_timeout_minutes)
                    field_text(row, "description", "Inactivity timeout in minutes: 5 to 60, or 0 for no automatic timeout. Applies immediately.");
                row.append("}");
                return row.send(request) == ESP_OK;
            };
            const auto send_timing = [&](const TimingField &field)
            {
                JsonBuffer row;
                prefix(row);
                const bool boolean = field.unit == nullptr;
                const auto availability = timing_availability(field);
                field_header(row, field.id, field.label, field.group,
                             !availability.editable ? "build-only" : live_timing_field(field) ? "live"
                                                                                              : "restart",
                             boolean ? "bool" : "integer");
                field_text(row, availability.editable ? "description" : "reason", availability.dependency);
                const auto def = defaults.timing.*field.value;
                const auto stored = availability.editable ? s_state.record.settings.timing.*field.value : def;
                const auto effective = availability.editable ? running.timing.*field.value : def;
                if (field.value == &TimingSettings::ptp_l2_auth_enabled || field.value == &TimingSettings::ptp_l2_auth_required)
                    row.append(",\"linkedIds\":[\"PTP_L2_AUTHENTICATION_ENABLED\",\"PTP_L2_AUTHENTICATION_REQUIRED\",\"%s\",\"%s\"]",
                               ptp_key_field, ptp_active_field);
                if (boolean)
                    row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s}",
                               def ? "true" : "false", stored ? "true" : "false", effective ? "true" : "false");
                else
                    row.append(",\"min\":%lu,\"max\":%lu,\"unit\":\"%s\",\"default\":%lu,\"stored\":%lu,\"effective\":%lu}",
                               static_cast<unsigned long>(field.min), static_cast<unsigned long>(timing_maximum(field)), field.unit,
                               static_cast<unsigned long>(def), static_cast<unsigned long>(stored), static_cast<unsigned long>(effective));
                return row.send(request) == ESP_OK;
            };
            const auto send_key_ring = [&](const bool ntp)
            {
                JsonBuffer row;
                prefix(row);
                field_header(row, ntp ? ntp_key_field : ptp_key_field,
                             ntp ? "NTP Symmetric Keys" : "PTP L2 Symmetric Keys", ntp ? "NTP" : "PTP L2", "live", "keyring");
                if (https)
                {
                    row.append(",\"maxId\":%lu,\"required\":%s", static_cast<unsigned long>(ntp ? UINT16_MAX : UINT32_MAX),
                               (ntp ? s_state.record.settings.ntp_authentication_required
                                    : s_state.record.settings.timing.ptp_l2_auth_required)
                                   ? "true"
                                   : "false");
                    if (!ntp)
                        row.append(",\"linkedIds\":[\"%s\",\"PTP_L2_AUTHENTICATION_ENABLED\",\"PTP_L2_AUTHENTICATION_REQUIRED\"]", ptp_active_field);
                }
                key_ring_fields(row, ntp ? defaults.keys.ntp : defaults.keys.ptp,
                                ntp ? s_state.record.settings.keys.ntp : s_state.record.settings.keys.ptp,
                                ntp ? running.keys.ntp : running.keys.ptp, https);
                row.append("}");
                return row.send(request) == ESP_OK;
            };
            const auto send_active_key = [&]
            {
                if (!https)
                    return true;
                JsonBuffer row;
                prefix(row);
                field_header(row, ptp_active_field, "PTP L2 Active PTP Key ID", "PTP L2", "live", "integer");
                row.append(",\"min\":0,\"max\":4294967295,\"default\":%lu,\"stored\":%lu,\"effective\":%lu,\"linkedIds\":[\"%s\"]}",
                           static_cast<unsigned long>(defaults.keys.ptp_active), static_cast<unsigned long>(s_state.record.settings.keys.ptp_active),
                           static_cast<unsigned long>(running.keys.ptp_active), ptp_key_field);
                return row.send(request) == ESP_OK;
            };
            bool editable_sent[std::size(editable)]{};
            bool timing_sent[timing_fields.size()]{};
            bool key_ring_sent[2]{};
            bool active_key_sent = false;
            bool addresses_sent = false;
            // Sends a row defined outside inventory.h at most once; returns false when the id is not one of them.
            const auto send_placed = [&](const char *id, bool &ok)
            {
                for (size_t i = 0; i < std::size(editable); ++i)
                    if (std::strcmp(id, editable[i].id) == 0)
                    {
                        ok = editable_sent[i] || send_editable(editable[i]);
                        editable_sent[i] = true;
                        return true;
                    }
                for (size_t i = 0; i < timing_fields.size(); ++i)
                    if (std::strcmp(id, timing_fields[i].id) == 0)
                    {
                        ok = timing_sent[i] || send_timing(timing_fields[i]);
                        timing_sent[i] = true;
                        return true;
                    }
                for (const bool ntp : {true, false})
                    if (std::strcmp(id, ntp ? ntp_key_field : ptp_key_field) == 0)
                    {
                        ok = key_ring_sent[ntp] || send_key_ring(ntp);
                        key_ring_sent[ntp] = true;
                        return true;
                    }
                if (std::strcmp(id, ptp_active_field) == 0)
                {
                    ok = active_key_sent || send_active_key();
                    active_key_sent = true;
                    return true;
                }
                if (std::strcmp(id, "assignedAddresses") == 0)
                {
                    ok = addresses_sent || send_addresses();
                    addresses_sent = true;
                    return true;
                }
                return false;
            };
            const auto send_inventory_row = [&](const CompiledField &field)
            {
        JsonBuffer row;
        prefix(row);
        for (const auto &secret : secret_fields)
        {
            if (std::strcmp(field.id, secret.id) != 0)
                continue;
            const bool editable = https && editable_secret_field(secret.field);
            const char *stored = s_state.record.settings.secrets.get(secret.field);
            const char *effective = running.secrets.get(secret.field);
            if (https && secret.field == SecretField::mqtt_username)
            {
                field_header(row, field.id, field.label, field.group, editable ? "live" : "build-only", "text", "stored");
                row.append(",\"requiresAuthorization\":true,\"min\":0,\"max\":%u,\"default\":",
                           static_cast<unsigned>(secret_value_limit));
                row.string(defaults.secrets.get(secret.field));
                row.append(",\"stored\":");
                row.string(stored);
                row.append(",\"effective\":");
                row.string(effective);
                row.append("}");
                return row.send(request) == ESP_OK;
            }
            field_header(row, field.id, field.label, field.group, editable ? "live" : "build-only", "secret",
                         editable_secret_field(secret.field) ? "stored" : "firmware");
            row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s,\"pendingRestart\":%s,\"min\":1,\"max\":%u",
                       defaults.secrets.get(secret.field)[0] ? "true" : "false", stored[0] ? "true" : "false",
                       effective[0] ? "true" : "false", std::strcmp(stored, effective) != 0 ? "true" : "false",
                       static_cast<unsigned>(secret_value_limit));
            if (!editable)
                row.append(",\"reason\":\"%s\"", https ? "This service is not compiled into the firmware." :
                           "Secret changes require HTTPS.");
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        if (std::strcmp(field.id, "PreferIPvX") == 0)
        {
            field_header(row, field.id, field.label, field.group, editable_ip_mode ? "restart" : "build-only", "enum");
            row.append(",\"requiresConfirmation\":true,\"default\":%u,\"stored\":%u,\"effective\":%u,\"choices\":[",
                       defaults.ip_mode, s_state.record.settings.ip_mode, running.ip_mode);
            bool first = true;
            for (const auto &choice : ip_mode_choices)
            {
                if (!supported_ip_mode(choice.value, PreferIPvX, l2_only_supported))
                    continue;
                row.append("%s{\"value\":%u,\"label\":", first ? "" : ",", choice.value);
                row.string(choice.label);
                row.append("}");
                first = false;
            }
            row.append("]");
            if (!editable_ip_mode)
                field_text(row, "reason", "This build fixes the available address family.");
            else
                field_text(row, "description", "Layer 2 only requires PTP L2, no IP services and WebUI transports disabled.");
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        for (const auto &service : service_fields)
        {
            if (std::strcmp(field.id, service.id) != 0 || (compiled_services & service.service) == 0)
                continue;
            field_header(row, field.id, field.label, field.group, "live", "bool");
            row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s}",
                       (defaults.services & service.service) != 0 ? "true" : "false",
                       (s_state.record.settings.services & service.service) != 0 ? "true" : "false",
                       (running.services & service.service) != 0 ? "true" : "false");
            return row.send(request) == ESP_OK;
        }
        for (const auto &feature : feature_fields)
        {
            if (std::strcmp(field.id, feature.id) != 0)
                continue;
            const bool live = (feature.feature & live_features) != 0;
            field_header(row, field.id, field.label, field.group, live ? "live" : "restart", "bool");
            row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s",
                       (defaults.features & feature.feature) != 0 ? "true" : "false",
                       (s_state.record.settings.features & feature.feature) != 0 ? "true" : "false",
                       (running.features & feature.feature) != 0 ? "true" : "false");
            field_text(row, "description", field.dependency);
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        for (size_t i = 0; i < network_field_count; ++i)
        {
            const auto &network_field = network_fields[i];
            const auto key = static_cast<NetworkField>(i);
            if (std::strcmp(field.id, network_field.id) != 0 ||
                (PreferIPvX == 2 && key >= NetworkField::ipv4))
                continue;
            field_header(row, field.id, field.label, field.group, "restart", "text");
            row.append(",\"requiresConfirmation\":true,\"min\":%u,\"max\":%u,\"default\":",
                       key == NetworkField::host ? 1u : 0u, network_field.max_length);
            row.string(defaults.network.get(key));
            row.append(",\"stored\":");
            row.string(s_state.record.settings.network.get(key));
            row.append(",\"effective\":");
            row.string(running.network.get(key));
            if (key >= NetworkField::ipv4)
            {
                row.append(",\"linkedIds\":[");
                bool first_link = true;
                for (size_t j = static_cast<size_t>(NetworkField::ipv4); j < network_field_count; ++j)
                {
                    if (i == j)
                        continue;
                    if (!first_link)
                        row.append(",");
                    first_link = false;
                    row.string(network_fields[j].id);
                }
                row.append("]");
            }
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        for (const auto &text : device_text_fields)
        {
            if (std::strcmp(field.id, text.id) != 0 || !editable_device_text(text, https))
                continue;
            field_header(row, field.id, field.label, field.group, "live", "text");
            row.append(",\"min\":%u,\"max\":%u,\"default\":", static_cast<unsigned>(text.min_length),
                       static_cast<unsigned>(text.read(defaults.device).size() - 1));
            row.string(text.read(defaults.device).data());
            row.append(",\"stored\":");
            row.string(text.read(s_state.record.settings.device).data());
            row.append(",\"effective\":");
            row.string(text.read(running.device).data());
            if (text.value == mqtt_broker_field.value)
                row.append(",\"requiresAuthorization\":true,\"description\":\"DNS name, IPv4 address, or bracketed IPv6 address. Leave blank to stop connecting.\"");
            else if (text.value == lcd_title_field.value)
                field_text(row, "description", "Displayed when LCD Rows = 4.");
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        if (std::strcmp(field.id, "MQTTPort") == 0)
        {
            field_header(row, field.id, field.label, field.group, https ? "live" : "build-only", "integer", "stored");
            row.append(",\"min\":1,\"max\":65535,\"default\":%u,\"stored\":%u,\"effective\":%u",
                       defaults.device.mqtt_port, s_state.record.settings.device.mqtt_port, running.device.mqtt_port);
            row.append("%s}", https ? ",\"requiresAuthorization\":true" : ",\"reason\":\"Broker destination changes require HTTPS.\"");
            return row.send(request) == ESP_OK;
        }
        if (std::strcmp(field.id, mqtt_broker_field.id) == 0)
        {
            field_header(row, field.id, field.label, field.group, "build-only", "text", "boot");
            row.append(",\"default\":");
            row.string(defaults.device.mqtt_broker.data());
            row.append(",\"stored\":");
            row.string(s_state.record.settings.device.mqtt_broker.data());
            row.append(",\"effective\":");
            row.string(running.device.mqtt_broker.data());
            row.append(",\"reason\":\"Broker destination changes require HTTPS.\"}");
            return row.send(request) == ESP_OK;
        }
        if (std::strcmp(field.id, "MQTTBrokerRetain") == 0)
        {
            field_header(row, field.id, field.label, field.group, "live", "bool");
            row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s}",
                       defaults.device.mqtt_retain ? "true" : "false",
                       s_state.record.settings.device.mqtt_retain ? "true" : "false",
                       running.device.mqtt_retain ? "true" : "false");
            return row.send(request) == ESP_OK;
        }
        if (std::strcmp(field.id, "timeZoneSpec") == 0)
        {
            field_header(row, field.id, field.label, field.group, "live", "text");
            row.append(",\"min\":1,\"max\":127,\"default\":");
            row.string(defaults.time_zone.data());
            row.append(",\"stored\":");
            row.string(s_state.record.settings.time_zone.data());
            row.append(",\"effective\":");
            row.string(running.time_zone.data());
            field_text(row, "description", "POSIX time zone specification, for example UTC0 or EST5EDT,M3.2.0/2,M11.1.0/2.");
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        field_header(row, field.id, field.label, field.group, "build-only", field.type, field.source);
        field_text(row, "unit", field.unit);
        /*
        field_text(row, "legalValues", field.legal != nullptr ? field.legal :
                   std::strcmp(field.type, "bool") == 0 ? "Enabled or disabled." :
                   field.unit != nullptr && std::strcmp(field.unit, "GPIO") == 0 ? "Board-valid GPIO; optional signals may use -1." : nullptr);
        */        
        field_text(row, "description", field.dependency != nullptr ? field.dependency :
                   field.unit != nullptr && std::strcmp(field.unit, "GPIO") == 0 ? "Matched based on ESP32 chip type." : nullptr);
        const auto append_value = [&]
        {
            if (field.text != nullptr)
                row.string(field.text);
            else if (std::strcmp(field.type, "bool") == 0)
                row.append("%s", field.value ? "true" : "false");
            else
                row.append("%lld", static_cast<long long>(field.value));
        };
        row.append(",\"default\":");
        append_value();
        row.append(",\"stored\":null,\"effective\":");
        append_value();
        /*
        if (std::strcmp(field.source, "hardware") != 0)
            field_text(row, "reason", field.reason != nullptr ? field.reason :
                       field.unit != nullptr && std::strcmp(field.unit, "GPIO") == 0 ? "Fixed by the selected board wiring." :
                       "Not editable in this firmware build.");
        */
        row.append("}");
        return row.send(request) == ESP_OK; };
            bool sent = send_compiled_fields([&](const CompiledField &field)
                                             {
                bool ok = true;
                if (send_placed(field.id, ok))
                    return ok;
                return std::strcmp(field.type, "slot") == 0 || send_inventory_row(field); }, s_state.chip_revision, s_state.hardware_mac, s_state.revision);
            // Rows missing from inventory.h still appear, after the inventory-ordered rows of their section.
            for (size_t i = 0; sent && i < std::size(editable); ++i)
                if (!editable_sent[i])
                    sent = send_editable(editable[i]);
            for (size_t i = 0; sent && i < timing_fields.size(); ++i)
                if (!timing_sent[i])
                    sent = send_timing(timing_fields[i]);
            for (const bool ntp : {true, false})
                if (sent && !key_ring_sent[ntp])
                    sent = send_key_ring(ntp);
            if (sent && !active_key_sent)
                sent = send_active_key();
            if (sent && !addresses_sent)
                sent = send_addresses();
            if (!sent || httpd_resp_sendstr_chunk(request, "]}") != ESP_OK)
                return ESP_FAIL;
            return httpd_resp_sendstr_chunk(request, nullptr);
        }

        // Publishes the live timing values and records them as running. Holdover is evaluated statelessly from the
        // PPS age, so a new duration takes effect at the next qualification check without other state changes.
        void apply_live_timing(const Settings &next)
        {
            auto &running = s_state.boot_settings;
            bool ptp_changed[2]{};
            for (const auto &field : timing_fields)
            {
                if (field.value == &TimingSettings::ptp_l2_holdover_us || field.value == &TimingSettings::ptp_l3_holdover_us)
                    continue;
                const int index = std::string_view(field.group) == "PTP L2" ? 0 : std::string_view(field.group) == "PTP L3 UDP Multicast" ? 1
                                                                                                                                          : -1;
                if (index >= 0 && next.timing.*field.value != running.timing.*field.value)
                    ptp_changed[index] = true;
            }
            for (unsigned index = 0; index < 2; ++index)
                if (ptp_changed[index])
                    s_ptp_policy_updating[index].store(true, std::memory_order_release);
            ntpHoldoverDurationUs.store(next.timing.ntp_holdover_us);
            ptpL2HoldoverDurationUs.store(s_ptp_holdover_supported ? next.timing.ptp_l2_holdover_us : 0);
            ptpL3UdpHoldoverDurationUs.store(s_ptp_holdover_supported ? next.timing.ptp_l3_holdover_us : 0);
            running.timing.ntp_holdover_us = next.timing.ntp_holdover_us;
            periodicGNSSRefreshEveryThisNumberOfMinutes.store(next.timing.gnss_refresh_minutes);
            webuiRgbLedBrightnessPercent.store(next.timing.rgb_led_brightness_percent, std::memory_order_release);
            webuiButtonRestartHoldSeconds.store(next.timing.button_restart_hold_seconds, std::memory_order_release);
            webuiButtonUptimeDisplaySeconds.store(next.timing.button_uptime_display_seconds, std::memory_order_release);
            if (next.keys.ntp != running.keys.ntp)
            {
                ntp_auth_set_keys(next.keys.ntp.keys.data(), next.keys.ntp.count);
                running.keys.ntp = next.keys.ntp;
            }
            running.timing.ptp_l2_holdover_us = next.timing.ptp_l2_holdover_us;
            running.timing.ptp_l3_holdover_us = next.timing.ptp_l3_holdover_us;
            if (next.keys.ptp != running.keys.ptp)
            {
                ptp_l2_auth_publish_keys(next.keys.ptp_active);
                running.keys.ptp = next.keys.ptp;
            }
            else
                publish_ptp_active_key(next.keys.ptp_active);
            running.keys.ptp_active = next.keys.ptp_active;
            ptpL2Domain = static_cast<int>(next.timing.ptp_l2_domain);
            ptpL2LogSyncInterval = static_cast<int>(next.timing.ptp_l2_sync_log);
            ptpL2LogAnnounceInterval = static_cast<int>(next.timing.ptp_l2_announce_log);
            ptpL2Priority1 = static_cast<int>(next.timing.ptp_l2_priority1);
            ptpL2Priority2 = static_cast<int>(next.timing.ptp_l2_priority2);
            ptpL2FollowerTimeoutSeconds = static_cast<int>(next.timing.ptp_l2_follower_timeout);
            ptpL2ForeignAnnounceTimeoutSeconds = static_cast<int>(next.timing.ptp_l2_foreign_timeout);
            ptpL2MasterSelectionEnabled = next.timing.ptp_l2_ranked != 0;
            ptpL2AuthenticationSpp = static_cast<int>(next.timing.ptp_l2_spp);
            if (next.timing.ptp_l2_auth_enabled)
            {
                ptpL2AuthenticationEnabled = true;
                ptpL2AuthenticationRequired = next.timing.ptp_l2_auth_required != 0;
            }
            else
            {
                ptpL2AuthenticationRequired = false;
                ptpL2AuthenticationEnabled = false;
            }
            ptpL3UdpDomain = static_cast<int>(next.timing.ptp_l3_domain);
            ptpL3UdpLogSyncInterval = static_cast<int>(next.timing.ptp_l3_sync_log);
            ptpL3UdpLogAnnounceInterval = static_cast<int>(next.timing.ptp_l3_announce_log);
            ptpL3UdpPriority1 = static_cast<int>(next.timing.ptp_l3_priority1);
            ptpL3UdpPriority2 = static_cast<int>(next.timing.ptp_l3_priority2);
            ptpL3UdpFollowerTimeoutSeconds = static_cast<int>(next.timing.ptp_l3_follower_timeout);
            ptpL3UdpForeignAnnounceTimeoutSeconds = static_cast<int>(next.timing.ptp_l3_foreign_timeout);
            ptpL3UdpMasterSelectionEnabled = next.timing.ptp_l3_ranked != 0;
            for (const auto &field : timing_fields)
                if (live_timing_field(field) && std::string_view(field.group) != "MQTT")
                    running.timing.*field.value = next.timing.*field.value;
            for (unsigned index = 0; index < 2; ++index)
                if (ptp_changed[index])
                {
                    s_service_generations[index + 1].fetch_add(1, std::memory_order_acq_rel);
                    s_ptp_policy_updating[index].store(false, std::memory_order_release);
                }
        }

        esp_err_t update_settings(httpd_req_t *request, Transport transport, const Form &form)
        {
            const char *revision = form.find("revision");
            const char *action = form.find("action");
            const char *confirm = form.find("confirm");
            const bool confirmed = confirm != nullptr && std::strcmp(confirm, "yes") == 0;
            if (revision == nullptr || std::strcmp(revision, s_state.revision) != 0)
                return error(request, "409 Conflict", "Settings changed in another session. Refresh before retrying.");
            if (action == nullptr)
                return error(request, "400 Bad Request", "Missing settings action.");
            if (std::strcmp(action, "reboot") == 0)
            {
                if (!confirmed || form.count != 4 || form.find("password") == nullptr)
                    return error(request, "400 Bad Request", "Confirm restart and supply administrator authorization.");
                esp_err_t response = ESP_OK;
                if (!authorize_sensitive(request, transport, form.find("password"), response))
                    return response;
                invalidate_sessions();
                char cookie[128];
                set_session_cookie(request, transport, nullptr, cookie);
                response = json_response(request, "{\"restarting\":true}");
                if (response == ESP_OK)
                {
                    s_state.restart_reason = "User_requested_restart_from_WebUI";
                    s_state.reboot_at.store(esp_timer_get_time() + second);
                }
                return response;
            }
            const bool restart = std::strcmp(action, "restart") == 0;
            const bool reset = std::strcmp(action, "defaults") == 0;
            if (!restart && !reset && std::strcmp(action, "apply") != 0)
                return error(request, "400 Bad Request", "Unknown settings action.");
            Record candidate = s_state.record;
            char cookie[128];
            if (reset)
            {
                if (transport != Transport::https)
                    return error(request, "403 Forbidden", "Factory reset requires HTTPS or the physical console.");
                if (!confirmed || form.count != 4 || form.find("password") == nullptr)
                    return error(request, "400 Bad Request", "Confirm reset and supply administrator authorization.");
                esp_err_t response = ESP_OK;
                if (!authorize_sensitive(request, transport, form.find("password"), response))
                    return response;
                candidate.settings = s_state.defaults;
            }
            else
            {
                for (size_t i = 0; i < form.count; ++i)
                {
                    const auto &pair = form.fields[i];
                    if (std::strcmp(pair.name, "revision") == 0 || std::strcmp(pair.name, "action") == 0 ||
                        std::strcmp(pair.name, "confirm") == 0 || std::strcmp(pair.name, "password") == 0)
                        continue;
                    bool accepted = false;
                    const bool ntp_keys = std::strcmp(pair.name, ntp_key_field) == 0;
                    const bool ptp_keys = std::strcmp(pair.name, ptp_key_field) == 0;
                    const bool active_key = std::strcmp(pair.name, ptp_active_field) == 0;
                    for (const auto &secret : secret_fields)
                    {
                        if (std::strcmp(pair.name, secret.id) != 0)
                            continue;
                        if (transport != Transport::https)
                            return error(request, "403 Forbidden", "Secret changes require HTTPS.");
                        if (!editable_secret_field(secret.field) || !assign_secret(candidate.settings.secrets, secret.field, pair.value))
                            return error(request, "400 Bad Request", "Invalid or unavailable secret setting; no changes saved.");
                        accepted = true;
                        break;
                    }
                    if (accepted)
                        continue;
                    if (std::strcmp(pair.name, "timeZoneSpec") == 0)
                    {
                        if (!assign_time_zone(candidate.settings, pair.value))
                            return error(request, "400 Bad Request", "Invalid time zone specification; no changes saved.");
                        continue;
                    }
                    for (const auto &field : device_text_fields)
                    {
                        if (std::strcmp(pair.name, field.id) != 0)
                            continue;
                        if (field.value == mqtt_broker_field.value && transport != Transport::https)
                            return error(request, "403 Forbidden", "Broker destination changes require HTTPS.");
                        if (!editable_device_text(field, transport == Transport::https) ||
                            !assign_device_text(candidate.settings.device, field, pair.value))
                            return error(request, "400 Bad Request", "Invalid or unavailable text setting; no changes saved.");
                        accepted = true;
                        break;
                    }
                    if (accepted)
                        continue;
                    if (std::strcmp(pair.name, "MQTTPort") == 0)
                    {
                        uint32_t port = 0;
                        if (transport != Transport::https)
                            return error(request, "403 Forbidden", "Broker destination changes require HTTPS.");
                        if (!parse_key_id(pair.value, port) || port == 0 || port > UINT16_MAX)
                            return error(request, "400 Bad Request", "Invalid or unavailable MQTT port; no changes saved.");
                        candidate.settings.device.mqtt_port = static_cast<uint16_t>(port);
                        continue;
                    }
                    if (std::strcmp(pair.name, "MQTTBrokerRetain") == 0)
                    {
                        if ((std::strcmp(pair.value, "0") != 0 && std::strcmp(pair.value, "1") != 0))
                            return error(request, "400 Bad Request", "Invalid or unavailable MQTT retain setting; no changes saved.");
                        candidate.settings.device.mqtt_retain = pair.value[0] == '1';
                        continue;
                    }
                    if (std::strcmp(pair.name, "PreferIPvX") == 0)
                    {
                        uint32_t mode = 0;
                        if (!editable_ip_mode || !parse_key_id(pair.value, mode) || !supported_ip_mode(mode, PreferIPvX, l2_only_supported))
                            return error(request, "400 Bad Request", "IP mode is not available in this firmware build; no changes saved.");
                        candidate.settings.ip_mode = static_cast<uint8_t>(mode);
                        continue;
                    }
                    if (ntp_keys || ptp_keys || active_key)
                    {
                        if (transport != Transport::https)
                            return error(request, "403 Forbidden", "Symmetric-key changes require HTTPS.");
                        if (active_key)
                            accepted = parse_key_id(pair.value, candidate.settings.keys.ptp_active);
                        else
                        {
                            auto &ring = ntp_keys ? candidate.settings.keys.ntp : candidate.settings.keys.ptp;
                            const auto &previous = ntp_keys ? s_state.record.settings.keys.ntp : s_state.record.settings.keys.ptp;
                            accepted = replace_keys(pair.value, previous, ring, ntp_keys ? UINT16_MAX : UINT32_MAX, true);
                        }
                        if (!accepted)
                            return error(request, "400 Bad Request", "Invalid symmetric-key proposal; no changes saved.");
                        continue;
                    }
                    for (const auto &field : editable)
                    {
                        if (std::strcmp(pair.name, field.id) != 0)
                            continue;
                        unsigned value = 0;
                        bool numeric = *pair.value != '\0';
                        for (const char *p = pair.value; *p && numeric; ++p)
                        {
                            numeric = *p >= '0' && *p <= '9' && value <= 60;
                            if (numeric)
                                value = value * 10 + (*p - '0');
                        }
                        accepted = numeric && set_field(candidate.settings, field.field, value);
                        break;
                    }
                    for (const auto &field : timing_fields)
                    {
                        if (std::strcmp(pair.name, field.id) != 0)
                            continue;
                        uint32_t value = 0;
                        accepted = timing_availability(field).editable && parse_key_id(pair.value, value) &&
                                   value <= timing_maximum(field) &&
                                   set_timing_field(candidate.settings.timing, field, value);
                        break;
                    }
                    for (const auto &field : service_fields)
                    {
                        if (std::strcmp(pair.name, field.id) != 0)
                            continue;
                        if ((compiled_services & field.service) != 0 && (std::strcmp(pair.value, "0") == 0 || std::strcmp(pair.value, "1") == 0))
                        {
                            if (pair.value[0] == '1')
                                candidate.settings.services |= field.service;
                            else
                                candidate.settings.services &= ~field.service;
                            accepted = true;
                        }
                        break;
                    }
                    for (const auto &field : feature_fields)
                    {
                        if (accepted || std::strcmp(pair.name, field.id) != 0)
                            continue;
                        if (std::strcmp(pair.value, "0") == 0 || std::strcmp(pair.value, "1") == 0)
                        {
                            if (pair.value[0] == '1')
                                candidate.settings.features |= field.feature;
                            else
                                candidate.settings.features &= static_cast<uint16_t>(~field.feature);
                            accepted = true;
                        }
                        break;
                    }
                    for (size_t index = 0; !accepted && index < network_field_count; ++index)
                    {
                        if (std::strcmp(pair.name, network_fields[index].id) != 0)
                            continue;
                        if (PreferIPvX != 2 || index < static_cast<size_t>(NetworkField::ipv4))
                            accepted = assign_network_value(candidate.settings.network, index, pair.value, std::strlen(pair.value));
                        break;
                    }
                    if (!accepted)
                        return error(request, "400 Bad Request", "Unknown, read-only or invalid setting; no changes saved.");
                }
            }
            if (const char *problem = validate_network(candidate.settings.network); problem != nullptr)
                return error(request, "400 Bad Request", problem);
            auto &next = candidate.settings;
            const auto &stored = s_state.record.settings;
            if (!valid_mqtt_broker(next.device.mqtt_broker.data()))
                return error(request, "400 Bad Request", "Use a broker DNS name, IPv4 address, or bracketed IPv6 address.");
            const bool broker_destination_change = next.device.mqtt_broker != stored.device.mqtt_broker ||
                                                   next.device.mqtt_port != stored.device.mqtt_port;
            // New HTTP bypass consent is persisted only after administrator authorization below.
            next.http_bypass_confirmed = !next.login_required && next.http_enabled ? 1 : 0;
            if (const char *problem = access_problem(candidate); problem != nullptr)
                return error(request, "400 Bad Request", problem);
            if (next.enabled == webui_external_switch && stored.enabled != webui_external_switch && !external_switch_on())
                return error(request, "400 Bad Request",
                             "The WebUI external switch must be on to select Enabled by external switch. Turn it on and try again.");
            if (const char *problem = key_problem(next); problem != nullptr)
                return error(request, "400 Bad Request", problem);
            const uint8_t newly_enabled = next.services & ~s_state.boot_settings.services;
            const bool live_apply = !restart && (!reset || !next.differs_at_restart(s_state.boot_settings));
            if (live_apply && (newly_enabled & ~s_ready_services.load(std::memory_order_acquire)) != 0)
                return error(request, "400 Bad Request", "Time service is not ready. Wait for startup or check the serial console for initialization errors.");
            if (live_apply && next.services != s_state.boot_settings.services &&
                ((next.services & (ntp_service | ptp_l3_service)) != 0 && s_state.boot_settings.ip_mode == 7))
                return error(request, "400 Bad Request", "IP time services require restarting into an IP-enabled network mode first.");
            if (live_apply && next.ntp_authentication_enabled &&
                (!s_state.boot_settings.ntp_authentication_enabled ||
                 (next.ntp_authentication_required && !s_state.boot_settings.ntp_authentication_required) ||
                 (newly_enabled & ntp_service) != 0) &&
                (next.services & ntp_service) != 0 && (!ntp_auth_ready() || next.keys.ntp.count == 0))
                return error(request, "400 Bad Request", "NTP authentication needs an available crypto service and at least one key.");
            if (live_apply && (next.features & feature_mqtt) != 0 && s_state.boot_settings.ip_mode == 7)
                return error(request, "400 Bad Request", "MQTT requires restarting into an IP-enabled network mode first.");
            if (live_apply && (next.features & feature_mqtt) != 0 &&
                (s_state.boot_settings.features & feature_mqtt) == 0 && !s_mqtt_ready.load(std::memory_order_acquire))
                return error(request, "400 Bad Request", "MQTT is not ready. Wait for startup or check the serial console for initialization errors.");
            if (live_apply && (next.features & feature_ote) != 0 &&
                next.secrets.get(SecretField::ote_password)[0] != '\0' &&
                ((s_state.boot_settings.features & feature_ote) == 0 ||
                 next.secrets.values[static_cast<size_t>(SecretField::ote_password)] !=
                     s_state.boot_settings.secrets.values[static_cast<size_t>(SecretField::ote_password)]))
            {
                if (s_state.boot_settings.ip_mode == 7)
                    return error(request, "400 Bad Request", "OTE requires restarting into an IP-enabled network mode first.");
                if (!s_ote_ready.load(std::memory_order_acquire))
                    return error(request, "400 Bad Request", "OTE is not ready. Wait for startup or check the serial console for initialization errors.");
                const auto port = s_state.boot_settings.timing.ote_port;
                if ((s_state.boot_settings.http_enabled && port == 80) || (s_state.boot_settings.https_enabled && port == 443))
                    return error(request, "400 Bad Request", "The running OTE port conflicts with a WebUI listener. Restart with a different port first.");
            }
            if (live_apply && next.timing.ptp_l2_auth_enabled && next.keys.ptp.count != 0 &&
                (!s_state.boot_settings.timing.ptp_l2_auth_enabled ||
                 (next.timing.ptp_l2_auth_required && !s_state.boot_settings.timing.ptp_l2_auth_required) ||
                 (newly_enabled & ptp_l2_service) != 0) &&
                next.keys.ptp == s_state.boot_settings.keys.ptp && !ptp_l2_auth_available())
                return error(request, "400 Bad Request", "PTP authentication needs an available crypto service. Check the serial console.");
            if (const char *problem = service_problem(next); problem != nullptr)
                return error(request, "400 Bad Request", problem);
            const bool access_change = next.http_enabled != stored.http_enabled || next.https_enabled != stored.https_enabled ||
                                       next.login_required != stored.login_required;
            if ((restart || candidate.settings.enabled != s_state.record.settings.enabled ||
                 next.network != stored.network || next.ip_mode != stored.ip_mode || access_change || broker_destination_change) &&
                !confirmed)
                return error(request, "400 Bad Request", "Confirm restart or management address change. Use serial recovery if access is lost.");
            const bool sensitive_change = !reset && (next.keys != stored.keys ||
                                                     std::strcmp(next.secrets.get(SecretField::mqtt_username),
                                                                 stored.secrets.get(SecretField::mqtt_username)) != 0 ||
                                                     broker_destination_change || next.login_required != stored.login_required ||
                                                     next.http_bypass_confirmed != stored.http_bypass_confirmed ||
                                                     (access_change && !s_state.boot_settings.login_required));
            if (sensitive_change && transport != Transport::https)
                return error(request, "403 Forbidden", "This change requires HTTPS or the physical console.");
            // A WebUI restart always requires administrator authorization, even without sensitive changes.
            if (sensitive_change || restart)
            {
                esp_err_t response = ESP_OK;
                if (!authorize_sensitive(request, transport, form.find("password"), response))
                    return response;
            }
            const bool stage_ptp_keys = live_apply && next.keys.ptp != s_state.boot_settings.keys.ptp;
            if (stage_ptp_keys && !ptp_l2_auth_stage_keys(next.keys.ptp.keys.data(), next.keys.ptp.count, next.keys.ptp_active))
                return error(request, "503 Service Unavailable", "PTP keys could not be prepared; no changes saved.");
            const bool reset_certificate = reset && s_state.record.settings.certificate_slot != 0;
            if (reset)
            {
                CertificateInfo info;
                if (reset_certificate && inspect_identity(s_state.identity.certificate, s_state.identity.private_key, 0, info) != ESP_OK)
                {
                    if (stage_ptp_keys)
                        ptp_l2_auth_discard_staged_keys();
                    return error(request, "500 Internal Server Error", "Defaults not saved: the retained self-signed identity is invalid.");
                }
                if (!provision_password(candidate))
                {
                    if (stage_ptp_keys)
                        ptp_l2_auth_discard_staged_keys();
                    return error(request, "500 Internal Server Error", "Defaults could not be saved.");
                }
                invalidate_sessions();
                set_session_cookie(request, transport, nullptr, cookie);
            }
            else if (candidate.settings != s_state.record.settings && !commit(candidate))
            {
                if (stage_ptp_keys)
                    ptp_l2_auth_discard_staged_keys();
                return error(request, "500 Internal Server Error", "Settings could not be saved.");
            }
            const bool reset_needs_restart = reset && candidate.settings.differs_at_restart(s_state.boot_settings);
            const bool reboot = restart || reset_needs_restart;
            // A restart applies every proposal the session can see and a reset discards them all, so
            // neither leaves those proposals to keep. HTTP sessions cannot see HTTPS-only proposals.
            if (reset || restart)
                erase_drafts(reset || transport == Transport::https);
            if (!reboot)
            {
                apply_live_timing(next);
                apply_live_mqtt(next);
                apply_live_ote(next);
                if (next.ntp_authentication_enabled)
                {
                    ntpAuthenticationEnabled = true;
                    ntpAuthenticationRequired = next.ntp_authentication_required != 0;
                }
                else
                {
                    ntpAuthenticationRequired = false;
                    ntpAuthenticationEnabled = false;
                }
                s_state.boot_settings.ntp_authentication_enabled = next.ntp_authentication_enabled;
                s_state.boot_settings.ntp_authentication_required = next.ntp_authentication_required;
                apply_live_services(next.services);
                s_state.boot_settings.services = next.services;
                if (!apply_live_display(next))
                    return error(request, "500 Internal Server Error", "Settings saved, but the local time zone could not be applied. Restart to retry.");
            }
            if (reboot)
            {
                invalidate_sessions();
                set_session_cookie(request, transport, nullptr, cookie);
            }
            const auto response = json_response(request, reboot ? "{\"restarting\":true}" : reset_certificate ? "{\"reconnect\":true}"
                                                                                                              : "{\"saved\":true}");
            if (reboot && response == ESP_OK)
            {
                s_state.restart_reason = "User_requested_restart_from_WebUI";
                s_state.reboot_at.store(esp_timer_get_time() + second);
            }
            else if (reset_certificate)
                s_state.reload_certificate.store(true);
            return response;
        }

        esp_err_t reveal_key(httpd_req_t *request, Transport transport, const Form &form)
        {
            if (transport != Transport::https)
                return error(request, "403 Forbidden", "Symmetric-key reveal requires HTTPS.");
            const char *revision = form.find("revision");
            const char *ring = form.find("ring");
            const char *id_text = form.find("id");
            const char *source = form.find("source");
            const bool all = source != nullptr && std::strcmp(source, "all") == 0;
            uint32_t id = 0;
            if (form.count != 2 + size_t(id_text != nullptr) + size_t(source != nullptr) ||
                revision == nullptr || ring == nullptr ||
                (all ? id_text != nullptr : id_text == nullptr || !parse_key_id(id_text, id)))
                return error(request, "400 Bad Request", "Invalid symmetric-key request.");
            if (std::strcmp(revision, s_state.revision) != 0)
                return error(request, "409 Conflict", "Settings changed in another session. Refresh before retrying.");
            if (std::strcmp(ring, "MQTTPassword") == 0 || std::strcmp(ring, "OTEPassword") == 0)
            {
                const auto field = std::strcmp(ring, "OTEPassword") == 0 ? SecretField::ote_password : SecretField::mqtt_password;
                if (!all || !editable_secret_field(field))
                    return error(request, "400 Bad Request", "Invalid or unavailable password request.");
                JsonBuffer body;
                body.append("{\"default\":");
                body.string(s_state.defaults.secrets.get(field));
                body.append(",\"stored\":");
                body.string(s_state.record.settings.secrets.get(field));
                body.append("}");
                return body.send_sensitive_response(request);
            }
            const bool ntp = std::strcmp(ring, ntp_key_field) == 0;
            if (!ntp && std::strcmp(ring, ptp_key_field) != 0)
                return error(request, "400 Bad Request", "Unknown symmetric-key ring.");
            if (source != nullptr && !all && std::strcmp(source, "default") != 0 &&
                std::strcmp(source, "stored") != 0 && std::strcmp(source, "effective") != 0)
                return error(request, "400 Bad Request", "Unknown symmetric-key source.");
            esp_err_t response = ESP_OK;
            if (all)
            {
                char body[sizeof("{\"default\":[],\"stored\":[],\"effective\":[]}") + 3 * key_limit * (key_size + 3)];
                size_t length = 0;
                const auto add = [&](const char *text)
                {
                    const int written = std::snprintf(body + length, sizeof(body) - length, "%s", text);
                    length += static_cast<size_t>(std::max(written, 0));
                };
                const struct
                {
                    const char *prefix;
                    const KeyRing *keys;
                } sources[] = {
                    {"{\"default\":[", ntp ? &s_state.defaults.keys.ntp : &s_state.defaults.keys.ptp},
                    {"],\"stored\":[", ntp ? &s_state.record.settings.keys.ntp : &s_state.record.settings.keys.ptp},
                    {"],\"effective\":[", ntp ? &s_state.boot_settings.keys.ntp : &s_state.boot_settings.keys.ptp}};
                for (const auto &[prefix, keys] : sources)
                {
                    add(prefix);
                    bool first = true;
                    for (const auto &key : keys->entries())
                    {
                        add(first ? "\"" : ",\"");
                        add(key.key_value);
                        add("\"");
                        first = false;
                    }
                }
                add("]}");
                response = json_response(request, body);
                mbedtls_platform_zeroize(body, sizeof(body));
                return response;
            }
            const auto &keys = source != nullptr && std::strcmp(source, "default") == 0 ? s_state.defaults.keys : source != nullptr && std::strcmp(source, "effective") == 0 ? s_state.boot_settings.keys
                                                                                                                                                                             : s_state.record.settings.keys;
            const auto *key = (ntp ? keys.ntp : keys.ptp).find(id);
            if (key == nullptr)
                return error(request, "404 Not Found", "That key is not stored.");
            char body[sizeof("{\"value\":\"\"}") + key_size];
            std::snprintf(body, sizeof(body), "{\"value\":\"%s\"}", key->key_value);
            response = json_response(request, body);
            mbedtls_platform_zeroize(body, sizeof(body));
            return response;
        }

        esp_err_t drafts_response(httpd_req_t *request, Transport transport)
        {
            constexpr size_t value_capacity = std::max(max_draft_sizes[0], max_draft_sizes[1]);
            constexpr size_t body_capacity = sizeof("{\"drafts\":\"\",\"secretDrafts\":\"\"}") +
                                             2 * (max_draft_sizes[0] + max_draft_sizes[1]);
            const std::unique_ptr<char[]> buffer{new (std::nothrow) char[value_capacity + body_capacity]};
            if (!buffer)
                return error(request, "503 Service Unavailable", "WebUI is low on memory. Retry shortly.");
            char *const value = buffer.get();
            char *const body = value + value_capacity;
            size_t length = 0;
            const auto add = [&](const char *text)
            {
                while (*text)
                    body[length++] = *text++;
            };
            add("{");
            const size_t count = transport == Transport::https ? std::size(draft_keys) : 1;
            for (size_t index = 0; index < count; ++index)
            {
                size_t size = max_draft_sizes[index];
                // Unreadable proposals are dropped rather than blocking Settings.
                if (read_drafts(index, value, size) != ESP_OK ||
                    std::any_of(value, value + size, [](char c)
                                { return static_cast<unsigned char>(c) < 0x20; }))
                    size = 0;
                add(index == 0 ? "\"" : ",\"");
                add(draft_fields[index]);
                add("\":\"");
                for (size_t i = 0; i < size; ++i)
                {
                    if (value[i] == '"' || value[i] == '\\')
                        body[length++] = '\\';
                    body[length++] = value[i];
                }
                add("\"");
            }
            add("}");
            body[length] = '\0';
            const auto response = json_response(request, body);
            mbedtls_platform_zeroize(buffer.get(), value_capacity + body_capacity);
            return response;
        }

        esp_err_t save_drafts(httpd_req_t *request, Transport transport, const Form &form, Session &session)
        {
            const char *values[std::size(draft_fields)]{};
            size_t supplied = 0;
            for (size_t index = 0; index < std::size(draft_fields); ++index)
            {
                values[index] = form.find(draft_fields[index]);
                supplied += values[index] != nullptr ? 1 : 0;
            }
            // A page being signed out by another sign-in sends its final proposals with handoff=1.
            const char *handoff = form.find("handoff");
            if (handoff != nullptr && std::strcmp(handoff, "1") != 0)
                return error(request, "400 Bad Request", "Invalid proposal storage request.");
            supplied += handoff != nullptr ? 1 : 0;
            if ((values[0] == nullptr && (handoff == nullptr || values[1] != nullptr)) || form.count != supplied)
                return error(request, "400 Bad Request", "Invalid proposal storage request.");
            if (values[1] != nullptr && transport != Transport::https)
                return error(request, "403 Forbidden", "Credential and key proposals require HTTPS.");
            for (size_t index = 0; index < std::size(values); ++index)
            {
                const char *text = values[index];
                const size_t size = text == nullptr ? 0 : std::strlen(text);
                if (size > max_draft_sizes[index] || std::any_of(text, text + size, [](char c)
                                                                 { return static_cast<unsigned char>(c) < 0x20; }))
                    return error(request, "400 Bad Request", "Proposals are too large or contain control characters; nothing saved.");
            }
            for (size_t index = 0; index < std::size(values); ++index)
            {
                if (values[index] == nullptr)
                    continue;
                const auto result = store_drafts(index, values[index]);
                if (result == ESP_ERR_NVS_NOT_ENOUGH_SPACE)
                    return error(request, "507 Insufficient Storage", "Device storage is full; proposals were not saved.");
                if (result != ESP_OK)
                    return error(request, "500 Internal Server Error", "Proposals could not be saved.");
            }
            if (handoff != nullptr && handoff_target(session))
            {
                replace_session(session);
                char cookie[128];
                set_session_cookie(request, transport, nullptr, cookie);
                return json_response(request, "{\"saved\":true,\"signedOut\":true}");
            }
            return json_response(request, "{\"saved\":true}");
        }

        esp_err_t send_followers(httpd_req_t *request, bool udp, size_t count, int64_t now)
        {
            if (httpd_resp_sendstr_chunk(request, udp ? ",\"ptpL3Followers\":[" : ",\"ptpL2Followers\":[") != ESP_OK)
                return ESP_FAIL;
            bool first = true;
            for (size_t i = 0; i < count; ++i)
            {
                const auto &follower = s_state.follower_scratch[i];
                if ((follower.transport != 0) != udp)
                    continue;

                JsonBuffer entry;
                entry.append("%s{\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\"", first ? "" : ",",
                             follower.mac[0], follower.mac[1], follower.mac[2], follower.mac[3], follower.mac[4], follower.mac[5]);
                first = false;
                char identity[21];
                encode_hex(follower.identity, sizeof(follower.identity), identity);
                const uint64_t age_us = static_cast<uint64_t>(now - follower.last_seen_us);
                entry.append(",\"portIdentity\":\"%s\",\"ageSeconds\":%llu", identity,
                             static_cast<unsigned long long>(age_us / second));
                if (follower.timeout_us > 0)
                    entry.append(",\"agePercentOfTimeout\":%llu",
                                 static_cast<unsigned long long>(age_us * 100 / follower.timeout_us));
                if (udp)
                {
                    const int address_family = follower.transport == 1 ? AF_INET : AF_INET6;
                    const size_t address_length = follower.transport == 1 ? 4 : 16;
                    entry.append(",\"family\":\"IPv%d\"", follower.transport == 1 ? 4 : 6);
                    if (follower.source_ip_length == address_length)
                    {
                        char address[INET6_ADDRSTRLEN]{};
                        if (inet_ntop(address_family, follower.source_ip, address, sizeof(address)) != nullptr)
                            entry.append(",\"address\":\"%s\"", address);
                    }
                }
                entry.append("}");
                if (entry.send(request) != ESP_OK)
                    return ESP_FAIL;
            }
            return httpd_resp_sendstr_chunk(request, "]");
        }

        void record_history_sample(const Status &status, int64_t now, int32_t l2, int32_t l3)
        {
            const uint32_t requests = s_history_ntp_requests.exchange(0, std::memory_order_relaxed);
            const int64_t ntp_requests = service_enabled(ntp_service) ? static_cast<int64_t>(requests) : -1;
            s_state.history.push({now, status.utc_epoch, ntp_requests, status.synchronized, l2, l3, status.satellites});
        }

        bool history_sample_due(std::time_t utc, std::time_t handled_minute)
        {
            return utc > 0 && utc / 60 != handled_minute;
        }

        void sample_history_if_due(std::time_t &handled_minute)
        {
            const auto utc = s_state.utc_now();
            if (utc <= 0)
                return;
            if (handled_minute == -1)
                handled_minute = utc / 60 - (utc % 60 <= 1 ? 1 : 0);
            if (!history_sample_due(utc, handled_minute))
                return;
            const RequestLock lock;
            if (!lock.acquired || s_state.reboot_at.load() != 0)
                return;
            const auto status = s_state.status();
            if (!history_sample_due(status.utc_epoch, handled_minute))
                return;

            int64_t now = esp_timer_get_time();
            const size_t count = s_state.followers(now, s_state.follower_scratch.data(), s_state.follower_scratch.size());
            int32_t l2 = -1;
            int32_t l3 = -1;
            if (count != SIZE_MAX)
            {
                if (service_enabled(ptp_l2_service))
                    l2 = 0;
                if (service_enabled(ptp_l3_service))
                    l3 = 0;
                for (size_t i = 0; i < count; ++i)
                {
                    if (s_state.follower_scratch[i].transport == 0)
                        ++l2;
                    else
                        ++l3;
                }
            }
            record_history_sample(status, now, l2, l3);
            handled_minute = status.utc_epoch / 60;
        }

        void history_fields(JsonBuffer &entry, const HistorySample &sample)
        {
            if (sample.ntp_requests >= 0)
                entry.append(",\"ntpRequests\":%lld", static_cast<long long>(sample.ntp_requests));
            if (sample.satellites >= 0)
                entry.append(",\"satellites\":%ld", static_cast<long>(sample.satellites));
            if (sample.follower_count_l2 >= 0)
                entry.append(",\"ptpL2Followers\":%ld", static_cast<long>(sample.follower_count_l2));
            if (sample.follower_count_l3 >= 0)
                entry.append(",\"ptpL3Followers\":%ld", static_cast<long>(sample.follower_count_l3));
        }

        esp_err_t live_response(httpd_req_t *request)
        {
            const Status status = s_state.status();
            const int64_t now = esp_timer_get_time();
            // Live Action polls at the refresh rate; treat it as open until the browser's stale-sample window lapses.
            s_live_action_until_us.store(now + (2 * static_cast<int64_t>(s_state.record.settings.refresh_seconds) + 1) * second,
                                         std::memory_order_relaxed);
            secure_headers(request);
            httpd_resp_set_type(request, "application/json");
            JsonBuffer json;
            json.append("{\"sampleUs\":%lld,\"synchronized\":%s,\"satellites\":%ld,\"dateTime\":",
                        static_cast<long long>(now), status.synchronized ? "true" : "false",
                        static_cast<long>(status.satellites));
            json.string(status.date_time);
            json.append(",\"showDateBeforeTime\":%s", status.show_date_before_time ? "true" : "false");
            json.append(",\"gnssInitiallySynchronized\":%s,\"ppsInitiallyDisciplined\":%s",
                        status.gnss_initially_synchronized ? "true" : "false",
                        status.pps_initially_disciplined ? "true" : "false");
            json.append(",\"ppsState\":");
            json.string(status.pps_state);
            json.append(",\"ntpEnabled\":%s,\"ptpL2Enabled\":%s,\"ptpL3Enabled\":%s,\"mqttEnabled\":%s,\"mqttState\":",
                        service_enabled(ntp_service) ? "true" : "false", service_enabled(ptp_l2_service) ? "true" : "false",
                        service_enabled(ptp_l3_service) ? "true" : "false", feature_enabled(feature_mqtt) ? "true" : "false");
            json.string(status.mqtt_state);
            if (status.ntp_rate >= 0)
                json.append(",\"ntpRate\":%ld", static_cast<long>(status.ntp_rate));
            if (status.mqtt_queued >= 0)
                json.append(",\"mqttQueued\":%ld", static_cast<long>(status.mqtt_queued));
            if (status.mqtt_next_seconds >= 0)
                json.append(",\"nextPublicationSeconds\":%ld", static_cast<long>(status.mqtt_next_seconds));
            else
                json.append(",\"nextPublicationSeconds\":null");
            const auto timing = [&](const char *name, const ServiceTiming &value)
            {
                json.append(",\"%sState\":", name);
                json.string(value.state);
                if (value.remaining_seconds >= 0)
                    json.append(",\"%sHoldoverRemainingSeconds\":%ld", name, static_cast<long>(value.remaining_seconds));
            };
            if (service_enabled(ntp_service))
                timing("ntp", status.ntp);
            if (service_enabled(ptp_l2_service))
                timing("ptpL2", status.ptp_l2);
            if (service_enabled(ptp_l3_service))
                timing("ptpL3", status.ptp_l3);
            if (json.send(request) != ESP_OK)
                return ESP_FAIL;

            if (httpd_resp_sendstr_chunk(request, ",\"satelliteDetails\":") != ESP_OK)
                return ESP_FAIL;
            if (!status.satellite_details_enabled)
            {
                if (httpd_resp_sendstr_chunk(request, "null") != ESP_OK)
                    return ESP_FAIL;
            }
            else if (!status.satellite_details_reported)
            {
                if (httpd_resp_sendstr_chunk(request, "{\"available\":true,\"reported\":false}") != ESP_OK)
                    return ESP_FAIL;
            }
            else
            {
                const auto &snapshot = status.satellite_details;
                const int64_t age_us = now >= snapshot.received_us ? now - snapshot.received_us : 0;
                JsonBuffer satellite_header;
                satellite_header.append("{\"available\":true,\"reported\":true,\"generation\":%lu,\"ageUs\":%lld,"
                                        "\"truncated\":%s,\"satellites\":[",
                                        static_cast<unsigned long>(snapshot.generation),
                                        static_cast<long long>(age_us), snapshot.truncated ? "true" : "false");
                if (satellite_header.send(request) != ESP_OK)
                    return ESP_FAIL;
                for (uint8_t i = 0; i < snapshot.count; ++i)
                {
                    const auto &satellite = snapshot.satellites[i];
                    JsonBuffer entry;
                    entry.append("%s{\"constellation\":%u,\"id\":%u,\"cno\":",
                                 i == 0 ? "" : ",", static_cast<unsigned>(satellite.constellation),
                                 static_cast<unsigned>(satellite.satellite_id));
                    if (satellite.cno_dbhz == 0)
                        entry.append("null");
                    else
                        entry.append("%u", static_cast<unsigned>(satellite.cno_dbhz));
                    entry.append(",\"elevation\":");
                    if (satellite.elevation_deg == INT8_MAX)
                        entry.append("null");
                    else
                        entry.append("%d", static_cast<int>(satellite.elevation_deg));
                    entry.append(",\"azimuth\":");
                    if (satellite.azimuth_deg == INT16_MAX)
                        entry.append("null");
                    else
                        entry.append("%d", static_cast<int>(satellite.azimuth_deg));
                    entry.append("}");
                    if (entry.send(request) != ESP_OK)
                        return ESP_FAIL;
                }
                if (httpd_resp_sendstr_chunk(request, "]}") != ESP_OK)
                    return ESP_FAIL;
            }

            if (service_enabled(ptp_l2_service) || service_enabled(ptp_l3_service))
            {
                int64_t follower_sample_us = 0;
                const size_t count = s_state.followers(follower_sample_us, s_state.follower_scratch.data(), s_state.follower_scratch.size());
                if (count != SIZE_MAX &&
                    ((service_enabled(ptp_l2_service) && send_followers(request, false, count, follower_sample_us) != ESP_OK) ||
                     (service_enabled(ptp_l3_service) && send_followers(request, true, count, follower_sample_us) != ESP_OK)))
                    return ESP_FAIL;
            }

            std::array<NtpRequest, 50> recent;
            size_t count = 0;
            const bool wall_valid = status.utc_epoch != 0 && s_state.format_date_time != nullptr;
            const int64_t wall_us = static_cast<int64_t>(status.utc_epoch) * second;
            if (service_enabled(ntp_service))
            {
                portENTER_CRITICAL(&s_recent_requests_mux);
                for (size_t i = 0; i < s_recent_requests.size() && count < s_state.record.settings.ntp_count; ++i)
                {
                    auto &sample = s_recent_requests.newest(i);
                    if (sample.sample_us <= now)
                    {
                        // Resolve each event once so polling-phase rounding cannot change an existing row.
                        if (sample.utc_epoch == 0 && wall_valid)
                            sample.utc_epoch = static_cast<std::time_t>((wall_us - (now - sample.sample_us)) / second);
                        recent[count++] = sample;
                    }
                }
                portEXIT_CRITICAL(&s_recent_requests_mux);
                if (httpd_resp_sendstr_chunk(request, STARTUP_HEALTH_TEST_ENABLED
                                                          ? ",\"ntpIncludesHealthTests\":true,\"ntpRequests\":["
                                                          : ",\"ntpIncludesHealthTests\":false,\"ntpRequests\":[") != ESP_OK)
                    return ESP_FAIL;
                for (size_t i = 0; i < count; ++i)
                {
                    char address[INET6_ADDRSTRLEN];
                    if (inet_ntop(recent[i].family, recent[i].address, address, sizeof(address)) == nullptr)
                        return ESP_ERR_INVALID_STATE;
                    JsonBuffer entry;
                    entry.append("%s{\"address\":\"%s\",\"sampleUs\":%lld", i == 0 ? "" : ",", address,
                                 static_cast<long long>(recent[i].sample_us));
                    if (recent[i].stratum != 0)
                        entry.append(",\"stratum\":%u", static_cast<unsigned>(recent[i].stratum));
                    if (recent[i].utc_epoch != 0 && s_state.format_date_time != nullptr)
                    {
                        char local[48];
                        s_state.format_date_time(recent[i].utc_epoch, local, sizeof(local), true);
                        entry.append(",\"dateTime\":");
                        entry.string(local);
                    }
                    entry.append("}");
                    if (entry.send(request) != ESP_OK)
                        return ESP_FAIL;
                }
                if (httpd_resp_sendstr_chunk(request, "]") != ESP_OK)
                    return ESP_FAIL;
            }

            if (httpd_resp_sendstr_chunk(request, ",\"history\":[") != ESP_OK)
                return ESP_FAIL;
            const bool history_wall_valid = status.utc_epoch != 0 && s_state.format_date_time != nullptr;
            const int64_t history_wall_us = static_cast<int64_t>(status.utc_epoch) * second;
            const size_t history_count = std::min<size_t>(s_state.history.size(), s_state.record.settings.history_count);
            for (size_t i = 0; i < history_count; ++i)
            {
                const auto &sample = s_state.history.newest(i);
                JsonBuffer entry;
                entry.append("%s{\"sampleUs\":%lld,\"synchronized\":%s", i == 0 ? "" : ",",
                             static_cast<long long>(sample.sample_us), sample.synchronized ? "true" : "false");
                std::time_t sample_epoch = sample.utc_epoch;
                if (sample_epoch == 0 && history_wall_valid)
                    sample_epoch = static_cast<std::time_t>((history_wall_us - (now - sample.sample_us)) / second);
                if (sample_epoch != 0 && s_state.format_date_time != nullptr)
                {
                    char local[48];
                    s_state.format_date_time(sample_epoch, local, sizeof(local), status.show_date_before_time);
                    entry.append(",\"dateTime\":");
                    entry.string(local);
                }
                history_fields(entry, sample);
                entry.append("}");
                if (entry.send(request) != ESP_OK)
                    return ESP_FAIL;
            }
            if (httpd_resp_sendstr_chunk(request, "]}") != ESP_OK)
                return ESP_FAIL;
            return httpd_resp_sendstr_chunk(request, nullptr);
        }

        esp_err_t home_response(httpd_req_t *request)
        {
            if (!s_state.record.settings.dark)
                return httpd_resp_sendstr(request, webui_html);

            constexpr char html_tag_start[] = "<html ";
            const char *html_tag = std::strstr(webui_html, html_tag_start);
            if (html_tag == nullptr)
                return httpd_resp_sendstr(request, webui_html);

            const char *attributes = html_tag + sizeof(html_tag_start) - 1;
            if (httpd_resp_send_chunk(request, webui_html, attributes - webui_html) != ESP_OK ||
                httpd_resp_sendstr_chunk(request, "data-theme=\"dark\" ") != ESP_OK ||
                httpd_resp_sendstr_chunk(request, attributes) != ESP_OK)
                return ESP_FAIL;
            return httpd_resp_sendstr_chunk(request, nullptr);
        }

        esp_err_t route(httpd_req_t *request)
        {
            const Transport transport = *static_cast<const Transport *>(request->user_ctx);
            const bool certificate_request = request->method == HTTP_POST && std::strcmp(request->uri, "/api/certificate") == 0;
            const bool key_request = request->method == HTTP_POST && std::strcmp(request->uri, "/api/key/reveal") == 0;
            if ((certificate_request || key_request) && transport != Transport::https)
                return reject_without_draining(request, "403 Forbidden", "This operation requires HTTPS.");
            if (request->content_len > (certificate_request ? max_certificate_body : max_form_body))
                return reject_without_draining(request, "413 Payload Too Large", "Request body exceeds the allowed size.");
            if (request->method == HTTP_GET && request->content_len != 0)
                return reject_without_draining(request, "400 Bad Request", "GET does not accept a request body.");
            if (s_state.ready_ethernet() == nullptr)
                return reject_without_draining(request, "503 Service Unavailable", "Ethernet address unavailable. Retry after reconnecting.");
            sockaddr_storage peer{};
            socklen_t address_length = sizeof(peer);
            if (getpeername(httpd_req_to_sockfd(request), reinterpret_cast<sockaddr *>(&peer), &address_length) != 0)
                return reject_without_draining(request, "403 Forbidden", "Peer address unavailable.");
            const bool ipv4 = peer.ss_family == AF_INET ||
                              (peer.ss_family == AF_INET6 &&
                               IN6_IS_ADDR_V4MAPPED(&reinterpret_cast<const sockaddr_in6 &>(peer).sin6_addr));
            if ((peer.ss_family != AF_INET && peer.ss_family != AF_INET6) ||
                (ipv4 ? effective_ip_mode() == 2 : effective_ip_mode() == 1))
                return reject_without_draining(request, "403 Forbidden", "Peer address family is disabled.");
            if (!s_state.boot_settings.login_required && !valid_bypass_host(request, transport))
                return reject_without_draining(request, "403 Forbidden", "Use the device IP address or its local mDNS name in login bypass mode.");
            const RequestLock lock;
            if (!lock.acquired)
            {
                httpd_resp_set_hdr(request, "Retry-After", "1");
                return reject_without_draining(request, "503 Service Unavailable", "WebUI is busy. Retry shortly.");
            }
            if (s_state.storage_fault.load())
                return reject_without_draining(request, "503 Service Unavailable", "Configuration storage fault. Use the physical console.");
            if (s_state.reboot_at.load() != 0)
                return reject_without_draining(request, "503 Service Unavailable", "Restart scheduled.");
            if (s_state.reload_certificate.load())
                return reject_without_draining(request, "503 Service Unavailable", "HTTPS identity is changing. Reconnect shortly.");
            if (s_state.stopping.load())
                return reject_without_draining(request, "503 Service Unavailable", "WebUI is stopping. Reconnect shortly.");
            const auto uri = request->uri;
            if (std::strchr(uri, '?') != nullptr)
                return reject_without_draining(request, "400 Bad Request", "Management routes do not accept query parameters.");
            if (request->method == HTTP_GET && (std::strcmp(uri, "/") == 0 || std::strcmp(uri, "/style.css") == 0 ||
                                                std::strcmp(uri, "/app.js") == 0 || std::strcmp(uri, "/help") == 0 ||
                                                std::strcmp(uri, "/favicon.svg") == 0 || std::strcmp(uri, "/favicon.ico") == 0))
            {
                secure_headers(request);
                const bool home = std::strcmp(uri, "/") == 0;
                const bool css = std::strcmp(uri, "/style.css") == 0;
                const bool js = std::strcmp(uri, "/app.js") == 0;
                const bool favicon = std::strcmp(uri, "/favicon.svg") == 0 || std::strcmp(uri, "/favicon.ico") == 0;
                httpd_resp_set_type(request, home      ? "text/html; charset=utf-8"
                                             : css     ? "text/css; charset=utf-8"
                                             : js      ? "application/javascript; charset=utf-8"
                                             : favicon ? "image/svg+xml"
                                                       : "text/plain; charset=utf-8");
                if (home)
                    return home_response(request);
                return httpd_resp_sendstr(request, css       ? webui_css
                                                   : js      ? webui_js
                                                   : favicon ? webui_favicon
                                                             : webui_help);
            }
            Session *session = get_session(request, transport);
            if (session != nullptr && handoff_target(*session))
                httpd_resp_set_hdr(request, "X-WebUI-Takeover", "1");
            if (request->method == HTTP_GET && std::strcmp(uri, "/api/session") == 0)
            {
                if (session != nullptr)
                    return session_response(request, session);
                const bool replaced = replaced_session(request, transport);
                if (session_check(request))
                    return json_response(request, replaced ? "{\"authenticated\":false,\"replaced\":true}" : "{\"authenticated\":false}");
                if (s_state.boot_settings.login_required)
                    return login_challenge_response(request, transport, nullptr, replaced);
                return sign_in(request, transport, nullptr);
            }

            const bool login_request = request->method == HTTP_POST && std::strcmp(uri, "/api/login") == 0;
            if (!login_request && session == nullptr)
            {
                if (replaced_session(request, transport))
                {
                    if (request->content_len != 0)
                        httpd_resp_set_hdr(request, "Connection", "close");
                    httpd_resp_set_status(request, "401 Unauthorized");
                    json_response(request, "{\"error\":\"Signed out because you signed in elsewhere.\",\"replaced\":true}");
                    return request->content_len != 0 ? ESP_FAIL : ESP_OK;
                }
                return reject_without_draining(request, "401 Unauthorized", "Log in to continue.");
            }
            if (request->method == HTTP_POST)
            {
                if (!same_origin(request, transport) ||
                    !(login_request ? valid_login_csrf(request, transport) : valid_csrf(request, *session)))
                    return reject_without_draining(request, "403 Forbidden", "Origin or CSRF token not accepted.");
                if (certificate_request)
                {
                    if (s_state.record.credential.bootstrap)
                        return reject_without_draining(request, "403 Forbidden", "Replace the default password first.");
                    session->used = esp_timer_get_time();
                    return change_certificate(request, transport);
                }
                const ClearForm clear_form;
                auto &form = s_form;
                if (!form.read(request))
                    return reject_without_draining(request, "400 Bad Request", "Invalid request form.");
                if (login_request)
                {
                    if (const char *ticket = form.find("ticket"); ticket != nullptr)
                        return form.count == 1 ? continue_takeover(request, transport, ticket)
                                               : error(request, "400 Bad Request", "Expected one ticket field.");
                    return s_state.boot_settings.login_required ? login(request, transport, form, session) : error(request, "403 Forbidden", "Password login is disabled in login bypass mode.");
                }
                session->used = esp_timer_get_time();
                if (std::strcmp(uri, "/api/session") == 0)
                    return session_response(request, session);
                if (std::strcmp(uri, "/api/logout") == 0)
                    return logout(request, transport, *session);
                if (std::strcmp(uri, "/api/password") == 0)
                    return change_password(request, transport, form);
                if (s_state.record.credential.bootstrap)
                    return error(request, "403 Forbidden", "Replace the default password first.");
                if (std::strcmp(uri, "/api/drafts") == 0)
                    return save_drafts(request, transport, form, *session);
                if (key_request)
                    return reveal_key(request, transport, form);
                return update_settings(request, transport, form);
            }
            if (s_state.record.credential.bootstrap)
                return error(request, "403 Forbidden", "Replace the default password first.");
            if (std::strcmp(uri, "/api/settings") == 0)
            {
                session->used = esp_timer_get_time();
                return settings_response(request, transport);
            }
            if (std::strcmp(uri, "/api/drafts") == 0)
                return drafts_response(request, transport);
            if (std::strcmp(uri, "/api/switch") == 0)
            {
                session->used = esp_timer_get_time();
                const bool available = s_state.external_switch_gpio >= 0;
                return json_response(request, !available             ? "{\"available\":false,\"on\":false}"
                                              : external_switch_on() ? "{\"available\":true,\"on\":true}"
                                                                     : "{\"available\":true,\"on\":false}");
            }
            return live_response(request);
        }

        constexpr size_t https_stack_size = 14336;
        constexpr size_t http_stack_size = 8192;

        esp_err_t listen(httpd_handle_t &server, esp_netif_t *netif, Transport transport)
        {
            auto result = esp_netif_get_netif_impl_name(netif, s_state.ethernet_interface.ifr_name);
            if (result != ESP_OK || s_state.ethernet_interface.ifr_name[0] == '\0')
                return result == ESP_OK ? ESP_ERR_INVALID_STATE : result;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
            httpd_ssl_config_t config = HTTPD_SSL_CONFIG_DEFAULT();
#pragma GCC diagnostic pop
            config.httpd.task_priority = tskIDLE_PRIORITY + 2;
            const bool https = transport == Transport::https;
            config.transport_mode = https ? HTTPD_SSL_TRANSPORT_SECURE : HTTPD_SSL_TRANSPORT_INSECURE;
            config.httpd.stack_size = https ? https_stack_size : http_stack_size;
            config.httpd.max_open_sockets = https ? 2 : 1;
            config.httpd.max_uri_handlers = 19;
            config.httpd.backlog_conn = 2;
            config.httpd.ctrl_port = https ? 32769 : 32770;
            config.httpd.if_name = &s_state.ethernet_interface;
            config.httpd.recv_wait_timeout = 2;
            config.httpd.send_wait_timeout = 2;
            config.tls_handshake_timeout_ms = 2500;
            config.httpd.lru_purge_enable = true;
            if (https)
            {
                const bool self_signed = s_state.record.settings.certificate_slot == 0;
                config.servercert = self_signed ? s_state.identity.certificate : s_state.uploaded.certificate;
                config.servercert_len = std::strlen(reinterpret_cast<const char *>(config.servercert)) + 1;
                config.prvtkey_pem = self_signed ? s_state.identity.private_key : s_state.uploaded.private_key;
                config.prvtkey_len = std::strlen(reinterpret_cast<const char *>(config.prvtkey_pem)) + 1;
            }
            result = httpd_ssl_start(&server, &config);
            if (result != ESP_OK)
                return result;

            static constexpr httpd_uri_t routes[] = {
                {.uri = "/", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/style.css", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/app.js", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/favicon.svg", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/favicon.ico", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/help", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/session", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/session", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/login", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/logout", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/password", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/certificate", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/key/reveal", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/settings", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/settings", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/drafts", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/drafts", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/live", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/switch", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
            };
            static Transport http_transport = Transport::http;
            static Transport https_transport = Transport::https;
            for (auto entry : routes)
            {
                entry.user_ctx = https ? &https_transport : &http_transport;
                result = httpd_register_uri_handler(server, &entry);
                if (result != ESP_OK)
                    break;
            }
            if (result != ESP_OK)
            {
                httpd_ssl_stop(server);
                server = nullptr;
            }
            return result;
        }

        // Replaces the stored built-in identity only after the new one has been saved.
        bool create_builtin_identity()
        {
            if (s_state.status().utc_epoch == 0)
                return false;
            const std::unique_ptr<Identity> fresh{new (std::nothrow) Identity{}};
            if (!fresh)
            {
                ESP_LOGE(tag, "WebUI could not create the self-signed TLS identity: insufficient memory");
                return false;
            }
            const bool created = save_builtin_identity(*fresh);
            if (created)
            {
                s_state.identity = *fresh;
                s_state.identity_pending = false;
            }
            mbedtls_platform_zeroize(fresh.get(), sizeof(*fresh));
            return created;
        }

        struct Listeners
        {
            httpd_handle_t https = nullptr;
            httpd_handle_t http = nullptr;

            bool active() const { return https != nullptr || http != nullptr; }
        };

        bool stop(Listeners &listeners)
        {
            s_state.stopping.store(true);
            const auto stop_one = [](httpd_handle_t &handle)
            {
                if (handle == nullptr)
                    return true;
                const auto result = httpd_ssl_stop(handle);
                if (result != ESP_OK)
                {
                    ESP_LOGE(tag, "Could not stop WebUI: %s", esp_err_to_name(result));
                    return false;
                }
                handle = nullptr;
                return true;
            };
            const bool stopped_https = stop_one(listeners.https);
            const bool stopped_http = stop_one(listeners.http);
            if (!stopped_https || !stopped_http)
                return false;
            invalidate_sessions();
            s_collect_rate.store(false, std::memory_order_relaxed);
            s_last_rate.store(-1, std::memory_order_relaxed);
            s_ntp_requests_this_second.store(0, std::memory_order_relaxed);
            portENTER_CRITICAL(&s_recent_requests_mux);
            s_recent_requests.clear();
            portEXIT_CRITICAL(&s_recent_requests_mux);
            s_state.stopping.store(false);
            return true;
        }

        void serial_command(const char *line, Listeners &listeners)
        {
            if (std::strcmp(line, "webui authorize") == 0)
            {
                const RequestLock lock;
                if (!lock.acquired)
                {
                    std::printf("\nWebUI is busy; try again.\n");
                    return;
                }
                if (s_state.boot_settings.login_required)
                {
                    std::printf("\nUse your current administrator password while login is required.\n");
                    return;
                }
                random_hex(s_state.authorize_code);
                s_state.authorize_until = esp_timer_get_time() + 60 * second;
                std::printf("\nWebUI single-use HTTPS authorization code (60 seconds): %s\n", s_state.authorize_code);
                std::fflush(stdout);
                return;
            }

            const bool password = std::strcmp(line, "webui recover") == 0;
            const bool network = std::strcmp(line, "webui network-defaults") == 0;
            const bool access = std::strcmp(line, "webui access-defaults") == 0;
            const bool http_bypass = std::strcmp(line, "webui http-bypass") == 0;
            const bool factory_reset = std::strcmp(line, "webui factory-reset") == 0;
            if (password || network || access || http_bypass || factory_reset)
            {
                s_state.recovery = password ? State::Recovery::password : network     ? State::Recovery::network
                                                                      : access        ? State::Recovery::access
                                                                      : factory_reset ? State::Recovery::factory_reset
                                                                                      : State::Recovery::http_bypass;
                random_hex(s_state.recover_code);
                s_state.recover_until = esp_timer_get_time() + 60 * second;
                std::printf("\nConfirm %s within 60 seconds: webui confirm %s\n",
                            password ? "WebUI credential recovery" : network     ? "restoring compiled network settings and restarting"
                                                                 : access        ? "restoring HTTPS-only access with login required and restarting"
                                                                 : factory_reset ? "erasing ALL WebUI settings, password, keys and certificates "
                                                                                   "(restoring firmware defaults) and restarting"
                                                                                 : "enabling unencrypted HTTP login bypass and restarting (isolated network only)",
                            s_state.recover_code);
                std::fflush(stdout);
            }
            else if (std::strncmp(line, "webui confirm ", 14) == 0 && s_state.recover_until > esp_timer_get_time() &&
                     std::strcmp(line + 14, s_state.recover_code) == 0)
            {
                s_state.recover_until = 0;
                if (!stop(listeners))
                    return;
                if (s_state.recovery == State::Recovery::factory_reset)
                {
                    // Restart even after a failure: the stored records may no longer match the loaded ones.
                    if (erase_all_records())
                        std::printf("\nWebUI factory reset complete. Restarting.\n");
                    else
                        std::printf("\nWebUI factory reset failed; restarting to reload the stored settings.\n");
                    std::fflush(stdout);
                    s_state.reboot_at.store(esp_timer_get_time() + second);
                    return;
                }
                Record candidate = s_state.record;
                const auto &defaults = s_state.defaults;
                if (s_state.recovery == State::Recovery::password)
                {
                    candidate.settings.login_required = 1;
                    candidate.settings.http_bypass_confirmed = 0;
                    if (provision_password(candidate) && !s_state.boot_settings.login_required)
                        s_state.reboot_at.store(esp_timer_get_time() + second);
                }
                else
                {
                    if (s_state.recovery == State::Recovery::network)
                    {
                        candidate.settings.network = defaults.network;
                        if (candidate.settings.ip_mode == 7)
                        {
                            candidate.settings.services = defaults.services;
                            candidate.settings.enabled = defaults.enabled;
                            candidate.settings.http_enabled = defaults.http_enabled;
                            candidate.settings.https_enabled = defaults.https_enabled;
                            candidate.settings.login_required = defaults.login_required;
                            candidate.settings.http_bypass_confirmed = 0;
                        }
                        candidate.settings.ip_mode = defaults.ip_mode;
                    }
                    else if (s_state.recovery == State::Recovery::access)
                    {
                        candidate.settings.enabled = defaults.enabled;
                        candidate.settings.http_enabled = defaults.http_enabled;
                        candidate.settings.https_enabled = defaults.https_enabled;
                        candidate.settings.login_required = defaults.login_required;
                        candidate.settings.http_bypass_confirmed = 0;
                    }
                    else
                    {
                        candidate.settings.enabled = webui_enabled;
                        candidate.settings.http_enabled = 1;
                        candidate.settings.login_required = 0;
                        candidate.settings.http_bypass_confirmed = 1;
                    }
                    if (const char *problem = access_problem(candidate); problem != nullptr)
                    {
                        std::printf("\nWebUI settings unchanged: %s\n", problem);
                        return;
                    }
                    if (const char *problem = service_problem(candidate.settings); problem != nullptr)
                    {
                        std::printf("\nWebUI settings unchanged: %s\n", problem);
                        return;
                    }
                    if (candidate.settings == s_state.record.settings || commit(candidate))
                    {
                        std::printf("\nWebUI settings saved. Restarting.\n");
                        std::fflush(stdout);
                        s_state.reboot_at.store(esp_timer_get_time() + second);
                    }
                }
            }
            else if (std::strcmp(line, "webui enable") == 0 && stop(listeners))
            {
                Record candidate = s_state.record;
                candidate.settings.enabled = webui_enabled;
                if (const char *problem = access_problem(candidate); problem != nullptr)
                {
                    std::printf("\nWebUI not enabled: %s Use webui access-defaults.\n", problem);
                    return;
                }
                if (candidate.settings == s_state.record.settings || commit(candidate))
                {
                    std::printf("\nWebUI enabled. Restarting.\n");
                    std::fflush(stdout);
                    s_state.reboot_at.store(esp_timer_get_time() + second);
                }
            }
            else if (std::strcmp(line, "webui self-signed-certificate-reset") == 0)
            {
                if (!s_startup_complete.load(std::memory_order_acquire) || s_state.status().utc_epoch == 0)
                {
                    std::printf("\nA new self-signed certificate needs GNSS time. Wait until the device is Open for Business "
                                "and synchronized, then try again.\n");
                    return;
                }
                if (!stop(listeners) || !create_builtin_identity())
                    return;
                Record candidate = s_state.record;
                candidate.settings.certificate_slot = 0;
                if (candidate.settings == s_state.record.settings || commit(candidate))
                {
                    s_state.certificate_ready = load_certificate();
                    if (s_state.certificate_ready)
                        std::printf("WebUI self-signed certificate renewed; valid until %s. Download it, verify its "
                                    "fingerprint and trust it again.\n",
                                    s_state.certificate.valid_until);
                    std::fflush(stdout);
                }
            }
            else if (std::strncmp(line, "webui confirm", 13) == 0)
            {
                std::printf("\nWebUI confirmation code is wrong or expired; type the original webui command again.\n");
            }
            else if (std::strncmp(line, "webui", 5) == 0 && std::strcmp(line, "webui enable") != 0 &&
                     std::strcmp(line, "webui self-signed-certificate-reset") != 0)
            {
                std::printf("\nUnknown WebUI command. Available: webui recover, webui network-defaults, "
                            "webui access-defaults, webui self-signed-certificate-reset, webui http-bypass, webui enable, webui authorize, "
                            "webui factory-reset\n");
            }
        }

        void restart_if_due(int64_t now)
        {
            const int64_t reboot = s_state.reboot_at.load();
            if (reboot != 0 && now >= reboot)
            {
                if (s_state.restart_reason != nullptr)
                    s_state.controlled_restart(s_state.restart_reason);
                else
                    esp_restart();
            }
        }

        // Starting a listener must leave a contiguous internal block for TLS sessions and the time services.
        bool listener_memory_available(Transport transport)
        {
            constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
            constexpr size_t reserve = 16 * 1024;
            const size_t needed = (transport == Transport::https ? https_stack_size : http_stack_size) + reserve;
            const size_t largest = heap_caps_get_largest_free_block(caps);
            if (largest >= needed)
                return true;
            ESP_LOGW(tag, "WebUI %s start deferred: largest free internal block is %u bytes; %u needed",
                     transport == Transport::https ? "HTTPS" : "HTTP", static_cast<unsigned>(largest),
                     static_cast<unsigned>(needed));
            return false;
        }

        void log_listener_memory(const char *event)
        {
            if (debugEnabled)
            {
                constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
                ESP_LOGI(tag, "WebUI listeners %s; internal heap free %u, minimum free %u, largest block %u bytes", event,
                         static_cast<unsigned>(heap_caps_get_free_size(caps)),
                         static_cast<unsigned>(heap_caps_get_minimum_free_size(caps)),
                         static_cast<unsigned>(heap_caps_get_largest_free_block(caps)));
            }
            else
            {
                (void)event;
            }
        }

        class ExternalSwitch
        {
        public:
            explicit ExternalSwitch(int gpio)
            {
                if (gpio < 0)
                    return;
                const auto pin = static_cast<gpio_num_t>(gpio);
                gpio_config_t config{};
                config.pin_bit_mask = 1ULL << gpio;
                config.mode = GPIO_MODE_INPUT;
                config.pull_up_en = GPIO_PULLUP_ENABLE;
                config.pull_down_en = GPIO_PULLDOWN_DISABLE;
                config.intr_type = GPIO_INTR_DISABLE;
                auto result = gpio_config(&config);
                if (result == ESP_OK)
                {
                    result = gpio_install_isr_service(0);
                    if (result == ESP_ERR_INVALID_STATE)
                        result = ESP_OK; // The shared GPIO ISR service is already installed.
                }
                if (result == ESP_OK)
                    result = gpio_set_intr_type(pin, GPIO_INTR_ANYEDGE);
                if (result == ESP_OK)
                    result = gpio_isr_handler_add(pin, notify_edge, xTaskGetCurrentTaskHandle());
                if (result != ESP_OK)
                {
                    ESP_LOGE(tag, "WebUI external switch GPIO %d unavailable: %s", gpio, esp_err_to_name(result));
                    return;
                }
                pin_ = pin;
                sample_at_ = esp_timer_get_time() + settle_us();
            }

            bool update(int64_t now)
            {
                if (pin_ == GPIO_NUM_NC)
                    return false;
                if (ulTaskNotifyTake(pdTRUE, 0) != 0)
                    sample_at_ = now + settle_us();
                if (sample_at_ == 0 || now < sample_at_)
                    return false;
                const bool closed = gpio_get_level(pin_) == 0;
                if (ulTaskNotifyTake(pdTRUE, 0) != 0)
                {
                    sample_at_ = esp_timer_get_time() + settle_us();
                    return false;
                }
                sample_at_ = 0;
                const bool changed = closed != closed_;
                closed_ = closed;
                return changed;
            }

            bool closed() const { return closed_; }

            void wait()
            {
                constexpr int64_t supervisor_ms = 250;
                if (pin_ == GPIO_NUM_NC)
                {
                    vTaskDelay(pdMS_TO_TICKS(supervisor_ms));
                    return;
                }
                int64_t wait_ms = supervisor_ms;
                if (sample_at_ != 0)
                    wait_ms = std::clamp<int64_t>((sample_at_ - esp_timer_get_time() + 999) / 1000 + 1, 1, supervisor_ms);
                auto ticks = pdMS_TO_TICKS(static_cast<uint32_t>(wait_ms));
                if (ticks == 0)
                    ticks = 1;
                if (ulTaskNotifyTake(pdTRUE, ticks) != 0)
                    sample_at_ = esp_timer_get_time() + settle_us();
            }

        private:
            // Opening fails closed quickly; closing must stay steady so bounce cannot churn listener restarts.
            static constexpr int64_t open_settle_us = 30 * 1000LL;
            static constexpr int64_t close_settle_us = 1000 * 1000LL;

            int64_t settle_us() const { return closed_ ? open_settle_us : close_settle_us; }

            static void notify_edge(void *task)
            {
                BaseType_t wake = pdFALSE;
                vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(task), &wake);
                if (wake)
                    portYIELD_FROM_ISR();
            }

            gpio_num_t pin_ = GPIO_NUM_NC;
            int64_t sample_at_ = 0;
            bool closed_ = false;
        };

        bool s_switch_probe_ready = false;

        // A one-shot read at the user's request, not monitoring: switch mode may only be chosen while the switch is on.
        bool external_switch_on()
        {
            const int gpio = s_state.external_switch_gpio;
            if (gpio < 0)
                return false;
            const auto pin = static_cast<gpio_num_t>(gpio);
            // In switch mode ExternalSwitch owns the pin; reconfiguring it would remove its edge interrupt.
            if (s_state.boot_settings.enabled != webui_external_switch && !s_switch_probe_ready)
            {
                gpio_config_t config{};
                config.pin_bit_mask = 1ULL << gpio;
                config.mode = GPIO_MODE_INPUT;
                config.pull_up_en = GPIO_PULLUP_ENABLE;
                config.pull_down_en = GPIO_PULLDOWN_DISABLE;
                config.intr_type = GPIO_INTR_DISABLE;
                if (gpio_config(&config) != ESP_OK)
                    return false;
                s_switch_probe_ready = true;
            }
            // Every sample over about 25 ms must read closed, so bounce or noise reads as off.
            const auto ticks = pdMS_TO_TICKS(5);
            for (int i = 0; i < 5; ++i)
            {
                vTaskDelay(ticks != 0 ? ticks : 1);
                if (gpio_get_level(pin) != 0)
                    return false;
            }
            return true;
        }

        esp_netif_t *wanted_webui_ethernet(bool switch_closed, int64_t now, int64_t &identity_retry_at)
        {
            if (s_state.reboot_at.load() != 0 || s_state.storage_fault.load())
                return nullptr;
            esp_netif_t *const ethernet = s_state.ready_ethernet();
            if (ethernet == nullptr)
                return nullptr;

            if (s_state.identity_pending && now >= identity_retry_at && s_state.status().utc_epoch != 0)
            {
                const RequestLock lock;
                if (lock.acquired && !s_state.reload_certificate.load())
                {
                    if (create_builtin_identity())
                    {
                        if (s_state.record.settings.certificate_slot == 0)
                            s_state.certificate_ready = load_certificate();
                    }
                    else
                        identity_retry_at = now + 30 * second;
                }
            }

            const auto mode = s_state.boot_settings.enabled;
            const bool allow_access = mode == webui_enabled || (mode == webui_external_switch && switch_closed);
            return allow_access && (!s_state.boot_settings.https_enabled || s_state.certificate_ready) ? ethernet : nullptr;
        }

        bool log_certificate_expiry()
        {
            if (s_state.boot_settings.enabled == webui_disabled || !s_state.boot_settings.https_enabled)
                return true;
            const RequestLock lock;
            if (!lock.acquired || s_state.reload_certificate.load())
                return false;
            const bool self_signed = s_state.record.settings.certificate_slot == 0;
            const char *const kind = self_signed ? "self-signed" : "uploaded";
            const char *const renew = self_signed
                                          ? "run 'webui self-signed-certificate-reset' on the serial console, then trust the new certificate"
                                          : "upload a replacement certificate";
            const std::time_t expiry = s_state.certificate_ready ? s_state.certificate.expiry_epoch : 0;
            if (expiry <= 0)
            {
                ESP_LOGE(tag, "WebUI %s HTTPS certificate is not available; its expiry is unknown", kind);
                return true;
            }
            std::tm utc{};
            char expires[32] = "unknown";
            if (gmtime_r(&expiry, &utc) != nullptr)
                std::strftime(expires, sizeof(expires), "%Y-%m-%d %H:%M:%S UTC", &utc);
            const std::time_t now = s_state.utc_now();
            const long long days = (static_cast<long long>(expiry) - now) / (24 * 60 * 60);
            switch (certificate_expiry(now, expiry))
            {
            case CertificateExpiry::normal:
                ESP_LOGI(tag, "WebUI %s HTTPS certificate expires %s (in %lld days)", kind, expires, days);
                break;
            case CertificateExpiry::warning:
                ESP_LOGW(tag, "WebUI %s HTTPS certificate expires %s (in %lld days); to renew it, %s", kind, expires, days, renew);
                break;
            case CertificateExpiry::urgent:
                if (expiry <= now)
                    ESP_LOGE(tag, "WebUI %s HTTPS certificate expired %s; to renew it, %s", kind, expires, renew);
                else
                    ESP_LOGE(tag, "WebUI %s HTTPS certificate expires %s (in %lld days); to renew it, %s", kind, expires, days, renew);
                break;
            case CertificateExpiry::unknown:
                ESP_LOGW(tag, "WebUI %s HTTPS certificate expires %s; the current time is unavailable", kind, expires);
                break;
            }
            return true;
        }

        void supervise(void *)
        {
            if (!initialize())
            {
                mbedtls_platform_zeroize(&s_state.identity, sizeof(s_state.identity));
                vTaskDelete(nullptr);
                return;
            }
            bool expiry_logged = false;
            int64_t identity_retry_at = 0;
            Listeners listeners;
            ExternalSwitch external_switch(s_state.boot_settings.enabled == webui_external_switch ? s_state.external_switch_gpio : -1);
            const int original_flags = fcntl(STDIN_FILENO, F_GETFL);
            const bool serial = original_flags >= 0 &&
                                ((original_flags & O_NONBLOCK) != 0 ||
                                 fcntl(STDIN_FILENO, F_SETFL, original_flags | O_NONBLOCK) == 0);
            bool usb_serial = false;
#if WEBUI_USB_SERIAL_JTAG_INPUT
            usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
            if (usb_serial_jtag_is_driver_installed() || usb_serial_jtag_driver_install(&usb_config) == ESP_OK)
            {
                // Route console output through the driver too, so it does not contend with the driver for the FIFO.
                usb_serial_jtag_vfs_use_driver();
                usb_serial = true;
            }
            else
                ESP_LOGW(tag, "WebUI serial commands are unavailable on the USB Serial/JTAG port");
#endif
            if (!serial && !usb_serial)
                ESP_LOGW(tag, "WebUI local serial commands are unavailable on this console");
            const auto read_console = [&](char &c)
            {
                if (serial && read(STDIN_FILENO, &c, 1) == 1)
                    return true;
#if WEBUI_USB_SERIAL_JTAG_INPUT
                if (usb_serial && usb_serial_jtag_read_bytes(&c, 1, 0) == 1)
                    return true;
#endif
                return false;
            };
            char line[64]{};
            size_t line_length = 0;
            bool overflow = false;
            int64_t retry_at = 0;
            std::time_t handled_minute = -1;
            for (;;)
            {
                const int64_t now = esp_timer_get_time();
                if (s_ote_service_callback != nullptr)
                    s_ote_service_callback();
                if (external_switch.update(now))
                    retry_at = 0;
                const int64_t reboot = s_state.reboot_at.load();
                restart_if_due(now);
                if (s_state.reload_certificate.load())
                {
                    if (!stop(listeners))
                    {
                        external_switch.wait();
                        continue;
                    }
                    Identity *const staged = s_state.staged_identity.exchange(nullptr);
                    if (staged != nullptr)
                    {
                        s_state.identity = *staged;
                        s_state.identity_pending = false;
                        discard_identity(staged);
                    }
                    s_state.certificate_ready = load_certificate();
                    if (staged != nullptr && s_state.certificate_ready)
                    {
                        std::printf("WebUI self-signed certificate reset from the WebUI; valid until %s. HTTP access is "
                                    "enabled. Download the certificate, verify its fingerprint and trust it again.\n",
                                    s_state.certificate.valid_until);
                        std::fflush(stdout);
                    }
                    retry_at = 0;
                    s_state.reload_certificate.store(false);
                }
                if ((serial || usb_serial) && reboot == 0)
                {
                    char c;
                    bool echoed = false;
                    for (size_t i = 0; i < sizeof(line) && read_console(c); ++i)
                    {
                        // idf.py monitor does not echo keystrokes, so echo them here.
                        if (c == '\n' || c == '\r')
                        {
                            if (line_length != 0 || overflow)
                            {
                                std::putchar('\n');
                                echoed = true;
                            }
                            line[line_length] = '\0';
                            if (!overflow && line_length != 0)
                                serial_command(line, listeners);
                            line_length = 0;
                            overflow = false;
                        }
                        else if (c == '\b' || c == 0x7f)
                        {
                            if (line_length != 0 && !overflow)
                            {
                                --line_length;
                                std::fputs("\b \b", stdout);
                                echoed = true;
                            }
                        }
                        else if (line_length < sizeof(line) - 1)
                        {
                            line[line_length++] = c;
                            if (c >= 0x20 && c < 0x7f)
                            {
                                std::putchar(c);
                                echoed = true;
                            }
                        }
                        else
                            overflow = true;
                    }
                    if (echoed)
                        std::fflush(stdout);
                }
                esp_netif_t *const wanted = wanted_webui_ethernet(external_switch.closed(), now, identity_retry_at);
                if (!expiry_logged && s_startup_complete.load(std::memory_order_acquire))
                    expiry_logged = log_certificate_expiry();
                if ((!wanted || s_state.stopping.load()) && listeners.active())
                {
                    if (!stop(listeners))
                    {
                        external_switch.wait();
                        continue;
                    }
                    log_listener_memory("stopped");
                }
                if (wanted && now >= retry_at)
                {
                    auto result = ESP_OK;
                    bool started = false;
                    if (s_state.boot_settings.https_enabled && listeners.https == nullptr)
                    {
                        result = listener_memory_available(Transport::https) ? listen(listeners.https, wanted, Transport::https)
                                                                             : ESP_ERR_NO_MEM;
                        started = result == ESP_OK;
                    }
                    if (result == ESP_OK && s_state.boot_settings.http_enabled && listeners.http == nullptr)
                    {
                        result = listener_memory_available(Transport::http) ? listen(listeners.http, wanted, Transport::http)
                                                                            : ESP_ERR_NO_MEM;
                        started = started || result == ESP_OK;
                    }
                    if (started)
                        log_listener_memory("started");
                    const bool collecting = listeners.active();
                    if (collecting && !s_collect_rate.load(std::memory_order_relaxed))
                        s_history_ntp_requests.store(0, std::memory_order_relaxed);
                    s_collect_rate.store(collecting, std::memory_order_relaxed);
                    if (result != ESP_OK)
                    {
                        ESP_LOGE(tag, "Could not start configured WebUI transport: %s", esp_err_to_name(result));
                        retry_at = now + 30 * second;
                    }
                }
                if (listeners.active() && s_state.reboot_at.load() == 0)
                    sample_history_if_due(handled_minute);
                external_switch.wait();
            }
        }
    }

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

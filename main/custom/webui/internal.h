// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

// Declarations shared by the WebUI implementation files. This is not part of the public WebUI
// interface (webui.h); keep it out of other components.

#include "webui.h"
#include "identity.h"
#include "ESP32TimeServerSettings.h"
#include "custom/app_metadata.h"
#include "custom/health_check.h"
#include "custom/determine_stack_sizes.h"
#include "timing_settings.h"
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
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#define WEBUI_USB_SERIAL_JTAG_INPUT 1
#else
#define WEBUI_USB_SERIAL_JTAG_INPUT 0
#endif

extern const char webui_html[] asm("_binary_index_html_start");
extern const char webui_css[] asm("_binary_style_css_start");
extern const char webui_js[] asm("_binary_app_js_start");
extern const char webui_favicon[] asm("_binary_favicon_svg_start");
extern const char webui_help[] asm("_binary_WebUI_md_start");

// Defined in custom/ui/status_display.cpp.
extern std::atomic<uint32_t> webuiRgbLedBrightnessPercent;
extern std::atomic<uint32_t> webuiButtonRestartHoldSeconds;
extern std::atomic<uint32_t> webuiButtonUptimeDisplaySeconds;

namespace webui::detail
{
    inline constexpr char tag[] = "webui";
    inline constexpr char storage_namespace[] = "time_webui";
    // WebUI records live in their own partition; devices updated over the air keep the original
    // partition table and therefore keep using the shared nvs partition.
    inline constexpr char storage_partition[] = "webui_nvs";
    inline constexpr char moved_key[] = "moved_from_nvs";
    // Kept in the shared nvs partition, outside storage_namespace (the move erases that namespace).
    // Once set, a webui_nvs partition this firmware cannot read is reported, never formatted.
    inline constexpr char partition_marker_namespace[] = "webui_part";
    inline constexpr char partition_marker_key[] = "in_use";
    extern const char *s_storage_partition;
    inline constexpr const char *settings_keys[] = {"settings_a", "settings_b"};
    inline constexpr char settings_selector[] = "active_slot";
    inline constexpr char identity_key[] = "identity";
    inline constexpr const char *certificate_keys[] = {"tls_a", "tls_b"};
    // Uncommitted proposals are opaque browser text kept until applied or cancelled. Index 1
    // holds credential, key and other HTTPS-only proposals, which HTTP sessions cannot access.
    inline constexpr const char *draft_keys[] = {"drafts", "drafts_secret"};
    inline constexpr const char *draft_fields[] = {"drafts", "secretDrafts"};
    inline constexpr size_t max_draft_sizes[] = {2048, 1536};
    inline constexpr int64_t second = 1000000;
    // Software PBKDF2 runs inside the HTTPS handler; 600000 rounds took over 16 s on
    // the P4, starving the idle-task watchdog and exceeding the browser's 8 s timeout.
    inline constexpr uint32_t password_cost = 10000;
    inline constexpr char content_type[] = "application/x-www-form-urlencoded";
    inline constexpr size_t max_form_body = 6144;
    inline constexpr size_t max_form_fields = 88;
    inline constexpr char ntp_key_field[] = "ntp_symmetric_keys";
    inline constexpr char ptp_key_field[] = "ptp_l2_symmetric_keys";
    inline constexpr char ptp_active_field[] = "PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID";
    inline constexpr char https_cookie[] = "__Host-webui=";
    inline constexpr char http_cookie[] = "webui-http=";
    inline constexpr char https_login_cookie[] = "__Host-webui-login=";
    inline constexpr char http_login_cookie[] = "webui-login-http=";
    inline constexpr char cookie_flags[] = "; Path=/; HttpOnly; SameSite=Strict";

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
    inline constexpr int64_t takeover_confirm_window = 60 * 1000000LL;
    inline constexpr int64_t takeover_poll_window = 30 * 1000000LL;
    inline constexpr int64_t handoff_grace = 5 * 1000000LL;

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

    inline constexpr EditableField editable[] = {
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

    extern State s_state;
    extern StaticSemaphore_t s_request_mutex_memory;
    extern SemaphoreHandle_t s_request_mutex;
    extern std::atomic<bool> s_startup_complete;

    struct RequestLock
    {
        bool acquired = xSemaphoreTake(s_request_mutex, 0) == pdTRUE;
        ~RequestLock()
        {
            if (acquired)
                xSemaphoreGive(s_request_mutex);
        }
    };
    extern std::atomic<bool> s_collect_rate;
    extern std::atomic<int64_t> s_live_action_until_us;
    extern std::atomic<bool> s_webui_enabled;
    extern std::atomic<int32_t> s_last_rate;
    extern std::atomic<uint32_t> s_ntp_requests_this_second;
    extern std::atomic<uint32_t> s_history_ntp_requests;
    extern portMUX_TYPE s_recent_requests_mux;
    extern Recent<NtpRequest, 50> s_recent_requests;

    // Every time service is compiled in; the selection is a runtime setting.
    inline constexpr uint8_t compiled_services = ntp_service | ptp_l2_service | ptp_l3_service;
    extern std::atomic<uint8_t> s_ready_services;
    extern std::atomic<uint32_t> s_service_generations[3];
    extern std::atomic<bool> s_ptp_policy_updating[2];

    void apply_live_services(uint8_t services);

    extern std::atomic<uint32_t> s_ptp_active_key;
    extern bool s_ptp_holdover_supported;
    // Layer 2 only is accepted when the same proposal also disables MQTT and OTE Updates.
    inline constexpr bool l2_only_supported = true;

    inline constexpr bool editable_ip_mode = PreferIPvX != 7 && (l2_only_supported || (PreferIPvX != 1 && PreferIPvX != 2));

    struct ServiceField
    {
        const char *id;
        Service service;
    };

    inline constexpr ServiceField service_fields[] = {
        {"NTP_SERVER_ENABLED", ntp_service},
        {"PTP_L2_SERVER_ENABLED", ptp_l2_service},
        {"PTP_L3_SERVER_ENABLED", ptp_l3_service},
    };
    struct FeatureField
    {
        const char *id;
        Feature feature;
    };

    inline constexpr FeatureField feature_fields[] = {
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

    uint16_t firmware_feature_defaults();

    inline constexpr const char *compiled_secrets[] = {MQTTUsername, MQTTPassword, OTEPassword};
    extern bool s_mqtt_defaults_valid;
    extern portMUX_TYPE s_mqtt_settings_mux;
    extern MqttSettings s_mqtt_settings;
    extern std::atomic<uint16_t> s_live_features;
    extern std::atomic<bool> s_mqtt_ready;
    extern std::atomic<bool> s_ote_ready;
    extern void (*s_ote_service_callback)();
    extern portMUX_TYPE s_ote_settings_mux;
    extern OteSettings s_ote_settings;
    extern std::atomic<uint8_t> s_display_format;
    extern portMUX_TYPE s_lcd_title_mux;
    extern std::array<char, 18> s_lcd_title;

    extern SemaphoreHandle_t s_timezone_mutex;

    bool apply_live_display(const Settings &next);

    void apply_live_ote(const Settings &next);

    void apply_live_mqtt(const Settings &next);

    bool valid_mqtt_broker(std::string_view value);

    const char *service_problem(const Settings &settings);

    bool webui_firmware_enabled();

    bool load_firmware_defaults(Settings &result);

    const char *key_problem(const Settings &settings);

    struct TimingAvailability
    {
        bool editable;
        const char *dependency;
    };

    TimingAvailability timing_availability(const TimingField &field);

    uint32_t timing_maximum(const TimingField &field);

    bool editable_secret_field(SecretField field);

    bool editable_device_text(const DeviceTextField &field, bool https);

    const char *access_problem(const Record &record);

    template <size_t N>
    void random_hex(char (&output)[N])
    {
        static_assert(N % 2 == 1);
        uint8_t bytes[N / 2];
        esp_fill_random(bytes, sizeof(bytes));
        encode_hex(bytes, sizeof(bytes), output);
        mbedtls_platform_zeroize(bytes, sizeof(bytes));
    }

    bool make_credential(const char *password, bool bootstrap, Credential &credential);

    bool prepare_storage();

    esp_err_t write_blob(const char *key, const void *value, size_t size);

    esp_err_t read_drafts(size_t index, char *value, size_t &size);

    esp_err_t store_drafts(size_t index, const char *value);

    void erase_drafts(bool secret);

    bool erase_all_records();

    bool commit(const Record &candidate);

    bool provision_password(Record candidate);

    bool read_boot_settings(const Settings &defaults);

    bool load_certificate();

    bool initialize();

    void invalidate_sessions();

    void secure_headers(httpd_req_t *request);

    esp_err_t json_response(httpd_req_t *request, const char *body);

    esp_err_t error(httpd_req_t *request, const char *code, const char *message);

    esp_err_t gnss_time_error(httpd_req_t *request, const char *code, const char *message);

    esp_err_t reject_without_draining(httpd_req_t *request, const char *code, const char *message);

    Session *get_session(httpd_req_t *request, Transport transport);

    void set_session_cookie(httpd_req_t *request, Transport transport, const Session *session, char (&cookie)[128]);

    esp_err_t session_response(httpd_req_t *request, const Session *session);

    esp_err_t logout(httpd_req_t *request, Transport transport, Session &session);

    bool handoff_target(const Session &session);

    void replace_session(Session &session);

    bool replaced_session(httpd_req_t *request, Transport transport);

    bool session_check(httpd_req_t *request);

    bool same_origin(httpd_req_t *request, Transport transport);

    bool valid_bypass_host(httpd_req_t *request, Transport transport);

    bool valid_csrf(httpd_req_t *request, const Session &session);

    bool valid_login_csrf(httpd_req_t *request, Transport transport);

    esp_err_t login_challenge_response(httpd_req_t *request, Transport transport, const char *ticket = nullptr,
                                       bool replaced = false);

    esp_err_t sign_in(httpd_req_t *request, Transport transport, const Session *own);

    esp_err_t continue_takeover(httpd_req_t *request, Transport transport, const char *ticket);

    bool decode_form_value(char *text);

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

    extern Form s_form;

    struct ClearForm
    {
        ~ClearForm() { s_form.clear(); }
    };

    struct CertificateBody
    {
        char bytes[max_certificate_body + 1]{};
        ~CertificateBody() { mbedtls_platform_zeroize(bytes, sizeof(bytes)); }
    };

    bool authorize_sensitive(httpd_req_t *request, Transport transport, const char *proof, esp_err_t &response);

    esp_err_t login(httpd_req_t *request, Transport transport, const Form &form, const Session *own);

    esp_err_t change_password(httpd_req_t *request, Transport transport, const Form &form);

    bool save_builtin_identity(Identity &fresh);

    void discard_identity(Identity *identity);

    esp_err_t change_certificate(httpd_req_t *request, Transport transport);

    class JsonBuffer
    {
        // Every member starts at zero so construction is a plain clear, not a copy of a 1 KB
        // constant template that each including translation unit would otherwise carry.
        char data[1024]{};
        size_t size = 0;
        bool overflowed = false;

    public:
        void append(const char *format, ...) __attribute__((format(printf, 2, 3)))
        {
            if (overflowed)
                return;
            va_list args;
            va_start(args, format);
            const int length = std::vsnprintf(data + size, sizeof(data) - size, format, args);
            va_end(args);
            overflowed = length < 0 || static_cast<size_t>(length) >= sizeof(data) - size;
            if (!overflowed)
                size += length;
        }

        void string(const char *value)
        {
            append("\"");
            for (const unsigned char *p = reinterpret_cast<const unsigned char *>(value); *p && !overflowed; ++p)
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
            if (overflowed)
            {
                ESP_LOGE(tag, "WebUI JSON response exceeded its bounded buffer");
                return ESP_ERR_INVALID_SIZE;
            }
            return httpd_resp_send_chunk(request, data, size);
        }

        esp_err_t send_sensitive_response(httpd_req_t *request)
        {
            if (overflowed)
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

    esp_err_t settings_response(httpd_req_t *request, Transport transport);

    esp_err_t update_settings(httpd_req_t *request, Transport transport, const Form &form);

    esp_err_t reveal_key(httpd_req_t *request, Transport transport, const Form &form);

    esp_err_t drafts_response(httpd_req_t *request, Transport transport);

    esp_err_t save_drafts(httpd_req_t *request, Transport transport, const Form &form, Session &session);

    void sample_history_if_due(std::time_t &handled_minute);

    esp_err_t live_response(httpd_req_t *request);

    esp_err_t home_response(httpd_req_t *request);

    bool create_builtin_identity();

    struct Listeners
    {
        httpd_handle_t https = nullptr;
        httpd_handle_t http = nullptr;

        bool active() const { return https != nullptr || http != nullptr; }
    };

    bool stop(Listeners &listeners);

    void serial_command(const char *line, Listeners &listeners);

    bool external_switch_on();

    void supervise(void *);
}

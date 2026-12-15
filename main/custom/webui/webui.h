#pragma once

#include <cstddef>
#include <cstdint>
#include <ctime>

struct sockaddr_storage;
struct esp_netif_obj;
namespace ptp
{
    struct ActiveFollower;
}

namespace webui
{
    enum Service : uint8_t
    {
        ntp_service = 1,
        ptp_l2_service = 2,
        ptp_l3_service = 4
    };
    // Optional features selected at runtime; every feature is compiled into the firmware.
    // The bit positions are stored on flash: never reassign a bit, and reserve any that are retired.
    enum Feature : uint16_t
    {
        feature_mqtt = 1u << 0,
        feature_mqtt_client_reporting = 1u << 1,
        feature_mqtt_memory_reporting = 1u << 2,
        feature_mqtt_historical_reporting = 1u << 3,
        feature_mqtt_distinguish_authenticated = 1u << 4,
        feature_mqtt_tf_card = 1u << 5,
        feature_ote = 1u << 6,
        feature_lcd = 1u << 7,
        feature_button = 1u << 8,
    };
    inline constexpr uint16_t all_features = (1u << 9) - 1;

    struct ServiceTiming
    {
        const char *state = "Free-run / withdrawn";
        int32_t remaining_seconds = -1;
    };

    struct Status
    {
        char date_time[48]{};
        const char *pps_state = "Not synchronized";
        bool synchronized = false;
        bool gnss_initially_synchronized = false;
        bool pps_initially_disciplined = false;
        std::time_t utc_epoch = 0;
        int32_t satellites = -1;
        int32_t ntp_rate = -1;
        int32_t mqtt_queued = -1;
        int32_t mqtt_next_seconds = -1;
        const char *mqtt_state = "Not scheduled";
        ServiceTiming ntp;
        ServiceTiming ptp_l2;
        ServiceTiming ptp_l3;
    };

    struct DisplayFormat
    {
        bool hour_24;
        bool padded_hour;
        bool time_zone;
    };

    DisplayFormat effective_display_format();
    bool local_time(std::time_t utc, std::tm &out, char *zone, size_t zone_size, bool numeric_offset = false);
    bool service_enabled(Service service);
    uint32_t service_generation(Service service);
    bool ptp_policy_update_in_progress(Service service);
    // Publish successfully initialized workers after startup; unavailable services cannot be enabled live.
    void set_ready_services(uint8_t services);
    void set_mqtt_ready(bool ready);
    void set_ote_ready(bool ready);
    void set_ote_service_callback(void (*callback)());
    // PTP holdover needs the free-running PHC servo; when unsupported, live PTP holdover updates store 0 as startup does.
    void set_ptp_holdover_supported(bool supported);
    bool feature_enabled(Feature feature);
    uint8_t effective_rgb_led_module();
    bool collecting_status();
    void enable_entropy();
    bool load_boot_settings(bool nvs_ready);
    bool external_switch_requested();
    // Logs the default-password notice regardless of debugEnabled.
    void log_startup_notices();
    struct CertificateNotice
    {
        // False when the WebUI or its HTTPS listener is disabled; no certificate notice applies.
        bool applicable = false;
        bool self_signed = true;
        // 0 when the selected certificate is unavailable.
        std::time_t expiry_epoch = 0;
    };
    // Describes the selected HTTPS certificate so the caller can report its expiry.
    CertificateNotice certificate_notice();
    // Opens WebUI access once GNSS time and PPS discipline are established, first creating a pending
    // self-signed certificate from that time. Waits briefly for the WebUI task to finish doing so.
    void open_for_business();
    // format_date_time renders a UTC time exactly as the LCD shows it (display format and time zone).
    // external_switch_gpio is a conflict-free switch pin or -1; it is only monitored in switch mode.
    void start(bool configuration_ready, int external_switch_gpio, esp_netif_obj *(*ready_ethernet)(), Status (*status)(),
               std::time_t (*utc_now)(), size_t (*followers)(int64_t, ptp::ActiveFollower *, size_t),
               void (*format_date_time)(std::time_t, char *, size_t), uint32_t chip_revision,
               void (*controlled_restart)(const char *));
    void note_ntp_rate(uint32_t rate);
    void finish_ntp_sample_second();
    int32_t last_ntp_rate();
    void note_ntp_client(const sockaddr_storage &address, uint8_t stratum = 0);
    void note_ntp_client(int family, const void *address, uint8_t stratum = 0);
}

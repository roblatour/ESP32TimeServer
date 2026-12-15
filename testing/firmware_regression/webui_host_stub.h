#pragma once

// Host substitute for main/custom/webui/webui.h. The firmware always compiles the
// WebUI; with no saved settings its effective values equal the compiled
// settings, which run.js binds into this stub for each extracted section.

#include <cstddef>
#include <cstdint>
#include <ctime>

#ifdef _MSC_VER
// Firmware sections bind the effective WebUI values to locals named after the
// compiled settings they replace.
#pragma warning(disable : 4459)
#endif

#ifndef AF_INET
#define AF_INET 2
#endif
#ifndef AF_INET6
#define AF_INET6 10
#endif

struct sockaddr_storage;
struct esp_netif_obj;
namespace ptp { struct ActiveFollower; }

namespace webui
{
enum Service : uint8_t { ntp_service = 1, ptp_l2_service = 2, ptp_l3_service = 4 };
enum class NetworkField : uint8_t { host, mac, ipv4, gateway, subnet, primary_dns, secondary_dns };

struct NetworkSettings
{
    using Getter = const char *(*)();
    Getter getters[7]{};
    const char *get(NetworkField field) const
    {
        const Getter getter = getters[static_cast<size_t>(field)];
        return getter == nullptr ? "" : getter();
    }
    void set(NetworkField field, Getter getter) { getters[static_cast<size_t>(field)] = getter; }
};

struct TimingSettings
{
    uint32_t gnss_refresh_minutes = 0;
    uint32_t rgb_led_brightness_percent = 55;
    uint32_t button_restart_hold_seconds = 10;
    uint32_t button_uptime_display_seconds = 10;
};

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

inline NetworkSettings stub_network;
inline uint8_t (*stub_ip_mode)() = nullptr;
inline TimingSettings stub_timing;
inline bool stub_collecting = false;
inline bool stub_boot_ready = false;
inline unsigned stub_ntp_clients = 0;
inline unsigned stub_starts = 0;
inline uint32_t stub_service_generations[3]{};
inline bool stub_ptp_policy_updates[3]{};
inline bool ptp_policy_update_in_progress(Service service)
{
    return stub_ptp_policy_updates[service == ntp_service ? 0 : service == ptp_l2_service ? 1 : 2];
}
inline uint32_t service_generation(Service service)
{
    return stub_service_generations[service == ntp_service ? 0 : service == ptp_l2_service ? 1 : 2];
}
inline void set_ready_services(uint8_t) {}
inline int stub_ptp_holdover_supported = -1;
inline void set_ptp_holdover_supported(bool supported) { stub_ptp_holdover_supported = supported ? 1 : 0; }

inline const NetworkSettings &effective_network() { return stub_network; }
inline uint8_t effective_ip_mode() { return stub_ip_mode == nullptr ? 0 : stub_ip_mode(); }
inline const TimingSettings &effective_timing() { return stub_timing; }
inline bool collecting_status() { return stub_collecting; }
inline void enable_entropy() {}
inline bool load_boot_settings(bool) { return stub_boot_ready; }
inline void log_startup_notices() {}
struct CertificateNotice
{
    bool applicable = false;
    bool self_signed = true;
    std::time_t expiry_epoch = 0;
};
inline CertificateNotice certificate_notice() { return {}; }
inline void open_for_business() {}
inline void (*stub_ote_service_callback)() = nullptr;
inline void set_ote_service_callback(void (*callback)()) { stub_ote_service_callback = callback; }
inline void start(bool, int, esp_netif_obj *(*)(), Status (*)(), std::time_t (*)(),
                  size_t (*)(int64_t, ptp::ActiveFollower *, size_t), void (*)(std::time_t, char *, size_t), uint32_t,
                  void (*)(const char *))
{
    ++stub_starts;
}
inline void note_ntp_rate(uint32_t) {}
inline void finish_ntp_sample_second() {}
inline int32_t last_ntp_rate() { return -1; }
inline void note_ntp_client(const sockaddr_storage &, uint8_t = 0) { ++stub_ntp_clients; }
inline void note_ntp_client(int, const void *, uint8_t = 0) { ++stub_ntp_clients; }
}

#include <atomic>
inline std::atomic<int32_t> s_webui_satellite_count{-1};

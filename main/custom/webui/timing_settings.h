// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace webui
{
    struct TimingSettings
    {
        uint32_t ntp_holdover_us = 0;
        uint32_t ntp_dispersion_ppm = 200;
        uint32_t ptp_l2_holdover_us = 0;
        uint32_t ptp_l3_holdover_us = 0;
        uint32_t gnss_refresh_minutes = 5;
        uint32_t allow_gnss_fallback = 0;
        uint32_t reboot_on_gnss_sanity_failure = 0;
        uint32_t ptp_l2_domain = 0;
        uint32_t ptp_l2_sync_log = 0;
        uint32_t ptp_l2_announce_log = 0;
        uint32_t ptp_l2_priority1 = 128;
        uint32_t ptp_l2_priority2 = 128;
        uint32_t ptp_l2_follower_timeout = 60;
        uint32_t ptp_l2_foreign_timeout = 60;
        uint32_t ptp_l2_ranked = 0;
        uint32_t ptp_l3_domain = 0;
        uint32_t ptp_l3_sync_log = 0;
        uint32_t ptp_l3_announce_log = 0;
        uint32_t ptp_l3_priority1 = 128;
        uint32_t ptp_l3_priority2 = 128;
        uint32_t ptp_l3_follower_timeout = 60;
        uint32_t ptp_l3_foreign_timeout = 60;
        uint32_t ptp_l3_ranked = 0;
        uint32_t gnss_nmea_baud = 115200;
        uint32_t gnss_safeguard_seconds = 1;
        uint32_t ote_port = 3232;
        uint32_t ote_receive_seconds = 15;
        uint32_t ote_upload_seconds = 300;
        uint32_t mqtt_report_seconds = 900;
        uint32_t ptp_l2_auth_enabled = 1;
        uint32_t ptp_l2_auth_required = 0;
        uint32_t ptp_l2_spp = 1;
        uint32_t ntp_load_p4_13 = 7000;
        uint32_t ntp_load_p4_above_13 = 10000;
        uint32_t ntp_load_s31 = 8500;
        uint32_t mqtt_qos = 0;
        uint32_t mqtt_ntp_client_limit = 256;
        uint32_t rgb_led_brightness_percent = 55;
        uint32_t button_restart_hold_seconds = 10;
        uint32_t button_uptime_display_seconds = 10;

        bool operator==(const TimingSettings &) const = default;
    };

    struct TimingField
    {
        const char *id;
        const char *label;
        const char *group;
        const char *unit;
        uint32_t TimingSettings::*value;
        uint32_t min;
        uint32_t max;
        // On-flash TLV ID (72-135); 0 marks a build-only value that is never stored.
        uint8_t tlv;
    };

    inline constexpr uint32_t ntp_holdover_limit_us = 3596500000;    // one hour minus GNSS validity timeout (3500000 us)
    inline constexpr uint32_t ptp_l2_holdover_limit_us = 3596500000; // one hour minus GNSS validity timeout (3500000 us)
    inline constexpr uint32_t max_dispersion_ppm = 39000;            // Preserve int64 headroom in the 3600-second dispersion calculation.
    inline constexpr std::array timing_fields{
        TimingField{"ntpHoldoverDurationUs", "NTP Holdover Duration", "NTP", "us", &TimingSettings::ntp_holdover_us, 0, ntp_holdover_limit_us, 72},
        TimingField{"ntpHoldoverDispersionPpm", "NTP Holdover Dispersion Growth", "NTP", "ppm", &TimingSettings::ntp_dispersion_ppm, 1, max_dispersion_ppm, 0},
        TimingField{"ptpL2HoldoverDurationUs", "PTP L2 Holdover Duration", "PTP L2", "us", &TimingSettings::ptp_l2_holdover_us, 0, ptp_l2_holdover_limit_us, 73},
        TimingField{"ptpL3UdpHoldoverDurationUs", "PTP L3 UDP Multicast Holdover Duration", "PTP L3 UDP Multicast", "us", &TimingSettings::ptp_l3_holdover_us, 0, ntp_holdover_limit_us, 74},
        TimingField{"periodicGNSSRefreshEveryThisNumberOfMinutes", "GNSS Refresh Interval", "GNSS/PPS", "min", &TimingSettings::gnss_refresh_minutes, 1, 60, 75},
        TimingField{"allowFallbackProcessing", "GNSS Allow Fallback Processing", "GNSS/PPS", nullptr, &TimingSettings::allow_gnss_fallback, 0, 1, 76},
        TimingField{"rebootIfSanityCheckFails", "GNSS Restart If Sanity Check Fails", "GNSS/PPS", nullptr, &TimingSettings::reboot_on_gnss_sanity_failure, 0, 1, 77},
        TimingField{"PTP_L2_DOMAIN", "PTP L2 Domain", "PTP L2", "", &TimingSettings::ptp_l2_domain, 0, 127, 78},
        TimingField{"PTP_L2_LOG_SYNC_INTERVAL", "PTP L2 Sync Interval", "PTP L2", "log2 seconds", &TimingSettings::ptp_l2_sync_log, 0, 4, 79},
        TimingField{"PTP_L2_LOG_ANNOUNCE_INTERVAL", "PTP L2 Announce Interval", "PTP L2", "log2 seconds", &TimingSettings::ptp_l2_announce_log, 0, 4, 80},
        TimingField{"PTP_L2_PRIORITY1", "PTP L2 Priority 1", "PTP L2", "", &TimingSettings::ptp_l2_priority1, 0, 255, 81},
        TimingField{"PTP_L2_PRIORITY2", "PTP L2 Priority 2", "PTP L2", "", &TimingSettings::ptp_l2_priority2, 0, 255, 82},
        TimingField{"PTP_L2_FOLLOWER_TIMEOUT_SECONDS", "PTP L2 Follower Timeout", "PTP L2", "s", &TimingSettings::ptp_l2_follower_timeout, 1, 3600, 83},
        TimingField{"PTP_L2_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS", "PTP L2 Foreign Announce Timeout", "PTP L2", "s", &TimingSettings::ptp_l2_foreign_timeout, 1, 3600, 84},
        TimingField{"PTP_L2_MASTER_SELECTION_ENABLED", "PTP L2 Master Selection Enabled", "PTP L2", nullptr, &TimingSettings::ptp_l2_ranked, 0, 1, 85},
        TimingField{"PTP_L3_UDP_DOMAIN", "PTP L3 UDP Multicast Domain", "PTP L3 UDP Multicast", "", &TimingSettings::ptp_l3_domain, 0, 127, 86},
        TimingField{"PTP_L3_UDP_LOG_SYNC_INTERVAL", "PTP L3 UDP Multicast Sync Interval", "PTP L3 UDP Multicast", "log2 seconds", &TimingSettings::ptp_l3_sync_log, 0, 4, 87},
        TimingField{"PTP_L3_UDP_LOG_ANNOUNCE_INTERVAL", "PTP L3 UDP Multicast Announce Interval", "PTP L3 UDP Multicast", "log2 seconds", &TimingSettings::ptp_l3_announce_log, 0, 4, 88},
        TimingField{"PTP_L3_UDP_PRIORITY1", "PTP L3 UDP Multicast Priority 1", "PTP L3 UDP Multicast", "", &TimingSettings::ptp_l3_priority1, 0, 255, 89},
        TimingField{"PTP_L3_UDP_PRIORITY2", "PTP L3 UDP Multicast Priority 2", "PTP L3 UDP Multicast", "", &TimingSettings::ptp_l3_priority2, 0, 255, 90},
        TimingField{"PTP_L3_UDP_FOLLOWER_TIMEOUT_SECONDS", "PTP L3 UDP Multicast Follower Timeout", "PTP L3 UDP Multicast", "s", &TimingSettings::ptp_l3_follower_timeout, 1, 3600, 91},
        TimingField{"PTP_L3_UDP_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS", "PTP L3 UDP Multicast Foreign Announce Timeout", "PTP L3 UDP Multicast", "s", &TimingSettings::ptp_l3_foreign_timeout, 1, 3600, 92},
        TimingField{"PTP_L3_UDP_MASTER_SELECTION_ENABLED", "Master Selection Enabled", "PTP L3 UDP Multicast", nullptr, &TimingSettings::ptp_l3_ranked, 0, 1, 93},
        TimingField{"baudRateForUbloxNonCompliantGNSSReceiver", "GNSS Non-u-blox Receiver Baud Rate", "GNSS/PPS", "baud", &TimingSettings::gnss_nmea_baud, 4800, 921600, 94},
        TimingField{"safeguardThresholdInSeconds", "GNSS Time Safeguard Threshold", "GNSS/PPS", "s", &TimingSettings::gnss_safeguard_seconds, 0, INT32_MAX, 0},
        TimingField{"OTEPort", "OTE Port", "OTE Updates", "", &TimingSettings::ote_port, 1, UINT16_MAX, 95},
        TimingField{"OTEReceiveTimeoutSeconds", "OTE Receive Timeout", "OTE Updates", "s", &TimingSettings::ote_receive_seconds, 1, UINT16_MAX, 96},
        TimingField{"OTEMaxUploadTimeSeconds", "OTE Maximum Upload Time", "OTE Updates", "s", &TimingSettings::ote_upload_seconds, 1, UINT32_MAX, 97},
        TimingField{"MQTTReportingPeriod", "MQTT Reporting Interval", "MQTT", "s", &TimingSettings::mqtt_report_seconds, 30, 86400, 98},
        TimingField{"PTP_L2_AUTHENTICATION_ENABLED", "PTP L2 Authentication", "PTP L2", nullptr, &TimingSettings::ptp_l2_auth_enabled, 0, 1, 99},
        TimingField{"PTP_L2_AUTHENTICATION_REQUIRED", "PTP L2 Authentication Required", "PTP L2", nullptr, &TimingSettings::ptp_l2_auth_required, 0, 1, 100},
        TimingField{"PTP_L2_AUTHENTICATION_SPP", "PTP L2 Security Parameter Pointer", "PTP L2", "", &TimingSettings::ptp_l2_spp, 0, 255, 101},
        TimingField{"NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion1_3", "NTP ESP32-P4 Rev 1.3 Load Shedding", "NTP", "requests/s", &TimingSettings::ntp_load_p4_13, 100, UINT32_MAX, 102},
        TimingField{"NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion_above_1_3", "NTP ESP32-P4 Rev 1.3+ Load Shedding", "NTP", "requests/s", &TimingSettings::ntp_load_p4_above_13, 100, UINT32_MAX, 103},
        TimingField{"NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31", "NTP ESP32-S31 Load Shedding", "NTP", "requests/s", &TimingSettings::ntp_load_s31, 100, UINT32_MAX, 104},
        TimingField{"MQTT_QOS", "MQTT Quality of Service", "MQTT", "", &TimingSettings::mqtt_qos, 0, 2, 105},
        TimingField{"MQTT_NTP_CLIENT_REPORT_LIMIT", "MQTT NTP Client Report Limit", "MQTT", "clients", &TimingSettings::mqtt_ntp_client_limit, 1, UINT32_MAX, 106},
        TimingField{"RGB_LED_Brightness_Percent", "RGB LED Brightness", "LCD/LED/Button/TF Card Reader", "%", &TimingSettings::rgb_led_brightness_percent, 0, 100, 107},
        TimingField{"holdUpTimeRestartButtonForThisManySecondsToTriggerAReset", "Button Hold Time for Restart", "LCD/LED/Button/TF Card Reader", "s", &TimingSettings::button_restart_hold_seconds, 1, 20, 108},
        TimingField{"upTimeDisplayWillStayActiveForThisManySeconds", "Button Uptime Display Duration", "LCD/LED/Button/TF Card Reader", "s", &TimingSettings::button_uptime_display_seconds, 0, 30, 109},
    };

    inline bool set_timing_field(TimingSettings &settings, const TimingField &field, uint32_t value)
    {
        if (value < field.min || value > field.max)
            return false;
        settings.*field.value = value;
        return true;
    }

    inline bool load_shedding_field(const TimingField &field)
    {
        return field.value == &TimingSettings::ntp_load_p4_13 || field.value == &TimingSettings::ntp_load_p4_above_13 ||
               field.value == &TimingSettings::ntp_load_s31;
    }

    inline bool live_timing_field(const TimingField &field)
    {
        return field.value == &TimingSettings::ntp_holdover_us || field.value == &TimingSettings::ptp_l2_holdover_us ||
               field.value == &TimingSettings::ptp_l3_holdover_us || field.value == &TimingSettings::gnss_refresh_minutes ||
               field.value == &TimingSettings::rgb_led_brightness_percent ||
               field.value == &TimingSettings::button_restart_hold_seconds ||
               field.value == &TimingSettings::button_uptime_display_seconds ||
               (std::string_view(field.group) == "PTP L2") || (std::string_view(field.group) == "PTP L3 UDP Multicast") ||
               std::string_view(field.group) == "MQTT";
    }

    inline bool timing_differs_at_restart(TimingSettings next, const TimingSettings &boot)
    {
        next.ntp_dispersion_ppm = boot.ntp_dispersion_ppm;
        for (const auto &field : timing_fields)
            if (live_timing_field(field))
                next.*field.value = boot.*field.value;
        return next != boot;
    }

    const TimingSettings &effective_timing();
}

// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// WebUI runtime setting application and NTP/PTP settings validation.
#include "custom/app/runtime_config.h"
#include "custom/net/network_addresses.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/webui/webui.h"
#include "esp_log.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

webui::TimingSettings s_webui_timing{};

static_assert(ptpL2ForeignMasterCapacity >= 1 && ptpL2ForeignMasterCapacity <= 32 &&
                  ptpL3UdpForeignMasterCapacity >= 1 && ptpL3UdpForeignMasterCapacity <= 32,
              "PTP foreign-master capacities must be between 1 and 32");

static_assert(ptpL2RequestQueueDepth >= 1 && ptpL2RequestQueueDepth <= 32 &&
                  ptpL3UdpRequestQueueDepth >= 1 && ptpL3UdpRequestQueueDepth <= 32,
              "PTP request queue depths must be between 1 and 32");

static_assert(ptpL2FollowerCapacity >= 1 && ptpL2FollowerCapacity <= 256 &&
                  ptpL3UdpFollowerCapacity >= 1 && ptpL3UdpFollowerCapacity <= 256,
              "PTP follower capacities must be between 1 and 256");

// Copies the saved WebUI time-service settings over the firmware defaults once, before any service task starts.
void apply_webui_time_service_settings()
{
    const webui::TimingSettings &timing = s_webui_timing;
    baudRateForUbloxNonCompliantGNSSReceiver = timing.gnss_nmea_baud;
    periodicGNSSRefreshEveryThisNumberOfMinutes = timing.gnss_refresh_minutes;
    ntpServerEnabled = webui::service_enabled(webui::ntp_service);
    ptpL2ServerEnabled = webui::service_enabled(webui::ptp_l2_service);
    ptpL3ServerEnabled = webui::service_enabled(webui::ptp_l3_service);
    ntpHoldoverDurationUs = timing.ntp_holdover_us;
    ptpL2HoldoverDurationUs = timing.ptp_l2_holdover_us;
    ptpL3UdpHoldoverDurationUs = timing.ptp_l3_holdover_us;
    ptpL2Domain = static_cast<int>(timing.ptp_l2_domain);
    ptpL2LogSyncInterval = static_cast<int>(timing.ptp_l2_sync_log);
    ptpL2LogAnnounceInterval = static_cast<int>(timing.ptp_l2_announce_log);
    ptpL2Priority1 = static_cast<int>(timing.ptp_l2_priority1);
    ptpL2Priority2 = static_cast<int>(timing.ptp_l2_priority2);
    ptpL2FollowerTimeoutSeconds = static_cast<int>(timing.ptp_l2_follower_timeout);
    ptpL2ForeignAnnounceTimeoutSeconds = static_cast<int>(timing.ptp_l2_foreign_timeout);
    ptpL2MasterSelectionEnabled = timing.ptp_l2_ranked != 0;
    ptpL3UdpDomain = static_cast<int>(timing.ptp_l3_domain);
    ptpL3UdpLogSyncInterval = static_cast<int>(timing.ptp_l3_sync_log);
    ptpL3UdpLogAnnounceInterval = static_cast<int>(timing.ptp_l3_announce_log);
    ptpL3UdpPriority1 = static_cast<int>(timing.ptp_l3_priority1);
    ptpL3UdpPriority2 = static_cast<int>(timing.ptp_l3_priority2);
    ptpL3UdpFollowerTimeoutSeconds = static_cast<int>(timing.ptp_l3_follower_timeout);
    ptpL3UdpForeignAnnounceTimeoutSeconds = static_cast<int>(timing.ptp_l3_foreign_timeout);
    ptpL3UdpMasterSelectionEnabled = timing.ptp_l3_ranked != 0;
    ptpL2AuthenticationEnabled = timing.ptp_l2_auth_enabled != 0;
    ptpL2AuthenticationRequired = timing.ptp_l2_auth_required != 0;
    ptpL2AuthenticationSpp = static_cast<int>(timing.ptp_l2_spp);
    NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion1_3 = timing.ntp_load_p4_13;
    NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion_above_1_3 = timing.ntp_load_p4_above_13;
    NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31 = timing.ntp_load_s31;
}

// Copies the saved WebUI feature selection over the firmware defaults once, before any feature is set up.
void apply_webui_feature_settings()
{
    mqttEnabled = webui::feature_enabled(webui::feature_mqtt);
    mqttClientReportingEnabled = webui::feature_enabled(webui::feature_mqtt_client_reporting);
    mqttMemoryReportingEnabled = webui::feature_enabled(webui::feature_mqtt_memory_reporting);
    mqttHistoricalReportingEnabled = webui::feature_enabled(webui::feature_mqtt_historical_reporting);
    mqttDistinguishAuthenticatedReportingEnabled = webui::feature_enabled(webui::feature_mqtt_distinguish_authenticated);
    mqttUseTFCard = webui::feature_enabled(webui::feature_mqtt_tf_card);
    oteUpdatesEnabled = webui::feature_enabled(webui::feature_ote);
    lcdEnabled = webui::feature_enabled(webui::feature_lcd);
    rgbLedModule = webui::effective_rgb_led_module();
    uptimeRestartButtonEnabled = webui::feature_enabled(webui::feature_button);
    const auto display = webui::effective_display_format();
    display24HourFormat = display.hour_24;
    displayHoursWithPaddedZero = display.padded_hour;
    displayTimeZone = display.time_zone;
}

template <typename T>
static void enforce_setting_range(const char *name, T &value, T minimum, T maximum, T fallback)
{
    if (value >= minimum && value <= maximum)
        return;
    ESP_LOGE(TAG, "Invalid setting %s=%lld (allowed %lld..%lld); using %lld", name, static_cast<long long>(value),
             static_cast<long long>(minimum), static_cast<long long>(maximum), static_cast<long long>(fallback));
    value = fallback;
}

template <typename T>
static void enforce_setting_range(const char *name, std::atomic<T> &value, T minimum, T maximum, T fallback)
{
    T checked = value.load();
    enforce_setting_range(name, checked, minimum, maximum, fallback);
    value.store(checked);
}

// The time-service settings are runtime variables (firmware defaults, optionally replaced by the WebUI at startup).
// Invalid values are logged and replaced with safe values so the firmware always starts with a coherent configuration.
void check_NTP_and_PTP_settings()
{
    if (L2_ONLY && (ntpServerEnabled || ptpL3ServerEnabled || !ptpL2ServerEnabled))
    {
        ESP_LOGE(TAG, "L2-only networking (PreferIPvX = 7) supports PTP L2 only; NTP and PTP L3 UDP Multicast disabled, PTP L2 enabled");
        ntpServerEnabled = false;
        ptpL3ServerEnabled = false;
        ptpL2ServerEnabled = true;
    }
    if (!L2_ONLY && !ntpServerEnabled && ptpL2ServerEnabled && !ptpL3ServerEnabled && !oteUpdatesEnabled && !mqttEnabled)
        ESP_LOGW(TAG, "PTP L2-only operation with OTE and MQTT disabled does not need IP; consider PreferIPvX = 7");

    if (ntpAuthenticationRequired && !ntpAuthenticationEnabled)
    {
        ESP_LOGE(TAG, "NTP authenticated-only policy requires NTP authentication; enabling NTP authentication");
        ntpAuthenticationEnabled = true;
    }
    if (ptpL2AuthenticationRequired && !ptpL2AuthenticationEnabled)
    {
        ESP_LOGE(TAG, "PTP L2 authenticated-only policy requires PTP L2 authentication; enabling PTP L2 authentication");
        ptpL2AuthenticationEnabled = true;
    }
    enforce_setting_range("ptpL2AuthenticationSpp", ptpL2AuthenticationSpp, 0, 255, 1);
    enforce_setting_range<uint32_t>("ptpL2AuthenticationActiveKeyId", ptpL2AuthenticationActiveKeyId, 1, UINT32_MAX, 1);

    enforce_setting_range<int64_t>("ntpHoldoverDurationUs", ntpHoldoverDurationUs, 0, MAX_HOLDOVER_DURATION_US, 0);
    enforce_setting_range<int64_t>("ptpL2HoldoverDurationUs", ptpL2HoldoverDurationUs, 0, webui::ptp_l2_holdover_limit_us, 0);
    enforce_setting_range<int64_t>("ptpL3UdpHoldoverDurationUs", ptpL3UdpHoldoverDurationUs, 0, MAX_HOLDOVER_DURATION_US, 0);
    if (!PTP_FREE_RUNNING && (ptpL2HoldoverDurationUs != 0 || ptpL3UdpHoldoverDurationUs != 0))
    {
        ESP_LOGE(TAG, "PTP holdover requires the free-running PHC servo (PTP_FREE_RUNNING 1); PTP holdover disabled");
        ptpL2HoldoverDurationUs = 0;
        ptpL3UdpHoldoverDurationUs = 0;
    }

    enforce_setting_range("ptpL2Domain", ptpL2Domain, 0, 127, 0);
    enforce_setting_range("ptpL2LogSyncInterval", ptpL2LogSyncInterval, 0, 4, 0);
    enforce_setting_range("ptpL2LogAnnounceInterval", ptpL2LogAnnounceInterval, 0, 4, 1);
    enforce_setting_range("ptpL2Priority1", ptpL2Priority1, 0, 255, 128);
    enforce_setting_range("ptpL2Priority2", ptpL2Priority2, 0, 255, 128);
    enforce_setting_range("ptpL2FollowerTimeoutSeconds", ptpL2FollowerTimeoutSeconds, 1, 3600, 30);
    enforce_setting_range("ptpL2ForeignAnnounceTimeoutSeconds", ptpL2ForeignAnnounceTimeoutSeconds, 1, 3600, 10);
    enforce_setting_range("ptpL3UdpDomain", ptpL3UdpDomain, 0, 127, 0);
    enforce_setting_range("ptpL3UdpLogSyncInterval", ptpL3UdpLogSyncInterval, 0, 4, 0);
    enforce_setting_range("ptpL3UdpLogAnnounceInterval", ptpL3UdpLogAnnounceInterval, 0, 4, 1);
    enforce_setting_range("ptpL3UdpPriority1", ptpL3UdpPriority1, 0, 255, 128);
    enforce_setting_range("ptpL3UdpPriority2", ptpL3UdpPriority2, 0, 255, 128);
    enforce_setting_range("ptpL3UdpFollowerTimeoutSeconds", ptpL3UdpFollowerTimeoutSeconds, 1, 3600, 30);
    enforce_setting_range("ptpL3UdpForeignAnnounceTimeoutSeconds", ptpL3UdpForeignAnnounceTimeoutSeconds, 1, 3600, 10);

    // The follower table was constructed with the firmware default; entries use the selected timeout from here on.
    s_ptp_followers.set_default_timeout(ptpL2FollowerTimeoutSeconds * 1000000LL);
}

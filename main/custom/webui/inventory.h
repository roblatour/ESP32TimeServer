// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include "ESP32TimeServerSettings.h"
#include "custom/app_metadata.h"
#include "custom/health_check.h"
#include "custom/determine_stack_sizes.h"
#include "timing_settings.h"
#include "webui.h"
#include <initializer_list>

namespace webui
{
    // Firmware defaults captured during static initialization, before app_main applies saved WebUI settings
    // to the runtime setting variables.
    struct FirmwareTimeServiceDefaults
    {
        uint8_t services;
        bool ntp_authentication_enabled;
        bool ntp_authentication_required;
        bool ptp_l2_authentication_required;
        uint32_t ptp_l2_active_key_id;
        TimingSettings timing;
    };

    inline const FirmwareTimeServiceDefaults firmware_time_defaults = []
    {
        FirmwareTimeServiceDefaults result{};
        result.services = static_cast<uint8_t>((ntpServerEnabled ? ntp_service : 0) | (ptpL2ServerEnabled ? ptp_l2_service : 0) |
                                               (ptpL3ServerEnabled ? ptp_l3_service : 0));
        result.ntp_authentication_enabled = ntpAuthenticationEnabled;
        result.ntp_authentication_required = ntpAuthenticationRequired;
        result.ptp_l2_authentication_required = ptpL2AuthenticationEnabled && ptpL2AuthenticationRequired;
        result.ptp_l2_active_key_id = ptpL2AuthenticationActiveKeyId;
        TimingSettings &timing = result.timing;
        timing.ntp_holdover_us = static_cast<uint32_t>(ntpHoldoverDurationUs);
        timing.ntp_dispersion_ppm = ntpHoldoverDispersionPpm;
        timing.ptp_l2_holdover_us = static_cast<uint32_t>(ptpL2HoldoverDurationUs);
        timing.ptp_l3_holdover_us = static_cast<uint32_t>(ptpL3UdpHoldoverDurationUs);
        timing.gnss_refresh_minutes = periodicGNSSRefreshEveryThisNumberOfMinutes;
        timing.ptp_l2_domain = static_cast<uint32_t>(ptpL2Domain);
        timing.ptp_l2_sync_log = static_cast<uint32_t>(ptpL2LogSyncInterval);
        timing.ptp_l2_announce_log = static_cast<uint32_t>(ptpL2LogAnnounceInterval);
        timing.ptp_l2_priority1 = static_cast<uint32_t>(ptpL2Priority1);
        timing.ptp_l2_priority2 = static_cast<uint32_t>(ptpL2Priority2);
        timing.ptp_l2_follower_timeout = static_cast<uint32_t>(ptpL2FollowerTimeoutSeconds);
        timing.ptp_l2_foreign_timeout = static_cast<uint32_t>(ptpL2ForeignAnnounceTimeoutSeconds);
        timing.ptp_l2_ranked = ptpL2MasterSelectionEnabled ? 1 : 0;
        timing.ptp_l3_domain = static_cast<uint32_t>(ptpL3UdpDomain);
        timing.ptp_l3_sync_log = static_cast<uint32_t>(ptpL3UdpLogSyncInterval);
        timing.ptp_l3_announce_log = static_cast<uint32_t>(ptpL3UdpLogAnnounceInterval);
        timing.ptp_l3_priority1 = static_cast<uint32_t>(ptpL3UdpPriority1);
        timing.ptp_l3_priority2 = static_cast<uint32_t>(ptpL3UdpPriority2);
        timing.ptp_l3_follower_timeout = static_cast<uint32_t>(ptpL3UdpFollowerTimeoutSeconds);
        timing.ptp_l3_foreign_timeout = static_cast<uint32_t>(ptpL3UdpForeignAnnounceTimeoutSeconds);
        timing.ptp_l3_ranked = ptpL3UdpMasterSelectionEnabled ? 1 : 0;
        timing.ptp_l2_auth_enabled = ptpL2AuthenticationEnabled ? 1 : 0;
        timing.ptp_l2_auth_required = ptpL2AuthenticationRequired ? 1 : 0;
        timing.ptp_l2_spp = static_cast<uint32_t>(ptpL2AuthenticationSpp);
        timing.ntp_load_p4_13 = NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion1_3;
        timing.ntp_load_p4_above_13 = NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion_above_1_3;
        timing.ntp_load_s31 = NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31;
        return result;
    }();

    struct CompiledField
    {
        const char *id;
        const char *label;
        const char *group;
        const char *type;
        int64_t value;
        const char *text;
        const char *unit;
        const char *legal = nullptr;
        const char *dependency = nullptr;
        const char *reason = nullptr;
        const char *source = "firmware";
    };

#define WEBUI_BOOL(id, label) \
    CompiledField { #id, label, group, "bool", static_cast<bool>(id), nullptr, nullptr }
#define WEBUI_FLAG(id, label, dependency, reason) \
    CompiledField { #id, label, group, "bool", static_cast<bool>(id), nullptr, nullptr, nullptr, dependency, reason }
#define WEBUI_NUMBER(id, label, unit) \
    CompiledField { #id, label, group, "integer", static_cast<int64_t>(id), nullptr, unit }
#define WEBUI_BOUND(id, label, unit, legal, dependency, reason) \
    CompiledField { #id, label, group, "integer", static_cast<int64_t>(id), nullptr, unit, legal, dependency, reason }
#define WEBUI_TEXT(id, label) \
    CompiledField { #id, label, group, "text", 0, id, nullptr }
#define WEBUI_COLOR(id, label) CompiledField{#id, label, group, "text", 0, led_color_name(id), nullptr, "Off, red, green, blue, yellow, white, orange, pink, teal, or cyan.", "Applies when an RGB LED driver is compiled in."}
#define WEBUI_SECRET(id, label, configured) \
    CompiledField { #id, label, group, "secret", 0, (configured) ? "Configured" : "Not configured", nullptr }
#define WEBUI_VALUE(id, label, type, value, unit) \
    CompiledField { id, label, group, type, static_cast<int64_t>(value), nullptr, unit }
#define WEBUI_DERIVED(id, label, type, value, unit, dependency) CompiledField{#id, label, group, type, value, nullptr, unit, nullptr, dependency, "Computed by the firmware; not separately configurable.", "derived"}
#define WEBUI_STACK(id, label) WEBUI_BOUND(id, label, "bytes", "Positive byte count sized for the selected task and build.", "Applies when the named task is compiled in.", "Sets the task's stack allocation.")
#define WEBUI_FEATURE(id, variable, label, dependency) \
    CompiledField { id, label, group, "bool", static_cast<bool>(variable), nullptr, nullptr, nullptr, dependency, nullptr }
#define WEBUI_SLOT(id) \
    CompiledField { id, nullptr, group, "slot", 0, nullptr, nullptr }
#define WEBUI_GROUP(name, ...)                  \
    {                                           \
        static constexpr auto group = name;     \
        for (const auto &field : {__VA_ARGS__}) \
            if (!send(field))                   \
                return false;                   \
    }

    constexpr const char *led_color_name(RGB_LED_Colour color)
    {
        switch (color)
        {
        case RGB_LED_Colour::off:
            return "Off";
        case RGB_LED_Colour::red:
            return "Red";
        case RGB_LED_Colour::green:
            return "Green";
        case RGB_LED_Colour::blue:
            return "Blue";
        case RGB_LED_Colour::yellow:
            return "Yellow";
        case RGB_LED_Colour::white:
            return "White";
        case RGB_LED_Colour::orange:
            return "Orange";
        case RGB_LED_Colour::pink:
            return "Pink";
        case RGB_LED_Colour::teal:
            return "Teal";
        case RGB_LED_Colour::cyan:
            return "Cyan";
        }
        return "Unknown";
    }

    // Declaration order is WebUI order: rows appear within each section in the order listed here, so move an
    // entry to reposition it. WEBUI_SLOT marks where a row defined elsewhere (editable, timing, key and
    // address fields in webui.cpp and timing_settings.h) appears. Section order is set by groupOrder in app.js.
    template <typename Send>
    bool send_compiled_fields(const Send &send, const char *chip_revision, const char *hardware_mac, const char *settings_revision)
    {
        WEBUI_GROUP("NTP",
                    CompiledField{"NTP_SERVER_ENABLED", "NTP Enabled", group, "bool", (firmware_time_defaults.services & ntp_service) != 0, nullptr, nullptr,
                                  nullptr, "Requires an enabled IP address family.", nullptr},
                    CompiledField{"NTP_AUTHENTICATION_ENABLED", "NTP Authentication", group, "bool", firmware_time_defaults.ntp_authentication_enabled, nullptr, nullptr,
                                  nullptr, "Requires NTP.", nullptr},
                    CompiledField{"NTP_AUTHENTICATION_REQUIRED", "NTP Authentication Required", group, "bool", firmware_time_defaults.ntp_authentication_required, nullptr, nullptr,
                                  nullptr, "Requires NTP authentication and a usable key.", nullptr},
                    WEBUI_SLOT("ntp_symmetric_keys"),
                    WEBUI_SLOT("ntpHoldoverDurationUs"),
                    WEBUI_SLOT("ntpHoldoverDispersionPpm"),
                    WEBUI_BOUND(NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion1_3, "NTP ESP32-P4 Rev 1.3 Load Shedding", "requests/s", "Positive unsigned 32-bit value.", "Applies to NTP on ESP32-P4 chips with revision 1.3.", "Chip-specific timing limit."),
                    WEBUI_BOUND(NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion_above_1_3, "NTP ESP32-P4 Rev 1.3+ Load Shedding", "requests/s", "Positive unsigned 32-bit value.", "Applies to NTP on ESP32-P4 chips with revisions beyond 1.3.", "Chip-specific timing limit."),
                    WEBUI_BOUND(NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31, "NTP ESP32-S31 Load Shedding", "requests/s", "Positive unsigned 32-bit value.", "Applies to NTP on ESP32-S31.", "Chip-specific timing limit."))

        WEBUI_GROUP("PTP L2",
                    CompiledField{"PTP_L2_SERVER_ENABLED", "PTP L2 Enabled", group, "bool", (firmware_time_defaults.services & ptp_l2_service) != 0, nullptr, nullptr,
                                  nullptr, "Requires Ethernet hardware timestamp support.", nullptr},
                    CompiledField{"PTP_L2_AUTHENTICATION_ENABLED", "PTP L2 Authentication", group, "bool", ptpL2AuthenticationEnabled, nullptr, nullptr,
                                  nullptr, "Used by PTP L2.", nullptr},
                    CompiledField{"PTP_L2_AUTHENTICATION_REQUIRED", "PTP L2 Authentication Required", group, "bool", ptpL2AuthenticationRequired, nullptr, nullptr,
                                  nullptr, "Requires PTP L2 authentication and a usable key.", nullptr},
                    WEBUI_SLOT("ptp_l2_symmetric_keys"),
                    WEBUI_SLOT("PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID"),
                    WEBUI_SLOT("ptpL2HoldoverDurationUs"),
                    WEBUI_VALUE("PTP_L2_DOMAIN", "PTP L2 Domain", "integer", firmware_time_defaults.timing.ptp_l2_domain, nullptr),
                    WEBUI_VALUE("PTP_L2_LOG_SYNC_INTERVAL", "PTP L2 Sync Interval", "integer", firmware_time_defaults.timing.ptp_l2_sync_log, "log2 seconds"),
                    WEBUI_VALUE("PTP_L2_LOG_ANNOUNCE_INTERVAL", "PTP L2 Announce Interval", "integer", firmware_time_defaults.timing.ptp_l2_announce_log, "log2 seconds"),
                    WEBUI_VALUE("PTP_L2_PRIORITY1", "PTP L2 Priority 1", "integer", firmware_time_defaults.timing.ptp_l2_priority1, nullptr),
                    WEBUI_VALUE("PTP_L2_PRIORITY2", "PTP L2 Priority 2", "integer", firmware_time_defaults.timing.ptp_l2_priority2, nullptr),
                    WEBUI_VALUE("PTP_L2_FOLLOWER_TIMEOUT_SECONDS", "PTP L2 Follower Timeout", "integer", firmware_time_defaults.timing.ptp_l2_follower_timeout, "s"),
                    WEBUI_VALUE("PTP_L2_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS", "PTP L2 Foreign Announce Timeout", "integer", firmware_time_defaults.timing.ptp_l2_foreign_timeout, "s"),
                    WEBUI_VALUE("PTP_L2_MASTER_SELECTION_ENABLED", "PTP L2 Master Selection Enabled", "bool", firmware_time_defaults.timing.ptp_l2_ranked != 0, nullptr),
                    CompiledField{"PTP_L2_AUTHENTICATION_SPP", "PTP L2 Security Parameter Pointer", group, "integer", ptpL2AuthenticationSpp, nullptr, nullptr,
                                  "0 to 255.", "Used by PTP L2 authentication.", nullptr},
                    CompiledField{"PTP_L2_REQUEST_QUEUE_DEPTH", "PTP L2 Request Queue Depth", group, "integer", static_cast<int64_t>(ptpL2RequestQueueDepth), nullptr, "requests", "1 to 32.", "Requires PTP L2.", "Sets the request queue allocation."},
                    CompiledField{"PTP_L2_FOLLOWER_CAPACITY", "PTP L2 Follower Capacity", group, "integer", static_cast<int64_t>(ptpL2FollowerCapacity), nullptr, "followers", "1 to 256.", "Requires PTP L2.", "Sets the follower table layout."},
                    CompiledField{"PTP_L2_FOREIGN_MASTER_CAPACITY", "PTP L2 Foreign Master Capacity", group, "integer", static_cast<int64_t>(ptpL2ForeignMasterCapacity), nullptr, "records", "1 to 32.", "Used by ranked PTP L2 selection.", "Sets the foreign master table layout."})

        WEBUI_GROUP("PTP L3 UDP Multicast",
                    CompiledField{"PTP_L3_SERVER_ENABLED", "PTP L3 UDP Multicast Enabled", group, "bool", (firmware_time_defaults.services & ptp_l3_service) != 0, nullptr, nullptr,
                                  nullptr, "Requires an enabled IP address family and Ethernet hardware timestamp support.", nullptr},
                    WEBUI_SLOT("ptpL3UdpHoldoverDurationUs"),
                    WEBUI_VALUE("PTP_L3_UDP_DOMAIN", "PTP L3 UDP Multicast Domain", "integer", firmware_time_defaults.timing.ptp_l3_domain, nullptr),
                    WEBUI_VALUE("PTP_L3_UDP_LOG_SYNC_INTERVAL", "PTP L3 UDP Multicast Sync Interval", "integer", firmware_time_defaults.timing.ptp_l3_sync_log, "log2 seconds"),
                    WEBUI_VALUE("PTP_L3_UDP_LOG_ANNOUNCE_INTERVAL", "PTP L3 UDP Multicast Announce Interval", "integer", firmware_time_defaults.timing.ptp_l3_announce_log, "log2 seconds"),
                    WEBUI_VALUE("PTP_L3_UDP_PRIORITY1", "PTP L3 UDP Multicast Priority 1", "integer", firmware_time_defaults.timing.ptp_l3_priority1, nullptr),
                    WEBUI_VALUE("PTP_L3_UDP_PRIORITY2", "PTP L3 UDP Multicast Priority 2", "integer", firmware_time_defaults.timing.ptp_l3_priority2, nullptr),
                    WEBUI_VALUE("PTP_L3_UDP_FOLLOWER_TIMEOUT_SECONDS", "PTP L3 UDP Multicast Follower Timeout", "integer", firmware_time_defaults.timing.ptp_l3_follower_timeout, "s"),
                    WEBUI_VALUE("PTP_L3_UDP_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS", "PTP L3 UDP Multicast Foreign Announce Timeout", "integer", firmware_time_defaults.timing.ptp_l3_foreign_timeout, "s"),
                    WEBUI_VALUE("PTP_L3_UDP_MASTER_SELECTION_ENABLED", "PTP L3 UDP Multicast Master Selection Enabled", "bool", firmware_time_defaults.timing.ptp_l3_ranked != 0, nullptr),
                    CompiledField{"PTP_L3_UDP_REQUEST_QUEUE_DEPTH", "PTP L3 UDP Multicast Request Queue Depth", group, "integer", static_cast<int64_t>(ptpL3UdpRequestQueueDepth), nullptr, "requests", "1 to 32.", "Requires PTP L3 UDP.", "Sets the request queue allocation."},
                    CompiledField{"PTP_L3_UDP_FOLLOWER_CAPACITY", "PTP L3 UDP Multicast Follower Capacity", group, "integer", static_cast<int64_t>(ptpL3UdpFollowerCapacity), nullptr, "followers", "1 to 256 per enabled IP family.", "Requires PTP L3 UDP.", "Sets the follower table layout."},
                    CompiledField{"PTP_L3_UDP_FOREIGN_MASTER_CAPACITY", "PTP L3 UDP Multicast Foreign Master Capacity", group, "integer", static_cast<int64_t>(ptpL3UdpForeignMasterCapacity), nullptr, "records", "1 to 32 per enabled IP family.", "Used by ranked PTP L3 UDP Multicast selection.", "Sets the foreign master table layout."})

        WEBUI_GROUP("GNSS/PPS",
                    WEBUI_SLOT("periodicGNSSRefreshEveryThisNumberOfMinutes"),
                    WEBUI_SLOT("allowFallbackProcessing"),
                    WEBUI_SLOT("rebootIfSanityCheckFails"),
                    WEBUI_NUMBER(baudRateForUbloxNonCompliantGNSSReceiver, "GNSS Non-u-blox Receiver Baud Rate", "baud"),
                    WEBUI_NUMBER(safeguardThresholdInSeconds, "GNSS Time Safeguard Threshold", "s"),
                    WEBUI_FEATURE("UBLOX_COMPLIANT_GNSS_RECEIVER_ENABLED", ubloxCompliantGnssReceiverEnabled, "GNSS u-blox Compliant Receiver",
                                  "Fixed at build time by ubloxCompliantGnssReceiverEnabled; changing receiver mode requires rebuilding the firmware."),
                    WEBUI_FLAG(rebootIfGNSSBaudChangeCommandSucceedsButImmediateReconnectFails, "GNSS Restart If Reconnect After Baud Change Fails", nullptr, "Retained firmware declaration; the native GNSS driver does not consult this setting."),
                    WEBUI_NUMBER(TXPin, "GNSS UART TX GPIO", "GPIO"),
                    WEBUI_NUMBER(RXPin, "GNSS UART RX GPIO", "GPIO"),
                    WEBUI_NUMBER(PPSPin, "PPS GPIO", "GPIO"),
                    WEBUI_NUMBER(PTPPPSLoopbackPin, "PTP PPS Loopback GPIO", "GPIO"))

        WEBUI_GROUP("Network/Ethernet",
                    WEBUI_SLOT("assignedAddresses"),
                    WEBUI_TEXT(HostName, "Network Host Name"),
                    WEBUI_TEXT(MACAddress, "Network Custom ESP32 MAC Address"),
                    WEBUI_NUMBER(PreferIPvX, "Network Preferred IP Mode", nullptr),
                    WEBUI_TEXT(StaticIPAddress, "Network Static IPv4 Address"),
                    WEBUI_TEXT(Gateway, "Network IPv4 Gateway"),
                    WEBUI_TEXT(SubnetMask, "Network IPv4 Subnet Masky"),
                    WEBUI_TEXT(PrimaryDNS, "Network Primary DNS"),
                    WEBUI_TEXT(SecondaryDNS, "Network Secondary DNS"),
                    WEBUI_NUMBER(EthernetMDCGPIO, "Ethernet MDC GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetMDIOGPIO, "Ethernet MDIO GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetPHYResetGPIO, "Ethernet PHY Reset GPIO", "GPIO"),
                    WEBUI_BOUND(EthernetPHYAddress, "Ethernet PHY Address GPIO", nullptr, "0 to 31, or -1 for automatic detection.", "Must match the board's Ethernet PHY.", nullptr))
#if CONFIG_IDF_TARGET_ESP32P4
        WEBUI_GROUP("Network/Ethernet",
                    WEBUI_NUMBER(EthernetRMIIClockGPIO, "RMII Clock GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetRMIITXEnableGPIO, "Ethernet RMII TX Enable GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetRMIITX0GPIO, "Ethernet RMII T0 GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetRMIIT1GPIO, "RMII TX1 GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetRMIICRSDVGPIO, "Ethernet RMII CRS/DV GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetRMIIRX0GPIO, "Ethernet RMII RX0 GPIO", "GPIO"),
                    WEBUI_NUMBER(EthernetRMIIRX1GPIO, "Ethernet RMII RX1 GPIO", "GPIO"))
#elif CONFIG_IDF_TARGET_ESP32S31
        WEBUI_GROUP("Network/Ethernet",
                    WEBUI_NUMBER(EthernetRGMIIRXClockGPIO, "RGMII RX Clock", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIITXClockGPIO, "RGMII TX Clock", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIIPHYRefClockGPIO, "RGMII PHY Reference Clock", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIITXControlGPIO, "RGMII TX Control", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIITX0GPIO, "RGMII TX0", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIITX1GPIO, "RGMII TX1", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIITX2GPIO, "RGMII TX2", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIITX3GPIO, "RGMII TX3", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIIRXControlGPIO, "RGMII RX Control", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIIRX0GPIO, "RGMII RX0", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIIRX1GPIO, "RGMII RX1", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIIRX2GPIO, "RGMII RX2", "GPIO"),
                    WEBUI_NUMBER(EthernetRGMIIRX3GPIO, "RGMII RX3", "GPIO"))
#endif

        WEBUI_GROUP("Local Time Zone",
                    CompiledField{"timeZoneSpec", "Local Time Zone POSIX Time Zone", group, "text", 0, timeZoneSpec, nullptr,
                                  "POSIX TZ string, including seasonal transition rules where needed.", "Used by the LCD and Live Action clock format."})

        WEBUI_GROUP("LCD/LED/Button/TF Card Reader",
                    WEBUI_FEATURE("LIQUID_CRYSTAL_DISPLAY_ENABLED", lcdEnabled, "LCD Enabled", "Requires an attached LCD; its GPIOs must not conflict with other enabled hardware."),
                    WEBUI_SLOT("lcdCentreDisplay"),
                    WEBUI_TEXT(lcdTopLineTitle, "LCD Top Line Title"),
                    WEBUI_SLOT("lcdShowDateBeforeTime"),
                    WEBUI_SLOT("display24HourFormat"),
                    WEBUI_SLOT("displayHoursWithPaddedZero"),
                    WEBUI_SLOT("displayTimeZone"),
                    WEBUI_BOUND(lcdRows, "LCD Rows", "rows", "Must match the attached display and its driver's supported geometry.", "Requires LCD support; paired with LCD Columns.", "Sets LCD buffer dimensions."),
                    WEBUI_BOUND(lcdColumns, "LCD Columns", "columns", "Must match the attached display and its driver's supported geometry.", "Requires LCD support; paired with LCD Rows.", "Sets LCD buffer dimensions."),
                    WEBUI_BOUND(lcdI2CAddressPrimary, "LCD Primary LCD I2C Address", nullptr, "7-bit address supported by the attached display.", "Requires LCD support.", "Fixed by the selected display wiring."),
                    WEBUI_BOUND(lcdI2CAddressSecondary, "LCD Secondary LCD I2C Address", nullptr, "7-bit address supported by the attached display.", "Requires LCD support; probed after the primary address.", "Fixed by the selected display wiring."),
                    WEBUI_NUMBER(LCDI2CSDAPin, "LCD I2C SDA GPIO", "GPIO"),
                    WEBUI_NUMBER(LCDI2CSCLPin, "LCD I2C SCL GPIO", "GPIO"),
                    WEBUI_SLOT("rgbLedModule"),
                    WEBUI_SLOT("RGB_LED_Brightness_Percent"),
                    WEBUI_COLOR(LED_alert, "RGB LED Alert Colour"),
                    WEBUI_COLOR(LED_critical, "RGB LED Critical Colour"),
                    WEBUI_COLOR(LED_button_push, "RGB LED Button Press Colour"),
                    WEBUI_COLOR(LED_normal, "RGB LED Normal Colour"),
                    WEBUI_COLOR(LED_startup, "RGB LED Startup Colour"),
                    WEBUI_COLOR(LED_sync, "RGB LED Synchronizing Colour"),
                    WEBUI_COLOR(LED_warning, "RGB LED Warning Colour"),
                    WEBUI_NUMBER(WS2812DataPin, "WS2812 Data GPIO", "GPIO"),
                    WEBUI_NUMBER(LEDBluePin, "KY-016 Blue LED GPIO", "GPIO"),
                    WEBUI_NUMBER(LEDGreenPin, "KY-016 Green LED GPIO", "GPIO"),
                    WEBUI_NUMBER(LEDRedPin, "KY-016 Red LED GPIO", "GPIO"),
                    WEBUI_FEATURE("UPTIME_RESTART_BUTTON_ENABLED", uptimeRestartButtonEnabled, "Button Uptime/Restart Enabled", "Requires a button wired to the configured GPIO."),
                    WEBUI_SLOT("holdUpTimeRestartButtonForThisManySecondsToTriggerAReset"),
                    WEBUI_SLOT("upTimeDisplayWillStayActiveForThisManySeconds"),
                    WEBUI_NUMBER(upTimeRestartPin, "Button Uptime/Restart GPIO", "GPIO"),
                    WEBUI_DERIVED(TIME_SERVER_BOARD_HAS_TF_CARD, "TF Card Reader Board Has Built in TF Card Reader", "bool", TIME_SERVER_BOARD_HAS_TF_CARD, nullptr, "Selected by the board target and S31 external TF option."))
#if CONFIG_IDF_TARGET_ESP32P4
        WEBUI_GROUP("LCD/LED/Button/TF Card Reader",
                    WEBUI_NUMBER(TFCardCommandPin, "TF Command GPIO", "GPIO"),
                    WEBUI_NUMBER(TFCardClockPin, "TF Clock GPIO", "GPIO"),
                    WEBUI_NUMBER(TFCardData0Pin, "TF Data 0 GPIO", "GPIO"),
                    WEBUI_NUMBER(TFCardData1Pin, "TF Data 1 GPIO", "GPIO"),
                    WEBUI_NUMBER(TFCardData2Pin, "TF Data 2 GPIO", "GPIO"),
                    WEBUI_NUMBER(TFCardData3Pin, "TF Data 3 GPIO", "GPIO"))
#elif CONFIG_IDF_TARGET_ESP32S31
        WEBUI_GROUP("LCD/LED/Button/TF Card Reader",
                    WEBUI_NUMBER(TFCardClockPin, "TF Clock", "GPIO"),
                    WEBUI_FLAG(S31_EXTERNAL_TF_CARD_ENABLED, "External TF Card Enabled", "Requires an S31 with a correctly wired external TF reader.", nullptr),
                    WEBUI_NUMBER(TFCardChipSelectPin, "TF Chip Select", "GPIO"),
                    WEBUI_NUMBER(TFCardMOSIPin, "TF MOSI", "GPIO"),
                    WEBUI_NUMBER(TFCardMISOPin, "TF MISO", "GPIO"),
                    WEBUI_BOUND(TFCardSPIFrequencyKHz, "TF SPI Frequency", "kHz", "400 to 20000.", "Requires S31 external TF card storage for MQTT.", nullptr))
#endif

        WEBUI_GROUP("Web User Interface",
                    WEBUI_SLOT("webuiMode"),
                    WEBUI_SLOT("webUIAutomaticTimeoutMinutes"),
                    WEBUI_SLOT("webuiDarkMode"),
                    WEBUI_SLOT("webuiShowReferenceNumbers"),
                    WEBUI_SLOT("WebUILiveActionRefreshRate"),
                    WEBUI_SLOT("webuiSatelliteDistanceUnit"),
                    WEBUI_SLOT("WebUILiveActionHistoryCount"),
                    WEBUI_SLOT("WebUILiveActionNTPCount"),
                    WEBUI_SLOT("httpEnabled"),
                    WEBUI_SLOT("httpsEnabled"),
                    WEBUI_SLOT("loginRequired"),
                    WEBUI_NUMBER(webuiExternalSwitchPin, "Web UI External Switch GPIO", "GPIO"))

        WEBUI_GROUP("MQTT",
                    WEBUI_FEATURE("MQTT_ENABLED", mqttEnabled, "MQTT Enabled", "Requires an IP address family; not available with Layer 2 only networking."),
                    CompiledField{"MQTTTopic", "MQTT Topic", group, "text", 0, MQTTTopic, nullptr, "Printable ASCII without MQTT wildcard characters, or blank.", "Requires MQTT."},
                    WEBUI_BOUND(MQTT_QOS, "MQTT Quality of Service", nullptr, "0 (at most once), 1 (at least once), or 2 (exactly once).", "Requires MQTT. QoS 0 skips the report queue.", "Controls queue sizing and delivery behavior."),
                    WEBUI_FEATURE("MQTT_CLIENT_REPORTING_ENABLED", mqttClientReportingEnabled, "MQTT Client Reporting Enabled", "Requires MQTT. Adds client tracking and report fields."),
                    WEBUI_FEATURE("MQTT_MEMORY_REPORTING_ENABLED", mqttMemoryReportingEnabled, "MQTT Memory Reporting Enabled", "Requires MQTT. Adds memory statistics to reports."),
                    WEBUI_FEATURE("MQTT_HISTORICAL_REPORTING_ENABLED", mqttHistoricalReportingEnabled, "MQTT Historical Reporting Enabled", "Requires MQTT. Adds historical statistics to reports."),
                    WEBUI_FEATURE("MQTT_DISTINGUISH_AUTHENTICATED_REPORTING_ENABLED", mqttDistinguishAuthenticatedReportingEnabled, "MQTT Distinguish Authenticated Requests", "Requires MQTT. Applies when NTP authentication is enabled."),
                    WEBUI_NUMBER(MQTTReportingPeriod, "MQTT Reporting Interval", "s"),
                    WEBUI_BOUND(MQTT_NTP_CLIENT_REPORT_LIMIT, "MQTT NTP Client Report Limit", "clients", "1 to 4096.", "Requires MQTT NTP client reporting.", "Sets the report buffer layout."),
                    WEBUI_DERIVED(MQTT_PTP_CLIENT_REPORT_LIMIT, "MQTT Derived PTP Client Report Limit", "integer", MQTT_PTP_CLIENT_REPORT_LIMIT, "clients", "Sum of the compiled PTP follower capacities across available transports; at most 1024."),
                    WEBUI_SECRET(MQTTUsername, "MQTT Broker Username", MQTTUsername[0] != '\0'),
                    WEBUI_SECRET(MQTTPassword, "MQTT Broker Password", MQTTPassword[0] != '\0'),
                    CompiledField{"MQTTServerIPAddress", "MQTT Broker Address", group, "text", 0, MQTTServerIPAddress, nullptr, "DNS name, IPv4 address, bracketed IPv6 address, or blank.", "Requires MQTT."},
                    WEBUI_BOUND(MQTTPort, "MQTT Broker Port", nullptr, "1 to 65535.", "Requires MQTT.", nullptr),
                    WEBUI_FLAG(MQTTBrokerRetain, "MQTT Retain Latest Report", "Requires MQTT.", nullptr),
                    WEBUI_FEATURE("MQTT_USE_TF_CARD", mqttUseTFCard, "MQTT Use TF Card", "Requires MQTT QoS 1 or 2 and a supported TF interface."),
                    WEBUI_BOUND(MQTT_RAM_QUEUE_BYTES, "MQTT RAM Queue Size", "bytes", "A multiple of 4 large enough for a maximum-sized queued report.", "Requires MQTT QoS 1 or 2.", "Sets the maximum RAM queue allocation."))

        WEBUI_GROUP("OTE Updates",
                    WEBUI_FEATURE("OTE_UPDATES_ENABLED", oteUpdatesEnabled, "OTE Updates Enabled", "Requires an IP address family; not available with Layer 2 only networking."),
                    WEBUI_SECRET(OTEPassword, "OTE Password", OTEPassword[0] != '\0'),
                    WEBUI_NUMBER(OTEPort, "OTE Port", nullptr),
                    WEBUI_NUMBER(OTEReceiveTimeoutSeconds, "OTE Receive Timeout", "s"),
                    WEBUI_NUMBER(OTEMaxUploadTimeSeconds, "OTE Maximum Upload Time", "s"))

        WEBUI_GROUP("Development",
                    WEBUI_BOOL(debugEnabled, "Development Debug Enabled"),
                    WEBUI_BOUND(serialMonitorSpeed, "Development Serial Monitor Speed", "baud", "Positive rate supported by the serial console.", "Monitor and firmware settings must agree.", nullptr),
                    WEBUI_FLAG(STARTUP_HEALTH_TEST_ENABLED, "Development Startup Health Test Enabled", "Runs boot-time tests when NTP is compiled in.", "Controls whether the health-test task and its instrumentation are compiled in."),
                    WEBUI_FLAG(calculateStackSizesEnabled, "Development Calculate Stack Sizes Enabled", "Use only for development.", "Changes the task enumeration and compiles stack measurement code."),
                    WEBUI_BOUND(Default_Safety_Margin_Percent, "Development Default Stack Safety Margin", "%", "Nonnegative percentage.", "Used by stack-size diagnostics.", nullptr),
                    WEBUI_STACK(Ethernet_Transport_Recovery_Task_Stack_Size, "Development Ethernet Transport Recovery Task Stack Size"),
                    WEBUI_STACK(GNSS_Recovery_Task_Stack_Size, "Development GNSS Recovery Task Stack Size"),
                    WEBUI_STACK(GNSS_Time_Sync_Task_Stack_Size, "Development GNSS Time Sync Task Stack Size"),
                    WEBUI_STACK(Hardware_NTP_Server_Task_Stack_Size, "Development Hardware NTP Server Task Stack Size"),
                    WEBUI_STACK(LED_LCD_Button_Task_Stack_Size, "Development LED/LCD/Button Service Task Stack Size"),
                    WEBUI_STACK(Ethernet_Setup_Task_Stack_Size, "Development Ethernet Setup Task Stack Size"),
                    WEBUI_STACK(MQTT_Service_Task_Stack_Size, "Development MQTT Service Task Stack Size"),
                    WEBUI_STACK(NTP_Cache_Purge_Task_Stack_Size, "Development NTP Cache Purge Task Stack Size"),
                    WEBUI_STACK(NTP_Server_Task_Stack_Size, "Development NTP Server Task Stack Size"),
                    WEBUI_STACK(PPS_Discipline_Task_Stack_Size, "Development PPS Discipline Task Stack Size"))
#if STARTUP_HEALTH_TEST_ENABLED
        WEBUI_GROUP("Development",
                    WEBUI_STACK(Startup_Health_Test_Task_Stack_Size, "Development Startup Health Test Task Stack Size"))
#endif
        WEBUI_GROUP("Development",
                    WEBUI_STACK(PTP_L2_Service_Task_Stack_Size, "PTP L2 Service Task Stack Size"),
                    WEBUI_STACK(PTP_L3_UDP_Service_Task_Stack_Size, "PTP L3 UDP Multicast Service Task Stack Size"))
        WEBUI_GROUP("Hardware/Firmware",
                    CompiledField{"ESP32_CHIP_TYPE", "Hardware ESP32 Chip Type", group, "text", 0, ESP32_CHIP_TYPE, nullptr,
                                  nullptr, nullptr, nullptr, "hardware"},
                    CompiledField{"ESP32_CHIP_REVISION", "Hardware ESP32 Chip Revision", group, "text", 0, chip_revision, nullptr,
                                  nullptr, nullptr, nullptr, "hardware"},
                    CompiledField{"ESP32_HARDWARE_MAC_ADDRESS", "Hardware ESP32 MAC Address", group, "text", 0, hardware_mac, nullptr,
                                  nullptr, "The ESP32's actual MAC Address is shown above. 'Network/Ethernet' > 'Network Custom ESP32 MAC Address' may be used to override it.",
                                  nullptr, "hardware"},
                    CompiledField{"firmwareVersion", "Firmware Version", group, "text", 0, get_app_metadata()->version, nullptr,
                                  nullptr, nullptr, "Read from the running firmware image.", "image"})
        // CompiledField{"settingsRevision", "Firmware Settings Revision", group, "text", 0, settings_revision, nullptr,
        //              nullptr, nullptr, "Changes at startup and after settings are saved."})
        return true;
    }

#undef WEBUI_GROUP
#undef WEBUI_SLOT
#undef WEBUI_STACK
#undef WEBUI_DERIVED
#undef WEBUI_VALUE
#undef WEBUI_BOOL
#undef WEBUI_FLAG
#undef WEBUI_NUMBER
#undef WEBUI_BOUND
#undef WEBUI_TEXT
#undef WEBUI_COLOR
#undef WEBUI_SECRET
}

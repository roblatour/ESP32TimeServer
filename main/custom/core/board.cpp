// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Board pin map and chip/feature configuration validation.
#include "custom/core/board.h"
#include "sdkconfig.h"
#include "custom/net/network_addresses.h"
#include "custom/ptp/ptp_servo.h"
#include "ESP32TimeServerSettings.h"
#include "custom/webui/webui.h"
#include "esp_chip_info.h"
#if TIME_SERVER_BOARD_HAS_TF_CARD
#include "esp_vfs_fat.h"
#endif
#include "esp_log.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

struct board_pin_t
{
    const char *name;
    int gpio;
    bool output;
    bool optional;
};

static constexpr board_pin_t s_board_pins[] = {
    {"Ethernet MDC GPIO", EthernetMDCGPIO, true, false},
    {"Ethernet MDIO GPIO", EthernetMDIOGPIO, true, false},
    {"Ethernet PHY reset", EthernetPHYResetGPIO, true, false},
#if CONFIG_IDF_TARGET_ESP32P4
    {"RMII reference clock", EthernetRMIIClockGPIO, false, false},
    {"RMII TX enable", EthernetRMIITXEnableGPIO, true, false},
    {"Ethernet RMII T0 GPIO", EthernetRMIITX0GPIO, true, false},
    {"RMII TX1 GPIO", EthernetRMIIT1GPIO, true, false},
    {"Ethernet RMII CRS/DV GPIO", EthernetRMIICRSDVGPIO, false, false},
    {"Ethernet RMII RX0 GPIO", EthernetRMIIRX0GPIO, false, false},
    {"Ethernet RMII RX1 GPIO", EthernetRMIIRX1GPIO, false, false},
    {"TF command", TFCardCommandPin, true, false},
    {"TF clock", TFCardClockPin, true, false},
    {"TF data0", TFCardData0Pin, true, false},
    {"TF data1", TFCardData1Pin, true, false},
    {"TF data2", TFCardData2Pin, true, false},
    {"TF data3", TFCardData3Pin, true, false},
#elif CONFIG_IDF_TARGET_ESP32S31
    {"RGMII RX clock", EthernetRGMIIRXClockGPIO, false, false},
    {"RGMII TX clock", EthernetRGMIITXClockGPIO, true, false},
    {"RGMII PHY reference clock", EthernetRGMIIPHYRefClockGPIO, true, true},
    {"RGMII TX control", EthernetRGMIITXControlGPIO, true, false},
    {"RGMII TX0", EthernetRGMIITX0GPIO, true, false},
    {"RGMII TX1", EthernetRGMIITX1GPIO, true, false},
    {"RGMII TX2", EthernetRGMIITX2GPIO, true, false},
    {"RGMII TX3", EthernetRGMIITX3GPIO, true, false},
    {"RGMII RX control", EthernetRGMIIRXControlGPIO, false, false},
    {"RGMII RX0", EthernetRGMIIRX0GPIO, false, false},
    {"RGMII RX1", EthernetRGMIIRX1GPIO, false, false},
    {"RGMII RX2", EthernetRGMIIRX2GPIO, false, false},
    {"RGMII RX3", EthernetRGMIIRX3GPIO, false, false},
#if TIME_SERVER_BOARD_HAS_TF_CARD
    {"TF CS", TFCardChipSelectPin, true, false},
    {"TF MOSI", TFCardMOSIPin, true, false},
    {"TF clock", TFCardClockPin, true, false},
    {"TF MISO", TFCardMISOPin, false, false},
#endif
#endif
    {"GNSS TX", TXPin, true, false},
    {"GNSS RX", RXPin, false, false},
    {"GNSS PPS", PPSPin, false, false},
#if PTP_FREE_RUNNING
    {"PTP PPS loopback", PTPPPSLoopbackPin, true, true},
#endif
};

template <size_t N>
static constexpr bool distinct_board_gpios(const board_pin_t (&pins)[N])
{
    for (size_t i = 0; i < N; ++i)
    {
        if (pins[i].gpio < -1)
            return false;
        for (size_t j = i + 1; pins[i].gpio >= 0 && j < N; ++j)
            if (pins[i].gpio == pins[j].gpio)
                return false;
    }
    return true;
}

static_assert(distinct_board_gpios(s_board_pins), "Enabled board GPIO assignments must be distinct and >= -1");

static esp_err_t validate_board_pins(const board_pin_t *pins, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        const board_pin_t &pin = pins[i];
        if (pin.gpio == -1 && pin.optional)
            continue;
        if (!GPIO_IS_VALID_GPIO(pin.gpio) || (pin.output && !GPIO_IS_VALID_OUTPUT_GPIO(pin.gpio)))
        {
            ESP_LOGE(TAG, "Invalid GPIO %d for %s", pin.gpio, pin.name);
            return ESP_ERR_INVALID_ARG;
        }
        for (size_t j = 0; j < i; ++j)
            if (pins[j].gpio == pin.gpio)
            {
                ESP_LOGE(TAG, "GPIO %d is shared by %s and %s", pin.gpio, pins[j].name, pin.name);
                return ESP_ERR_INVALID_ARG;
            }
    }
    return ESP_OK;
}

static esp_err_t validate_chip_configuration(const esp_chip_info_t &chip_info)
{
#if CONFIG_IDF_TARGET_ESP32P4
    constexpr esp_chip_model_t expected_chip = CHIP_ESP32P4;
#ifdef CONFIG_ESP32P4_REV_MIN_FULL
    constexpr int revision_min = CONFIG_ESP32P4_REV_MIN_FULL;
#else
    constexpr int revision_min = 0;
#endif
#ifdef CONFIG_ESP32P4_REV_MAX_FULL
    constexpr int revision_max = CONFIG_ESP32P4_REV_MAX_FULL;
#else
    constexpr int revision_max = INT_MAX;
#endif
    constexpr int phy_address_min = 0;
#elif CONFIG_IDF_TARGET_ESP32S31
    constexpr esp_chip_model_t expected_chip = CHIP_ESP32S31;
#ifdef CONFIG_ESP32S31_REV_MIN_FULL
    constexpr int revision_min = CONFIG_ESP32S31_REV_MIN_FULL;
#else
    constexpr int revision_min = 0;
#endif
#ifdef CONFIG_ESP32S31_REV_MAX_FULL
    constexpr int revision_max = CONFIG_ESP32S31_REV_MAX_FULL;
#else
    constexpr int revision_max = INT_MAX;
#endif
    constexpr int phy_address_min = -1;
#endif
    if (chip_info.model != expected_chip)
    {
        ESP_LOGE(TAG, "Chip model %d does not match the ESP32-%s build target", static_cast<int>(chip_info.model), ESP32_CHIP_TYPE);
        return ESP_ERR_NOT_SUPPORTED;
    }
    const int revision = static_cast<int>(chip_info.revision);
    if (revision < revision_min || revision > revision_max)
    {
        ESP_LOGE(TAG, "ESP32-%s revision %u.%u is outside the build's supported range",
                 ESP32_CHIP_TYPE, static_cast<unsigned>(chip_info.revision / 100),
                 static_cast<unsigned>(chip_info.revision % 100));
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (EthernetPHYAddress < phy_address_min || EthernetPHYAddress > 31)
    {
        ESP_LOGE(TAG, "Invalid Ethernet PHY address %d", EthernetPHYAddress);
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGI(TAG, "ESP32-%s revision %u.%u", ESP32_CHIP_TYPE,
             static_cast<unsigned>(chip_info.revision / 100),
             static_cast<unsigned>(chip_info.revision % 100));
    return ESP_OK;
}

uint32_t validate_board_configuration()
{
    esp_chip_info_t chip_info{};
    esp_chip_info(&chip_info);
    ESP_ERROR_CHECK(validate_chip_configuration(chip_info));
    ESP_ERROR_CHECK(validate_board_pins(s_board_pins, sizeof(s_board_pins) / sizeof(s_board_pins[0])));
    return chip_info.revision;
}

// Accepts an optional peripheral only if its GPIOs are valid and not already used by the board or an accepted peripheral.
static bool accept_peripheral_pins(const char *peripheral, const board_pin_t *pins, size_t count,
                                   board_pin_t *accepted, size_t &accepted_count, size_t accepted_capacity,
                                   bool report = true)
{
    for (size_t i = 0; i < count; ++i)
    {
        const board_pin_t &pin = pins[i];
        if (!GPIO_IS_VALID_GPIO(pin.gpio) || (pin.output && !GPIO_IS_VALID_OUTPUT_GPIO(pin.gpio)))
        {
            if (report)
                ESP_LOGW(TAG, "%s disabled: invalid GPIO %d for %s", peripheral, pin.gpio, pin.name);
            return false;
        }
        for (const board_pin_t &board_pin : s_board_pins)
            if (board_pin.gpio == pin.gpio)
            {
                if (report)
                    ESP_LOGW(TAG, "%s disabled: GPIO %d (%s) is already used by %s", peripheral, pin.gpio, pin.name, board_pin.name);
                return false;
            }
        for (size_t j = 0; j < accepted_count; ++j)
            if (accepted[j].gpio == pin.gpio)
            {
                if (report)
                    ESP_LOGW(TAG, "%s disabled: GPIO %d (%s) is already used by %s", peripheral, pin.gpio, pin.name, accepted[j].name);
                return false;
            }
        for (size_t j = 0; j < i; ++j)
            if (pins[j].gpio == pin.gpio)
            {
                if (report)
                    ESP_LOGW(TAG, "%s disabled: GPIO %d is shared by %s and %s", peripheral, pin.gpio, pins[j].name, pin.name);
                return false;
            }
    }
    if (accepted_count + count > accepted_capacity)
        return false;
    for (size_t i = 0; i < count; ++i)
        accepted[accepted_count++] = pins[i];
    return true;
}

// The optional features are runtime variables (firmware defaults, optionally replaced by the WebUI at startup).
// Unsupported combinations and conflicting peripheral GPIOs are logged and the affected feature is disabled.
int check_feature_settings(bool webui_ready_to_start)
{
    if (L2_ONLY && (oteUpdatesEnabled || mqttEnabled))
    {
        ESP_LOGE(TAG, "L2-only networking (PreferIPvX = 7) has no IP; OTE Updates and MQTT disabled");
        oteUpdatesEnabled = false;
        mqttEnabled = false;
    }
    if (rgbLedModule > 3)
    {
        ESP_LOGE(TAG, "Invalid RGB LED module; RGB LED disabled");
        rgbLedModule = 0;
    }

    board_pin_t accepted[8];
    size_t accepted_count = 0;
    const size_t capacity = sizeof(accepted) / sizeof(accepted[0]);
    if (lcdEnabled)
    {
        const board_pin_t pins[] = {{"LCD SDA", LCDI2CSDAPin, true, false}, {"LCD SCL", LCDI2CSCLPin, true, false}};
        lcdEnabled = accept_peripheral_pins("LCD", pins, 2, accepted, accepted_count, capacity);
    }
    if (uptimeRestartButtonEnabled)
    {
        const board_pin_t pins[] = {{"Uptime button", upTimeRestartPin, false, false}};
        uptimeRestartButtonEnabled = accept_peripheral_pins("Uptime / Reset button", pins, 1, accepted, accepted_count, capacity);
    }
    if (rgbLedModule == 2 || rgbLedModule == 3)
    {
        const board_pin_t pins[] = {{"LED red", LEDRedPin, true, false},
                                    {"LED green", LEDGreenPin, true, false},
                                    {"LED blue", LEDBluePin, true, false}};
        if (!accept_peripheral_pins("KY-016 RGB LED", pins, 3, accepted, accepted_count, capacity))
            rgbLedModule = 0;
    }
    if (rgbLedModule == 1)
    {
        const board_pin_t pins[] = {{"WS2812", WS2812DataPin, true, false}};
        if (!accept_peripheral_pins("WS2812 RGB LED", pins, 1, accepted, accepted_count, capacity))
            rgbLedModule = 0;
    }
    // The pin is checked whenever the WebUI runs so it can confirm the switch is on before switch mode is chosen.
    // It is only monitored in switch mode; other modes stay quiet about conflicts.
    if (webui_ready_to_start)
    {
        const board_pin_t pins[] = {{"WebUI external switch", webuiExternalSwitchPin, false, false}};
        if (accept_peripheral_pins("WebUI external switch", pins, 1, accepted, accepted_count, capacity,
                                   webui::external_switch_requested()))
            return webuiExternalSwitchPin;
    }
    return -1;
}

// Exercises the real chip/revision checks and board pin map (core/board.cpp), the NTP load-shedding threshold selection
// (ntp/ntp_socket_server.cpp), PTP PPS output availability (ptp/ptp_clock.cpp), the fine local timebase
// (timing/clock_model.h) and the Ethernet driver startup with the YT8531 PHY initialization (net/ethernet.cpp).
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include "esp_err.h"
#include "driver/gpio.h"

// ESP_ERROR_CHECK aborts on the device; here a failure becomes an exception the test can observe.
struct check_failure
{
};
static void check_idf_result(esp_err_t result)
{
    if (result != ESP_OK)
        throw check_failure{};
}
#undef ESP_ERROR_CHECK
#define ESP_ERROR_CHECK(result) check_idf_result(result)

// GPIO 63 stands for a pin that exists but cannot drive an output.
#undef GPIO_IS_VALID_OUTPUT_GPIO
#define GPIO_IS_VALID_OUTPUT_GPIO(pin) (GPIO_IS_VALID_GPIO(pin) && (pin) != 63)

// Each firmware file has its own file-static TAG.
#define TAG board_tag
#include "custom/core/board.cpp"
#undef TAG
#define TAG ntp_socket_server_tag
#include "custom/ntp/ntp_socket_server.cpp"
#undef TAG
#define TAG ptp_clock_tag
#include "custom/ptp/ptp_clock.cpp"
#undef TAG
#define TAG ethernet_tag
#include "custom/net/ethernet.cpp"
#undef TAG

extern "C" uint64_t esp_timer_impl_get_counter_reg(void) { return 16; }

bool L2_ONLY = true;
esp_event_base_t const ETH_EVENT = "eth";

// Declared by headers the generated defaults do not include.
void esp_chip_info(esp_chip_info_t *info) { *info = esp_chip_info_t{}; }
esp_eth_netif_glue_handle_t esp_eth_new_netif_glue(esp_eth_handle_t) { return nullptr; }

static const esp_eth_handle_t s_driver_handle = reinterpret_cast<esp_eth_handle_t>(uintptr_t{0x3000});
static eth_esp32_emac_config_t s_emac_config{};
static int s_installs = 0, s_attachments = 0, s_registrations = 0, s_starts = 0;
static unsigned int s_active_mac_reports = 0;
static int s_ioctl_count = 0, s_fail_ioctl = -1;
static uint32_t s_selected_register = 0, s_rx_register = 0, s_tx_register = 0;

esp_eth_mac_t *esp_eth_mac_new_esp32(const eth_esp32_emac_config_t *emac_config, const eth_mac_config_t *)
{
    static esp_eth_mac_t mac{};
    s_emac_config = *emac_config;
    return &mac;
}
esp_eth_phy_t *esp_eth_phy_new_generic(const eth_phy_config_t *)
{
    static esp_eth_phy_t phy{};
    return &phy;
}
esp_err_t esp_eth_driver_install(const esp_eth_config_t *, esp_eth_handle_t *handle)
{
    ++s_installs;
    *handle = s_driver_handle;
    return ESP_OK;
}
// L2-only networking attaches the Ethernet input path instead of a netif.
esp_err_t esp_eth_update_input_path_info(
    esp_eth_handle_t, esp_err_t (*)(esp_eth_handle_t, uint8_t *, uint32_t, void *, void *), void *)
{
    ++s_attachments;
    return ESP_OK;
}
esp_err_t esp_event_handler_register(esp_event_base_t base, int32_t, esp_event_handler_t, void *)
{
    assert(base == ETH_EVENT);
    ++s_registrations;
    return ESP_OK;
}
esp_err_t esp_eth_start(esp_eth_handle_t handle)
{
    assert(handle == s_driver_handle);
    ++s_starts;
    return ESP_OK;
}
// Records the YT8531 extended-register accesses (0x1E selects the register, 0x1F carries its data).
esp_err_t esp_eth_ioctl(esp_eth_handle_t handle, esp_eth_io_cmd_t command, void *argument)
{
    assert(handle == s_driver_handle);
    if (command == ETH_CMD_G_MAC_ADDR)
    {
        assert(s_starts == 1);
        ++s_active_mac_reports;
        std::memset(argument, 0x02, 6);
        return ESP_OK;
    }
    const int call = s_ioctl_count++;
    if (call == s_fail_ioctl)
        return ESP_FAIL;
    if (command == ETH_CMD_S_AUTONEGO)
    {
        assert(*static_cast<bool *>(argument));
        return ESP_OK;
    }
    auto &access = *static_cast<esp_eth_phy_reg_rw_data_t *>(argument);
    if (command == ETH_CMD_WRITE_PHY_REG && access.reg_addr == 0x1E)
    {
        s_selected_register = *access.reg_value_p;
        return ESP_OK;
    }
    assert(access.reg_addr == 0x1F && (s_selected_register == 0xA001 || s_selected_register == 0xA003));
    uint32_t &value = s_selected_register == 0xA001 ? s_rx_register : s_tx_register;
    if (command == ETH_CMD_READ_PHY_REG)
        *access.reg_value_p = value;
    else
    {
        assert(command == ETH_CMD_WRITE_PHY_REG);
        value = *access.reg_value_p;
    }
    return ESP_OK;
}

static esp_chip_info_t chip(esp_chip_model_t model, uint16_t revision)
{
    esp_chip_info_t info{};
    info.model = model;
    info.revision = revision;
    return info;
}

static void test_chip_pins_and_timebase()
{
    uint32_t threshold = 0;
    assert(ntp_threshold_for_chip(chip(CHIP_ESP32P4, 103), threshold) &&
           threshold == NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion1_3);
    assert(ntp_threshold_for_chip(chip(CHIP_ESP32P4, 104), threshold) &&
           threshold == NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion_above_1_3);
    assert(ntp_threshold_for_chip(chip(CHIP_ESP32S31, 0), threshold) &&
           threshold == NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31);
    assert(ntp_threshold_for_chip(chip(CHIP_ESP32S31, 300), threshold) &&
           threshold == NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31);
    assert(!ntp_threshold_for_chip(chip(static_cast<esp_chip_model_t>(999), 300), threshold));

#if CONFIG_IDF_TARGET_ESP32P4
    assert(validate_chip_configuration(chip(CHIP_ESP32P4, 300)) == ESP_OK);
    assert(validate_chip_configuration(chip(CHIP_ESP32P4, 299)) == ESP_ERR_NOT_SUPPORTED);
    assert(validate_chip_configuration(chip(CHIP_ESP32P4, 400)) == ESP_ERR_NOT_SUPPORTED);
    assert(validate_chip_configuration(chip(CHIP_ESP32S31, 0)) == ESP_ERR_NOT_SUPPORTED);
    assert(!ptp_pps_output_available(chip(CHIP_ESP32P4, 299)));
    assert(ptp_pps_output_available(chip(CHIP_ESP32P4, 300)));
#else
    assert(validate_chip_configuration(chip(CHIP_ESP32S31, 0)) == ESP_OK);
    assert(validate_chip_configuration(chip(CHIP_ESP32S31, 99)) == ESP_OK);
    assert(validate_chip_configuration(chip(CHIP_ESP32S31, 100)) == ESP_ERR_NOT_SUPPORTED);
    assert(validate_chip_configuration(chip(CHIP_ESP32P4, 300)) == ESP_ERR_NOT_SUPPORTED);
    assert(ptp_pps_output_available(chip(CHIP_ESP32S31, 0)));
    assert(ptp_pps_output_available(chip(CHIP_ESP32S31, 99)));
#endif

    constexpr board_pin_t unique[] = {{"in", 1, false, false}, {"out", 2, true, false}, {"unused", -1, false, true}};
    constexpr board_pin_t duplicate[] = {{"one", 4, false, false}, {"two", 4, true, false}};
    constexpr board_pin_t negative[] = {{"invalid", -2, false, true}};
    static_assert(distinct_board_gpios(unique));
    static_assert(!distinct_board_gpios(duplicate));
    static_assert(!distinct_board_gpios(negative));
    assert(validate_board_pins(s_board_pins, sizeof(s_board_pins) / sizeof(s_board_pins[0])) == ESP_OK);
    assert(validate_board_pins(unique, 3) == ESP_OK);
    assert(validate_board_pins(duplicate, 2) == ESP_ERR_INVALID_ARG);
    assert(validate_board_pins(negative, 1) == ESP_ERR_INVALID_ARG);
    const board_pin_t required[] = {{"required", -1, false, false}};
    const board_pin_t unavailable_output[] = {{"output", 63, true, false}};
    const board_pin_t out_of_range[] = {{"out of range", GPIO_NUM_MAX, false, false}};
    assert(validate_board_pins(required, 1) == ESP_ERR_INVALID_ARG);
    assert(validate_board_pins(unavailable_output, 1) == ESP_ERR_INVALID_ARG);
    assert(validate_board_pins(out_of_range, 1) == ESP_ERR_INVALID_ARG);
    assert(LOCAL_TICKS_PER_US == 16 && LOCAL_TIMEBASE_PRECISION_EXPONENT == -24);
    assert(local_ticks() == 16 && local_ticks_to_ns(1) == 62 && local_ticks_to_ns(2) == 125);
    for (uint64_t ticks = 1; ticks < 100; ++ticks)
        assert(local_ticks_to_ns(ticks) > local_ticks_to_ns(ticks - 1));
    std::puts("PASS: model/revision thresholds, board GPIOs and 16 MHz timebase");
}

static void check_emac_configuration()
{
    const eth_esp32_emac_config_t &emac_config = s_emac_config;
    assert(emac_config.smi_gpio.mdc_num == EthernetMDCGPIO);
    assert(emac_config.smi_gpio.mdio_num == EthernetMDIOGPIO);
#if CONFIG_IDF_TARGET_ESP32P4
    assert(emac_config.interface == EMAC_DATA_INTERFACE_RMII && EthernetPHYAddress == 1);
    assert(emac_config.clock_config.rmii.clock_mode == EMAC_CLK_EXT_IN);
    assert(emac_config.clock_config.rmii.clock_gpio == 50);
    const eth_mac_rmii_gpio_config_t &data = emac_config.emac_dataif_gpio.rmii;
    assert(data.tx_en_num == 49 && data.txd0_num == 34 && data.txd1_num == 35);
    assert(data.crs_dv_num == 28 && data.rxd0_num == 29 && data.rxd1_num == 30);
#else
    assert(emac_config.interface == EMAC_DATA_INTERFACE_RGMII && EthernetPHYAddress == -1);
    assert(emac_config.clock_config.rgmii.clock_rx_gpio == 14);
    assert(emac_config.clock_config.rgmii.clock_tx_gpio == 13);
    assert(emac_config.clock_config.rgmii.clock_phy_ref_gpio == -1);
    const eth_mac_rgmii_gpio_config_t &data = emac_config.emac_dataif_gpio.rgmii;
    assert(data.tx_ctl_num == 12 && data.txd0_num == 8 && data.txd1_num == 9 &&
           data.txd2_num == 10 && data.txd3_num == 11);
    assert(data.rx_ctl_num == 15 && data.rxd0_num == 19 && data.rxd1_num == 18 &&
           data.rxd2_num == 17 && data.rxd3_num == 16);
#endif
}

static void reset_driver_counts()
{
    s_installs = s_attachments = s_registrations = s_starts = s_ioctl_count = 0;
    s_active_mac_reports = 0;
    s_eth_handle = nullptr;
    s_emac_config = eth_esp32_emac_config_t{};
    s_rx_register = 0xA052;
    s_tx_register = 0xB123;
}

static void test_driver_startup()
{
#if CONFIG_IDF_TARGET_ESP32S31
    for (int fail = 0; fail < 7; ++fail)
    {
        reset_driver_counts();
        s_fail_ioctl = fail;
        try
        {
            start_ethernet_driver();
            assert(false && "failed PHY initialization must stop startup");
        }
        catch (const check_failure &)
        {
            assert(s_installs == 1 && s_ioctl_count == fail + 1);
            assert(s_attachments == 0 && s_registrations == 0 && s_starts == 0);
        }
    }
    s_fail_ioctl = -1;
#endif
    reset_driver_counts();
    start_ethernet_driver();
    check_emac_configuration();
    assert(s_installs == 1 && s_attachments == 1 && s_registrations == 1 && s_starts == 1);
    assert(s_active_mac_reports == 1);
#if CONFIG_IDF_TARGET_ESP32S31
    assert(s_ioctl_count == 7 && s_rx_register == 0xA152 && s_tx_register == 0xB1DD);
#if TIME_SERVER_BOARD_HAS_TF_CARD
    assert(TFCardChipSelectPin == 0 && TFCardMOSIPin == 1 &&
           TFCardClockPin == 2 && TFCardMISOPin == 3);
#endif
#else
    assert(s_ioctl_count == 0);
#endif
    std::puts("PASS: target-specific Ethernet fields, checked PHY initialization and startup ordering");
}

int main()
{
    test_chip_pins_and_timebase();
    test_driver_startup();
}

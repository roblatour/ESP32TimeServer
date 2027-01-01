// Exercises the real LCD address line in main/custom/ui/lcd.cpp for each network mode, with the real address
// bookkeeping (net/network_addresses.cpp), active MAC readback (net/ethernet.cpp) and health check (app/health.cpp).
#include <cassert>
#include <cstring>
#include <string>
#include "custom/ui/lcd.cpp"
#include "custom/app/health.h"
#include "custom/health_check.h"
#include "custom/net/network_addresses.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "esp_eth_netif_glue.h"

// The network mode is a runtime WebUI setting; the settings PreferIPvX is only its compiled default (0 here).
static_assert(PreferIPvX == 0 && lcdColumns == TEST_LCD_COLUMNS);

namespace webui
{
uint8_t effective_ip_mode() { return TEST_NETWORK_MODE; }
}
// The generated defaults cannot name types from headers outside main/custom.
esp_eth_netif_glue_handle_t esp_eth_new_netif_glue(esp_eth_handle_t) { return nullptr; }
esp_err_t hd44780_init(const hd44780_t *) { return ESP_OK; }
esp_err_t hd44780_control(const hd44780_t *, bool, bool, bool) { return ESP_OK; }
esp_err_t hd44780_clear(const hd44780_t *) { return ESP_OK; }
esp_err_t hd44780_switch_backlight(hd44780_t *, bool) { return ESP_OK; }
esp_err_t i2cdev_init() { return ESP_OK; }
esp_err_t pcf8574_init_desc(i2c_dev_t *, uint8_t, i2c_port_t, gpio_num_t, gpio_num_t) { return ESP_OK; }
esp_err_t pcf8574_free_desc(i2c_dev_t *) { return ESP_OK; }
esp_err_t pcf8574_port_read(i2c_dev_t *, uint8_t *) { return ESP_OK; }
esp_err_t pcf8574_port_write(i2c_dev_t *, uint8_t) { return ESP_OK; }

static int s_driver;
static const SemaphoreHandle_t s_address_mutex = reinterpret_cast<SemaphoreHandle_t>(uintptr_t{0x1000});
BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t)
{
    assert(semaphore == s_address_mutex);
    return pdTRUE;
}

static std::string s_lcd_line;
static uint8_t s_lcd_row = 0xFF;
esp_err_t hd44780_gotoxy(const hd44780_t *, uint8_t, uint8_t line)
{
    s_lcd_row = line;
    return ESP_OK;
}
esp_err_t hd44780_puts(const hd44780_t *, const char *text)
{
    assert(s_lcd_row == 3 && std::strlen(text) == lcdColumns);
    s_lcd_line = text;
    s_lcd_line.erase(s_lcd_line.find_last_not_of(' ') + 1);
    return ESP_OK;
}

static esp_err_t s_mac_result = ESP_OK;
static unsigned s_mac_reads = 0, s_errors = 0;
void esp_log_write(esp_log_level_t level, const char *, const char *, ...)
{
    if (level == ESP_LOG_ERROR)
        ++s_errors;
}
esp_err_t esp_eth_ioctl(esp_eth_handle_t handle, esp_eth_io_cmd_t command, void *mac)
{
    assert(handle == &s_driver && command == ETH_CMD_G_MAC_ADDR);
    const uint8_t actual_mac[]{0x02, 0xAB, 0xCD, 0xEF, 0x12, 0x34};
    std::memcpy(mac, actual_mac, sizeof(actual_mac));
    ++s_mac_reads;
    return s_mac_result;
}
#if STARTUP_HEALTH_TEST_ENABLED
static unsigned s_health_starts = 0, s_ntp_tests = 0, s_ptp_tests = 0;
void start_startup_health_check() { ++s_health_starts; }
void report_startup_health_ntp_readiness(bool ready)
{
    assert(ready);
    ++s_ptp_tests;
}
void startup_health_test_task(void *) {}
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *,
                                   BaseType_t)
{
    assert(task == startup_health_test_task);
    ++s_ntp_tests;
    return pdPASS;
}
#endif

static void set_addresses()
{
    s_network_address_mutex = s_address_mutex;
    esp_ip4_addr_t ipv4{}, netmask{};
    esp_ip6_addr_t ipv6{};
    assert(inet_pton(AF_INET, "192.0.2.1", &ipv4.addr) == 1);
    assert(inet_pton(AF_INET, "255.255.255.0", &netmask.addr) == 1);
    assert(inet_pton(AF_INET6, "2001:db8::1", ipv6.addr) == 1);
    set_network_ipv4_address(ipv4, netmask);
    assert(set_network_ipv6_address(ipv6));
}

int main()
{
    lcdEnabled = true;
    s_lcd_ready = true;
    ntpServerEnabled = NTP_SERVER_ENABLED;
    ptpL2ServerEnabled = PTP_L2_SERVER_ENABLED;
    ptpL3ServerEnabled = false;
    s_ptp_l2_worker_ready = s_ptp_l3_udp_worker_ready = s_ptp_clock_ready = true;
    set_addresses();

    // Compiled defaults for PreferIPvX 0, then the live mode as applied at boot by get_webui_ready_to_start().
    assert(!L2_ONLY && IPV4_ENABLED && IPV6_ENABLED);
    L2_ONLY = TEST_NETWORK_MODE == 7;
    IPV4_ENABLED = TEST_NETWORK_MODE != 2 && TEST_NETWORK_MODE != 7;
    IPV6_ENABLED = TEST_NETWORK_MODE != 1 && TEST_NETWORK_MODE != 7;
    assert(!has_usable_network_address(0));
    assert(has_usable_network_address(ETH_CONNECTED_BIT) == L2_ONLY);
    assert(has_usable_network_address(ETH_GOT_IP_BIT) == IPV4_ENABLED);
    assert(has_usable_network_address(ETH_GOT_ROUTABLE_IP6_BIT) == IPV6_ENABLED);

    s_eth_handle = nullptr;
    display_selected_ip_address(0);
    assert(s_mac_reads == 0 && s_errors == 0);
    if (L2_ONLY || TEST_NETWORK_MODE == 9)
        assert(s_lcd_line.empty());
    s_eth_handle = &s_driver;
#if PTP_L2_SERVER_ENABLED
    if (TEST_NETWORK_MODE != 9)
    {
        s_mac_result = ESP_FAIL;
        display_selected_ip_address(45);
        assert(s_mac_reads == 1 && s_errors == 1);
        if (L2_ONLY || TEST_NETWORK_MODE == 0)
            assert(s_lcd_line.empty());
        s_mac_result = ESP_OK;
    }
#endif
    display_selected_ip_address(0);
    const unsigned cached_mac_reads = s_mac_reads;
    if (L2_ONLY)
    {
        assert(s_mac_reads == 2);
        assert(s_lcd_line == "02:AB:CD:EF:12:34");
        s_eth_handle = nullptr;
        display_selected_ip_address(0);
        assert(s_lcd_line.empty() && s_mac_reads == cached_mac_reads);
        s_eth_handle = &s_driver;
    }
    else
    {
#if PTP_L2_SERVER_ENABLED
        assert(s_mac_reads == (TEST_NETWORK_MODE == 9 ? 0u : 2u));
#else
        assert(s_mac_reads == 0);
#endif
        if (TEST_NETWORK_MODE == 9)
            assert(s_lcd_line.empty());
        else if (TEST_NETWORK_MODE == 8)
            assert(s_lcd_line == "IPv4: OK  IPv6: GUA");
        else if (TEST_NETWORK_MODE == 0 || TEST_NETWORK_MODE == 1 || TEST_NETWORK_MODE == 4)
            assert(s_lcd_line == "192.0.2.1");
        else
        {
            display_selected_ip_address(45);
            assert(s_lcd_line == ":db8::1");
        }
    }
#if NTP_SERVER_ENABLED && PTP_L2_SERVER_ENABLED
    if (TEST_NETWORK_MODE == 0)
    {
        display_selected_ip_address(15);
        assert(s_lcd_line == "2001");
        display_selected_ip_address(30);
        assert(s_lcd_line == ":db8::1");
        display_selected_ip_address(45);
        assert(s_lcd_line == "02:AB:CD:EF:12:34");
        display_selected_ip_address(59);
        assert(s_lcd_line == "02:AB:CD:EF:12:34");
    }
#endif
    const unsigned reads_before_final_display = s_mac_reads;
    display_selected_ip_address(0);
#if PTP_L2_SERVER_ENABLED
    if (TEST_NETWORK_MODE != 9 && s_eth_handle != nullptr)
        assert(s_mac_reads == reads_before_final_display + 1);
    else
        assert(s_mac_reads == reads_before_final_display);
#else
    assert(s_mac_reads == reads_before_final_display);
#endif
    perform_health_check();
#if STARTUP_HEALTH_TEST_ENABLED
    assert(s_health_starts == 1);
    assert(s_ntp_tests == NTP_SERVER_ENABLED);
    assert(s_ptp_tests == PTP_L2_SERVER_ENABLED);
#endif
    std::printf("PASS: network mode %d, LCD width %d, health checks %d (NTP=%d, PTP=%d)\n",
                TEST_NETWORK_MODE, lcdColumns, STARTUP_HEALTH_TEST_ENABLED, NTP_SERVER_ENABLED, PTP_L2_SERVER_ENABLED);
}

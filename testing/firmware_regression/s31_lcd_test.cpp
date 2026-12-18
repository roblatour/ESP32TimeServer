#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#define CONFIG_IDF_TARGET_ESP32P4 0
#define debugEnabled 1
#define LIQUID_CRYSTAL_DISPLAY_ENABLED 1
#define portMAX_DELAY 0xffffffffu

using esp_err_t = int;
static constexpr int ESP_OK = 0, ESP_FAIL = 1, ESP_ERR_NOT_FOUND = 2, ESP_ERR_NOT_SUPPORTED = 3;
static constexpr int LCD_I2C_PORT = 0, LCD_I2C_SDA_GPIO = 38, LCD_I2C_SCL_GPIO = 39;
static constexpr int lcdColumns = LCD_TEST_COLUMNS, lcdRows = LCD_TEST_ROWS;
static constexpr uint8_t lcdI2CAddressPrimary = 0x27, lcdI2CAddressSecondary = 0x3f;
static constexpr const char *TAG = "lcd-test";
enum hd44780_geometry_t
{
    HD44780_GEOMETRY_8X2,
    HD44780_GEOMETRY_16X2,
    HD44780_GEOMETRY_16X4,
    HD44780_GEOMETRY_20X2,
    HD44780_GEOMETRY_20X4,
    HD44780_GEOMETRY_40X2
};
struct hd44780_t
{
};
struct lcd_bus_hd44780_t
{
};
static hd44780_t lcd_object, *s_lcd = nullptr;
static lcd_bus_hd44780_t bus_object, *s_lcd_bus = nullptr;
static uint8_t s_lcd_addr = 0;
static bool s_lcd_ready = false;
static char s_lcd_last_lines[lcdRows][lcdColumns + 1]{};
static bool s_lcd_line_cached[lcdRows]{};
static int mutex, *s_lcd_mutex = &mutex;
static int bus_calls = 0, init_calls = 0, cleanup_calls = 0, control_calls = 0;
static int cursor_calls = 0, write_calls = 0, takes = 0, gives = 0, logs = 0;
static int failed_control = -1;
static bool primary_missing = false, secondary_missing = false, init_failure = false;
static bool cursor_failure = false, write_failure = false, cleanup_failure = false;
static std::string written;
static std::atomic<bool> s_open_for_business_message_written{false};
static bool centre_display = false;
static int PreferIPvX = 0;
namespace webui
{
    static bool effective_lcd_centre_display() { return centre_display; }
}
struct network_address_snapshot_t
{
    char ipv4[16], ipv6[46];
};
static network_address_snapshot_t addresses{};
static network_address_snapshot_t get_network_address_snapshot() { return addresses; }
static void get_uptime(char *text, size_t size) { std::snprintf(text, size, "1 02:03:04"); }

static void record_log(const char *, const char *, ...) { ++logs; }
#define ESP_LOGE(tag, ...) record_log(tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) record_log(tag, __VA_ARGS__)
static const char *esp_err_to_name(esp_err_t) { return "injected error"; }
static int xSemaphoreTake(int *, unsigned)
{
    ++takes;
    return 1;
}
static int xSemaphoreGive(int *)
{
    ++gives;
    return 1;
}

static lcd_bus_hd44780_t *lcd_bus_pcf8574_i2c_create(int port, uint8_t address, int sda, int scl, uint32_t speed)
{
    assert(port == 0 && sda == 38 && scl == 39 && speed == 100000);
    ++bus_calls;
    if ((address == lcdI2CAddressPrimary && primary_missing) ||
        (address == lcdI2CAddressSecondary && secondary_missing))
        return nullptr;
    return &bus_object;
}
static hd44780_t *lcd_init(lcd_bus_hd44780_t *bus, hd44780_geometry_t geometry, bool owns_bus)
{
    assert(bus == &bus_object && owns_bus &&
           geometry == (lcdRows == 2 ? HD44780_GEOMETRY_20X2 : HD44780_GEOMETRY_20X4));
    ++init_calls;
    return init_failure ? nullptr : &lcd_object;
}
static esp_err_t lcd_deinit(hd44780_t **lcd)
{
    assert(*lcd == &lcd_object);
    *lcd = nullptr;
    ++cleanup_calls;
    return cleanup_failure ? ESP_FAIL : ESP_OK;
}
static esp_err_t control(hd44780_t *lcd)
{
    assert(lcd == &lcd_object);
    return control_calls++ == failed_control ? ESP_FAIL : ESP_OK;
}
static esp_err_t lcd_try_backlight_on(hd44780_t *lcd) { return control(lcd); }
static esp_err_t lcd_try_display_on(hd44780_t *lcd) { return control(lcd); }
static esp_err_t lcd_try_cursor_off(hd44780_t *lcd) { return control(lcd); }
static esp_err_t lcd_try_blink_off(hd44780_t *lcd) { return control(lcd); }
static esp_err_t lcd_try_clear_screen(hd44780_t *lcd) { return control(lcd); }
static esp_err_t lcd_try_set_cursor(hd44780_t *lcd, uint8_t column, uint8_t row)
{
    assert(lcd == &lcd_object && column == 0 && row < lcdRows);
    ++cursor_calls;
    return cursor_failure ? ESP_FAIL : ESP_OK;
}
static esp_err_t lcd_try_write_str(hd44780_t *lcd, const char *text)
{
    assert(lcd == &lcd_object);
    ++write_calls;
    written = text;
    return write_failure ? ESP_FAIL : ESP_OK;
}

#include "s31_lcd_under_test.h"

static void reset()
{
    s_lcd = nullptr;
    s_lcd_bus = nullptr;
    s_lcd_addr = 0;
    s_lcd_ready = false;
    std::memset(s_lcd_last_lines, 0, sizeof(s_lcd_last_lines));
    std::memset(s_lcd_line_cached, 0, sizeof(s_lcd_line_cached));
    bus_calls = init_calls = cleanup_calls = control_calls = cursor_calls = write_calls = takes = gives = logs = 0;
    failed_control = -1;
    primary_missing = secondary_missing = init_failure = cursor_failure = write_failure = cleanup_failure = false;
    written.clear();
}

int main()
{
    reset();
    if (lcdColumns != 20)
    {
        assert(setup_lcd() == ESP_ERR_NOT_SUPPORTED && bus_calls == 0 && !s_lcd_ready && logs == 1);
        std::puts("PASS: unsupported S31 LCD geometries are reported explicitly");
        return 0;
    }

    primary_missing = true;
    assert(setup_lcd() == ESP_OK && bus_calls == 2 && s_lcd_addr == lcdI2CAddressSecondary);
    assert(s_lcd_ready && s_lcd == &lcd_object && s_lcd_bus == nullptr && control_calls == 5);
    write_lcd_line(1, "hello");
    assert(cursor_calls == 1 && write_calls == 1 && written == "hello               ");
    assert(takes == 1 && gives == 1 && s_lcd_line_cached[1]);
    write_lcd_line(1, "hello");
    assert(cursor_calls == 1 && write_calls == 1 && takes == 2 && gives == 2);
    cursor_failure = true;
    write_lcd_line(0, "failure");
    assert(!s_lcd_line_cached[0] && gives == takes && logs == 1);
    cursor_failure = false;
    write_failure = true;
    write_lcd_line(0, "failure");
    assert(!s_lcd_line_cached[0] && gives == takes && logs == 2);
    write_failure = false;

    centre_display = true;
    display_line(1, "12345678901234567890");
    display_line(2, "Checking PPS");
    display_line(3, "unused on two rows");
    if constexpr (lcdRows == 2)
    {
        assert(std::string(s_lcd_last_lines[0]) == "12345678901234567   ");
        assert(std::string(s_lcd_last_lines[1]) == "Checking PPS        ");
    }
    else
    {
        assert(std::string(s_lcd_last_lines[1]) == "12345678901234567890");
        assert(std::string(s_lcd_last_lines[2]) == "Checking PPS        ");
    }

    s_open_for_business_message_written = true;
    display_lcd_clock("2026-12-17", "14:09:04", false, lcd_alert_indicator(15), true);
    if constexpr (lcdRows == 2)
    {
        assert(std::string(s_lcd_last_lines[0]) == "2026-12-17       [H]");
        assert(std::string(s_lcd_last_lines[1]) == "14:09:04            ");
        display_lcd_clock("2026-12-17", "14:09:04", false, nullptr, true);
        assert(std::string(s_lcd_last_lines[0]) == "2026-12-17          ");
    }
    display_lcd_clock("2026-12-17", "14:09:04", true, lcd_alert_indicator(15), true);
    assert(std::string(s_lcd_last_lines[lcdRows == 2 ? 0 : 1]) ==
           (lcdRows == 2 ? "     2026-12-17  [H]" : "     2026-12-17     "));
    assert(std::string(s_lcd_last_lines[lcdRows == 2 ? 1 : 2]) == "      14:09:04      ");
    display_lcd_clock("2026-12-17", "14:09:04", true, lcd_alert_indicator(15), false);
    assert(std::string(s_lcd_last_lines[lcdRows == 2 ? 0 : 1]) ==
           (lcdRows == 2 ? "      14:09:04   [H]" : "      14:09:04      "));
    assert(std::string(s_lcd_last_lines[lcdRows == 2 ? 1 : 2]) == "     2026-12-17     ");
    display_lcd_clock("2026-12-17", "02:09:04 PM +12:00", false, nullptr, false);
    assert(std::string(s_lcd_last_lines[lcdRows == 2 ? 0 : 1]) == "02:09:04 PM +12:00  ");
    if constexpr (lcdRows == 4)
    {
        display_lcd_text(0, "Lab Clock", true, lcd_alert_indicator(16));
        display_line(3, "192.0.2.1");
        assert(std::string(s_lcd_last_lines[0]) == "     Lab Clock   [Q]");
        assert(std::string(s_lcd_last_lines[3]) == "     192.0.2.1      ");
    }

    if constexpr (lcdRows == 2)
    {
        lcd_button_display_t button;
        const auto row = [](size_t index) { return std::string(s_lcd_last_lines[index]); };
        addresses = {"192.0.2.1", "2001:0db8:abcd:1234:5678:9abc:def0:1234"};
        button.start(100, 2);
        assert(display_lcd_button_page(button, 2000099));
        assert(row(0) == "     1 02:03:04     " && row(1) == " days hrs:mins:secs ");
        assert(display_lcd_button_page(button, 2000100));
        assert(row(0) == "192.0.2.1           " && row(1) == std::string(20, ' '));
        assert(display_lcd_button_page(button, 4000099) && button.page == lcd_button_page_t::ipv4);
        assert(display_lcd_button_page(button, 4000100));
        assert(row(0) == "2001:0db8:abcd:1234 " && row(1) == ":5678:9abc:def0:1234");
        assert(display_lcd_button_page(button, 6000099) && button.page == lcd_button_page_t::ipv6);
        assert(!display_lcd_button_page(button, 6000100));
        addresses.ipv4[0] = '\0';
        button.start(0, 1);
        assert(display_lcd_button_page(button, 1000000) && button.page == lcd_button_page_t::ipv6);
        addresses.ipv6[0] = '\0';
        button.start(0, 1);
        assert(!display_lcd_button_page(button, 1000000));
        addresses = {"192.0.2.1", ""};
        button.start(0, 1);
        assert(display_lcd_button_page(button, 1000000) && button.page == lcd_button_page_t::ipv4);
        assert(!display_lcd_button_page(button, 2000000));
        for (const int mode : {8, 9})
        {
            PreferIPvX = mode;
            button.start(0, 1);
            assert(!display_lcd_button_page(button, 1000000));
        }
        button.start(0, 0);
        assert(!display_lcd_button_page(button, 0));
    }

    reset();
    primary_missing = secondary_missing = true;
    assert(setup_lcd() == ESP_ERR_NOT_FOUND && !s_lcd_ready && bus_calls == 2);
    reset();
    init_failure = true;
    assert(setup_lcd() == ESP_FAIL && !s_lcd_ready && init_calls == 1 && s_lcd_bus == nullptr);
    for (int failure = 0; failure < 5; ++failure)
    {
        reset();
        failed_control = failure;
        cleanup_failure = failure == 4;
        assert(setup_lcd() == ESP_FAIL && !s_lcd_ready && s_lcd == nullptr && cleanup_calls == 1);
        assert(control_calls == failure + 1 && logs == (cleanup_failure ? 1 : 0));
    }
    std::puts("PASS: S31 LCD address fallback, cached writes, failures and cleanup");
}

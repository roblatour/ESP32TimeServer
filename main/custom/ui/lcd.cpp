// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// HD44780 LCD driver wrapper and text output.
#include "custom/ui/lcd.h"
#include "sdkconfig.h"
#include "custom/app/startup.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "ESP32TimeServerSettings.h"
#include "custom/webui/device_settings.h"
#include "esp_log.h"
#include "hd44780.h"
#if CONFIG_IDF_TARGET_ESP32P4
#include "pcf8574.h"
#endif

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr i2c_port_t LCD_I2C_PORT = I2C_NUM_0;

static constexpr gpio_num_t LCD_I2C_SDA_GPIO = static_cast<gpio_num_t>(LCDI2CSDAPin);

static constexpr gpio_num_t LCD_I2C_SCL_GPIO = static_cast<gpio_num_t>(LCDI2CSCLPin);

#if CONFIG_IDF_TARGET_ESP32P4
static i2c_dev_t s_lcd_io{};

static hd44780_t s_lcd{};

#else
static hd44780_t *s_lcd = nullptr;

static lcd_bus_hd44780_t *s_lcd_bus = nullptr;

#endif
static uint8_t s_lcd_addr = 0;

static bool s_lcd_ready = false;

static char s_lcd_last_lines[lcdRows][lcdColumns + 1] = {};

static bool s_lcd_line_cached[lcdRows] = {};

SemaphoreHandle_t s_lcd_mutex = nullptr;

#if CONFIG_IDF_TARGET_ESP32P4
static esp_err_t lcd_write_i2c(const hd44780_t *lcd, uint8_t data)
{
    (void)lcd;
    return pcf8574_port_write(&s_lcd_io, data);
}

static void init_lcd_descriptor()
{
    memset(&s_lcd, 0, sizeof(s_lcd));
    s_lcd.write_cb = lcd_write_i2c;
    s_lcd.font = HD44780_FONT_5X8;
    s_lcd.lines = lcdRows;
    s_lcd.pins.rs = 0;
    s_lcd.pins.e = 2;
    s_lcd.pins.d4 = 4;
    s_lcd.pins.d5 = 5;
    s_lcd.pins.d6 = 6;
    s_lcd.pins.d7 = 7;
    s_lcd.pins.bl = 3;
    s_lcd.backlight = true;
}

#endif
void write_lcd_line(uint8_t row, const char *text)
{
    if (!lcdEnabled)
        return;
    if (row >= lcdRows)
    {
        ESP_LOGE(TAG, "Invalid LCD row %u for %d rows", row, lcdRows);
        return;
    }

    // LCD rows once displayed are cached and only updated when changed

    char padded[lcdColumns + 1];
    memset(padded, ' ', sizeof(padded) - 1);
    padded[lcdColumns] = '\0';

    if (text != nullptr)
    {
        size_t len = strlen(text);
        if (len > lcdColumns)
        {
            len = lcdColumns;
        }
        memcpy(padded, text, len);
    }

    if (!s_lcd_ready)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "LCD not ready for row %u", row);
        }
        return;
    }

    if (s_lcd_mutex != nullptr)
        xSemaphoreTake(s_lcd_mutex, portMAX_DELAY);

    if (s_lcd_line_cached[row] && strcmp(s_lcd_last_lines[row], padded) == 0)
    {
        if (s_lcd_mutex != nullptr)
            xSemaphoreGive(s_lcd_mutex);
        return;
    }

#if CONFIG_IDF_TARGET_ESP32P4
    esp_err_t err = hd44780_gotoxy(&s_lcd, 0, row);
#else
    esp_err_t err = lcd_try_set_cursor(s_lcd, 0, row);
#endif
    if (err != ESP_OK)
    {
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "hd44780_gotoxy failed: %s", esp_err_to_name(err));
        }
        if (s_lcd_mutex != nullptr)
            xSemaphoreGive(s_lcd_mutex);
        return;
    }

#if CONFIG_IDF_TARGET_ESP32P4
    err = hd44780_puts(&s_lcd, padded);
#else
    err = lcd_try_write_str(s_lcd, padded);
#endif
    if (err != ESP_OK)
    {
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "hd44780_puts failed: %s", esp_err_to_name(err));
        }
    }
    else
    {
        memcpy(s_lcd_last_lines[row], padded, sizeof(s_lcd_last_lines[row]));
        s_lcd_line_cached[row] = true;
    }

    if (s_lcd_mutex != nullptr)
        xSemaphoreGive(s_lcd_mutex);
}

void display_lcd_text(uint8_t row, const char *text, bool centre, const char *indicator)
{
    char line[lcdColumns + 1];
    memset(line, ' ', lcdColumns);
    line[lcdColumns] = '\0';
    constexpr size_t indicator_column = lcdRows == 2 ? lcdColumns - 3 : 17;
    const size_t text_limit = indicator == nullptr ? lcdColumns : std::min<size_t>(lcdColumns, indicator_column);
    if (text != nullptr)
    {
        if (centre)
            while (*text == ' ')
                ++text;
        size_t length = strlen(text);
        if (centre)
            while (length > 0 && text[length - 1] == ' ')
                --length;
        if (length > text_limit)
            length = text_limit;
        const size_t left = centre ? std::min((lcdColumns - length) / 2, text_limit - length) : 0;
        memcpy(line + left, text, length);
    }
    if constexpr (indicator_column < lcdColumns)
        if (indicator != nullptr)
            memcpy(line + indicator_column, indicator, std::min<size_t>(3, lcdColumns - indicator_column));
    write_lcd_line(row, line);
}

void display_line(uint8_t row, const char *text, bool ote)
{
    const bool running = s_open_for_business_message_written.load(std::memory_order_acquire);
    if constexpr (lcdRows == 2)
    {
        // Startup and OTE use the same logical status rows as the four-row display.
        if ((!running || ote) && (row == 1 || row == 2))
            display_lcd_text(static_cast<uint8_t>(row - 1), text, false, row == 1 ? "   " : nullptr);
    }
    else
    {
        if (row != 0 && running && webui::effective_lcd_centre_display())
            display_lcd_text(row, text, true);
        else
            write_lcd_line(row, text);
    }
}

static esp_err_t lcd_try_device_address(uint8_t address)
{
#if CONFIG_IDF_TARGET_ESP32P4
    uint8_t port_state = 0;

    memset(&s_lcd_io, 0, sizeof(s_lcd_io));
    esp_err_t err = pcf8574_init_desc(&s_lcd_io, address, LCD_I2C_PORT, LCD_I2C_SDA_GPIO, LCD_I2C_SCL_GPIO);
    if (err != ESP_OK)
        return err;

    err = pcf8574_port_read(&s_lcd_io, &port_state);
    if (err != ESP_OK)
    {
        pcf8574_free_desc(&s_lcd_io);
        memset(&s_lcd_io, 0, sizeof(s_lcd_io));
        return err;
    }
#else
    s_lcd_bus = lcd_bus_pcf8574_i2c_create(LCD_I2C_PORT, address, LCD_I2C_SDA_GPIO, LCD_I2C_SCL_GPIO, 100000);
    if (s_lcd_bus == nullptr)
        return ESP_ERR_NOT_FOUND;
#endif

    s_lcd_addr = address;
    return ESP_OK;
}

static esp_err_t setup_lcd()
{
#if CONFIG_IDF_TARGET_ESP32P4
    init_lcd_descriptor();

    esp_err_t err = i2cdev_init();
    if (err != ESP_OK)
        return err;
#else
    hd44780_geometry_t geometry;
    if (lcdColumns == 8 && lcdRows == 2)
        geometry = HD44780_GEOMETRY_8X2;
    else if (lcdColumns == 16 && lcdRows == 2)
        geometry = HD44780_GEOMETRY_16X2;
    else if (lcdColumns == 16 && lcdRows == 4)
        geometry = HD44780_GEOMETRY_16X4;
    else if (lcdColumns == 20 && lcdRows == 2)
        geometry = HD44780_GEOMETRY_20X2;
    else if (lcdColumns == 20 && lcdRows == 4)
        geometry = HD44780_GEOMETRY_20X4;
    else if (lcdColumns == 40 && lcdRows == 2)
        geometry = HD44780_GEOMETRY_40X2;
    else
    {
        ESP_LOGE(TAG, "Unsupported LCD geometry %dx%d", lcdColumns, lcdRows);
        return ESP_ERR_NOT_SUPPORTED;
    }
    esp_err_t err = ESP_OK;
#endif

    err = lcd_try_device_address(lcdI2CAddressPrimary);
    if (err != ESP_OK)
        err = lcd_try_device_address(lcdI2CAddressSecondary);

    if (err != ESP_OK)
        return err;

#if CONFIG_IDF_TARGET_ESP32P4
    err = hd44780_init(&s_lcd);
    if (err != ESP_OK)
        return err;

    err = hd44780_switch_backlight(&s_lcd, true);
    if (err != ESP_OK)
        return err;

    err = hd44780_control(&s_lcd, true, false, false);
    if (err != ESP_OK)
        return err;

    err = hd44780_clear(&s_lcd);
    if (err != ESP_OK)
        return err;
#else
    s_lcd = lcd_init(s_lcd_bus, geometry, true);
    s_lcd_bus = nullptr; // Ownership transfers to lcd_init, including failure paths.
    if (s_lcd == nullptr)
        return ESP_FAIL;

    err = lcd_try_backlight_on(s_lcd);
    if (err == ESP_OK)
        err = lcd_try_display_on(s_lcd);
    if (err == ESP_OK)
        err = lcd_try_cursor_off(s_lcd);
    if (err == ESP_OK)
        err = lcd_try_blink_off(s_lcd);
    if (err == ESP_OK)
        err = lcd_try_clear_screen(s_lcd);
    if (err != ESP_OK)
    {
        const esp_err_t cleanup_error = lcd_deinit(&s_lcd);
        if (cleanup_error != ESP_OK)
            ESP_LOGE(TAG, "LCD cleanup failed: %s", esp_err_to_name(cleanup_error));
        return err;
    }
#endif

    s_lcd_ready = true;
    return ESP_OK;
}

size_t lcd_ipv6_split(const char *address, size_t length)
{
    size_t split = length / 2;
    while (split > 0 && address[split] != ':')
        --split;
    return split;
}

void display_selected_ip_address(int seconds)
{
    if constexpr (lcdRows == 2)
        return;

    const auto PreferIPvX = webui::effective_ip_mode();
    if (PreferIPvX == 9)
    {
        display_line(3, "");
        return;
    }

    char mac_line[21] = "";
    if (ptpL2ServerEnabled)
    {
        if (s_eth_handle != nullptr)
        {
            uint8_t mac[6]{};
            const esp_err_t result = read_active_ethernet_mac(mac);
            if (result == ESP_OK)
                format_mac_address(mac, mac_line, sizeof(mac_line));
        }

        if (PreferIPvX == 7)
        {
            display_line(3, mac_line);
            return;
        }
    }

    static char last_known_IPv6_addresss[IP_ADDRESS_TEXT_SIZE] = "";

    static char ipv6_part1[IP_ADDRESS_TEXT_SIZE] = "";
    static char ipv6_part2[IP_ADDRESS_TEXT_SIZE] = "";

    network_address_snapshot_t addresses = get_network_address_snapshot();

    if (PreferIPvX == 8)
    {
        const char *ipv6_status = "N/A";
        if (addresses.ipv6[0] != '\0')
        {
            switch (addresses.ipv6_priority)
            {
            case ipv6_address_priority_t::global_unicast:
                ipv6_status = "GUA";
                break;
            case ipv6_address_priority_t::unique_local:
                ipv6_status = "ULA";
                break;
            case ipv6_address_priority_t::link_local:
                ipv6_status = "LLA";
                break;
            default:
                break;
            }
        }
        char status_line[lcdColumns + 1];
        snprintf(status_line, sizeof(status_line), "IPv4: %s  IPv6: %s", addresses.ipv4[0] != '\0' ? "OK" : "N/A", ipv6_status);
        display_line(3, status_line);
        return;
    }

    // if no IP address is selected, clear the display line
    if (addresses.selected[0] == '\0')
    {
        display_line(3, "");
        return;
    }

    // An IPv6 can change from Link-Local Address (LLA) to Unique-Local Address (ULA) to Global-Unicast Address (GUA)
    // so if the selected IPv6 address has changed reset the IPv6 address parts
    if (PreferIPvX == 0 || PreferIPvX == 2 || PreferIPvX == 6)
    {
        if (strcmp(addresses.ipv6, last_known_IPv6_addresss) != 0)
        {
            size_t total_len = strlen(addresses.ipv6);
            if (total_len == 0)
            {
                ipv6_part1[0] = '\0';
                ipv6_part2[0] = '\0';
                last_known_IPv6_addresss[0] = '\0';
            }
            else
            {
                const size_t half_len = lcd_ipv6_split(addresses.ipv6, total_len);

                size_t remainder_len = total_len - half_len;
                strncpy(ipv6_part1, addresses.ipv6, half_len);
                ipv6_part1[half_len] = '\0';
                strncpy(ipv6_part2, addresses.ipv6 + half_len, remainder_len);
                ipv6_part2[remainder_len] = '\0';

                strncpy(last_known_IPv6_addresss, addresses.ipv6, IP_ADDRESS_TEXT_SIZE - 1);
                last_known_IPv6_addresss[IP_ADDRESS_TEXT_SIZE - 1] = '\0';
            }
        }
    }

    switch (PreferIPvX)
    {
    case 0:

        // no preference

        if (ptpL2ServerEnabled)
        {
            // each minute:
            // display the IPv4 address for the first 15 seconds
            // display the first part of the IPv6 address in next 15 seconds
            // display the second part of the IPv6 address in the next 15 seconds
            // display the mac address in the last 15 seconds

            if (seconds < 15)
                display_line(3, addresses.ipv4);
            else if (seconds < 30)
                display_line(3, ipv6_part1);
            else if (seconds < 45)
                display_line(3, ipv6_part2);
            else if (seconds < 60)
                display_line(3, mac_line);
        }
        else
        {
            // each minute:
            // display the IPv4 address for the first 20 seconds
            // display the first part of the IPv6 address in next 20 seconds
            // display the second part of the IPv6 address in the last 20 seconds

            if (seconds < 20)
                display_line(3, addresses.ipv4);
            else if (seconds < 40)
                display_line(3, ipv6_part1);
            else
                display_line(3, ipv6_part2);
        }

        break;

    case 1:
    case 4:
        // Show the IPv4 address only
        if (strcmp(addresses.selected, addresses.ipv4) == 0)
        {
            display_line(3, addresses.selected);
            return;
        }
        break;

    case 2:
    case 6:
        // Show the IPv6 address only

        // each minute:
        // display the first part of the IPv6 address for the first 30 seconds
        // display the second part of the IPv6 address for the next 30 seconds
        if (seconds < 30)
            display_line(3, ipv6_part1);
        else
            display_line(3, ipv6_part2);
        break;
    }
}

void setup_the_LCD(void)
{

    if (lcdEnabled)
    {

        // static assertions report the error if the condition is not true at compile time
        static_assert(sizeof(lcdTopLineTitle) - 1 > 0, "lcdTopLineTitle is missing or not populated in settings, recommend value is 'ESP32 Time Server'");
        static_assert(sizeof(lcdTopLineTitle) - 1 <= 17, "lcdTopLineTitle must be at most 17 characters");

        if (setup_lcd() == ESP_OK)
        {
            std::array<char, 18> title{};
            webui::copy_lcd_title(title);
            display_line(0, title.data());
            display_line(1, "");
            display_line(2, "");
            display_line(3, "");
        }
        else
        {
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "LCD setup failed");
            }
        }
    }
}

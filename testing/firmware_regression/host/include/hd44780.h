#pragma once
#include <cstdint>
#include "esp_err.h"
#define HD44780_NOT_USED 0xff
typedef enum { HD44780_FONT_5X8 = 0, HD44780_FONT_5X10 } hd44780_font_t;
typedef struct hd44780 hd44780_t;
typedef esp_err_t (*hd44780_write_cb_t)(const hd44780_t *lcd, uint8_t data);
struct hd44780
{
    hd44780_write_cb_t write_cb;
    struct
    {
        uint8_t rs, e, d4, d5, d6, d7, bl;
    } pins;
    hd44780_font_t font;
    uint8_t lines;
    bool backlight;
};
esp_err_t hd44780_init(const hd44780_t *lcd);
esp_err_t hd44780_control(const hd44780_t *lcd, bool on, bool cursor, bool cursor_blink);
esp_err_t hd44780_clear(const hd44780_t *lcd);
esp_err_t hd44780_gotoxy(const hd44780_t *lcd, uint8_t col, uint8_t line);
esp_err_t hd44780_puts(const hd44780_t *lcd, const char *s);
esp_err_t hd44780_switch_backlight(hd44780_t *lcd, bool on);
// S31 builds use jef-sure/hd44780, whose bus-owning API shares this header name.
#include "i2cdev.h"
typedef enum
{
    HD44780_GEOMETRY_8X2,
    HD44780_GEOMETRY_16X2,
    HD44780_GEOMETRY_16X4,
    HD44780_GEOMETRY_20X2,
    HD44780_GEOMETRY_20X4,
    HD44780_GEOMETRY_40X2,
} hd44780_geometry_t;
typedef struct lcd_bus_hd44780_s lcd_bus_hd44780_t;
hd44780_t *lcd_init(lcd_bus_hd44780_t *bus, hd44780_geometry_t geometry, bool owns_bus);
esp_err_t lcd_deinit(hd44780_t **lcd);
esp_err_t lcd_try_display_on(hd44780_t *lcd);
esp_err_t lcd_try_cursor_off(hd44780_t *lcd);
esp_err_t lcd_try_blink_off(hd44780_t *lcd);
esp_err_t lcd_try_backlight_on(hd44780_t *lcd);
esp_err_t lcd_try_set_cursor(hd44780_t *lcd, uint8_t col, uint8_t row);
esp_err_t lcd_try_clear_screen(hd44780_t *lcd);
esp_err_t lcd_try_write_str(hd44780_t *lcd, const char *str);
lcd_bus_hd44780_t *lcd_bus_pcf8574_i2c_create(i2c_port_t i2c_num, uint8_t i2c_addr, gpio_num_t sda, gpio_num_t scl,
                                              uint32_t scl_hz);

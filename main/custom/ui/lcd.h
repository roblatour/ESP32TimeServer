// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// HD44780 LCD driver wrapper and text output.
#pragma once

#include "custom/ntp_cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

extern SemaphoreHandle_t s_lcd_mutex;
void write_lcd_line(uint8_t row, const char *text);

void display_lcd_text(uint8_t row, const char *text, bool centre, const char *indicator = nullptr);

void display_line(uint8_t row, const char *text, bool ote = false);

size_t lcd_ipv6_split(const char *address, size_t length);

void display_selected_ip_address(int seconds);

void setup_the_LCD(void);

// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// RGB LED, LCD pages and button handling.
#pragma once

#include <atomic>

extern std::atomic<uint32_t> webuiRgbLedBrightnessPercent;
extern std::atomic<uint32_t> webuiButtonRestartHoldSeconds;
extern std::atomic<uint32_t> webuiButtonUptimeDisplaySeconds;
void halt_with_display(const char *line1, const char *line2, const char *line3);

void setup_the_RGB_LED();

void setup_the_button();

void start_RGB_LED_LCD_and_Button_refresh();

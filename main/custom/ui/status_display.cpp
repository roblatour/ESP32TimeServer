// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// RGB LED, LCD pages and button handling.
#include "custom/ui/status_display.h"
#include "ESP32TimeServerSettings.h"
#include "custom/app/ote_service.h"
#include "custom/app/startup.h"
#include "custom/core/sync_state.h"
#include "custom/core/system.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_nvs.h"
#include "custom/gnss/gnss_service.h"
#include "custom/gnss/gnss_startup.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/ethernet.h"
#include "custom/net/ethernet_recovery.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ui/lcd.h"
#include "custom/determine_stack_sizes.h"
#include "custom/webui/webui.h"
#include "custom/webui/device_settings.h"
#include "esp_timer.h"
#if TIME_SERVER_BOARD_HAS_TF_CARD
#include "esp_vfs_fat.h"
#endif
#include "driver/ledc.h"
#include "led_strip.h"

// Live values of WebUI-adjustable settings, initialized from ESP32TimeServerSettings.h (webui.cpp declares them extern).
std::atomic<uint32_t> webuiRgbLedBrightnessPercent{RGB_LED_Brightness_Percent};

std::atomic<uint32_t> webuiButtonRestartHoldSeconds{holdUpTimeRestartButtonForThisManySecondsToTriggerAReset};

std::atomic<uint32_t> webuiButtonUptimeDisplaySeconds{upTimeDisplayWillStayActiveForThisManySeconds};

static void control_RGB_LED(RGB_LED_Colour Colour, bool enabled);

static led_strip_handle_t s_ws2812_strip = nullptr;

static uint8_t s_ws2812_brightness = 0;

static bool check_uptime_request()
{
    if (!uptimeRestartButtonEnabled)
        return false;

    static bool button_was_pressed = false;
    static uint32_t button_press_start_ms = 0;

    bool button_pressed = gpio_get_level(static_cast<gpio_num_t>(upTimeRestartPin)) == 0;

    if (button_pressed)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
        button_pressed = gpio_get_level(static_cast<gpio_num_t>(upTimeRestartPin)) == 0;
    }

    if (!button_pressed)
    {
        button_was_pressed = false;
        button_press_start_ms = 0;
        return false;
    }

    if (!button_was_pressed)
    {
        button_was_pressed = true;
        button_press_start_ms = uptime_ms();
    }
    else if (uptime_ms() - button_press_start_ms >= webuiButtonRestartHoldSeconds.load(std::memory_order_acquire) * 1000UL)
    {
        clear_gnss_nvs_data();
        controlled_restart("manual_restart");
    }

    return true;
}

void halt_with_display(const char *line1, const char *line2, const char *line3)
{
    display_line(1, line1);
    display_line(2, line2);
    display_line(3, line3);
    s_saved_gnss_baud_communication_failed.store(true);

    while (true)
        vTaskDelay(pdMS_TO_TICKS(1000));
}

void setup_the_RGB_LED()
{

    static_assert(RGB_LED_Brightness_Percent >= 0 && RGB_LED_Brightness_Percent <= 100);

    if (rgbLedModule == 2 || rgbLedModule == 3)
    {
        ledc_timer_config_t timer_config{};
        timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
        timer_config.duty_resolution = LEDC_TIMER_8_BIT;
        timer_config.timer_num = LEDC_TIMER_0;
        timer_config.freq_hz = 5000;
        timer_config.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

        const int led_pins[] = {LEDRedPin, LEDGreenPin, LEDBluePin};
        for (int channel = 0; channel < 3; ++channel)
        {
            ledc_channel_config_t channel_config{};
            channel_config.gpio_num = led_pins[channel];
            channel_config.speed_mode = LEDC_LOW_SPEED_MODE;
            channel_config.channel = static_cast<ledc_channel_t>(channel);
            channel_config.timer_sel = LEDC_TIMER_0;
            channel_config.duty = rgbLedModule == 3 ? 255 : 0;
            channel_config.hpoint = 0;
            ESP_ERROR_CHECK(ledc_channel_config(&channel_config));
        }
    }
    if (rgbLedModule == 1)
    {
        s_ws2812_brightness = static_cast<uint8_t>((255 * webuiRgbLedBrightnessPercent.load(std::memory_order_acquire) + 50) / 100);

        led_strip_config_t strip_config{};
        strip_config.strip_gpio_num = WS2812DataPin;
        strip_config.max_leds = 1;
        strip_config.led_model = LED_MODEL_WS2812;
        strip_config.color_component_format.format.g_pos = 0;
        strip_config.color_component_format.format.r_pos = 1;
        strip_config.color_component_format.format.b_pos = 2;
        strip_config.color_component_format.format.num_components = 3;

        led_strip_rmt_config_t rmt_config{};
        rmt_config.resolution_hz = 10000000;
        ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &s_ws2812_strip));
    }
    if (rgbLedModule != 0)
    {
        control_RGB_LED(LED_startup, true);
    }
}

void setup_the_button()
{

    static_assert(holdUpTimeRestartButtonForThisManySecondsToTriggerAReset >= 1 &&
                  holdUpTimeRestartButtonForThisManySecondsToTriggerAReset <= 20);
    static_assert(upTimeDisplayWillStayActiveForThisManySeconds >= 0 && upTimeDisplayWillStayActiveForThisManySeconds <= 30);

    if (uptimeRestartButtonEnabled)
    {
        gpio_config_t config{};
        config.pin_bit_mask = 1ULL << upTimeRestartPin;
        config.mode = GPIO_MODE_INPUT;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&config));
    }
}

static int get_required_top_line_message()
{
    sync_state_t sync_snapshot = get_sync_state_snapshot();
    int required_top_line_message = 0;

    if (time_service_holdover_active())
        return 15;
    if (s_saved_gnss_baud_communication_failed.load())
        return 9;
    if (s_time_setting_in_progress.load())
        return 98; // 98 = time being set ('*' on the LCD); 99 is reserved for the button

    if (!s_ethernet_connected.load())
        required_top_line_message = 1;
    else if (ntpServerEnabled && s_ntp_external_responses_enabled.load() && s_net_event_group != nullptr &&
             !has_usable_network_address(xEventGroupGetBits(s_net_event_group)))
        required_top_line_message = 13;
    else if (mqttEnabled && s_mqtt_queue_fallback_status.load() != 0)
        required_top_line_message = s_mqtt_queue_fallback_status.load();
    else if (mqttEnabled && s_mqtt_queued_messages_count.load() > 0)
        required_top_line_message = 3;
    else if (mqttEnabled && s_mqtt_setup_failed.load())
        required_top_line_message = 2;
    else if (mqttEnabled && !s_mqtt_connected.load())
        required_top_line_message = 11;
    if (s_ntp_transport_health.load(std::memory_order_relaxed) == ntp_transport_health_t::stalled &&
        required_top_line_message != 1)
        required_top_line_message = 14;

    if (sync_snapshot.faults.sanity_mismatch)
        return 4;
    if (sync_snapshot.faults.pps_missing)
        return 5;
    if (sync_snapshot.faults.gnss_invalid)
        return 6;
    if (sync_snapshot.faults.sync_stale)
        return 7;
    if (required_top_line_message == 0 && !s_gnss_locked.load())
        return 8;
    if (required_top_line_message == 0 && ntp_load_shedding_active())
        return 12;

    return required_top_line_message;
}

static void control_RGB_LED(RGB_LED_Colour Colour, bool enabled)
{
    uint8_t red_duty = 0;
    uint8_t green_duty = 0;
    uint8_t blue_duty = 0;
    const uint32_t brightness_percent = webuiRgbLedBrightnessPercent.load(std::memory_order_acquire);
    const uint8_t brightness = static_cast<uint8_t>((255 * brightness_percent + 50) / 100);
    s_ws2812_brightness = brightness;

    if (enabled)
    {
        switch (Colour)
        {
        case RGB_LED_Colour::red:
            red_duty = 255;
            break;
        case RGB_LED_Colour::green:
            green_duty = 255;
            break;
        case RGB_LED_Colour::blue:
            blue_duty = 255;
            break;
        case RGB_LED_Colour::yellow:
            red_duty = 255;
            green_duty = 255;
            break;
        case RGB_LED_Colour::white:
            red_duty = 255;
            green_duty = 255;
            blue_duty = 255;
            break;
        case RGB_LED_Colour::orange:
            red_duty = 255;
            green_duty = 165; // 128
            break;
        case RGB_LED_Colour::pink:
            red_duty = 255;
            green_duty = 192;
            blue_duty = 203;
            break;
        case RGB_LED_Colour::teal:
            green_duty = 128;
            blue_duty = 128;
            break;
        case RGB_LED_Colour::cyan:
            green_duty = 255;
            blue_duty = 255;
            break;
        case RGB_LED_Colour::off:
            break;
        }
    }

    if (rgbLedModule == 2 || rgbLedModule == 3)
    {
        red_duty = static_cast<uint8_t>((red_duty * brightness + 127) / 255);
        green_duty = static_cast<uint8_t>((green_duty * brightness + 127) / 255);
        blue_duty = static_cast<uint8_t>((blue_duty * brightness + 127) / 255);

        red_duty = static_cast<uint8_t>((red_duty * brightness + 127) / 255);
        green_duty = static_cast<uint8_t>((green_duty * brightness + 127) / 255);
        blue_duty = static_cast<uint8_t>((blue_duty * brightness + 127) / 255);

        // Common-anode LEDs require inverted PWM duty.
        const uint8_t red_output = rgbLedModule == 3 ? 255 - red_duty : red_duty;
        const uint8_t green_output = rgbLedModule == 3 ? 255 - green_duty : green_duty;
        const uint8_t blue_output = rgbLedModule == 3 ? 255 - blue_duty : blue_duty;

        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, red_output));
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, green_output));
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, blue_output));

        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2));
    }
    if (rgbLedModule == 1)
    {
        red_duty = static_cast<uint8_t>((red_duty * s_ws2812_brightness + 127) / 255);
        green_duty = static_cast<uint8_t>((green_duty * s_ws2812_brightness + 127) / 255);
        blue_duty = static_cast<uint8_t>((blue_duty * s_ws2812_brightness + 127) / 255);

        static uint32_t last_rgb = UINT32_MAX;
        const uint32_t rgb = (static_cast<uint32_t>(red_duty) << 16) |
                             (static_cast<uint32_t>(green_duty) << 8) | blue_duty;
        if (rgb != last_rgb)
        {
            ESP_ERROR_CHECK(led_strip_set_pixel(s_ws2812_strip, 0, red_duty, green_duty, blue_duty));
            ESP_ERROR_CHECK(led_strip_refresh(s_ws2812_strip));
            last_rgb = rgb;
        }
    }
}

static void update_RGB_LED()
{
    RGB_LED_Colour Colour;
    bool flashing = false;

    if (s_open_for_business_message_written.load(std::memory_order_acquire))
    {
        // The codes are the ones returned by get_required_top_line_message()
        switch (get_required_top_line_message())
        {
        case 0: // The server is operating normally
            Colour = LED_normal;
            break;

        case 3: // There are queued MQTT items
            Colour = LED_normal;
            flashing = true;
            break;

        case 5: // PPS missing
        case 6: // GNSS missing or invalid
        case 7: // GNSS sync stale
        case 8: // GNSS has lost its satellite lock
            Colour = LED_warning;
            break;

        case 15: // PPS holdover (NTP or PTP)
            Colour = RGB_LED_Colour::yellow;
            flashing = true;
            break;

        case 11: // Not connected to the MQTT broker
            Colour = LED_critical;
            flashing = true;
            break;

        case 1:  // Ethernet not connected
        case 2:  // MQTT setup failed
        case 4:  // Sanity check mismatch
        case 9:  // Communication failure with the GNSS receiver
        case 14: // Transport layer stalled
            Colour = LED_critical;
            break;

        case 12: // Load shedding active
            Colour = LED_alert;
            flashing = true;
            break;

        case 13: // No usable IP address
            Colour = LED_alert;
            break;

        case 17:
            flashing = true;
            [[fallthrough]];
        case 16:
            Colour = RGB_LED_Colour::teal;
            break;

        case 98: // The server is setting its time
            Colour = LED_sync;
            break;

        case 99: // The button is being pressed
            Colour = LED_button_push;
            break;

        default: // should not get here
            Colour = LED_normal;
            break;
        }
    }
    else if (!s_startup_network_gate_met.load(std::memory_order_acquire))
    {
        // PPS is ready but Open for business still waits for the network gating criteria.
        const bool pps_disciplined = s_pps_discipline_active.load();
        Colour = pps_disciplined ? RGB_LED_Colour::cyan : LED_startup;
        flashing = pps_disciplined;
    }
    else
    {
        Colour = LED_startup;
        flashing = s_gnss_pps_startup_qualification_in_progress.load(std::memory_order_acquire) ||
                   s_pps_discipline_active.load();
    }

    const bool enabled = !flashing || ((esp_timer_get_time() / 1000000LL) % 2 == 0);
    control_RGB_LED(Colour, enabled);
}

static const char *lcd_alert_indicator(int status)
{
    static constexpr const char *alerts[] = {
        nullptr, "[1]", "[2]", "[3]", "[4]", "[5]", "[6]", "[7]", "[8]", "[9]",
        nullptr, "[M]", "[+]", "[I]", "[T]", "[H]", "[Q]", "[q]"};
    if (status == 98)
        return " * ";
    return status >= 0 && status < static_cast<int>(std::size(alerts)) ? alerts[status] : nullptr;
}

enum class lcd_button_page_t
{
    clock,
    uptime,
    ipv4,
    ipv6
};

struct lcd_button_display_t
{
    lcd_button_page_t page = lcd_button_page_t::clock;
    int64_t deadline_us = 0;
    int64_t duration_us = 0;

    void start(int64_t now_us, uint32_t seconds)
    {
        duration_us = seconds * 1000000LL;
        page = seconds == 0 ? lcd_button_page_t::clock : lcd_button_page_t::uptime;
        deadline_us = now_us + duration_us;
    }

    bool expired(int64_t now_us) const
    {
        return page != lcd_button_page_t::clock && now_us >= deadline_us;
    }

    void advance(int64_t now_us, bool has_ipv4, bool has_ipv6)
    {
        if (!expired(now_us))
            return;
        if (page == lcd_button_page_t::uptime && has_ipv4)
            page = lcd_button_page_t::ipv4;
        else if (page != lcd_button_page_t::ipv6 && has_ipv6)
            page = lcd_button_page_t::ipv6;
        else
            page = lcd_button_page_t::clock;
        deadline_us = now_us + duration_us;
    }
};

static void display_lcd_uptime(bool centre)
{
    char uptime[lcdColumns + 1];
    get_uptime(uptime, sizeof(uptime));
    if constexpr (lcdRows == 2)
    {
        display_lcd_text(0, uptime, true);
        write_lcd_line(1, " days hrs:mins:secs");
    }
    else
    {
        display_lcd_text(1, "uptime is", centre);
        display_lcd_text(2, uptime, true);
        display_lcd_text(3, " days hrs:mins:secs", centre);
    }
}

static bool display_lcd_button_page(lcd_button_display_t &display, int64_t now_us)
{
    if (display.page == lcd_button_page_t::clock)
        return false;
    if (display.page == lcd_button_page_t::uptime && !display.expired(now_us))
    {
        display_lcd_uptime(false);
        return true;
    }

    const auto mode = webui::effective_ip_mode();
    const auto addresses = mode == 8 || mode == 9 ? network_address_snapshot_t{} : get_network_address_snapshot();
    display.advance(now_us, addresses.ipv4[0] != '\0', addresses.ipv6[0] != '\0');
    switch (display.page)
    {
    case lcd_button_page_t::ipv4:
        write_lcd_line(0, addresses.ipv4);
        write_lcd_line(1, "");
        return true;
    case lcd_button_page_t::ipv6:
    {
        const size_t length = strlen(addresses.ipv6);
        size_t split = lcd_ipv6_split(addresses.ipv6, length);
        if (length - split > lcdColumns)
            split = lcdColumns;
        char first[lcdColumns + 1]{};
        memcpy(first, addresses.ipv6, split);
        write_lcd_line(0, first);
        write_lcd_line(1, addresses.ipv6 + split);
        return true;
    }
    case lcd_button_page_t::clock:
    case lcd_button_page_t::uptime:
        return false;
    }
    return false;
}

static void display_lcd_clock(const char *date, const char *time, bool centre, const char *indicator, bool date_first)
{
    const char *first = date_first ? date : time;
    const char *second = date_first ? time : date;
    if constexpr (lcdRows == 2)
    {
        display_lcd_text(0, first, centre, indicator == nullptr && date_first ? "   " : indicator);
        display_lcd_text(1, second, centre);
    }
    else
    {
        display_lcd_text(1, first, centre);
        display_lcd_text(2, second, centre);
    }
}

static void update_LED_LCD_Button_task(void *parameter)

{
    if (lcdEnabled)
    {
        int previous_second = -1;
        int display_uptime_seconds_counter = 0;
        lcd_button_display_t button_display;
        bool button_was_down = false;

        for (;;)
        {

            if (webui::feature_enabled(webui::feature_ote))
            {
                if (render_ote_display())
                {
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }
            }

            time_t now_utc = utc_now();
            struct tm utc_tm{};
            gmtime_r(&now_utc, &utc_tm);

            const bool new_second = utc_tm.tm_sec != previous_second;
            bool button_pressed = false;
            if constexpr (lcdRows == 2)
            {
                const bool button_down = check_uptime_request();
                button_pressed = button_down && !button_was_down;
                button_was_down = button_down;
            }
            const int64_t now_us = lcdRows == 2 ? esp_timer_get_time() : 0;
            if (new_second || button_pressed || button_display.expired(now_us))
            {
                previous_second = utc_tm.tm_sec;
                const bool running = s_open_for_business_message_written.load(std::memory_order_acquire);
                const bool centre = running && webui::effective_lcd_centre_display();

                if constexpr (lcdRows == 2)
                {
                    if (button_pressed && running)
                        button_display.start(now_us, webuiButtonUptimeDisplaySeconds.load(std::memory_order_acquire));
                }
                else if (uptimeRestartButtonEnabled && check_uptime_request())
                    display_uptime_seconds_counter = static_cast<int>(webuiButtonUptimeDisplaySeconds.load(std::memory_order_acquire));

                const char *indicator = lcd_alert_indicator(running ? get_required_top_line_message() : 0);
                bool button_page;
                if constexpr (lcdRows == 2)
                {
                    button_page = display_lcd_button_page(button_display, now_us);
                }
                else
                {
                    std::array<char, 18> title{};
                    webui::copy_lcd_title(title);
                    button_page = display_uptime_seconds_counter > 0;
                    if (button_page)
                    {
                        char uptime_title[20];
                        snprintf(uptime_title, sizeof(uptime_title), "%s's", title.data());
                        display_lcd_text(0, uptime_title, centre);
                        display_lcd_uptime(centre);
                        --display_uptime_seconds_counter;
                    }
                    else
                        display_lcd_text(0, title.data(), centre, indicator);
                }

                if (!button_page)
                {
                    if (s_time_has_been_set.load(std::memory_order_acquire))
                    {
                        char date_line[16];
                        char time_line[24];
                        format_local_date_time(now_utc, date_line, sizeof(date_line), time_line, sizeof(time_line));
                        display_lcd_clock(date_line, time_line, centre, indicator,
                                          !running || webui::effective_show_date_before_time());
                    }
                    display_selected_ip_address(utc_tm.tm_sec);
                }
            }

            if (rgbLedModule != 0)
            {
                update_RGB_LED();
            }

            vTaskDelay(pdMS_TO_TICKS(50));

            if (calculateStackSizesEnabled)
                report_current_task_stack_usage(LED_LCD_Button);
        }
    }
    else
    {
        for (;;)
        {
            if (rgbLedModule != 0)
            {
                update_RGB_LED();
            }
            if (uptimeRestartButtonEnabled)
            {
                (void)check_uptime_request();
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

void start_RGB_LED_LCD_and_Button_refresh()
{
    if (!lcdEnabled && rgbLedModule == 0 && !uptimeRestartButtonEnabled)
        return;

    xTaskCreatePinnedToCore(update_LED_LCD_Button_task, "LED_LCD_Button_service", LED_LCD_Button_Task_Stack_Size, nullptr, 10, nullptr, tskNO_AFFINITY);
}

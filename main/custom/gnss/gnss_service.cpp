// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS UART access, receiver probing, baud rate management, output configuration and leap data.
#include "custom/gnss/gnss_service.h"
#include "custom/app/webui_bridge.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_nvs.h"
#include "custom/gnss/nmea.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/ui/lcd.h"
#include "custom/gnss_uart.h"
#include "custom/webui/webui.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

gnss::Receiver s_gnss;

gnss::TimeSolution s_gnss_time_solution{};

uint32_t s_detected_gnss_baud = 0;

std::atomic<bool> s_saved_gnss_baud_communication_failed{false};

bool s_gnss_required_assume_success = false;

bool reopen_gnss_uart(uint32_t baud)
{
    const esp_err_t err = gnss_uart_open(TXPin, RXPin, baud);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Unable to open GNSS UART at %lu baud: %s",
                 static_cast<unsigned long>(baud), esp_err_to_name(err));
        return false;
    }
    s_gnss.reset();
    s_gnss_time_solution = {};
    return true;
}

bool read_gnss_uart_byte(uint8_t *value, bool *has_data)
{
    size_t count = 0;
    const esp_err_t err = gnss_uart_read(value, 1, 0, &count);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Unable to read GNSS UART: %s", esp_err_to_name(err));
        return false;
    }
    *has_data = count == 1;
    return true;
}

// The following flag for National Marine Electronics Association (NEMA) fallback doesn't determine if it is allowed or not
// rather the program sets it to true if it is required (due to an older / ubox noncompliant hardware gnss module being used)

std::atomic<bool> s_use_nmea_fallback{false};

bool s_gnss_is_max_m10s = false;

uint32_t s_gnss_target_baud = 0;

struct gnss_probe_result_t
{
    bool saw_data = false;
    bool saw_valid_protocol_traffic = false;
    bool transport_error = false;
    size_t bytes_seen = 0;
};

bool wait_for_gnss_pvt(uint16_t timeout_ms)
{
    const gnss::Status result = s_gnss.next_pvt(s_gnss_time_solution, timeout_ms);
    if (result != gnss::Status::ok)
        TIMING_LOGW(TAG, "GNSS NAV-PVT acquisition failed: %s", gnss::status_name(result));
    return result == gnss::Status::ok;
}

bool publish_leap_information(int64_t utc, bool second_60,
                                     const timescale::LeapSeconds &observed,
                                     int16_t reported_offset)
{
    const int64_t now_us = esp_timer_get_time();
    const auto previous = s_leap_state.read();
    timescale::LeapSeconds selected{};
    bool qualified = timescale::select_leap_seconds(utc, now_us, previous, observed, selected);
    const bool near_event = selected.change != 0 && utc >= selected.event_utc - 2 &&
                            utc <= selected.event_utc + 2 &&
                            (reported_offset == selected.offset ||
                             reported_offset == selected.offset + selected.change);
    if (reported_offset != 0 && reported_offset != timescale::offset_at_utc(selected, utc) && !near_event)
    {
        selected = {false, reported_offset, 0, 0, now_us};
        qualified = false;
    }
    int64_t old_tai = 0, new_tai = 0;
    if (!qualified || !selected.from_utc(utc, second_60, new_tai))
    {
        TIMING_LOGW(TAG, "UTC/TAI policy unavailable, conflicting, or incompatible with the GNSS label; service unqualified.");
        selected.valid = false;
        s_leap_state.publish(selected);
        s_timescale_requalification_required.store(true, std::memory_order_release);
        return false;
    }
    if (!previous.valid || !previous.from_utc(utc, second_60, old_tai) || old_tai != new_tai)
        s_timescale_requalification_required.store(true, std::memory_order_release);
    if (!previous.valid || previous.source != selected.source)
        TIMING_LOGI(TAG, "UTC/TAI source: %s; TAI-UTC=%d seconds.",
                    selected.source == timescale::LeapSource::Gnss ? "GNSS NAV-TIMELS" : selected.source == timescale::LeapSource::Bulletin ? "embedded IANA bulletin"
                                                                                                                                            : "CGPM continuous UTC",
                    static_cast<int>(selected.utc_offset(new_tai)));
    s_leap_state.publish(selected);
    return true;
}

bool refresh_leap_information(const gnss::TimeSolution &input)
{
    const gnss::TimeSolution pvt = input;
    static int64_t last_attempt_us = -30000000LL;
    const int64_t now_us = esp_timer_get_time();
    const bool pvt_valid = pvt.date_valid && pvt.time_valid &&
                           pvt.fully_resolved && pvt.year > 2025 &&
                           pvt.month >= 1 && pvt.month <= 12 && pvt.day >= 1 && pvt.day <= 31 &&
                           pvt.hour <= 23 && pvt.minute <= 59 && pvt.second <= 60;
    if (!pvt_valid)
    {
        TIMING_LOGW(TAG, "GNSS UTC label is invalid or unresolved; no leap-policy qualification.");
        return false;
    }
    const int64_t utc = epoch_from_utc(pvt.year, pvt.month, pvt.day, pvt.hour, pvt.minute, pvt.second);
    if (now_us - last_attempt_us < 30000000LL)
        return publish_leap_information(utc, pvt.second == 60);
    last_attempt_us = now_us;

    gnss::LeapInformation data{};
    const gnss::Status leap_result = s_gnss.leap_information(data, 1500);
    if (leap_result != gnss::Status::ok)
    {
        TIMING_LOGW(TAG, "GNSS NAV-TIMELS unavailable (%s); checking cached data and authoritative UTC policy.",
                    gnss::status_name(leap_result));
        return publish_leap_information(utc, pvt.second == 60);
    }
    timescale::LeapSeconds decoded{};
    if (!timescale::decode_leap_seconds(data.version, data.valid, data.current_source,
                                        data.change_source, data.current_leap_seconds, data.leap_change,
                                        data.time_to_event, data.itow, pvt.itow,
                                        utc,
                                        pvt.second == 60, now_us, s_leap_state.read(), decoded))
    {
        decoded = {};
        TIMING_LOGW(TAG, "GNSS NAV-TIMELS incomplete or invalid; checking authoritative fallback.");
    }
    const int16_t reported_offset = data.version == 0 && (data.valid & 1U) != 0 &&
                                            timescale::live_leap_source(data.current_source) &&
                                            data.current_leap_seconds >= 0 && data.current_leap_seconds <= 100
                                        ? static_cast<int16_t>(data.current_leap_seconds + 19)
                                        : 0;
    return publish_leap_information(utc, pvt.second == 60, decoded, reported_offset);
}

bool current_gnss_timing_is_valid()
{
    if (s_use_nmea_fallback)
    {
        nmea_rmc_time_t nmea_time{};
        return wait_for_nmea_rmc_time(&nmea_time, 1200UL) &&
               publish_leap_information(epoch_from_utc(nmea_time.year, nmea_time.month, nmea_time.day,
                                                       nmea_time.hour, nmea_time.minute, nmea_time.second),
                                        nmea_time.second == 60);
    }

    // Get the latest Position/Velocity/Time solution and fill all global variables
    static constexpr uint16_t status_query_timeout_ms = 1500;
    if (!wait_for_gnss_pvt(status_query_timeout_ms))
    {
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "getPVT failed");
        }
        return false;
    };

    const gnss::TimeSolution pvt = s_gnss_time_solution;
    const uint8_t fix_type = pvt.fix_type;
    if (mqttEnabled)
    {
        mqtt_note_satellite_count(pvt.satellites);
    }
    else
    {
        if (webui::collecting_status())
            s_webui_satellite_count.store(pvt.satellites, std::memory_order_relaxed);
    }
    const bool gnss_fix_ok = pvt.fix_ok;
    const bool date_valid = pvt.date_valid;
    const bool time_valid = pvt.time_valid;

    if (debugEnabled)
    {

        if (fix_type < 3)
            ESP_LOGW(TAG, "GNSS fix type - %s", fix_type == 0 ? "No fix" : fix_type == 1 ? "Dead reckoning only"
                                                                                         : "2D-fix");

        if (!gnss_fix_ok)
            ESP_LOGW(TAG, "GNSS fix is not ok");

        if (!date_valid)
            ESP_LOGW(TAG, "GNSS date is invalid");

        if (!time_valid)
            ESP_LOGW(TAG, "GNSS time is invalid");
    }

    const bool leap_valid = refresh_leap_information(pvt);
    return (fix_type > 2) && gnss_fix_ok && date_valid && time_valid && pvt.fully_resolved && leap_valid;
}

static gnss_probe_result_t probe_gnss_uart(uint32_t baud);

static gnss_probe_result_t probe_gnss_uart(uint32_t baud)
{
    static constexpr uint16_t gnssProbeListenTimeMs = 1500;
    static constexpr uint16_t max_ubx_payload_length = 1024;
    gnss_probe_result_t result{};
    uint8_t nmea_header_length = 0;
    uint8_t ubx_state = 0;
    uint16_t ubx_payload_length = 0;
    uint16_t ubx_payload_received = 0;
    uint8_t ubx_checksum_a = 0;
    uint8_t ubx_checksum_b = 0;
    uint8_t ubx_received_checksum_a = 0;

    if (!reopen_gnss_uart(baud))
    {
        result.transport_error = true;
        return result;
    }
    vTaskDelay(pdMS_TO_TICKS(150));

    uint32_t start_ms = uptime_ms();
    while ((uptime_ms() - start_ms) < gnssProbeListenTimeMs)
    {
        for (;;)
        {
            uint8_t byte = 0;
            bool has_data = false;
            if (!read_gnss_uart_byte(&byte, &has_data))
            {
                result.transport_error = true;
                return result;
            }
            if (!has_data)
                break;

            result.saw_data = true;
            result.bytes_seen++;

            if (nmea_header_length == 0)
                nmea_header_length = byte == '$' ? 1 : 0;
            else if (nmea_header_length == 1)
                nmea_header_length = byte == 'G' ? 2 : (byte == '$' ? 1 : 0);
            else if (byte >= 'A' && byte <= 'Z')
            {
                nmea_header_length++;
                if (nmea_header_length == 6)
                    result.saw_valid_protocol_traffic = true;
            }
            else
                nmea_header_length = byte == '$' ? 1 : 0;

            switch (ubx_state)
            {
            case 0:
                ubx_state = byte == 0xB5 ? 1 : 0;
                break;
            case 1:
                ubx_state = byte == 0x62 ? 2 : (byte == 0xB5 ? 1 : 0);
                break;
            case 2:
            case 3:
            case 4:
            case 5:
                if (ubx_state == 2)
                {
                    ubx_checksum_a = byte;
                    ubx_checksum_b = byte;
                }
                else
                {
                    ubx_checksum_a += byte;
                    ubx_checksum_b += ubx_checksum_a;
                }

                if (ubx_state == 4)
                    ubx_payload_length = byte;
                else if (ubx_state == 5)
                {
                    ubx_payload_length |= static_cast<uint16_t>(byte) << 8;
                    ubx_payload_received = 0;
                    ubx_state = ubx_payload_length == 0 ? 7 : (ubx_payload_length <= max_ubx_payload_length ? 6 : 0);
                    break;
                }
                ubx_state++;
                break;
            case 6:
                ubx_checksum_a += byte;
                ubx_checksum_b += ubx_checksum_a;
                if (++ubx_payload_received >= ubx_payload_length)
                    ubx_state = 7;
                break;
            case 7:
                ubx_received_checksum_a = byte;
                ubx_state = 8;
                break;
            default:
                if (ubx_received_checksum_a == ubx_checksum_a && byte == ubx_checksum_b)
                    result.saw_valid_protocol_traffic = true;
                ubx_state = byte == 0xB5 ? 1 : 0;
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return result;
}

static bool try_gnss_begin(uint32_t baud, bool assume_success, bool *saw_serial_data)
{

    static constexpr uint16_t gnssBeginMaxWaitMs = 2500;

    gnss_probe_result_t probe_result = probe_gnss_uart(baud);
    if (probe_result.transport_error)
        return false;
    if (probe_result.saw_data && saw_serial_data != nullptr)
        *saw_serial_data = true;

    if (debugEnabled)
    {
        ESP_LOGI(TAG,
                 "GNSS probe at %lu baud: %u bytes seen, valid protocol traffic=%s",
                 static_cast<unsigned long>(baud),
                 static_cast<unsigned int>(probe_result.bytes_seen),
                 probe_result.saw_valid_protocol_traffic ? "yes" : "no");
    }

    if (!reopen_gnss_uart(baud))
        return false;
    vTaskDelay(pdMS_TO_TICKS(150));

    const gnss::Status begin_result = s_gnss.probe(gnssBeginMaxWaitMs);
    if (begin_result == gnss::Status::transport_error)
    {
        ESP_LOGE(TAG, "GNSS UART probe failed: %s", gnss::status_name(begin_result));
        return false;
    }
    const bool communication_confirmed = begin_result == gnss::Status::ok ||
                                         (assume_success && probe_result.saw_valid_protocol_traffic);
    if (debugEnabled)
    {
        ESP_LOGI(TAG,
                 "GNSS begin at %lu baud with assume_success=%s -> %s",
                 static_cast<unsigned long>(baud),
                 assume_success ? "true" : "false",
                 communication_confirmed ? "success" : "failed");
    }

    return communication_confirmed;
}

bool confirm_saved_gnss_baud_rate(uint32_t baud)
{
    bool saw_serial_data = false;

    s_detected_gnss_baud = 0;
    s_gnss_required_assume_success = false;

    for (int attempt = 0; attempt < 2; ++attempt)
    {
        bool begin_without_assume = try_gnss_begin(baud, false, &saw_serial_data);
        bool begin_with_assume = false;
        if (!begin_without_assume)
            begin_with_assume = try_gnss_begin(baud, true, &saw_serial_data);

        if (begin_without_assume || begin_with_assume)
        {
            s_detected_gnss_baud = baud;
            s_gnss_required_assume_success = begin_with_assume;
            return true;
        }
    }

    return false;
}

bool find_initial_gnss_baud_rate(int max_attempts, gnss_identity_t *working_baud_identity)
{
    std::vector<uint32_t> candidate_baud_rates;
    build_candidate_baud_rates(candidate_baud_rates);

    bool saw_any_serial_data = false;
    s_detected_gnss_baud = 0;
    s_gnss_required_assume_success = false;

    for (int attempt = 0; attempt < max_attempts; ++attempt)
    {
        if (debugEnabled)
        {
            ESP_LOGI(TAG, "GNSS initial-baud discovery attempt %d of %d", attempt + 1, max_attempts);
        }
        for (uint32_t candidate_baud : candidate_baud_rates)
        {
            bool begin_without_assume = try_gnss_begin(candidate_baud, false, &saw_any_serial_data);
            bool begin_with_assume = false;
            if (!begin_without_assume)
                begin_with_assume = try_gnss_begin(candidate_baud, true, &saw_any_serial_data);

            if (begin_without_assume || begin_with_assume)
            {
                s_detected_gnss_baud = candidate_baud;
                s_gnss_required_assume_success = begin_with_assume;
                if (working_baud_identity != nullptr)
                    *working_baud_identity = query_gnss_identity();
                return true;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    return false;
}

bool change_gnss_baud_rate(uint32_t from_baud, uint32_t to_baud)
{
    if (from_baud == to_baud)
        return confirm_saved_gnss_baud_rate(to_baud);

    if (debugEnabled)
    {
        ESP_LOGI(TAG,
                 "GNSS responded at %lu baud. Attempting to switch to %lu baud.",
                 static_cast<unsigned long>(from_baud),
                 static_cast<unsigned long>(to_baud));
    }

    const gnss::Status baud_result = s_gnss.set_uart1_baud(to_baud, 250);
    if (baud_result == gnss::Status::transport_error)
        ESP_LOGE(TAG, "GNSS baud-change transport failed: %s", gnss::status_name(baud_result));
    vTaskDelay(pdMS_TO_TICKS(200));
    if (!confirm_saved_gnss_baud_rate(to_baud))
        return false;

    if (debugEnabled)
    {
        if (baud_result != gnss::Status::ok)
            ESP_LOGI(TAG, "While the GNSS baud-rate change command to %lu was not acknowledged, the reconnect succeeded at the new baud.", static_cast<unsigned long>(to_baud));
    }
    return true;
}

bool set_gnss_baud_rate(int max_attempts, gnss_identity_t *working_baud_identity, uint32_t *initial_baud)
{

    std::vector<uint32_t> candidate_baud_rates;
    build_candidate_baud_rates(candidate_baud_rates);

    bool saw_any_serial_data = false;
    s_detected_gnss_baud = 0;
    s_gnss_required_assume_success = false;

    char baud_line[lcdColumns + 1];

    for (int attempt = 0; attempt < max_attempts; ++attempt)
    {
        if (debugEnabled)
        {
            ESP_LOGI(TAG, "GNSS initialization attempt %d of %d", attempt + 1, max_attempts);
        }

        for (uint32_t candidate_baud : candidate_baud_rates)
        {

            char dots[10] = "";
            for (int i = 0; i < (attempt % 4); i++)
                strcat(dots, ".");

            snprintf(baud_line, sizeof(baud_line), "Baud: %lu %s", static_cast<unsigned long>(candidate_baud), dots);
            display_line(2, baud_line);

            bool begin_without_assume = try_gnss_begin(candidate_baud, false, &saw_any_serial_data);
            bool begin_with_assume = false;
            if (!begin_without_assume)
                begin_with_assume = try_gnss_begin(candidate_baud, true, &saw_any_serial_data);

            if (begin_without_assume || begin_with_assume)
            {
                s_detected_gnss_baud = candidate_baud;
                s_gnss_required_assume_success = begin_with_assume;
                if (initial_baud != nullptr)
                    *initial_baud = candidate_baud;

                if (working_baud_identity != nullptr)
                    *working_baud_identity = query_gnss_identity();

                uint32_t highest_working_baud = candidate_baud;
                bool receiver_reachable = true;
                for (uint32_t higher_baud : candidate_baud_rates)
                {
                    if (higher_baud <= highest_working_baud)
                        continue;

                    if (debugEnabled)
                    {
                        ESP_LOGI(TAG,
                                 "GNSS responded at %lu baud. Attempting to switch to %lu baud.",
                                 static_cast<unsigned long>(highest_working_baud),
                                 static_cast<unsigned long>(higher_baud));
                    }

                    const gnss::Status baud_result = s_gnss.set_uart1_baud(higher_baud, 250);
                    if (baud_result == gnss::Status::transport_error)
                        ESP_LOGE(TAG, "GNSS baud-change transport failed: %s", gnss::status_name(baud_result));
                    vTaskDelay(pdMS_TO_TICKS(200));

                    if (confirm_saved_gnss_baud_rate(higher_baud))
                    {
                        highest_working_baud = higher_baud;
                        if (debugEnabled)
                        {
                            if (baud_result != gnss::Status::ok)
                                ESP_LOGI(TAG, "While the GNSS baud-rate change command to %lu was not acknowledged, the reconnect succeeded at the new baud.", static_cast<unsigned long>(higher_baud));
                        }
                        continue;
                    }

                    if (!confirm_saved_gnss_baud_rate(highest_working_baud))
                    {
                        receiver_reachable = false;
                        break;
                    }
                }

                if (!receiver_reachable)
                    continue;

                s_detected_gnss_baud = highest_working_baud;

                if (debugEnabled)
                {
                    if (s_gnss_required_assume_success)
                    {
                        ESP_LOGW(TAG,
                                 "GNSS communication was established only with assume_success=true at %lu baud. The attached module may have limited u-blox compatibility.",
                                 static_cast<unsigned long>(s_detected_gnss_baud));
                    };

                    ESP_LOGI(TAG, "GNSS initialization will continue at %lu baud.", static_cast<unsigned long>(s_detected_gnss_baud));
                }
                return true;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    if (debugEnabled)
    {
        if (saw_any_serial_data)
            ESP_LOGW(TAG, "GNSS serial data was detected, but the native u-blox receiver could not initialize the module. The module may be an older NEO-6/7/M8 variant.");
        else
            ESP_LOGW(TAG, "No GNSS serial data was detected on GPIO%d/GPIO%d at any tested baud rate. Check power, TX/RX wiring, and signal levels.", RXPin, TXPin);
    }

    return false;
}

bool configure_gnss_outputs(bool *uart1_output_set_result)
{
    gnss::Status i2c_result = gnss::Status::ok;
    gnss::Status uart2_result = gnss::Status::ok;
    gnss::Status i2c_rtcm_result = gnss::Status::ok;
    gnss::Status uart2_rtcm_result = gnss::Status::ok;
    if (ubloxCompliantGnssReceiverEnabled)
    {
        i2c_result = s_gnss.configure_output(gnss::OutputPort::i2c, false, false, &i2c_rtcm_result, 1500);
        uart2_result = s_gnss.configure_output(gnss::OutputPort::uart2, false, false, &uart2_rtcm_result, 1500);
    }

    gnss::Status uart1_rtcm_result = gnss::Status::ok;

    gnss::Status uart1_result = gnss::Status::ok;
    bool uart1_output_set = false;
    if (ubloxCompliantGnssReceiverEnabled)
    {
        uart1_result = s_gnss.configure_output(gnss::OutputPort::uart1, true, true, &uart1_rtcm_result, 1500);
        uart1_output_set = uart1_result == gnss::Status::ok;
    }
    else
    {
        uart1_result = s_gnss.configure_legacy_nmea(webui::is_enabled(), 3000);
        TIMING_LOGI(TAG, "GNSS legacy NMEA output configuration: %s", gnss::status_name(uart1_result));
    }

    if (i2c_result == gnss::Status::transport_error || uart2_result == gnss::Status::transport_error ||
        uart1_result == gnss::Status::transport_error)
        ESP_LOGE(TAG, "GNSS UART transport failed during receiver output configuration");
    TIMING_LOGI(TAG, "GNSS RTCM output disable: I2C=%s, UART1=%s, UART2=%s",
                gnss::status_name(i2c_rtcm_result), gnss::status_name(uart1_rtcm_result),
                gnss::status_name(uart2_rtcm_result));
    bool timing_output_set = uart1_output_set;
    if (ubloxCompliantGnssReceiverEnabled)
    {
        const gnss::Status auto_result = uart1_output_set ? s_gnss.enable_automatic_pvt(1500) : uart1_result;
        const bool auto_pvt_set = auto_result == gnss::Status::ok;
        if (auto_result == gnss::Status::transport_error)
            ESP_LOGE(TAG, "GNSS UART transport failed while enabling automatic NAV-PVT");
        timing_output_set = uart1_output_set && auto_pvt_set;
        if (auto_pvt_set)
            TIMING_LOGI(TAG, "GNSS timing: automatic NAV-PVT enabled on UART1 (RAM only).");
        else
            TIMING_LOGW(TAG, "GNSS automatic NAV-PVT configuration failed; NMEA fallback is required.");
    }

    if (uart1_output_set_result != nullptr)
        *uart1_output_set_result = timing_output_set;

    if (debugEnabled)
    {
        const bool i2c_output_disabled = i2c_result == gnss::Status::ok;
        const bool uart2_output_disabled = uart2_result == gnss::Status::ok;
        ESP_LOGI(TAG,
                 "GNSS port config results: I2C off=%s, UART1 UBX=%s, UART2 off=%s",
                 i2c_output_disabled ? "ok" : "failed",
                 uart1_output_set ? "ok" : "failed",
                 uart2_output_disabled ? "ok" : "failed");

        if (!uart2_output_disabled)
            ESP_LOGI(TAG, "UART2 output disable is not supported by this module/firmware. Continuing with UART1 configuration.");

        if (!i2c_output_disabled)
            ESP_LOGI(TAG, "I2C output disable did not succeed. This is non-fatal for UART1 operation.");
    }

    return timing_output_set;
}

void enable_webui_satellite_diagnostics()
{
    if (s_use_nmea_fallback || !webui::is_enabled())
        return;

    // At 8N1, reserve most of the PPS-to-label window for existing timing output.
    // Slower links can still display reports their receiver is already sending.
    constexpr uint32_t max_satellite_wire_time_ms = 300;
    if (gnss::Receiver::MAX_NAV_SAT_FRAME_SIZE * 10000U > s_detected_gnss_baud * max_satellite_wire_time_ms)
    {
        TIMING_LOGW(TAG, "Automatic NAV-SAT output not requested: GNSS link is too slow for the maximum report");
        return;
    }

    const gnss::Status result = s_gnss.enable_automatic_satellite_reports(1500);
    if (result == gnss::Status::ok)
        s_webui_satellite_details_enabled.store(true, std::memory_order_release);
    else
        TIMING_LOGW(TAG, "Automatic NAV-SAT output unavailable (%s); continuing timing service",
                    gnss::status_name(result));
}

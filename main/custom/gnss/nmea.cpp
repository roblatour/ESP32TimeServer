// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// NMEA sentence parsing (RMC time and GSV satellites).
#include "custom/gnss/nmea.h"
#include "custom/app/webui_bridge.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_service.h"
#include "custom/mqtt/mqtt_service.h"
#include <algorithm>
#include "custom/webui/webui.h"
#include "esp_timer.h"

[[maybe_unused]] const char *fix_type_to_text(uint8_t fix_type)
{
    switch (fix_type)
    {
    case 1:
        return "Dead reckoning";
    case 2:
        return "2D";
    case 3:
        return "3D";
    case 4:
        return "GNSS + Dead reckoning";
    case 5:
        return "Date and time";
    default:
        return "No fix";
    }
}

static bool is_digit_char(char c)
{
    return c >= '0' && c <= '9';
}

static bool parse_two_digits(const char *text, int &value)
{
    if (text == nullptr || !is_digit_char(text[0]) || !is_digit_char(text[1]))
        return false;

    value = (text[0] - '0') * 10 + (text[1] - '0');
    return true;
}

static bool get_nmea_field(const char *sentence, int field_index, char *output, size_t output_size)
{
    if (sentence == nullptr || output == nullptr || output_size == 0 || field_index < 0)
        return false;

    const char *cursor = sentence;
    if (*cursor == '$')
        cursor++;

    int current_field = 0;
    const char *field_start = cursor;

    while (true)
    {
        char current = *cursor;
        bool is_delimiter = (current == ',') || (current == '*') || (current == '\0') || (current == '\r') || (current == '\n');

        if (is_delimiter)
        {
            if (current_field == field_index)
            {
                size_t length = static_cast<size_t>(cursor - field_start);
                if (length >= output_size)
                    length = output_size - 1;

                memcpy(output, field_start, length);
                output[length] = '\0';
                return true;
            }

            if (current != ',')
                break;

            current_field++;
            cursor++;
            field_start = cursor;
            continue;
        }

        cursor++;
    }

    output[0] = '\0';
    return false;
}

static bool parse_nmea_rmc_sentence(const char *sentence, nmea_rmc_time_t *time_data)
{
    if (sentence == nullptr || time_data == nullptr)
        return false;

    char sentence_type[16] = "";
    if (!get_nmea_field(sentence, 0, sentence_type, sizeof(sentence_type)))
        return false;

    size_t sentence_type_len = strlen(sentence_type);
    if (sentence_type_len < 3 || strcmp(sentence_type + sentence_type_len - 3, "RMC") != 0)
        return false;

    char status_field[4] = "";
    if (!get_nmea_field(sentence, 2, status_field, sizeof(status_field)))
        return false;

    if (status_field[0] != 'A')
        return false;

    char time_field[16] = "";
    char date_field[16] = "";
    if (!get_nmea_field(sentence, 1, time_field, sizeof(time_field)) || !get_nmea_field(sentence, 9, date_field, sizeof(date_field)))
        return false;

    if (strlen(time_field) < 6 || strlen(date_field) < 6)
        return false;

    int hour = 0;
    int minute = 0;
    int second = 0;
    int day = 0;
    int month = 0;
    int year_two_digit = 0;

    if (!parse_two_digits(time_field + 0, hour) ||
        !parse_two_digits(time_field + 2, minute) ||
        !parse_two_digits(time_field + 4, second) ||
        !parse_two_digits(date_field + 0, day) ||
        !parse_two_digits(date_field + 2, month) ||
        !parse_two_digits(date_field + 4, year_two_digit))
    {
        return false;
    }

    int year = 2000 + year_two_digit;

    if (year <= 2022 || month < 1 || month > 12 || day < 1 || day > 31 || hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 60)
        return false;

    time_data->year = year;
    time_data->month = month;
    time_data->day = day;
    time_data->hour = hour;
    time_data->minute = minute;
    time_data->second = second;
    return true;
}

static constexpr size_t NMEA_GSV_GROUP_LIMIT = 8;

static constexpr uint32_t NMEA_GSV_GROUP_EXPIRY_MS = 10000UL;

struct nmea_gsv_group_t
{
    char talker[3] = "";
    char signal_id[4] = "";
    uint8_t message_count = 0;
    uint8_t next_message_number = 0;
    uint8_t satellites_in_view = 0;
    uint32_t last_updated_ms = 0;
    bool published = false;
    bool details_in_progress = false;
    bool details_complete = false;
    uint8_t details_count = 0;
    uint32_t details_updated_ms = 0;
    gnss::SatelliteRecord pending_details[gnss::satellite_snapshot_capacity]{};
    gnss::SatelliteRecord completed_details[gnss::satellite_snapshot_capacity]{};
};

static nmea_gsv_group_t s_nmea_gsv_groups[NMEA_GSV_GROUP_LIMIT]{};

gnss::SatelliteSnapshotPublisher s_nmea_satellite_snapshots;

static bool is_nmea_checksum_valid(const char *sentence)
{
    if (sentence == nullptr || sentence[0] != '$')
        return false;

    const char *checksum_marker = strrchr(sentence, '*');
    if (checksum_marker == nullptr || checksum_marker[1] == '\0' || checksum_marker[2] == '\0' || checksum_marker[3] != '\0')
        return false;

    for (int i = 1; i <= 2; ++i)
    {
        const char ch = checksum_marker[i];
        if (!is_digit_char(ch) && !(ch >= 'A' && ch <= 'F') && !(ch >= 'a' && ch <= 'f'))
            return false;
    }

    unsigned int expected_checksum = 0;
    if (sscanf(checksum_marker + 1, "%2X", &expected_checksum) != 1)
        return false;

    uint8_t actual_checksum = 0;
    for (const char *cursor = sentence + 1; cursor < checksum_marker; ++cursor)
        actual_checksum ^= static_cast<uint8_t>(*cursor);

    return actual_checksum == expected_checksum;
}

static bool parse_nmea_uint8_field(const char *sentence, int field_index, uint8_t *value)
{
    if (value == nullptr)
        return false;

    char field[5] = "";
    if (!get_nmea_field(sentence, field_index, field, sizeof(field)) || field[0] == '\0')
        return false;

    unsigned int parsed_value = 0;
    if (sscanf(field, "%u", &parsed_value) != 1 || parsed_value > UINT8_MAX)
        return false;

    for (const char *cursor = field; *cursor != '\0'; ++cursor)
    {
        if (!is_digit_char(*cursor))
            return false;
    }

    *value = static_cast<uint8_t>(parsed_value);
    return true;
}

static void publish_nmea_gsv_satellite_count(uint32_t now_ms)
{
    if (ubloxCompliantGnssReceiverEnabled)
        return;
    if (!mqttEnabled)
    {
        if (!webui::collecting_status())
            return;
    }
    bool has_constellation_specific_group = false;
    bool has_reportable_group = false;
    for (const nmea_gsv_group_t &group : s_nmea_gsv_groups)
    {
        if (!group.published || (now_ms - group.last_updated_ms) > NMEA_GSV_GROUP_EXPIRY_MS)
            continue;

        has_reportable_group = true;
        if (strcmp(group.talker, "GN") != 0)
        {
            has_constellation_specific_group = true;
            break;
        }
    }

    if (!has_reportable_group)
        return;

    uint16_t total_satellites = 0;
    for (const nmea_gsv_group_t &group : s_nmea_gsv_groups)
    {
        if (group.published && (now_ms - group.last_updated_ms) <= NMEA_GSV_GROUP_EXPIRY_MS &&
            (!has_constellation_specific_group || strcmp(group.talker, "GN") != 0))
            total_satellites += group.satellites_in_view;
    }
    if (mqttEnabled)
    {
        mqtt_note_satellite_count(static_cast<uint8_t>(std::min<uint16_t>(total_satellites, UINT8_MAX)));
    }
    else
    {
        s_webui_satellite_count.store(std::min<uint16_t>(total_satellites, UINT8_MAX), std::memory_order_relaxed);
    }
}

static void expire_nmea_gsv_groups(uint32_t now_ms)
{
    bool group_expired = false;
    for (nmea_gsv_group_t &group : s_nmea_gsv_groups)
    {
        if (group.talker[0] != '\0' && (now_ms - group.last_updated_ms) > NMEA_GSV_GROUP_EXPIRY_MS)
        {
            group.talker[0] = '\0';
            group.published = false;
            group.details_in_progress = false;
            group.details_complete = false;
            group_expired = true;
        }
    }

    if (group_expired)
        publish_nmea_gsv_satellite_count(now_ms);
}

static uint8_t nmea_gsv_constellation(const char *talker, uint16_t satellite_id)
{
    if (strcmp(talker, "GA") == 0)
        return 2;
    if (strcmp(talker, "GB") == 0 || strcmp(talker, "BD") == 0)
        return 3;
    if (strcmp(talker, "GQ") == 0 || strcmp(talker, "QZ") == 0)
        return 5;
    if (strcmp(talker, "GL") == 0)
        return 6;
    if (strcmp(talker, "GI") == 0)
        return 7;

    const bool mixed = strcmp(talker, "GN") == 0;
    if (!mixed && strcmp(talker, "GP") != 0)
        return gnss::unknown_constellation;
    if ((satellite_id >= 33 && satellite_id <= 64) || (satellite_id >= 120 && satellite_id <= 158))
        return 1;
    if (satellite_id <= 32)
        return 0;
    if (mixed && satellite_id >= 65 && satellite_id <= 96)
        return 6;
    if (satellite_id >= 193 && satellite_id <= 200)
        return 5;
    if (mixed && ((satellite_id >= 203 && satellite_id <= 237) ||
                  (satellite_id >= 401 && satellite_id <= 437)))
        return 3;
    if (mixed && satellite_id >= 301 && satellite_id <= 336)
        return 2;
    return gnss::unknown_constellation;
}

static bool read_nmea_gsv_number(const char *sentence, int field_index, int minimum, int maximum, int &value)
{
    char field[7]{};
    if (!get_nmea_field(sentence, field_index, field, sizeof(field)))
        return false;
    if (field[0] == '\0')
        return true;

    const bool negative = field[0] == '-';
    const char *cursor = field + (negative ? 1 : 0);
    if (*cursor == '\0')
        return false;
    int number = 0;
    for (; *cursor != '\0'; ++cursor)
    {
        if (!is_digit_char(*cursor))
            return false;
        number = 10 * number + (*cursor - '0');
    }
    number = negative ? -number : number;
    if (number < minimum || number > maximum)
        return false;
    value = number;
    return true;
}

static void publish_nmea_gsv_details(uint32_t now_ms)
{
    static uint32_t generation = 0;
    gnss::SatelliteSnapshot snapshot{};
    for (const nmea_gsv_group_t &group : s_nmea_gsv_groups)
    {
        if (!group.details_complete || (now_ms - group.details_updated_ms) > NMEA_GSV_GROUP_EXPIRY_MS)
            continue;
        snapshot.truncated |= group.details_count > gnss::satellite_snapshot_capacity;
        for (size_t i = 0; i < std::min<size_t>(group.details_count, gnss::satellite_snapshot_capacity); ++i)
        {
            const auto &record = group.completed_details[i];
            size_t index = 0;
            while (index < snapshot.count &&
                   (snapshot.satellites[index].constellation != record.constellation ||
                    snapshot.satellites[index].satellite_id != record.satellite_id))
                ++index;
            if (index == snapshot.count)
            {
                if (index == gnss::satellite_snapshot_capacity)
                {
                    snapshot.truncated = true;
                    continue;
                }
                snapshot.satellites[snapshot.count++] = record;
                continue;
            }
            auto &existing = snapshot.satellites[index];
            existing.cno_dbhz = std::max(existing.cno_dbhz, record.cno_dbhz);
            if (existing.elevation_deg == INT8_MAX)
                existing.elevation_deg = record.elevation_deg;
            if (existing.azimuth_deg == INT16_MAX)
                existing.azimuth_deg = record.azimuth_deg;
        }
    }
    snapshot.generation = generation + 1;
    snapshot.received_us = esp_timer_get_time();
    if (s_nmea_satellite_snapshots.publish(snapshot))
        generation = snapshot.generation;
}

static void collect_nmea_gsv_details(nmea_gsv_group_t &group, const char *sentence, uint8_t message_number,
                                     uint8_t satellites_in_view, unsigned satellite_offset,
                                     uint8_t satellites_in_message, uint32_t now_ms, bool collect)
{
    if (message_number == 1)
        group.details_in_progress = true;
    if (!collect || !group.details_in_progress ||
        (message_number != 1 && group.satellites_in_view != satellites_in_view))
    {
        group.details_in_progress = false;
        return;
    }

    for (unsigned i = 0; i < satellites_in_message && satellite_offset + i < gnss::satellite_snapshot_capacity; ++i)
    {
        const int field = 4 + static_cast<int>(i) * 4;
        int id = 0, cno = 0, elevation = INT8_MAX, azimuth = INT16_MAX;
        if (!read_nmea_gsv_number(sentence, field, 1, UINT16_MAX, id) || id == 0 ||
            !read_nmea_gsv_number(sentence, field + 1, -90, 90, elevation) ||
            !read_nmea_gsv_number(sentence, field + 2, 0, 360, azimuth) ||
            !read_nmea_gsv_number(sentence, field + 3, 0, UINT8_MAX, cno))
        {
            group.details_in_progress = false;
            return;
        }
        const auto satellite_id = static_cast<uint16_t>(id);
        group.pending_details[satellite_offset + i] = {
            nmea_gsv_constellation(group.talker, satellite_id), satellite_id, static_cast<uint8_t>(cno),
            static_cast<int8_t>(elevation), static_cast<int16_t>(azimuth)};
    }
    if (satellite_offset + satellites_in_message >= satellites_in_view)
    {
        std::copy_n(group.pending_details, std::min<size_t>(satellites_in_view, gnss::satellite_snapshot_capacity),
                    group.completed_details);
        group.details_count = satellites_in_view;
        group.details_updated_ms = now_ms;
        group.details_complete = true;
        group.details_in_progress = false;
        publish_nmea_gsv_details(now_ms);
    }
}

static void process_nmea_gsv_sentence(const char *sentence, bool collect_details)
{
    if (!is_nmea_checksum_valid(sentence))
        return;

    char sentence_type[16] = "";
    if (!get_nmea_field(sentence, 0, sentence_type, sizeof(sentence_type)) || strlen(sentence_type) != 5 ||
        strcmp(sentence_type + 2, "GSV") != 0)
        return;

    uint8_t message_count = 0;
    uint8_t message_number = 0;
    uint8_t satellites_in_view = 0;
    if (!parse_nmea_uint8_field(sentence, 1, &message_count) ||
        !parse_nmea_uint8_field(sentence, 2, &message_number) ||
        !parse_nmea_uint8_field(sentence, 3, &satellites_in_view) ||
        message_count == 0 || message_number == 0 || message_number > message_count)
        return;

    const uint16_t satellite_offset = static_cast<uint16_t>(message_number - 1) * 4U;
    const uint8_t satellites_in_message = satellites_in_view > satellite_offset
                                              ? std::min<uint8_t>(4, static_cast<uint8_t>(satellites_in_view - satellite_offset))
                                              : 0;
    char signal_id[4] = "";
    (void)get_nmea_field(sentence, 4 + satellites_in_message * 4, signal_id, sizeof(signal_id));

    const uint32_t now_ms = uptime_ms();
    expire_nmea_gsv_groups(now_ms);

    nmea_gsv_group_t *group = nullptr;
    nmea_gsv_group_t *available_group = nullptr;
    for (nmea_gsv_group_t &candidate : s_nmea_gsv_groups)
    {
        if (candidate.talker[0] == '\0')
        {
            available_group = &candidate;
            continue;
        }
        if (strncmp(candidate.talker, sentence_type, 2) == 0 && strcmp(candidate.signal_id, signal_id) == 0)
        {
            group = &candidate;
            break;
        }
    }

    if (group == nullptr && available_group != nullptr && message_number == 1)
    {
        group = available_group;
        snprintf(group->talker, sizeof(group->talker), "%.2s", sentence_type);
        snprintf(group->signal_id, sizeof(group->signal_id), "%s", signal_id);
    }

    if (group == nullptr || (message_number != 1 && (group->message_count != message_count || group->next_message_number != message_number)))
        return;

    const unsigned expected_messages = std::max(1U, (satellites_in_view + 3U) / 4U);
    collect_nmea_gsv_details(*group, sentence, message_number, satellites_in_view, satellite_offset,
                             satellites_in_message, now_ms, collect_details && message_count == expected_messages);
    group->message_count = message_count;
    group->next_message_number = static_cast<uint8_t>(message_number + 1);
    group->satellites_in_view = satellites_in_view;
    group->last_updated_ms = now_ms;
    group->published = message_number == message_count;

    if (group->published)
        publish_nmea_gsv_satellite_count(now_ms);
}

struct nmea_sentence_buffer_t
{
    enum class kind_t : uint8_t
    {
        header,
        rmc,
        gsv,
        ignored
    };
    char sentence[128]{};
    size_t length = 0;
    size_t wire_length = 0;
    unsigned field = 0;
    kind_t kind = kind_t::ignored;
    bool collecting = false;

    bool consume(char ch)
    {
        if (ch == '$')
        {
            sentence[0] = ch;
            sentence[1] = '\0';
            length = wire_length = 1;
            field = 0;
            kind = kind_t::header;
            collecting = true;
            return false;
        }
        if (!collecting)
            return false;
        if (ch == '\r' || ch == '\n')
        {
            collecting = false;
            sentence[length] = '\0';
            return true;
        }
        if (ch < 32 || ch > 126)
            return false;
        if (wire_length >= sizeof(sentence) - 1)
        {
            collecting = false;
            return false;
        }
        ++wire_length;
        if (kind == kind_t::header && ch == ',')
        {
            sentence[length] = '\0';
            const char *type = sentence + 1;
            const size_t type_length = strlen(type);
            if (type_length >= 3 && strcmp(type + type_length - 3, "RMC") == 0)
                kind = kind_t::rmc;
            else if (type_length == 5 && strcmp(type + 2, "GSV") == 0)
                kind = kind_t::gsv;
            else
                kind = kind_t::ignored;
        }
        if (kind == kind_t::ignored)
            return false;
        if (kind == kind_t::rmc)
        {
            if (ch == ',')
            {
                ++field;
                if (field > 9)
                    return false;
            }
            else if (ch == '*')
            {
                field = 10;
                return false;
            }
            else if (field != 0 && field != 1 && field != 2 && field != 9)
                return false;
        }
        sentence[length++] = ch;
        sentence[length] = '\0';
        return false;
    }
};

bool wait_for_nmea_rmc_time(nmea_rmc_time_t *time_data, uint32_t timeout_ms, bool collect_satellites)
{
    if (time_data == nullptr)
        return false;

    uint32_t start_ms = uptime_ms();
    nmea_sentence_buffer_t sentence{};
    const bool collect_details = collect_satellites && webui::is_enabled();
    if (!collect_details)
        for (auto &group : s_nmea_gsv_groups)
            group.details_in_progress = false;

    while ((uptime_ms() - start_ms) < timeout_ms)
    {
        for (;;)
        {
            uint8_t value = 0;
            bool has_data = false;
            if (!read_gnss_uart_byte(&value, &has_data))
                return false;
            if (!has_data)
                break;

            if (sentence.consume(static_cast<char>(value)))
            {
                if (sentence.kind == nmea_sentence_buffer_t::kind_t::gsv &&
                    (collect_details || !ubloxCompliantGnssReceiverEnabled))
                    process_nmea_gsv_sentence(sentence.sentence, collect_details);
                if (sentence.kind == nmea_sentence_buffer_t::kind_t::rmc &&
                    parse_nmea_rmc_sentence(sentence.sentence, time_data))
                    return true;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    return false;
}

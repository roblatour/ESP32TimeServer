// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "device_settings.h"
#include "key_settings.h"
#include "network_settings.h"
#include "secret_settings.h"
#include "timing_settings.h"
#include "webui.h"

namespace webui
{
    inline constexpr uint16_t live_features = feature_mqtt | feature_mqtt_client_reporting | feature_mqtt_memory_reporting |
                                              feature_mqtt_historical_reporting | feature_mqtt_distinguish_authenticated | feature_ote;

    // Values 0 and 1 are the original on-flash modes.
    enum WebuiMode : uint8_t { webui_disabled = 0, webui_enabled = 1, webui_external_switch = 2 };
    enum DistanceUnit : uint8_t { distance_km = 0, distance_miles = 1 };

    struct Settings
    {
        uint8_t enabled = webui_enabled;
        uint8_t dark = 0;
        uint8_t reference_numbers = 0;
        uint8_t refresh_seconds = 1;
        uint8_t ntp_count = 10;
        uint8_t history_count = 20;
        uint8_t satellite_distance_unit = distance_km;
        uint8_t automatic_timeout_minutes = 15;
        uint8_t rgb_led_module = 0;
        uint8_t certificate_slot = 0;
        uint8_t display_24_hour = 0;
        uint8_t display_padded_hour = 0;
        uint8_t display_time_zone = 0;
        uint8_t lcd_centre_display = 0;
        uint8_t lcd_show_date_before_time = 1;
        uint8_t http_enabled = 0;
        uint8_t https_enabled = 1;
        uint8_t login_required = 1;
        uint8_t http_bypass_confirmed = 0;
        uint8_t services = 0;
        uint8_t ip_mode = 0;
        uint8_t ntp_authentication_enabled = 0;
        uint8_t ntp_authentication_required = 0;
        uint16_t features = 0;
        std::array<char, 128> time_zone{'U', 'T', 'C', '0'};
        NetworkSettings network;
        KeySettings keys;
        TimingSettings timing;
        SecretSettings secrets;
        DeviceSettings device;

        bool operator==(const Settings &) const = default;

        bool differs_at_restart(const Settings &boot) const
        {
            return enabled != boot.enabled || ip_mode != boot.ip_mode || ((features ^ boot.features) & ~live_features) != 0 ||
                   network != boot.network ||
                   timing_differs_at_restart(timing, boot.timing) ||
                   rgb_led_module != boot.rgb_led_module ||
                   http_enabled != boot.http_enabled ||
                   https_enabled != boot.https_enabled || login_required != boot.login_required;
        }
    };

    inline bool valid_posix_time_zone(std::string_view value)
    {
        size_t cursor = 0;
        const auto number = [&](unsigned minimum, unsigned maximum)
        {
            unsigned parsed = 0;
            const size_t start = cursor;
            while (cursor < value.size() && value[cursor] >= '0' && value[cursor] <= '9')
            {
                parsed = parsed * 10 + static_cast<unsigned>(value[cursor++] - '0');
                if (parsed > maximum)
                    return false;
            }
            return cursor != start && parsed >= minimum;
        };
        const auto consume = [&](char c)
        {
            if (cursor == value.size() || value[cursor] != c)
                return false;
            ++cursor;
            return true;
        };
        const auto name = [&]
        {
            const bool quoted = consume('<');
            const size_t start = cursor;
            while (cursor < value.size())
            {
                const char c = value[cursor];
                if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                      (quoted && ((c >= '0' && c <= '9') || c == '+' || c == '-'))))
                    break;
                ++cursor;
            }
            return cursor - start >= 3 && (!quoted || consume('>'));
        };
        const auto clock = [&](unsigned max_hour)
        {
            if (!consume('-'))
                consume('+');
            if (!number(0, max_hour))
                return false;
            if (consume(':') && (!number(0, 59) || (consume(':') && !number(0, 59))))
                return false;
            return true;
        };
        const auto rule = [&]
        {
            if (consume('M'))
            {
                if (!number(1, 12) || !consume('.') || !number(1, 5) || !consume('.') || !number(0, 6))
                    return false;
            }
            else if (consume('J'))
            {
                if (!number(1, 365))
                    return false;
            }
            else if (!number(0, 365))
                return false;
            return !consume('/') || clock(167);
        };
        if (!name() || !clock(24))
            return false;
        if (cursor == value.size())
            return true;
        if (!name())
            return false;
        if (cursor < value.size() && value[cursor] != ',' && !clock(24))
            return false;
        if (cursor == value.size())
            return true;
        return consume(',') && rule() && consume(',') && rule() && cursor == value.size();
    }

    inline bool assign_time_zone(Settings &settings, std::string_view value)
    {
        if (value.empty() || value.size() >= settings.time_zone.size() || !valid_posix_time_zone(value))
            return false;
        for (unsigned char c : value)
            if (c < 0x21 || c > 0x7e)
                return false;
        settings.time_zone.fill('\0');
        std::memcpy(settings.time_zone.data(), value.data(), value.size());
        return true;
    }

    inline const char *validate_features(const Settings &settings)
    {
        if (settings.ip_mode == 7 && (settings.features & (feature_mqtt | feature_ote)) != 0)
            return "L2-only networking requires MQTT and OTE Updates to be disabled.";
        return nullptr;
    }

    inline const char *validate_services(const Settings &settings, uint8_t compiled, bool other_ip_service)
    {
        const uint8_t services = settings.services;
        const bool l2_only = settings.ip_mode == 7;
        const bool webui_ip = settings.enabled != webui_disabled && (settings.http_enabled || settings.https_enabled);
        if ((services & ~compiled) != 0)
            return "A requested time service is not compiled into this firmware.";
        if (l2_only && services != ptp_l2_service)
            return "L2-only networking requires PTP L2 and no IP time services.";
        if (!l2_only && services == ptp_l2_service && !other_ip_service && !webui_ip)
            return "PTP L2 without any IP service requires Layer 2 only networking.";
        return nullptr;
    }

    inline const char *validate_access(const Settings &settings, bool bootstrap, bool port_80_in_use, bool port_443_in_use)
    {
        if (settings.ip_mode == 7 && (settings.enabled != webui_disabled || settings.http_enabled || settings.https_enabled))
            return "Layer 2 only requires disabling the WebUI, HTTP and HTTPS in the same proposal.";
        if (settings.enabled != webui_disabled && !settings.http_enabled && !settings.https_enabled)
            return "Enable HTTP or HTTPS, or disable the WebUI.";
        if (!settings.login_required && bootstrap)
            return "Replace the default password before enabling login bypass.";
        if (!settings.login_required && settings.http_enabled && !settings.http_bypass_confirmed)
            return "HTTP with login bypass requires administrator confirmation.";
        if ((settings.http_enabled && port_80_in_use) || (settings.https_enabled && port_443_in_use))
            return "An enabled transport conflicts with the configured OTE port.";
        return nullptr;
    }

    struct Credential
    {
        std::array<uint8_t, 16> salt{};
        std::array<uint8_t, 32> hash{};
        uint8_t bootstrap = 1;
    };

    struct Record
    {
        Settings settings;
        Credential credential;
    };

    enum class DecodeResult
    {
        ok,
        corrupt,
        unsupported
    };

    // Identifiers are on-flash TLV IDs, not indexes into the displayed inventory. Never reuse a retired ID.
    // Blocks: 1-31 WebUI/access/display, 32-47 services/features/LED/NTP authentication, 48-63 network text,
    // 64-71 keys, 72-135 timing, 136-159 secrets, 160-191 device text and MQTT, 192-254 reserved.
    enum class Field : uint8_t
    {
        enabled = 1,
        dark = 2,
        refresh_seconds = 3,
        ntp_count = 4,
        certificate_slot = 5,
        display_24_hour = 6,
        display_padded_hour = 7,
        display_time_zone = 8,
        http_enabled = 9,
        https_enabled = 10,
        login_required = 11,
        http_bypass_confirmed = 12,
        automatic_timeout_minutes = 13,
        history_count = 14,
        reference_numbers = 15,
        // ID 16 is the time zone; 32-34 are services, IP mode and features.
        lcd_centre_display = 17,
        lcd_show_date_before_time = 18,
        satellite_distance_unit = 19,
        rgb_led_module = 35,
        ntp_authentication_enabled = 36,
        ntp_authentication_required = 37,
    };

    inline constexpr Field byte_fields[] = {
        Field::enabled, Field::dark, Field::refresh_seconds, Field::ntp_count, Field::certificate_slot,
        Field::display_24_hour, Field::display_padded_hour, Field::display_time_zone, Field::http_enabled,
        Field::https_enabled, Field::login_required, Field::http_bypass_confirmed, Field::automatic_timeout_minutes,
        Field::history_count, Field::reference_numbers, Field::rgb_led_module, Field::ntp_authentication_enabled,
        Field::ntp_authentication_required, Field::lcd_centre_display, Field::lcd_show_date_before_time,
        Field::satellite_distance_unit};

    inline constexpr uint8_t max_history_count = 60;

    inline bool set_field(Settings &settings, Field field, unsigned value)
    {
        switch (field)
        {
        case Field::automatic_timeout_minutes:
            if ((value != 0 && value < 5) || value > 60)
                return false;
            settings.automatic_timeout_minutes = static_cast<uint8_t>(value);
            return true;
        case Field::ntp_authentication_enabled:
        case Field::ntp_authentication_required:
            if (value > 1)
                return false;
            if (field == Field::ntp_authentication_enabled)
                settings.ntp_authentication_enabled = static_cast<uint8_t>(value);
            else
                settings.ntp_authentication_required = static_cast<uint8_t>(value);
            return true;
        case Field::rgb_led_module:
            if (value > 3)
                return false;
            settings.rgb_led_module = static_cast<uint8_t>(value);
            return true;
        case Field::enabled:
            if (value > webui_external_switch)
                return false;
            settings.enabled = static_cast<uint8_t>(value);
            return true;
        case Field::dark:
            if (value > 1)
                return false;
            settings.dark = static_cast<uint8_t>(value);
            return true;
        case Field::reference_numbers:
            if (value > 1)
                return false;
            settings.reference_numbers = static_cast<uint8_t>(value);
            return true;
        case Field::refresh_seconds:
            if (value < 1 || value > 60)
                return false;
            settings.refresh_seconds = static_cast<uint8_t>(value);
            return true;
        case Field::ntp_count:
            if (value < 1 || value > 50)
                return false;
            settings.ntp_count = static_cast<uint8_t>(value);
            return true;
        case Field::history_count:
            if (value < 1 || value > max_history_count)
                return false;
            settings.history_count = static_cast<uint8_t>(value);
            return true;
        case Field::satellite_distance_unit:
            if (value > distance_miles)
                return false;
            settings.satellite_distance_unit = static_cast<uint8_t>(value);
            return true;
        case Field::certificate_slot:
            if (value > 2)
                return false;
            settings.certificate_slot = static_cast<uint8_t>(value);
            return true;
        case Field::display_24_hour:
        case Field::display_padded_hour:
        case Field::display_time_zone:
        case Field::lcd_centre_display:
        case Field::lcd_show_date_before_time:
        case Field::http_enabled:
        case Field::https_enabled:
        case Field::login_required:
        case Field::http_bypass_confirmed:
            if (value > 1)
                return false;
            if (field == Field::display_24_hour)
                settings.display_24_hour = static_cast<uint8_t>(value);
            else if (field == Field::display_padded_hour)
                settings.display_padded_hour = static_cast<uint8_t>(value);
            else if (field == Field::display_time_zone)
                settings.display_time_zone = static_cast<uint8_t>(value);
            else if (field == Field::lcd_centre_display)
                settings.lcd_centre_display = static_cast<uint8_t>(value);
            else if (field == Field::lcd_show_date_before_time)
                settings.lcd_show_date_before_time = static_cast<uint8_t>(value);
            else if (field == Field::http_enabled)
                settings.http_enabled = static_cast<uint8_t>(value);
            else if (field == Field::https_enabled)
                settings.https_enabled = static_cast<uint8_t>(value);
            else if (field == Field::login_required)
                settings.login_required = static_cast<uint8_t>(value);
            else
                settings.http_bypass_confirmed = static_cast<uint8_t>(value);
            return true;
        }
        return false;
    }

    // Raise only when a later version cannot read this layout by adding new IDs (see misc/WebUI.md).
    inline constexpr uint8_t schema_version = 1;
    inline constexpr uint8_t time_zone_id = 16;
    inline constexpr uint8_t services_id = 32;
    inline constexpr uint8_t ip_mode_id = 33;
    inline constexpr uint8_t features_id = 34;
    inline constexpr uint8_t network_id_first = 48;
    inline constexpr uint8_t ntp_ring_id = 64;
    inline constexpr uint8_t ptp_ring_id = 65;
    inline constexpr uint8_t ptp_active_id = 66;
    inline constexpr uint8_t secret_id_first = 136;
    inline constexpr uint8_t device_text_id_first = 160;
    inline constexpr uint8_t mqtt_port_id = 163;
    inline constexpr uint8_t mqtt_retain_id = 164;
    inline constexpr size_t header_size = 53;
    inline constexpr size_t max_record_size = 1536;
    inline constexpr size_t key_wire_size = 4 + key_size;

    inline constexpr size_t stored_timing_field_count = []
    {
        size_t count = 0;
        for (const auto &field : timing_fields)
            count += field.tlv != 0;
        return count;
    }();

    // Every ID written by encode(); a record must contain each of them exactly once.
    inline constexpr auto stored_field_ids = []
    {
        std::array<uint8_t, std::size(byte_fields) + 4 + network_field_count + 3 + stored_timing_field_count +
                                secret_field_count + device_text_fields.size() + 2>
            ids{};
        size_t n = 0;
        for (const auto field : byte_fields)
            ids[n++] = static_cast<uint8_t>(field);
        for (const auto id : {time_zone_id, services_id, ip_mode_id, features_id, ntp_ring_id, ptp_ring_id, ptp_active_id})
            ids[n++] = id;
        for (size_t i = 0; i < network_field_count; ++i)
            ids[n++] = static_cast<uint8_t>(network_id_first + i);
        for (const auto &field : timing_fields)
            if (field.tlv != 0)
                ids[n++] = field.tlv;
        for (size_t i = 0; i < secret_field_count; ++i)
            ids[n++] = static_cast<uint8_t>(secret_id_first + i);
        for (size_t i = 0; i < device_text_fields.size(); ++i)
            ids[n++] = static_cast<uint8_t>(device_text_id_first + i);
        ids[n++] = mqtt_port_id;
        ids[n++] = mqtt_retain_id;
        return ids;
    }();

    inline constexpr bool valid_id_layout()
    {
        const auto within = [](unsigned id, unsigned first, unsigned last)
        { return id >= first && id <= last; };
        for (size_t i = 0; i < stored_field_ids.size(); ++i)
        {
            const unsigned id = stored_field_ids[i];
            if (id == 0 || id > 191)
                return false;
            for (size_t j = 0; j < i; ++j)
                if (stored_field_ids[j] == id)
                    return false;
        }
        for (const auto field : byte_fields)
        {
            const bool service_block = field == Field::rgb_led_module || field == Field::ntp_authentication_enabled ||
                                       field == Field::ntp_authentication_required;
            if (!within(static_cast<unsigned>(field), service_block ? 32 : 1, service_block ? 47 : 31))
                return false;
        }
        for (const auto &field : timing_fields)
            if (field.tlv != 0 && !within(field.tlv, 72, 135))
                return false;
        return within(time_zone_id, 1, 31) && within(services_id, 32, 47) && within(ip_mode_id, 32, 47) &&
               within(features_id, 32, 47) && within(network_id_first + network_field_count - 1, 48, 63) &&
               within(network_id_first, 48, 63) && within(ntp_ring_id, 64, 71) && within(ptp_ring_id, 64, 71) &&
               within(ptp_active_id, 64, 71) && within(secret_id_first, 136, 159) &&
               within(secret_id_first + secret_field_count - 1, 136, 159) && within(device_text_id_first, 160, 191) &&
               within(mqtt_port_id, 160, 191) && within(mqtt_retain_id, 160, 191) &&
               device_text_id_first + device_text_fields.size() <= mqtt_port_id;
    }
    static_assert(valid_id_layout(), "WebUI TLV IDs must be unique and stay within their blocks");
    static_assert(header_size + std::size(byte_fields) * 3 + 2 * (2 + key_limit * key_wire_size) + 6 +
                      2 * network_field_count + 63 + 17 + 5 * 15 + 6 * stored_timing_field_count +
                      secret_field_count * (2 + secret_value_limit) + 3 + 3 + 4 +
                      2 * device_text_fields.size() + DeviceSettings{}.mqtt_broker.size() +
                      DeviceSettings{}.mqtt_topic.size() + DeviceSettings{}.lcd_title.size() - 3 + 4 + 3 +
                      2 + sizeof(Settings::time_zone) - 1 <=
                  max_record_size);

    inline uint32_t read_setting_u32(const uint8_t *buffer)
    {
        uint32_t value = 0;
        for (size_t i = 0; i < 4; ++i)
            value = (value << 8) | buffer[i];
        return value;
    }
    struct EncodedRecord
    {
        std::array<uint8_t, max_record_size> bytes{};
        size_t length = 0;
        uint8_t *data() { return bytes.data(); }
        const uint8_t *data() const { return bytes.data(); }
        size_t size() const { return length; }
        bool operator==(const EncodedRecord &) const = default;
    };

    inline uint8_t field_value(const Settings &settings, Field field)
    {
        switch (field)
        {
        case Field::enabled: return settings.enabled;
        case Field::dark: return settings.dark;
        case Field::refresh_seconds: return settings.refresh_seconds;
        case Field::ntp_count: return settings.ntp_count;
        case Field::certificate_slot: return settings.certificate_slot;
        case Field::display_24_hour: return settings.display_24_hour;
        case Field::display_padded_hour: return settings.display_padded_hour;
        case Field::display_time_zone: return settings.display_time_zone;
        case Field::lcd_centre_display: return settings.lcd_centre_display;
        case Field::lcd_show_date_before_time: return settings.lcd_show_date_before_time;
        case Field::http_enabled: return settings.http_enabled;
        case Field::https_enabled: return settings.https_enabled;
        case Field::login_required: return settings.login_required;
        case Field::http_bypass_confirmed: return settings.http_bypass_confirmed;
        case Field::automatic_timeout_minutes: return settings.automatic_timeout_minutes;
        case Field::history_count: return settings.history_count;
        case Field::satellite_distance_unit: return settings.satellite_distance_unit;
        case Field::reference_numbers: return settings.reference_numbers;
        case Field::rgb_led_module: return settings.rgb_led_module;
        case Field::ntp_authentication_enabled: return settings.ntp_authentication_enabled;
        case Field::ntp_authentication_required: return settings.ntp_authentication_required;
        }
        return 0;
    }

    inline EncodedRecord encode(const Record &record)
    {
        EncodedRecord encoded;
        auto &data = encoded.bytes;
        data = {'W', 'U', 'I', schema_version, record.credential.bootstrap};
        std::memcpy(data.data() + 5, record.credential.salt.data(), record.credential.salt.size());
        std::memcpy(data.data() + 21, record.credential.hash.data(), record.credential.hash.size());
        size_t cursor = header_size;
        const auto &settings = record.settings;
        const auto write_u32 = [&](uint32_t value)
        {
            for (int shift = 24; shift >= 0; shift -= 8)
                data[cursor++] = static_cast<uint8_t>(value >> shift);
        };
        const auto write_text = [&](uint8_t id, const char *text)
        {
            const size_t length = std::strlen(text);
            data[cursor++] = id;
            data[cursor++] = static_cast<uint8_t>(length);
            std::memcpy(data.data() + cursor, text, length);
            cursor += length;
        };
        const auto write_ring = [&](uint8_t id, const KeyRing &ring)
        {
            data[cursor++] = id;
            data[cursor++] = static_cast<uint8_t>(ring.count * key_wire_size);
            for (const auto &key : ring.entries())
            {
                write_u32(key.key_id);
                std::memcpy(data.data() + cursor, key.key_value, key_size);
                cursor += key_size;
            }
        };
        for (const auto field : byte_fields)
        {
            data[cursor++] = static_cast<uint8_t>(field);
            data[cursor++] = 1;
            data[cursor++] = field_value(settings, field);
        }
        write_text(time_zone_id, settings.time_zone.data());
        data[cursor++] = services_id;
        data[cursor++] = 1;
        data[cursor++] = settings.services;
        data[cursor++] = ip_mode_id;
        data[cursor++] = 1;
        data[cursor++] = settings.ip_mode;
        data[cursor++] = features_id;
        data[cursor++] = 2;
        data[cursor++] = static_cast<uint8_t>(settings.features >> 8);
        data[cursor++] = static_cast<uint8_t>(settings.features);
        for (size_t i = 0; i < network_field_count; ++i)
            write_text(static_cast<uint8_t>(network_id_first + i), settings.network.values[i].data());
        write_ring(ntp_ring_id, settings.keys.ntp);
        write_ring(ptp_ring_id, settings.keys.ptp);
        data[cursor++] = ptp_active_id;
        data[cursor++] = 4;
        write_u32(settings.keys.ptp_active);
        for (const auto &field : timing_fields)
        {
            if (field.tlv == 0)
                continue;
            data[cursor++] = field.tlv;
            data[cursor++] = 4;
            write_u32(settings.timing.*field.value);
        }
        for (size_t i = 0; i < secret_field_count; ++i)
            write_text(static_cast<uint8_t>(secret_id_first + i), settings.secrets.values[i].data());
        for (size_t i = 0; i < device_text_fields.size(); ++i)
            write_text(static_cast<uint8_t>(device_text_id_first + i), device_text_fields[i].read(settings.device).data());
        data[cursor++] = mqtt_port_id;
        data[cursor++] = 2;
        data[cursor++] = static_cast<uint8_t>(settings.device.mqtt_port >> 8);
        data[cursor++] = static_cast<uint8_t>(settings.device.mqtt_port);
        data[cursor++] = mqtt_retain_id;
        data[cursor++] = 1;
        data[cursor++] = settings.device.mqtt_retain;
        encoded.length = cursor;
        return encoded;
    }

    // Applies one stored TLV; returns false when a known ID holds an invalid value.
    inline bool decode_field(Settings &settings, uint8_t id, const uint8_t *value, uint8_t length)
    {
        const std::string_view text{reinterpret_cast<const char *>(value), length};
        for (const auto field : byte_fields)
            if (id == static_cast<uint8_t>(field))
                return length == 1 && set_field(settings, field, value[0]);
        for (const auto &field : timing_fields)
            if (field.tlv != 0 && id == field.tlv)
                return length == 4 && set_timing_field(settings.timing, field, read_setting_u32(value));
        if (id == time_zone_id)
            return assign_time_zone(settings, text);
        if (id == services_id)
        {
            if (length != 1 || value[0] > (ntp_service | ptp_l2_service | ptp_l3_service))
                return false;
            settings.services = value[0];
            return true;
        }
        if (id == ip_mode_id)
        {
            if (length != 1 || !known_ip_mode(value[0]))
                return false;
            settings.ip_mode = value[0];
            return true;
        }
        if (id == features_id)
        {
            const uint16_t features = length == 2 ? static_cast<uint16_t>((value[0] << 8) | value[1]) : 0;
            if (length != 2 || (features & ~all_features) != 0)
                return false;
            settings.features = features;
            return true;
        }
        if (id >= network_id_first && id < network_id_first + network_field_count)
            return assign_network_value(settings.network, id - network_id_first, text.data(), length);
        if (id == ntp_ring_id || id == ptp_ring_id)
        {
            if (length % key_wire_size != 0 || length / key_wire_size > key_limit)
                return false;
            auto &ring = id == ntp_ring_id ? settings.keys.ntp : settings.keys.ptp;
            ring = {};
            for (size_t i = 0; i < length; i += key_wire_size)
            {
                const auto key_id = read_setting_u32(value + i);
                if ((id == ntp_ring_id && key_id > UINT16_MAX) ||
                    !ring.add(key_id, {reinterpret_cast<const char *>(value + i + 4), key_size}))
                    return false;
            }
            return true;
        }
        if (id == ptp_active_id)
        {
            if (length != 4)
                return false;
            settings.keys.ptp_active = read_setting_u32(value);
            return true;
        }
        if (id >= secret_id_first && id < secret_id_first + secret_field_count)
            return assign_secret(settings.secrets, secret_fields[id - secret_id_first].field, text);
        if (id >= device_text_id_first && id < device_text_id_first + device_text_fields.size())
            return assign_device_text(settings.device, device_text_fields[id - device_text_id_first], text);
        if (id == mqtt_port_id)
        {
            if (length != 2 || (value[0] == 0 && value[1] == 0))
                return false;
            settings.device.mqtt_port = static_cast<uint16_t>((value[0] << 8) | value[1]);
            return true;
        }
        if (id == mqtt_retain_id)
        {
            if (length != 1 || value[0] > 1)
                return false;
            settings.device.mqtt_retain = value[0] != 0;
            return true;
        }
        // Unknown IDs come from a later firmware revision of this schema; skip them.
        return true;
    }

    inline bool optional_legacy_field_id(uint8_t id)
    {
        return (id >= 107 && id <= 109) || id == static_cast<uint8_t>(Field::lcd_centre_display) ||
               id == static_cast<uint8_t>(Field::lcd_show_date_before_time) ||
               id == static_cast<uint8_t>(Field::satellite_distance_unit);
    }

    inline DecodeResult decode(const uint8_t *data, size_t size, const Settings &defaults, Record &record)
    {
        if (size < 4 || size > max_record_size || std::memcmp(data, "WUI", 3) != 0)
            return DecodeResult::corrupt;
        // Schema 0 was never written; a later schema belongs to newer firmware and must be left untouched.
        if (data[3] == 0 || data[3] > schema_version)
            return DecodeResult::unsupported;
        if (size < header_size || data[4] > 1)
            return DecodeResult::corrupt;

        Record candidate{defaults, {}};
        candidate.credential.bootstrap = data[4];
        std::memcpy(candidate.credential.salt.data(), data + 5, candidate.credential.salt.size());
        std::memcpy(candidate.credential.hash.data(), data + 21, candidate.credential.hash.size());
        if (candidate.credential.salt == Credential{}.salt || candidate.credential.hash == Credential{}.hash)
            return DecodeResult::corrupt;

        std::array<bool, 256> seen{};
        for (size_t offset = header_size; offset < size;)
        {
            if (size - offset < 2)
                return DecodeResult::corrupt;
            const uint8_t id = data[offset++];
            const uint8_t length = data[offset++];
            if (size - offset < length || seen[id])
                return DecodeResult::corrupt;
            seen[id] = true;
            if (!decode_field(candidate.settings, id, data + offset, length))
                return DecodeResult::corrupt;
            offset += length;
        }
        for (const auto id : stored_field_ids)
            if (!seen[id] && !optional_legacy_field_id(id))
                return DecodeResult::corrupt;
        const auto &settings = candidate.settings;
        if ((settings.ntp_authentication_required && !settings.ntp_authentication_enabled) ||
            (settings.timing.ptp_l2_auth_required && !settings.timing.ptp_l2_auth_enabled) ||
            validate_keys(settings.keys, false, false) != nullptr)
            return DecodeResult::corrupt;
        record = candidate;
        return DecodeResult::ok;
    }

    inline constexpr uint8_t no_active_slot = UINT8_MAX;
    enum class CommitResult
    {
        ok,
        stage_failed,
        activation_failed
    };

    template <typename Stage, typename Activate>
    CommitResult commit_record(uint8_t &active_slot, Record &running, const Record &candidate,
                               const Stage &stage, const Activate &activate)
    {
        const uint8_t slot = active_slot == 0 ? 1 : 0;
        if (!stage(slot, encode(candidate)))
            return CommitResult::stage_failed;
        if (!activate(slot))
            return CommitResult::activation_failed;
        active_slot = slot;
        running = candidate;
        return CommitResult::ok;
    }
}

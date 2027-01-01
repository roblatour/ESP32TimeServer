// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Compiled firmware defaults and the WebUI settings page response.
#include "internal.h"
#include "inventory.h"

namespace webui::detail
{
    namespace
    {
        bool copy_keys(KeyRing &ring, std::span<const symmetric_key_t> source, uint32_t max_id, bool skip_empty = false)
        {
            for (const auto &key : source)
            {
                const size_t length = strnlen(key.key_value, sizeof(key.key_value));
                if (skip_empty && length == 0)
                    continue;
                if (key.key_id > max_id || !ring.add(key.key_id, {key.key_value, length}))
                    return false;
            }
            return true;
        }
    }

    bool load_firmware_defaults(Settings &result)
    {
        static_assert(sizeof(HostName) <= 64 && sizeof(MACAddress) <= 18 &&
                          sizeof(StaticIPAddress) <= 16 && sizeof(Gateway) <= 16 && sizeof(SubnetMask) <= 16 &&
                          sizeof(PrimaryDNS) <= 16 && sizeof(SecondaryDNS) <= 16,
                      "Compiled network defaults must fit the WebUI settings schema");
        if (PreferIPvX == 7)
        {
            result.enabled = webui_disabled;
            result.https_enabled = 0;
        }
        else
            result.enabled = webUIEnabled == webui_external_switch ? webui_external_switch : webui_enabled;
        result.services = firmware_time_defaults.services;
        result.ntp_authentication_enabled = firmware_time_defaults.ntp_authentication_enabled;
        result.ntp_authentication_required = firmware_time_defaults.ntp_authentication_required;
        result.features = firmware_feature_defaults();
        result.rgb_led_module = rgbLedModule;
        result.automatic_timeout_minutes = webUIAutomaticTimeoutMinutes;
        const bool ui_defaults_valid = set_field(result, Field::rgb_led_module, rgbLedModule) &&
                                       set_field(result, Field::automatic_timeout_minutes, webUIAutomaticTimeoutMinutes);
        if (!ui_defaults_valid)
            ESP_LOGE(tag, "Invalid compiled RGB LED module or Web UI Automatic Timeout");
        result.ip_mode = PreferIPvX;
        result.display_24_hour = display24HourFormat;
        result.display_padded_hour = displayHoursWithPaddedZero;
        result.display_time_zone = displayTimeZone;
        result.lcd_centre_display = lcdCentreDisplay;
        result.lcd_show_date_before_time = lcdShowDateBeforeTime;
        const bool zone_valid = assign_time_zone(result, timeZoneSpec);
        result.timing = firmware_time_defaults.timing;
        result.timing.allow_gnss_fallback = allowFallbackProcessing;
        result.timing.reboot_on_gnss_sanity_failure = rebootIfSanityCheckFails;
        result.timing.gnss_nmea_baud = baudRateForUbloxNonCompliantGNSSReceiver;
        result.timing.gnss_safeguard_seconds = static_cast<uint32_t>(safeguardThresholdInSeconds);
        result.timing.ote_port = OTEPort;
        result.timing.ote_receive_seconds = OTEReceiveTimeoutSeconds;
        result.timing.ote_upload_seconds = OTEMaxUploadTimeSeconds;
        result.timing.mqtt_report_seconds = MQTTReportingPeriod;
        result.timing.mqtt_qos = MQTT_QOS;
        result.timing.mqtt_ntp_client_limit = MQTT_NTP_CLIENT_REPORT_LIMIT;
        result.timing.rgb_led_brightness_percent = RGB_LED_Brightness_Percent;
        result.timing.button_restart_hold_seconds = holdUpTimeRestartButtonForThisManySecondsToTriggerAReset;
        result.timing.button_uptime_display_seconds = upTimeDisplayWillStayActiveForThisManySeconds;
        result.device.mqtt_port = MQTTPort;
        result.device.mqtt_retain = MQTTBrokerRetain != 0;
        const bool device_valid = assign_device_text(result.device, mqtt_broker_field, MQTTServerIPAddress) &&
                                  valid_mqtt_broker(MQTTServerIPAddress) &&
                                  assign_device_text(result.device, mqtt_topic_field, MQTTTopic) &&
                                  MQTTPort != 0 && MQTTBrokerRetain <= 1;
        s_mqtt_defaults_valid = device_valid;
        const bool title_valid = assign_device_text(result.device, lcd_title_field, lcdTopLineTitle);
        if (!device_valid || !title_valid)
            ESP_LOGE(tag, "Compiled WebUI MQTT or LCD settings exceed supported bounds");
        const char *defaults[] = {HostName, MACAddress, StaticIPAddress, Gateway, SubnetMask, PrimaryDNS, SecondaryDNS};
        for (size_t i = 0; i < std::size(defaults); ++i)
        {
            if (!assign_network_value(result.network, i, defaults[i], std::strlen(defaults[i])))
                ESP_LOGE(tag, "Compiled WebUI default for %s exceeds its supported length", network_fields[i].id);
        }
        const bool ntp_valid = copy_keys(result.keys.ntp, ntp_symmetric_keys, UINT16_MAX, true);
        const bool ptp_valid = copy_keys(result.keys.ptp, ptp_l2_symmetric_keys, UINT32_MAX);
        result.keys.ptp_active = result.keys.ptp.count == 0 ? 0 : firmware_time_defaults.ptp_l2_active_key_id;
        bool secrets_valid = true;
        for (size_t i = 0; i < secret_field_count; ++i)
        {
            if (!assign_secret(result.secrets, secret_fields[i].field, compiled_secrets[i]))
            {
                ESP_LOGE(tag, "Compiled WebUI default for %s does not fit its secret field", secret_fields[i].id);
                secrets_valid = false;
            }
        }
        return ntp_valid && ptp_valid && secrets_valid && device_valid && title_valid && ui_defaults_valid && zone_valid;
    }

    namespace
    {
        void field_header(JsonBuffer &json, const char *id, const char *label, const char *group, const char *mode, const char *type,
                          const char *source = nullptr)
        {
            json.append("{\"id\":");
            json.string(id);
            json.append(",\"label\":");
            json.string(label);
            json.append(",\"group\":");
            json.string(group);
            if (source == nullptr)
                source = std::strcmp(mode, "live") == 0 ? "stored" : std::strcmp(mode, "restart") == 0 ? "boot"
                                                                                                       : "firmware";
            json.append(",\"mode\":\"%s\",\"type\":\"%s\",\"effectiveSource\":\"%s\",\"secret\":%s", mode, type, source,
                        (std::strcmp(type, "secret") == 0 || std::strcmp(type, "keyring") == 0) ? "true" : "false");
        }

        void field_text(JsonBuffer &row, const char *key, const char *value)
        {
            if (value != nullptr)
            {
                row.append(",\"%s\":", key);
                row.string(value);
            }
        }

        void key_ring_fields(JsonBuffer &row, const KeyRing &defaults, const KeyRing &stored, const KeyRing &running, bool https)
        {
            const auto write_ids = [&](const char *name, const KeyRing &ring)
            {
                row.append(",\"%sCount\":%u", name, ring.count);
                if (!https)
                    return;
                row.append(",\"%sIds\":[", name);
                bool first = true;
                for (const auto &key : ring.entries())
                {
                    row.append("%s%lu", first ? "" : ",", static_cast<unsigned long>(key.key_id));
                    first = false;
                }
                row.append("]");
            };
            write_ids("default", defaults);
            write_ids("stored", stored);
            write_ids("effective", running);
            row.append(",\"pendingRestart\":%s", stored != running ? "true" : "false");
        }

        esp_err_t assigned_addresses_response(httpd_req_t *request, esp_netif_t *netif)
        {
            JsonBuffer row;
            field_header(row, "assignedAddresses", "Network Assigned Addresses", "Network/Ethernet", "build-only", "addresses", "hardware");
            field_text(row, "description", "Assigned Addresses are influenced by the settings below and network configuration items beyond the scope of this program.");
            row.append(",\"addresses\":{\"ipv4\":");
            esp_netif_ip_info_t ipv4{};
            char text[INET6_ADDRSTRLEN]{};
            const bool has_ipv4 = netif != nullptr && esp_netif_get_ip_info(netif, &ipv4) == ESP_OK && ipv4.ip.addr != 0;
            if (has_ipv4 && inet_ntop(AF_INET, &ipv4.ip.addr, text, sizeof(text)) == nullptr)
            {
                ESP_LOGE(tag, "Could not format the assigned IPv4 address");
                return ESP_FAIL;
            }
            row.string(has_ipv4 ? text : "unassigned");
            esp_ip6_addr_t addresses[CONFIG_LWIP_IPV6_NUM_ADDRESSES]{};
            const int count = netif == nullptr ? 0 : esp_netif_get_all_ip6(netif, addresses);
            const char *names[] = {"lla", "ula", "gua"};
            for (size_t scope = 0; scope < std::size(names); ++scope)
            {
                row.append(",\"%s\":", names[scope]);
                bool found = false;
                for (int i = 0; i < count; ++i)
                {
                    in6_addr address{};
                    std::memcpy(&address, addresses[i].addr, sizeof(address));
                    const auto *bytes = reinterpret_cast<const uint8_t *>(&address);
                    const bool matches = scope == 0 ? IN6_IS_ADDR_LINKLOCAL(&address) : scope == 1 ? (bytes[0] & 0xfe) == 0xfc
                                                                                                   : (bytes[0] & 0xe0) == 0x20;
                    if (!matches)
                        continue;
                    if (inet_ntop(AF_INET6, &address, text, sizeof(text)) == nullptr)
                    {
                        ESP_LOGE(tag, "Could not format an assigned IPv6 address");
                        return ESP_FAIL;
                    }
                    if (found)
                        row.append(", ");
                    else
                        row.append("\"");
                    row.append("%s", text);
                    found = true;
                }
                if (found)
                    row.append("\"");
                else
                    row.string("unassigned");
            }
            row.append("}}");
            return row.send(request);
        }
    }

    esp_err_t settings_response(httpd_req_t *request, Transport transport)
    {
        secure_headers(request);
        httpd_resp_set_type(request, "application/json");
        JsonBuffer header;
        const Settings &running = s_state.boot_settings;
        const bool https = transport == Transport::https;
        header.append("{\"revision\":\"%s\",\"pendingRestart\":%s,\"capabilities\":{\"defaults\":%s,\"changePassword\":%s,\"certificate\":%s},"
                      "\"fingerprint\":\"%s\",\"certificate\":{\"mode\":\"%s\",\"subject\":",
                      s_state.revision, s_state.record.settings.differs_at_restart(running) ? "true" : "false",
                      https ? "true" : "false", https || running.login_required ? "true" : "false", https ? "true" : "false",
                      s_state.certificate_ready ? s_state.certificate.fingerprint : "",
                      !running.https_enabled ? "HTTPS disabled" : s_state.record.settings.certificate_slot == 0 ? "Self-signed"
                                                                                                                : "Uploaded");
        header.string(s_state.certificate.subject);
        header.append(",\"san\":");
        header.string(s_state.certificate.dns_name);
        header.append(",\"validFrom\":");
        header.string(s_state.certificate.valid_from);
        header.append(",\"validUntil\":");
        header.string(s_state.certificate.valid_until);
        const auto now = s_state.status().utc_epoch;
        std::tm utc{};
        const bool expired = now != 0 && gmtime_r(&now, &utc) != nullptr &&
                             certificate_time_key(utc) > s_state.certificate.expiry_utc;
        const auto expiry = certificate_expiry(now, s_state.certificate.expiry_epoch);
        const bool warn = running.https_enabled && s_state.certificate_ready &&
                          (expiry == CertificateExpiry::warning || expiry == CertificateExpiry::urgent);
        char expires_at[48]{};
        if (s_state.certificate_ready && s_state.certificate.expiry_epoch > 0 && s_state.format_date_time != nullptr)
            s_state.format_date_time(s_state.certificate.expiry_epoch, expires_at, sizeof(expires_at), true);
        header.append(",\"expiresAt\":");
        header.string(expires_at);
        header.append(",\"expired\":%s,\"expiryWarning\":%s},\"fields\":[", expired ? "true" : "false",
                      warn ? "true" : "false");
        if (header.send(request) != ESP_OK)
            return ESP_FAIL;

        const auto &defaults = s_state.defaults;
        bool first = true;
        const auto prefix = [&first](JsonBuffer &row)
        {
            if (!first)
                row.append(",");
            first = false;
        };
        // Rows defined outside inventory.h are emitted where its WEBUI_SLOT markers place them.
        const auto send_addresses = [&]
        {
            if (!first && httpd_resp_sendstr_chunk(request, ",") != ESP_OK)
                return false;
            first = false;
            return assigned_addresses_response(request, s_state.ready_ethernet()) == ESP_OK;
        };
        const auto send_editable = [&](const EditableField &field)
        {
            JsonBuffer row;
            prefix(row);
            const bool mode_field = field.field == Field::enabled;
            const bool rgb_field = field.field == Field::rgb_led_module;
            const bool distance_field = field.field == Field::satellite_distance_unit;
            const bool boolean = !mode_field && !rgb_field && !distance_field && field.unit == nullptr;
            field_header(row, field.id, field.label, field.group, (mode_field || field.restart) ? "restart" : "live",
                         (mode_field || rgb_field || distance_field) ? "enum" : (boolean ? "bool" : "integer"));
            const auto current = s_state.record.settings.*field.value;
            if (mode_field)
                row.append(",\"requiresConfirmation\":true,\"choices\":[{\"value\":%u,\"label\":\"Enabled\"},"
                           "{\"value\":%u,\"label\":\"Enabled by external switch\"},{\"value\":%u,\"label\":\"Disabled\"}],"
                           "\"default\":%u,\"stored\":%u,\"effective\":%u",
                           webui_enabled, webui_external_switch, webui_disabled,
                           defaults.enabled, current, running.enabled);
            else if (rgb_field)
                row.append(",\"choices\":[{\"value\":0,\"label\":\"None\"},{\"value\":1,\"label\":\"WS2812\"},"
                           "{\"value\":2,\"label\":\"KY-016 Cathode\"},{\"value\":3,\"label\":\"KY-016 Anode\"}],"
                           "\"default\":%u,\"stored\":%u,\"effective\":%u",
                           defaults.rgb_led_module, current, running.rgb_led_module);
            else if (distance_field)
                row.append(",\"choices\":[{\"value\":%u,\"label\":\"km\"},{\"value\":%u,\"label\":\"miles\"}],"
                           "\"default\":%u,\"stored\":%u,\"effective\":%u",
                           distance_km, distance_miles, defaults.satellite_distance_unit, current, current);
            else if (boolean)
            {
                if (field.field == Field::http_enabled || field.field == Field::https_enabled || field.field == Field::login_required)
                    row.append(",\"requiresConfirmation\":true");
                row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s", defaults.*field.value ? "true" : "false",
                           current ? "true" : "false", (field.restart ? running.*field.value : current) ? "true" : "false");
            }
            else
                row.append(",\"min\":%u,\"max\":%u,\"unit\":\"%s\",\"default\":%u,\"stored\":%u,\"effective\":%u",
                           field.min, field.max, field.unit, defaults.*field.value, current, current);
            if (mode_field || field.field == Field::http_enabled || field.field == Field::https_enabled ||
                field.field == Field::login_required)
                row.append(",\"linkedIds\":[\"webuiMode\",\"httpEnabled\",\"httpsEnabled\",\"loginRequired\"]");
            if (mode_field)
                field_text(row, "description", "Switch mode allows access only while the external switch is closed. "
                                               "Both enabled modes require HTTP or HTTPS and an IP-enabled network mode.");
            if (field.field == Field::automatic_timeout_minutes)
                field_text(row, "description", "Inactivity timeout in minutes: 5 to 60, or 0 for no automatic timeout. Applies immediately.");
            row.append("}");
            return row.send(request) == ESP_OK;
        };
        const auto send_timing = [&](const TimingField &field)
        {
            JsonBuffer row;
            prefix(row);
            const bool boolean = field.unit == nullptr;
            const auto availability = timing_availability(field);
            field_header(row, field.id, field.label, field.group,
                         !availability.editable ? "build-only" : live_timing_field(field) ? "live"
                                                                                          : "restart",
                         boolean ? "bool" : "integer");
            field_text(row, availability.editable ? "description" : "reason", availability.dependency);
            const auto def = defaults.timing.*field.value;
            const auto stored = availability.editable ? s_state.record.settings.timing.*field.value : def;
            const auto effective = availability.editable ? running.timing.*field.value : def;
            if (field.value == &TimingSettings::ptp_l2_auth_enabled || field.value == &TimingSettings::ptp_l2_auth_required)
                row.append(",\"linkedIds\":[\"PTP_L2_AUTHENTICATION_ENABLED\",\"PTP_L2_AUTHENTICATION_REQUIRED\",\"%s\",\"%s\"]",
                           ptp_key_field, ptp_active_field);
            if (boolean)
                row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s}",
                           def ? "true" : "false", stored ? "true" : "false", effective ? "true" : "false");
            else
                row.append(",\"min\":%lu,\"max\":%lu,\"unit\":\"%s\",\"default\":%lu,\"stored\":%lu,\"effective\":%lu}",
                           static_cast<unsigned long>(field.min), static_cast<unsigned long>(timing_maximum(field)), field.unit,
                           static_cast<unsigned long>(def), static_cast<unsigned long>(stored), static_cast<unsigned long>(effective));
            return row.send(request) == ESP_OK;
        };
        const auto send_key_ring = [&](const bool ntp)
        {
            JsonBuffer row;
            prefix(row);
            field_header(row, ntp ? ntp_key_field : ptp_key_field,
                         ntp ? "NTP Symmetric Keys" : "PTP L2 Symmetric Keys", ntp ? "NTP" : "PTP L2", "live", "keyring");
            if (https)
            {
                row.append(",\"maxId\":%lu,\"required\":%s", static_cast<unsigned long>(ntp ? UINT16_MAX : UINT32_MAX),
                           (ntp ? s_state.record.settings.ntp_authentication_required
                                : s_state.record.settings.timing.ptp_l2_auth_required)
                               ? "true"
                               : "false");
                if (!ntp)
                    row.append(",\"linkedIds\":[\"%s\",\"PTP_L2_AUTHENTICATION_ENABLED\",\"PTP_L2_AUTHENTICATION_REQUIRED\"]", ptp_active_field);
            }
            key_ring_fields(row, ntp ? defaults.keys.ntp : defaults.keys.ptp,
                            ntp ? s_state.record.settings.keys.ntp : s_state.record.settings.keys.ptp,
                            ntp ? running.keys.ntp : running.keys.ptp, https);
            row.append("}");
            return row.send(request) == ESP_OK;
        };
        const auto send_active_key = [&]
        {
            if (!https)
                return true;
            JsonBuffer row;
            prefix(row);
            field_header(row, ptp_active_field, "PTP L2 Active PTP Key ID", "PTP L2", "live", "integer");
            row.append(",\"min\":0,\"max\":4294967295,\"default\":%lu,\"stored\":%lu,\"effective\":%lu,\"linkedIds\":[\"%s\"]}",
                       static_cast<unsigned long>(defaults.keys.ptp_active), static_cast<unsigned long>(s_state.record.settings.keys.ptp_active),
                       static_cast<unsigned long>(running.keys.ptp_active), ptp_key_field);
            return row.send(request) == ESP_OK;
        };
        bool editable_sent[std::size(editable)]{};
        bool timing_sent[timing_fields.size()]{};
        bool key_ring_sent[2]{};
        bool active_key_sent = false;
        bool addresses_sent = false;
        // Sends a row defined outside inventory.h at most once; returns false when the id is not one of them.
        const auto send_placed = [&](const char *id, bool &ok)
        {
            for (size_t i = 0; i < std::size(editable); ++i)
                if (std::strcmp(id, editable[i].id) == 0)
                {
                    ok = editable_sent[i] || send_editable(editable[i]);
                    editable_sent[i] = true;
                    return true;
                }
            for (size_t i = 0; i < timing_fields.size(); ++i)
                if (std::strcmp(id, timing_fields[i].id) == 0)
                {
                    ok = timing_sent[i] || send_timing(timing_fields[i]);
                    timing_sent[i] = true;
                    return true;
                }
            for (const bool ntp : {true, false})
                if (std::strcmp(id, ntp ? ntp_key_field : ptp_key_field) == 0)
                {
                    ok = key_ring_sent[ntp] || send_key_ring(ntp);
                    key_ring_sent[ntp] = true;
                    return true;
                }
            if (std::strcmp(id, ptp_active_field) == 0)
            {
                ok = active_key_sent || send_active_key();
                active_key_sent = true;
                return true;
            }
            if (std::strcmp(id, "assignedAddresses") == 0)
            {
                ok = addresses_sent || send_addresses();
                addresses_sent = true;
                return true;
            }
            return false;
        };
        const auto send_inventory_row = [&](const CompiledField &field)
        {
    JsonBuffer row;
    prefix(row);
    for (const auto &secret : secret_fields)
    {
        if (std::strcmp(field.id, secret.id) != 0)
            continue;
        const bool editable = https && editable_secret_field(secret.field);
        const char *stored = s_state.record.settings.secrets.get(secret.field);
        const char *effective = running.secrets.get(secret.field);
        if (https && secret.field == SecretField::mqtt_username)
        {
            field_header(row, field.id, field.label, field.group, editable ? "live" : "build-only", "text", "stored");
            row.append(",\"requiresAuthorization\":true,\"min\":0,\"max\":%u,\"default\":",
                       static_cast<unsigned>(secret_value_limit));
            row.string(defaults.secrets.get(secret.field));
            row.append(",\"stored\":");
            row.string(stored);
            row.append(",\"effective\":");
            row.string(effective);
            row.append("}");
            return row.send(request) == ESP_OK;
        }
        field_header(row, field.id, field.label, field.group, editable ? "live" : "build-only", "secret",
                     editable_secret_field(secret.field) ? "stored" : "firmware");
        row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s,\"pendingRestart\":%s,\"min\":1,\"max\":%u",
                   defaults.secrets.get(secret.field)[0] ? "true" : "false", stored[0] ? "true" : "false",
                   effective[0] ? "true" : "false", std::strcmp(stored, effective) != 0 ? "true" : "false",
                   static_cast<unsigned>(secret_value_limit));
        if (!editable)
            row.append(",\"reason\":\"%s\"", https ? "This service is not compiled into the firmware." :
                       "Secret changes require HTTPS.");
        row.append("}");
        return row.send(request) == ESP_OK;
    }
    if (std::strcmp(field.id, "PreferIPvX") == 0)
    {
        field_header(row, field.id, field.label, field.group, editable_ip_mode ? "restart" : "build-only", "enum");
        row.append(",\"requiresConfirmation\":true,\"default\":%u,\"stored\":%u,\"effective\":%u,\"choices\":[",
                   defaults.ip_mode, s_state.record.settings.ip_mode, running.ip_mode);
        bool first = true;
        for (const auto &choice : ip_mode_choices)
        {
            if (!supported_ip_mode(choice.value, PreferIPvX, l2_only_supported))
                continue;
            row.append("%s{\"value\":%u,\"label\":", first ? "" : ",", choice.value);
            row.string(choice.label);
            row.append("}");
            first = false;
        }
        row.append("]");
        if (!editable_ip_mode)
            field_text(row, "reason", "This build fixes the available address family.");
        else
            field_text(row, "description", "Layer 2 only requires PTP L2, no IP services and WebUI transports disabled.");
        row.append("}");
        return row.send(request) == ESP_OK;
    }
    for (const auto &service : service_fields)
    {
        if (std::strcmp(field.id, service.id) != 0 || (compiled_services & service.service) == 0)
            continue;
        field_header(row, field.id, field.label, field.group, "live", "bool");
        row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s}",
                   (defaults.services & service.service) != 0 ? "true" : "false",
                   (s_state.record.settings.services & service.service) != 0 ? "true" : "false",
                   (running.services & service.service) != 0 ? "true" : "false");
        return row.send(request) == ESP_OK;
    }
    for (const auto &feature : feature_fields)
    {
        if (std::strcmp(field.id, feature.id) != 0)
            continue;
        const bool live = (feature.feature & live_features) != 0;
        field_header(row, field.id, field.label, field.group, live ? "live" : "restart", "bool");
        row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s",
                   (defaults.features & feature.feature) != 0 ? "true" : "false",
                   (s_state.record.settings.features & feature.feature) != 0 ? "true" : "false",
                   (running.features & feature.feature) != 0 ? "true" : "false");
        field_text(row, "description", field.dependency);
        row.append("}");
        return row.send(request) == ESP_OK;
    }
    for (size_t i = 0; i < network_field_count; ++i)
    {
        const auto &network_field = network_fields[i];
        const auto key = static_cast<NetworkField>(i);
        if (std::strcmp(field.id, network_field.id) != 0 ||
            (PreferIPvX == 2 && key >= NetworkField::ipv4))
            continue;
        field_header(row, field.id, field.label, field.group, "restart", "text");
        row.append(",\"requiresConfirmation\":true,\"min\":%u,\"max\":%u,\"default\":",
                   key == NetworkField::host ? 1u : 0u, network_field.max_length);
        row.string(defaults.network.get(key));
        row.append(",\"stored\":");
        row.string(s_state.record.settings.network.get(key));
        row.append(",\"effective\":");
        row.string(running.network.get(key));
        if (key >= NetworkField::ipv4)
        {
            row.append(",\"linkedIds\":[");
            bool first_link = true;
            for (size_t j = static_cast<size_t>(NetworkField::ipv4); j < network_field_count; ++j)
            {
                if (i == j)
                    continue;
                if (!first_link)
                    row.append(",");
                first_link = false;
                row.string(network_fields[j].id);
            }
            row.append("]");
        }
        row.append("}");
        return row.send(request) == ESP_OK;
    }
    for (const auto &text : device_text_fields)
    {
        if (std::strcmp(field.id, text.id) != 0 || !editable_device_text(text, https))
            continue;
        field_header(row, field.id, field.label, field.group, "live", "text");
        row.append(",\"min\":%u,\"max\":%u,\"default\":", static_cast<unsigned>(text.min_length),
                   static_cast<unsigned>(text.read(defaults.device).size() - 1));
        row.string(text.read(defaults.device).data());
        row.append(",\"stored\":");
        row.string(text.read(s_state.record.settings.device).data());
        row.append(",\"effective\":");
        row.string(text.read(running.device).data());
        if (text.value == mqtt_broker_field.value)
            row.append(",\"requiresAuthorization\":true,\"description\":\"DNS name, IPv4 address, or bracketed IPv6 address. Leave blank to stop connecting.\"");
        else if (text.value == lcd_title_field.value)
            field_text(row, "description", "Displayed when LCD Rows = 4.");
        row.append("}");
        return row.send(request) == ESP_OK;
    }
    if (std::strcmp(field.id, "MQTTPort") == 0)
    {
        field_header(row, field.id, field.label, field.group, https ? "live" : "build-only", "integer", "stored");
        row.append(",\"min\":1,\"max\":65535,\"default\":%u,\"stored\":%u,\"effective\":%u",
                   defaults.device.mqtt_port, s_state.record.settings.device.mqtt_port, running.device.mqtt_port);
        row.append("%s}", https ? ",\"requiresAuthorization\":true" : ",\"reason\":\"Broker destination changes require HTTPS.\"");
        return row.send(request) == ESP_OK;
    }
    if (std::strcmp(field.id, mqtt_broker_field.id) == 0)
    {
        field_header(row, field.id, field.label, field.group, "build-only", "text", "boot");
        row.append(",\"default\":");
        row.string(defaults.device.mqtt_broker.data());
        row.append(",\"stored\":");
        row.string(s_state.record.settings.device.mqtt_broker.data());
        row.append(",\"effective\":");
        row.string(running.device.mqtt_broker.data());
        row.append(",\"reason\":\"Broker destination changes require HTTPS.\"}");
        return row.send(request) == ESP_OK;
    }
    if (std::strcmp(field.id, "MQTTBrokerRetain") == 0)
    {
        field_header(row, field.id, field.label, field.group, "live", "bool");
        row.append(",\"default\":%s,\"stored\":%s,\"effective\":%s}",
                   defaults.device.mqtt_retain ? "true" : "false",
                   s_state.record.settings.device.mqtt_retain ? "true" : "false",
                   running.device.mqtt_retain ? "true" : "false");
        return row.send(request) == ESP_OK;
    }
    if (std::strcmp(field.id, "timeZoneSpec") == 0)
    {
        field_header(row, field.id, field.label, field.group, "live", "text");
        row.append(",\"min\":1,\"max\":127,\"default\":");
        row.string(defaults.time_zone.data());
        row.append(",\"stored\":");
        row.string(s_state.record.settings.time_zone.data());
        row.append(",\"effective\":");
        row.string(running.time_zone.data());
        field_text(row, "description", "POSIX time zone specification, for example UTC0 or EST5EDT,M3.2.0/2,M11.1.0/2.");
        row.append("}");
        return row.send(request) == ESP_OK;
    }
    field_header(row, field.id, field.label, field.group, "build-only", field.type, field.source);
    field_text(row, "unit", field.unit);
    /*
    field_text(row, "legalValues", field.legal != nullptr ? field.legal :
               std::strcmp(field.type, "bool") == 0 ? "Enabled or disabled." :
               field.unit != nullptr && std::strcmp(field.unit, "GPIO") == 0 ? "Board-valid GPIO; optional signals may use -1." : nullptr);
    */        
    field_text(row, "description", field.dependency != nullptr ? field.dependency :
               field.unit != nullptr && std::strcmp(field.unit, "GPIO") == 0 ? "Matched based on ESP32 chip type." : nullptr);
    const auto append_value = [&]
    {
        if (field.text != nullptr)
            row.string(field.text);
        else if (std::strcmp(field.type, "bool") == 0)
            row.append("%s", field.value ? "true" : "false");
        else
            row.append("%lld", static_cast<long long>(field.value));
    };
    row.append(",\"default\":");
    append_value();
    row.append(",\"stored\":null,\"effective\":");
    append_value();
    /*
    if (std::strcmp(field.source, "hardware") != 0)
        field_text(row, "reason", field.reason != nullptr ? field.reason :
                   field.unit != nullptr && std::strcmp(field.unit, "GPIO") == 0 ? "Fixed by the selected board wiring." :
                   "Not editable in this firmware build.");
    */
    row.append("}");
    return row.send(request) == ESP_OK; };
        bool sent = send_compiled_fields([&](const CompiledField &field)
                                         {
            bool ok = true;
            if (send_placed(field.id, ok))
                return ok;
            return std::strcmp(field.type, "slot") == 0 || send_inventory_row(field); }, s_state.chip_revision, s_state.hardware_mac, s_state.revision);
        // Rows missing from inventory.h still appear, after the inventory-ordered rows of their section.
        for (size_t i = 0; sent && i < std::size(editable); ++i)
            if (!editable_sent[i])
                sent = send_editable(editable[i]);
        for (size_t i = 0; sent && i < timing_fields.size(); ++i)
            if (!timing_sent[i])
                sent = send_timing(timing_fields[i]);
        for (const bool ntp : {true, false})
            if (sent && !key_ring_sent[ntp])
                sent = send_key_ring(ntp);
        if (sent && !active_key_sent)
            sent = send_active_key();
        if (sent && !addresses_sent)
            sent = send_addresses();
        if (!sent || httpd_resp_sendstr_chunk(request, "]}") != ESP_OK)
            return ESP_FAIL;
        return httpd_resp_sendstr_chunk(request, nullptr);
    }
}

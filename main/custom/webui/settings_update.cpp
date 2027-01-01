// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Applying, revealing and drafting WebUI settings changes.
#include "internal.h"

namespace webui::detail
{
    namespace
    {
        // Publishes the live timing values and records them as running. Holdover is evaluated statelessly from the
        // PPS age, so a new duration takes effect at the next qualification check without other state changes.
        void apply_live_timing(const Settings &next)
        {
            auto &running = s_state.boot_settings;
            bool ptp_changed[2]{};
            for (const auto &field : timing_fields)
            {
                if (field.value == &TimingSettings::ptp_l2_holdover_us || field.value == &TimingSettings::ptp_l3_holdover_us)
                    continue;
                const int index = std::string_view(field.group) == "PTP L2" ? 0 : std::string_view(field.group) == "PTP L3 UDP Multicast" ? 1
                                                                                                                                          : -1;
                if (index >= 0 && next.timing.*field.value != running.timing.*field.value)
                    ptp_changed[index] = true;
            }
            for (unsigned index = 0; index < 2; ++index)
                if (ptp_changed[index])
                    s_ptp_policy_updating[index].store(true, std::memory_order_release);
            ntpHoldoverDurationUs.store(next.timing.ntp_holdover_us);
            ptpL2HoldoverDurationUs.store(s_ptp_holdover_supported ? next.timing.ptp_l2_holdover_us : 0);
            ptpL3UdpHoldoverDurationUs.store(s_ptp_holdover_supported ? next.timing.ptp_l3_holdover_us : 0);
            running.timing.ntp_holdover_us = next.timing.ntp_holdover_us;
            periodicGNSSRefreshEveryThisNumberOfMinutes.store(next.timing.gnss_refresh_minutes);
            webuiRgbLedBrightnessPercent.store(next.timing.rgb_led_brightness_percent, std::memory_order_release);
            webuiButtonRestartHoldSeconds.store(next.timing.button_restart_hold_seconds, std::memory_order_release);
            webuiButtonUptimeDisplaySeconds.store(next.timing.button_uptime_display_seconds, std::memory_order_release);
            if (next.keys.ntp != running.keys.ntp)
            {
                ntp_auth_set_keys(next.keys.ntp.keys.data(), next.keys.ntp.count);
                running.keys.ntp = next.keys.ntp;
            }
            running.timing.ptp_l2_holdover_us = next.timing.ptp_l2_holdover_us;
            running.timing.ptp_l3_holdover_us = next.timing.ptp_l3_holdover_us;
            if (next.keys.ptp != running.keys.ptp)
            {
                ptp_l2_auth_publish_keys(next.keys.ptp_active);
                running.keys.ptp = next.keys.ptp;
            }
            else
                publish_ptp_active_key(next.keys.ptp_active);
            running.keys.ptp_active = next.keys.ptp_active;
            ptpL2Domain = static_cast<int>(next.timing.ptp_l2_domain);
            ptpL2LogSyncInterval = static_cast<int>(next.timing.ptp_l2_sync_log);
            ptpL2LogAnnounceInterval = static_cast<int>(next.timing.ptp_l2_announce_log);
            ptpL2Priority1 = static_cast<int>(next.timing.ptp_l2_priority1);
            ptpL2Priority2 = static_cast<int>(next.timing.ptp_l2_priority2);
            ptpL2FollowerTimeoutSeconds = static_cast<int>(next.timing.ptp_l2_follower_timeout);
            ptpL2ForeignAnnounceTimeoutSeconds = static_cast<int>(next.timing.ptp_l2_foreign_timeout);
            ptpL2MasterSelectionEnabled = next.timing.ptp_l2_ranked != 0;
            ptpL2AuthenticationSpp = static_cast<int>(next.timing.ptp_l2_spp);
            if (next.timing.ptp_l2_auth_enabled)
            {
                ptpL2AuthenticationEnabled = true;
                ptpL2AuthenticationRequired = next.timing.ptp_l2_auth_required != 0;
            }
            else
            {
                ptpL2AuthenticationRequired = false;
                ptpL2AuthenticationEnabled = false;
            }
            ptpL3UdpDomain = static_cast<int>(next.timing.ptp_l3_domain);
            ptpL3UdpLogSyncInterval = static_cast<int>(next.timing.ptp_l3_sync_log);
            ptpL3UdpLogAnnounceInterval = static_cast<int>(next.timing.ptp_l3_announce_log);
            ptpL3UdpPriority1 = static_cast<int>(next.timing.ptp_l3_priority1);
            ptpL3UdpPriority2 = static_cast<int>(next.timing.ptp_l3_priority2);
            ptpL3UdpFollowerTimeoutSeconds = static_cast<int>(next.timing.ptp_l3_follower_timeout);
            ptpL3UdpForeignAnnounceTimeoutSeconds = static_cast<int>(next.timing.ptp_l3_foreign_timeout);
            ptpL3UdpMasterSelectionEnabled = next.timing.ptp_l3_ranked != 0;
            for (const auto &field : timing_fields)
                if (live_timing_field(field) && std::string_view(field.group) != "MQTT")
                    running.timing.*field.value = next.timing.*field.value;
            for (unsigned index = 0; index < 2; ++index)
                if (ptp_changed[index])
                {
                    s_service_generations[index + 1].fetch_add(1, std::memory_order_acq_rel);
                    s_ptp_policy_updating[index].store(false, std::memory_order_release);
                }
        }
    }

    esp_err_t update_settings(httpd_req_t *request, Transport transport, const Form &form)
    {
        const char *revision = form.find("revision");
        const char *action = form.find("action");
        const char *confirm = form.find("confirm");
        const bool confirmed = confirm != nullptr && std::strcmp(confirm, "yes") == 0;
        if (revision == nullptr || std::strcmp(revision, s_state.revision) != 0)
            return error(request, "409 Conflict", "Settings changed in another session. Refresh before retrying.");
        if (action == nullptr)
            return error(request, "400 Bad Request", "Missing settings action.");
        if (std::strcmp(action, "reboot") == 0)
        {
            if (!confirmed || form.count != 4 || form.find("password") == nullptr)
                return error(request, "400 Bad Request", "Confirm restart and supply administrator authorization.");
            esp_err_t response = ESP_OK;
            if (!authorize_sensitive(request, transport, form.find("password"), response))
                return response;
            invalidate_sessions();
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            response = json_response(request, "{\"restarting\":true}");
            if (response == ESP_OK)
            {
                s_state.restart_reason = "User_requested_restart_from_WebUI";
                s_state.reboot_at.store(esp_timer_get_time() + second);
            }
            return response;
        }
        const bool restart = std::strcmp(action, "restart") == 0;
        const bool reset = std::strcmp(action, "defaults") == 0;
        if (!restart && !reset && std::strcmp(action, "apply") != 0)
            return error(request, "400 Bad Request", "Unknown settings action.");
        Record candidate = s_state.record;
        char cookie[128];
        if (reset)
        {
            if (transport != Transport::https)
                return error(request, "403 Forbidden", "Factory reset requires HTTPS or the physical console.");
            if (!confirmed || form.count != 4 || form.find("password") == nullptr)
                return error(request, "400 Bad Request", "Confirm reset and supply administrator authorization.");
            esp_err_t response = ESP_OK;
            if (!authorize_sensitive(request, transport, form.find("password"), response))
                return response;
            candidate.settings = s_state.defaults;
        }
        else
        {
            for (size_t i = 0; i < form.count; ++i)
            {
                const auto &pair = form.fields[i];
                if (std::strcmp(pair.name, "revision") == 0 || std::strcmp(pair.name, "action") == 0 ||
                    std::strcmp(pair.name, "confirm") == 0 || std::strcmp(pair.name, "password") == 0)
                    continue;
                bool accepted = false;
                const bool ntp_keys = std::strcmp(pair.name, ntp_key_field) == 0;
                const bool ptp_keys = std::strcmp(pair.name, ptp_key_field) == 0;
                const bool active_key = std::strcmp(pair.name, ptp_active_field) == 0;
                for (const auto &secret : secret_fields)
                {
                    if (std::strcmp(pair.name, secret.id) != 0)
                        continue;
                    if (transport != Transport::https)
                        return error(request, "403 Forbidden", "Secret changes require HTTPS.");
                    if (!editable_secret_field(secret.field) || !assign_secret(candidate.settings.secrets, secret.field, pair.value))
                        return error(request, "400 Bad Request", "Invalid or unavailable secret setting; no changes saved.");
                    accepted = true;
                    break;
                }
                if (accepted)
                    continue;
                if (std::strcmp(pair.name, "timeZoneSpec") == 0)
                {
                    if (!assign_time_zone(candidate.settings, pair.value))
                        return error(request, "400 Bad Request", "Invalid time zone specification; no changes saved.");
                    continue;
                }
                for (const auto &field : device_text_fields)
                {
                    if (std::strcmp(pair.name, field.id) != 0)
                        continue;
                    if (field.value == mqtt_broker_field.value && transport != Transport::https)
                        return error(request, "403 Forbidden", "Broker destination changes require HTTPS.");
                    if (!editable_device_text(field, transport == Transport::https) ||
                        !assign_device_text(candidate.settings.device, field, pair.value))
                        return error(request, "400 Bad Request", "Invalid or unavailable text setting; no changes saved.");
                    accepted = true;
                    break;
                }
                if (accepted)
                    continue;
                if (std::strcmp(pair.name, "MQTTPort") == 0)
                {
                    uint32_t port = 0;
                    if (transport != Transport::https)
                        return error(request, "403 Forbidden", "Broker destination changes require HTTPS.");
                    if (!parse_key_id(pair.value, port) || port == 0 || port > UINT16_MAX)
                        return error(request, "400 Bad Request", "Invalid or unavailable MQTT port; no changes saved.");
                    candidate.settings.device.mqtt_port = static_cast<uint16_t>(port);
                    continue;
                }
                if (std::strcmp(pair.name, "MQTTBrokerRetain") == 0)
                {
                    if ((std::strcmp(pair.value, "0") != 0 && std::strcmp(pair.value, "1") != 0))
                        return error(request, "400 Bad Request", "Invalid or unavailable MQTT retain setting; no changes saved.");
                    candidate.settings.device.mqtt_retain = pair.value[0] == '1';
                    continue;
                }
                if (std::strcmp(pair.name, "PreferIPvX") == 0)
                {
                    uint32_t mode = 0;
                    if (!editable_ip_mode || !parse_key_id(pair.value, mode) || !supported_ip_mode(mode, PreferIPvX, l2_only_supported))
                        return error(request, "400 Bad Request", "IP mode is not available in this firmware build; no changes saved.");
                    candidate.settings.ip_mode = static_cast<uint8_t>(mode);
                    continue;
                }
                if (ntp_keys || ptp_keys || active_key)
                {
                    if (transport != Transport::https)
                        return error(request, "403 Forbidden", "Symmetric-key changes require HTTPS.");
                    if (active_key)
                        accepted = parse_key_id(pair.value, candidate.settings.keys.ptp_active);
                    else
                    {
                        auto &ring = ntp_keys ? candidate.settings.keys.ntp : candidate.settings.keys.ptp;
                        const auto &previous = ntp_keys ? s_state.record.settings.keys.ntp : s_state.record.settings.keys.ptp;
                        accepted = replace_keys(pair.value, previous, ring, ntp_keys ? UINT16_MAX : UINT32_MAX, true);
                    }
                    if (!accepted)
                        return error(request, "400 Bad Request", "Invalid symmetric-key proposal; no changes saved.");
                    continue;
                }
                for (const auto &field : editable)
                {
                    if (std::strcmp(pair.name, field.id) != 0)
                        continue;
                    unsigned value = 0;
                    bool numeric = *pair.value != '\0';
                    for (const char *p = pair.value; *p && numeric; ++p)
                    {
                        numeric = *p >= '0' && *p <= '9' && value <= 60;
                        if (numeric)
                            value = value * 10 + (*p - '0');
                    }
                    accepted = numeric && set_field(candidate.settings, field.field, value);
                    break;
                }
                for (const auto &field : timing_fields)
                {
                    if (std::strcmp(pair.name, field.id) != 0)
                        continue;
                    uint32_t value = 0;
                    accepted = timing_availability(field).editable && parse_key_id(pair.value, value) &&
                               value <= timing_maximum(field) &&
                               set_timing_field(candidate.settings.timing, field, value);
                    break;
                }
                for (const auto &field : service_fields)
                {
                    if (std::strcmp(pair.name, field.id) != 0)
                        continue;
                    if ((compiled_services & field.service) != 0 && (std::strcmp(pair.value, "0") == 0 || std::strcmp(pair.value, "1") == 0))
                    {
                        if (pair.value[0] == '1')
                            candidate.settings.services |= field.service;
                        else
                            candidate.settings.services &= ~field.service;
                        accepted = true;
                    }
                    break;
                }
                for (const auto &field : feature_fields)
                {
                    if (accepted || std::strcmp(pair.name, field.id) != 0)
                        continue;
                    if (std::strcmp(pair.value, "0") == 0 || std::strcmp(pair.value, "1") == 0)
                    {
                        if (pair.value[0] == '1')
                            candidate.settings.features |= field.feature;
                        else
                            candidate.settings.features &= static_cast<uint16_t>(~field.feature);
                        accepted = true;
                    }
                    break;
                }
                for (size_t index = 0; !accepted && index < network_field_count; ++index)
                {
                    if (std::strcmp(pair.name, network_fields[index].id) != 0)
                        continue;
                    if (PreferIPvX != 2 || index < static_cast<size_t>(NetworkField::ipv4))
                        accepted = assign_network_value(candidate.settings.network, index, pair.value, std::strlen(pair.value));
                    break;
                }
                if (!accepted)
                    return error(request, "400 Bad Request", "Unknown, read-only or invalid setting; no changes saved.");
            }
        }
        if (const char *problem = validate_network(candidate.settings.network); problem != nullptr)
            return error(request, "400 Bad Request", problem);
        auto &next = candidate.settings;
        const auto &stored = s_state.record.settings;
        if (!valid_mqtt_broker(next.device.mqtt_broker.data()))
            return error(request, "400 Bad Request", "Use a broker DNS name, IPv4 address, or bracketed IPv6 address.");
        const bool broker_destination_change = next.device.mqtt_broker != stored.device.mqtt_broker ||
                                               next.device.mqtt_port != stored.device.mqtt_port;
        // New HTTP bypass consent is persisted only after administrator authorization below.
        next.http_bypass_confirmed = !next.login_required && next.http_enabled ? 1 : 0;
        if (const char *problem = access_problem(candidate); problem != nullptr)
            return error(request, "400 Bad Request", problem);
        if (next.enabled == webui_external_switch && stored.enabled != webui_external_switch && !external_switch_on())
            return error(request, "400 Bad Request",
                         "The WebUI external switch must be on to select Enabled by external switch. Turn it on and try again.");
        if (const char *problem = key_problem(next); problem != nullptr)
            return error(request, "400 Bad Request", problem);
        const uint8_t newly_enabled = next.services & ~s_state.boot_settings.services;
        const bool live_apply = !restart && (!reset || !next.differs_at_restart(s_state.boot_settings));
        if (live_apply && (newly_enabled & ~s_ready_services.load(std::memory_order_acquire)) != 0)
            return error(request, "400 Bad Request", "Time service is not ready. Wait for startup or check the serial console for initialization errors.");
        if (live_apply && next.services != s_state.boot_settings.services &&
            ((next.services & (ntp_service | ptp_l3_service)) != 0 && s_state.boot_settings.ip_mode == 7))
            return error(request, "400 Bad Request", "IP time services require restarting into an IP-enabled network mode first.");
        if (live_apply && next.ntp_authentication_enabled &&
            (!s_state.boot_settings.ntp_authentication_enabled ||
             (next.ntp_authentication_required && !s_state.boot_settings.ntp_authentication_required) ||
             (newly_enabled & ntp_service) != 0) &&
            (next.services & ntp_service) != 0 && (!ntp_auth_ready() || next.keys.ntp.count == 0))
            return error(request, "400 Bad Request", "NTP authentication needs an available crypto service and at least one key.");
        if (live_apply && (next.features & feature_mqtt) != 0 && s_state.boot_settings.ip_mode == 7)
            return error(request, "400 Bad Request", "MQTT requires restarting into an IP-enabled network mode first.");
        if (live_apply && (next.features & feature_mqtt) != 0 &&
            (s_state.boot_settings.features & feature_mqtt) == 0 && !s_mqtt_ready.load(std::memory_order_acquire))
            return error(request, "400 Bad Request", "MQTT is not ready. Wait for startup or check the serial console for initialization errors.");
        if (live_apply && (next.features & feature_ote) != 0 &&
            next.secrets.get(SecretField::ote_password)[0] != '\0' &&
            ((s_state.boot_settings.features & feature_ote) == 0 ||
             next.secrets.values[static_cast<size_t>(SecretField::ote_password)] !=
                 s_state.boot_settings.secrets.values[static_cast<size_t>(SecretField::ote_password)]))
        {
            if (s_state.boot_settings.ip_mode == 7)
                return error(request, "400 Bad Request", "OTE requires restarting into an IP-enabled network mode first.");
            if (!s_ote_ready.load(std::memory_order_acquire))
                return error(request, "400 Bad Request", "OTE is not ready. Wait for startup or check the serial console for initialization errors.");
            const auto port = s_state.boot_settings.timing.ote_port;
            if ((s_state.boot_settings.http_enabled && port == 80) || (s_state.boot_settings.https_enabled && port == 443))
                return error(request, "400 Bad Request", "The running OTE port conflicts with a WebUI listener. Restart with a different port first.");
        }
        if (live_apply && next.timing.ptp_l2_auth_enabled && next.keys.ptp.count != 0 &&
            (!s_state.boot_settings.timing.ptp_l2_auth_enabled ||
             (next.timing.ptp_l2_auth_required && !s_state.boot_settings.timing.ptp_l2_auth_required) ||
             (newly_enabled & ptp_l2_service) != 0) &&
            next.keys.ptp == s_state.boot_settings.keys.ptp && !ptp_l2_auth_available())
            return error(request, "400 Bad Request", "PTP authentication needs an available crypto service. Check the serial console.");
        if (const char *problem = service_problem(next); problem != nullptr)
            return error(request, "400 Bad Request", problem);
        const bool access_change = next.http_enabled != stored.http_enabled || next.https_enabled != stored.https_enabled ||
                                   next.login_required != stored.login_required;
        if ((restart || candidate.settings.enabled != s_state.record.settings.enabled ||
             next.network != stored.network || next.ip_mode != stored.ip_mode || access_change || broker_destination_change) &&
            !confirmed)
            return error(request, "400 Bad Request", "Confirm restart or management address change. Use serial recovery if access is lost.");
        const bool sensitive_change = !reset && (next.keys != stored.keys ||
                                                 std::strcmp(next.secrets.get(SecretField::mqtt_username),
                                                             stored.secrets.get(SecretField::mqtt_username)) != 0 ||
                                                 broker_destination_change || next.login_required != stored.login_required ||
                                                 next.http_bypass_confirmed != stored.http_bypass_confirmed ||
                                                 (access_change && !s_state.boot_settings.login_required));
        if (sensitive_change && transport != Transport::https)
            return error(request, "403 Forbidden", "This change requires HTTPS or the physical console.");
        // A WebUI restart always requires administrator authorization, even without sensitive changes.
        if (sensitive_change || restart)
        {
            esp_err_t response = ESP_OK;
            if (!authorize_sensitive(request, transport, form.find("password"), response))
                return response;
        }
        const bool stage_ptp_keys = live_apply && next.keys.ptp != s_state.boot_settings.keys.ptp;
        if (stage_ptp_keys && !ptp_l2_auth_stage_keys(next.keys.ptp.keys.data(), next.keys.ptp.count, next.keys.ptp_active))
            return error(request, "503 Service Unavailable", "PTP keys could not be prepared; no changes saved.");
        const bool reset_certificate = reset && s_state.record.settings.certificate_slot != 0;
        if (reset)
        {
            CertificateInfo info;
            if (reset_certificate && inspect_identity(s_state.identity.certificate, s_state.identity.private_key, 0, info) != ESP_OK)
            {
                if (stage_ptp_keys)
                    ptp_l2_auth_discard_staged_keys();
                return error(request, "500 Internal Server Error", "Defaults not saved: the retained self-signed identity is invalid.");
            }
            if (!provision_password(candidate))
            {
                if (stage_ptp_keys)
                    ptp_l2_auth_discard_staged_keys();
                return error(request, "500 Internal Server Error", "Defaults could not be saved.");
            }
            invalidate_sessions();
            set_session_cookie(request, transport, nullptr, cookie);
        }
        else if (candidate.settings != s_state.record.settings && !commit(candidate))
        {
            if (stage_ptp_keys)
                ptp_l2_auth_discard_staged_keys();
            return error(request, "500 Internal Server Error", "Settings could not be saved.");
        }
        const bool reset_needs_restart = reset && candidate.settings.differs_at_restart(s_state.boot_settings);
        const bool reboot = restart || reset_needs_restart;
        // A restart applies every proposal the session can see and a reset discards them all, so
        // neither leaves those proposals to keep. HTTP sessions cannot see HTTPS-only proposals.
        if (reset || restart)
            erase_drafts(reset || transport == Transport::https);
        if (!reboot)
        {
            apply_live_timing(next);
            apply_live_mqtt(next);
            apply_live_ote(next);
            if (next.ntp_authentication_enabled)
            {
                ntpAuthenticationEnabled = true;
                ntpAuthenticationRequired = next.ntp_authentication_required != 0;
            }
            else
            {
                ntpAuthenticationRequired = false;
                ntpAuthenticationEnabled = false;
            }
            s_state.boot_settings.ntp_authentication_enabled = next.ntp_authentication_enabled;
            s_state.boot_settings.ntp_authentication_required = next.ntp_authentication_required;
            apply_live_services(next.services);
            s_state.boot_settings.services = next.services;
            if (!apply_live_display(next))
                return error(request, "500 Internal Server Error", "Settings saved, but the local time zone could not be applied. Restart to retry.");
        }
        if (reboot)
        {
            invalidate_sessions();
            set_session_cookie(request, transport, nullptr, cookie);
        }
        const auto response = json_response(request, reboot ? "{\"restarting\":true}" : reset_certificate ? "{\"reconnect\":true}"
                                                                                                          : "{\"saved\":true}");
        if (reboot && response == ESP_OK)
        {
            s_state.restart_reason = "User_requested_restart_from_WebUI";
            s_state.reboot_at.store(esp_timer_get_time() + second);
        }
        else if (reset_certificate)
            s_state.reload_certificate.store(true);
        return response;
    }

    esp_err_t reveal_key(httpd_req_t *request, Transport transport, const Form &form)
    {
        if (transport != Transport::https)
            return error(request, "403 Forbidden", "Symmetric-key reveal requires HTTPS.");
        const char *revision = form.find("revision");
        const char *ring = form.find("ring");
        const char *id_text = form.find("id");
        const char *source = form.find("source");
        const bool all = source != nullptr && std::strcmp(source, "all") == 0;
        uint32_t id = 0;
        if (form.count != 2 + size_t(id_text != nullptr) + size_t(source != nullptr) ||
            revision == nullptr || ring == nullptr ||
            (all ? id_text != nullptr : id_text == nullptr || !parse_key_id(id_text, id)))
            return error(request, "400 Bad Request", "Invalid symmetric-key request.");
        if (std::strcmp(revision, s_state.revision) != 0)
            return error(request, "409 Conflict", "Settings changed in another session. Refresh before retrying.");
        if (std::strcmp(ring, "MQTTPassword") == 0 || std::strcmp(ring, "OTEPassword") == 0)
        {
            const auto field = std::strcmp(ring, "OTEPassword") == 0 ? SecretField::ote_password : SecretField::mqtt_password;
            if (!all || !editable_secret_field(field))
                return error(request, "400 Bad Request", "Invalid or unavailable password request.");
            JsonBuffer body;
            body.append("{\"default\":");
            body.string(s_state.defaults.secrets.get(field));
            body.append(",\"stored\":");
            body.string(s_state.record.settings.secrets.get(field));
            body.append("}");
            return body.send_sensitive_response(request);
        }
        const bool ntp = std::strcmp(ring, ntp_key_field) == 0;
        if (!ntp && std::strcmp(ring, ptp_key_field) != 0)
            return error(request, "400 Bad Request", "Unknown symmetric-key ring.");
        if (source != nullptr && !all && std::strcmp(source, "default") != 0 &&
            std::strcmp(source, "stored") != 0 && std::strcmp(source, "effective") != 0)
            return error(request, "400 Bad Request", "Unknown symmetric-key source.");
        esp_err_t response = ESP_OK;
        if (all)
        {
            char body[sizeof("{\"default\":[],\"stored\":[],\"effective\":[]}") + 3 * key_limit * (key_size + 3)];
            size_t length = 0;
            const auto add = [&](const char *text)
            {
                const int written = std::snprintf(body + length, sizeof(body) - length, "%s", text);
                length += static_cast<size_t>(std::max(written, 0));
            };
            const struct
            {
                const char *prefix;
                const KeyRing *keys;
            } sources[] = {
                {"{\"default\":[", ntp ? &s_state.defaults.keys.ntp : &s_state.defaults.keys.ptp},
                {"],\"stored\":[", ntp ? &s_state.record.settings.keys.ntp : &s_state.record.settings.keys.ptp},
                {"],\"effective\":[", ntp ? &s_state.boot_settings.keys.ntp : &s_state.boot_settings.keys.ptp}};
            for (const auto &[prefix, keys] : sources)
            {
                add(prefix);
                bool first = true;
                for (const auto &key : keys->entries())
                {
                    add(first ? "\"" : ",\"");
                    add(key.key_value);
                    add("\"");
                    first = false;
                }
            }
            add("]}");
            response = json_response(request, body);
            mbedtls_platform_zeroize(body, sizeof(body));
            return response;
        }
        const auto &keys = source != nullptr && std::strcmp(source, "default") == 0 ? s_state.defaults.keys : source != nullptr && std::strcmp(source, "effective") == 0 ? s_state.boot_settings.keys
                                                                                                                                                                         : s_state.record.settings.keys;
        const auto *key = (ntp ? keys.ntp : keys.ptp).find(id);
        if (key == nullptr)
            return error(request, "404 Not Found", "That key is not stored.");
        char body[sizeof("{\"value\":\"\"}") + key_size];
        std::snprintf(body, sizeof(body), "{\"value\":\"%s\"}", key->key_value);
        response = json_response(request, body);
        mbedtls_platform_zeroize(body, sizeof(body));
        return response;
    }

    esp_err_t drafts_response(httpd_req_t *request, Transport transport)
    {
        constexpr size_t value_capacity = std::max(max_draft_sizes[0], max_draft_sizes[1]);
        constexpr size_t body_capacity = sizeof("{\"drafts\":\"\",\"secretDrafts\":\"\"}") +
                                         2 * (max_draft_sizes[0] + max_draft_sizes[1]);
        const std::unique_ptr<char[]> buffer{new (std::nothrow) char[value_capacity + body_capacity]};
        if (!buffer)
            return error(request, "503 Service Unavailable", "WebUI is low on memory. Retry shortly.");
        char *const value = buffer.get();
        char *const body = value + value_capacity;
        size_t length = 0;
        const auto add = [&](const char *text)
        {
            while (*text)
                body[length++] = *text++;
        };
        add("{");
        const size_t count = transport == Transport::https ? std::size(draft_keys) : 1;
        for (size_t index = 0; index < count; ++index)
        {
            size_t size = max_draft_sizes[index];
            // Unreadable proposals are dropped rather than blocking Settings.
            if (read_drafts(index, value, size) != ESP_OK ||
                std::any_of(value, value + size, [](char c)
                            { return static_cast<unsigned char>(c) < 0x20; }))
                size = 0;
            add(index == 0 ? "\"" : ",\"");
            add(draft_fields[index]);
            add("\":\"");
            for (size_t i = 0; i < size; ++i)
            {
                if (value[i] == '"' || value[i] == '\\')
                    body[length++] = '\\';
                body[length++] = value[i];
            }
            add("\"");
        }
        add("}");
        body[length] = '\0';
        const auto response = json_response(request, body);
        mbedtls_platform_zeroize(buffer.get(), value_capacity + body_capacity);
        return response;
    }

    esp_err_t save_drafts(httpd_req_t *request, Transport transport, const Form &form, Session &session)
    {
        const char *values[std::size(draft_fields)]{};
        size_t supplied = 0;
        for (size_t index = 0; index < std::size(draft_fields); ++index)
        {
            values[index] = form.find(draft_fields[index]);
            supplied += values[index] != nullptr ? 1 : 0;
        }
        // A page being signed out by another sign-in sends its final proposals with handoff=1.
        const char *handoff = form.find("handoff");
        if (handoff != nullptr && std::strcmp(handoff, "1") != 0)
            return error(request, "400 Bad Request", "Invalid proposal storage request.");
        supplied += handoff != nullptr ? 1 : 0;
        if ((values[0] == nullptr && (handoff == nullptr || values[1] != nullptr)) || form.count != supplied)
            return error(request, "400 Bad Request", "Invalid proposal storage request.");
        if (values[1] != nullptr && transport != Transport::https)
            return error(request, "403 Forbidden", "Credential and key proposals require HTTPS.");
        for (size_t index = 0; index < std::size(values); ++index)
        {
            const char *text = values[index];
            const size_t size = text == nullptr ? 0 : std::strlen(text);
            if (size > max_draft_sizes[index] || std::any_of(text, text + size, [](char c)
                                                             { return static_cast<unsigned char>(c) < 0x20; }))
                return error(request, "400 Bad Request", "Proposals are too large or contain control characters; nothing saved.");
        }
        for (size_t index = 0; index < std::size(values); ++index)
        {
            if (values[index] == nullptr)
                continue;
            const auto result = store_drafts(index, values[index]);
            if (result == ESP_ERR_NVS_NOT_ENOUGH_SPACE)
                return error(request, "507 Insufficient Storage", "Device storage is full; proposals were not saved.");
            if (result != ESP_OK)
                return error(request, "500 Internal Server Error", "Proposals could not be saved.");
        }
        if (handoff != nullptr && handoff_target(session))
        {
            replace_session(session);
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            return json_response(request, "{\"saved\":true,\"signedOut\":true}");
        }
        return json_response(request, "{\"saved\":true}");
    }
}

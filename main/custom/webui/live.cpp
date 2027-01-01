// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Live status, history and home page responses.
#include "internal.h"

namespace webui::detail
{
    namespace
    {
        esp_err_t send_followers(httpd_req_t *request, bool udp, size_t count, int64_t now)
        {
            if (httpd_resp_sendstr_chunk(request, udp ? ",\"ptpL3Followers\":[" : ",\"ptpL2Followers\":[") != ESP_OK)
                return ESP_FAIL;
            bool first = true;
            for (size_t i = 0; i < count; ++i)
            {
                const auto &follower = s_state.follower_scratch[i];
                if ((follower.transport != 0) != udp)
                    continue;

                JsonBuffer entry;
                entry.append("%s{\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\"", first ? "" : ",",
                             follower.mac[0], follower.mac[1], follower.mac[2], follower.mac[3], follower.mac[4], follower.mac[5]);
                first = false;
                char identity[21];
                encode_hex(follower.identity, sizeof(follower.identity), identity);
                const uint64_t age_us = static_cast<uint64_t>(now - follower.last_seen_us);
                entry.append(",\"portIdentity\":\"%s\",\"ageSeconds\":%llu", identity,
                             static_cast<unsigned long long>(age_us / second));
                if (follower.timeout_us > 0)
                    entry.append(",\"agePercentOfTimeout\":%llu",
                                 static_cast<unsigned long long>(age_us * 100 / follower.timeout_us));
                if (udp)
                {
                    const int address_family = follower.transport == 1 ? AF_INET : AF_INET6;
                    const size_t address_length = follower.transport == 1 ? 4 : 16;
                    entry.append(",\"family\":\"IPv%d\"", follower.transport == 1 ? 4 : 6);
                    if (follower.source_ip_length == address_length)
                    {
                        char address[INET6_ADDRSTRLEN]{};
                        if (inet_ntop(address_family, follower.source_ip, address, sizeof(address)) != nullptr)
                            entry.append(",\"address\":\"%s\"", address);
                    }
                }
                entry.append("}");
                if (entry.send(request) != ESP_OK)
                    return ESP_FAIL;
            }
            return httpd_resp_sendstr_chunk(request, "]");
        }

        void record_history_sample(const Status &status, int64_t now, int32_t l2, int32_t l3)
        {
            const uint32_t requests = s_history_ntp_requests.exchange(0, std::memory_order_relaxed);
            const int64_t ntp_requests = service_enabled(ntp_service) ? static_cast<int64_t>(requests) : -1;
            s_state.history.push({now, status.utc_epoch, ntp_requests, status.synchronized, l2, l3, status.satellites});
        }

        bool history_sample_due(std::time_t utc, std::time_t handled_minute)
        {
            return utc > 0 && utc / 60 != handled_minute;
        }
    }

    void sample_history_if_due(std::time_t &handled_minute)
    {
        const auto utc = s_state.utc_now();
        if (utc <= 0)
            return;
        if (handled_minute == -1)
            handled_minute = utc / 60 - (utc % 60 <= 1 ? 1 : 0);
        if (!history_sample_due(utc, handled_minute))
            return;
        const RequestLock lock;
        if (!lock.acquired || s_state.reboot_at.load() != 0)
            return;
        const auto status = s_state.status();
        if (!history_sample_due(status.utc_epoch, handled_minute))
            return;

        int64_t now = esp_timer_get_time();
        const size_t count = s_state.followers(now, s_state.follower_scratch.data(), s_state.follower_scratch.size());
        int32_t l2 = -1;
        int32_t l3 = -1;
        if (count != SIZE_MAX)
        {
            if (service_enabled(ptp_l2_service))
                l2 = 0;
            if (service_enabled(ptp_l3_service))
                l3 = 0;
            for (size_t i = 0; i < count; ++i)
            {
                if (s_state.follower_scratch[i].transport == 0)
                    ++l2;
                else
                    ++l3;
            }
        }
        record_history_sample(status, now, l2, l3);
        handled_minute = status.utc_epoch / 60;
    }

    namespace
    {
        void history_fields(JsonBuffer &entry, const HistorySample &sample)
        {
            if (sample.ntp_requests >= 0)
                entry.append(",\"ntpRequests\":%lld", static_cast<long long>(sample.ntp_requests));
            if (sample.satellites >= 0)
                entry.append(",\"satellites\":%ld", static_cast<long>(sample.satellites));
            if (sample.follower_count_l2 >= 0)
                entry.append(",\"ptpL2Followers\":%ld", static_cast<long>(sample.follower_count_l2));
            if (sample.follower_count_l3 >= 0)
                entry.append(",\"ptpL3Followers\":%ld", static_cast<long>(sample.follower_count_l3));
        }
    }

    esp_err_t live_response(httpd_req_t *request)
    {
        const Status status = s_state.status();
        const int64_t now = esp_timer_get_time();
        // Live Action polls at the refresh rate; treat it as open until the browser's stale-sample window lapses.
        s_live_action_until_us.store(now + (2 * static_cast<int64_t>(s_state.record.settings.refresh_seconds) + 1) * second,
                                     std::memory_order_relaxed);
        secure_headers(request);
        httpd_resp_set_type(request, "application/json");
        JsonBuffer json;
        json.append("{\"sampleUs\":%lld,\"synchronized\":%s,\"satellites\":%ld,\"dateTime\":",
                    static_cast<long long>(now), status.synchronized ? "true" : "false",
                    static_cast<long>(status.satellites));
        json.string(status.date_time);
        json.append(",\"showDateBeforeTime\":%s", status.show_date_before_time ? "true" : "false");
        json.append(",\"gnssInitiallySynchronized\":%s,\"ppsInitiallyDisciplined\":%s",
                    status.gnss_initially_synchronized ? "true" : "false",
                    status.pps_initially_disciplined ? "true" : "false");
        json.append(",\"ppsState\":");
        json.string(status.pps_state);
        json.append(",\"ntpEnabled\":%s,\"ptpL2Enabled\":%s,\"ptpL3Enabled\":%s,\"mqttEnabled\":%s,\"mqttState\":",
                    service_enabled(ntp_service) ? "true" : "false", service_enabled(ptp_l2_service) ? "true" : "false",
                    service_enabled(ptp_l3_service) ? "true" : "false", feature_enabled(feature_mqtt) ? "true" : "false");
        json.string(status.mqtt_state);
        if (status.ntp_rate >= 0)
            json.append(",\"ntpRate\":%ld", static_cast<long>(status.ntp_rate));
        if (status.mqtt_queued >= 0)
            json.append(",\"mqttQueued\":%ld", static_cast<long>(status.mqtt_queued));
        if (status.mqtt_next_seconds >= 0)
            json.append(",\"nextPublicationSeconds\":%ld", static_cast<long>(status.mqtt_next_seconds));
        else
            json.append(",\"nextPublicationSeconds\":null");
        const auto timing = [&](const char *name, const ServiceTiming &value)
        {
            json.append(",\"%sState\":", name);
            json.string(value.state);
            if (value.remaining_seconds >= 0)
                json.append(",\"%sHoldoverRemainingSeconds\":%ld", name, static_cast<long>(value.remaining_seconds));
        };
        if (service_enabled(ntp_service))
            timing("ntp", status.ntp);
        if (service_enabled(ptp_l2_service))
            timing("ptpL2", status.ptp_l2);
        if (service_enabled(ptp_l3_service))
            timing("ptpL3", status.ptp_l3);
        if (json.send(request) != ESP_OK)
            return ESP_FAIL;

        if (httpd_resp_sendstr_chunk(request, ",\"satelliteDetails\":") != ESP_OK)
            return ESP_FAIL;
        if (!status.satellite_details_enabled)
        {
            if (httpd_resp_sendstr_chunk(request, "null") != ESP_OK)
                return ESP_FAIL;
        }
        else if (!status.satellite_details_reported)
        {
            if (httpd_resp_sendstr_chunk(request, "{\"available\":true,\"reported\":false}") != ESP_OK)
                return ESP_FAIL;
        }
        else
        {
            const auto &snapshot = status.satellite_details;
            const int64_t age_us = now >= snapshot.received_us ? now - snapshot.received_us : 0;
            JsonBuffer satellite_header;
            satellite_header.append("{\"available\":true,\"reported\":true,\"generation\":%lu,\"ageUs\":%lld,"
                                    "\"truncated\":%s,\"satellites\":[",
                                    static_cast<unsigned long>(snapshot.generation),
                                    static_cast<long long>(age_us), snapshot.truncated ? "true" : "false");
            if (satellite_header.send(request) != ESP_OK)
                return ESP_FAIL;
            for (uint8_t i = 0; i < snapshot.count; ++i)
            {
                const auto &satellite = snapshot.satellites[i];
                JsonBuffer entry;
                entry.append("%s{\"constellation\":%u,\"id\":%u,\"cno\":",
                             i == 0 ? "" : ",", static_cast<unsigned>(satellite.constellation),
                             static_cast<unsigned>(satellite.satellite_id));
                if (satellite.cno_dbhz == 0)
                    entry.append("null");
                else
                    entry.append("%u", static_cast<unsigned>(satellite.cno_dbhz));
                entry.append(",\"elevation\":");
                if (satellite.elevation_deg == INT8_MAX)
                    entry.append("null");
                else
                    entry.append("%d", static_cast<int>(satellite.elevation_deg));
                entry.append(",\"azimuth\":");
                if (satellite.azimuth_deg == INT16_MAX)
                    entry.append("null");
                else
                    entry.append("%d", static_cast<int>(satellite.azimuth_deg));
                entry.append("}");
                if (entry.send(request) != ESP_OK)
                    return ESP_FAIL;
            }
            if (httpd_resp_sendstr_chunk(request, "]}") != ESP_OK)
                return ESP_FAIL;
        }

        if (service_enabled(ptp_l2_service) || service_enabled(ptp_l3_service))
        {
            int64_t follower_sample_us = 0;
            const size_t count = s_state.followers(follower_sample_us, s_state.follower_scratch.data(), s_state.follower_scratch.size());
            if (count != SIZE_MAX &&
                ((service_enabled(ptp_l2_service) && send_followers(request, false, count, follower_sample_us) != ESP_OK) ||
                 (service_enabled(ptp_l3_service) && send_followers(request, true, count, follower_sample_us) != ESP_OK)))
                return ESP_FAIL;
        }

        std::array<NtpRequest, 50> recent;
        size_t count = 0;
        const bool wall_valid = status.utc_epoch != 0 && s_state.format_date_time != nullptr;
        const int64_t wall_us = static_cast<int64_t>(status.utc_epoch) * second;
        if (service_enabled(ntp_service))
        {
            portENTER_CRITICAL(&s_recent_requests_mux);
            for (size_t i = 0; i < s_recent_requests.size() && count < s_state.record.settings.ntp_count; ++i)
            {
                auto &sample = s_recent_requests.newest(i);
                if (sample.sample_us <= now)
                {
                    // Resolve each event once so polling-phase rounding cannot change an existing row.
                    if (sample.utc_epoch == 0 && wall_valid)
                        sample.utc_epoch = static_cast<std::time_t>((wall_us - (now - sample.sample_us)) / second);
                    recent[count++] = sample;
                }
            }
            portEXIT_CRITICAL(&s_recent_requests_mux);
            if (httpd_resp_sendstr_chunk(request, STARTUP_HEALTH_TEST_ENABLED
                                                      ? ",\"ntpIncludesHealthTests\":true,\"ntpRequests\":["
                                                      : ",\"ntpIncludesHealthTests\":false,\"ntpRequests\":[") != ESP_OK)
                return ESP_FAIL;
            for (size_t i = 0; i < count; ++i)
            {
                char address[INET6_ADDRSTRLEN];
                if (inet_ntop(recent[i].family, recent[i].address, address, sizeof(address)) == nullptr)
                    return ESP_ERR_INVALID_STATE;
                JsonBuffer entry;
                entry.append("%s{\"address\":\"%s\",\"sampleUs\":%lld", i == 0 ? "" : ",", address,
                             static_cast<long long>(recent[i].sample_us));
                if (recent[i].stratum != 0)
                    entry.append(",\"stratum\":%u", static_cast<unsigned>(recent[i].stratum));
                if (recent[i].utc_epoch != 0 && s_state.format_date_time != nullptr)
                {
                    char local[48];
                    s_state.format_date_time(recent[i].utc_epoch, local, sizeof(local), true);
                    entry.append(",\"dateTime\":");
                    entry.string(local);
                }
                entry.append("}");
                if (entry.send(request) != ESP_OK)
                    return ESP_FAIL;
            }
            if (httpd_resp_sendstr_chunk(request, "]") != ESP_OK)
                return ESP_FAIL;
        }

        if (httpd_resp_sendstr_chunk(request, ",\"history\":[") != ESP_OK)
            return ESP_FAIL;
        const bool history_wall_valid = status.utc_epoch != 0 && s_state.format_date_time != nullptr;
        const int64_t history_wall_us = static_cast<int64_t>(status.utc_epoch) * second;
        const size_t history_count = std::min<size_t>(s_state.history.size(), s_state.record.settings.history_count);
        for (size_t i = 0; i < history_count; ++i)
        {
            const auto &sample = s_state.history.newest(i);
            JsonBuffer entry;
            entry.append("%s{\"sampleUs\":%lld,\"synchronized\":%s", i == 0 ? "" : ",",
                         static_cast<long long>(sample.sample_us), sample.synchronized ? "true" : "false");
            std::time_t sample_epoch = sample.utc_epoch;
            if (sample_epoch == 0 && history_wall_valid)
                sample_epoch = static_cast<std::time_t>((history_wall_us - (now - sample.sample_us)) / second);
            if (sample_epoch != 0 && s_state.format_date_time != nullptr)
            {
                char local[48];
                s_state.format_date_time(sample_epoch, local, sizeof(local), status.show_date_before_time);
                entry.append(",\"dateTime\":");
                entry.string(local);
            }
            history_fields(entry, sample);
            entry.append("}");
            if (entry.send(request) != ESP_OK)
                return ESP_FAIL;
        }
        if (httpd_resp_sendstr_chunk(request, "]}") != ESP_OK)
            return ESP_FAIL;
        return httpd_resp_sendstr_chunk(request, nullptr);
    }

    esp_err_t home_response(httpd_req_t *request)
    {
        if (!s_state.record.settings.dark)
            return httpd_resp_sendstr(request, webui_html);

        constexpr char html_tag_start[] = "<html ";
        const char *html_tag = std::strstr(webui_html, html_tag_start);
        if (html_tag == nullptr)
            return httpd_resp_sendstr(request, webui_html);

        const char *attributes = html_tag + sizeof(html_tag_start) - 1;
        if (httpd_resp_send_chunk(request, webui_html, attributes - webui_html) != ESP_OK ||
            httpd_resp_sendstr_chunk(request, "data-theme=\"dark\" ") != ESP_OK ||
            httpd_resp_sendstr_chunk(request, attributes) != ESP_OK)
            return ESP_FAIL;
        return httpd_resp_sendstr_chunk(request, nullptr);
    }
}

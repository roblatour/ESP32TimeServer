// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// HTTPS certificate replacement and self-signed certificate reset.
#include "internal.h"

namespace webui::detail
{
    // Generates a self-signed identity from GNSS time and saves it as the built-in identity. The caller installs it.
    bool save_builtin_identity(Identity &fresh)
    {
        const std::time_t now = s_state.status().utc_epoch;
        if (now == 0)
            return false;
        const bool saved = generate_identity(fresh, s_state.boot_settings.network.get(NetworkField::host), now) == ESP_OK &&
                           write_blob(identity_key, &fresh, sizeof(fresh)) == ESP_OK;
        if (!saved)
            ESP_LOGE(tag, "WebUI could not generate or save the self-signed TLS identity");
        return saved;
    }

    void discard_identity(Identity *identity)
    {
        if (identity == nullptr)
            return;
        mbedtls_platform_zeroize(identity, sizeof(*identity));
        delete identity;
    }

    namespace
    {
        // Replaces the device self-signed certificate and enables HTTP so the new certificate can be
        // fetched and verified before it is trusted. The caller has authorized the request.
        esp_err_t reset_self_signed_certificate(httpd_req_t *request, Transport transport)
        {
            if (s_state.record.settings.certificate_slot != 0)
                return error(request, "409 Conflict", "Reset applies only while the device self-signed certificate is in use.");
            if (s_state.status().utc_epoch == 0)
                return gnss_time_error(request, "503 Service Unavailable",
                                       "The self-signed certificate cannot be reset until a valid GNSS date and time have been established.");
            if (!s_startup_complete.load(std::memory_order_acquire))
                return error(request, "503 Service Unavailable",
                             "A new self-signed certificate needs the WebUI to finish starting. Wait until the device is Open for Business, then try again.");
            Record candidate = s_state.record;
            candidate.settings.http_enabled = 1;
            if (const char *problem = access_problem(candidate); problem != nullptr)
            {
                char message[160];
                std::snprintf(message, sizeof(message), "Certificate not reset: %s", problem);
                return error(request, "400 Bad Request", message);
            }
            const Settings &running = s_state.boot_settings;
            if (!running.http_enabled && (running.features & feature_ote) != 0 &&
                running.secrets.get(SecretField::ote_password)[0] != '\0' && running.timing.ote_port == 80)
                return error(request, "400 Bad Request",
                             "Certificate not reset: the running OTE port conflicts with HTTP. Restart with a different OTE port first.");

            Identity *fresh = new (std::nothrow) Identity{};
            if (fresh == nullptr)
                return error(request, "503 Service Unavailable", "Insufficient memory. Retry shortly.");
            if (!save_builtin_identity(*fresh))
            {
                discard_identity(fresh);
                return error(request, "500 Internal Server Error", "Could not create or save a new self-signed certificate; the certificate was not changed.");
            }
            discard_identity(s_state.staged_identity.exchange(fresh));
            const bool http_saved = candidate.settings == s_state.record.settings || commit(candidate);
            if (http_saved)
                s_state.boot_settings.http_enabled = 1;
            invalidate_sessions();
            char cookie[128];
            set_session_cookie(request, transport, nullptr, cookie);
            const auto result = http_saved ? json_response(request, "{\"saved\":true,\"reconnect\":true}")
                                           : error(request, "500 Internal Server Error",
                                                   "New self-signed certificate saved, but HTTP access could not be enabled.");
            s_state.reload_certificate.store(true);
            return result;
        }
    }

    esp_err_t change_certificate(httpd_req_t *request, Transport transport)
    {
        char type[32];
        if (httpd_req_get_hdr_value_str(request, "Content-Type", type, sizeof(type)) != ESP_OK ||
            std::strcmp(type, "application/octet-stream") != 0)
            return reject_without_draining(request, "415 Unsupported Media Type", "Expected a binary certificate request.");
        const std::unique_ptr<CertificateBody> payload{new (std::nothrow) CertificateBody};
        if (!payload)
            return reject_without_draining(request, "503 Service Unavailable", "Insufficient memory. Retry shortly.");
        size_t received = 0;
        const int64_t deadline = esp_timer_get_time() + 4 * second;
        while (received < request->content_len)
        {
            if (esp_timer_get_time() >= deadline)
                return reject_without_draining(request, "408 Request Timeout", "Certificate request timed out.");
            const int length = httpd_req_recv(request, payload->bytes + received, request->content_len - received);
            if (length <= 0)
                return reject_without_draining(request, "400 Bad Request", "Incomplete certificate request.");
            received += length;
        }
        CertificateRequest input;
        if (!parse_certificate_request(payload->bytes, received, input))
            return error(request, "400 Bad Request", "Invalid certificate request, password length or bundle size.");
        if (std::strcmp(input.revision, s_state.revision) != 0)
            return error(request, "409 Conflict", "Settings changed in another session. Refresh before retrying.");
        esp_err_t response = ESP_OK;
        if (!authorize_sensitive(request, transport, input.password, response))
            return response;
        if (input.reset)
            return reset_self_signed_certificate(request, transport);

        Record candidate = s_state.record;
        if (!input.revert)
        {
            const std::time_t now = s_state.status().utc_epoch;
            if (now == 0)
                return gnss_time_error(request, "503 Service Unavailable",
                                       "The HTTPS certificate cannot be imported until a valid GNSS date and time have been established.");
            struct ClearIdentity
            {
                void operator()(UploadedIdentity *value) const
                {
                    mbedtls_platform_zeroize(value, sizeof(*value));
                    delete value;
                }
            };
            const std::unique_ptr<UploadedIdentity, ClearIdentity> upload{new (std::nothrow) UploadedIdentity};
            if (!upload)
                return error(request, "503 Service Unavailable", "Insufficient memory. Retry shortly.");
            std::memcpy(upload->certificate, input.chain.data(), input.chain.size());
            std::memcpy(upload->private_key, input.key.data(), input.key.size());
            CertificateInfo info;
            CertificatePeriod period = CertificatePeriod::valid;
            const esp_err_t inspected = inspect_identity(upload->certificate, upload->private_key, now, info, &period);
            if (inspected == ESP_ERR_INVALID_STATE && period != CertificatePeriod::valid)
            {
                std::tm utc{};
                char gnss[80] = "unknown";
                if (gmtime_r(&now, &utc) != nullptr)
                    std::snprintf(gnss, sizeof(gnss), "%04d-%02d-%02d %02d:%02d UTC", (utc.tm_year + 1900) % 10000,
                                  utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min);
                char message[256];
                std::snprintf(message, sizeof(message),
                              "Certificate not imported: the current GNSS date and time (%s) is %s its validity period (%s to %s).",
                              gnss, period == CertificatePeriod::not_yet_valid ? "before" : "after",
                              info.valid_from, info.valid_until);
                return gnss_time_error(request, "400 Bad Request", message);
            }
            if (inspected != ESP_OK)
                return error(request, "400 Bad Request", "Certificate or private key is invalid, unsupported, or outside its validity period.");
            if (s_state.record.settings.certificate_slot != 0 &&
                std::memcmp(upload.get(), &s_state.uploaded, sizeof(*upload)) == 0)
                return json_response(request, "{\"saved\":false}");

            candidate.settings.certificate_slot = s_state.record.settings.certificate_slot == 1 ? 2 : 1;
            if (write_blob(certificate_keys[candidate.settings.certificate_slot - 1], upload.get(), sizeof(*upload)) != ESP_OK)
                return error(request, "500 Internal Server Error", "Could not stage certificate and private key.");
        }
        else
        {
            if (candidate.settings.certificate_slot == 0)
                return json_response(request, "{\"saved\":false}");
            CertificateInfo info;
            if (inspect_identity(s_state.identity.certificate, s_state.identity.private_key, 0, info) != ESP_OK)
                return error(request, "500 Internal Server Error", "The retained self-signed identity could not be verified.");
            candidate.settings.certificate_slot = 0;
        }

        if (!commit(candidate))
            return error(request, "500 Internal Server Error", "Could not select the new certificate.");
        invalidate_sessions();
        char cookie[128];
        set_session_cookie(request, transport, nullptr, cookie);
        const auto result = json_response(request, "{\"saved\":true,\"reconnect\":true}");
        s_state.reload_certificate.store(true);
        return result;
    }
}

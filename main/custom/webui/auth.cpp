// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// WebUI credentials, sessions, sign-in, CSRF checks and session takeover.
#include "internal.h"

namespace webui::detail
{
    namespace
    {
        psa_status_t hash_password(const char *password, const Credential &credential, std::array<uint8_t, 32> &hash)
        {
            psa_key_derivation_operation_t op = PSA_KEY_DERIVATION_OPERATION_INIT;
            auto result = psa_key_derivation_setup(&op, PSA_ALG_PBKDF2_HMAC(PSA_ALG_SHA_256));
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_input_integer(&op, PSA_KEY_DERIVATION_INPUT_COST, password_cost);
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_input_bytes(&op, PSA_KEY_DERIVATION_INPUT_SALT, credential.salt.data(), credential.salt.size());
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_input_bytes(&op, PSA_KEY_DERIVATION_INPUT_PASSWORD,
                                                        reinterpret_cast<const uint8_t *>(password), std::strlen(password));
            if (result == PSA_SUCCESS)
                result = psa_key_derivation_output_bytes(&op, hash.data(), hash.size());
            psa_key_derivation_abort(&op);
            if (result != PSA_SUCCESS)
                ESP_LOGE(tag, "WebUI password derivation failed (%ld)", static_cast<long>(result));
            return result;
        }
    }

    bool make_credential(const char *password, bool bootstrap, Credential &credential)
    {
        esp_fill_random(credential.salt.data(), credential.salt.size());
        credential.bootstrap = bootstrap;
        return hash_password(password, credential, credential.hash) == PSA_SUCCESS;
    }

    namespace
    {
        bool verify_password(const char *password)
        {
            if (password == nullptr || std::strlen(password) < min_password_length ||
                std::strlen(password) > max_password_length)
                return false;
            std::array<uint8_t, 32> hash{};
            const Credential &credential = s_state.record.credential;
            const bool match = hash_password(password, credential, hash) == PSA_SUCCESS &&
                               mbedtls_ct_memcmp(hash.data(), credential.hash.data(), hash.size()) == 0;
            mbedtls_platform_zeroize(hash.data(), hash.size());
            return match;
        }
    }

    void invalidate_sessions()
    {
        for (auto &session : s_state.sessions)
            session = {};
        s_state.takeover = {};
    }

    namespace
    {
        const char *cookie_name(Transport transport)
        {
            return transport == Transport::https ? https_cookie : http_cookie;
        }

        bool read_cookie_token(httpd_req_t *request, const char *name, char (&token)[sizeof(Session::token)])
        {
            char cookie[256];
            const size_t name_length = std::strlen(name);
            if (httpd_req_get_hdr_value_str(request, "Cookie", cookie, sizeof(cookie)) != ESP_OK)
                return false;
            for (char *item = cookie; item != nullptr;)
            {
                char *end = std::strchr(item, ';');
                if (end != nullptr)
                    *end++ = '\0';
                while (*item == ' ')
                    ++item;
                if (std::strncmp(item, name, name_length) == 0)
                {
                    const char *value = item + name_length;
                    if (std::strlen(value) != sizeof(token) - 1)
                        return false;
                    std::memcpy(token, value, sizeof(token));
                    return true;
                }
                item = end;
            }
            return false;
        }

        bool session_expired(const Session &session, int64_t now)
        {
            const auto timeout = s_state.record.settings.automatic_timeout_minutes;
            return session.token[0] == '\0' || (timeout != 0 && now - session.used >= timeout * 60 * second);
        }
    }

    Session *get_session(httpd_req_t *request, Transport transport)
    {
        char token[sizeof(Session::token)];
        if (!read_cookie_token(request, cookie_name(transport), token))
            return nullptr;
        const int64_t now = esp_timer_get_time();
        for (auto &session : s_state.sessions)
        {
            if (session_expired(session, now))
            {
                session = {};
                continue;
            }
            if (session.transport == transport && mbedtls_ct_memcmp(token, session.token, sizeof(token) - 1) == 0)
                return &session;
        }
        return nullptr;
    }

    namespace
    {
        Session &new_session(Transport transport)
        {
            Session *slot = &s_state.sessions[0];
            for (auto &session : s_state.sessions)
            {
                if (session.used < slot->used)
                    slot = &session;
            }
            random_hex(slot->token);
            random_hex(slot->csrf);
            slot->issued = slot->used = esp_timer_get_time();
            slot->transport = transport;
            return *slot;
        }
    }

    void set_session_cookie(httpd_req_t *request, Transport transport, const Session *session, char (&cookie)[128])
    {
        std::snprintf(cookie, sizeof(cookie), "%s%s%s%s", cookie_name(transport),
                      session != nullptr ? session->token : "; Max-Age=0", cookie_flags,
                      transport == Transport::https ? "; Secure" : "");
        httpd_resp_set_hdr(request, "Set-Cookie", cookie);
    }

    esp_err_t session_response(httpd_req_t *request, const Session *session)
    {
        if (session == nullptr)
            return json_response(request, "{\"authenticated\":false}");
        const auto timeout = s_state.record.settings.automatic_timeout_minutes;
        const int64_t remaining_ms = timeout == 0 ? 0 : std::max<int64_t>(0, timeout * 60 * second - (esp_timer_get_time() - session->used)) / 1000;
        char body[256];
        std::snprintf(body, sizeof(body), "{\"authenticated\":true,\"csrf\":\"%s\",\"bootstrap\":%s,\"loginBypass\":%s,"
                                          "\"automaticTimeoutMinutes\":%u,\"idleRemainingMs\":%lld}",
                      session->csrf, s_state.record.credential.bootstrap ? "true" : "false",
                      s_state.boot_settings.login_required ? "false" : "true",
                      static_cast<unsigned>(timeout), static_cast<long long>(remaining_ms));
        return json_response(request, body);
    }

    esp_err_t logout(httpd_req_t *request, Transport transport, Session &session)
    {
        session = {};
        char cookie[128];
        set_session_cookie(request, transport, nullptr, cookie);
        return session_response(request, nullptr);
    }

    namespace
    {
        Session *active_session()
        {
            const int64_t now = esp_timer_get_time();
            for (auto &session : s_state.sessions)
            {
                if (!session_expired(session, now))
                    return &session;
                session = {};
            }
            return nullptr;
        }
    }

    // The session a confirmed takeover is waiting to sign out, while that handoff is under way.
    bool handoff_target(const Session &session)
    {
        const auto &takeover = s_state.takeover;
        return takeover.handoff_until != 0 && esp_timer_get_time() < takeover.expires && session.token[0] != '\0' &&
               mbedtls_ct_memcmp(session.token, takeover.target, sizeof(takeover.target) - 1) == 0;
    }

    void replace_session(Session &session)
    {
        std::memcpy(s_state.replaced, session.token, sizeof(s_state.replaced));
        s_state.replaced_transport = session.transport;
        session = {};
    }

    bool replaced_session(httpd_req_t *request, Transport transport)
    {
        char token[sizeof(Session::token)];
        return s_state.replaced[0] != '\0' && s_state.replaced_transport == transport &&
               read_cookie_token(request, cookie_name(transport), token) &&
               mbedtls_ct_memcmp(token, s_state.replaced, sizeof(token) - 1) == 0;
    }

    // A periodic check from a signed-in page must never create a session or start a takeover.
    bool session_check(httpd_req_t *request)
    {
        char value[2];
        return httpd_req_get_hdr_value_str(request, "X-WebUI-Check", value, sizeof(value)) == ESP_OK &&
               std::strcmp(value, "1") == 0;
    }

    namespace
    {
        esp_err_t start_session(httpd_req_t *request, Transport transport)
        {
            mbedtls_platform_zeroize(&s_state.takeover, sizeof(s_state.takeover));
            s_state.takeover = {};
            const auto &session = new_session(transport);
            char cookie[128];
            set_session_cookie(request, transport, &session, cookie);
            return session_response(request, &session);
        }
    }

    bool same_origin(httpd_req_t *request, Transport transport)
    {
        char host[128];
        char origin[144];
        if (httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) != ESP_OK ||
            httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK || host[0] == '\0')
            return false;
        for (const char *p = host; *p; ++p)
        {
            const char c = *p;
            if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                  c == '-' || c == '.' || c == ':' || c == '[' || c == ']'))
                return false;
        }
        const char *scheme = transport == Transport::https ? "https://" : "http://";
        const size_t length = std::strlen(scheme);
        return std::strncmp(origin, scheme, length) == 0 && strcasecmp(origin + length, host) == 0;
    }

    bool valid_bypass_host(httpd_req_t *request, Transport transport)
    {
        char host[128];
        if (httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) != ESP_OK)
            return false;
        const bool bracketed = *host == '[';
        char *start = host + (bracketed ? 1 : 0);
        char *end = std::strchr(start, bracketed ? ']' : ':');
        const char *port = transport == Transport::https ? "443" : "80";
        if (end != nullptr)
        {
            const char *suffix = end + (bracketed ? 1 : 0);
            if (*suffix != '\0' && (*suffix != ':' || std::strcmp(suffix + 1, port) != 0))
                return false;
            *end = '\0';
        }
        else if (bracketed)
            return false;
        char mdns[70];
        std::snprintf(mdns, sizeof(mdns), "%s.local", effective_network().get(NetworkField::host));
        if (!bracketed && strcasecmp(start, mdns) == 0)
            return true;

        sockaddr_storage local{};
        socklen_t address_length = sizeof(local);
        if (getsockname(httpd_req_to_sockfd(request), reinterpret_cast<sockaddr *>(&local), &address_length) != 0)
            return false;
        in_addr ipv4{};
        if (!bracketed && inet_pton(AF_INET, start, &ipv4) == 1)
        {
            if (local.ss_family == AF_INET)
                return ipv4.s_addr == reinterpret_cast<const sockaddr_in &>(local).sin_addr.s_addr;
            if (local.ss_family == AF_INET6)
            {
                const auto &v6 = reinterpret_cast<const sockaddr_in6 &>(local).sin6_addr;
                return IN6_IS_ADDR_V4MAPPED(&v6) && std::memcmp(v6.s6_addr + 12, &ipv4, sizeof(ipv4)) == 0;
            }
        }
        in6_addr ipv6{};
        return bracketed && local.ss_family == AF_INET6 && inet_pton(AF_INET6, start, &ipv6) == 1 &&
               std::memcmp(&ipv6, &reinterpret_cast<const sockaddr_in6 &>(local).sin6_addr, sizeof(ipv6)) == 0;
    }

    bool valid_csrf(httpd_req_t *request, const Session &session)
    {
        char token[sizeof(Session::csrf)];
        return httpd_req_get_hdr_value_str(request, "X-CSRF-Token", token, sizeof(token)) == ESP_OK &&
               std::strlen(token) == sizeof(token) - 1 &&
               mbedtls_ct_memcmp(token, session.csrf, sizeof(token) - 1) == 0;
    }

    namespace
    {
        const char *login_cookie_name(Transport transport)
        {
            return transport == Transport::https ? https_login_cookie : http_login_cookie;
        }
    }

    bool valid_login_csrf(httpd_req_t *request, Transport transport)
    {
        char cookie[sizeof(Session::token)];
        char header[sizeof(cookie)];
        return read_cookie_token(request, login_cookie_name(transport), cookie) &&
               httpd_req_get_hdr_value_str(request, "X-CSRF-Token", header, sizeof(header)) == ESP_OK &&
               std::strlen(header) == sizeof(header) - 1 && mbedtls_ct_memcmp(header, cookie, sizeof(cookie) - 1) == 0;
    }

    esp_err_t login_challenge_response(httpd_req_t *request, Transport transport, const char *ticket,
                                       bool replaced)
    {
        // Keep anonymous challenges out of the authenticated session pool.
        char token[sizeof(Session::token)];
        random_hex(token);
        char cookie[160];
        std::snprintf(cookie, sizeof(cookie), "%s%s%s; Max-Age=120%s", login_cookie_name(transport), token,
                      cookie_flags, transport == Transport::https ? "; Secure" : "");
        httpd_resp_set_hdr(request, "Set-Cookie", cookie);
        char body[200];
        std::snprintf(body, sizeof(body), "{\"authenticated\":false,\"csrf\":\"%s\"%s%s%s%s}", token,
                      ticket != nullptr ? ",\"takeover\":\"" : "", ticket != nullptr ? ticket : "",
                      ticket != nullptr ? "\"" : "", replaced ? ",\"replaced\":true" : "");
        return json_response(request, body);
    }

    namespace
    {
        esp_err_t offer_takeover(httpd_req_t *request, Transport transport, const Session &other)
        {
            auto &takeover = s_state.takeover;
            const int64_t now = esp_timer_get_time();
            if (takeover.handoff_until != 0 && now < takeover.expires)
            {
                httpd_resp_set_hdr(request, "Retry-After", "1");
                return error(request, "503 Service Unavailable", "Another sign-in is taking over. Retry shortly.");
            }
            // A newer offer replaces an unconfirmed one.
            takeover = {};
            random_hex(takeover.ticket);
            std::memcpy(takeover.target, other.token, sizeof(takeover.target));
            takeover.transport = transport;
            takeover.expires = now + takeover_confirm_window;
            return login_challenge_response(request, transport, takeover.ticket);
        }
    }

    esp_err_t sign_in(httpd_req_t *request, Transport transport, const Session *own)
    {
        const Session *other = active_session();
        if (other != nullptr && other != own)
            return offer_takeover(request, transport, *other);
        return start_session(request, transport);
    }

    esp_err_t continue_takeover(httpd_req_t *request, Transport transport, const char *ticket)
    {
        auto &takeover = s_state.takeover;
        const int64_t now = esp_timer_get_time();
        if (takeover.ticket[0] == '\0' || takeover.transport != transport || now >= takeover.expires ||
            std::strlen(ticket) != sizeof(takeover.ticket) - 1 ||
            mbedtls_ct_memcmp(ticket, takeover.ticket, sizeof(takeover.ticket) - 1) != 0)
            return error(request, "409 Conflict", "This sign-in request expired or was replaced. Sign in again.");
        Session *active = active_session();
        if (active != nullptr && mbedtls_ct_memcmp(active->token, takeover.target, sizeof(takeover.target) - 1) != 0)
            return error(request, "409 Conflict", "This sign-in request expired or was replaced. Sign in again.");
        if (active != nullptr && takeover.handoff_until == 0)
            takeover.handoff_until = now + handoff_grace;
        if (active != nullptr && now < takeover.handoff_until)
        {
            takeover.expires = now + takeover_poll_window;
            return json_response(request, "{\"authenticated\":false,\"takeoverPending\":true}");
        }
        // The old page did not confirm in time; it keeps whatever proposals it had already saved.
        if (active != nullptr)
            replace_session(*active);
        return start_session(request, transport);
    }

    namespace
    {
        bool check_password_with_throttle(httpd_req_t *request, const char *password, esp_err_t &response, bool reauthentication = false,
                                          const char *rejection = nullptr)
        {
            const int64_t now = esp_timer_get_time();
            if (now < s_state.next_login)
            {
                httpd_resp_set_hdr(request, "Retry-After", "30");
                response = error(request, "429 Too Many Requests", "Too many password attempts. Retry shortly.");
                return false;
            }
            if (!verify_password(password))
            {
                if (s_state.failed_logins < 5)
                    ++s_state.failed_logins;
                s_state.next_login = esp_timer_get_time() + (s_state.failed_logins == 5 ? 30 : 1) * second;
                response = error(request, reauthentication ? "403 Forbidden" : "401 Unauthorized",
                                 rejection != nullptr ? rejection : "Password not accepted. If it is lost, use webui recover on the serial console.");
                return false;
            }
            s_state.failed_logins = 0;
            s_state.next_login = 0;
            return true;
        }
    }

    bool authorize_sensitive(httpd_req_t *request, Transport transport, const char *proof, esp_err_t &response)
    {
        if (!s_state.boot_settings.login_required && transport == Transport::https && proof != nullptr &&
            s_state.authorize_until > esp_timer_get_time() &&
            std::strlen(proof) == sizeof(s_state.authorize_code) - 1 &&
            mbedtls_ct_memcmp(proof, s_state.authorize_code, sizeof(s_state.authorize_code) - 1) == 0)
        {
            s_state.authorize_until = 0;
            mbedtls_platform_zeroize(s_state.authorize_code, sizeof(s_state.authorize_code));
            return true;
        }
        // Login bypass only skips sign-in; the remembered administrator password still authorizes changes.
        return check_password_with_throttle(request, proof, response, true,
                                            s_state.boot_settings.login_required ? nullptr
                                                                                 : "Administrator password or webui authorize code not accepted. "
                                                                                   "Serial codes are single-use, expire after 60 seconds and require HTTPS.");
    }

    esp_err_t login(httpd_req_t *request, Transport transport, const Form &form, const Session *own)
    {
        if (form.count != 1 || form.find("password") == nullptr)
            return error(request, "400 Bad Request", "Expected one password field.");
        esp_err_t response = ESP_OK;
        // The password is checked before another session is disclosed or offered for takeover.
        if (!check_password_with_throttle(request, form.find("password"), response))
            return response;
        return sign_in(request, transport, own);
    }

    esp_err_t change_password(httpd_req_t *request, Transport transport, const Form &form)
    {
        const char *password = form.find("password");
        const char *old = form.find("oldPassword");
        if (form.count != 2 || password == nullptr || old == nullptr ||
            std::strlen(password) < min_password_length || std::strlen(password) > max_password_length ||
            std::strcmp(password, old) == 0)
            return error(request, "400 Bad Request", "Choose a different password of 6 to 128 bytes.");
        if (std::strcmp(password, default_password) == 0)
            return error(request, "400 Bad Request", "That password is reserved for system use. Choose a different password.");
        esp_err_t response = ESP_OK;
        if (!authorize_sensitive(request, transport, old, response))
            return response;
        Record candidate = s_state.record;
        const bool success = make_credential(password, false, candidate.credential) && commit(candidate);
        mbedtls_platform_zeroize(&candidate.credential, sizeof(candidate.credential));
        if (!success)
            return error(request, "500 Internal Server Error", "Could not save password. Check the physical console for recovery instructions.");
        invalidate_sessions();
        char cookie[128];
        set_session_cookie(request, transport, nullptr, cookie);
        return session_response(request, nullptr);
    }
}

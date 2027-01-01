// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// WebUI HTTP/HTTPS listeners, request routing and the supervisor task.
#include "internal.h"

namespace webui::detail
{
    namespace
    {
        esp_err_t route(httpd_req_t *request)
        {
            const Transport transport = *static_cast<const Transport *>(request->user_ctx);
            const bool certificate_request = request->method == HTTP_POST && std::strcmp(request->uri, "/api/certificate") == 0;
            const bool key_request = request->method == HTTP_POST && std::strcmp(request->uri, "/api/key/reveal") == 0;
            if ((certificate_request || key_request) && transport != Transport::https)
                return reject_without_draining(request, "403 Forbidden", "This operation requires HTTPS.");
            if (request->content_len > (certificate_request ? max_certificate_body : max_form_body))
                return reject_without_draining(request, "413 Payload Too Large", "Request body exceeds the allowed size.");
            if (request->method == HTTP_GET && request->content_len != 0)
                return reject_without_draining(request, "400 Bad Request", "GET does not accept a request body.");
            if (s_state.ready_ethernet() == nullptr)
                return reject_without_draining(request, "503 Service Unavailable", "Ethernet address unavailable. Retry after reconnecting.");
            sockaddr_storage peer{};
            socklen_t address_length = sizeof(peer);
            if (getpeername(httpd_req_to_sockfd(request), reinterpret_cast<sockaddr *>(&peer), &address_length) != 0)
                return reject_without_draining(request, "403 Forbidden", "Peer address unavailable.");
            const bool ipv4 = peer.ss_family == AF_INET ||
                              (peer.ss_family == AF_INET6 &&
                               IN6_IS_ADDR_V4MAPPED(&reinterpret_cast<const sockaddr_in6 &>(peer).sin6_addr));
            if ((peer.ss_family != AF_INET && peer.ss_family != AF_INET6) ||
                (ipv4 ? effective_ip_mode() == 2 : effective_ip_mode() == 1))
                return reject_without_draining(request, "403 Forbidden", "Peer address family is disabled.");
            if (!s_state.boot_settings.login_required && !valid_bypass_host(request, transport))
                return reject_without_draining(request, "403 Forbidden", "Use the device IP address or its local mDNS name in login bypass mode.");
            const RequestLock lock;
            if (!lock.acquired)
            {
                httpd_resp_set_hdr(request, "Retry-After", "1");
                return reject_without_draining(request, "503 Service Unavailable", "WebUI is busy. Retry shortly.");
            }
            if (s_state.storage_fault.load())
                return reject_without_draining(request, "503 Service Unavailable", "Configuration storage fault. Use the physical console.");
            if (s_state.reboot_at.load() != 0)
                return reject_without_draining(request, "503 Service Unavailable", "Restart scheduled.");
            if (s_state.reload_certificate.load())
                return reject_without_draining(request, "503 Service Unavailable", "HTTPS identity is changing. Reconnect shortly.");
            if (s_state.stopping.load())
                return reject_without_draining(request, "503 Service Unavailable", "WebUI is stopping. Reconnect shortly.");
            const auto uri = request->uri;
            if (std::strchr(uri, '?') != nullptr)
                return reject_without_draining(request, "400 Bad Request", "Management routes do not accept query parameters.");
            if (request->method == HTTP_GET && (std::strcmp(uri, "/") == 0 || std::strcmp(uri, "/style.css") == 0 ||
                                                std::strcmp(uri, "/app.js") == 0 || std::strcmp(uri, "/help") == 0 ||
                                                std::strcmp(uri, "/favicon.svg") == 0 || std::strcmp(uri, "/favicon.ico") == 0))
            {
                secure_headers(request);
                const bool home = std::strcmp(uri, "/") == 0;
                const bool css = std::strcmp(uri, "/style.css") == 0;
                const bool js = std::strcmp(uri, "/app.js") == 0;
                const bool favicon = std::strcmp(uri, "/favicon.svg") == 0 || std::strcmp(uri, "/favicon.ico") == 0;
                httpd_resp_set_type(request, home      ? "text/html; charset=utf-8"
                                             : css     ? "text/css; charset=utf-8"
                                             : js      ? "application/javascript; charset=utf-8"
                                             : favicon ? "image/svg+xml"
                                                       : "text/plain; charset=utf-8");
                if (home)
                    return home_response(request);
                return httpd_resp_sendstr(request, css       ? webui_css
                                                   : js      ? webui_js
                                                   : favicon ? webui_favicon
                                                             : webui_help);
            }
            Session *session = get_session(request, transport);
            if (session != nullptr && handoff_target(*session))
                httpd_resp_set_hdr(request, "X-WebUI-Takeover", "1");
            if (request->method == HTTP_GET && std::strcmp(uri, "/api/session") == 0)
            {
                if (session != nullptr)
                    return session_response(request, session);
                const bool replaced = replaced_session(request, transport);
                if (session_check(request))
                    return json_response(request, replaced ? "{\"authenticated\":false,\"replaced\":true}" : "{\"authenticated\":false}");
                if (s_state.boot_settings.login_required)
                    return login_challenge_response(request, transport, nullptr, replaced);
                return sign_in(request, transport, nullptr);
            }

            const bool login_request = request->method == HTTP_POST && std::strcmp(uri, "/api/login") == 0;
            if (!login_request && session == nullptr)
            {
                if (replaced_session(request, transport))
                {
                    if (request->content_len != 0)
                        httpd_resp_set_hdr(request, "Connection", "close");
                    httpd_resp_set_status(request, "401 Unauthorized");
                    json_response(request, "{\"error\":\"Signed out because you signed in elsewhere.\",\"replaced\":true}");
                    return request->content_len != 0 ? ESP_FAIL : ESP_OK;
                }
                return reject_without_draining(request, "401 Unauthorized", "Log in to continue.");
            }
            if (request->method == HTTP_POST)
            {
                if (!same_origin(request, transport) ||
                    !(login_request ? valid_login_csrf(request, transport) : valid_csrf(request, *session)))
                    return reject_without_draining(request, "403 Forbidden", "Origin or CSRF token not accepted.");
                if (certificate_request)
                {
                    if (s_state.record.credential.bootstrap)
                        return reject_without_draining(request, "403 Forbidden", "Replace the default password first.");
                    session->used = esp_timer_get_time();
                    return change_certificate(request, transport);
                }
                const ClearForm clear_form;
                auto &form = s_form;
                if (!form.read(request))
                    return reject_without_draining(request, "400 Bad Request", "Invalid request form.");
                if (login_request)
                {
                    if (const char *ticket = form.find("ticket"); ticket != nullptr)
                        return form.count == 1 ? continue_takeover(request, transport, ticket)
                                               : error(request, "400 Bad Request", "Expected one ticket field.");
                    return s_state.boot_settings.login_required ? login(request, transport, form, session) : error(request, "403 Forbidden", "Password login is disabled in login bypass mode.");
                }
                session->used = esp_timer_get_time();
                if (std::strcmp(uri, "/api/session") == 0)
                    return session_response(request, session);
                if (std::strcmp(uri, "/api/logout") == 0)
                    return logout(request, transport, *session);
                if (std::strcmp(uri, "/api/password") == 0)
                    return change_password(request, transport, form);
                if (s_state.record.credential.bootstrap)
                    return error(request, "403 Forbidden", "Replace the default password first.");
                if (std::strcmp(uri, "/api/drafts") == 0)
                    return save_drafts(request, transport, form, *session);
                if (key_request)
                    return reveal_key(request, transport, form);
                return update_settings(request, transport, form);
            }
            if (s_state.record.credential.bootstrap)
                return error(request, "403 Forbidden", "Replace the default password first.");
            if (std::strcmp(uri, "/api/settings") == 0)
            {
                session->used = esp_timer_get_time();
                return settings_response(request, transport);
            }
            if (std::strcmp(uri, "/api/drafts") == 0)
                return drafts_response(request, transport);
            if (std::strcmp(uri, "/api/switch") == 0)
            {
                session->used = esp_timer_get_time();
                const bool available = s_state.external_switch_gpio >= 0;
                return json_response(request, !available             ? "{\"available\":false,\"on\":false}"
                                              : external_switch_on() ? "{\"available\":true,\"on\":true}"
                                                                     : "{\"available\":true,\"on\":false}");
            }
            return live_response(request);
        }

        constexpr size_t https_stack_size = 14336;
        constexpr size_t http_stack_size = 8192;

        esp_err_t listen(httpd_handle_t &server, esp_netif_t *netif, Transport transport)
        {
            auto result = esp_netif_get_netif_impl_name(netif, s_state.ethernet_interface.ifr_name);
            if (result != ESP_OK || s_state.ethernet_interface.ifr_name[0] == '\0')
                return result == ESP_OK ? ESP_ERR_INVALID_STATE : result;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
            httpd_ssl_config_t config = HTTPD_SSL_CONFIG_DEFAULT();
#pragma GCC diagnostic pop
            config.httpd.task_priority = tskIDLE_PRIORITY + 2;
            const bool https = transport == Transport::https;
            config.transport_mode = https ? HTTPD_SSL_TRANSPORT_SECURE : HTTPD_SSL_TRANSPORT_INSECURE;
            config.httpd.stack_size = https ? https_stack_size : http_stack_size;
            config.httpd.max_open_sockets = https ? 2 : 1;
            config.httpd.max_uri_handlers = 19;
            config.httpd.backlog_conn = 2;
            config.httpd.ctrl_port = https ? 32769 : 32770;
            config.httpd.if_name = &s_state.ethernet_interface;
            config.httpd.recv_wait_timeout = 2;
            config.httpd.send_wait_timeout = 2;
            config.tls_handshake_timeout_ms = 2500;
            config.httpd.lru_purge_enable = true;
            if (https)
            {
                const bool self_signed = s_state.record.settings.certificate_slot == 0;
                config.servercert = self_signed ? s_state.identity.certificate : s_state.uploaded.certificate;
                config.servercert_len = std::strlen(reinterpret_cast<const char *>(config.servercert)) + 1;
                config.prvtkey_pem = self_signed ? s_state.identity.private_key : s_state.uploaded.private_key;
                config.prvtkey_len = std::strlen(reinterpret_cast<const char *>(config.prvtkey_pem)) + 1;
            }
            result = httpd_ssl_start(&server, &config);
            if (result != ESP_OK)
                return result;

            static constexpr httpd_uri_t routes[] = {
                {.uri = "/", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/style.css", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/app.js", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/favicon.svg", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/favicon.ico", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/help", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/session", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/session", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/login", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/logout", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/password", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/certificate", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/key/reveal", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/settings", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/settings", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/drafts", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/drafts", .method = HTTP_POST, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/live", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
                {.uri = "/api/switch", .method = HTTP_GET, .handler = route, .user_ctx = nullptr},
            };
            static Transport http_transport = Transport::http;
            static Transport https_transport = Transport::https;
            for (auto entry : routes)
            {
                entry.user_ctx = https ? &https_transport : &http_transport;
                result = httpd_register_uri_handler(server, &entry);
                if (result != ESP_OK)
                    break;
            }
            if (result != ESP_OK)
            {
                httpd_ssl_stop(server);
                server = nullptr;
            }
            return result;
        }
    }

    // Replaces the stored built-in identity only after the new one has been saved.
    bool create_builtin_identity()
    {
        if (s_state.status().utc_epoch == 0)
            return false;
        const std::unique_ptr<Identity> fresh{new (std::nothrow) Identity{}};
        if (!fresh)
        {
            ESP_LOGE(tag, "WebUI could not create the self-signed TLS identity: insufficient memory");
            return false;
        }
        const bool created = save_builtin_identity(*fresh);
        if (created)
        {
            s_state.identity = *fresh;
            s_state.identity_pending = false;
        }
        mbedtls_platform_zeroize(fresh.get(), sizeof(*fresh));
        return created;
    }

    bool stop(Listeners &listeners)
    {
        s_state.stopping.store(true);
        const auto stop_one = [](httpd_handle_t &handle)
        {
            if (handle == nullptr)
                return true;
            const auto result = httpd_ssl_stop(handle);
            if (result != ESP_OK)
            {
                ESP_LOGE(tag, "Could not stop WebUI: %s", esp_err_to_name(result));
                return false;
            }
            handle = nullptr;
            return true;
        };
        const bool stopped_https = stop_one(listeners.https);
        const bool stopped_http = stop_one(listeners.http);
        if (!stopped_https || !stopped_http)
            return false;
        invalidate_sessions();
        s_collect_rate.store(false, std::memory_order_relaxed);
        s_last_rate.store(-1, std::memory_order_relaxed);
        s_ntp_requests_this_second.store(0, std::memory_order_relaxed);
        portENTER_CRITICAL(&s_recent_requests_mux);
        s_recent_requests.clear();
        portEXIT_CRITICAL(&s_recent_requests_mux);
        s_state.stopping.store(false);
        return true;
    }

    namespace
    {
        void restart_if_due(int64_t now)
        {
            const int64_t reboot = s_state.reboot_at.load();
            if (reboot != 0 && now >= reboot)
            {
                if (s_state.restart_reason != nullptr)
                    s_state.controlled_restart(s_state.restart_reason);
                else
                    esp_restart();
            }
        }

        // Starting a listener must leave a contiguous internal block for TLS sessions and the time services.
        bool listener_memory_available(Transport transport)
        {
            constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
            constexpr size_t reserve = 16 * 1024;
            const size_t needed = (transport == Transport::https ? https_stack_size : http_stack_size) + reserve;
            const size_t largest = heap_caps_get_largest_free_block(caps);
            if (largest >= needed)
                return true;
            ESP_LOGW(tag, "WebUI %s start deferred: largest free internal block is %u bytes; %u needed",
                     transport == Transport::https ? "HTTPS" : "HTTP", static_cast<unsigned>(largest),
                     static_cast<unsigned>(needed));
            return false;
        }

        void log_listener_memory(const char *event)
        {
            if (debugEnabled)
            {
                constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
                ESP_LOGI(tag, "WebUI listeners %s; internal heap free %u, minimum free %u, largest block %u bytes", event,
                         static_cast<unsigned>(heap_caps_get_free_size(caps)),
                         static_cast<unsigned>(heap_caps_get_minimum_free_size(caps)),
                         static_cast<unsigned>(heap_caps_get_largest_free_block(caps)));
            }
            else
            {
                (void)event;
            }
        }

        class ExternalSwitch
        {
        public:
            explicit ExternalSwitch(int gpio)
            {
                if (gpio < 0)
                    return;
                const auto pin = static_cast<gpio_num_t>(gpio);
                gpio_config_t config{};
                config.pin_bit_mask = 1ULL << gpio;
                config.mode = GPIO_MODE_INPUT;
                config.pull_up_en = GPIO_PULLUP_ENABLE;
                config.pull_down_en = GPIO_PULLDOWN_DISABLE;
                config.intr_type = GPIO_INTR_DISABLE;
                auto result = gpio_config(&config);
                if (result == ESP_OK)
                {
                    result = gpio_install_isr_service(0);
                    if (result == ESP_ERR_INVALID_STATE)
                        result = ESP_OK; // The shared GPIO ISR service is already installed.
                }
                if (result == ESP_OK)
                    result = gpio_set_intr_type(pin, GPIO_INTR_ANYEDGE);
                if (result == ESP_OK)
                    result = gpio_isr_handler_add(pin, notify_edge, xTaskGetCurrentTaskHandle());
                if (result != ESP_OK)
                {
                    ESP_LOGE(tag, "WebUI external switch GPIO %d unavailable: %s", gpio, esp_err_to_name(result));
                    return;
                }
                pin_ = pin;
                sample_at_ = esp_timer_get_time() + settle_us();
            }

            bool update(int64_t now)
            {
                if (pin_ == GPIO_NUM_NC)
                    return false;
                if (ulTaskNotifyTake(pdTRUE, 0) != 0)
                    sample_at_ = now + settle_us();
                if (sample_at_ == 0 || now < sample_at_)
                    return false;
                const bool closed = gpio_get_level(pin_) == 0;
                if (ulTaskNotifyTake(pdTRUE, 0) != 0)
                {
                    sample_at_ = esp_timer_get_time() + settle_us();
                    return false;
                }
                sample_at_ = 0;
                const bool changed = closed != closed_;
                closed_ = closed;
                return changed;
            }

            bool closed() const { return closed_; }

            void wait()
            {
                constexpr int64_t supervisor_ms = 250;
                if (pin_ == GPIO_NUM_NC)
                {
                    vTaskDelay(pdMS_TO_TICKS(supervisor_ms));
                    return;
                }
                int64_t wait_ms = supervisor_ms;
                if (sample_at_ != 0)
                    wait_ms = std::clamp<int64_t>((sample_at_ - esp_timer_get_time() + 999) / 1000 + 1, 1, supervisor_ms);
                auto ticks = pdMS_TO_TICKS(static_cast<uint32_t>(wait_ms));
                if (ticks == 0)
                    ticks = 1;
                if (ulTaskNotifyTake(pdTRUE, ticks) != 0)
                    sample_at_ = esp_timer_get_time() + settle_us();
            }

        private:
            // Opening fails closed quickly; closing must stay steady so bounce cannot churn listener restarts.
            static constexpr int64_t open_settle_us = 30 * 1000LL;
            static constexpr int64_t close_settle_us = 1000 * 1000LL;

            int64_t settle_us() const { return closed_ ? open_settle_us : close_settle_us; }

            static void notify_edge(void *task)
            {
                BaseType_t wake = pdFALSE;
                vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(task), &wake);
                if (wake)
                    portYIELD_FROM_ISR();
            }

            gpio_num_t pin_ = GPIO_NUM_NC;
            int64_t sample_at_ = 0;
            bool closed_ = false;
        };

        bool s_switch_probe_ready = false;
    }

    // A one-shot read at the user's request, not monitoring: switch mode may only be chosen while the switch is on.
    bool external_switch_on()
    {
        const int gpio = s_state.external_switch_gpio;
        if (gpio < 0)
            return false;
        const auto pin = static_cast<gpio_num_t>(gpio);
        // In switch mode ExternalSwitch owns the pin; reconfiguring it would remove its edge interrupt.
        if (s_state.boot_settings.enabled != webui_external_switch && !s_switch_probe_ready)
        {
            gpio_config_t config{};
            config.pin_bit_mask = 1ULL << gpio;
            config.mode = GPIO_MODE_INPUT;
            config.pull_up_en = GPIO_PULLUP_ENABLE;
            config.pull_down_en = GPIO_PULLDOWN_DISABLE;
            config.intr_type = GPIO_INTR_DISABLE;
            if (gpio_config(&config) != ESP_OK)
                return false;
            s_switch_probe_ready = true;
        }
        // Every sample over about 25 ms must read closed, so bounce or noise reads as off.
        const auto ticks = pdMS_TO_TICKS(5);
        for (int i = 0; i < 5; ++i)
        {
            vTaskDelay(ticks != 0 ? ticks : 1);
            if (gpio_get_level(pin) != 0)
                return false;
        }
        return true;
    }

    namespace
    {
        esp_netif_t *wanted_webui_ethernet(bool switch_closed, int64_t now, int64_t &identity_retry_at)
        {
            if (s_state.reboot_at.load() != 0 || s_state.storage_fault.load())
                return nullptr;
            esp_netif_t *const ethernet = s_state.ready_ethernet();
            if (ethernet == nullptr)
                return nullptr;

            if (s_state.identity_pending && now >= identity_retry_at && s_state.status().utc_epoch != 0)
            {
                const RequestLock lock;
                if (lock.acquired && !s_state.reload_certificate.load())
                {
                    if (create_builtin_identity())
                    {
                        if (s_state.record.settings.certificate_slot == 0)
                            s_state.certificate_ready = load_certificate();
                    }
                    else
                        identity_retry_at = now + 30 * second;
                }
            }

            const auto mode = s_state.boot_settings.enabled;
            const bool allow_access = mode == webui_enabled || (mode == webui_external_switch && switch_closed);
            return allow_access && (!s_state.boot_settings.https_enabled || s_state.certificate_ready) ? ethernet : nullptr;
        }

        bool log_certificate_expiry()
        {
            if (s_state.boot_settings.enabled == webui_disabled || !s_state.boot_settings.https_enabled)
                return true;
            const RequestLock lock;
            if (!lock.acquired || s_state.reload_certificate.load())
                return false;
            const bool self_signed = s_state.record.settings.certificate_slot == 0;
            const char *const kind = self_signed ? "self-signed" : "uploaded";
            const char *const renew = self_signed
                                          ? "run 'webui self-signed-certificate-reset' on the serial console, then trust the new certificate"
                                          : "upload a replacement certificate";
            const std::time_t expiry = s_state.certificate_ready ? s_state.certificate.expiry_epoch : 0;
            if (expiry <= 0)
            {
                ESP_LOGE(tag, "WebUI %s HTTPS certificate is not available; its expiry is unknown", kind);
                return true;
            }
            std::tm utc{};
            char expires[32] = "unknown";
            if (gmtime_r(&expiry, &utc) != nullptr)
                std::strftime(expires, sizeof(expires), "%Y-%m-%d %H:%M:%S UTC", &utc);
            const std::time_t now = s_state.utc_now();
            const long long days = (static_cast<long long>(expiry) - now) / (24 * 60 * 60);
            switch (certificate_expiry(now, expiry))
            {
            case CertificateExpiry::normal:
                ESP_LOGI(tag, "WebUI %s HTTPS certificate expires %s (in %lld days)", kind, expires, days);
                break;
            case CertificateExpiry::warning:
                ESP_LOGW(tag, "WebUI %s HTTPS certificate expires %s (in %lld days); to renew it, %s", kind, expires, days, renew);
                break;
            case CertificateExpiry::urgent:
                if (expiry <= now)
                    ESP_LOGE(tag, "WebUI %s HTTPS certificate expired %s; to renew it, %s", kind, expires, renew);
                else
                    ESP_LOGE(tag, "WebUI %s HTTPS certificate expires %s (in %lld days); to renew it, %s", kind, expires, days, renew);
                break;
            case CertificateExpiry::unknown:
                ESP_LOGW(tag, "WebUI %s HTTPS certificate expires %s; the current time is unavailable", kind, expires);
                break;
            }
            return true;
        }
    }

    void supervise(void *)
    {
        if (!initialize())
        {
            mbedtls_platform_zeroize(&s_state.identity, sizeof(s_state.identity));
            vTaskDelete(nullptr);
            return;
        }
        bool expiry_logged = false;
        int64_t identity_retry_at = 0;
        Listeners listeners;
        ExternalSwitch external_switch(s_state.boot_settings.enabled == webui_external_switch ? s_state.external_switch_gpio : -1);
        const int original_flags = fcntl(STDIN_FILENO, F_GETFL);
        const bool serial = original_flags >= 0 &&
                            ((original_flags & O_NONBLOCK) != 0 ||
                             fcntl(STDIN_FILENO, F_SETFL, original_flags | O_NONBLOCK) == 0);
        bool usb_serial = false;
#if WEBUI_USB_SERIAL_JTAG_INPUT
        usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        if (usb_serial_jtag_is_driver_installed() || usb_serial_jtag_driver_install(&usb_config) == ESP_OK)
        {
            // Route console output through the driver too, so it does not contend with the driver for the FIFO.
            usb_serial_jtag_vfs_use_driver();
            usb_serial = true;
        }
        else
            ESP_LOGW(tag, "WebUI serial commands are unavailable on the USB Serial/JTAG port");
#endif
        if (!serial && !usb_serial)
            ESP_LOGW(tag, "WebUI local serial commands are unavailable on this console");
        const auto read_console = [&](char &c)
        {
            if (serial && read(STDIN_FILENO, &c, 1) == 1)
                return true;
#if WEBUI_USB_SERIAL_JTAG_INPUT
            if (usb_serial && usb_serial_jtag_read_bytes(&c, 1, 0) == 1)
                return true;
#endif
            return false;
        };
        char line[64]{};
        size_t line_length = 0;
        bool overflow = false;
        int64_t retry_at = 0;
        std::time_t handled_minute = -1;
        for (;;)
        {
            const int64_t now = esp_timer_get_time();
            if (s_ote_service_callback != nullptr)
                s_ote_service_callback();
            if (external_switch.update(now))
                retry_at = 0;
            const int64_t reboot = s_state.reboot_at.load();
            restart_if_due(now);
            if (s_state.reload_certificate.load())
            {
                if (!stop(listeners))
                {
                    external_switch.wait();
                    continue;
                }
                Identity *const staged = s_state.staged_identity.exchange(nullptr);
                if (staged != nullptr)
                {
                    s_state.identity = *staged;
                    s_state.identity_pending = false;
                    discard_identity(staged);
                }
                s_state.certificate_ready = load_certificate();
                if (staged != nullptr && s_state.certificate_ready)
                {
                    std::printf("WebUI self-signed certificate reset from the WebUI; valid until %s. HTTP access is "
                                "enabled. Download the certificate, verify its fingerprint and trust it again.\n",
                                s_state.certificate.valid_until);
                    std::fflush(stdout);
                }
                retry_at = 0;
                s_state.reload_certificate.store(false);
            }
            if ((serial || usb_serial) && reboot == 0)
            {
                char c;
                bool echoed = false;
                for (size_t i = 0; i < sizeof(line) && read_console(c); ++i)
                {
                    // idf.py monitor does not echo keystrokes, so echo them here.
                    if (c == '\n' || c == '\r')
                    {
                        if (line_length != 0 || overflow)
                        {
                            std::putchar('\n');
                            echoed = true;
                        }
                        line[line_length] = '\0';
                        if (!overflow && line_length != 0)
                            serial_command(line, listeners);
                        line_length = 0;
                        overflow = false;
                    }
                    else if (c == '\b' || c == 0x7f)
                    {
                        if (line_length != 0 && !overflow)
                        {
                            --line_length;
                            std::fputs("\b \b", stdout);
                            echoed = true;
                        }
                    }
                    else if (line_length < sizeof(line) - 1)
                    {
                        line[line_length++] = c;
                        if (c >= 0x20 && c < 0x7f)
                        {
                            std::putchar(c);
                            echoed = true;
                        }
                    }
                    else
                        overflow = true;
                }
                if (echoed)
                    std::fflush(stdout);
            }
            esp_netif_t *const wanted = wanted_webui_ethernet(external_switch.closed(), now, identity_retry_at);
            if (!expiry_logged && s_startup_complete.load(std::memory_order_acquire))
                expiry_logged = log_certificate_expiry();
            if ((!wanted || s_state.stopping.load()) && listeners.active())
            {
                if (!stop(listeners))
                {
                    external_switch.wait();
                    continue;
                }
                log_listener_memory("stopped");
            }
            if (wanted && now >= retry_at)
            {
                auto result = ESP_OK;
                bool started = false;
                if (s_state.boot_settings.https_enabled && listeners.https == nullptr)
                {
                    result = listener_memory_available(Transport::https) ? listen(listeners.https, wanted, Transport::https)
                                                                         : ESP_ERR_NO_MEM;
                    started = result == ESP_OK;
                }
                if (result == ESP_OK && s_state.boot_settings.http_enabled && listeners.http == nullptr)
                {
                    result = listener_memory_available(Transport::http) ? listen(listeners.http, wanted, Transport::http)
                                                                        : ESP_ERR_NO_MEM;
                    started = started || result == ESP_OK;
                }
                if (started)
                    log_listener_memory("started");
                const bool collecting = listeners.active();
                if (collecting && !s_collect_rate.load(std::memory_order_relaxed))
                    s_history_ntp_requests.store(0, std::memory_order_relaxed);
                s_collect_rate.store(collecting, std::memory_order_relaxed);
                if (result != ESP_OK)
                {
                    ESP_LOGE(tag, "Could not start configured WebUI transport: %s", esp_err_to_name(result));
                    retry_at = now + 30 * second;
                }
            }
            if (listeners.active() && s_state.reboot_at.load() == 0)
                sample_history_if_due(handled_minute);
            external_switch.wait();
        }
    }
}

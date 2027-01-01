// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Serial console commands for WebUI recovery.
#include "internal.h"

namespace webui::detail
{
    void serial_command(const char *line, Listeners &listeners)
    {
        if (std::strcmp(line, "webui authorize") == 0)
        {
            const RequestLock lock;
            if (!lock.acquired)
            {
                std::printf("\nWebUI is busy; try again.\n");
                return;
            }
            if (s_state.boot_settings.login_required)
            {
                std::printf("\nUse your current administrator password while login is required.\n");
                return;
            }
            random_hex(s_state.authorize_code);
            s_state.authorize_until = esp_timer_get_time() + 60 * second;
            std::printf("\nWebUI single-use HTTPS authorization code (60 seconds): %s\n", s_state.authorize_code);
            std::fflush(stdout);
            return;
        }

        const bool password = std::strcmp(line, "webui recover") == 0;
        const bool network = std::strcmp(line, "webui network-defaults") == 0;
        const bool access = std::strcmp(line, "webui access-defaults") == 0;
        const bool http_bypass = std::strcmp(line, "webui http-bypass") == 0;
        const bool factory_reset = std::strcmp(line, "webui factory-reset") == 0;
        if (password || network || access || http_bypass || factory_reset)
        {
            s_state.recovery = password ? State::Recovery::password : network     ? State::Recovery::network
                                                                  : access        ? State::Recovery::access
                                                                  : factory_reset ? State::Recovery::factory_reset
                                                                                  : State::Recovery::http_bypass;
            random_hex(s_state.recover_code);
            s_state.recover_until = esp_timer_get_time() + 60 * second;
            std::printf("\nConfirm %s within 60 seconds: webui confirm %s\n",
                        password ? "WebUI credential recovery" : network     ? "restoring compiled network settings and restarting"
                                                             : access        ? "restoring HTTPS-only access with login required and restarting"
                                                             : factory_reset ? "erasing ALL WebUI settings, password, keys and certificates "
                                                                               "(restoring firmware defaults) and restarting"
                                                                             : "enabling unencrypted HTTP login bypass and restarting (isolated network only)",
                        s_state.recover_code);
            std::fflush(stdout);
        }
        else if (std::strncmp(line, "webui confirm ", 14) == 0 && s_state.recover_until > esp_timer_get_time() &&
                 std::strcmp(line + 14, s_state.recover_code) == 0)
        {
            s_state.recover_until = 0;
            if (!stop(listeners))
                return;
            if (s_state.recovery == State::Recovery::factory_reset)
            {
                // Restart even after a failure: the stored records may no longer match the loaded ones.
                if (erase_all_records())
                    std::printf("\nWebUI factory reset complete. Restarting.\n");
                else
                    std::printf("\nWebUI factory reset failed; restarting to reload the stored settings.\n");
                std::fflush(stdout);
                s_state.reboot_at.store(esp_timer_get_time() + second);
                return;
            }
            Record candidate = s_state.record;
            const auto &defaults = s_state.defaults;
            if (s_state.recovery == State::Recovery::password)
            {
                candidate.settings.login_required = 1;
                candidate.settings.http_bypass_confirmed = 0;
                if (provision_password(candidate) && !s_state.boot_settings.login_required)
                    s_state.reboot_at.store(esp_timer_get_time() + second);
            }
            else
            {
                if (s_state.recovery == State::Recovery::network)
                {
                    candidate.settings.network = defaults.network;
                    if (candidate.settings.ip_mode == 7)
                    {
                        candidate.settings.services = defaults.services;
                        candidate.settings.enabled = defaults.enabled;
                        candidate.settings.http_enabled = defaults.http_enabled;
                        candidate.settings.https_enabled = defaults.https_enabled;
                        candidate.settings.login_required = defaults.login_required;
                        candidate.settings.http_bypass_confirmed = 0;
                    }
                    candidate.settings.ip_mode = defaults.ip_mode;
                }
                else if (s_state.recovery == State::Recovery::access)
                {
                    candidate.settings.enabled = defaults.enabled;
                    candidate.settings.http_enabled = defaults.http_enabled;
                    candidate.settings.https_enabled = defaults.https_enabled;
                    candidate.settings.login_required = defaults.login_required;
                    candidate.settings.http_bypass_confirmed = 0;
                }
                else
                {
                    candidate.settings.enabled = webui_enabled;
                    candidate.settings.http_enabled = 1;
                    candidate.settings.login_required = 0;
                    candidate.settings.http_bypass_confirmed = 1;
                }
                if (const char *problem = access_problem(candidate); problem != nullptr)
                {
                    std::printf("\nWebUI settings unchanged: %s\n", problem);
                    return;
                }
                if (const char *problem = service_problem(candidate.settings); problem != nullptr)
                {
                    std::printf("\nWebUI settings unchanged: %s\n", problem);
                    return;
                }
                if (candidate.settings == s_state.record.settings || commit(candidate))
                {
                    std::printf("\nWebUI settings saved. Restarting.\n");
                    std::fflush(stdout);
                    s_state.reboot_at.store(esp_timer_get_time() + second);
                }
            }
        }
        else if (std::strcmp(line, "webui enable") == 0 && stop(listeners))
        {
            Record candidate = s_state.record;
            candidate.settings.enabled = webui_enabled;
            if (const char *problem = access_problem(candidate); problem != nullptr)
            {
                std::printf("\nWebUI not enabled: %s Use webui access-defaults.\n", problem);
                return;
            }
            if (candidate.settings == s_state.record.settings || commit(candidate))
            {
                std::printf("\nWebUI enabled. Restarting.\n");
                std::fflush(stdout);
                s_state.reboot_at.store(esp_timer_get_time() + second);
            }
        }
        else if (std::strcmp(line, "webui self-signed-certificate-reset") == 0)
        {
            if (!s_startup_complete.load(std::memory_order_acquire) || s_state.status().utc_epoch == 0)
            {
                std::printf("\nA new self-signed certificate needs GNSS time. Wait until the device is Open for Business "
                            "and synchronized, then try again.\n");
                return;
            }
            if (!stop(listeners) || !create_builtin_identity())
                return;
            Record candidate = s_state.record;
            candidate.settings.certificate_slot = 0;
            if (candidate.settings == s_state.record.settings || commit(candidate))
            {
                s_state.certificate_ready = load_certificate();
                if (s_state.certificate_ready)
                    std::printf("WebUI self-signed certificate renewed; valid until %s. Download it, verify its "
                                "fingerprint and trust it again.\n",
                                s_state.certificate.valid_until);
                std::fflush(stdout);
            }
        }
        else if (std::strncmp(line, "webui confirm", 13) == 0)
        {
            std::printf("\nWebUI confirmation code is wrong or expired; type the original webui command again.\n");
        }
        else if (std::strncmp(line, "webui", 5) == 0 && std::strcmp(line, "webui enable") != 0 &&
                 std::strcmp(line, "webui self-signed-certificate-reset") != 0)
        {
            std::printf("\nUnknown WebUI command. Available: webui recover, webui network-defaults, "
                        "webui access-defaults, webui self-signed-certificate-reset, webui http-bypass, webui enable, webui authorize, "
                        "webui factory-reset\n");
        }
    }
}

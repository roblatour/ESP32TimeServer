// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// WebUI NVS storage, boot settings and startup initialization.
#include "internal.h"

namespace webui::detail
{
    namespace
    {
        esp_err_t open_storage(nvs_open_mode_t mode, nvs_handle_t &nvs)
        {
            return nvs_open_from_partition(s_storage_partition, storage_namespace, mode, &nvs);
        }

        bool old_storage_exists()
        {
            nvs_iterator_t entry = nullptr;
            const bool found = nvs_entry_find(NVS_DEFAULT_PART_NAME, storage_namespace, NVS_TYPE_ANY, &entry) == ESP_OK;
            nvs_release_iterator(entry);
            return found;
        }

        // Copies the WebUI records from the shared nvs partition once; the marker stops a later boot
        // from replacing newer records with old copies if removing those copies fails.
        esp_err_t copy_old_storage(nvs_handle_t to)
        {
            nvs_handle_t from = 0;
            nvs_iterator_t entry = nullptr;
            auto result = nvs_entry_find(NVS_DEFAULT_PART_NAME, storage_namespace, NVS_TYPE_ANY, &entry);
            if (result == ESP_ERR_NVS_NOT_FOUND)
                return ESP_OK;
            if (result == ESP_OK)
                result = nvs_open(storage_namespace, NVS_READONLY, &from);
            while (result == ESP_OK)
            {
                nvs_entry_info_t info{};
                result = nvs_entry_info(entry, &info);
                if (result == ESP_OK && info.type != NVS_TYPE_BLOB)
                    ESP_LOGW(tag, "Unused WebUI record %s was not moved", info.key);
                else if (result == ESP_OK)
                {
                    size_t size = 0;
                    result = nvs_get_blob(from, info.key, nullptr, &size);
                    const std::unique_ptr<uint8_t[]> value{result == ESP_OK ? new (std::nothrow) uint8_t[size + 1] : nullptr};
                    if (result == ESP_OK && !value)
                        result = ESP_ERR_NO_MEM;
                    if (result == ESP_OK)
                        result = nvs_get_blob(from, info.key, value.get(), &size);
                    if (result == ESP_OK)
                        result = nvs_set_blob(to, info.key, value.get(), size);
                    if (value)
                        mbedtls_platform_zeroize(value.get(), size + 1);
                    if (result != ESP_OK)
                        break;
                }
                result = nvs_entry_next(&entry);
            }
            nvs_release_iterator(entry);
            if (from != 0)
                nvs_close(from);
            return result == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : result;
        }

        bool partition_marker_present()
        {
            nvs_handle_t nvs = 0;
            uint8_t value = 0;
            const bool present = nvs_open(partition_marker_namespace, NVS_READONLY, &nvs) == ESP_OK &&
                                 nvs_get_u8(nvs, partition_marker_key, &value) == ESP_OK && value != 0;
            if (nvs != 0)
                nvs_close(nvs);
            return present;
        }

        void save_partition_marker()
        {
            nvs_handle_t nvs = 0;
            auto result = nvs_open(partition_marker_namespace, NVS_READWRITE, &nvs);
            if (result == ESP_OK)
            {
                result = nvs_set_u8(nvs, partition_marker_key, 1);
                if (result == ESP_OK)
                    result = nvs_commit(nvs);
                nvs_close(nvs);
            }
            if (result != ESP_OK)
                ESP_LOGW(tag, "Could not record that the %s partition is in use: %s", storage_partition, esp_err_to_name(result));
        }
    }

    bool prepare_storage()
    {
        auto result = nvs_flash_init_partition(storage_partition);
        if (result == ESP_ERR_NOT_FOUND)
        {
            ESP_LOGW(tag, "No %s partition: WebUI records stay in the smaller nvs partition until a serial flash installs the new partition table",
                     storage_partition);
            return true;
        }
        const bool old_records = old_storage_exists();
        const bool in_use = partition_marker_present();
        // Until this firmware has used the partition it holds nothing of value (for example, data left in that
        // flash region by an older partition layout), so unusable contents may be cleared.
        if ((result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) && !in_use)
        {
            ESP_LOGW(tag, "Formatting the %s partition before first use", storage_partition);
            result = nvs_flash_erase_partition(storage_partition);
            if (result == ESP_OK)
                result = nvs_flash_init_partition(storage_partition);
        }
        if (result != ESP_OK)
        {
            ESP_LOGE(tag, "WebUI storage partition %s unavailable: %s%s", storage_partition, esp_err_to_name(result),
                     in_use ? "; its records were retained" : "");
            return false;
        }
        nvs_handle_t to = 0;
        result = nvs_open_from_partition(storage_partition, storage_namespace, NVS_READWRITE, &to);
        if (result != ESP_OK)
        {
            ESP_LOGE(tag, "WebUI storage partition %s unavailable: %s", storage_partition, esp_err_to_name(result));
            return false;
        }
        uint8_t moved = 0;
        size_t size = sizeof(moved);
        if (nvs_get_blob(to, moved_key, &moved, &size) != ESP_OK)
        {
            moved = 1;
            result = copy_old_storage(to);
            if (result == ESP_OK)
                result = nvs_set_blob(to, moved_key, &moved, sizeof(moved));
            if (result == ESP_OK)
                result = nvs_commit(to);
            if (result != ESP_OK)
            {
                nvs_close(to);
                // The originals are intact; keep using them and retry the move at the next boot.
                ESP_LOGE(tag, "Could not move WebUI records to %s (%s); using the nvs partition", storage_partition,
                         esp_err_to_name(result));
                return true;
            }
            if (old_records)
                ESP_LOGI(tag, "WebUI records moved to the %s partition", storage_partition);
        }
        nvs_close(to);
        s_storage_partition = storage_partition;
        if (!in_use)
            save_partition_marker();
        if (old_records)
        {
            nvs_handle_t from = 0;
            result = nvs_open(storage_namespace, NVS_READWRITE, &from);
            if (result == ESP_OK)
            {
                result = nvs_erase_all(from);
                if (result == ESP_OK)
                    result = nvs_commit(from);
                nvs_close(from);
            }
            if (result != ESP_OK)
                ESP_LOGW(tag, "Could not remove the old WebUI records from nvs: %s", esp_err_to_name(result));
        }
        return true;
    }

    esp_err_t write_blob(const char *key, const void *value, size_t size)
    {
        nvs_handle_t nvs = 0;
        auto result = open_storage(NVS_READWRITE, nvs);
        if (result == ESP_OK)
        {
            result = nvs_set_blob(nvs, key, value, size);
            if (result == ESP_OK)
                result = nvs_commit(nvs);
            nvs_close(nvs);
        }
        if (result != ESP_OK)
            ESP_LOGE(tag, "WebUI record write failed (%s): %s", key, esp_err_to_name(result));
        return result;
    }

    namespace
    {
        esp_err_t read_blob(const char *key, void *value, size_t &size)
        {
            nvs_handle_t nvs = 0;
            auto result = open_storage(NVS_READONLY, nvs);
            if (result == ESP_OK)
            {
                result = nvs_get_blob(nvs, key, value, &size);
                nvs_close(nvs);
            }
            return result;
        }
    }

    esp_err_t read_drafts(size_t index, char *value, size_t &size)
    {
        const auto result = read_blob(draft_keys[index], value, size);
        if (result == ESP_ERR_NVS_NOT_FOUND)
            size = 0;
        return result == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : result;
    }

    // NVS skips rewriting an unchanged blob, so repeated saves of the same proposals do not wear flash.
    esp_err_t store_drafts(size_t index, const char *value)
    {
        nvs_handle_t nvs = 0;
        auto result = open_storage(NVS_READWRITE, nvs);
        if (result != ESP_OK)
            return result;
        if (*value == '\0')
        {
            result = nvs_erase_key(nvs, draft_keys[index]);
            result = result == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : result == ESP_OK ? nvs_commit(nvs)
                                                                                 : result;
        }
        else
        {
            result = nvs_set_blob(nvs, draft_keys[index], value, std::strlen(value));
            if (result == ESP_OK)
                result = nvs_commit(nvs);
        }
        nvs_close(nvs);
        if (result != ESP_OK)
            ESP_LOGE(tag, "WebUI proposal storage failed (%s): %s", draft_keys[index], esp_err_to_name(result));
        return result;
    }

    void erase_drafts(bool secret)
    {
        for (size_t index = 0; index < (secret ? std::size(draft_keys) : 1); ++index)
            store_drafts(index, "");
    }

    // Leaves storage as a first boot finds it. The move marker is kept so records left in the
    // shared nvs partition by an earlier layout are never copied back.
    bool erase_all_records()
    {
        nvs_handle_t nvs = 0;
        auto result = open_storage(NVS_READWRITE, nvs);
        if (result == ESP_OK)
        {
            result = nvs_erase_all(nvs);
            if (result == ESP_OK && std::strcmp(s_storage_partition, storage_partition) == 0)
            {
                const uint8_t moved = 1;
                result = nvs_set_blob(nvs, moved_key, &moved, sizeof(moved));
            }
            if (result == ESP_OK)
                result = nvs_commit(nvs);
            nvs_close(nvs);
        }
        if (result != ESP_OK)
            ESP_LOGE(tag, "WebUI factory reset could not erase its records: %s", esp_err_to_name(result));
        return result == ESP_OK;
    }

    bool commit(const Record &candidate)
    {
        if (s_state.storage_fault.load())
            return false;
        const auto stage = [](uint8_t slot, EncodedRecord &&bytes)
        {
            const auto result = write_blob(settings_keys[slot], bytes.data(), bytes.size());
            mbedtls_platform_zeroize(bytes.data(), bytes.size());
            return result == ESP_OK;
        };
        const auto activate = [](uint8_t slot)
        {
            return write_blob(settings_selector, &slot, sizeof(slot)) == ESP_OK;
        };
        const auto result = commit_record(s_state.active_slot, s_state.record, candidate, stage, activate);
        if (result == CommitResult::activation_failed)
        {
            // A flash failure can leave either selector visible. Keep both records
            // intact and refuse further writes until reloading the selector at boot.
            s_state.storage_fault.store(true);
            ESP_LOGE(tag, "WebUI configuration fault: restart from the physical console to reload the committed slot");
        }
        if (result != CommitResult::ok)
            return false;
        random_hex(s_state.revision);
        return true;
    }

    bool provision_password(Record candidate)
    {
        // The first-use password is fixed and documented; the bootstrap flag forces a change at first sign-in.
        const bool success = make_credential(default_password, true, candidate.credential) && commit(candidate);
        if (success)
        {
            std::printf("\nLocal WebUI password set to the default '%s'; change it at first sign-in.\n", default_password);
            std::fflush(stdout);
        }
        mbedtls_platform_zeroize(&candidate.credential, sizeof(candidate.credential));
        return success;
    }

    bool read_boot_settings(const Settings &defaults)
    {
        uint8_t active = no_active_slot;
        size_t size = sizeof(active);
        const auto selector_result = read_blob(settings_selector, &active, size);
        if (selector_result == ESP_ERR_NVS_NOT_FOUND)
        {
            s_state.fresh = true;
            return true;
        }
        if (selector_result != ESP_OK || size != sizeof(active) || active >= std::size(settings_keys))
        {
            ESP_LOGE(tag, "WebUI disabled: configuration selector missing or unreadable (%s)", esp_err_to_name(selector_result));
            return false;
        }
        // Runs on the small app_main stack, where decode() already needs a full Record candidate.
        const std::unique_ptr<uint8_t[]> buffer{new (std::nothrow) uint8_t[max_record_size]};
        if (!buffer)
        {
            ESP_LOGE(tag, "WebUI disabled: no memory to read the saved configuration");
            return false;
        }
        uint8_t *const bytes = buffer.get();
        size = max_record_size;
        const auto settings_result = read_blob(settings_keys[active], bytes, size);
        if (settings_result != ESP_OK)
        {
            mbedtls_platform_zeroize(bytes, max_record_size);
            ESP_LOGE(tag, "WebUI disabled: selected configuration missing or unreadable (%s)", esp_err_to_name(settings_result));
            return false;
        }
        const auto result = decode(bytes, size, defaults, s_state.record);
        // Set when a later firmware's decoder accepts an older schema; initialize() then rewrites it.
        s_state.record_rewrite_pending = result == DecodeResult::ok && bytes[3] != schema_version;
        mbedtls_platform_zeroize(bytes, max_record_size);
        if (result != DecodeResult::ok)
        {
            ESP_LOGE(tag, "WebUI disabled: %s settings schema; record retained",
                     result == DecodeResult::unsupported ? "unsupported" : "corrupt");
            return false;
        }
        if (const char *problem = validate_network(s_state.record.settings.network); problem != nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: invalid saved network settings; record retained. %s", problem);
            return false;
        }
        if (!valid_mqtt_broker(s_state.record.settings.device.mqtt_broker.data()))
        {
            ESP_LOGE(tag, "WebUI disabled: invalid saved MQTT broker; record retained");
            return false;
        }
        for (const auto &field : timing_fields)
            if (!load_shedding_field(field) && s_state.record.settings.timing.*field.value > timing_maximum(field))
            {
                ESP_LOGE(tag, "WebUI disabled: saved %s exceeds this firmware's limit; record retained", field.id);
                return false;
            }
        if (!supported_ip_mode(s_state.record.settings.ip_mode, PreferIPvX, l2_only_supported))
        {
            ESP_LOGE(tag, "WebUI disabled: saved IP mode exceeds this build's network options; record retained");
            return false;
        }
        if (const char *problem = access_problem(s_state.record); problem != nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: invalid saved access settings; record retained. %s", problem);
            return false;
        }
        if (const char *problem = key_problem(s_state.record.settings); problem != nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: invalid saved key configuration; record retained. %s", problem);
            return false;
        }
        if (const char *problem = service_problem(s_state.record.settings); problem != nullptr)
        {
            ESP_LOGE(tag, "WebUI disabled: invalid saved service settings; record retained. %s", problem);
            return false;
        }
        for (const auto &field : timing_fields)
        {
            if (!load_shedding_field(field))
                continue;
            auto &saved = s_state.record.settings.timing.*field.value;
            const auto limit = timing_maximum(field);
            if (saved <= limit)
                continue;
            ESP_LOGW(tag, "Saved %s (%lu requests/s) exceeds this firmware's limit; "
                          "the stored value will be lowered to %lu requests/s",
                     field.id, static_cast<unsigned long>(saved), static_cast<unsigned long>(limit));
            saved = limit;
            s_state.record_rewrite_pending = true;
        }
        s_state.active_slot = active;
        s_state.boot_settings = s_state.record.settings;
        s_ptp_active_key.store(s_state.boot_settings.keys.ptp_active, std::memory_order_release);
        ntpAuthenticationRequired = s_state.boot_settings.ntp_authentication_required != 0;
        ntpAuthenticationEnabled = s_state.boot_settings.ntp_authentication_enabled != 0;
        apply_live_services(s_state.boot_settings.services);
        apply_live_mqtt(s_state.boot_settings);
        apply_live_ote(s_state.boot_settings);
        if (!apply_live_display(s_state.boot_settings))
            return false;
        return true;
    }

    bool load_certificate()
    {
        const uint8_t slot = s_state.record.settings.certificate_slot;
        mbedtls_platform_zeroize(&s_state.uploaded, sizeof(s_state.uploaded));
        if (slot != 0)
        {
            size_t size = sizeof(s_state.uploaded);
            const auto result = read_blob(certificate_keys[slot - 1], &s_state.uploaded, size);
            if (result != ESP_OK || size != sizeof(s_state.uploaded) ||
                inspect_identity(s_state.uploaded.certificate, s_state.uploaded.private_key, 0, s_state.certificate) != ESP_OK)
            {
                mbedtls_platform_zeroize(&s_state.uploaded, sizeof(s_state.uploaded));
                ESP_LOGE(tag, "WebUI disabled: selected TLS identity is invalid or unreadable; use webui self-signed-certificate-reset");
                return false;
            }
        }
        else if (inspect_identity(s_state.identity.certificate, s_state.identity.private_key, 0, s_state.certificate) != ESP_OK)
        {
            ESP_LOGE(tag, "WebUI disabled: self-signed TLS identity could not be verified");
            return false;
        }
        std::printf("\nWebUI %s certificate SHA-256: %s\n", slot == 0 ? "self-signed" : "uploaded",
                    s_state.certificate.fingerprint);
        std::fflush(stdout);
        return true;
    }

    bool initialize()
    {
        if (psa_crypto_init() != PSA_SUCCESS)
        {
            ESP_LOGE(tag, "WebUI disabled: could not initialize cryptography");
            return false;
        }
        size_t size = sizeof(s_state.identity);
        auto identity_result = read_blob(identity_key, &s_state.identity, size);
        if ((identity_result != ESP_OK && identity_result != ESP_ERR_NVS_NOT_FOUND) ||
            (identity_result == ESP_OK && size != sizeof(s_state.identity)))
        {
            ESP_LOGE(tag, "Web UI HTTPS disabled: unreadable TLS identity (%s)", esp_err_to_name(identity_result));
            if (s_state.fresh)
                return false;
            identity_result = ESP_ERR_INVALID_STATE;
        }
        if (s_state.fresh)
        {
            if (identity_result != ESP_ERR_NVS_NOT_FOUND)
            {
                ESP_LOGE(tag, "WebUI disabled: settings record missing beside an existing TLS identity");
                return false;
            }
            if (!provision_password(s_state.record))
                return false;
        }
        if (s_state.record_rewrite_pending)
        {
            if (!commit(s_state.record))
            {
                ESP_LOGE(tag, "WebUI disabled: could not persist the updated settings record");
                return false;
            }
            s_state.record_rewrite_pending = false;
        }

        if (identity_result == ESP_ERR_NVS_NOT_FOUND)
        {
            s_state.identity_pending = true;
            std::printf("\nWebUI self-signed HTTPS certificate will be created when Ethernet is ready and GNSS time is available.\n");
        }
        if (identity_result == ESP_OK ||
            (identity_result == ESP_ERR_NVS_NOT_FOUND && s_state.record.settings.certificate_slot != 0))
            s_state.certificate_ready = load_certificate();
        else if (identity_result != ESP_ERR_NVS_NOT_FOUND)
            mbedtls_platform_zeroize(&s_state.identity, sizeof(s_state.identity));
        std::printf("WebUI serial commands: webui recover, webui network-defaults, webui access-defaults, webui self-signed-certificate-reset, webui http-bypass, webui enable, webui authorize, webui factory-reset\n");
        if (s_state.boot_settings.enabled != webui_disabled && s_state.boot_settings.login_required &&
            s_state.record.credential.bootstrap != 0)
            ESP_LOGW(tag, "WebUI password is the default '%s'; change it at first sign-in.", default_password);
        random_hex(s_state.revision);
        return true;
    }
}

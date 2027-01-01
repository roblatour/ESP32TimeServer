// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Persisted GNSS receiver identity and baud rate data.
#include "custom/gnss/gnss_nvs.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_service.h"
#include "ESP32TimeServerSettings.h"
#include "esp_log.h"
#include "nvs.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr char gnss_NVS_NAMESPACE[] = "gnss_state";

static constexpr char gnss_NVS_KEY_ID_TYPE[] = "id_type";

static constexpr char gnss_NVS_KEY_ID_VALUE[] = "id_value";

static constexpr char gnss_NVS_KEY_MAX_BAUD[] = "max_baud";

static constexpr char gnss_NVS_KEY_INITIAL_BAUD[] = "initial_baud";

static constexpr char gnss_NVS_KEY_ATTEMPT_NO_SIGNAL_RECOVERY[] = "no_sig_rcv";

static constexpr char gnss_ID_TYPE_UNIQID[] = "uniqid";

static constexpr char gnss_ID_TYPE_MODULE_FP[] = "module_fp";

static constexpr char gnss_ID_TYPE_GENERIC[] = "generic";

static constexpr char gnss_ID_VALUE_UNDETERMINED[] = "undetermined_gnss_board";

uint32_t get_highest_candidate_gnss_baud()
{
    return 921600;
}

void build_candidate_baud_rates(std::vector<uint32_t> &out)
{
    static constexpr uint32_t all_candidate_baud_rates[] = {4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};

    out.assign(std::begin(all_candidate_baud_rates), std::end(all_candidate_baud_rates));
}

bool load_gnss_nvs_data(gnss_nvs_data_t *data)
{
    if (data == nullptr)
        return false;

    *data = gnss_nvs_data_t{};

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(gnss_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
        return true;
    if (err != ESP_OK)
        return false;

    bool has_id_type_key = false;
    size_t type_length = 0;
    err = nvs_get_str(handle, gnss_NVS_KEY_ID_TYPE, nullptr, &type_length);
    if (err == ESP_OK && type_length > 0)
    {
        has_id_type_key = true;
        if (type_length > sizeof(data->id_type))
            type_length = sizeof(data->id_type);
        if (nvs_get_str(handle, gnss_NVS_KEY_ID_TYPE, data->id_type, &type_length) == ESP_OK)
            data->has_id_type = data->id_type[0] != '\0';
    }

    bool has_id_value_key = false;
    size_t value_length = 0;
    err = nvs_get_str(handle, gnss_NVS_KEY_ID_VALUE, nullptr, &value_length);
    if (err == ESP_OK && value_length > 0)
    {
        has_id_value_key = true;
        if (value_length > sizeof(data->id_value))
            value_length = sizeof(data->id_value);
        (void)nvs_get_str(handle, gnss_NVS_KEY_ID_VALUE, data->id_value, &value_length);
    }

    bool has_initial_baud_key = nvs_get_u32(handle, gnss_NVS_KEY_INITIAL_BAUD, &data->initial_baud) == ESP_OK;
    bool has_max_baud_key = nvs_get_u32(handle, gnss_NVS_KEY_MAX_BAUD, &data->max_baud) == ESP_OK;

    data->has_stored_data = has_id_type_key || has_id_value_key || has_initial_baud_key || has_max_baud_key;

    nvs_close(handle);
    return true;
}

bool save_gnss_nvs_data(const gnss_identity_t &identity, uint32_t initial_baud, uint32_t max_baud)
{
    if (!identity.valid || identity.type[0] == '\0' || identity.value[0] == '\0' || initial_baud == 0 || max_baud == 0)
        return false;

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(gnss_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
        return false;

    uint32_t stored_initial_baud = 0;
    if (nvs_get_u32(handle, gnss_NVS_KEY_INITIAL_BAUD, &stored_initial_baud) == ESP_OK &&
        stored_initial_baud > 0 && stored_initial_baud < initial_baud)
        initial_baud = stored_initial_baud;

    err = nvs_set_str(handle, gnss_NVS_KEY_ID_TYPE, identity.type);
    if (err == ESP_OK)
        err = nvs_set_str(handle, gnss_NVS_KEY_ID_VALUE, identity.value);
    if (err == ESP_OK)
        err = nvs_set_u32(handle, gnss_NVS_KEY_INITIAL_BAUD, initial_baud);
    if (err == ESP_OK)
        err = nvs_set_u32(handle, gnss_NVS_KEY_MAX_BAUD, max_baud);
    if (err == ESP_OK)
        err = nvs_commit(handle);

    nvs_close(handle);
    return err == ESP_OK;
}

bool save_gnss_nvs_initial_baud(uint32_t initial_baud)
{
    if (initial_baud == 0)
        return false;

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(gnss_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK)
    {
        uint32_t stored_initial_baud = 0;
        if (nvs_get_u32(handle, gnss_NVS_KEY_INITIAL_BAUD, &stored_initial_baud) == ESP_OK &&
            stored_initial_baud > 0 && stored_initial_baud < initial_baud)
            initial_baud = stored_initial_baud;
        err = nvs_set_u32(handle, gnss_NVS_KEY_INITIAL_BAUD, initial_baud);
    }
    if (err == ESP_OK)
        err = nvs_commit(handle);

    if (handle != 0)
        nvs_close(handle);
    return err == ESP_OK;
}

void clear_gnss_nvs_data()
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(gnss_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
        return;

    err = nvs_erase_key(handle, gnss_NVS_KEY_ID_TYPE);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return;
    }

    err = nvs_erase_key(handle, gnss_NVS_KEY_ID_VALUE);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return;
    }

    err = nvs_erase_key(handle, gnss_NVS_KEY_INITIAL_BAUD);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return;
    }

    err = nvs_erase_key(handle, gnss_NVS_KEY_MAX_BAUD);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return;
    }

    err = nvs_erase_key(handle, gnss_NVS_KEY_ATTEMPT_NO_SIGNAL_RECOVERY);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return;
    }

    (void)nvs_commit(handle);
    nvs_close(handle);
}

gnss_identity_t query_gnss_identity()
{
    gnss_identity_t identity{};

    char unique_chip_id[13]{};
    const gnss::Status unique_result = s_gnss.unique_id(unique_chip_id, 2000);
    if (unique_result == gnss::Status::ok && unique_chip_id[0] != '\0')
    {
        snprintf(identity.type, sizeof(identity.type), "%s", gnss_ID_TYPE_UNIQID);
        snprintf(identity.value, sizeof(identity.value), "%s", unique_chip_id);
        identity.valid = true;
        return identity;
    }
    TIMING_LOGW(TAG, "GNSS unique-ID query failed: %s", gnss::status_name(unique_result));

    gnss::ModuleInformation module{};
    const gnss::Status module_result = s_gnss.module_information(module, 2000);
    if (module_result == gnss::Status::ok && module.module_name[0] != '\0')
    {
        snprintf(identity.type, sizeof(identity.type), "%s", gnss_ID_TYPE_MODULE_FP);
        snprintf(identity.value,
                 sizeof(identity.value),
                 "%s|%s|FW%u.%u|PR%u.%u",
                 module.module_name,
                 module.firmware_type,
                 static_cast<unsigned int>(module.firmware_high),
                 static_cast<unsigned int>(module.firmware_low),
                 static_cast<unsigned int>(module.protocol_high),
                 static_cast<unsigned int>(module.protocol_low));
        identity.valid = true;
        return identity;
    }
    TIMING_LOGW(TAG, "GNSS module-information query failed: %s", gnss::status_name(module_result));

    snprintf(identity.type, sizeof(identity.type), "%s", gnss_ID_TYPE_GENERIC);
    snprintf(identity.value, sizeof(identity.value), "%s", gnss_ID_VALUE_UNDETERMINED);
    identity.valid = true;
    return identity;
}

bool gnss_identity_matches(const gnss_nvs_data_t &stored, const gnss_identity_t &current)
{
    if (!stored.has_id_type || !current.valid)
        return false;

    return strcmp(stored.id_type, current.type) == 0 && strcmp(stored.id_value, current.value) == 0;
}

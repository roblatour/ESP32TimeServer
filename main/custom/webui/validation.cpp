// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Validation of proposed WebUI settings.
#include "internal.h"

namespace webui::detail
{
    bool valid_mqtt_broker(std::string_view value)
    {
        return webui::valid_mqtt_broker(value, [](std::string_view value)
                                        {
    char text[INET6_ADDRSTRLEN]{};
    if (value.size() >= sizeof(text))
        return false;
    value.copy(text, value.size());
    in6_addr address{};
    return inet_pton(AF_INET6, text, &address) == 1; });
    }

    const char *service_problem(const Settings &settings)
    {
        if (const char *problem = validate_features(settings); problem != nullptr)
            return problem;
        return validate_services(settings, compiled_services, (settings.features & (feature_mqtt | feature_ote)) != 0);
    }

    const char *key_problem(const Settings &settings)
    {
        if (settings.ntp_authentication_required && !settings.ntp_authentication_enabled)
            return "Required NTP authentication needs NTP Authentication.";
        if (settings.timing.ptp_l2_auth_required && !settings.timing.ptp_l2_auth_enabled)
            return "Required PTP authentication needs PTP authentication enabled.";
        return validate_keys(settings.keys, settings.ntp_authentication_required,
                             settings.timing.ptp_l2_auth_required != 0);
    }

    TimingAvailability timing_availability(const TimingField &field)
    {
        if (field.value == &TimingSettings::ntp_dispersion_ppm || field.value == &TimingSettings::gnss_safeguard_seconds)
            return {false, "Firmware rebuild required."};
        if (field.value == &TimingSettings::gnss_nmea_baud)
            return {true, "Used when GNSS u-blox Compliant Receiver is disabled. Changes require a restart."};
        return {true, nullptr};
    }

    uint32_t timing_maximum(const TimingField &field)
    {
        if (load_shedding_field(field) || field.value == &TimingSettings::mqtt_ntp_client_limit)
            return s_state.defaults.timing.*field.value;
        return field.max;
    }

    bool editable_secret_field(SecretField field)
    {
        (void)field;
        return true;
    }

    bool editable_device_text(const DeviceTextField &field, bool https)
    {
        return field.value != mqtt_broker_field.value || https;
    }

    const char *access_problem(const Record &record)
    {
        const bool ote_enabled = (record.settings.features & feature_ote) != 0 && record.settings.secrets.get(SecretField::ote_password)[0] != '\0';
        const auto port = record.settings.timing.ote_port;
        return validate_access(record.settings, record.credential.bootstrap != 0,
                               ote_enabled && port == 80, ote_enabled && port == 443);
    }
}

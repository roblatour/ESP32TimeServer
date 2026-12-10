#pragma once

// Host substitute for the WebUI effective settings used by native_ote.cpp.
// With no saved WebUI settings, the effective values equal the compiled settings.

#ifdef _MSC_VER
// native_ote.cpp binds effective values to locals named after the compiled settings, and narrows
// range-checked values (1..65535) to the HTTP server's uint16_t fields.
#pragma warning(disable : 4459 4244)
#endif

#include <cstddef>
#include <array>
#include <cstring>
#include <cstdint>
#include "ESP32TimeServerSettings.h"

namespace webui
{
enum class SecretField : uint8_t { ote_password };
inline constexpr size_t secret_value_limit = 127;
inline const char *effective_secret(SecretField) { return OTEPassword; }
struct OteSettings
{
    std::array<char, secret_value_limit + 1> password{};
    bool enabled = true;
};
inline OteSettings ote_settings = [] {
    OteSettings settings;
    std::memcpy(settings.password.data(), OTEPassword, sizeof(OTEPassword));
    return settings;
}();
inline void ote_settings_snapshot(OteSettings &out) { out = ote_settings; }

struct TimingSettings
{
    uint32_t ote_port = OTEPort;
    uint32_t ote_receive_seconds = OTEReceiveTimeoutSeconds;
    uint32_t ote_upload_seconds = OTEMaxUploadTimeSeconds;
};
inline const TimingSettings &effective_timing()
{
    static const TimingSettings timing;
    return timing;
}

enum class NetworkField : uint8_t { host };
struct NetworkSettings
{
    const char *get(NetworkField) const { return HostName; }
};
inline const NetworkSettings &effective_network()
{
    static const NetworkSettings network;
    return network;
}
inline uint8_t effective_ip_mode() { return static_cast<uint8_t>(PreferIPvX); }
} // namespace webui

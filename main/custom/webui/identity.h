// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include "certificate_request.h"
#include "esp_err.h"
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <span>

namespace webui
{
struct Identity
{
    uint8_t certificate[1024]{};
    uint8_t private_key[384]{};
};

struct UploadedIdentity
{
    uint8_t certificate[max_certificate_pem + 1]{};
    uint8_t private_key[max_private_key_pem + 1]{};
};

struct CertificateInfo
{
    char fingerprint[65]{};
    char subject[96]{};
    char dns_name[80]{};
    char valid_from[24]{};
    char valid_until[24]{};
    uint64_t expiry_utc = 0;
    std::time_t expiry_epoch = 0;
};

// The built-in certificate starts 24 hours before the GNSS time it is created at and lasts 824 days,
// within the 825-day limit Apple platforms apply to TLS server certificates.
inline constexpr std::time_t certificate_backdate_seconds = 24 * 60 * 60;
inline constexpr std::time_t certificate_lifetime_seconds = 824LL * 24 * 60 * 60;
inline constexpr std::time_t certificate_warning_seconds = 6 * 7 * 24 * 60 * 60;
inline constexpr std::time_t certificate_urgent_seconds = 2 * 7 * 24 * 60 * 60;

enum class CertificateExpiry : uint8_t
{
    unknown,
    normal,
    warning,
    urgent
};

inline CertificateExpiry certificate_expiry(std::time_t now, std::time_t expiry)
{
    if (now <= 0 || expiry <= 0)
        return CertificateExpiry::unknown;
    const std::time_t remaining = expiry - now;
    return remaining < certificate_urgent_seconds    ? CertificateExpiry::urgent
           : remaining < certificate_warning_seconds ? CertificateExpiry::warning
                                                     : CertificateExpiry::normal;
}

// Proleptic Gregorian UTC to Unix time, independent of the device time zone.
inline std::time_t certificate_epoch(int year, int month, int day, int hours, int minutes, int seconds)
{
    year -= month <= 2;
    const int era = (year >= 0 ? year : year - 399) / 400;
    const int year_of_era = year - era * 400;
    const int day_of_year = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    const int day_of_era = year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
    const long long days = static_cast<long long>(era) * 146097 + day_of_era - 719468;
    return static_cast<std::time_t>(days * 86400 + hours * 3600 + minutes * 60 + seconds);
}

enum class CertificatePeriod : uint8_t
{
    valid,
    not_yet_valid,
    expired
};

// utc_epoch must be qualified GNSS time; the certificate's validity is derived from it.
esp_err_t generate_identity(Identity &identity, const char *hostname, std::time_t utc_epoch);
// A nonzero utc_epoch must be qualified GNSS time. An otherwise valid identity whose chain is outside
// its validity period at that time returns ESP_ERR_INVALID_STATE, with info and period filled in.
esp_err_t inspect_identity(std::span<const uint8_t> chain, std::span<const uint8_t> key,
                           std::time_t utc_epoch, CertificateInfo &info, CertificatePeriod *period = nullptr);
uint64_t certificate_time_key(const std::tm &utc);
void encode_hex(const uint8_t *input, size_t length, char *output);
}

// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <cstring>
#include <string_view>

namespace webui
{
    inline constexpr size_t min_password_length = 6;
    inline constexpr char default_password[] = "esp32timeserver";
    inline constexpr size_t max_password_length = 128;
    inline constexpr size_t max_certificate_pem = 4095;
    inline constexpr size_t max_private_key_pem = 767;
    inline constexpr size_t max_certificate_body = 32 + 1 + 6 + 1 + 128 + 1 + 4 + 1 +
                                                   max_certificate_pem + max_private_key_pem;

    struct CertificateRequest
    {
        const char *revision = nullptr;
        const char *password = nullptr;
        std::string_view chain;
        std::string_view key;
        bool revert = false;
        // Replaces the device self-signed certificate with a new one created from GNSS time.
        bool reset = false;
    };

    inline bool parse_certificate_request(char (&body)[max_certificate_body + 1], size_t size, CertificateRequest &request)
    {
        if (size > max_certificate_body || std::memchr(body, '\0', size) != nullptr)
            return false;
        body[size] = '\0';
        char *cursor = body;
        const auto line = [&cursor]() -> const char *
        {
            char *end = std::strchr(cursor, '\n');
            if (end == nullptr)
                return nullptr;
            *end = '\0';
            const char *value = cursor;
            cursor = end + 1;
            return value;
        };
        CertificateRequest candidate;
        candidate.revision = line();
        const char *action = line();
        candidate.password = line();
        if (!candidate.revision || std::strlen(candidate.revision) != 32 || !action || !candidate.password ||
            std::strlen(candidate.password) < min_password_length || std::strlen(candidate.password) > max_password_length)
            return false;
        candidate.revert = std::strcmp(action, "revert") == 0;
        candidate.reset = std::strcmp(action, "reset") == 0;
        if (candidate.revert || candidate.reset)
        {
            if (*cursor != '\0')
                return false;
        }
        else
        {
            const char *length_line = line();
            if (std::strcmp(action, "upload") != 0 || !length_line || !*length_line || std::strlen(length_line) > 4)
                return false;
            size_t chain_length = 0;
            for (const char *p = length_line; *p; ++p)
            {
                if (*p < '0' || *p > '9')
                    return false;
                chain_length = chain_length * 10 + (*p - '0');
            }
            const size_t remaining = static_cast<size_t>(body + size - cursor);
            if (chain_length == 0 || chain_length > max_certificate_pem ||
                chain_length >= remaining || remaining - chain_length > max_private_key_pem)
                return false;
            candidate.chain = {cursor, chain_length};
            candidate.key = {cursor + chain_length, remaining - chain_length};
        }
        request = candidate;
        return true;
    }
}

#pragma once

#include <cstddef>
#include <cstdint>

// Host adapter only: auth_crypto_fixture.cpp runs the firmware's PSA call sites (host/include/psa/crypto.h) against
// Windows crypto and captures ESP_LOG output.
struct fixture_key_t
{
    uint8_t data[64]{};
    size_t length = 0;
};
extern fixture_key_t s_fixture_keys[8];
extern bool s_fixture_crypto_failure;
extern bool s_fixture_init_failure;
extern unsigned s_fixture_init_calls, s_fixture_import_calls, s_fixture_destroy_calls;
extern unsigned s_fixture_import_failure_at;
extern unsigned s_fixture_warning_logs, s_fixture_error_logs;
extern char s_fixture_last_log[256];

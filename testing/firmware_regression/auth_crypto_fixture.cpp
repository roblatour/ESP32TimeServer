#include "auth_crypto_fixture.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <bcrypt.h>
#include <cstdarg>
#include <cstring>
#include "esp_log.h"
#include "psa/crypto.h"
#pragma comment(lib, "bcrypt.lib")

fixture_key_t s_fixture_keys[8]{};
bool s_fixture_crypto_failure = false;
bool s_fixture_init_failure = false;
unsigned s_fixture_init_calls = 0, s_fixture_import_calls = 0, s_fixture_destroy_calls = 0;
unsigned s_fixture_import_failure_at = 0;
unsigned s_fixture_warning_logs = 0, s_fixture_error_logs = 0;
char s_fixture_last_log[256]{};

void esp_log_write(esp_log_level_t level, const char *, const char *format, ...)
{
    if (level != ESP_LOG_WARN && level != ESP_LOG_ERROR)
        return;
    ++(level == ESP_LOG_WARN ? s_fixture_warning_logs : s_fixture_error_logs);
    va_list args;
    va_start(args, format);
    vsnprintf(s_fixture_last_log, sizeof(s_fixture_last_log), format, args);
    va_end(args);
}

psa_status_t psa_crypto_init(void)
{
    ++s_fixture_init_calls;
    return s_fixture_crypto_failure || s_fixture_init_failure ? -1 : PSA_SUCCESS;
}
void psa_set_key_type(psa_key_attributes_t *, psa_key_type_t) {}
void psa_set_key_bits(psa_key_attributes_t *, size_t) {}
void psa_set_key_usage_flags(psa_key_attributes_t *, psa_key_usage_t) {}
void psa_set_key_algorithm(psa_key_attributes_t *, psa_algorithm_t) {}
void psa_reset_key_attributes(psa_key_attributes_t *) {}
psa_status_t psa_import_key(const psa_key_attributes_t *, const uint8_t *key, size_t length, psa_key_id_t *id)
{
    ++s_fixture_import_calls;
    if (s_fixture_crypto_failure || length > 64 || s_fixture_import_calls == s_fixture_import_failure_at)
        return -1;
    for (unsigned i = 1; i < 8; ++i)
    {
        if (s_fixture_keys[i].length == 0)
        {
            std::memcpy(s_fixture_keys[i].data, key, length);
            s_fixture_keys[i].length = length;
            *id = i;
            return PSA_SUCCESS;
        }
    }
    return -1;
}
psa_status_t psa_destroy_key(psa_key_id_t id)
{
    ++s_fixture_destroy_calls;
    if (id < 8)
        s_fixture_keys[id] = {};
    return PSA_SUCCESS;
}
psa_status_t psa_hash_abort(psa_hash_operation_t *operation)
{
    if (operation->hash)
        BCryptDestroyHash(operation->hash);
    if (operation->algorithm)
        BCryptCloseAlgorithmProvider(operation->algorithm, 0);
    *operation = {};
    return PSA_SUCCESS;
}
psa_status_t psa_hash_setup(psa_hash_operation_t *operation, psa_algorithm_t)
{
    BCRYPT_ALG_HANDLE algorithm = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    if (s_fixture_crypto_failure || BCryptOpenAlgorithmProvider(&algorithm, BCRYPT_SHA256_ALGORITHM, nullptr, 0) < 0)
        return -1;
    operation->algorithm = algorithm;
    if (BCryptCreateHash(algorithm, &hash, nullptr, 0, nullptr, 0, 0) < 0)
        return -1;
    operation->hash = hash;
    return PSA_SUCCESS;
}
psa_status_t psa_hash_update(psa_hash_operation_t *operation, const uint8_t *data, size_t length)
{
    return BCryptHashData(operation->hash, const_cast<PUCHAR>(data), static_cast<ULONG>(length), 0) < 0 ? -1 : PSA_SUCCESS;
}
psa_status_t psa_hash_finish(psa_hash_operation_t *operation, uint8_t *output, size_t capacity, size_t *length)
{
    if (capacity < 32 || BCryptFinishHash(operation->hash, output, 32, 0) < 0)
        return -1;
    *length = 32;
    return PSA_SUCCESS;
}
psa_status_t psa_mac_compute(psa_key_id_t id, psa_algorithm_t, const uint8_t *data, size_t size, uint8_t *output,
                             size_t capacity, size_t *length)
{
    if (s_fixture_crypto_failure || id >= 8 || s_fixture_keys[id].length == 0 || capacity < 16)
        return -1;
    BCRYPT_ALG_HANDLE algorithm = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    uint8_t full[32]{};
    const auto &key = s_fixture_keys[id];
    const bool ok = BCryptOpenAlgorithmProvider(&algorithm, BCRYPT_SHA256_ALGORITHM, nullptr, BCRYPT_ALG_HANDLE_HMAC_FLAG) >= 0 &&
                    BCryptCreateHash(algorithm, &hash, nullptr, 0, const_cast<PUCHAR>(key.data), static_cast<ULONG>(key.length), 0) >= 0 &&
                    BCryptHashData(hash, const_cast<PUCHAR>(data), static_cast<ULONG>(size), 0) >= 0 &&
                    BCryptFinishHash(hash, full, sizeof(full), 0) >= 0;
    if (hash)
        BCryptDestroyHash(hash);
    if (algorithm)
        BCryptCloseAlgorithmProvider(algorithm, 0);
    if (!ok)
        return -1;
    std::memcpy(output, full, 16);
    *length = 16;
    return PSA_SUCCESS;
}
psa_status_t psa_mac_verify(psa_key_id_t id, psa_algorithm_t algorithm, const uint8_t *data, size_t size,
                            const uint8_t *mac, size_t length)
{
    uint8_t computed[16]{};
    size_t computed_length = 0;
    if (length != sizeof(computed) ||
        psa_mac_compute(id, algorithm, data, size, computed, sizeof(computed), &computed_length) != PSA_SUCCESS)
        return -1;
    uint8_t difference = 0;
    for (size_t i = 0; i < length; ++i)
        difference |= computed[i] ^ mac[i];
    return difference == 0 ? PSA_SUCCESS : PSA_ERROR_INVALID_SIGNATURE;
}

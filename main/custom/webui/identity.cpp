// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#include "identity.h"

#include <cstdio>
#include <cstring>
#include <string_view>
#include "esp_random.h"
#include "mbedtls/oid.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/x509_crt.h"
#include "psa/crypto.h"

namespace webui
{
void encode_hex(const uint8_t *input, size_t length, char *output)
{
    static constexpr char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < length; ++i)
    {
        output[i * 2] = digits[input[i] >> 4];
        output[i * 2 + 1] = digits[input[i] & 15];
    }
    output[length * 2] = '\0';
}

static bool certificate_time(std::time_t utc_epoch, char (&output)[15])
{
    std::tm utc{};
    return gmtime_r(&utc_epoch, &utc) != nullptr &&
           std::strftime(output, sizeof(output), "%Y%m%d%H%M%S", &utc) == sizeof(output) - 1;
}

esp_err_t generate_identity(Identity &identity, const char *hostname, std::time_t utc_epoch)
{
    char not_before[15]{};
    char not_after[15]{};
    const std::time_t start = utc_epoch - certificate_backdate_seconds;
    if (utc_epoch <= certificate_backdate_seconds || !certificate_time(start, not_before) ||
        !certificate_time(start + certificate_lifetime_seconds, not_after))
        return ESP_ERR_INVALID_ARG;

    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attributes, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&attributes, 256);
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_SIGN_HASH | PSA_KEY_USAGE_EXPORT);
    psa_set_key_algorithm(&attributes, PSA_ALG_ECDSA(PSA_ALG_SHA_256));
    mbedtls_svc_key_id_t key_id = MBEDTLS_SVC_KEY_ID_INIT;
    const auto key_result = psa_generate_key(&attributes, &key_id);
    psa_reset_key_attributes(&attributes);
    if (key_result != PSA_SUCCESS)
        return ESP_FAIL;

    mbedtls_pk_context key;
    mbedtls_x509write_cert certificate;
    mbedtls_pk_init(&key);
    mbedtls_x509write_crt_init(&certificate);
    const size_t host_length = std::strlen(hostname);
    bool valid_hostname = host_length > 0 && host_length <= 63;
    for (size_t i = 0; i < host_length && valid_hostname; ++i)
    {
        const char c = hostname[i];
        valid_hostname = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                         (c >= '0' && c <= '9') || (c == '-' && i != 0 && i + 1 != host_length);
    }

    char dns_name[70]{};
    char subject[76]{};
    if (valid_hostname)
    {
        std::snprintf(dns_name, sizeof(dns_name), "%s.local", hostname);
        std::snprintf(subject, sizeof(subject), "CN=%s", dns_name);
    }
    mbedtls_x509_san_list san{};
    san.node.type = MBEDTLS_X509_SAN_DNS_NAME;
    san.node.san.unstructured_name.p = reinterpret_cast<unsigned char *>(dns_name);
    san.node.san.unstructured_name.len = std::strlen(dns_name);
    uint8_t serial[16];
    esp_fill_random(serial, sizeof(serial));
    serial[0] = (serial[0] & 0x7f) | 0x01;
    mbedtls_x509write_crt_set_version(&certificate, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&certificate, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&certificate, &key);
    mbedtls_x509write_crt_set_issuer_key(&certificate, &key);
    mbedtls_asn1_sequence server_auth{};
    server_auth.buf.tag = MBEDTLS_ASN1_OID;
    server_auth.buf.p = reinterpret_cast<unsigned char *>(const_cast<char *>(MBEDTLS_OID_SERVER_AUTH));
    server_auth.buf.len = MBEDTLS_OID_SIZE(MBEDTLS_OID_SERVER_AUTH);
    const bool success = valid_hostname &&
        mbedtls_pk_wrap_psa(&key, key_id) == 0 &&
        mbedtls_x509write_crt_set_subject_name(&certificate, subject) == 0 &&
        mbedtls_x509write_crt_set_issuer_name(&certificate, subject) == 0 &&
        mbedtls_x509write_crt_set_subject_alternative_name(&certificate, &san) == 0 &&
        mbedtls_x509write_crt_set_serial_raw(&certificate, serial, sizeof(serial)) == 0 &&
        mbedtls_x509write_crt_set_validity(&certificate, not_before, not_after) == 0 &&
        mbedtls_x509write_crt_set_basic_constraints(&certificate, 0, -1) == 0 &&
        mbedtls_x509write_crt_set_key_usage(&certificate, MBEDTLS_X509_KU_DIGITAL_SIGNATURE) == 0 &&
        mbedtls_x509write_crt_set_ext_key_usage(&certificate, &server_auth) == 0 &&
        mbedtls_x509write_crt_pem(&certificate, identity.certificate, sizeof(identity.certificate)) == 0 &&
        mbedtls_pk_write_key_pem(&key, identity.private_key, sizeof(identity.private_key)) == 0;
    mbedtls_x509write_crt_free(&certificate);
    mbedtls_pk_free(&key);
    psa_destroy_key(key_id);
    if (!success)
        mbedtls_platform_zeroize(&identity, sizeof(identity));
    return success ? ESP_OK : ESP_FAIL;
}

static int ignore_system_clock_dates(void *, mbedtls_x509_crt *, int, uint32_t *flags)
{
    *flags &= ~(MBEDTLS_X509_BADCERT_EXPIRED | MBEDTLS_X509_BADCERT_FUTURE);
    return 0;
}

static uint64_t time_key(unsigned year, unsigned month, unsigned day, unsigned hour, unsigned minute, unsigned second)
{
    return (((((year * 100ULL + month) * 100 + day) * 100 + hour) * 100 + minute) * 100 + second);
}

uint64_t certificate_time_key(const std::tm &utc)
{
    return time_key(utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec);
}

static uint64_t time_key(const mbedtls_x509_time &utc)
{
    return time_key(utc.year, utc.mon, utc.day, utc.hour, utc.min, utc.sec);
}

static bool valid_chain(mbedtls_x509_crt &leaf, uint64_t now, CertificatePeriod &period)
{
    period = CertificatePeriod::valid;
    if (leaf.ca_istrue ||
        mbedtls_x509_crt_check_key_usage(&leaf, MBEDTLS_X509_KU_DIGITAL_SIGNATURE) != 0 ||
        mbedtls_x509_crt_check_extended_key_usage(&leaf, MBEDTLS_OID_SERVER_AUTH,
                                                MBEDTLS_OID_SIZE(MBEDTLS_OID_SERVER_AUTH)) != 0)
        return false;
    size_t count = 0;
    size_t wire_length = 0;
    for (auto *cert = &leaf; cert != nullptr; cert = cert->next)
    {
        wire_length += cert->raw.len;
        if (++count > 3 || wire_length > 3072)
            return false;
        if (now != 0 && period == CertificatePeriod::valid)
        {
            if (now < time_key(cert->valid_from))
                period = CertificatePeriod::not_yet_valid;
            else if (now > time_key(cert->valid_to))
                period = CertificatePeriod::expired;
        }
        if (auto *issuer = cert->next)
        {
            if (!issuer->ca_istrue || (cert->raw.len == issuer->raw.len &&
                                      std::memcmp(cert->raw.p, issuer->raw.p, cert->raw.len) == 0))
                return false;
            auto anchor = *issuer;
            anchor.next = nullptr;
            uint32_t flags = 0;
            // Mbed TLS reads the firmware's internal TAI clock, not the qualified UTC supplied above.
            if (mbedtls_x509_crt_verify(cert, &anchor, nullptr, nullptr, &flags, ignore_system_clock_dates, nullptr) != 0)
                return false;
        }
    }
    return true;
}

esp_err_t inspect_identity(std::span<const uint8_t> chain, std::span<const uint8_t> private_key,
                           std::time_t utc_epoch, CertificateInfo &info, CertificatePeriod *period)
{
    CertificatePeriod chain_period = CertificatePeriod::valid;
    if (period != nullptr)
        *period = chain_period;
    std::tm utc{};
    if (utc_epoch != 0 && gmtime_r(&utc_epoch, &utc) == nullptr)
        return ESP_ERR_INVALID_ARG;
    const uint64_t now = utc_epoch == 0 ? 0 : certificate_time_key(utc);
    const size_t cert_length = strnlen(reinterpret_cast<const char *>(chain.data()), chain.size());
    const size_t key_length = strnlen(reinterpret_cast<const char *>(private_key.data()), private_key.size());
    if (cert_length == 0 || cert_length == chain.size() ||
        key_length == 0 || key_length == private_key.size())
        return ESP_ERR_INVALID_SIZE;
    const auto *pem = reinterpret_cast<const char *>(chain.data());
    const auto *key_pem = reinterpret_cast<const char *>(private_key.data());
    if (!std::string_view(pem, cert_length).starts_with("-----BEGIN CERTIFICATE-----") ||
        (!std::string_view(key_pem, key_length).starts_with("-----BEGIN PRIVATE KEY-----") &&
         !std::string_view(key_pem, key_length).starts_with("-----BEGIN EC PRIVATE KEY-----")))
        return ESP_ERR_INVALID_RESPONSE;
    mbedtls_x509_crt certificate;
    mbedtls_pk_context key;
    mbedtls_x509_crt_init(&certificate);
    mbedtls_pk_init(&key);
    uint8_t fingerprint[32];
    size_t written = 0;
    const bool success = mbedtls_x509_crt_parse(&certificate, chain.data(), cert_length + 1) == 0 &&
        mbedtls_pk_parse_key(&key, private_key.data(), key_length + 1, nullptr, 0) == 0 &&
        mbedtls_pk_get_key_type(&key) == PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1) &&
        mbedtls_pk_get_bitlen(&key) == 256 &&
        mbedtls_pk_check_pair(&certificate.pk, &key) == 0 &&
        valid_chain(certificate, now, chain_period) &&
        psa_hash_compute(PSA_ALG_SHA_256, certificate.raw.p, certificate.raw.len,
                         fingerprint, sizeof(fingerprint), &written) == PSA_SUCCESS &&
        written == sizeof(fingerprint);
    if (success)
    {
        info = {};
        encode_hex(fingerprint, sizeof(fingerprint), info.fingerprint);
        mbedtls_x509_dn_gets(info.subject, sizeof(info.subject), &certificate.subject);
        mbedtls_x509_subject_alternative_name san{};
        if (mbedtls_x509_parse_subject_alt_name(&certificate.subject_alt_names.buf, &san) == 0 &&
            san.type == MBEDTLS_X509_SAN_DNS_NAME && san.san.unstructured_name.len < sizeof(info.dns_name))
            std::memcpy(info.dns_name, san.san.unstructured_name.p, san.san.unstructured_name.len);
        const auto &expiry = certificate.valid_to;
        const auto &start = certificate.valid_from;
        std::snprintf(info.valid_from, sizeof(info.valid_from), "%04u-%02u-%02u UTC",
                      static_cast<unsigned>(start.year) % 10000u, static_cast<unsigned>(start.mon) % 100u,
                      static_cast<unsigned>(start.day) % 100u);
        std::snprintf(info.valid_until, sizeof(info.valid_until), "%04u-%02u-%02u UTC",
                      static_cast<unsigned>(expiry.year) % 10000u, static_cast<unsigned>(expiry.mon) % 100u,
                      static_cast<unsigned>(expiry.day) % 100u);
        info.expiry_utc = time_key(expiry);
        info.expiry_epoch = certificate_epoch(expiry.year, expiry.mon, expiry.day, expiry.hour, expiry.min, expiry.sec);
    }
    mbedtls_pk_free(&key);
    mbedtls_x509_crt_free(&certificate);
    if (!success)
        return ESP_ERR_INVALID_RESPONSE;
    if (period != nullptr)
        *period = chain_period;
    return chain_period == CertificatePeriod::valid ? ESP_OK : ESP_ERR_INVALID_STATE;
}
}

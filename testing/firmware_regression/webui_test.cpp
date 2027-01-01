// WebUI host regression tests. They compile the real main/custom/webui translation units and the
// application bridge against the shared host layer; this file supplies only the device boundary.
#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include "freertos/FreeRTOS.h"

// Lets a test make the recent-request and follower tables look busy to a non-blocking reader.
bool mock_critical_busy = false;
#undef portTRY_ENTER_CRITICAL
#define portTRY_ENTER_CRITICAL(mux, timeout) ((void)(mux), (void)(timeout), mock_critical_busy ? pdFALSE : pdTRUE)

#include "webui_assets.h"
#include "custom/webui/http.cpp"
#include "custom/webui/auth.cpp"
#include "custom/webui/validation.cpp"
#include "custom/webui/state.cpp"
#include "custom/webui/storage.cpp"
#include "custom/webui/identity.cpp"
#include "custom/webui/certificate.cpp"
#include "custom/webui/settings_response.cpp"
#include "custom/webui/settings_update.cpp"
#include "custom/webui/live.cpp"
#include "custom/webui/serial_console.cpp"
#include "custom/webui/server.cpp"
#include "custom/webui/webui.cpp"
#include "custom/app/webui_bridge.cpp"

constexpr int64_t mock_second = 1000000;
int64_t mock_now = mock_second;

// An HTTP request with the headers, body and captured response the handlers see.
struct Request : httpd_req
{
    const char *cookie = "";
    const char *host = "";
    const char *origin = "";
    const char *csrf = "";
    const char *type = "application/x-www-form-urlencoded";
    std::string payload;
    size_t body_offset = 0;
    std::string set_cookie;
    std::string retry_after;
    std::string status;
    std::string response;
    std::string response_type;
    bool secured = false, complete = false;

    Request() : httpd_req{} { method = HTTP_GET; }
    explicit Request(const char *path) : Request()
    {
        std::strncpy(const_cast<char *>(uri), path, sizeof(uri) - 1);
    }
    Request(const Request &) = default;
    Request &operator=(const Request &other)
    {
        if (this != &other)
        {
            this->~Request();
            new (this) Request(other);
        }
        return *this;
    }
};

static Request &as_request(httpd_req *request) { return *static_cast<Request *>(request); }

// --- Time, logging and system ---
extern "C" int64_t esp_timer_get_time(void) { return mock_now; }
std::vector<std::string> warnings;
void esp_log_write(esp_log_level_t level, const char *, const char *format, ...)
{
    if (level != ESP_LOG_WARN)
        return;
    char message[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    warnings.emplace_back(message);
}
unsigned direct_restarts = 0;
void esp_restart(void)
{
    ++direct_restarts;
    std::abort();
}
void esp_fill_random(void *buffer, size_t length) { std::memset(buffer, 0xbb, length); }
bool mock_timezone_ok = true;
int setenv(const char *name, const char *value, int) { return mock_timezone_ok ? _putenv_s(name, value) : -1; }

// --- FreeRTOS ---
static StaticSemaphore_t mock_mutex_memory;
bool mock_request_busy = false;
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *memory) { return reinterpret_cast<SemaphoreHandle_t>(memory); }
BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t ticks)
{
    if (mutex != webui::detail::s_request_mutex)
        return pdTRUE;
    assert(ticks == 0);
    return mock_request_busy ? pdFALSE : pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
unsigned switch_configs = 0, switch_reads = 0, notifications = 0;
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return nullptr; }
void vTaskNotifyGiveFromISR(TaskHandle_t, BaseType_t *) { ++notifications; }
void vTaskDelay(TickType_t ticks) { mock_now += static_cast<int64_t>(ticks) * 1000LL; }
uint32_t ulTaskNotifyTake(BaseType_t, TickType_t ticks)
{
    const unsigned result = notifications;
    notifications = 0;
    if (result == 0)
        vTaskDelay(ticks);
    return result;
}
TickType_t xTaskGetTickCount(void) { return 0; }

// --- External switch GPIO ---
int switch_level = 1;
esp_err_t switch_config_result = ESP_OK;
void (*switch_isr)(void *) = nullptr;
esp_err_t gpio_config(const gpio_config_t *config)
{
    assert(config->mode == GPIO_MODE_INPUT && config->pull_up_en == GPIO_PULLUP_ENABLE &&
           config->pull_down_en == GPIO_PULLDOWN_DISABLE && config->intr_type == GPIO_INTR_DISABLE);
    ++switch_configs;
    return switch_config_result;
}
esp_err_t gpio_install_isr_service(int) { return ESP_OK; }
esp_err_t gpio_set_intr_type(gpio_num_t, gpio_int_type_t type)
{
    assert(type == GPIO_INTR_ANYEDGE);
    return ESP_OK;
}
esp_err_t gpio_isr_handler_add(gpio_num_t, gpio_isr_t handler, void *)
{
    switch_isr = handler;
    return ESP_OK;
}
int gpio_get_level(gpio_num_t)
{
    ++switch_reads;
    return switch_level;
}

// --- HTTP server ---
esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *raw, const char *name, char *out, size_t capacity)
{
    auto &request = as_request(raw);
    const auto key = std::string_view{name};
    const char *value = key == "Cookie" ? request.cookie : key == "Host"       ? request.host
                                                       : key == "Origin"       ? request.origin
                                                       : key == "X-CSRF-Token" ? request.csrf
                                                       : key == "Content-Type" ? request.type
                                                                               : "";
    const size_t length = std::strlen(value);
    if (length == 0 || length >= capacity)
        return ESP_FAIL;
    std::memcpy(out, value, length + 1);
    return ESP_OK;
}

int httpd_req_recv(httpd_req_t *raw, char *out, size_t length)
{
    auto &request = as_request(raw);
    length = std::min(length, request.payload.size() - request.body_offset);
    std::memcpy(out, request.payload.data() + request.body_offset, length);
    request.body_offset += length;
    return static_cast<int>(length);
}

int httpd_req_to_sockfd(httpd_req_t *) { return 3; }
int getpeername(int, struct sockaddr *name, socklen_t *length)
{
    sockaddr_in peer{};
    peer.sin_family = AF_INET;
    std::memcpy(name, &peer, sizeof(peer));
    *length = sizeof(peer);
    return 0;
}

// The WebUI reports failures as {"error":"message"} or {"error":"message","gnssTime":true}.
std::string last_error;
bool last_gnss_time_error = false;
esp_err_t httpd_resp_send(httpd_req_t *raw, const char *body, ptrdiff_t length)
{
    auto &request = as_request(raw);
    const std::string text = body == nullptr ? std::string{} : length < 0 ? std::string{body} : std::string{body, static_cast<size_t>(length)};
    constexpr std::string_view prefix = "{\"error\":\"", plain = "\"}", gnss = "\",\"gnssTime\":true}";
    if (text.starts_with(prefix) && (text.ends_with(plain) || text.ends_with(gnss)))
    {
        last_gnss_time_error = text.ends_with(gnss);
        last_error = text.substr(prefix.size(), text.size() - prefix.size() - (last_gnss_time_error ? gnss.size() : plain.size()));
        return ESP_OK;
    }
    request.response = text;
    request.complete = true;
    return ESP_OK;
}

void (*mock_send_hook)() = nullptr;
esp_err_t httpd_resp_send_chunk(httpd_req_t *raw, const char *body, ptrdiff_t length)
{
    auto &request = as_request(raw);
    if (body == nullptr || length == 0)
    {
        request.complete = true;
        return ESP_OK;
    }
    request.response.append(body, length < 0 ? std::strlen(body) : static_cast<size_t>(length));
    if (mock_send_hook != nullptr)
        mock_send_hook();
    return ESP_OK;
}

esp_err_t httpd_resp_set_status(httpd_req_t *raw, const char *status)
{
    as_request(raw).status = status;
    return ESP_OK;
}

esp_err_t httpd_resp_set_type(httpd_req_t *raw, const char *type)
{
    as_request(raw).response_type = type;
    return ESP_OK;
}

esp_err_t httpd_resp_set_hdr(httpd_req_t *raw, const char *name, const char *value)
{
    auto &request = as_request(raw);
    if (std::strcmp(name, "Set-Cookie") == 0)
        request.set_cookie = value;
    else if (std::strcmp(name, "Retry-After") == 0)
        request.retry_after = value;
    else if (std::strcmp(name, "Cache-Control") == 0)
        request.secured = true;
    return ESP_OK;
}

unsigned stopped_listeners = 0;
esp_err_t httpd_ssl_stop(httpd_handle_t)
{
    ++stopped_listeners;
    return ESP_OK;
}

// --- Network interface ---
struct esp_netif_obj
{
    esp_netif_ip_info_t ipv4{};
    std::array<esp_ip6_addr_t, 8> ipv6{};
    int ipv6_count = 0;
};
esp_err_t esp_netif_get_ip_info(esp_netif_t *netif, esp_netif_ip_info_t *info)
{
    *info = netif->ipv4;
    return ESP_OK;
}
int esp_netif_get_all_ip6(esp_netif_t *netif, esp_ip6_addr_t *addresses)
{
    std::copy_n(netif->ipv6.begin(), netif->ipv6_count, addresses);
    return netif->ipv6_count;
}

// --- Password derivation: deterministic, with verify_password() comparisons counted ---
bool mock_password_ok = false;
bool mock_use_credential = false;
unsigned password_checks = 0;
static std::string derivation_input;
static const uint8_t *last_derivation_output = nullptr;
psa_status_t psa_key_derivation_setup(psa_key_derivation_operation_t *, psa_algorithm_t)
{
    derivation_input.clear();
    return PSA_SUCCESS;
}
psa_status_t psa_key_derivation_input_bytes(psa_key_derivation_operation_t *, psa_key_derivation_step_t step,
                                            const uint8_t *data, size_t length)
{
    derivation_input += std::to_string(step) + ':' + std::string(reinterpret_cast<const char *>(data), length) + ';';
    return PSA_SUCCESS;
}
psa_status_t psa_key_derivation_output_bytes(psa_key_derivation_operation_t *, uint8_t *output, size_t length)
{
    uint64_t state = std::hash<std::string>{}(derivation_input);
    for (size_t i = 0; i < length; ++i)
    {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        output[i] = static_cast<uint8_t>(state >> 56);
    }
    last_derivation_output = output;
    return PSA_SUCCESS;
}
extern "C" int mbedtls_ct_memcmp(const void *a, const void *b, size_t size)
{
    if (a == last_derivation_output)
    {
        ++password_checks;
        if (!mock_use_credential)
            return mock_password_ok ? 0 : 1;
    }
    return std::memcmp(a, b, size);
}
void mbedtls_platform_zeroize(void *data, size_t length) { std::memset(data, 0, length); }

// --- Certificates: PEM-shaped identities whose validity period the test selects ---
bool identity_valid = true;
bool save_identity_ok = true;
webui::CertificatePeriod identity_period = webui::CertificatePeriod::valid;
psa_status_t psa_crypto_init(void) { return PSA_SUCCESS; }
psa_status_t psa_generate_key(const psa_key_attributes_t *, psa_key_id_t *key)
{
    *key = 1;
    return save_identity_ok ? PSA_SUCCESS : PSA_ERROR_GENERIC_ERROR;
}
constexpr char fresh_certificate[] = "-----BEGIN CERTIFICATE-----\nfresh\n-----END CERTIFICATE-----\n";
constexpr char fresh_private_key[] = "-----BEGIN PRIVATE KEY-----\nfresh\n-----END PRIVATE KEY-----\n";
int mbedtls_x509write_crt_pem(mbedtls_x509write_cert *, unsigned char *buffer, size_t size)
{
    assert(size >= sizeof(fresh_certificate));
    std::memcpy(buffer, fresh_certificate, sizeof(fresh_certificate));
    return 0;
}
int mbedtls_pk_write_key_pem(const mbedtls_pk_context *, unsigned char *buffer, size_t size)
{
    assert(size >= sizeof(fresh_private_key));
    std::memcpy(buffer, fresh_private_key, sizeof(fresh_private_key));
    return 0;
}
int mbedtls_x509_crt_parse(mbedtls_x509_crt *certificate, const unsigned char *buffer, size_t length)
{
    if (!identity_valid)
        return -1;
    certificate->raw.p = const_cast<unsigned char *>(buffer);
    certificate->raw.len = length;
    certificate->ca_istrue = 0;
    certificate->next = nullptr;
    using webui::CertificatePeriod;
    const int from = identity_period == CertificatePeriod::not_yet_valid ? 2027 : identity_period == CertificatePeriod::expired ? 2026 : 2020;
    const int from_month = identity_period == CertificatePeriod::not_yet_valid ? 2 : 1;
    const int until = identity_period == CertificatePeriod::valid ? 2099 : from + 1;
    certificate->valid_from = {from, from_month, 1, 0, 0, 0};
    certificate->valid_to = {until, from_month, 1, 0, 0, 0};
    return 0;
}
int mbedtls_pk_parse_key(mbedtls_pk_context *, const unsigned char *, size_t, const unsigned char *, size_t) { return 0; }
mbedtls_pk_type_t mbedtls_pk_get_key_type(const mbedtls_pk_context *)
{
    return static_cast<mbedtls_pk_type_t>(PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
}
size_t mbedtls_pk_get_bitlen(const mbedtls_pk_context *) { return 256; }
psa_status_t psa_hash_compute(psa_algorithm_t, const uint8_t *, size_t, uint8_t *hash, size_t size, size_t *written)
{
    std::memset(hash, 0x5a, size);
    *written = size;
    return PSA_SUCCESS;
}
// Certificate checks accept every parsed identity; validity periods come from mbedtls_x509_crt_parse above.
int mbedtls_pk_check_pair(const mbedtls_pk_context *, const mbedtls_pk_context *) { return 0; }
int mbedtls_pk_wrap_psa(mbedtls_pk_context *, const mbedtls_svc_key_id_t) { return 0; }
void mbedtls_pk_init(mbedtls_pk_context *) {}
void mbedtls_pk_free(mbedtls_pk_context *) {}
int mbedtls_x509_crt_check_key_usage(const mbedtls_x509_crt *, unsigned int) { return 0; }
int mbedtls_x509_crt_check_extended_key_usage(const mbedtls_x509_crt *, const char *, size_t) { return 0; }
int mbedtls_x509_crt_verify(mbedtls_x509_crt *, mbedtls_x509_crt *, void *, const char *, uint32_t *,
                            int (*)(void *, mbedtls_x509_crt *, int, uint32_t *), void *)
{
    return 0;
}
int mbedtls_x509_dn_gets(char *buffer, size_t size, const mbedtls_x509_name *)
{
    return std::snprintf(buffer, size, "CN=TimeServer");
}
int mbedtls_x509_parse_subject_alt_name(const mbedtls_x509_buf *, mbedtls_x509_subject_alternative_name *) { return -1; }
void mbedtls_x509_crt_init(mbedtls_x509_crt *) {}
void mbedtls_x509_crt_free(mbedtls_x509_crt *) {}
void mbedtls_x509write_crt_init(mbedtls_x509write_cert *) {}
void mbedtls_x509write_crt_free(mbedtls_x509write_cert *) {}
void mbedtls_x509write_crt_set_version(mbedtls_x509write_cert *, int) {}
void mbedtls_x509write_crt_set_md_alg(mbedtls_x509write_cert *, mbedtls_md_type_t) {}
void mbedtls_x509write_crt_set_subject_key(mbedtls_x509write_cert *, mbedtls_pk_context *) {}
void mbedtls_x509write_crt_set_issuer_key(mbedtls_x509write_cert *, mbedtls_pk_context *) {}
int mbedtls_x509write_crt_set_basic_constraints(mbedtls_x509write_cert *, int, int) { return 0; }
int mbedtls_x509write_crt_set_ext_key_usage(mbedtls_x509write_cert *, const mbedtls_asn1_sequence *) { return 0; }
int mbedtls_x509write_crt_set_issuer_name(mbedtls_x509write_cert *, const char *) { return 0; }
int mbedtls_x509write_crt_set_key_usage(mbedtls_x509write_cert *, unsigned int) { return 0; }
int mbedtls_x509write_crt_set_serial_raw(mbedtls_x509write_cert *, unsigned char *, size_t) { return 0; }
int mbedtls_x509write_crt_set_subject_alternative_name(mbedtls_x509write_cert *, const mbedtls_x509_san_list *)
{
    return 0;
}
int mbedtls_x509write_crt_set_subject_name(mbedtls_x509write_cert *, const char *) { return 0; }
int mbedtls_x509write_crt_set_validity(mbedtls_x509write_cert *, const char *, const char *) { return 0; }

// --- Configuration storage (NVS) ---
using webui::Record;
unsigned commits = 0;
Record persisted_record;
bool commit_ok = true, stage_ok = true;
std::string staged_slot;
webui::UploadedIdentity staged_identity;
unsigned identity_saves = 0;
std::vector<uint8_t> slot_bytes[2];
uint8_t mock_active_slot = 0;
std::string stored_drafts[2];
unsigned draft_erasures = 0, secret_draft_erasures = 0;
esp_err_t draft_store_result = ESP_OK;

esp_err_t nvs_open_from_partition(const char *, const char *, nvs_open_mode_t, nvs_handle_t *handle)
{
    *handle = 1;
    return ESP_OK;
}
esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *handle)
{
    *handle = 1;
    return ESP_OK;
}
esp_err_t nvs_entry_find(const char *, const char *, nvs_type_t, nvs_iterator_t *) { return ESP_ERR_NVS_NOT_FOUND; }

static esp_err_t read_value(const std::string &value, void *out, size_t *size)
{
    if (out == nullptr)
    {
        *size = value.size();
        return ESP_OK;
    }
    if (value.size() > *size)
        return ESP_ERR_INVALID_SIZE;
    *size = value.size();
    std::memcpy(out, value.data(), value.size());
    return ESP_OK;
}

esp_err_t nvs_get_blob(nvs_handle_t, const char *key, void *out, size_t *size)
{
    using namespace webui::detail;
    const std::string_view name{key};
    if (name == settings_selector)
        return read_value(std::string(1, static_cast<char>(mock_active_slot)), out, size);
    if (name == settings_keys[0] || name == settings_keys[1])
    {
        const auto encoded = webui::encode(persisted_record);
        return read_value(std::string(reinterpret_cast<const char *>(encoded.data()), encoded.size()), out, size);
    }
    if (name == certificate_keys[0] || name == certificate_keys[1])
    {
        if (staged_slot != name)
            return ESP_ERR_NVS_NOT_FOUND;
        return read_value(std::string(reinterpret_cast<const char *>(&staged_identity), sizeof(staged_identity)), out, size);
    }
    for (size_t i = 0; i < std::size(draft_keys); ++i)
        if (name == draft_keys[i])
            return stored_drafts[i].empty() ? ESP_ERR_NVS_NOT_FOUND : read_value(stored_drafts[i], out, size);
    return ESP_ERR_NVS_NOT_FOUND;
}

esp_err_t nvs_set_blob(nvs_handle_t, const char *key, const void *value, size_t size)
{
    using namespace webui::detail;
    const std::string_view name{key};
    const auto *bytes = static_cast<const uint8_t *>(value);
    for (uint8_t slot = 0; slot < 2; ++slot)
        if (name == settings_keys[slot])
        {
            if (!commit_ok)
                return ESP_ERR_NVS_NOT_ENOUGH_SPACE;
            slot_bytes[slot].assign(bytes, bytes + size);
            return ESP_OK;
        }
    if (name == settings_selector)
    {
        assert(size == 1 && *bytes < 2);
        mock_active_slot = *bytes;
        const auto &record = slot_bytes[mock_active_slot];
        // Early fixtures commit records made from zeroed defaults, which decode rejects; keep the last valid record.
        webui::Record decoded{};
        if (webui::decode(record.data(), record.size(), s_state.defaults, decoded) == webui::DecodeResult::ok)
            persisted_record = decoded;
        ++commits;
        return ESP_OK;
    }
    if (name == certificate_keys[0] || name == certificate_keys[1])
    {
        assert(size == sizeof(staged_identity));
        if (!stage_ok)
            return ESP_ERR_INVALID_SIZE;
        staged_slot = key;
        std::memcpy(&staged_identity, value, size);
        return ESP_OK;
    }
    if (name == identity_key)
    {
        ++identity_saves;
        return ESP_OK;
    }
    for (size_t i = 0; i < std::size(draft_keys); ++i)
        if (name == draft_keys[i])
        {
            if (draft_store_result != ESP_OK)
                return draft_store_result;
            stored_drafts[i].assign(static_cast<const char *>(value), size);
            return ESP_OK;
        }
    assert(false);
    return ESP_FAIL;
}

esp_err_t nvs_erase_key(nvs_handle_t, const char *key)
{
    using namespace webui::detail;
    for (size_t i = 0; i < std::size(draft_keys); ++i)
        if (std::strcmp(key, draft_keys[i]) == 0)
        {
            ++(i == 0 ? draft_erasures : secret_draft_erasures);
            stored_drafts[i].clear();
            return ESP_OK;
        }
    assert(false);
    return ESP_FAIL;
}

// --- Time service, authentication and status providers ---
bool mock_ntp_auth_available = true;
bool ntp_auth_available() { return mock_ntp_auth_available; }
bool ntp_auth_ready() { return mock_ntp_auth_available; }
webui::KeyRing mock_running_ntp_keys;
void ntp_auth_set_keys(const symmetric_key_t *keys, size_t count)
{
    mock_running_ntp_keys = {};
    for (size_t i = 0; i < count; ++i)
        assert(mock_running_ntp_keys.add(keys[i].key_id, keys[i].key_value));
}
webui::KeyRing mock_running_ptp_keys;
bool mock_ptp_auth_available = true;
bool ptp_l2_auth_available() { return mock_ptp_auth_available; }
webui::KeyRing mock_staged_ptp_keys;
bool mock_ptp_stage_ok = true;
unsigned mock_ptp_stages = 0, mock_ptp_publishes = 0, mock_ptp_discards = 0;
bool ptp_l2_auth_stage_keys(const symmetric_key_t *keys, size_t count, uint32_t active_id)
{
    ++mock_ptp_stages;
    if (!mock_ptp_stage_ok)
        return false;
    mock_staged_ptp_keys = {};
    for (size_t i = 0; i < count; ++i)
        assert(mock_staged_ptp_keys.add(keys[i].key_id, keys[i].key_value));
    assert(count == 0 ? active_id == 0 : mock_staged_ptp_keys.find(active_id) != nullptr);
    return true;
}
void ptp_l2_auth_publish_keys(uint32_t active_id)
{
    ++mock_ptp_publishes;
    mock_running_ptp_keys = mock_staged_ptp_keys;
    mock_staged_ptp_keys = {};
    webui::publish_ptp_active_key(active_id);
}
void ptp_l2_auth_discard_staged_keys()
{
    ++mock_ptp_discards;
    mock_staged_ptp_keys = {};
}

std::time_t mock_utc = 1800000000;
std::time_t utc_now() { return mock_utc; }
ntp_reply_status_t mock_timing{};
ntp_reply_status_t get_timing_reference_status(int64_t, const char **, bool) { return mock_timing; }
ntp_reply_status_t get_ntp_reply_status() { return mock_timing; }
bool time_service_holdover_active() { return mock_timing.holdover; }
bool ptp_time_qualified(int64_t) { return mock_timing.stratum == 1 || mock_timing.holdover; }
void format_local_date_time(int64_t utc, char *date, size_t date_size, char *clock, size_t clock_size)
{
    std::snprintf(date, date_size, "%lld", static_cast<long long>(utc));
    std::snprintf(clock, clock_size, "12:34:56");
}
decltype(s_ptp_followers) s_ptp_followers(mock_second);

namespace webui_access_test
{
    using namespace webui;
    using namespace webui::detail;
    using httpd_req_t = Request;
    constexpr int64_t second = mock_second;
    Status current_status{};

    // Keeps the saved and running service selections consistent, as applying settings does.
    void set_services(uint8_t services)
    {
        s_state.boot_settings.services = services;
        apply_live_services(services);
    }

    void test_saved_time_zone_at_boot()
    {
        Settings defaults;
        assert(assign_network_value(defaults.network, static_cast<size_t>(NetworkField::host), "TimeServer", 10));
        assert(assign_device_text(defaults.device, lcd_title_field, "Clock Fixture"));
        defaults.ip_mode = PreferIPvX;
        s_state.defaults = defaults;
        s_state.boot_settings = defaults;
        assert(apply_live_display(defaults));
        persisted_record = {defaults, {}};
        persisted_record.credential.salt[0] = 1;
        persisted_record.credential.hash[0] = 2;
        persisted_record.settings.time_zone = {'E', 'S', 'T', '5'};
        assert(read_boot_settings(defaults));
        std::tm local{};
        char offset[6]{};
        assert(webui::local_time(1735689600, local, offset, sizeof(offset), true));
        assert(std::string_view(offset) == "-0500" && local.tm_hour == 19);
        std::puts("PASS: WebUI applies the persisted non-default time zone at boot");
    }

    void test_boot_load_shedding_thresholds()
    {
        Settings defaults;
        assert(assign_network_value(defaults.network, static_cast<size_t>(NetworkField::host), "TimeServer", 10));
        assert(assign_device_text(defaults.device, lcd_title_field, "Clock Fixture"));
        defaults.ip_mode = PreferIPvX;
        defaults.timing.ntp_load_p4_13 = 6440;
        defaults.timing.ntp_load_p4_above_13 = 9200;
        defaults.timing.ntp_load_s31 = 7800;
        s_state.defaults = defaults;
        for (const auto &field : timing_fields)
        {
            if (!load_shedding_field(field))
                continue;
            persisted_record = {};
            persisted_record.credential.salt[0] = 1;
            persisted_record.credential.hash[0] = 2;
            persisted_record.credential.bootstrap = 0;
            persisted_record.settings = defaults;
            persisted_record.settings.timing.ntp_load_p4_13 -= 1;
            auto expected = persisted_record.settings;
            expected.timing.*field.value = defaults.timing.*field.value;
            persisted_record.settings.timing.*field.value = defaults.timing.*field.value + 1;
            warnings.clear();
            const auto before = commits;
            assert(read_boot_settings(defaults) && s_state.boot_settings == expected && commits == before);
            assert(warnings.size() == 1 && warnings[0].find(field.id) != std::string::npos &&
                   warnings[0].find("will be lowered to " + std::to_string(expected.timing.*field.value)) != std::string::npos);
            assert(initialize() && commits == before + 1 && persisted_record.settings == expected);
            warnings.clear();
            assert(read_boot_settings(defaults) && initialize() && commits == before + 1 && warnings.empty());
        }
        ++persisted_record.settings.timing.mqtt_ntp_client_limit;
        const auto before = commits;
        assert(!read_boot_settings(defaults) && commits == before);
        std::puts("PASS: WebUI lowers and persists oversized saved NTP load shedding thresholds once at boot");
    }

    void test_external_switch()
    {
        // Earlier tests probe the switch; this one counts configuration, reads and stops from zero.
        switch_configs = switch_reads = notifications = stopped_listeners = 0;
        switch_level = 1;
        switch_config_result = ESP_OK;
        switch_isr = nullptr;
        Settings defaults;
        assert(assign_device_text(defaults.device, lcd_title_field, "Clock Fixture"));
        Record configured{defaults, {}};
        configured.credential.salt[0] = 1;
        configured.credential.hash[0] = 2;
        assert(set_field(configured.settings, Field::enabled, webui_external_switch));
        const auto encoded = encode(configured);
        Record loaded{};
        assert(decode(encoded.data(), encoded.size(), defaults, loaded) == DecodeResult::ok);
        assert(loaded.settings == configured.settings && loaded.settings.differs_at_restart(defaults));
        assert(validate_access(loaded.settings, false, false, false) == nullptr);
        loaded.settings.https_enabled = 0;
        assert(validate_access(loaded.settings, false, false, false) != nullptr);

        ExternalSwitch disabled(-1);
        disabled.wait();
        assert(!disabled.update(mock_now) && !disabled.closed() && switch_configs == 0 && switch_reads == 0);
        switch_config_result = ESP_FAIL;
        ExternalSwitch unavailable(26);
        assert(!unavailable.update(mock_now + second) && !unavailable.closed() && !switch_isr && switch_reads == 0);
        switch_config_result = ESP_OK;

        ExternalSwitch input(26);
        assert(switch_isr && !input.closed());
        const auto settle = [&input]
        {
            bool changed = false;
            for (int i = 0; i < 8; ++i)
            {
                input.wait();
                changed = input.update(mock_now) || changed;
            }
            return changed;
        };
        assert(!settle() && !input.closed() && switch_reads == 1);
        assert(!settle() && switch_reads == 1); // No level polling without an edge.

        // Closing (enabling access) needs one steady second; bounce restarts that window.
        switch_level = 0;
        switch_isr(nullptr);
        input.wait();
        assert(!input.update(mock_now) && !input.update(mock_now + 999000) && switch_reads == 1);
        switch_level = 1;
        switch_isr(nullptr);
        switch_level = 0;
        switch_isr(nullptr);
        input.wait();
        mock_now += 900000;
        assert(!input.update(mock_now) && !input.closed() && switch_reads == 1);
        assert(settle() && input.closed() && switch_reads == 2);

        switch_level = 1;
        switch_isr(nullptr);
        input.wait();
        mock_now += 10000;
        switch_level = 0;
        switch_isr(nullptr);
        input.wait();
        assert(!input.update(mock_now + 25000) && input.closed());
        input.wait();
        assert(!input.update(mock_now) && input.closed());

        // Opening (disabling access) is accepted after the short debounce.
        const int64_t opened = mock_now;
        switch_level = 1;
        switch_isr(nullptr);
        input.wait();
        input.wait();
        assert(input.update(mock_now) && !input.closed() && mock_now - opened < 50000);

        // A brief tap shorter than one second does not restart the listeners.
        switch_level = 0;
        switch_isr(nullptr);
        input.wait();
        mock_now += 500000;
        switch_level = 1;
        switch_isr(nullptr);
        assert(!settle() && !input.closed());

        // The one-shot probe needs a conflict-free pin and every sample closed; it configures the pin once.
        s_state.external_switch_gpio = -1;
        assert(!external_switch_on());
        s_state.external_switch_gpio = 26;
        s_switch_probe_ready = false;
        const unsigned configs = switch_configs;
        switch_level = 1;
        assert(!external_switch_on() && switch_configs == configs + 1);
        switch_level = 0;
        assert(external_switch_on() && switch_configs == configs + 1);
        s_state.external_switch_gpio = -1;
        switch_level = 1;
        Listeners listeners{&switch_configs, &switch_reads};
        new_session(Transport::https);
        assert(active_session());
        assert(stop(listeners) && !listeners.active() && stopped_listeners == 2);
        assert(!active_session());
        std::puts("PASS: External switch fails closed fast, needs one steady closed second, does not poll and uses session-invalidating shutdown");
    }

    void test_access()
    {
        auto &session = s_state.sessions[0];
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        std::fill_n(session.csrf, sizeof(session.csrf) - 1, 'b');
        session.used = session.issued = mock_now;

        httpd_req_t request;
        request.host = "clock.local";
        request.origin = "https://CLOCK.local";
        request.csrf = session.csrf;
        assert(same_origin(&request, Transport::https) && valid_csrf(&request, session));
        assert(!same_origin(&request, Transport::http));
        request.origin = "https://other.invalid";
        request.csrf = "wrong-token";
        assert(!same_origin(&request, Transport::https) && !valid_csrf(&request, session));
        request.origin = "";
        assert(!same_origin(&request, Transport::https));
        assert(login_challenge_response(&request, Transport::https) == ESP_OK);
        assert(request.set_cookie.starts_with("__Host-webui-login=") && request.set_cookie.ends_with("; Secure"));
        assert(request.set_cookie.find("HttpOnly; SameSite=Strict; Max-Age=120") != std::string::npos);
        assert(request.response == std::string{"{\"authenticated\":false,\"csrf\":\""} + session.csrf + "\"}");
        const auto login_cookie = request.set_cookie.substr(0, request.set_cookie.find(';'));
        request.cookie = login_cookie.c_str();
        assert(!valid_login_csrf(&request, Transport::https));
        request.csrf = session.csrf;
        assert(valid_login_csrf(&request, Transport::https));
        assert(!valid_login_csrf(&request, Transport::http));
        assert(get_session(&request, Transport::https) == nullptr);

        char cookie[128];
        set_session_cookie(&request, Transport::https, &session, cookie);
        assert(request.set_cookie.starts_with("__Host-webui=") && request.set_cookie.ends_with("; Secure"));
        assert(request.set_cookie.find("; HttpOnly; SameSite=Strict") != std::string::npos);
        const auto https_session_cookie = std::string{"other=x; __Host-webui="} + session.token;
        const auto http_session_cookie = std::string{"webui-http="} + session.token;
        request.cookie = https_session_cookie.c_str();
        assert(get_session(&request, Transport::https) == &session && get_session(&request, Transport::http) == nullptr);
        request.cookie = http_session_cookie.c_str();
        assert(get_session(&request, Transport::https) == nullptr && get_session(&request, Transport::http) == nullptr);
        request.cookie = https_session_cookie.c_str();
        mock_now += 15 * 60 * second + 1;
        assert(get_session(&request, Transport::https) == nullptr && session.token[0] == '\0');
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        session.used = session.issued = mock_now;
        s_state.record.settings.automatic_timeout_minutes = 0;
        mock_now += 8 * 60 * 60 * second + 1;
        assert(get_session(&request, Transport::https) == &session);
        s_state.record.settings.automatic_timeout_minutes = 60;
        assert(get_session(&request, Transport::https) == nullptr && session.token[0] == '\0');
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        session.used = session.issued = mock_now;
        s_state.record.settings.automatic_timeout_minutes = 5;
        mock_now += 5 * 60 * second - 1;
        assert(get_session(&request, Transport::https) == &session);
        ++mock_now;
        assert(get_session(&request, Transport::https) == nullptr);
        s_state.record.settings.automatic_timeout_minutes = 15;
        set_session_cookie(&request, Transport::http, nullptr, cookie);
        assert(request.set_cookie.starts_with("webui-http=; Max-Age=0") && !request.set_cookie.ends_with("; Secure"));

        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        session.used = session.issued = mock_now;
        assert(get_session(&request, Transport::https) == &session);
        mock_now += second;
        assert(session_response(&request, &session) == ESP_OK);
        assert(request.response.find("\"automaticTimeoutMinutes\":15,\"idleRemainingMs\":899000") != std::string::npos);
        assert(session.used == mock_now - second); // Reading a session must not prolong it.
        s_state.record.settings.automatic_timeout_minutes = 0;
        assert(session_response(&request, &session) == ESP_OK);
        assert(request.response.find("\"automaticTimeoutMinutes\":0,\"idleRemainingMs\":0") != std::string::npos);
        s_state.record.settings.automatic_timeout_minutes = 15;
        assert(logout(&request, Transport::https, session) == ESP_OK);
        assert(request.set_cookie.starts_with("__Host-webui=; Max-Age=0"));
        assert(request.response == "{\"authenticated\":false}");
        assert(get_session(&request, Transport::https) == nullptr);

        esp_err_t response = ESP_OK;
        for (unsigned attempt = 0; attempt < 5; ++attempt)
        {
            assert(!check_password_with_throttle(&request, "mock attempt", response));
            assert(request.status == "401 Unauthorized" && password_checks == attempt + 1);
            ++mock_now;
            assert(!check_password_with_throttle(&request, "mock attempt", response, true));
            assert(request.status == "429 Too Many Requests" && password_checks == attempt + 1);
            if (attempt < 4)
                mock_now += second;
        }
        mock_password_ok = true;
        mock_now += 29 * second;
        assert(!check_password_with_throttle(&request, "mock attempt", response));
        mock_now += second;
        assert(check_password_with_throttle(&request, "mock attempt", response, true));
        assert(s_state.failed_logins == 0 && password_checks == 6);
        std::puts("PASS: WebUI server Origin and CSRF checks, transport cookies, logout, session expiry, and password throttling");

        Form form;
        request.payload = "revision=example";
        for (unsigned field = 1; field < 65; ++field)
            request.payload += "&field" + std::to_string(field) + "=sample+value";
        request.payload.append(4301 - request.payload.size(), 'a');
        request.content_len = request.payload.size();
        assert(form.read(&request) && form.count == 65 && std::strcmp(form.find("field63"), "sample value") == 0);
        form.clear();
        request.body_offset = 0;
        request.payload += "&revision=duplicate";
        request.content_len = request.payload.size();
        assert(!form.read(&request));
        form.clear();
        request.body_offset = 0;
        request.payload = "field=" + std::string(max_form_body, 'x');
        request.content_len = request.payload.size();
        assert(!form.read(&request) && request.body_offset == 0);
        std::puts("PASS: WebUI accepts the full atomic form and rejects duplicate or oversized input");
    }

    void test_assigned_addresses()
    {
        httpd_req_t request;
        esp_netif_t netif;
        assert(assigned_addresses_response(&request, &netif) == ESP_OK);
        assert(request.response.find("\"addresses\":{\"ipv4\":\"unassigned\",\"lla\":\"unassigned\","
                                     "\"ula\":\"unassigned\",\"gua\":\"unassigned\"}") != std::string::npos);
        assert(inet_pton(AF_INET, "192.0.2.24", &netif.ipv4.ip.addr) == 1);
        for (const char *text : {"fe80::24", "fd00::24", "fc00::25", "2001:db8::24", "2001:db8::25", "::1", "ff02::1"})
        {
            assert(inet_pton(AF_INET6, text, netif.ipv6[netif.ipv6_count].addr) == 1);
            ++netif.ipv6_count;
        }
        request.response.clear();
        assert(assigned_addresses_response(&request, &netif) == ESP_OK);
        assert(request.response.find("\"addresses\":{\"ipv4\":\"192.0.2.24\",\"lla\":\"fe80::24\","
                                     "\"ula\":\"fd00::24, fc00::25\",\"gua\":\"2001:db8::24, 2001:db8::25\"}") != std::string::npos);
        request.response.clear();
        assert(assigned_addresses_response(&request, nullptr) == ESP_OK);
        assert(request.response.find("\"ipv4\":\"unassigned\"") != std::string::npos);
        std::puts("PASS: WebUI assigned addresses include every LLA/ULA/GUA, omit other scopes and show unassigned");
    }

    void test_draft_storage()
    {
        httpd_req_t request;
        Session session{};
        Form form;
        form.fields[0] = {"drafts", "{\"v\":1,\"d\":{\"HostName\":\"a\\\\b\"}}"};
        form.fields[1] = {"secretDrafts", "{\"v\":1,\"d\":{\"OTEPassword\":\"pw\"}}"};
        form.count = 2;
        assert(save_drafts(&request, Transport::http, form, session) == ESP_OK && request.status == "403 Forbidden");
        assert(stored_drafts[0].empty() && stored_drafts[1].empty());
        request = {};
        assert(save_drafts(&request, Transport::https, form, session) == ESP_OK && request.status.empty());
        assert(request.response == "{\"saved\":true}");
        assert(stored_drafts[0] == form.fields[0].value && stored_drafts[1] == form.fields[1].value);

        request = {};
        assert(drafts_response(&request, Transport::http) == ESP_OK && request.status.empty());
        assert(request.response == "{\"drafts\":\"{\\\"v\\\":1,\\\"d\\\":{\\\"HostName\\\":\\\"a\\\\\\\\b\\\"}}\"}");
        request = {};
        assert(drafts_response(&request, Transport::https) == ESP_OK && request.status.empty());
        assert(request.response.find("\"secretDrafts\":\"{\\\"v\\\":1,\\\"d\\\":{\\\"OTEPassword\\\":\\\"pw\\\"}}\"") != std::string::npos);
        std::puts("PASS: WebUI keeps proposals on the device and returns credential proposals only over HTTPS");

        form.count = 1;
        form.fields[0].value = "";
        request = {};
        assert(save_drafts(&request, Transport::http, form, session) == ESP_OK && request.status.empty());
        assert(stored_drafts[0].empty() && !stored_drafts[1].empty());
        const std::string control = "{\"v\":1,\"d\":{\"HostName\":\"a\nb\"}}";
        form.fields[0].value = control.c_str();
        request = {};
        assert(save_drafts(&request, Transport::https, form, session) == ESP_OK && request.status == "400 Bad Request");
        const std::string large(max_draft_sizes[0] + 1, 'x');
        form.fields[0].value = large.c_str();
        request = {};
        assert(save_drafts(&request, Transport::https, form, session) == ESP_OK && request.status == "400 Bad Request");
        form.fields[0].value = "x";
        form.fields[1] = {"revision", "r"};
        form.count = 2;
        request = {};
        assert(save_drafts(&request, Transport::https, form, session) == ESP_OK && request.status == "400 Bad Request");
        form.count = 1;
        draft_store_result = ESP_ERR_NVS_NOT_ENOUGH_SPACE;
        request = {};
        assert(save_drafts(&request, Transport::https, form, session) == ESP_OK && request.status == "507 Insufficient Storage");
        draft_store_result = ESP_OK;
        assert(stored_drafts[0].empty());
        std::puts("PASS: WebUI rejects malformed or oversized proposal storage without changing kept proposals");
        stored_drafts[0].clear();
        stored_drafts[1].clear();
    }

    void test_takeover()
    {
        s_state.record.settings.automatic_timeout_minutes = 15;
        invalidate_sessions();
        auto &slot = s_state.sessions[0];
        std::fill_n(slot.token, sizeof(slot.token) - 1, 'a');
        std::fill_n(slot.csrf, sizeof(slot.csrf) - 1, 'c');
        slot.used = slot.issued = mock_now;
        slot.transport = Transport::http;
        const std::string ticket(64, 'b');

        httpd_req_t request;
        assert(sign_in(&request, Transport::https, nullptr) == ESP_OK && request.status.empty());
        assert(request.response.find(",\"takeover\":\"" + ticket + "\"}") != std::string::npos);
        assert(request.set_cookie.starts_with("__Host-webui-login=") && slot.token[0] == 'a' && !handoff_target(slot));
        for (const auto transport : {Transport::https, Transport::http})
        {
            request = {};
            const std::string wrong = transport == Transport::https ? std::string(64, 'x') : ticket;
            assert(continue_takeover(&request, transport, wrong.c_str()) == ESP_OK && request.status == "409 Conflict");
        }

        // Confirming keeps the old session briefly and signals it to save its proposals.
        request = {};
        assert(continue_takeover(&request, Transport::https, ticket.c_str()) == ESP_OK);
        assert(request.response == "{\"authenticated\":false,\"takeoverPending\":true}" && handoff_target(slot));
        request = {};
        assert(sign_in(&request, Transport::https, nullptr) == ESP_OK && request.status == "503 Service Unavailable" &&
               request.retry_after == "1" && handoff_target(slot));

        Form form;
        form.fields[0] = {"drafts", "{\"v\":1}"};
        form.fields[1] = {"handoff", "1"};
        form.count = 2;
        request = {};
        assert(save_drafts(&request, Transport::http, form, slot) == ESP_OK);
        assert(request.response == "{\"saved\":true,\"signedOut\":true}" && slot.token[0] == '\0');
        assert(stored_drafts[0] == "{\"v\":1}" && request.set_cookie.starts_with("webui-http=; Max-Age=0"));
        const std::string old_cookie = "webui-http=" + std::string(64, 'a');
        request = {};
        request.cookie = old_cookie.c_str();
        assert(replaced_session(&request, Transport::http) && !replaced_session(&request, Transport::https));
        assert(login_challenge_response(&request, Transport::http, nullptr, true) == ESP_OK &&
               request.response.ends_with(",\"replaced\":true}"));

        request = {};
        assert(continue_takeover(&request, Transport::https, ticket.c_str()) == ESP_OK);
        assert(request.response.find("\"authenticated\":true") != std::string::npos &&
               request.set_cookie.starts_with("__Host-webui=" + ticket) && slot.transport == Transport::https);
        request = {};
        assert(continue_takeover(&request, Transport::https, ticket.c_str()) == ESP_OK && request.status == "409 Conflict");
        std::puts("PASS: WebUI takeover checks the ticket, waits for the old page to save its proposals, then replaces it");

        // An unreachable old page is signed out once the grace period ends.
        request = {};
        assert(sign_in(&request, Transport::http, nullptr) == ESP_OK && request.response.find("\"takeover\"") != std::string::npos);
        request = {};
        assert(continue_takeover(&request, Transport::http, ticket.c_str()) == ESP_OK);
        mock_now += handoff_grace - 1;
        request = {};
        assert(continue_takeover(&request, Transport::http, ticket.c_str()) == ESP_OK &&
               request.response == "{\"authenticated\":false,\"takeoverPending\":true}");
        ++mock_now;
        request = {};
        assert(continue_takeover(&request, Transport::http, ticket.c_str()) == ESP_OK);
        assert(request.response.find("\"authenticated\":true") != std::string::npos && slot.transport == Transport::http &&
               s_state.replaced_transport == Transport::https);

        // The requester's own session, or an expired one, needs no takeover.
        request = {};
        assert(sign_in(&request, Transport::http, &slot) == ESP_OK && request.response.find("\"authenticated\":true") != std::string::npos);
        mock_now += 15 * 60 * second;
        request = {};
        assert(sign_in(&request, Transport::https, nullptr) == ESP_OK && request.response.find("\"authenticated\":true") != std::string::npos);

        // A handoff field without a pending takeover only saves; other handoff forms are refused.
        form.fields[0] = {"handoff", "1"};
        form.count = 1;
        request = {};
        assert(save_drafts(&request, Transport::https, form, slot) == ESP_OK && request.response == "{\"saved\":true}" &&
               slot.token[0] != '\0' && stored_drafts[0] == "{\"v\":1}");
        form.fields[0] = {"handoff", "2"};
        request = {};
        assert(save_drafts(&request, Transport::https, form, slot) == ESP_OK && request.status == "400 Bad Request");
        form.fields[0] = {"secretDrafts", "x"};
        form.fields[1] = {"handoff", "1"};
        form.count = 2;
        request = {};
        assert(save_drafts(&request, Transport::https, form, slot) == ESP_OK && request.status == "400 Bad Request");
        std::puts("PASS: WebUI signs out an unreachable old session after the grace period and allows only one session");
        invalidate_sessions();
        stored_drafts[0].clear();
    }

    void test_key_responses()
    {
        constexpr char key[] = "abcdefghijklmnopqrstuvwxyz012345";
        constexpr char other_key[] = "23456789abcdefghijklmnopqrstuvwx";
        const symmetric_key_t compiled[] = {{1, "abcdefghijklmnopqrstuvwxyz012345"}, {2, ""}, {3, "23456789abcdefghijklmnopqrstuvwx"}, {}, {}, {}};
        KeyRing compiled_ring;
        assert(copy_keys(compiled_ring, compiled, UINT16_MAX, true) && compiled_ring.count == 2);
        compiled_ring = {};
        assert(copy_keys(compiled_ring, std::span<const symmetric_key_t>{}, UINT16_MAX, true) && compiled_ring.count == 0);
        const symmetric_key_t full[] = {{1, "abcdefghijklmnopqrstuvwxyz012345"}, {2, "abcdefghijklmnopqrstuvwxyz012345"}, {3, "abcdefghijklmnopqrstuvwxyz012345"}, {4, "abcdefghijklmnopqrstuvwxyz012345"}};
        assert(copy_keys(compiled_ring, full, UINT16_MAX, true) && compiled_ring.count == 4);
        std::puts("PASS: WebUI imports zero to four NTP keys independently of compiled empty slots");
        auto &ring = s_state.record.settings.keys.ntp;
        assert(ring.add(41719, key) && ring.add(52823, other_key));
        httpd_req_t request;
        for (const bool https : {false, true})
        {
            JsonBuffer row;
            request.response.clear();
            key_ring_fields(row, ring, ring, ring, https);
            assert(row.send(&request) == ESP_OK);
            assert(request.response.find("\"storedCount\":2") != std::string::npos);
            assert((request.response.find("\"storedIds\":[41719,52823]") != std::string::npos) == https);
            if (!https)
                assert(request.response.find("41719") == std::string::npos && request.response.find("52823") == std::string::npos);
            assert(request.response.find(key) == std::string::npos && request.response.find(other_key) == std::string::npos);
        }

        Form form;
        form.fields[0] = {"revision", "stale"};
        form.fields[1] = {"ring", ntp_key_field};
        form.fields[2] = {"id", "41719"};
        form.count = 3;
        request.response.clear();
        assert(reveal_key(&request, Transport::http, form) == ESP_OK);
        assert(request.status == "403 Forbidden" && request.response.empty());
        assert(reveal_key(&request, Transport::https, form) == ESP_OK);
        assert(request.status == "409 Conflict" && request.response.empty());
        form.fields[0].value = s_state.revision;
        mock_password_ok = false;
        form.count = 3;
        assert(reveal_key(&request, Transport::https, form) == ESP_OK);
        assert(request.response == std::string{"{\"value\":\""} + key + "\"}");
        request.response.clear();
        form.fields[1].value = ptp_key_field;
        assert(reveal_key(&request, Transport::https, form) == ESP_OK);
        assert(request.status == "404 Not Found" && request.response.empty());
        form.fields[1].value = ntp_key_field;
        form.fields[3] = {"source", "default"};
        form.count = 4;
        s_state.defaults.keys.ntp = {};
        s_state.boot_settings.keys.ntp = {};
        assert(s_state.defaults.keys.ntp.add(41719, std::string(32, 'D')));
        assert(s_state.boot_settings.keys.ntp.add(41719, std::string(32, 'E')));
        for (const auto &[source, value] : {std::pair{"default", std::string(32, 'D')},
                                            std::pair{"stored", std::string{key}}, std::pair{"effective", std::string(32, 'E')}})
        {
            form.fields[3].value = source;
            assert(reveal_key(&request, Transport::https, form) == ESP_OK);
            assert(request.response == std::string{"{\"value\":\""} + value + "\"}");
            request.response.clear();
            assert(reveal_key(&request, Transport::http, form) == ESP_OK && request.status == "403 Forbidden");
        }
        form.fields[3].value = "unknown";
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status == "400 Bad Request");
        request.status.clear();
        request.response.clear();
        form.fields[3].value = "all";
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status == "400 Bad Request");
        form.fields[2] = {"source", "all"};
        form.count = 3;
        request.status.clear();
        request.response.clear();
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status.empty());
        assert(request.response == "{\"default\":[\"" + std::string(32, 'D') + "\"],\"stored\":[\"" + key + "\",\"" +
                                       other_key + "\"],\"effective\":[\"" + std::string(32, 'E') + "\"]}");
        request.response.clear();
        assert(reveal_key(&request, Transport::http, form) == ESP_OK && request.status == "403 Forbidden");
        form.fields[1].value = ptp_key_field;
        request.status.clear();
        request.response.clear();
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status.empty());
        s_state.defaults.keys.ptp = {};
        s_state.record.settings.keys.ptp = {};
        s_state.boot_settings.keys.ptp = {};
        assert(s_state.defaults.keys.ptp.add(4, std::string(32, 'P')));
        assert(s_state.record.settings.keys.ptp.add(4294967295U, std::string(32, 'S')));
        assert(s_state.boot_settings.keys.ptp.add(8, std::string(32, 'B')));
        request.response.clear();
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status.empty());
        assert(request.response == "{\"default\":[\"" + std::string(32, 'P') + "\"],\"stored\":[\"" +
                                       std::string(32, 'S') + "\"],\"effective\":[\"" + std::string(32, 'B') + "\"]}");
        mock_password_ok = false;
        s_state.defaults.keys.ptp = {};
        s_state.record.settings.keys.ptp = {};
        s_state.boot_settings.keys.ptp = {};
        s_state.defaults.keys.ntp = {};
        s_state.boot_settings.keys.ntp = {};
        std::puts("PASS: WebUI NTP and PTP reveals return their own default, stored and effective keys without reauthentication");

        const auto saved_defaults = s_state.defaults.secrets;
        const auto saved_stored = s_state.record.settings.secrets;
        assert(assign_secret(s_state.defaults.secrets, SecretField::mqtt_password, "default\"password"));
        assert(assign_secret(s_state.record.settings.secrets, SecretField::mqtt_password, "stored\\password"));
        form.fields[1].value = "MQTTPassword";
        request.status.clear();
        request.response.clear();
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status.empty());
        assert(request.response == "{\"default\":\"default\\\"password\",\"stored\":\"stored\\\\password\"}");
        request.response.clear();
        assert(reveal_key(&request, Transport::http, form) == ESP_OK && request.status == "403 Forbidden");
        assert(request.response.empty());
        form.fields[0].value = "stale";
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status == "409 Conflict");
        form.fields[0].value = s_state.revision;
        form.fields[1].value = "OTEPassword";
        assert(assign_secret(s_state.defaults.secrets, SecretField::ote_password, "default-ote"));
        assert(assign_secret(s_state.record.settings.secrets, SecretField::ote_password, "stored-ote"));
        request.status.clear();
        assert(reveal_key(&request, Transport::https, form) == ESP_OK && request.status.empty());
        assert(request.response == "{\"default\":\"default-ote\",\"stored\":\"stored-ote\"}");
        s_state.defaults.secrets = saved_defaults;
        s_state.record.settings.secrets = saved_stored;
    }

    void test_password_authorization()
    {
        const Record saved_record = s_state.record;
        const Settings saved_boot = s_state.boot_settings;
        const unsigned saved_commits = commits, saved_checks = password_checks;
        const std::string saved_revision = s_state.revision;
        mock_use_credential = true;
        assert(make_credential("admin-secret", false, s_state.record.credential));
        s_state.record.settings.login_required = s_state.boot_settings.login_required = 0;
        httpd_req_t request;
        const auto authorize = [&](Transport transport, const char *proof)
        {
            mock_now = std::max(mock_now, s_state.next_login);
            request = {};
            esp_err_t response = ESP_OK;
            return authorize_sensitive(&request, transport, proof, response);
        };
        const auto change = [&](const char *old_password, const char *new_password)
        {
            mock_now = std::max(mock_now, s_state.next_login);
            request = {};
            request.payload = std::string{"oldPassword="} + old_password + "&password=" + new_password;
            request.content_len = request.payload.size();
            Form form;
            assert(form.read(&request));
            assert(change_password(&request, Transport::https, form) == ESP_OK);
        };

        change("admin-secret", default_password);
        assert(request.status == "400 Bad Request" && last_error.find("reserved") != std::string::npos &&
               commits == saved_commits && verify_password("admin-secret"));

        // With login off, the remembered password and a fresh HTTPS serial code both authorize.
        assert(authorize(Transport::https, "admin-secret") && authorize(Transport::http, "admin-secret"));
        assert(!authorize(Transport::https, "wrong-secret") && request.status == "403 Forbidden" &&
               last_error.find("webui authorize") != std::string::npos);
        std::memcpy(s_state.authorize_code, "0123456789abcdef01234567", sizeof(s_state.authorize_code));
        s_state.authorize_until = mock_now + 60 * second;
        assert(!authorize(Transport::http, s_state.authorize_code));
        const std::string code = s_state.authorize_code;
        assert(authorize(Transport::https, code.c_str()) && s_state.authorize_until == 0);
        assert(!authorize(Transport::https, code.c_str()));

        change("admin-secret", "new-secret");
        assert(request.status.empty() && commits == saved_commits + 1);
        assert(verify_password("new-secret") && !verify_password("admin-secret"));

        // The password survives a restart with login off and is still required once login is enabled again.
        Record stored{Settings{}, s_state.record.credential};
        assert(assign_device_text(stored.settings.device, lcd_title_field, "Clock Fixture"));
        stored.settings.login_required = 0;
        const auto encoded = encode(stored);
        Record reloaded{};
        assert(decode(encoded.data(), encoded.size(), stored.settings, reloaded) == DecodeResult::ok);
        assert(reloaded.settings.login_required == 0 && reloaded.credential.hash == s_state.record.credential.hash &&
               reloaded.credential.salt == s_state.record.credential.salt && reloaded.credential.bootstrap == 0);
        s_state.record.settings.login_required = s_state.boot_settings.login_required = 1;
        std::memcpy(s_state.authorize_code, "0123456789abcdef01234567", sizeof(s_state.authorize_code));
        s_state.authorize_until = mock_now + 60 * second;
        assert(!authorize(Transport::https, s_state.authorize_code));
        assert(authorize(Transport::https, "new-secret"));

        s_state.authorize_until = 0;
        s_state.record = saved_record;
        s_state.boot_settings = saved_boot;
        std::strcpy(s_state.revision, saved_revision.c_str());
        s_state.failed_logins = 0;
        s_state.next_login = 0;
        for (auto &active : s_state.sessions)
            active = {};
        commits = saved_commits;
        password_checks = saved_checks;
        mock_use_credential = false;
        std::puts("PASS: WebUI password is remembered across login bypass, authorizes bypass changes and cannot be the default");
    }

    void test_settings_updates()
    {
        assert(assign_network_value(s_state.defaults.network, 0, "test-clock", sizeof("test-clock") - 1));
        s_state.defaults.services = ntp_service;
        s_state.boot_settings = s_state.defaults;
        s_state.record.settings = s_state.defaults;
        apply_live_services(ntp_service);
        ntpAuthenticationEnabled = false;
        ntpAuthenticationRequired = false;
        httpd_req_t request;
        const auto apply = [&](Transport transport, std::string payload)
        {
            mock_now = std::max(mock_now, s_state.next_login);
            request = {};
            request.payload = std::move(payload);
            request.content_len = request.payload.size();
            Form form;
            assert(form.read(&request));
            assert(update_settings(&request, transport, form) == ESP_OK);
        };
        const std::string revision = s_state.revision;
        const std::string apply_form = "revision=" + revision + "&action=apply";
        apply(Transport::https, "revision=stale&action=apply&webuiDarkMode=1");
        assert(request.status == "409 Conflict" && commits == 0 && !s_state.record.settings.dark);
        // Switch mode cannot be saved while the switch is off or its pin is unavailable.
        s_state.external_switch_gpio = -1;
        apply(Transport::https, "revision=" + revision + "&action=apply&webuiMode=2");
        assert(request.status == "400 Bad Request" && last_error.find("must be on") != std::string::npos && commits == 0);
        s_state.external_switch_gpio = 26;
        switch_level = 1;
        last_error.clear();
        apply(Transport::https, "revision=" + revision + "&action=apply&webuiMode=2");
        assert(request.status == "400 Bad Request" && last_error.find("must be on") != std::string::npos && commits == 0 &&
               s_state.record.settings.enabled == webui_enabled);
        s_state.external_switch_gpio = -1;
        for (const char *field : {ntp_key_field, ptp_key_field, ptp_active_field})
        {
            apply(Transport::http, apply_form + "&webuiDarkMode=1&" + field + "=1");
            assert(request.status == "403 Forbidden" && commits == 0 && !s_state.record.settings.dark);
        }
        const std::string reset_form = "&action=defaults&confirm=yes&password=mock-password";
        apply(Transport::http, "revision=" + revision + reset_form);
        assert(request.status == "403 Forbidden" && commits == 0);

        apply(Transport::https, apply_form + "&webuiDarkMode=1");
        assert(request.response == "{\"saved\":true}" && commits == 1 && s_state.record.settings.dark);
        apply(Transport::https, apply_form + "&webuiDarkMode=0");
        assert(request.status == "409 Conflict" && commits == 1 && s_state.record.settings.dark);
        auto &session = s_state.sessions[0];
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        s_state.record.settings.certificate_slot = 1;
        const std::string reset = std::string{"revision="} + s_state.revision + reset_form;
        // Earlier proposal-storage tests erase drafts through the real storage code; count only this reset.
        draft_erasures = secret_draft_erasures = 0;
        mock_password_ok = false;
        apply(Transport::https, reset);
        assert(request.status == "403 Forbidden" && commits == 1 && session.token[0] != '\0');
        assert(draft_erasures == 0);
        mock_password_ok = true;
        apply(Transport::https, reset);
        assert(request.response == "{\"reconnect\":true}" && commits == 2);
        assert(draft_erasures == 1 && secret_draft_erasures == 1);
        assert(s_state.record.settings == s_state.defaults && s_state.record.credential.bootstrap);
        assert(session.token[0] == '\0' && s_state.reload_certificate.load() && s_state.reboot_at.load() == 0);
        assert(request.set_cookie.starts_with("__Host-webui=; Max-Age=0"));
        s_state.reload_certificate.store(false);
        const unsigned baseline = commits;
        for (const char *invalid : {"1", "2", "3", "4", "61", "-1", "2.5"})
        {
            apply(Transport::https, std::string{"revision="} + s_state.revision +
                                        "&action=apply&webUIAutomaticTimeoutMinutes=" + invalid);
            assert(request.status == "400 Bad Request" && commits == baseline);
        }
        for (const unsigned timeout : {0u, 5u, 59u, 60u})
        {
            apply(Transport::https, std::string{"revision="} + s_state.revision +
                                        "&action=apply&webUIAutomaticTimeoutMinutes=" + std::to_string(timeout));
            assert(request.response == "{\"saved\":true}" && s_state.record.settings.automatic_timeout_minutes == timeout);
            assert(!s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at.load() == 0);
        }
        assert(s_state.defaults.keys.ntp.add(1, std::string(32, 'A')));
        s_state.boot_settings.keys = s_state.defaults.keys;
        s_state.record.settings.keys = s_state.defaults.keys;
        mock_ntp_auth_available = false;
        const unsigned before_auth = commits;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_ENABLED=1");
        assert(request.status == "400 Bad Request" && commits == before_auth && !ntpAuthenticationEnabled);
        mock_ntp_auth_available = true;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_ENABLED=1");
        assert(request.response == "{\"saved\":true}" && ntpAuthenticationEnabled && !ntpAuthenticationRequired);
        mock_ntp_auth_available = false;
        const unsigned auth_baseline = commits;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_REQUIRED=1");
        assert(request.status == "400 Bad Request" && commits == auth_baseline && !ntpAuthenticationRequired);
        mock_ntp_auth_available = true;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_REQUIRED=1");
        assert(request.response == "{\"saved\":true}" && ntpAuthenticationRequired &&
               s_state.boot_settings.ntp_authentication_required == 1 && !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_ENABLED=0");
        assert(request.status == "400 Bad Request" && ntpAuthenticationEnabled && ntpAuthenticationRequired);
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_REQUIRED=0");
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_ENABLED=0");
        assert(request.response == "{\"saved\":true}" && !ntpAuthenticationEnabled && !ntpAuthenticationRequired);
        s_ready_services = 0;
        const unsigned before_services = commits;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&PTP_L2_SERVER_ENABLED=1");
        assert(request.status == "400 Bad Request" && commits == before_services && !ptpL2ServerEnabled);
        s_ready_services = ntp_service | ptp_l2_service | ptp_l3_service;
        for (const uint8_t services : {uint8_t{7}, uint8_t{0}, uint8_t{2}, uint8_t{4}, uint8_t{1}})
        {
            const auto old_l2_generation = s_service_generations[1].load();
            const bool old_l2 = ptpL2ServerEnabled;
            const std::string proposal = "&NTP_SERVER_ENABLED=" + std::to_string((services & ntp_service) != 0) +
                                         "&PTP_L2_SERVER_ENABLED=" + std::to_string((services & ptp_l2_service) != 0) +
                                         "&PTP_L3_SERVER_ENABLED=" + std::to_string((services & ptp_l3_service) != 0);
            commit_ok = false;
            apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply" + proposal);
            assert(request.status == "500 Internal Server Error" && ptpL2ServerEnabled == old_l2 &&
                   s_service_generations[1] == old_l2_generation);
            commit_ok = true;
            apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply" + proposal);
            assert(request.response == "{\"saved\":true}" && s_state.boot_settings.services == services);
            assert(bool(ntpServerEnabled) == ((services & ntp_service) != 0));
            assert(bool(ptpL2ServerEnabled) == ((services & ptp_l2_service) != 0));
            assert(bool(ptpL3ServerEnabled) == ((services & ptp_l3_service) != 0));
            assert(s_service_generations[1] == old_l2_generation + (old_l2 != bool(ptpL2ServerEnabled)));
            assert(!s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        }
        std::puts("PASS: WebUI applies independent live service switches only after durable commit, without reboot");
        apply(Transport::https, std::string{"revision="} + s_state.revision +
                                    "&action=apply&NTP_SERVER_ENABLED=0&NTP_AUTHENTICATION_ENABLED=1");
        assert(request.response == "{\"saved\":true}" && !ntpServerEnabled && ntpAuthenticationEnabled);
        mock_ntp_auth_available = false;
        const unsigned before_ntp_enable = commits;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_SERVER_ENABLED=1");
        assert(request.status == "400 Bad Request" && commits == before_ntp_enable && !ntpServerEnabled);
        mock_ntp_auth_available = true;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&NTP_AUTHENTICATION_ENABLED=0");
        assert(request.response == "{\"saved\":true}");
        apply(Transport::https, std::string{"revision="} + s_state.revision + reset_form);
        assert(request.response == "{\"saved\":true}" && ntpServerEnabled && !ptpL2ServerEnabled && !ptpL3ServerEnabled);
        assert(s_state.reboot_at == 0 && !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, std::string{"revision="} + s_state.revision +
                                    "&action=apply&NTP_AUTHENTICATION_ENABLED=1&NTP_AUTHENTICATION_REQUIRED=1");
        assert(request.response == "{\"saved\":true}" && ntpAuthenticationEnabled && ntpAuthenticationRequired &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, std::string{"revision="} + s_state.revision +
                                    "&action=apply&NTP_AUTHENTICATION_ENABLED=0&NTP_AUTHENTICATION_REQUIRED=0");
        assert(request.response == "{\"saved\":true}" && !ntpAuthenticationEnabled && !ntpAuthenticationRequired);

        const auto live_form = [&](const std::string &fields)
        {
            return std::string{"revision="} + s_state.revision + "&action=apply" + fields;
        };
        ntpHoldoverDurationUs = 180000000;
        ptpL2HoldoverDurationUs = 180000000;
        ptpL3UdpHoldoverDurationUs = 180000000;
        ntpHoldoverDispersionPpm = 200;
        const unsigned before_dispersion = commits;
        apply(Transport::https, live_form("&ntpHoldoverDispersionPpm=350"));
        assert(request.status == "400 Bad Request" && commits == before_dispersion && ntpHoldoverDispersionPpm == 200);
        apply(Transport::https, live_form("&ntpHoldoverDurationUs=60000000&ntpHoldoverDispersionPpm=350"));
        assert(request.status == "400 Bad Request" && commits == before_dispersion && ntpHoldoverDurationUs == 180000000);
        assert(!timing_availability(timing_fields[1]).editable && !live_timing_field(timing_fields[1]));
        apply(Transport::https, live_form("&safeguardThresholdInSeconds=5"));
        assert(request.status == "400 Bad Request" && commits == before_dispersion);
        apply(Transport::https, live_form("&ntpHoldoverDurationUs=3596500001&ptpL2HoldoverDurationUs=3596500001"));
        assert(request.status == "400 Bad Request" && commits == before_dispersion);
        const std::string holdovers = "&ntpHoldoverDurationUs=3596500000&ptpL2HoldoverDurationUs=0&ptpL3UdpHoldoverDurationUs=3596500000";
        commit_ok = false;
        apply(Transport::https, live_form(holdovers));
        assert(request.status == "500 Internal Server Error" && ntpHoldoverDurationUs == 180000000 &&
               ptpL2HoldoverDurationUs == 180000000 && ptpL3UdpHoldoverDurationUs == 180000000 && ntpHoldoverDispersionPpm == 200);
        commit_ok = true;
        apply(Transport::https, live_form(holdovers));
        assert(request.response == "{\"saved\":true}" && ntpHoldoverDurationUs == 3596500000LL && ptpL2HoldoverDurationUs == 0 &&
               ptpL3UdpHoldoverDurationUs == 3596500000LL && ntpHoldoverDispersionPpm == 200 &&
               s_state.boot_settings.timing == s_state.record.settings.timing);
        assert(!s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        s_ptp_holdover_supported = false;
        apply(Transport::https, live_form("&ptpL2HoldoverDurationUs=5000000&ptpL3UdpHoldoverDurationUs=5000000"));
        assert(request.response == "{\"saved\":true}" && ptpL2HoldoverDurationUs == 0 && ptpL3UdpHoldoverDurationUs == 0 &&
               s_state.boot_settings.timing.ptp_l2_holdover_us == 5000000);
        s_ptp_holdover_supported = true;
        const uint32_t refresh_before = periodicGNSSRefreshEveryThisNumberOfMinutes;
        commit_ok = false;
        apply(Transport::https, live_form("&periodicGNSSRefreshEveryThisNumberOfMinutes=7"));
        assert(request.status == "500 Internal Server Error" && periodicGNSSRefreshEveryThisNumberOfMinutes == refresh_before);
        commit_ok = true;
        apply(Transport::https, live_form("&ntpHoldoverDurationUs=60000000&periodicGNSSRefreshEveryThisNumberOfMinutes=7"));
        assert(request.response == "{\"saved\":true}" && s_state.boot_settings.timing.gnss_refresh_minutes == 7 &&
               periodicGNSSRefreshEveryThisNumberOfMinutes == 7 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form("&periodicGNSSRefreshEveryThisNumberOfMinutes=" + std::to_string(refresh_before)));
        assert(periodicGNSSRefreshEveryThisNumberOfMinutes == refresh_before &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        for (const uint32_t minutes : {1U, 60U})
        {
            apply(Transport::https, live_form("&periodicGNSSRefreshEveryThisNumberOfMinutes=" + std::to_string(minutes)));
            assert(request.response == "{\"saved\":true}" && periodicGNSSRefreshEveryThisNumberOfMinutes == minutes);
        }
        for (const uint32_t minutes : {0U, 61U})
        {
            const unsigned before = commits;
            apply(Transport::https, live_form("&periodicGNSSRefreshEveryThisNumberOfMinutes=" + std::to_string(minutes)));
            assert(request.status == "400 Bad Request" && commits == before && periodicGNSSRefreshEveryThisNumberOfMinutes == 60);
        }
        apply(Transport::https, live_form("&periodicGNSSRefreshEveryThisNumberOfMinutes=" + std::to_string(refresh_before)));

        const auto peripheral_timing_before = s_state.boot_settings.timing;
        const uint32_t brightness_before = webuiRgbLedBrightnessPercent.load();
        const uint32_t restart_hold_before = webuiButtonRestartHoldSeconds.load();
        const uint32_t uptime_display_before = webuiButtonUptimeDisplaySeconds.load();
        const unsigned peripheral_commit_count = commits;
        for (const auto &[id, value] : {std::pair{"RGB_LED_Brightness_Percent", 101U},
                                        std::pair{"holdUpTimeRestartButtonForThisManySecondsToTriggerAReset", 0U},
                                        std::pair{"upTimeDisplayWillStayActiveForThisManySeconds", 86401U}})
        {
            apply(Transport::https, live_form("&" + std::string{id} + "=" + std::to_string(value)));
            assert(request.status == "400 Bad Request" && commits == peripheral_commit_count);
        }
        commit_ok = false;
        apply(Transport::https, live_form("&RGB_LED_Brightness_Percent=75&holdUpTimeRestartButtonForThisManySecondsToTriggerAReset=20&"
                                          "upTimeDisplayWillStayActiveForThisManySeconds=0"));
        assert(request.status == "500 Internal Server Error" && webuiRgbLedBrightnessPercent == brightness_before &&
               webuiButtonRestartHoldSeconds == restart_hold_before && webuiButtonUptimeDisplaySeconds == uptime_display_before &&
               s_state.boot_settings.timing == peripheral_timing_before);
        commit_ok = true;
        apply(Transport::https, live_form("&RGB_LED_Brightness_Percent=75&holdUpTimeRestartButtonForThisManySecondsToTriggerAReset=20&"
                                          "upTimeDisplayWillStayActiveForThisManySeconds=0"));
        assert(request.response == "{\"saved\":true}" && webuiRgbLedBrightnessPercent == 75 &&
               webuiButtonRestartHoldSeconds == 20 && webuiButtonUptimeDisplaySeconds == 0 &&
               s_state.boot_settings.timing.rgb_led_brightness_percent == 75 &&
               s_state.boot_settings.timing.button_restart_hold_seconds == 20 &&
               s_state.boot_settings.timing.button_uptime_display_seconds == 0 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form("&RGB_LED_Brightness_Percent=" + std::to_string(brightness_before) +
                                         "&holdUpTimeRestartButtonForThisManySecondsToTriggerAReset=" +
                                         std::to_string(restart_hold_before) + "&upTimeDisplayWillStayActiveForThisManySeconds=" +
                                         std::to_string(uptime_display_before)));
        assert(request.response == "{\"saved\":true}" && s_state.boot_settings.timing == peripheral_timing_before &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings));

        const auto ote_before = s_state.boot_settings;
        s_ote_ready = false;
        apply(Transport::https, live_form("&OTE_UPDATES_ENABLED=1&OTEPassword=live-ote&password=mock-password"));
        assert(request.status == "400 Bad Request" && s_state.boot_settings == ote_before);
        s_ote_ready = true;
        commit_ok = false;
        apply(Transport::https, live_form("&OTE_UPDATES_ENABLED=1&OTEPassword=live-ote&password=mock-password"));
        assert(request.status == "500 Internal Server Error" && s_state.boot_settings == ote_before);
        commit_ok = true;
        mock_password_ok = false;
        apply(Transport::https, live_form("&OTE_UPDATES_ENABLED=1&OTEPassword=live-ote"));
        OteSettings ote;
        apply_live_mqtt(s_state.boot_settings);
        apply_live_ote(s_state.boot_settings);
        webui_access_test::ote_settings_snapshot(ote);
        assert(request.response == "{\"saved\":true}" && ote.enabled && std::string_view(ote.password.data()) == "live-ote" &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        s_ote_ready = false;
        apply(Transport::https, live_form(""));
        assert(request.response == "{\"saved\":true}");
        s_ote_ready = true;
        apply(Transport::https, live_form("&OTE_UPDATES_ENABLED=0"));
        const uint32_t generation_before_ote = webui::detail::s_mqtt_settings.generation;
        webui_access_test::ote_settings_snapshot(ote);
        assert(request.response == "{\"saved\":true}" && !ote.enabled && (s_live_features & feature_ote) == 0);
        apply(Transport::https, live_form("&OTE_UPDATES_ENABLED=1&OTEPassword="));
        webui_access_test::ote_settings_snapshot(ote);
        assert(request.response == "{\"saved\":true}" && ote.enabled && ote.password[0] == '\0');
        assert(webui::detail::s_mqtt_settings.generation == generation_before_ote);
        assert(!s_state.record.settings.differs_at_restart(s_state.boot_settings));
        std::puts("PASS: Live OTE enable, disable, replacement and removal respect readiness and durable commit");

        const auto saved_boot_keys = s_state.boot_settings.keys;
        const auto saved_record_keys = s_state.record.settings.keys;
        mock_password_ok = true;
        commit_ok = false;
        apply(Transport::https, live_form("&ntp_symmetric_keys=7@1:&password=mock-password"));
        assert(request.status == "500 Internal Server Error" && s_state.boot_settings.keys.ntp == saved_boot_keys.ntp);
        commit_ok = true;
        apply(Transport::https, live_form("&ntp_symmetric_keys=7@1:&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && mock_running_ntp_keys.find(7) != nullptr &&
               mock_running_ntp_keys.find(1) == nullptr && !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, live_form("&ntp_symmetric_keys=&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && mock_running_ntp_keys.count == 0 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, live_form("&ntp_symmetric_keys=1:" + std::string(32, 'A') + "&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && mock_running_ntp_keys == saved_boot_keys.ntp);
        KeyRing running_ring;
        assert(running_ring.add(1, std::string(32, 'B')) && running_ring.add(2, std::string(32, 'C')));
        s_state.boot_settings.keys.ptp = running_ring;
        s_state.boot_settings.keys.ptp_active = 1;
        s_state.record.settings.keys = s_state.boot_settings.keys;
        s_ptp_active_key = 1;
        mock_running_ptp_keys = running_ring;
        apply(Transport::https, live_form(std::string{"&"} + ptp_active_field + "=2" + "&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && s_ptp_active_key == 2 && s_state.boot_settings.keys.ptp_active == 2);
        assert(!s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        const auto add_third = std::string{"&"} + ptp_key_field + "=1:,2:,3:" + std::string(32, 'D') + "&" + ptp_active_field + "=3&password=mock-password";
        const unsigned stages_before = mock_ptp_stages;
        const unsigned publishes_before = mock_ptp_publishes;
        const unsigned discards_before = mock_ptp_discards;
        mock_ptp_stage_ok = false;
        const unsigned commits_before = commits;
        apply(Transport::https, live_form(add_third));
        assert(request.status == "503 Service Unavailable" && commits == commits_before && mock_ptp_stages == stages_before + 1 &&
               mock_ptp_publishes == publishes_before && mock_running_ptp_keys == running_ring && s_ptp_active_key == 2);
        mock_ptp_stage_ok = true;
        commit_ok = false;
        apply(Transport::https, live_form(add_third));
        assert(request.status == "500 Internal Server Error" && mock_ptp_discards == discards_before + 1 && mock_staged_ptp_keys.count == 0 &&
               mock_ptp_publishes == publishes_before && mock_running_ptp_keys == running_ring && s_ptp_active_key == 2);
        commit_ok = true;
        apply(Transport::https, live_form(add_third));
        assert(request.response == "{\"saved\":true}" && mock_ptp_publishes == publishes_before + 1 && mock_running_ptp_keys.find(3) != nullptr &&
               s_ptp_active_key == 3 && s_state.boot_settings.keys.ptp_active == 3 &&
               s_state.boot_settings.keys.ptp == s_state.record.settings.keys.ptp &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form(std::string{"&"} + ptp_active_field + "=1" + "&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && s_ptp_active_key == 1 && mock_ptp_publishes == publishes_before + 1);
        apply(Transport::https, live_form(std::string{"&"} + ptp_key_field + "=1:,2:" + "&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && mock_ptp_publishes == publishes_before + 2 && s_ptp_active_key == 1 &&
               mock_running_ptp_keys.find(3) == nullptr && !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, live_form(std::string{"&"} + ptp_key_field + "=4@1:,2:&" + ptp_active_field + "=4" + "&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && mock_ptp_publishes == publishes_before + 3 && mock_running_ptp_keys.find(4) != nullptr &&
               std::strcmp(mock_running_ptp_keys.find(4)->key_value, std::string(32, 'B').c_str()) == 0 &&
               mock_running_ptp_keys.find(1) == nullptr && s_ptp_active_key == 4 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        apply(Transport::https, live_form(std::string{"&"} + ptp_key_field + "=&" + ptp_active_field + "=0" + "&password=mock-password"));
        assert(request.response == "{\"saved\":true}" && mock_ptp_publishes == publishes_before + 4 &&
               mock_running_ptp_keys.count == 0 && s_ptp_active_key == 0 && s_state.boot_settings.keys.ptp.count == 0 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings));
        s_state.boot_settings.keys = saved_boot_keys;
        s_state.record.settings.keys = saved_record_keys;
        s_ptp_active_key = saved_boot_keys.ptp_active;
        mock_running_ptp_keys = saved_boot_keys.ptp;
        std::puts("PASS: WebUI publishes PTP ring and active key live after commit, with failed-stage and failed-save isolation");
        s_state.boot_settings.keys.ptp = running_ring;
        s_state.record.settings.keys.ptp = running_ring;
        s_state.boot_settings.keys.ptp_active = s_state.record.settings.keys.ptp_active = 1;
        s_ptp_active_key = 1;
        mock_running_ptp_keys = running_ring;
        const std::string live_ptp =
            "&PTP_L2_DOMAIN=7&PTP_L2_LOG_SYNC_INTERVAL=2&PTP_L2_LOG_ANNOUNCE_INTERVAL=3"
            "&PTP_L2_PRIORITY1=17&PTP_L2_PRIORITY2=19&PTP_L2_FOLLOWER_TIMEOUT_SECONDS=23"
            "&PTP_L2_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS=29&PTP_L2_MASTER_SELECTION_ENABLED=0"
            "&PTP_L2_AUTHENTICATION_ENABLED=1&PTP_L2_AUTHENTICATION_REQUIRED=1&PTP_L2_AUTHENTICATION_SPP=8"
            "&PTP_L3_UDP_DOMAIN=11&PTP_L3_UDP_LOG_SYNC_INTERVAL=1&PTP_L3_UDP_LOG_ANNOUNCE_INTERVAL=2"
            "&PTP_L3_UDP_PRIORITY1=31&PTP_L3_UDP_PRIORITY2=37&PTP_L3_UDP_FOLLOWER_TIMEOUT_SECONDS=41"
            "&PTP_L3_UDP_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS=43&PTP_L3_UDP_MASTER_SELECTION_ENABLED=0";
        const auto old_ptp = s_state.boot_settings.timing;
        const uint32_t old_l2_generation = s_service_generations[1], old_l3_generation = s_service_generations[2];
        mock_ptp_auth_available = false;
        apply(Transport::https, live_form(live_ptp));
        assert(request.status == "400 Bad Request" && s_state.boot_settings.timing == old_ptp);
        mock_ptp_auth_available = true;
        commit_ok = false;
        apply(Transport::https, live_form(live_ptp));
        assert(request.status == "500 Internal Server Error" && s_state.boot_settings.timing == old_ptp &&
               s_service_generations[1] == old_l2_generation && s_service_generations[2] == old_l3_generation);
        commit_ok = true;
        apply(Transport::https, live_form(live_ptp));
        assert(request.response == "{\"saved\":true}" && ptpL2Domain == 7 && ptpL3UdpDomain == 11 &&
               ptpL2LogSyncInterval == 2 && ptpL3UdpLogAnnounceInterval == 2 &&
               ptpL2AuthenticationRequired && ptpL2AuthenticationSpp == 8 &&
               s_service_generations[1] == old_l2_generation + 1 && s_service_generations[2] == old_l3_generation + 1 &&
               !s_ptp_policy_updating[0] && !s_ptp_policy_updating[1] &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form("&PTP_L2_AUTHENTICATION_ENABLED=0"));
        assert(request.status == "400 Bad Request" && ptpL2AuthenticationEnabled && ptpL2AuthenticationRequired);
        apply(Transport::https, live_form("&PTP_L2_AUTHENTICATION_REQUIRED=0&PTP_L2_AUTHENTICATION_ENABLED=0"));
        assert(request.response == "{\"saved\":true}" && !ptpL2AuthenticationEnabled && !ptpL2AuthenticationRequired);
        std::puts("PASS: WebUI publishes complete live PTP policies after commit, with independent generations and authentication validation");
        const unsigned mqtt_interval_commits = commits;
        const auto mqtt_interval_settings = s_state.record.settings;
        for (const unsigned interval : {29U, 86401U})
        {
            apply(Transport::https, live_form("&MQTTReportingPeriod=" + std::to_string(interval)));
            assert(request.status == "400 Bad Request" && commits == mqtt_interval_commits &&
                   s_state.record.settings == mqtt_interval_settings);
        }
        for (const unsigned interval : {30U, 86400U})
        {
            apply(Transport::https, live_form("&MQTTReportingPeriod=" + std::to_string(interval)));
            assert(request.response == "{\"saved\":true}" && webui::detail::s_mqtt_settings.report_seconds == interval &&
                   !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        }
        const std::string live_display_mqtt =
            "&timeZoneSpec=UTC0&display24HourFormat=1&displayHoursWithPaddedZero=1&displayTimeZone=1"
            "&MQTT_ENABLED=1&MQTT_CLIENT_REPORTING_ENABLED=0&MQTT_MEMORY_REPORTING_ENABLED=0"
            "&MQTT_HISTORICAL_REPORTING_ENABLED=0&MQTT_DISTINGUISH_AUTHENTICATED_REPORTING_ENABLED=0"
            "&MQTTReportingPeriod=30&MQTTServerIPAddress=test-broker.local&MQTTTopic=clock/live&MQTTPort=2883"
            "&MQTTBrokerRetain=0&MQTT_QOS=2&MQTT_NTP_CLIENT_REPORT_LIMIT=7"
            "&MQTTUsername=test-user&MQTTPassword=test-password&confirm=yes&password=mock-password";
        const auto before_live = s_state.boot_settings;
        const auto before_mqtt = webui::detail::s_mqtt_settings;
        const auto before_display = s_display_format.load();
        s_mqtt_ready = false;
        apply(Transport::https, live_form(live_display_mqtt));
        assert(request.status == "400 Bad Request" && s_state.boot_settings == before_live);
        s_mqtt_ready = true;
        commit_ok = false;
        apply(Transport::https, live_form(live_display_mqtt));
        assert(request.status == "500 Internal Server Error" && s_state.boot_settings == before_live &&
               webui::detail::s_mqtt_settings == before_mqtt && s_display_format == before_display);
        commit_ok = true;
        apply(Transport::https, live_form(live_display_mqtt));
        assert(request.response == "{\"saved\":true}" && s_display_format == 7 &&
               webui::detail::s_mqtt_settings.qos == 2 && webui::detail::s_mqtt_settings.ntp_client_limit == 7 && webui::detail::s_mqtt_settings.report_seconds == 30 &&
               std::string_view(webui::detail::s_mqtt_settings.device.mqtt_broker.data()) == "test-broker.local" &&
               std::string_view(webui::detail::s_mqtt_settings.secrets.get(SecretField::mqtt_password)) == "test-password" &&
               (s_live_features & feature_mqtt) != 0 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        mock_password_ok = false;
        apply(Transport::https, live_form("&MQTTPassword=replaced-password"));
        assert(request.response == "{\"saved\":true}" &&
               std::string_view(webui::detail::s_mqtt_settings.secrets.get(SecretField::mqtt_password)) == "replaced-password");
        apply(Transport::https, live_form("&MQTTUsername=another-user"));
        assert(request.status == "403 Forbidden" &&
               std::string_view(webui::detail::s_mqtt_settings.secrets.get(SecretField::mqtt_username)) == "test-user");
        mock_password_ok = true;
        std::tm local{};
        char offset[6]{};
        assert(webui::local_time(1735689600, local, offset, sizeof(offset), true));
        assert(std::string_view(offset) == "+0000" && local.tm_hour == 0);
        char undersized_zone[1]{};
        assert(!webui::local_time(1735689600, local, undersized_zone, sizeof(undersized_zone), true));
        const auto display = webui_access_test::effective_display_format();
        assert(display.hour_24 && display.padded_hour && display.time_zone);
        apply(Transport::https, live_form("&timeZoneSpec="));
        assert(request.status == "400 Bad Request");
        apply(Transport::https, live_form("&timeZoneSpec=not-a-time-zone"));
        assert(request.status == "400 Bad Request" && std::string_view(s_state.boot_settings.time_zone.data()) == "UTC0");
        assert(valid_posix_time_zone("EST5EDT,M3.2.0/2,M11.1.0/2") && valid_posix_time_zone("<+03>-3"));
        assert(!valid_posix_time_zone("EST5EDT,M13.2.0/2,M11.1.0/2"));
        mock_timezone_ok = false;
        apply(Transport::https, live_form("&timeZoneSpec=EST5"));
        assert(request.status == "500 Internal Server Error" &&
               std::string_view(s_state.record.settings.time_zone.data()) == "EST5" &&
               std::string_view(s_state.boot_settings.time_zone.data()) == "UTC0");
        mock_timezone_ok = true;
        apply(Transport::https, live_form(""));
        assert(request.response == "{\"saved\":true}" && std::string_view(s_state.boot_settings.time_zone.data()) == "EST5");
        std::array<char, 18> title{};
        webui_access_test::copy_lcd_title(title);
        const std::string title_before = title.data();
        const uint32_t mqtt_generation = webui::detail::s_mqtt_settings.generation;
        commit_ok = false;
        apply(Transport::https, live_form("&lcdTopLineTitle=Lab%20Clock"));
        webui_access_test::copy_lcd_title(title);
        assert(request.status == "500 Internal Server Error" && title.data() == title_before);
        commit_ok = true;
        apply(Transport::https, live_form("&lcdTopLineTitle=Lab%20Clock"));
        webui_access_test::copy_lcd_title(title);
        assert(request.response == "{\"saved\":true}" && std::string_view(title.data()) == "Lab Clock" &&
               webui::detail::s_mqtt_settings.generation == mqtt_generation &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        std::string encoded_title = title_before;
        for (size_t at = encoded_title.find(' '); at != std::string::npos; at = encoded_title.find(' ', at))
            encoded_title.replace(at, 1, "%20");
        apply(Transport::https, live_form("&lcdTopLineTitle=" + encoded_title));
        webui_access_test::copy_lcd_title(title);
        assert(request.response == "{\"saved\":true}" && title.data() == title_before && webui::detail::s_mqtt_settings.generation == mqtt_generation);
        apply(Transport::https, live_form("&lcdCentreDisplay=2"));
        assert(request.status == "400 Bad Request" && !webui_access_test::effective_lcd_centre_display());
        apply(Transport::https, live_form("&lcdCentreDisplay=1"));
        assert(request.response == "{\"saved\":true}" && webui_access_test::effective_lcd_centre_display() &&
               s_state.record.settings.lcd_centre_display == 1 && s_state.boot_settings.lcd_centre_display == 1 &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form("&lcdCentreDisplay=0"));
        assert(request.response == "{\"saved\":true}" && !webui_access_test::effective_lcd_centre_display());
        apply(Transport::https, live_form("&lcdShowDateBeforeTime=2"));
        assert(request.status == "400 Bad Request" && webui_access_test::effective_show_date_before_time());
        apply(Transport::https, live_form("&lcdShowDateBeforeTime=0"));
        assert(request.response == "{\"saved\":true}" && !webui_access_test::effective_show_date_before_time() &&
               !s_state.record.settings.lcd_show_date_before_time && !s_state.boot_settings.lcd_show_date_before_time &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form("&lcdShowDateBeforeTime=1"));
        assert(request.response == "{\"saved\":true}" && webui_access_test::effective_show_date_before_time());
        apply(Transport::https, live_form("&webuiSatelliteDistanceUnit=2"));
        assert(request.status == "400 Bad Request" && s_state.record.settings.satellite_distance_unit == distance_km);
        apply(Transport::https, live_form("&webuiSatelliteDistanceUnit=1"));
        assert(request.response == "{\"saved\":true}" && s_state.record.settings.satellite_distance_unit == distance_miles &&
               !s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at == 0);
        apply(Transport::https, live_form("&webuiSatelliteDistanceUnit=0"));
        assert(request.response == "{\"saved\":true}" && s_state.record.settings.satellite_distance_unit == distance_km);
        for (const auto &field : timing_fields)
        {
            if (!load_shedding_field(field))
                continue;
            const uint32_t maximum = s_state.defaults.timing.*field.value;
            const auto original = s_state.boot_settings.timing.*field.value;
            for (const uint32_t invalid : {99u, maximum + 1})
            {
                const auto saved = commits;
                apply(Transport::https, live_form("&" + std::string(field.id) + "=" + std::to_string(invalid)));
                assert(request.status == "400 Bad Request" && commits == saved);
            }
            apply(Transport::https, live_form("&" + std::string(field.id) + "=100&MQTTReportingPeriod=30"));
            assert(request.response == "{\"saved\":true}" && s_state.record.settings.timing.*field.value == 100 &&
                   s_state.boot_settings.timing.*field.value == original && webui::detail::s_mqtt_settings.report_seconds == 30 &&
                   s_state.record.settings.differs_at_restart(s_state.boot_settings));
            apply(Transport::https, live_form("&" + std::string(field.id) + "=" + std::to_string(maximum)));
            assert(request.response == "{\"saved\":true}" && s_state.record.settings.timing.*field.value == maximum);
        }
        std::puts("PASS: WebUI display and MQTT policies apply only after commit; load shedding enforces firmware ceilings and stays staged");
        for (const unsigned module : {1u, 2u, 3u, 0u})
        {
            apply(Transport::https, std::string{"revision="} + s_state.revision +
                                        "&action=apply&rgbLedModule=" + std::to_string(module));
            assert(request.response == "{\"saved\":true}" && s_state.record.settings.rgb_led_module == module);
            assert(s_state.record.settings.differs_at_restart(s_state.boot_settings) == (module != 0));
        }
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=apply&rgbLedModule=4");
        assert(request.status == "400 Bad Request" && s_state.record.settings.rgb_led_module == 0);
        for (const char *value : {"0", "1", "2"})
        {
            const auto receiver_settings = s_state.record.settings;
            const unsigned receiver_commits = commits;
            apply(Transport::https, std::string{"revision="} + s_state.revision +
                                        "&action=apply&baudRateForUbloxNonCompliantGNSSReceiver=9600&UBLOX_COMPLIANT_GNSS_RECEIVER_ENABLED=" +
                                        value);
            assert(request.status == "400 Bad Request" && commits == receiver_commits &&
                   s_state.record.settings == receiver_settings);
        }
        apply(Transport::https, std::string{"revision="} + s_state.revision +
                                    "&action=apply&baudRateForUbloxNonCompliantGNSSReceiver=9600");
        assert(request.response == "{\"saved\":true}" && s_state.record.settings.timing.gnss_nmea_baud == 9600);
        assert(s_state.boot_settings.timing.gnss_nmea_baud != 9600 &&
               s_state.record.settings.differs_at_restart(s_state.boot_settings) && s_state.reboot_at.load() == 0);
        std::puts("PASS: WebUI rejects stale and HTTP key/reset submissions atomically and invalidates access on successful HTTPS reset");

        const auto reboot_settings = s_state.record.settings;
        const unsigned reboot_commits = commits, reboot_drafts = draft_erasures, reboot_secrets = secret_draft_erasures;
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=reboot");
        assert(request.status == "400 Bad Request" && s_state.reboot_at.load() == 0);
        apply(Transport::https, std::string{"revision="} + s_state.revision +
                                    "&action=reboot&confirm=yes&password=mock-password&HostName=unexpected");
        assert(request.status == "400 Bad Request" && s_state.record.settings == reboot_settings);
        mock_password_ok = false;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=reboot&confirm=yes&password=wrong");
        assert(request.status == "403 Forbidden" && s_state.reboot_at.load() == 0 && session.token[0] != '\0');
        mock_password_ok = true;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=reboot&confirm=yes&password=mock-password");
        assert(request.response == "{\"restarting\":true}" && session.token[0] == '\0');
        assert(s_state.record.settings == reboot_settings && commits == reboot_commits &&
               draft_erasures == reboot_drafts && secret_draft_erasures == reboot_secrets);
        assert(s_state.reboot_at.load() == mock_now + second);
        s_state.reboot_at.store(0);
        s_state.restart_reason = nullptr;
        std::puts("PASS: Standalone WebUI restart requires authorization and preserves settings and proposals");

        for (auto &active : s_state.sessions)
            std::fill_n(active.token, sizeof(active.token) - 1, 'a');
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=restart");
        assert(request.status == "400 Bad Request" && s_state.reboot_at.load() == 0 && session.token[0] != '\0');
        const unsigned restart_baseline = commits;
        const unsigned erasure_baseline = draft_erasures, secret_erasure_baseline = secret_draft_erasures;
        mock_password_ok = false;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=restart&confirm=yes&password=wrong");
        assert(request.status == "403 Forbidden" && s_state.reboot_at.load() == 0 && session.token[0] != '\0' &&
               commits == restart_baseline && draft_erasures == erasure_baseline);
        mock_password_ok = true;
        apply(Transport::https, std::string{"revision="} + s_state.revision + "&action=restart&confirm=yes&password=mock-password");
        assert(request.response == "{\"restarting\":true}" && commits == restart_baseline);
        assert(draft_erasures == erasure_baseline + 1 && secret_draft_erasures == secret_erasure_baseline + 1);
        assert(request.set_cookie.starts_with("__Host-webui=; Max-Age=0"));
        for (const auto &active : s_state.sessions)
            assert(active.token[0] == '\0');
        assert(s_state.reboot_at.load() == mock_now + second);
        static unsigned controlled_restarts = 0;
        s_state.controlled_restart = [](const char *reason)
        {
            assert(std::strcmp(reason, "User_requested_restart_from_WebUI") == 0);
            ++controlled_restarts;
        };
        restart_if_due(mock_now + second - 1);
        assert(controlled_restarts == 0 && direct_restarts == 0);
        restart_if_due(mock_now + second);
        assert(controlled_restarts == 1 && direct_restarts == 0);
        s_state.reboot_at.store(0);
        s_state.restart_reason = nullptr;
        s_state.boot_settings.http_enabled = 1;
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        apply(Transport::https, std::string{"revision="} + s_state.revision + reset_form);
        assert(request.response == "{\"restarting\":true}" && session.token[0] == '\0');
        restart_if_due(mock_now + second);
        assert(controlled_restarts == 2 && direct_restarts == 0);
        s_state.reboot_at.store(0);
        s_state.restart_reason = nullptr;
        s_state.boot_settings = s_state.defaults;
        std::puts("PASS: WebUI confirmed restart logs off every session before the controlled restart with the requested reason");

        const Record access_record = s_state.record;
        const Settings access_boot = s_state.boot_settings;
        mock_use_credential = true;
        assert(make_credential("admin-secret", false, s_state.record.credential));
        assert(assign_device_text(s_state.record.settings.device, lcd_title_field, "Clock Fixture"));
        s_state.record.settings.http_enabled = s_state.boot_settings.http_enabled = 1;
        s_state.record.settings.login_required = s_state.boot_settings.login_required = 1;
        const auto access_before = s_state.record.settings;
        const auto access_running = s_state.boot_settings;
        const unsigned access_commits = commits;
        const auto access_form = [&](const char *fields)
        {
            return std::string{"revision="} + s_state.revision + "&action=restart" + fields;
        };
        apply(Transport::https, access_form("&loginRequired=0&password=admin-secret"));
        assert(request.status == "400 Bad Request" && commits == access_commits &&
               s_state.record.settings == access_before && s_state.reboot_at == 0);
        for (const char *fields : {"&loginRequired=0&confirm=yes",
                                   "&loginRequired=0&confirm=yes&password=wrong-secret"})
        {
            apply(Transport::https, access_form(fields));
            assert(request.status == "403 Forbidden" &&
                   commits == access_commits && s_state.record.settings == access_before && s_state.reboot_at == 0);
        }
        apply(Transport::http, access_form("&loginRequired=0&confirm=yes&password=admin-secret"));
        assert(request.status == "403 Forbidden" && commits == access_commits && s_state.record.settings == access_before);
        commit_ok = false;
        apply(Transport::https, access_form("&loginRequired=0&confirm=yes&password=admin-secret"));
        assert(request.status == "500 Internal Server Error" && s_state.record.settings == access_before &&
               s_state.boot_settings == access_running && s_state.reboot_at == 0);
        commit_ok = true;
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        apply(Transport::https, access_form("&loginRequired=0&confirm=yes&password=admin-secret"));
        assert(request.response == "{\"restarting\":true}" && !s_state.record.settings.login_required &&
               s_state.record.settings.http_bypass_confirmed && session.token[0] == '\0');
        assert(verify_password("admin-secret") && !s_state.record.credential.bootstrap);
        Record access_reloaded;
        const auto access_encoded = encode(s_state.record);
        assert(decode(access_encoded.data(), access_encoded.size(), s_state.defaults, access_reloaded) == DecodeResult::ok);
        assert(access_reloaded.settings.http_bypass_confirmed && !access_reloaded.settings.login_required &&
               access_reloaded.credential.hash == s_state.record.credential.hash);

        s_state.reboot_at = 0;
        s_state.boot_settings = access_reloaded.settings;
        std::memcpy(s_state.authorize_code, "0123456789abcdef01234567", sizeof(s_state.authorize_code));
        s_state.authorize_until = mock_now + 60 * second;
        apply(Transport::https, access_form("&loginRequired=1&confirm=yes&password=0123456789abcdef01234567"));
        assert(request.response == "{\"restarting\":true}" && s_state.record.settings.login_required &&
               !s_state.record.settings.http_bypass_confirmed && s_state.authorize_until == 0 && verify_password("admin-secret"));
        s_state.reboot_at = 0;
        apply(Transport::https, access_form("&loginRequired=1&confirm=yes&password=0123456789abcdef01234567"));
        assert(request.status == "403 Forbidden" && s_state.reboot_at == 0);
        s_state.boot_settings = s_state.record.settings;
        s_state.record.settings.http_enabled = s_state.boot_settings.http_enabled = 0;
        apply(Transport::https, access_form("&httpEnabled=1&loginRequired=0&confirm=yes&password=admin-secret"));
        assert(request.response == "{\"restarting\":true}" && s_state.record.settings.http_enabled &&
               !s_state.record.settings.login_required && s_state.record.settings.http_bypass_confirmed);
        s_state.reboot_at = 0;
        s_state.boot_settings = s_state.record.settings;
        apply(Transport::https, access_form("&loginRequired=1&confirm=yes&password=admin-secret"));
        assert(request.response == "{\"restarting\":true}" && s_state.record.settings.login_required &&
               !s_state.record.settings.http_bypass_confirmed && verify_password("admin-secret"));
        s_state.record = access_record;
        s_state.boot_settings = access_boot;
        s_state.reboot_at = 0;
        s_state.restart_reason = nullptr;
        s_state.failed_logins = 0;
        s_state.next_login = 0;
        mock_use_credential = false;
        std::puts("PASS: HTTPS WebUI toggles login with HTTP enabled using administrator authorization and durable confirmation");
    }

    void test_certificate_expiry()
    {
        assert(certificate_epoch(1970, 1, 1, 0, 0, 0) == 0);
        assert(certificate_epoch(2024, 2, 29, 12, 34, 56) == 1709210096);
        assert(certificate_epoch(2049, 12, 31, 23, 59, 59) == 2524607999LL);

        const std::time_t expiry = certificate_epoch(2027, 6, 1, 0, 0, 0);
        assert(certificate_expiry(0, expiry) == CertificateExpiry::unknown);
        assert(certificate_expiry(expiry, 0) == CertificateExpiry::unknown);
        assert(certificate_expiry(expiry - certificate_warning_seconds, expiry) == CertificateExpiry::normal);
        assert(certificate_expiry(expiry - certificate_warning_seconds + 1, expiry) == CertificateExpiry::warning);
        assert(certificate_expiry(expiry - certificate_urgent_seconds, expiry) == CertificateExpiry::warning);
        assert(certificate_expiry(expiry - certificate_urgent_seconds + 1, expiry) == CertificateExpiry::urgent);
        assert(certificate_expiry(expiry + 1, expiry) == CertificateExpiry::urgent);
        assert(certificate_backdate_seconds + certificate_lifetime_seconds <= 825LL * 24 * 60 * 60);
        std::puts("PASS: WebUI certificate expiry warnings start six weeks ahead and escalate inside two weeks or after expiry");
    }

    void test_history_samples()
    {
        s_state.history.clear();
        set_services(ntp_service);
        Status status;
        status.utc_epoch = 1234;
        status.synchronized = true;
        status.satellites = 9;
        s_history_ntp_requests = 17;
        record_history_sample(status, 100, 2, 3);
        status.satellites = 0;
        s_history_ntp_requests = 5;
        record_history_sample(status, 200, 4, 6);
        assert(s_history_ntp_requests == 0);
        httpd_req_t request;
        JsonBuffer older;
        history_fields(older, s_state.history.newest(1));
        assert(older.send(&request) == ESP_OK);
        assert(request.response == ",\"ntpRequests\":17,\"satellites\":9,\"ptpL2Followers\":2,\"ptpL3Followers\":3");
        request.response.clear();
        JsonBuffer newer;
        history_fields(newer, s_state.history.newest(0));
        assert(newer.send(&request) == ESP_OK);
        assert(request.response.find("\"satellites\":0") != std::string::npos);
        status.satellites = -1;
        record_history_sample(status, 300, -1, -1);
        request.response.clear();
        JsonBuffer unavailable;
        history_fields(unavailable, s_state.history.newest(0));
        assert(unavailable.send(&request) == ESP_OK);
        assert(request.response.find("satellites") == std::string::npos);
        std::puts("PASS: WebUI history captures satellites per sample and serializes zero and unavailable counts correctly");
    }

    void test_history_minute_alignment()
    {
        constexpr std::time_t minute = 1800000000;
        static std::time_t probe_utc = 0;
        s_state.utc_now = [] { return probe_utc; };
        s_state.followers = [](int64_t &sample_us, ptp::ActiveFollower *, size_t) -> size_t
        {
            sample_us = esp_timer_get_time();
            return 0;
        };
        s_state.history.clear();
        current_status = {};
        current_status.synchronized = false;
        std::time_t handled_minute = -1;
        const auto tick = [&](std::time_t utc)
        {
            probe_utc = current_status.utc_epoch = utc;
            sample_history_if_due(handled_minute);
        };

        tick(0);
        tick(minute - 1);
        assert(s_state.history.size() == 0);
        tick(minute);
        assert(s_state.history.size() == 1 && s_state.history.newest(0).utc_epoch == minute);
        assert(!s_state.history.newest(0).synchronized);
        tick(minute);
        tick(minute + 1);
        assert(s_state.history.size() == 1);

        s_history_ntp_requests = 5;
        mock_request_busy = true;
        tick(minute + 60);
        assert(s_state.history.size() == 1 && s_history_ntp_requests == 5);
        mock_request_busy = false;
        tick(minute + 61);
        assert(s_state.history.size() == 2 && s_state.history.newest(0).utc_epoch == minute + 61);
        assert(s_history_ntp_requests == 0);

        mock_request_busy = true;
        tick(minute + 120);
        tick(minute + 121);
        assert(s_state.history.size() == 2);
        mock_request_busy = false;
        tick(minute + 122);
        assert(s_state.history.size() == 3 && s_state.history.newest(0).utc_epoch == minute + 122);
        tick(minute + 179);
        assert(s_state.history.size() == 3);
        tick(minute + 180);
        assert(s_state.history.size() == 4 && s_state.history.newest(0).utc_epoch == minute + 180);

        handled_minute = -1;
        mock_request_busy = true;
        tick(minute + 240);
        tick(minute + 241);
        mock_request_busy = false;
        tick(minute + 242);
        assert(s_state.history.size() == 5 && s_state.history.newest(0).utc_epoch == minute + 242);
        s_state.history.clear();
        s_state.utc_now = nullptr;
        s_state.followers = nullptr;
        std::puts("PASS: WebUI history prefers UTC :00, falls back to :01, and keeps missed samples due without requiring PPS lock");
    }

    void test_live_timestamps()
    {
        set_services(ntp_service);
        s_state.record.settings.ntp_count = 2;
        s_state.record.settings.history_count = 3;
        current_status = {};
        auto &status = current_status;
        status.utc_epoch = 10000;
        status.synchronized = true;
        std::snprintf(status.date_time, sizeof(status.date_time), "UTC 10000");
        s_state.format_date_time = [](std::time_t utc, char *out, size_t size, bool date_first)
        {
            std::snprintf(out, size, date_first ? "UTC %lld" : "%lld UTC", static_cast<long long>(utc));
        };
        mock_now = 100 * second;
        s_recent_requests.clear();
        NtpRequest recent{};
        recent.family = AF_INET;
        recent.address[0] = 192;
        recent.address[1] = 168;
        recent.address[3] = 1;
        recent.stratum = 1;
        recent.sample_us = mock_now - 28 * second;
        s_recent_requests.push(recent);
        recent.sample_us = mock_now;
        s_recent_requests.push(recent);
        s_state.history.clear();
        s_state.history.push({mock_now - 67 * second, 9933, 1, true, 0, 0, 20});
        s_state.history.push({mock_now - 7 * second, 9993, 1, true, 0, 0, 20});
        s_state.history.push({mock_now - second / 2, 0, 1, false, 0, 0, 20});
        // A slow chunk send allows another request to arrive after the response snapshot.
        mock_send_hook = []
        {
            mock_send_hook = nullptr;
            mock_now += 2 * second;
            auto later = s_recent_requests.newest(0);
            later.sample_us = mock_now;
            s_recent_requests.push(later);
        };
        httpd_req_t request;
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"dateTime\":\"UTC 10000\",\"showDateBeforeTime\":true") != std::string::npos);
        assert(request.response.find("\"gnssInitiallySynchronized\":false,\"ppsInitiallyDisciplined\":false") != std::string::npos);
        status.gnss_initially_synchronized = true;
        status.pps_initially_disciplined = true;
        assert(request.response.find("\"sampleUs\":100000000,\"stratum\":1,\"dateTime\":\"UTC 10000\"") != std::string::npos);
        assert(request.response.find("\"sampleUs\":72000000,\"stratum\":1,\"dateTime\":\"UTC 9972\"") != std::string::npos);
        assert(request.response.find("\"sampleUs\":102000000") == std::string::npos);
        assert(request.response.find("\"dateTime\":\"UTC 9999\"") != std::string::npos);
        assert(request.response.find("\"dateTime\":\"UTC 9993\"") != std::string::npos);
        assert(request.response.find("\"dateTime\":\"UTC 9933\"") != std::string::npos);
        // A different polling phase used to move the same event back by one second.
        mock_now += second / 2;
        status.utc_epoch = 10002;
        status.show_date_before_time = false;
        std::snprintf(status.date_time, sizeof(status.date_time), "12:34:56 2026-12-17");
        request = {};
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"dateTime\":\"12:34:56 2026-12-17\",\"showDateBeforeTime\":false") != std::string::npos);
        assert(request.response.find("\"sampleUs\":100000000,\"stratum\":1,\"dateTime\":\"UTC 10000\"") != std::string::npos);
        assert(request.response.find("\"sampleUs\":93000000,\"synchronized\":true,\"dateTime\":\"9993 UTC\"") != std::string::npos);
        assert(request.response.find("\"sampleUs\":99500000,\"synchronized\":false,\"dateTime\":\"9999 UTC\"") != std::string::npos);
        assert(request.response.find("\"gnssInitiallySynchronized\":true,\"ppsInitiallyDisciplined\":true") != std::string::npos);
        assert(s_recent_requests.newest(1).utc_epoch == 10000);
        status.utc_epoch = 0;
        status.date_time[0] = '\0';
        status.synchronized = false;
        request = {};
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"sampleUs\":99500000,\"synchronized\":false,\"dateTime\":") == std::string::npos);
        assert(request.response.find("\"sampleUs\":93000000,\"synchronized\":true,\"dateTime\":\"9993 UTC\"") != std::string::npos);
        s_state.format_date_time = nullptr;
        s_recent_requests.clear();
        s_state.history.clear();
        std::puts("PASS: WebUI event timestamps share the displayed UTC snapshot, defer newer requests and retain sample-time history");
    }

    void test_ntp_request_rows()
    {
        set_services(ntp_service);
        s_state.record.settings.ntp_count = 3;
        current_status = {};
        current_status.utc_epoch = 20000;
        s_state.format_date_time = [](std::time_t utc, char *out, size_t size, bool date_first)
        {
            assert(date_first);
            std::snprintf(out, size, "UTC %lld", static_cast<long long>(utc));
        };
        s_collect_rate = true;
        s_recent_requests.clear();
        mock_now = 200 * second;
        const uint8_t first[] = {192, 168, 1, 10};
        const uint8_t other[] = {192, 168, 1, 20};
        const auto record = [&](const uint8_t *address)
        {
            note_ntp_client(AF_INET, address, 1);
            mock_now += second;
            ++current_status.utc_epoch;
        };
        record(first);
        record(other);
        record(first);
        httpd_req_t request;
        assert(live_response(&request) == ESP_OK);
        const auto row = [](const char *address, int64_t sample, int64_t utc)
        {
            return std::string{"{\"address\":\""} + address + "\",\"sampleUs\":" + std::to_string(sample) +
                   ",\"stratum\":1,\"dateTime\":\"UTC " + std::to_string(utc) + "\"}";
        };
        const auto newest = row("192.168.1.10", 202 * second, 20002);
        const auto middle = row("192.168.1.20", 201 * second, 20001);
        const auto oldest = row("192.168.1.10", 200 * second, 20000);
        assert(request.response.find("\"ntpRequests\":[" + newest + "," + middle + "," + oldest + "]") != std::string::npos);
        record(first);
        request = {};
        assert(live_response(&request) == ESP_OK);
        const auto added = row("192.168.1.10", 203 * second, 20003);
        assert(request.response.find("\"ntpRequests\":[" + added + "," + newest + "," + middle + "]") != std::string::npos);
        assert(request.response.find(oldest) == std::string::npos);
        for (unsigned i = 0; i < 50; ++i)
            record(i % 2 == 0 ? first : other);
        assert(s_recent_requests.size() == 50);
        assert(s_recent_requests.newest(0).sample_us == 253 * second);
        assert(s_recent_requests.newest(49).sample_us == 204 * second);
        request = {};
        assert(live_response(&request) == ESP_OK);
        const auto top = row("192.168.1.20", 253 * second, 20053);
        const auto next = row("192.168.1.10", 252 * second, 20052);
        const auto third = row("192.168.1.20", 251 * second, 20051);
        assert(request.response.find("\"ntpRequests\":[" + top + "," + next + "," + third + "]") != std::string::npos);
        // A concurrent table copy must delay, not drop, a request or omit the table.
        mock_critical_busy = true;
        record(first);
        request = {};
        assert(live_response(&request) == ESP_OK);
        mock_critical_busy = false;
        const auto contended = row("192.168.1.10", 254 * second, 20054);
        assert(request.response.find("\"ntpRequests\":[" + contended + "," + top + "," + next + "]") != std::string::npos);
        s_state.format_date_time = nullptr;
        s_recent_requests.clear();
        std::puts("PASS: Every NTP request creates a newest-first IP/time row, including repeated IPs, with oldest-row eviction and ring wrap");
    }

    void test_live_follower_snapshot()
    {
        const auto previous_services = s_state.boot_settings.services;
        set_services(ptp_l2_service | ptp_l3_service);
        current_status = {};
        s_state.followers = webui_followers;
        mock_now = 400 * second;
        static const auto observe_followers = [](int64_t time_us)
        {
            constexpr uint8_t identity[10]{1};
            constexpr uint8_t mac[6]{1};
            constexpr uint8_t ipv4[4]{192, 0, 2, 17};
            constexpr uint8_t ipv6[16]{0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x17};
            assert(s_ptp_followers.observe(0, identity, time_us, mac, 0, 5 * second));
            assert(s_ptp_followers.observe(0, identity, time_us, mac, 1, 10 * second, 1, ipv4, sizeof(ipv4)));
            assert(s_ptp_followers.observe(0, identity, time_us, mac, 2, 10 * second, 1, ipv6, sizeof(ipv6)));
        };
        observe_followers(mock_now - second);
        mock_send_hook = []
        {
            mock_send_hook = nullptr;
            mock_now += 2 * second;
            observe_followers(mock_now);
        };
        httpd_req_t request;
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"sampleUs\":400000000") != std::string::npos);
        assert(request.response.find("\"ptpL2Followers\":[{") != std::string::npos);
        assert(request.response.find("\"ageSeconds\":0,\"agePercentOfTimeout\":0}") != std::string::npos);
        assert(request.response.find("\"ageSeconds\":0,\"agePercentOfTimeout\":0,\"family\":\"IPv4\",\"address\":\"192.0.2.17\"}") != std::string::npos);
        assert(request.response.find("\"ageSeconds\":0,\"agePercentOfTimeout\":0,\"family\":\"IPv6\",\"address\":\"2001:db8::17\"}") != std::string::npos);

        const auto body_at_age = [&](int64_t age)
        {
            mock_now = 402 * second + age;
            request = {};
            assert(live_response(&request) == ESP_OK);
            return request.response;
        };
        assert(body_at_age(2500000 - 1).find("\"ageSeconds\":2,\"agePercentOfTimeout\":49") != std::string::npos);
        assert(body_at_age(2500000).find("\"ageSeconds\":2,\"agePercentOfTimeout\":50") != std::string::npos);
        assert(body_at_age(4 * second).find("\"ageSeconds\":4,\"agePercentOfTimeout\":80") != std::string::npos);
        const auto l2_expired = body_at_age(5 * second);
        assert(l2_expired.find("\"ptpL2Followers\":[]") != std::string::npos);
        assert(l2_expired.find("\"ageSeconds\":5,\"agePercentOfTimeout\":50,\"family\":\"IPv4\"") != std::string::npos);
        assert(l2_expired.find("\"ageSeconds\":5,\"agePercentOfTimeout\":50,\"family\":\"IPv6\"") != std::string::npos);
        assert(body_at_age(8 * second).find("\"ageSeconds\":8,\"agePercentOfTimeout\":80,\"family\":\"IPv6\"") != std::string::npos);
        mock_critical_busy = true;
        assert(body_at_age(8 * second).find("\"ptpL3Followers\"") == std::string::npos);
        mock_critical_busy = false;
        assert(body_at_age(10 * second).find("\"ptpL3Followers\":[]") != std::string::npos);
        set_services(previous_services);
        s_state.followers = nullptr;
        s_ptp_followers.clear();
        std::puts("PASS: WebUI keeps L2, IPv4 and IPv6 followers refreshed during a poll and uses independent timeouts");
    }

    void test_satellite_live_response()
    {
        current_status = {};
        mock_now = 300 * second;
        current_status.satellite_details_enabled = true;
        current_status.satellite_details_reported = true;
        auto &snapshot = current_status.satellite_details;
        snapshot.generation = 7;
        snapshot.received_us = mock_now - 3 * second;
        snapshot.count = 2;
        snapshot.truncated = true;
        snapshot.satellites[0] = {0, 5, 41, 30, 90};
        snapshot.satellites[1] = {2, 301, 0, INT8_MAX, INT16_MAX};

        httpd_req_t request;
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"satelliteDetails\":{\"available\":true,\"reported\":true,\"generation\":7,\"ageUs\":3000000,\"truncated\":true,\"satellites\":[") != std::string::npos);
        assert(request.response.find("{\"constellation\":0,\"id\":5,\"cno\":41,\"elevation\":30,\"azimuth\":90}") != std::string::npos);
        assert(request.response.find("{\"constellation\":2,\"id\":301,\"cno\":null,\"elevation\":null,\"azimuth\":null}") != std::string::npos);

        current_status.satellite_details_enabled = false;
        request = {};
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"satelliteDetails\":null") != std::string::npos);

        current_status.satellite_details_enabled = true;
        current_status.satellite_details_reported = false;
        request = {};
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"satelliteDetails\":{\"available\":true,\"reported\":false}") != std::string::npos);

        current_status.satellite_details_reported = true;
        current_status.satellite_details.count = 0;
        request = {};
        assert(live_response(&request) == ESP_OK);
        assert(request.response.find("\"satellites\":[]") != std::string::npos);
        std::puts("PASS: Live response distinguishes unavailable, waiting, zero-satellite, and populated reports");
    }

    void test_certificate_updates()
    {
        const unsigned baseline = commits;
        s_state.reload_certificate.store(false);
        s_state.record.settings.certificate_slot = 1;
        auto &session = s_state.sessions[0];
        std::fill_n(session.token, sizeof(session.token) - 1, 'a');
        std::strcpy(s_state.revision, "0123456789abcdef0123456789abcdef");
        httpd_req_t request;
        const auto submit = [&](const std::string &body)
        {
            mock_now = std::max(mock_now, s_state.next_login);
            request = {};
            request.type = "application/octet-stream";
            request.payload = std::string{s_state.revision} + '\n' + body;
            request.content_len = request.payload.size();
            assert(change_certificate(&request, Transport::https) == ESP_OK);
        };
        // Identity inspection requires PEM-framed certificate and key text.
        constexpr char chain[] = "-----BEGIN CERTIFICATE-----\nchain\n-----END CERTIFICATE-----\n";
        constexpr char private_key[] = "-----BEGIN PRIVATE KEY-----\nmock-private-key\n-----END PRIVATE KEY-----\n";
        const std::string upload = "upload\nmock-authorization\n" + std::to_string(std::strlen(chain)) + "\n" + chain + private_key;
        const auto initial_status = current_status;
        current_status.utc_epoch = 0;
        submit(upload);
        assert(request.status == "503 Service Unavailable" && last_gnss_time_error && staged_slot.empty() && commits == baseline);
        current_status.utc_epoch = 1'800'000'000;
        identity_valid = false;
        submit(upload);
        assert(request.status == "400 Bad Request" && !last_gnss_time_error && staged_slot.empty());
        identity_valid = true;
        // GNSS time outside the chain's validity period rejects the import with a dialog-reported reason.
        identity_period = CertificatePeriod::not_yet_valid;
        submit(upload);
        assert(request.status == "400 Bad Request" && last_gnss_time_error && staged_slot.empty() && commits == baseline);
        assert(last_error == "Certificate not imported: the current GNSS date and time (2027-01-15 08:00 UTC) is before its "
                             "validity period (2027-02-01 UTC to 2028-02-01 UTC).");
        identity_period = CertificatePeriod::expired;
        submit(upload);
        assert(request.status == "400 Bad Request" && last_gnss_time_error && staged_slot.empty());
        assert(last_error.find(") is after its validity period") != std::string::npos);
        identity_period = CertificatePeriod::valid;
        stage_ok = false;
        submit(upload);
        assert(request.status == "500 Internal Server Error" && staged_slot.empty());
        stage_ok = true;
        commit_ok = false;
        submit(upload);
        assert(request.status == "500 Internal Server Error" && staged_slot == "tls_b");
        assert(commits == baseline && s_state.record.settings.certificate_slot == 1);
        assert(session.token[0] != '\0' && !s_state.reload_certificate.load());
        assert(std::memcmp(staged_identity.certificate, chain, sizeof(chain)) == 0);
        assert(std::memcmp(staged_identity.private_key, private_key, sizeof(private_key)) == 0);
        commit_ok = true;
        submit(upload);
        assert(request.response == "{\"saved\":true,\"reconnect\":true}");
        assert(commits == baseline + 1 && s_state.record.settings.certificate_slot == 2);
        assert(session.token[0] == '\0' && s_state.reload_certificate.load());

        std::strcpy(s_state.revision, "fedcba9876543210fedcba9876543210");
        s_state.reload_certificate.store(false);
        submit("revert\nmock-authorization\n");
        assert(request.response == "{\"saved\":true,\"reconnect\":true}");
        assert(commits == baseline + 2 && s_state.record.settings.certificate_slot == 0);
        assert(s_state.reload_certificate.load() && staged_slot == "tls_b");
        std::puts("PASS: WebUI certificate replacement and reversion select only verified, staged identities and invalidate sessions");

        // Reset replaces the self-signed identity from GNSS time and enables HTTP for the untrusted interval.
        const auto reset_baseline = commits;
        const Record saved_record = s_state.record;
        const Settings saved_boot = s_state.boot_settings;
        s_state.reload_certificate.store(false);
        s_state.record.settings.http_enabled = s_state.boot_settings.http_enabled = 0;
        s_state.record.settings.https_enabled = s_state.boot_settings.https_enabled = 1;
        s_state.record.settings.login_required = s_state.boot_settings.login_required = 1;
        const auto reset_rejected = [&](const char *status)
        {
            std::fill_n(session.token, sizeof(session.token) - 1, 'a');
            std::strcpy(s_state.revision, "00112233445566778899aabbccddeeff");
            submit("reset\nmock-authorization\n");
            assert(request.status == status && commits == reset_baseline && identity_saves == 0);
            assert(s_state.staged_identity.load() == nullptr && !s_state.reload_certificate.load());
            assert(session.token[0] != '\0' && !s_state.record.settings.http_enabled && !s_state.boot_settings.http_enabled);
        };
        current_status.utc_epoch = 0;
        reset_rejected("503 Service Unavailable");
        assert(last_gnss_time_error);
        current_status.utc_epoch = 1'800'000'000;
        s_startup_complete.store(false);
        reset_rejected("503 Service Unavailable");
        assert(!last_gnss_time_error);
        s_startup_complete.store(true);
        save_identity_ok = false;
        reset_rejected("500 Internal Server Error");
        save_identity_ok = true;
        s_state.record.settings.login_required = s_state.boot_settings.login_required = 0;
        s_state.record.credential.bootstrap = 0;
        reset_rejected("400 Bad Request");
        s_state.record.settings.login_required = s_state.boot_settings.login_required = 1;
        s_state.record.settings.certificate_slot = 1;
        reset_rejected("409 Conflict");
        s_state.record.settings.certificate_slot = 0;
        const auto reset_succeeds = [&]
        {
            std::strcpy(s_state.revision, "00112233445566778899aabbccddeeff");
            submit("reset\nmock-authorization\n");
            assert(request.response == "{\"saved\":true,\"reconnect\":true}");
            assert(session.token[0] == '\0' && s_state.reload_certificate.load());
            assert(s_state.record.settings.http_enabled && s_state.boot_settings.http_enabled);
        };
        reset_succeeds();
        assert(identity_saves == 1 && commits == reset_baseline + 1 && s_state.record.settings.certificate_slot == 0);
        Identity *const staged = s_state.staged_identity.exchange(nullptr);
        assert(staged != nullptr && std::memcmp(staged->certificate, fresh_certificate, sizeof(fresh_certificate)) == 0);
        discard_identity(staged);
        // With HTTP already enabled, nothing else needs saving.
        s_state.reload_certificate.store(false);
        reset_succeeds();
        assert(identity_saves == 2 && commits == reset_baseline + 1);
        discard_identity(s_state.staged_identity.exchange(nullptr));
        s_state.reload_certificate.store(false);
        s_state.record = saved_record;
        s_state.boot_settings = saved_boot;
        current_status = initial_status;
        std::puts("PASS: WebUI self-signed reset needs GNSS time and the self-signed identity, stages a new identity, enables HTTP and signs out");
    }

    void test_startup_access()
    {
        static esp_netif_t ethernet{};
        static bool network_ready = false;
        s_state.ready_ethernet = [] { return network_ready ? &ethernet : nullptr; };
        const auto boot = s_state.boot_settings;
        const auto status = current_status;
        const auto identity = s_state.identity;
        const unsigned baseline_saves = identity_saves;
        s_startup_complete.store(false);
        s_state.boot_settings.enabled = webui_enabled;
        s_state.boot_settings.https_enabled = 1;
        s_state.boot_settings.http_enabled = 1;
        current_status = {};
        s_state.identity_pending = true;
        s_state.certificate_ready = false;
        int64_t retry_at = 0;
        assert(wanted_webui_ethernet(false, second, retry_at) == nullptr);
        current_status.utc_epoch = 1'800'000'000;
        assert(wanted_webui_ethernet(false, second, retry_at) == nullptr && identity_saves == baseline_saves);
        current_status.utc_epoch = 0;
        network_ready = true;
        assert(wanted_webui_ethernet(false, second, retry_at) == nullptr && retry_at == 0);
        current_status.utc_epoch = 1'800'000'000;
        save_identity_ok = false;
        assert(wanted_webui_ethernet(false, second, retry_at) == nullptr && retry_at == 31 * second);
        save_identity_ok = true;
        assert(wanted_webui_ethernet(false, retry_at - 1, retry_at) == nullptr && identity_saves == baseline_saves);
        assert(wanted_webui_ethernet(false, retry_at, retry_at) == &ethernet && identity_saves == baseline_saves + 1);
        assert(s_state.certificate_ready && !s_state.identity_pending);

        current_status.utc_epoch = 0;
        assert(wanted_webui_ethernet(false, second, retry_at) == &ethernet);
        s_state.identity_pending = true;
        s_state.record.settings.certificate_slot = 1;
        assert(wanted_webui_ethernet(false, second, retry_at) == &ethernet && identity_saves == baseline_saves + 1);
        network_ready = false;
        assert(wanted_webui_ethernet(false, second, retry_at) == nullptr);
        network_ready = true;
        s_state.boot_settings.enabled = webui_external_switch;
        assert(wanted_webui_ethernet(false, second, retry_at) == nullptr);
        assert(wanted_webui_ethernet(true, second, retry_at) == &ethernet);
        s_state.storage_fault.store(true);
        assert(wanted_webui_ethernet(true, second, retry_at) == nullptr);
        s_state.storage_fault.store(false);
        s_state.certificate_ready = false;
        assert(wanted_webui_ethernet(true, second, retry_at) == nullptr);
        s_state.boot_settings.https_enabled = 0;
        assert(wanted_webui_ethernet(true, second, retry_at) == &ethernet);

        s_state.boot_settings = boot;
        current_status = status;
        s_state.identity = identity;
        s_state.identity_pending = false;
        s_state.record.settings.certificate_slot = 0;
        s_state.ready_ethernet = nullptr;
        s_startup_complete.store(true);
        std::puts("PASS: WebUI startup waits for Ethernet and, only when needed, GNSS time to provision HTTPS, not for PPS discipline");
    }
}

namespace webui_asset_test
{
    using namespace webui::detail;
    using httpd_req_t = Request;

    // Static assets are served by the real route before any session check.
    esp_err_t serve(httpd_req_t &request)
    {
        static Transport transport = Transport::https;
        static esp_netif_t ethernet{};
        request.user_ctx = &transport;
        s_state.ready_ethernet = [] { return &ethernet; };
        const esp_err_t result = route(&request);
        s_state.ready_ethernet = nullptr;
        return result;
    }

    void test_assets()
    {
        for (const char *uri : {"/favicon.svg", "/favicon.ico"})
        {
            httpd_req_t request{uri};
            assert(serve(request) == ESP_OK);
            assert(request.secured && request.response_type == "image/svg+xml");
            assert(request.response == webui_favicon);
            assert(request.response.find("<svg ") != std::string::npos);
            request = httpd_req_t{uri};
            request.method = HTTP_POST;
            assert(serve(request) == ESP_OK && request.status == "401 Unauthorized" && request.response.empty());
        }
        for (const auto &[uri, type] : {
                 std::pair{"/", "text/html; charset=utf-8"},
                 std::pair{"/style.css", "text/css; charset=utf-8"},
                 std::pair{"/app.js", "application/javascript; charset=utf-8"},
                 std::pair{"/help", "text/plain; charset=utf-8"}})
        {
            httpd_req_t request{uri};
            assert(serve(request) == ESP_OK);
            assert(request.secured && request.response_type == type && !request.response.empty());
            if (std::strcmp(uri, "/") == 0)
                assert(request.response.find("rel=\"icon\" type=\"image/svg+xml\" href=\"/favicon.svg\"") != std::string::npos);
        }
        httpd_req_t missing{"/missing"};
        assert(serve(missing) == ESP_OK && missing.status == "401 Unauthorized" && missing.response.empty());
        std::puts("PASS: WebUI serves both clock favicon URLs without a session and preserves other static assets");
    }

    void test_home_theme()
    {
        for (const bool dark : {false, true, true, false})
        {
            s_state.record.settings.dark = dark;
            httpd_req_t request{"/"};
            assert(serve(request) == ESP_OK);
            assert(request.secured && request.response_type == "text/html; charset=utf-8" && request.complete);
            if (dark)
            {
                const std::string opening = "<html data-theme=\"dark\" ";
                const auto root = request.response.find(opening);
                assert(root != std::string::npos);
                request.response.replace(root, opening.size(), "<html ");
            }
            assert(request.response == webui_html);
        }
        std::puts("PASS: WebUI serves the saved light or dark theme on fresh and repeated requests without a session");
    }
}

namespace webui_status_test
{
    void set_date_before_time(bool date_first)
    {
        if (date_first)
            webui::detail::s_display_format.fetch_and(static_cast<uint8_t>(~16u));
        else
            webui::detail::s_display_format.fetch_or(16);
    }

    void test_status()
    {
        const int64_t saved_now = mock_now;
        mock_now = 10000000;
        mock_timing.stratum = 16;
        mock_timing.holdover = false;
        auto status = webui_status();
        assert(!status.gnss_initially_synchronized && !status.pps_initially_disciplined);
        assert(status.utc_epoch == 0 && status.date_time[0] == '\0');
        s_webui_initial_gnss_sample_us = esp_timer_get_time() - 2000000;
        s_webui_initial_gnss_utc_epoch = mock_utc - 2;
        status = webui_status();
        assert(status.gnss_initially_synchronized && !status.pps_initially_disciplined);
        assert(!status.synchronized && status.utc_epoch == mock_utc && status.date_time[0] != '\0');
        assert(status.show_date_before_time && std::string(status.date_time) == "1800000000 12:34:56");
        set_date_before_time(false);
        const bool previous_lcd_enabled = lcdEnabled;
        for (const bool enabled : {false, true})
        {
            lcdEnabled = enabled;
            status = webui_status();
            assert(!status.show_date_before_time && std::string(status.date_time) == "12:34:56 1800000000");
        }
        lcdEnabled = previous_lcd_enabled;
        set_date_before_time(true);
        s_time_has_been_set = true;
        s_open_for_business_message_written = true;
        for (const auto &[stratum, holdover] : {std::pair{1, false}, std::pair{16, true}, std::pair{16, false}})
        {
            mock_timing.stratum = static_cast<uint8_t>(stratum);
            mock_timing.holdover = holdover;
            ++mock_utc;
            status = webui_status();
            assert(status.gnss_initially_synchronized && status.pps_initially_disciplined);
            assert(status.synchronized == (stratum == 1));
            assert(status.utc_epoch == mock_utc && status.date_time[0] != '\0');
        }
        mock_timing = {};
        mock_now = saved_now;
        std::puts("PASS: WebUI device time survives startup discipline, holdover and free run after initial GNSS synchronization");
    }
}

int main()
{
    // Keep completed PASS lines visible when a later assertion aborts.
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    using webui_access_test::current_status;
    webui::detail::s_request_mutex = xSemaphoreCreateMutexStatic(&mock_mutex_memory);
    webui::detail::s_startup_complete.store(true);
    webui::detail::s_collect_rate.store(true);
    webui::detail::s_last_rate.store(0);
    webui::detail::s_mqtt_ready.store(true);
    webui::detail::s_ote_ready.store(true);
    webui::detail::s_state.status = [] { return current_status; };
    std::strcpy(webui::detail::s_state.revision, "fixture-revision");
    // The retained self-signed identity is inspected before defaults are restored or an upload is reverted.
    std::memcpy(webui::detail::s_state.identity.certificate, fresh_certificate, sizeof(fresh_certificate));
    std::memcpy(webui::detail::s_state.identity.private_key, fresh_private_key, sizeof(fresh_private_key));
    // The former harness compiled this test with NTP and PTP L2 enabled and PTP L3 disabled.
    ntpServerEnabled = true;
    ptpL2ServerEnabled = true;
    ptpL3ServerEnabled = false;
    webui_status_test::test_status();
    webui_asset_test::test_assets();
    webui_asset_test::test_home_theme();
    webui_access_test::test_access();
    webui_access_test::test_key_responses();
    webui_access_test::test_draft_storage();
    webui_access_test::test_takeover();
    webui_access_test::test_password_authorization();
    webui_access_test::test_settings_updates();
    webui_access_test::test_assigned_addresses();
    webui_access_test::test_certificate_updates();
    webui_access_test::test_startup_access();
    webui_access_test::test_certificate_expiry();
    webui_access_test::test_history_samples();
    webui_access_test::test_history_minute_alignment();
    webui_access_test::test_satellite_live_response();
    webui_access_test::test_live_follower_snapshot();
    webui_access_test::test_live_timestamps();
    webui_access_test::test_ntp_request_rows();
    webui_access_test::test_external_switch();
    webui_access_test::test_saved_time_zone_at_boot();
    webui_access_test::test_boot_load_shedding_thresholds();
    using namespace webui;
    Settings defaults;
    const auto set_network = [](NetworkSettings &network, NetworkField field, const char *value)
    {
        return assign_network_value(network, static_cast<size_t>(field), value, std::strlen(value));
    };
    assert(set_network(defaults.network, NetworkField::host, "TimeServer"));
    constexpr char test_title[] = "Clock Fixture";
    assert(assign_device_text(defaults.device, lcd_title_field, test_title));
    Record stored{};
    stored.settings = defaults;
    stored.credential.salt[0] = 1;
    stored.credential.hash[0] = 2;
    assert(set_field(stored.settings, Field::enabled, 0));
    assert(set_field(stored.settings, Field::dark, 1));
    assert(set_field(stored.settings, Field::refresh_seconds, 60));
    assert(set_field(stored.settings, Field::ntp_count, 50));
    assert(set_field(stored.settings, Field::ntp_authentication_enabled, 1));
    assert(set_field(stored.settings, Field::ntp_authentication_required, 1));
    assert(set_network(stored.settings.network, NetworkField::host, "Clock-2"));
    auto encoded = encode(stored);

    const auto find_tlv = [](const EncodedRecord &record, uint8_t id)
    {
        for (size_t offset = header_size; offset + 2 <= record.size(); offset += 2 + record.bytes[offset + 1])
            if (record.bytes[offset] == id)
                return offset;
        return size_t{0};
    };
    const auto without_tlv = [&](EncodedRecord record, uint8_t id)
    {
        const size_t offset = find_tlv(record, id);
        assert(offset != 0);
        const size_t length = 2 + record.bytes[offset + 1];
        std::move(record.bytes.begin() + offset + length, record.bytes.begin() + record.size(), record.bytes.begin() + offset);
        record.length -= length;
        return record;
    };
    const auto append_tlv = [](EncodedRecord record, uint8_t id, uint8_t value)
    {
        record.bytes[record.length++] = id;
        record.bytes[record.length++] = 1;
        record.bytes[record.length++] = value;
        return record;
    };

    Record loaded{};
    assert(encoded.bytes[3] == 1);
    assert(decode(encoded.data(), encoded.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings == stored.settings && loaded.credential.hash == stored.credential.hash);
    // The published schema 1 layout: these IDs are on-flash values and must never be renumbered.
    std::vector<uint8_t> layout;
    constexpr std::pair<int, int> blocks[] = {{1, 19}, {32, 37}, {48, 54}, {64, 66}, {72, 109}, {136, 138}, {160, 164}};
    for (const auto [first, last] : blocks)
        for (int id = first; id <= last; ++id)
            layout.push_back(static_cast<uint8_t>(id));
    std::vector<uint8_t> written;
    for (size_t offset = header_size; offset < encoded.size(); offset += 2 + encoded.bytes[offset + 1])
        written.push_back(encoded.bytes[offset]);
    std::sort(written.begin(), written.end());
    assert(written == layout);
    // Existing stored fields remain required; newly added fields default when absent from legacy records.
    for (const auto id : stored_field_ids)
    {
        const auto missing = without_tlv(encoded, id);
        if (optional_legacy_field_id(id))
            assert(decode(missing.data(), missing.size(), defaults, loaded) == DecodeResult::ok);
        else
            assert(decode(missing.data(), missing.size(), defaults, loaded) == DecodeResult::corrupt);
    }
    auto legacy_peripherals = encoded;
    for (const uint8_t id : {uint8_t{107}, uint8_t{108}, uint8_t{109}})
        legacy_peripherals = without_tlv(legacy_peripherals, id);
    assert(decode(legacy_peripherals.data(), legacy_peripherals.size(), defaults, loaded) == DecodeResult::ok &&
           loaded.settings.timing.rgb_led_brightness_percent == defaults.timing.rgb_led_brightness_percent &&
           loaded.settings.timing.button_restart_hold_seconds == defaults.timing.button_restart_hold_seconds &&
           loaded.settings.timing.button_uptime_display_seconds == defaults.timing.button_uptime_display_seconds);
    auto centred_defaults = defaults;
    centred_defaults.lcd_centre_display = 1;
    const auto legacy_lcd = without_tlv(encoded, 17);
    assert(decode(legacy_lcd.data(), legacy_lcd.size(), centred_defaults, loaded) == DecodeResult::ok &&
           loaded.settings.lcd_centre_display == 1);
    assert(decode(encoded.data(), encoded.size(), centred_defaults, loaded) == DecodeResult::ok &&
           loaded.settings.lcd_centre_display == stored.settings.lcd_centre_display);
    const auto legacy_order = without_tlv(encoded, 18);
    assert(decode(legacy_order.data(), legacy_order.size(), defaults, loaded) == DecodeResult::ok &&
           loaded.settings.lcd_show_date_before_time);
    const auto time_first = append_tlv(legacy_order, 18, 0);
    assert(decode(time_first.data(), time_first.size(), defaults, loaded) == DecodeResult::ok &&
           !loaded.settings.lcd_show_date_before_time);
    const auto legacy_distance = without_tlv(encoded, static_cast<uint8_t>(Field::satellite_distance_unit));
    assert(decode(legacy_distance.data(), legacy_distance.size(), defaults, loaded) == DecodeResult::ok &&
           loaded.settings.satellite_distance_unit == distance_km);
    const auto bad_distance = append_tlv(legacy_distance, static_cast<uint8_t>(Field::satellite_distance_unit), 2);
    assert(decode(bad_distance.data(), bad_distance.size(), defaults, loaded) == DecodeResult::corrupt);
    const auto in_miles = append_tlv(legacy_distance, static_cast<uint8_t>(Field::satellite_distance_unit), distance_miles);
    assert(decode(in_miles.data(), in_miles.size(), defaults, loaded) == DecodeResult::ok &&
           loaded.settings.satellite_distance_unit == distance_miles &&
           !loaded.settings.differs_at_restart(stored.settings));
    // Build-only timing values are never stored.
    for (const auto &field : timing_fields)
        assert((field.tlv == 0) == (field.value == &TimingSettings::ntp_dispersion_ppm ||
                                    field.value == &TimingSettings::gnss_safeguard_seconds));
    assert(!set_field(loaded.settings, Field::ntp_authentication_enabled, 2));
    assert(!set_field(loaded.settings, Field::ntp_authentication_required, 2));
    auto invalid_policy = encoded;
    invalid_policy.bytes[find_tlv(invalid_policy, static_cast<uint8_t>(Field::ntp_authentication_enabled)) + 2] = 0;
    assert(decode(invalid_policy.data(), invalid_policy.size(), defaults, loaded) == DecodeResult::corrupt);
    auto history_record = stored;
    assert(!set_field(history_record.settings, Field::history_count, 0));
    assert(!set_field(history_record.settings, Field::history_count, 61));
    assert(set_field(history_record.settings, Field::history_count, 60));
    assert(!history_record.settings.differs_at_restart(stored.settings));
    const auto with_history = encode(history_record);
    assert(decode(with_history.data(), with_history.size(), defaults, loaded) == DecodeResult::ok &&
           loaded.settings.history_count == 60);
    auto numbered = stored;
    assert(!set_field(numbered.settings, Field::reference_numbers, 2));
    assert(set_field(numbered.settings, Field::reference_numbers, 1));
    assert(!numbered.settings.differs_at_restart(stored.settings));
    auto with_numbers = encode(numbered);
    assert(decode(with_numbers.data(), with_numbers.size(), defaults, loaded) == DecodeResult::ok &&
           loaded.settings.reference_numbers == 1);
    with_numbers.bytes[find_tlv(with_numbers, static_cast<uint8_t>(Field::reference_numbers)) + 2] = 2;
    assert(decode(with_numbers.data(), with_numbers.size(), defaults, loaded) == DecodeResult::corrupt);
    auto wrong_certificate_slot = encoded;
    wrong_certificate_slot.bytes[find_tlv(wrong_certificate_slot, static_cast<uint8_t>(Field::certificate_slot)) + 2] = 3;
    assert(decode(wrong_certificate_slot.data(), wrong_certificate_slot.size(), defaults, loaded) == DecodeResult::corrupt);
    assert(!set_field(loaded.settings, Field::enabled, 3));
    assert(!set_field(loaded.settings, Field::refresh_seconds, 0));
    assert(!set_field(loaded.settings, Field::refresh_seconds, 61));
    assert(!set_field(loaded.settings, Field::ntp_count, 51));
    assert(loaded.settings.refresh_seconds == 60 && loaded.settings.enabled == 0);

    // Other schemas, including records from 4.2 development builds (up to 18), are retained, not rewritten.
    for (const uint8_t version : {uint8_t{0}, uint8_t{2}, uint8_t{18}, uint8_t{255}})
    {
        auto other_schema = encoded;
        other_schema.bytes[3] = version;
        assert(decode(other_schema.data(), other_schema.size(), defaults, loaded) == DecodeResult::unsupported);
    }
    auto bad_signature = encoded;
    bad_signature.bytes[0] = 'X';
    assert(decode(bad_signature.data(), bad_signature.size(), defaults, loaded) == DecodeResult::corrupt);
    assert(decode(encoded.data(), encoded.size() - 1, defaults, loaded) == DecodeResult::corrupt);
    assert(decode(encoded.data(), header_size, defaults, loaded) == DecodeResult::corrupt);
    assert(loaded.settings.enabled == 0);

    // A later firmware may add IDs within schema 1; older firmware skips them.
    const auto extended = append_tlv(encoded, 200, 255);
    assert(decode(extended.data(), extended.size(), defaults, loaded) == DecodeResult::ok && loaded.settings == stored.settings);
    const auto repeated_unknown = append_tlv(extended, 200, 255);
    assert(decode(repeated_unknown.data(), repeated_unknown.size(), defaults, loaded) == DecodeResult::corrupt);
    const auto repeated = append_tlv(encoded, static_cast<uint8_t>(Field::enabled), 0);
    assert(decode(repeated.data(), repeated.size(), defaults, loaded) == DecodeResult::corrupt);
    std::puts("PASS: WebUI schema 1 records round-trip, require every field, skip unknown IDs and retain other schemas");

    Settings feature_defaults = defaults;
    feature_defaults.features = feature_lcd | feature_button;
    auto feature_record = stored;
    feature_record.settings.ntp_authentication_enabled = feature_defaults.ntp_authentication_enabled;
    feature_record.settings.ntp_authentication_required = feature_defaults.ntp_authentication_required;
    feature_record.settings.features = feature_mqtt | feature_mqtt_tf_card;
    feature_record.settings.rgb_led_module = 1;
    feature_record.settings.automatic_timeout_minutes = 0;
    const auto with_features = encode(feature_record);
    assert(decode(with_features.data(), with_features.size(), feature_defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings == feature_record.settings &&
           loaded.settings.differs_at_restart(feature_defaults));
    for (const uint8_t minutes : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{4}, uint8_t{61}})
    {
        auto selection = feature_record;
        selection.settings.automatic_timeout_minutes = minutes;
        const auto saved = encode(selection);
        assert(decode(saved.data(), saved.size(), feature_defaults, loaded) == DecodeResult::corrupt);
    }
    for (const uint8_t module : {uint8_t{0}, uint8_t{1}, uint8_t{2}, uint8_t{3}})
    {
        auto selection = feature_record;
        selection.settings.rgb_led_module = module;
        selection.settings.automatic_timeout_minutes = 60;
        const auto saved = encode(selection);
        assert(decode(saved.data(), saved.size(), feature_defaults, loaded) == DecodeResult::ok);
        assert(loaded.settings == selection.settings);
    }
    const auto features_value = find_tlv(with_features, features_id) + 2;
    for (const uint8_t high : {uint8_t{0x02}, uint8_t{0x80}})
    {
        auto unknown_feature = with_features;
        unknown_feature.bytes[features_value] = high;
        assert(decode(unknown_feature.data(), unknown_feature.size(), feature_defaults, loaded) == DecodeResult::corrupt);
    }
    const auto short_feature = append_tlv(without_tlv(with_features, features_id), features_id, 0);
    assert(decode(short_feature.data(), short_feature.size(), feature_defaults, loaded) == DecodeResult::corrupt);
    Settings feature_proposal = feature_defaults;
    feature_proposal.features = feature_ote;
    feature_proposal.ip_mode = 7;
    assert(validate_features(feature_proposal) != nullptr);
    feature_proposal.ip_mode = 0;
    feature_proposal.features = feature_lcd | feature_button;
    assert(validate_features(feature_proposal) == nullptr);
    std::puts("PASS: WebUI optional-feature selections persist and reject corruption and conflicts");

    Settings service_defaults = defaults;
    service_defaults.services = ntp_service | ptp_l2_service;
    assert(decode(encoded.data(), encoded.size(), service_defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.services == 0 && loaded.settings.differs_at_restart(service_defaults));
    Settings service_proposal = service_defaults;
    service_proposal.services = ptp_l3_service;
    assert(validate_services(service_proposal, service_defaults.services, true) != nullptr);
    service_proposal.services = ptp_l2_service;
    assert(validate_services(service_proposal, service_defaults.services, false) == nullptr);
    service_proposal.enabled = 0;
    assert(validate_services(service_proposal, service_defaults.services, false) != nullptr);
    assert(validate_services(service_proposal, service_defaults.services, true) == nullptr);
    service_proposal.ip_mode = 7;
    service_proposal.https_enabled = 0;
    assert(validate_services(service_proposal, service_defaults.services, false) == nullptr);
    service_proposal.services = ntp_service;
    assert(validate_services(service_proposal, service_defaults.services, false) != nullptr);
    service_proposal = service_defaults;
    service_proposal.services = 0;
    assert(!service_proposal.differs_at_restart(service_defaults));
    std::puts("PASS: WebUI service selections persist without restart and respect compiled and network availability");

    assert(decode(encoded.data(), encoded.size(), defaults, loaded) == DecodeResult::ok);
    Record peripheral = loaded;
    const Settings before_device_edits = loaded.settings;
    assert(assign_device_text(peripheral.settings.device, mqtt_topic_field, "time/clock-2"));
    assert(!assign_device_text(peripheral.settings.device, mqtt_topic_field, "time/#"));
    assert(!assign_device_text(peripheral.settings.device, lcd_title_field, "Eighteen chars 123"));
    assert(assign_device_text(peripheral.settings.device, lcd_title_field, "Lab Clock"));
    peripheral.settings.device.mqtt_port = 2883;
    peripheral.settings.device.mqtt_retain = false;
    const auto parse_ipv6 = [](std::string_view address)
    { return address == "2001:db8::1"; };
    assert(valid_mqtt_broker("192.0.2.10", parse_ipv6) && valid_mqtt_broker("[2001:db8::1]", parse_ipv6));
    assert(valid_mqtt_broker("test-broker.local.", parse_ipv6) && valid_mqtt_broker("", parse_ipv6));
    assert(!valid_mqtt_broker("192.0.2.999", parse_ipv6) && !valid_mqtt_broker("255.255.255.255", parse_ipv6));
    assert(!valid_mqtt_broker("bad.example:1883", parse_ipv6) && !valid_mqtt_broker("bad..example", parse_ipv6));
    assert(!valid_mqtt_broker("user@broker", parse_ipv6) && !valid_mqtt_broker("[]", parse_ipv6));
    const auto encoded_device = encode(peripheral);
    assert(decode(encoded_device.data(), encoded_device.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.device == peripheral.settings.device && !loaded.settings.differs_at_restart(before_device_edits));
    auto wrong_port = encoded_device;
    const auto port_value = find_tlv(wrong_port, mqtt_port_id) + 2;
    wrong_port.bytes[port_value] = 0;
    wrong_port.bytes[port_value + 1] = 0;
    assert(decode(wrong_port.data(), wrong_port.size(), defaults, loaded) == DecodeResult::corrupt);
    std::puts("PASS: WebUI MQTT and LCD settings validate input, persist, and apply without restart");

    Record ipv6_only = stored;
    ipv6_only.settings.ip_mode = 2;
    const auto encoded_ipv6 = encode(ipv6_only);
    assert(decode(encoded_ipv6.data(), encoded_ipv6.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.ip_mode == 2 && loaded.settings.differs_at_restart(stored.settings));
    assert(supported_ip_mode(2, 0, false) && supported_ip_mode(9, 0, false));
    assert(!supported_ip_mode(3, 0, false) && !supported_ip_mode(7, 0, false) && !supported_ip_mode(2, 1, true));
    assert(supported_ip_mode(7, 0, true));
    Settings l2_only = defaults;
    l2_only.ip_mode = 7;
    assert(validate_access(l2_only, false, false, false) != nullptr);
    l2_only.enabled = 0;
    l2_only.https_enabled = 0;
    assert(validate_access(l2_only, false, false, false) == nullptr);
    l2_only.http_enabled = 1;
    assert(validate_access(l2_only, false, false, false) != nullptr);
    auto invalid_ip_mode = encoded_ipv6;
    const size_t ip_mode_value = find_tlv(invalid_ip_mode, ip_mode_id) + 2;
    assert(invalid_ip_mode.bytes[ip_mode_value] == 2);
    invalid_ip_mode.bytes[ip_mode_value] = 3;
    assert(decode(invalid_ip_mode.data(), invalid_ip_mode.size(), defaults, loaded) == DecodeResult::corrupt);
    std::puts("PASS: WebUI stages enumerated IP preferences within compiled network options");

    Record ptp_tuned = stored;
    const auto set_timing = [&](const char *id, uint32_t value)
    {
        const auto field = std::find_if(timing_fields.begin(), timing_fields.end(), [&](const TimingField &field)
                                        { return std::strcmp(id, field.id) == 0; });
        assert(field != timing_fields.end());
        return set_timing_field(ptp_tuned.settings.timing, *field, value);
    };
    assert(!set_timing("PTP_L2_DOMAIN", 128) && set_timing("PTP_L2_DOMAIN", 127));
    assert(!set_timing("PTP_L3_UDP_LOG_SYNC_INTERVAL", 5) && set_timing("PTP_L3_UDP_LOG_SYNC_INTERVAL", 4));
    assert(!set_timing("PTP_L2_FOLLOWER_TIMEOUT_SECONDS", 0) && set_timing("PTP_L2_FOLLOWER_TIMEOUT_SECONDS", 3600));
    assert(!set_timing("PTP_L3_UDP_MASTER_SELECTION_ENABLED", 2) && set_timing("PTP_L3_UDP_MASTER_SELECTION_ENABLED", 1));
    assert(!set_timing("baudRateForUbloxNonCompliantGNSSReceiver", 0) &&
           set_timing("baudRateForUbloxNonCompliantGNSSReceiver", 57600));
    const auto encoded_ptp = encode(ptp_tuned);
    assert(decode(encoded_ptp.data(), encoded_ptp.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.timing == ptp_tuned.settings.timing && loaded.settings.differs_at_restart(stored.settings));
    std::puts("PASS: WebUI stages only bounded PTP/GNSS protocol settings");

    Record secret_tuned = stored;
    assert(assign_secret(secret_tuned.settings.secrets, SecretField::ote_password, "sample-bearer"));
    assert(!assign_secret(secret_tuned.settings.secrets, SecretField::ote_password, "trailing space "));
    assert(!assign_secret(secret_tuned.settings.secrets, SecretField::mqtt_password,
                          std::string(secret_value_limit + 1, 'a')));
    assert(std::strcmp(secret_tuned.settings.secrets.get(SecretField::ote_password), "sample-bearer") == 0);
    assert(assign_secret(secret_tuned.settings.secrets, SecretField::mqtt_password, "replacement sample"));
    assert(assign_secret(secret_tuned.settings.secrets, SecretField::ote_password, ""));
    const auto encoded_secret = encode(secret_tuned);
    assert(decode(encoded_secret.data(), encoded_secret.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.secrets == secret_tuned.settings.secrets &&
           loaded.settings.secrets.get(SecretField::ote_password)[0] == '\0');
    std::puts("PASS: WebUI secrets retain explicit removal and bound replacement inputs");

    NetworkSettings network = defaults.network;
    assert(validate_network(network) == nullptr);
    assert(set_network(network, NetworkField::ipv4, "192.0.2.10"));
    assert(validate_network(network) != nullptr);
    assert(set_network(network, NetworkField::gateway, "192.0.2.1"));
    assert(set_network(network, NetworkField::subnet, "255.255.255.0"));
    assert(set_network(network, NetworkField::primary_dns, "192.0.2.53"));
    assert(validate_network(network) == nullptr);
    assert(set_network(network, NetworkField::gateway, "198.51.100.1"));
    assert(validate_network(network) != nullptr);
    assert(set_network(network, NetworkField::gateway, "0.0.0.0"));
    assert(validate_network(network) == nullptr);
    assert(set_network(network, NetworkField::subnet, "255.0.255.0"));
    assert(validate_network(network) != nullptr);
    assert(set_network(network, NetworkField::subnet, "255.255.255.0"));
    assert(set_network(network, NetworkField::ipv4, "192.0.2.255"));
    assert(validate_network(network) != nullptr);
    assert(set_network(network, NetworkField::ipv4, ""));
    assert(validate_network(network) != nullptr);
    network = defaults.network;
    assert(set_network(network, NetworkField::mac, "01:00:5e:00:00:01"));
    assert(validate_network(network) != nullptr);
    assert(set_network(network, NetworkField::mac, "02:00:5e:00:00:01"));
    assert(validate_network(network) == nullptr);
    assert(set_network(network, NetworkField::host, "bad.local"));
    assert(validate_network(network) != nullptr);
    assert(!set_network(network, NetworkField::ipv4, "9999.9999.9999.1"));
    std::puts("PASS: WebUI validates complete static, DHCP, hostname and unicast MAC proposals");

    Record replacement = stored;
    replacement.settings.enabled = 1;
    replacement.settings.certificate_slot = 2;
    replacement.credential.hash[0] = 3;
    uint8_t active = 0;
    uint8_t persisted_active = 0;
    EncodedRecord slots[2]{encoded};
    const auto stage = [&](uint8_t slot, const EncodedRecord &next)
    {
        assert(slot != persisted_active);
        slots[slot] = next;
        return true;
    };
    const auto activate = [&](uint8_t slot)
    {
        persisted_active = slot;
        return true;
    };
    assert(commit_record(active, stored, replacement, [](uint8_t, const EncodedRecord &)
                         { return false; }, [](uint8_t)
                         { assert(false); return false; }) == CommitResult::stage_failed);
    assert(commit_record(active, stored, replacement, stage, [](uint8_t)
                         { return false; }) ==
           CommitResult::activation_failed);
    assert(active == 0 && persisted_active == 0 && stored.settings.enabled == 0 && stored.credential.hash[0] == 2);
    assert(decode(slots[persisted_active].data(), slots[persisted_active].size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings == stored.settings);
    assert(commit_record(active, stored, replacement, stage, activate) == CommitResult::ok);
    assert(active == 1 && persisted_active == 1);
    assert(decode(slots[persisted_active].data(), slots[persisted_active].size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.enabled == 1 && loaded.settings.certificate_slot == 2 && loaded.credential.hash[0] == 3);
    assert(slots[0] == encoded);
    std::puts("PASS: WebUI staged record activation retains the previous slot across failed writes");

    const Settings boot = loaded.settings;
    assert(set_field(loaded.settings, Field::dark, 0));
    assert(!loaded.settings.differs_at_restart(boot));
    assert(!set_field(loaded.settings, Field::display_24_hour, 2));
    assert(set_field(loaded.settings, Field::display_24_hour, 1));
    assert(!loaded.settings.differs_at_restart(boot) && boot.display_24_hour == 0);
    const auto pending_display = encode(loaded);
    assert(decode(pending_display.data(), pending_display.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.display_24_hour == 1 && !loaded.settings.differs_at_restart(boot));
    std::puts("PASS: WebUI display edits persist without requesting restart");

    Settings access = defaults;
    assert(validate_access(access, true, true, false) == nullptr);
    access.https_enabled = 0;
    assert(validate_access(access, false, false, false) != nullptr);
    access.enabled = 0;
    assert(validate_access(access, false, false, false) == nullptr);
    access.enabled = 1;
    access.http_enabled = 1;
    assert(validate_access(access, false, true, false) != nullptr);
    assert(validate_access(access, false, false, false) == nullptr);
    access.login_required = 0;
    assert(validate_access(access, false, false, false) != nullptr);
    access.http_bypass_confirmed = 1;
    assert(validate_access(access, false, false, false) == nullptr);
    assert(validate_access(access, true, false, false) != nullptr);
    assert(access.differs_at_restart(defaults));
    std::puts("PASS: WebUI transport policy rejects no transport, port collision and unconfirmed HTTP bypass");

    const std::string fixture(32, 'f');
    const std::string other(32, 'g');
    KeySettings keys;
    assert(keys.ntp.add(17, fixture));
    assert(keys.ptp.add(UINT32_MAX, other));
    assert(!keys.ntp.add(17, other));
    assert(validate_keys(keys, false, false) != nullptr);
    keys.ptp_active = UINT32_MAX;
    assert(validate_keys(keys, true, true) == nullptr);
    KeyRing proposal;
    assert(replace_keys("17:,65535:" + other, keys.ntp, proposal, UINT16_MAX));
    assert(proposal.count == 2 && std::string_view(proposal.find(17)->key_value) == fixture);
    assert(!replace_keys("17:,17:" + other, keys.ntp, proposal, UINT16_MAX));
    assert(!replace_keys("18:", keys.ntp, proposal, UINT16_MAX));
    assert(!replace_keys("18@17:", keys.ntp, proposal, UINT32_MAX));
    assert(replace_keys("18@17:", keys.ntp, proposal, UINT16_MAX, true) &&
           proposal.find(18) != nullptr && std::string_view(proposal.find(18)->key_value) == fixture);
    assert(!replace_keys("18@19:", keys.ntp, proposal, UINT16_MAX, true));
    assert(!replace_keys("18@17:" + other, keys.ntp, proposal, UINT16_MAX, true));
    assert(!replace_keys("17:********", keys.ntp, proposal, UINT16_MAX));
    assert(!replace_keys("65536:" + other, keys.ntp, proposal, UINT16_MAX));
    assert(!replace_keys("17:,", keys.ntp, proposal, UINT16_MAX));
    assert(replace_keys("", keys.ntp, proposal, UINT16_MAX) && proposal.count == 0);
    Record keyed = stored;
    keyed.settings.keys = keys;
    auto encoded_keys = encode(keyed);
    assert(decode(encoded_keys.data(), encoded_keys.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.keys == keys && !loaded.settings.differs_at_restart(stored.settings));
    encoded_keys.bytes[find_tlv(encoded_keys, ntp_ring_id) + 2 + 4] = '*';
    assert(decode(encoded_keys.data(), encoded_keys.size(), defaults, loaded) == DecodeResult::corrupt);
    std::puts("PASS: WebUI keys round-trip, retain without disclosure, and reject malformed rings and active IDs");

    Record tuned = stored;
    assert(!set_timing_field(tuned.settings.timing, timing_fields[0], ntp_holdover_limit_us + 1));
    assert(set_timing_field(tuned.settings.timing, timing_fields[0], ntp_holdover_limit_us));
    assert(!set_timing_field(tuned.settings.timing, timing_fields[2], ptp_l2_holdover_limit_us + 1));
    assert(set_timing_field(tuned.settings.timing, timing_fields[2], ptp_l2_holdover_limit_us));
    assert(!set_timing_field(tuned.settings.timing, timing_fields[3], ntp_holdover_limit_us + 1));
    assert(set_timing_field(tuned.settings.timing, timing_fields[3], ntp_holdover_limit_us));
    assert(!set_timing_field(tuned.settings.timing, timing_fields[1], max_dispersion_ppm + 1));
    assert(!set_timing_field(tuned.settings.timing, timing_fields[1], 0));
    assert(!set_timing_field(tuned.settings.timing, timing_fields[4], 0));
    assert(set_timing_field(tuned.settings.timing, timing_fields[4], 11));
    tuned.settings.timing.ntp_dispersion_ppm = 350;
    const auto encoded_timing = encode(tuned);
    assert(decode(encoded_timing.data(), encoded_timing.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.timing.ntp_dispersion_ppm == defaults.timing.ntp_dispersion_ppm);
    tuned.settings.timing.ntp_dispersion_ppm = defaults.timing.ntp_dispersion_ppm;
    assert(loaded.settings.timing == tuned.settings.timing && !loaded.settings.differs_at_restart(stored.settings));
    const auto safeguard = std::find_if(timing_fields.begin(), timing_fields.end(), [](const TimingField &field)
                                        { return field.value == &TimingSettings::gnss_safeguard_seconds; });
    assert(safeguard != timing_fields.end() && !live_timing_field(*safeguard));
    assert(set_timing_field(tuned.settings.timing, *safeguard, defaults.timing.gnss_safeguard_seconds + 1));
    const auto encoded_safeguard = encode(tuned);
    assert(decode(encoded_safeguard.data(), encoded_safeguard.size(), defaults, loaded) == DecodeResult::ok);
    assert(loaded.settings.timing.gnss_safeguard_seconds == defaults.timing.gnss_safeguard_seconds);
    tuned.settings.timing.gnss_safeguard_seconds = defaults.timing.gnss_safeguard_seconds;
    tuned.settings.timing.gnss_refresh_minutes = 61;
    const auto out_of_range_refresh = encode(tuned);
    assert(decode(out_of_range_refresh.data(), out_of_range_refresh.size(), defaults, loaded) == DecodeResult::corrupt);
    tuned.settings.timing.gnss_refresh_minutes = defaults.timing.gnss_refresh_minutes;
    std::puts("PASS: WebUI preserves validated timer bounds and restart semantics");

    char body[max_certificate_body + 1]{};
    CertificateRequest request;
    const auto parse_certificate = [&](const std::string &bytes)
    {
        assert(bytes.size() <= sizeof(body));
        std::memcpy(body, bytes.data(), bytes.size());
        return parse_certificate_request(body, bytes.size(), request);
    };
    const std::string revision(32, 'f');
    const std::string password = "fixture-password";
    const std::string upload = revision + "\nupload\n" + password + "\n";
    const std::string revert = revision + "\nrevert\n" + password + "\n";
    assert(parse_certificate(upload + "4\ncrt\nkey\r\n"));
    assert(request.chain == "crt\n" && request.key == "key\r\n" && !request.revert);
    assert(parse_certificate(upload + "4095\n" + std::string(4095, 'c') + std::string(767, 'k')));
    assert(request.chain.size() == 4095 && request.key.size() == 767);
    assert(!parse_certificate(upload + "4096\n" + std::string(4096, 'c') + "k"));
    assert(!parse_certificate(upload + "1\nc" + std::string(768, 'k')));
    assert(!parse_certificate(upload + "3\ncrt"));
    assert(!parse_certificate(upload + "-1\nck"));
    assert(!parse_certificate(upload + "1\nc" + std::string("\0key", 4)));
    assert(!parse_certificate(revert + "unexpected"));
    assert(parse_certificate(revert) && request.revert && !request.reset && request.chain.empty() && request.key.empty());
    const std::string reset = revision + "\nreset\n" + password + "\n";
    assert(!parse_certificate(reset + "unexpected"));
    assert(parse_certificate(reset) && request.reset && !request.revert && request.chain.empty() && request.key.empty());
    assert(!parse_certificate(revision + "\nregenerate\n" + password + "\n"));
    std::puts("PASS: WebUI certificate requests enforce exact bundle framing, size bounds and clean revert or reset");

    Recent<int, 50> history;
    for (int i = 0; i < 53; ++i)
        history.push(i);
    assert(history.size() == 50 && history.newest(0) == 52 && history.newest(49) == 3);
    history.clear();
    assert(history.size() == 0);
    history.push(100);
    assert(history.size() == 1 && history.newest(0) == 100);

    ptp::FollowerTable<2> followers(10);
    const uint8_t first[10]{1};
    const uint8_t second[10]{2};
    const uint8_t mac[6]{3};
    const uint8_t source_ip[16]{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    assert(followers.observe(0, first, 1, mac));
    assert(followers.observe(0, second, 2, mac, 2, 20, 2, source_ip, sizeof(source_ip)));
    ptp::ActiveFollower out[2]{};
    assert(followers.copy_active(2, out, 1) == 1);
    assert(out[0].identity[0] == 1 && out[0].transport == 0 && out[0].mac[0] == 3);
    assert(out[0].source_ip_length == 0);
    assert(followers.copy_active(11, out, 2) == 1);
    assert(out[0].identity[0] == 2 && out[0].transport == 2 && out[0].last_seen_us == 2);
    assert(out[0].source_ip_length == sizeof(source_ip) &&
           memcmp(out[0].source_ip, source_ip, sizeof(source_ip)) == 0);
    assert(followers.copy_active(22, out, 2) == 0);
    assert(followers.snapshot_and_reset(11).current == 1);
    std::puts("PASS: WebUI recent ring keeps the newest bounded entries and follower snapshots do not mutate tracking");
}

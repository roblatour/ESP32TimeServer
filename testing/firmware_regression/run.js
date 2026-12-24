// Run from a Visual Studio x64 Native Tools prompt: node run.js <output-directory>
const fs = require("node:fs");
const path = require("node:path");
const { spawnSync } = require("node:child_process");
const crypto = require("node:crypto");

const root = path.resolve(__dirname, "..", "..");
const output = process.argv[2];
if (!output) throw new Error("Supply an output directory outside the source tree");
const out = path.resolve(output);
fs.mkdirSync(out, { recursive: true });

function runWebUiTests() {
  run(process.execPath, [path.join(__dirname, "webui_actions_test.js")]);
  run(process.execPath, [path.join(__dirname, "webui_satellites_test.js")]);
  write("webui_status_under_test.h", [
    "static void populate_webui_satellite_details(webui::Status &) {}",
    fn("static void webui_format_date_time("),
    fn("static webui::Status webui_status()"),
  ].join("\n"));
  const webuiDir = path.join(root, "main", "custom", "webui");
  const webui = fs.readFileSync(path.join(webuiDir, "webui.cpp"), "utf8").replace(/\r\n/g, "\n");
  write("webui_assets_under_test.h", [
    ...[["webui_html", "index.html"], ["webui_css", "style.css"],
    ["webui_js", "app.js"], ["webui_favicon", "favicon.svg"]].map(([symbol, file]) =>
      `const char ${symbol}[] = ${JSON.stringify(fs.readFileSync(path.join(webuiDir, file), "utf8"))};`),
    'const char webui_help[] = "offline help";',
    sourceFunction(webui, "esp_err_t home_response("),
    "esp_err_t serve_asset(httpd_req_t *request) { const auto uri = request->uri;",
    sourceSection(webui, "if (request->method == HTTP_GET && (std::strcmp(uri", "Session *session = get_session("),
    "return ESP_FAIL; }"
  ].join("\n"));
  const identity = fs.readFileSync(path.join(webuiDir, "identity.h"), "utf8").replace(/\r\n/g, "\n");
  write("webui_access_under_test.h", [
    "using namespace webui;",
    sourceSection(webui, "constexpr char content_type[]", "struct NtpRequest"),
    "struct { bool ntp_authentication_required = false, ptp_l2_authentication_required = false; } firmware_time_defaults;",
    "constexpr unsigned PreferIPvX = 4;",
    sourceSection(webui, "constexpr uint8_t compiled_services", "constexpr const char *compiled_secrets"),
    sourceSection(webui, "struct NtpRequest\n", "struct State\n"),
    "Recent<NtpRequest, 50> s_recent_requests;",
    sourceSection(identity, "struct Identity\n", "esp_err_t generate_identity("),
    sourceSection(webui, "constexpr const char *settings_keys[]", "constexpr const char *certificate_keys[]"),
    sourceSection(webui, "constexpr const char *certificate_keys[]", "constexpr int64_t second"),
    "struct AccessState { Session sessions[1]{}; Takeover takeover{}; char replaced[65]{};",
    "Transport replaced_transport = Transport::https; unsigned failed_logins = 0; int64_t next_login = 0;",
    "int64_t authorize_until = 0; char authorize_code[25]{};",
    "Record record{}; Settings defaults{}, boot_settings{}; const char *revision = \"fixture-revision\"; int external_switch_gpio = -1;",
    "uint8_t active_slot = no_active_slot; bool fresh = false, record_rewrite_pending = false;",
    "Identity identity{}; UploadedIdentity uploaded{}; bool identity_pending = false, certificate_ready = false;",
    "std::atomic<bool> storage_fault{false}; esp_netif_t *(*ready_ethernet)() = nullptr;",
    "webui::Status current_status{}; webui::Status status() { return current_status; }",
    "std::time_t (*utc_now)() = nullptr;",
    "void (*format_date_time)(std::time_t, char *, size_t, bool) = nullptr;",
    "size_t (*followers)(int64_t &, ptp::ActiveFollower *, size_t) = nullptr;",
    "std::array<ptp::ActiveFollower, 3> follower_scratch{};",
    "Recent<HistorySample, max_history_count> history;",
    "std::atomic<int64_t> reboot_at{0}; std::atomic<bool> reload_certificate{false}, stopping{false};",
    "std::atomic<Identity *> staged_identity{nullptr};",
    "const char *restart_reason = nullptr; void (*controlled_restart)(const char *) = nullptr; };",
    "static AccessState s_state;",
    "static unsigned commits = 0;",
    "static Record persisted_record;",
    "static bool commit_ok = true, identity_valid = true, stage_ok = true;",
    "static std::string staged_slot;",
    "static UploadedIdentity staged_identity;",
    "bool commit(const Record &record) {",
    "  if (!commit_ok) return false;",
    "  ++commits; persisted_record = s_state.record = record; s_state.revision = \"updated-revision\"; return true;",
    "}",
    "bool provision_password(Record &record) { record.credential.bootstrap = 1; return commit(record); }",
    "bool make_credential(const char *password, bool bootstrap, Credential &credential) {",
    "  credential.salt.fill(1); credential.hash.fill(0); credential.bootstrap = bootstrap;",
    "  std::memcpy(credential.hash.data(), password, std::min(std::strlen(password), credential.hash.size())); return true;",
    "}",
    "bool verify_password(const char *password) {",
    "  ++password_checks;",
    "  if (!mock_use_credential) return mock_password_ok;",
    "  if (!password || std::strlen(password) < min_password_length || std::strlen(password) > max_password_length) return false;",
    "  Credential candidate; make_credential(password, false, candidate);",
    "  return candidate.hash == s_state.record.credential.hash;",
    "}",
    "static CertificatePeriod identity_period = CertificatePeriod::valid;",
    "esp_err_t inspect_identity(std::span<const uint8_t>, std::span<const uint8_t>, int64_t, CertificateInfo &info, CertificatePeriod *period = nullptr) {",
    "  if (!identity_valid) return ESP_ERR_INVALID_SIZE;",
    "  if (period != nullptr) *period = identity_period;",
    "  if (identity_period == CertificatePeriod::valid) return ESP_OK;",
    "  std::snprintf(info.valid_from, sizeof(info.valid_from), \"2027-01-01 UTC\");",
    "  std::snprintf(info.valid_until, sizeof(info.valid_until), \"2028-01-01 UTC\"); return ESP_ERR_INVALID_STATE;",
    "}",
    "esp_err_t write_blob(const char *slot, const void *value, size_t size) {",
    "  assert(size == sizeof(staged_identity));",
    "  if (!stage_ok) return ESP_ERR_INVALID_SIZE;",
    "  staged_slot = slot; std::memcpy(&staged_identity, value, size); return ESP_OK;",
    "}",
    "static std::string stored_drafts[2];",
    "static unsigned draft_erasures = 0, secret_draft_erasures = 0;",
    "static esp_err_t draft_store_result = ESP_OK;",
    "esp_err_t read_drafts(size_t index, char *value, size_t &size) {",
    "  if (stored_drafts[index].size() > size) return ESP_ERR_INVALID_SIZE;",
    "  size = stored_drafts[index].size(); std::memcpy(value, stored_drafts[index].data(), size); return ESP_OK;",
    "}",
    "esp_err_t store_drafts(size_t index, const char *value) {",
    "  if (draft_store_result != ESP_OK) return draft_store_result;",
    "  stored_drafts[index] = value; return ESP_OK;",
    "}",
    "void erase_drafts(bool secret) {",
    "  ++draft_erasures; stored_drafts[0].clear();",
    "  if (secret) { ++secret_draft_erasures; stored_drafts[1].clear(); }",
    "}",
    "bool valid_mqtt_broker(std::string_view value) { return webui::valid_mqtt_broker(value, [](std::string_view) { return false; }); }",
    sourceFunction(webui, "const char *service_problem("),
    sourceSection(webui, "const char *key_problem(", "template <size_t N>"),
    sourceFunction(webui, "void invalidate_sessions("),
    sourceSection(webui, "struct Listeners\n", "void serial_command("),
    sourceSection(webui, "class ExternalSwitch\n", "esp_netif_t *wanted_webui_ethernet("),
    ...["const char *cookie_name(", "bool read_cookie_token(", "bool session_expired(", "Session *get_session(",
      "Session &new_session(", "void set_session_cookie(",
      "esp_err_t session_response(", "esp_err_t logout(", "Session *active_session(", "bool handoff_target(",
      "void replace_session(", "bool replaced_session(", "bool session_check(", "esp_err_t start_session(",
      "bool same_origin(", "bool valid_csrf(", "const char *login_cookie_name(", "bool valid_login_csrf(",
      "esp_err_t login_challenge_response(", "esp_err_t offer_takeover(", "esp_err_t sign_in(",
      "esp_err_t continue_takeover(",
      "bool check_password_with_throttle(",
      "int hex_digit(", "bool decode_form_value("].map(name => sourceFunction(webui, name)),
    sourceSection(webui, "struct Form\n", "static_assert(std::size(editable)"),
    sourceFunction(webui, "bool authorize_sensitive("),
    sourceFunction(webui, "esp_err_t change_password("),
    sourceSection(webui, "struct CertificateBody\n", "bool check_password_with_throttle("),
    "std::atomic<bool> s_startup_complete{true};",
    "static bool save_identity_ok = true; static unsigned identity_saves = 0;",
    "bool save_builtin_identity(Identity &fresh) {",
    "  if (!save_identity_ok || s_state.status().utc_epoch == 0) return false;",
    "  ++identity_saves; std::memcpy(fresh.certificate, \"fresh\", sizeof(\"fresh\")); return true;",
    "}",
    sourceFunction(webui, "void discard_identity("),
    sourceFunction(webui, "esp_err_t reset_self_signed_certificate("),
    sourceFunction(webui, "esp_err_t change_certificate("),
    sourceSection(webui, "class JsonBuffer\n", "void field_header("),
    sourceFunction(webui, "void field_header("),
    sourceFunction(webui, "void field_text("),
    sourceFunction(webui, "esp_err_t assigned_addresses_response("),
    `using webui::KeyRing; using webui::parse_key_id; using webui::key_size;`,
    sourceSection(webui, "const auto copy_keys = []", "const bool ntp_valid"),
    sourceFunction(webui, "void key_ring_fields("),
    "using webui::Status;",
    "std::atomic<uint32_t> s_history_ntp_requests{0};",
    sourceSection(webui, "struct RequestLock\n", "std::atomic<bool> s_collect_rate"),
    "bool load_certificate() { return identity_valid; }",
    "void random_hex(const char *&revision) { revision = \"updated-revision\"; }",
    "constexpr int PSA_SUCCESS = 0;",
    "int psa_crypto_init() { return PSA_SUCCESS; }",
    "esp_err_t read_blob(const char *key, void *data, size_t &size) {",
    "  if (std::strcmp(key, settings_selector) == 0) {",
    "    assert(size == sizeof(uint8_t)); *static_cast<uint8_t *>(data) = 0; return ESP_OK;",
    "  }",
    "  if (std::strcmp(key, identity_key) == 0) return ESP_ERR_NVS_NOT_FOUND;",
    "  assert(std::strcmp(key, settings_keys[0]) == 0);",
    "  const auto encoded = encode(persisted_record);",
    "  assert(encoded.size() <= size); size = encoded.size(); std::memcpy(data, encoded.data(), size); return ESP_OK;",
    "}",
    "bool apply_live_display(const Settings &);",
    "void apply_live_mqtt(const Settings &);",
    "void apply_live_ote(const Settings &);",
    sourceFunction(webui, "bool read_boot_settings("),
    sourceFunction(webui, "bool initialize()"),
    sourceFunction(webui, "bool create_builtin_identity("),
    sourceFunction(webui, "esp_netif_t *wanted_webui_ethernet("),
    sourceFunction(webui, "void record_history_sample("),
    sourceFunction(webui, "bool history_sample_due("),
    sourceFunction(webui, "void sample_history_if_due("),
    sourceFunction(webui, "void history_fields("),
    sourceFunction(webui, "void apply_live_timing("),
    "int s_mqtt_settings_mux = 0, s_timezone_mutex = 1, s_lcd_title_mux = 2;",
    "MqttSettings s_mqtt_settings; std::atomic<uint16_t> s_live_features{0}; std::atomic<uint8_t> s_display_format{0}; std::atomic<bool> s_mqtt_ready{true};",
    sourceFunction(fs.readFileSync(path.join(webuiDir, "identity.cpp"), "utf8").replace(/\r\n/g, "\n"), "void encode_hex("),
    sourceFunction(webui, "esp_err_t send_followers("),
    "ptp::FollowerTable<3> s_ptp_followers(second);",
    "int s_ptp_followers_mux = 4;",
    fn("static size_t webui_followers("),
    "std::atomic<int64_t> s_live_action_until_us{0};",
    sourceFunction(webui, "esp_err_t live_response("),
    sourceFunction(webui, "void note_ntp_client(int family,"),
    "int s_ote_settings_mux = 3; OteSettings s_ote_settings; std::atomic<bool> s_ote_ready{true};",
    "std::array<char, 18> s_lcd_title{}; constexpr char lcdTopLineTitle[] = \"ESP32 Time Server\";",
    sourceSection(webui, "decltype(Settings::time_zone) s_applied_time_zone", "bool apply_live_display("),
    sourceFunction(webui, "bool apply_live_display("),
    sourceFunction(webui, "void copy_lcd_title("),
    sourceFunction(webui, "bool effective_lcd_centre_display("),
    sourceFunction(webui, "bool effective_show_date_before_time("),
    sourceFunction(webui, "bool local_time("),
    sourceFunction(webui, "DisplayFormat effective_display_format("),
    sourceFunction(webui, "void apply_live_mqtt("),
    sourceFunction(webui, "void apply_live_ote("),
    sourceFunction(webui, "void ote_settings_snapshot("),
    sourceFunction(webui, "esp_err_t update_settings("),
    sourceFunction(webui, "esp_err_t reveal_key("),
    sourceFunction(webui, "esp_err_t drafts_response("),
    sourceFunction(webui, "esp_err_t save_drafts("),
    sourceFunction(webui, "void restart_if_due("),
  ].join("\n"));
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++20", `/I${out}`,
    "/DNTP_SERVER_ENABLED=1", "/DPTP_L2_SERVER_ENABLED=1",
    path.join(__dirname, "webui_test.cpp"), "/Fewebui-tests.exe"]);
  run(path.join(out, "webui-tests.exe"), []);
}

const source = fs.readFileSync(path.join(root, "main", "main.cpp"), "utf8").replace(/\r\n/g, "\n");
function sourceSection(text, start, end) {
  const a = text.indexOf(start);
  const b = text.indexOf(end, a);
  if (a < 0 || b <= a) throw new Error(`Source section not found: ${start}`);
  return text.slice(a, b);
}
function sourceFunction(text, signature) {
  const start = text.indexOf(signature);
  if (start < 0) throw new Error(`Source function not found: ${signature}`);
  const indent = text.slice(text.lastIndexOf("\n", start) + 1, start);
  const end = `\n${indent}}\n`;
  return sourceSection(text, signature, end) + end;
}
function section(start, end) {
  return sourceSection(source, start, end);
}
function fn(signature) {
  return sourceFunction(source, signature);
}
// Firmware time-service settings are runtime variables. Test variants still select them with the former macro names,
// which now only provide the initial values of those variables.
const runtimeSettings = [
  ["uint32_t", "baudRateForUbloxNonCompliantGNSSReceiver", "GNSS_NMEA_BAUD", "115200"],
  ["uint8_t", "rgbLedModule", "RGB_LED_MODULE", "0"],
  ["std::atomic<bool>", "ntpServerEnabled", "NTP_SERVER_ENABLED", "true"],
  ["std::atomic<bool>", "ptpL2ServerEnabled", "PTP_L2_SERVER_ENABLED", "false"],
  ["std::atomic<bool>", "ptpL3ServerEnabled", "PTP_L3_SERVER_ENABLED", "false"],
  ["std::atomic<bool>", "ntpAuthenticationEnabled", "NTP_AUTHENTICATION_ENABLED", "true"],
  ["std::atomic<bool>", "ntpAuthenticationRequired", "NTP_AUTHENTICATION_REQUIRED", "false"],
  ["std::atomic<int>", "ptpL2Domain", "PTP_L2_DOMAIN", "0"],
  ["std::atomic<int>", "ptpL2LogSyncInterval", "PTP_L2_LOG_SYNC_INTERVAL", "0"],
  ["std::atomic<int>", "ptpL2LogAnnounceInterval", "PTP_L2_LOG_ANNOUNCE_INTERVAL", "1"],
  ["std::atomic<int>", "ptpL2Priority1", "PTP_L2_PRIORITY1", "128"],
  ["std::atomic<int>", "ptpL2Priority2", "PTP_L2_PRIORITY2", "128"],
  ["std::atomic<int>", "ptpL2FollowerTimeoutSeconds", "PTP_L2_FOLLOWER_TIMEOUT_SECONDS", "30"],
  ["std::atomic<int>", "ptpL2ForeignAnnounceTimeoutSeconds", "PTP_L2_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS", "10"],
  ["std::atomic<bool>", "ptpL2MasterSelectionEnabled", "PTP_L2_MASTER_SELECTION_ENABLED", "true"],
  ["std::atomic<bool>", "ptpL2AuthenticationEnabled", "PTP_L2_AUTHENTICATION_ENABLED", "true"],
  ["std::atomic<bool>", "ptpL2AuthenticationRequired", "PTP_L2_AUTHENTICATION_REQUIRED", "false"],
  ["std::atomic<int>", "ptpL2AuthenticationSpp", "PTP_L2_AUTHENTICATION_SPP", "1"],
  ["uint32_t", "ptpL2AuthenticationActiveKeyId", "PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID", "1"],
  ["std::atomic<int>", "ptpL3UdpDomain", "PTP_L3_UDP_DOMAIN", "0"],
  ["std::atomic<int>", "ptpL3UdpLogSyncInterval", "PTP_L3_UDP_LOG_SYNC_INTERVAL", "0"],
  ["std::atomic<int>", "ptpL3UdpLogAnnounceInterval", "PTP_L3_UDP_LOG_ANNOUNCE_INTERVAL", "1"],
  ["std::atomic<int>", "ptpL3UdpPriority1", "PTP_L3_UDP_PRIORITY1", "128"],
  ["std::atomic<int>", "ptpL3UdpPriority2", "PTP_L3_UDP_PRIORITY2", "128"],
  ["std::atomic<int>", "ptpL3UdpFollowerTimeoutSeconds", "PTP_L3_UDP_FOLLOWER_TIMEOUT_SECONDS", "30"],
  ["std::atomic<int>", "ptpL3UdpForeignAnnounceTimeoutSeconds", "PTP_L3_UDP_FOREIGN_ANNOUNCE_TIMEOUT_SECONDS", "10"],
  ["std::atomic<bool>", "ptpL3UdpMasterSelectionEnabled", "PTP_L3_UDP_MASTER_SELECTION_ENABLED", "true"],
  ["std::atomic<int64_t>", "ntpHoldoverDurationUs", "NTP_HOLDOVER_DURATION_US", "180LL * 1000000LL"],
  ["std::atomic<int64_t>", "ptpL2HoldoverDurationUs", "PTP_L2_HOLDOVER_DURATION_US", "180LL * 1000000LL"],
  ["std::atomic<int64_t>", "ptpL3UdpHoldoverDurationUs", "PTP_L3_UDP_HOLDOVER_DURATION_US", "180LL * 1000000LL"],
  ["std::atomic<uint32_t>", "ntpHoldoverDispersionPpm", "NTP_HOLDOVER_DISPERSION_PPM", "200"],
  ["std::atomic<uint32_t>", "periodicGNSSRefreshEveryThisNumberOfMinutes", "GNSS_REFRESH_MINUTES", "5"],
  ["std::atomic<uint32_t>", "webuiRgbLedBrightnessPercent", "RGB_LED_BRIGHTNESS_PERCENT", "55"],
  ["std::atomic<uint32_t>", "webuiButtonRestartHoldSeconds", "BUTTON_RESTART_HOLD_SECONDS", "10"],
  ["std::atomic<uint32_t>", "webuiButtonUptimeDisplaySeconds", "BUTTON_UPTIME_DISPLAY_SECONDS", "10"],
  ...runtimeFeatures().map(([name, macro, value], index) => [index < 5 ? "std::atomic<bool>" : "bool", name, macro, value]),
];
// Optional features are runtime variables too, with the firmware header defaults; a test selects one by defining the former macro name.
function runtimeFeatures() {
  return [
    ["mqttEnabled", "MQTT_ENABLED", "false"],
    ["mqttClientReportingEnabled", "MQTT_CLIENT_REPORTING_ENABLED", "true"],
    ["mqttMemoryReportingEnabled", "MQTT_MEMORY_REPORTING_ENABLED", "true"],
    ["mqttHistoricalReportingEnabled", "MQTT_HISTORICAL_REPORTING_ENABLED", "true"],
    ["mqttDistinguishAuthenticatedReportingEnabled", "MQTT_DISTINGUISH_AUTHENTICATED_REPORTING_ENABLED", "true"],
    ["mqttUseTFCard", "MQTT_USE_TF_CARD", "true"],
    ["oteUpdatesEnabled", "OTE_UPDATES_ENABLED", "true"],
    ["lcdEnabled", "LIQUID_CRYSTAL_DISPLAY_ENABLED", "true"],
    ["uptimeRestartButtonEnabled", "UPTIME_RESTART_BUTTON_ENABLED", "true"],
  ];
}
const runtimeCapacities = [
  ["ptpL2RequestQueueDepth", "PTP_L2_REQUEST_QUEUE_DEPTH", "8"],
  ["ptpL2FollowerCapacity", "PTP_L2_FOLLOWER_CAPACITY", "32"],
  ["ptpL2ForeignMasterCapacity", "PTP_L2_FOREIGN_MASTER_CAPACITY", "8"],
  ["ptpL3UdpRequestQueueDepth", "PTP_L3_UDP_REQUEST_QUEUE_DEPTH", "8"],
  ["ptpL3UdpFollowerCapacity", "PTP_L3_UDP_FOLLOWER_CAPACITY", "32"],
  ["ptpL3UdpForeignMasterCapacity", "PTP_L3_UDP_FOREIGN_MASTER_CAPACITY", "8"],
];
const runtimeSettingsFixture = ["#pragma once", "#include <cstddef>", "#include <cstdint>", "#include <atomic>",
  "#ifndef TEST_RUNTIME_SETTINGS_DEFINED", "#define TEST_RUNTIME_SETTINGS_DEFINED",
  ...runtimeSettings.map(([type, name, macro, value]) =>
    `#ifdef ${macro}\ninline ${type} ${name} = static_cast<${type}>(${macro});\n#else\ninline ${type} ${name} = ${value};\n#endif`),
  "#endif",
  "#ifdef UBLOX_COMPLIANT_GNSS_RECEIVER_ENABLED",
  "static constexpr bool ubloxCompliantGnssReceiverEnabled = UBLOX_COMPLIANT_GNSS_RECEIVER_ENABLED != 0;",
  "#else",
  "static constexpr bool ubloxCompliantGnssReceiverEnabled = true;",
  "#endif",
  "#ifndef TEST_RUNTIME_CAPACITIES_DEFINED", "#define TEST_RUNTIME_CAPACITIES_DEFINED",
  ...runtimeCapacities.map(([name, macro, value]) =>
    `#ifdef ${macro}\nstatic constexpr size_t ${name} = ${macro};\n#else\nstatic constexpr size_t ${name} = ${value};\n#endif`),
  "#endif", ""].join("\n");
const webUiStubFields = {
  host: "HostName", mac: "MACAddress", ipv4: "StaticIPAddress", gateway: "Gateway",
  subnet: "SubnetMask", primary_dns: "PrimaryDNS", secondary_dns: "SecondaryDNS",
};
let webUiStubInits = 0;
// The firmware always compiles the WebUI. Extracted main.cpp sections that call it get a
// host stub that reads the compiled settings those sections used before.
function withWebUiStub(name, value) {
  if (!name.endsWith("_under_test.h") || name.startsWith("webui_") || !value.includes("webui::")) return value;
  const inits = Object.entries(webUiStubFields)
    .filter(([field]) => new RegExp(`NetworkField::${field}\\b`).test(value))
    .map(([field, setting]) => `webui::stub_network.set(webui::NetworkField::${field}, [] { return static_cast<const char *>(${setting}); });`);
  if (value.includes("webui::effective_ip_mode")) inits.push("webui::stub_ip_mode = [] { return static_cast<uint8_t>(PreferIPvX); };");
  const stub = `#include "${path.join(__dirname, "webui_host_stub.h").replace(/\\/g, "\\\\")}"\n`;
  if (inits.length === 0) return stub + value;
  return stub + `static const bool s_webui_stub_init_${++webUiStubInits} = [] { ${inits.join(" ")} return true; }();\n` + value;
}
function write(name, value) {
  value = withWebUiStub(name, value);
  const target = path.join(out, name);
  fs.mkdirSync(path.dirname(target), { recursive: true });
  fs.writeFileSync(target, value);
}

write("runtime_settings_fixture.h", runtimeSettingsFixture);
if (process.argv.includes("--webui-only")) {
  runWebUiTests();
  process.exit(0);
}
write("lwip\\inet.h", "#pragma once\n#include <stdint.h>\nstruct in6_addr { uint8_t s6_addr[16]; };\n");
write("esp_timer.h", "#pragma once\n#include <stdint.h>\n#ifdef __cplusplus\nextern \"C\" {\n#endif\nint64_t esp_timer_get_time(void);\n#ifdef __cplusplus\n}\n#endif\n");
write("freertos\\FreeRTOS.h", "#pragma once\n#define pdTRUE 1\n#define portMAX_DELAY 0xffffffffu\ntypedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(m) ((void)(m))\n#define portEXIT_CRITICAL(m) ((void)(m))\n");
write("freertos\\semphr.h", "#pragma once\ntypedef void *SemaphoreHandle_t;\nstatic inline SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }\nstatic inline int xSemaphoreTake(SemaphoreHandle_t m, unsigned int t) { (void)m; (void)t; return 1; }\nstatic inline void xSemaphoreGive(SemaphoreHandle_t m) { (void)m; }\nstatic inline void vSemaphoreDelete(SemaphoreHandle_t m) { (void)m; }\n");
write("freertos\\task.h", "#pragma once\n");

const functions = [
  "static time_t utc_now()",
  "static void ptp_map_publish(", "static bool ptp_map_offset_at(",
  "static inline uint64_t ntp64_from_unix_ns(", "static uint64_t ntp64_from_tai_ns(",
  "static int64_t get_disciplined_time_in_tai_ns(",
  "static uint64_t get_disciplined_time_in_ntp64_format(",
  "static void write_ntp_timestamp(",
  "static uint32_t ones_complement_add(", "static uint16_t ones_complement_fold(",
  "static uint16_t internet_checksum(", "static uint32_t udp_pseudo_header_sum(",
  "static bool udp_checksum_is_valid(", "static bool is_ipv4_ntp_request(",
  "static bool is_ipv6_extension_header(", "static bool is_ipv6_ntp_request(",
  "static bool hardware_ntp_frame_is_acceptable(", "static uint16_t ipv6_udp_checksum(",
  "static bool load_latency_calibration(", "static bool save_latency_calibration(",
  "static size_t json_append(",
];
write("firmware_under_test.h", [
  `#include "${path.join(root, "main", "custom", "internet_checksum.h").replace(/\\/g, "\\\\")}"`,
  section("#define TIMING_LOGI", "static uint32_t NTP_Requests_Per_Second_Load_Shedding_Threshold ="),
  section("struct sync_faults_t", "struct sync_state_t"),
  section("static std::atomic<uint32_t> s_ntp_sync_state_sequence", "static constexpr int64_t Sync_Reboot_After_Us"),
  section("static std::atomic<int64_t> s_last_ntp_timing_drop_us", "static std::atomic<uint32_t> s_model_seq"),
  section("static std::atomic<uint32_t> s_model_seq", "static_assert(PreferIPvX"),
  ...functions.map(fn),
  fn("static int64_t tai_ns_from_hardware_timestamp("),
  fn("static uint64_t ntp64_from_hardware_timestamp("),
  section("struct ntp_reply_status_t", "static constexpr size_t ETH_HEADER_SIZE"),
  fn("static uint64_t ntp_hardware_receive_time("),
  section("struct pps_edge_filter_t", "static void pps_discipline_task("),
  section("struct tx_delay_estimate_t", "#else\nstatic inline uint64_t compensate_basic_t3"),
].join("\n"));
write("ptp_servo_state_under_test.h",
  section("static constexpr double ptp_filter_alpha", "// Raw PTP time in ns"));
write("ptp_servo_update_under_test.h", [
  fn("static bool ptp_servo_step_allowed("),
  fn("static void ptp_servo_update("),
].join("\n"));
write("hardware_ntp_handlers_under_test.h", [
  fn("static bool timestamp_is_valid("),
  fn("static uint64_t read_ntp_timestamp(const uint8_t *packet, size_t offset)\n{"),
  fn("static esp_err_t process_hardware_ntp_request("),
  fn("static esp_err_t process_hardware_ipv6_ntp_request("),
].join("\n"));
write("startup_under_test.h", [
  fn("static bool wait_for_gnss_startup_qualification("),
  fn("void write_open_for_business_messages_to_the_console()"),
].join("\n"));
write("gnss_app_under_test.h", [
  fn("static void build_candidate_baud_rates("),
  fn("static uint32_t uptime_ms()"),
  fn("static bool reopen_gnss_uart("),
  fn("static bool read_gnss_uart_byte("),
  section("struct nmea_rmc_time_t", "static void refresh_sync_state_locked("),
  ...["static bool is_digit_char(", "static bool parse_two_digits(",
    "static bool get_nmea_field(", "static bool parse_nmea_rmc_sentence("].map(fn),
  section("static constexpr size_t NMEA_GSV_GROUP_LIMIT", "struct nmea_sentence_buffer_t"),
  section("struct nmea_sentence_buffer_t", "static bool wait_for_nmea_rmc_time("),
  fn("static bool wait_for_nmea_rmc_time("),
  section("struct gnss_probe_result_t", "static bool wait_for_gnss_pvt("),
  fn("static gnss_probe_result_t probe_gnss_uart(uint32_t baud)\n"),
  fn("static bool try_gnss_begin("),
  fn("static bool confirm_saved_gnss_baud_rate("),
  fn("static bool find_initial_gnss_baud_rate("),
  fn("static bool change_gnss_baud_rate("),
  fn("static bool set_gnss_baud_rate("),
  fn("static bool check_uptime_request()"),
].join("\n"));
write("native_startup_under_test.h", [
  section("#if CONFIG_SPIRAM && !CONFIG_SPIRAM_BOOT_INIT && (!CONFIG_SPIRAM_BOOT_HW_INIT",
    "#endif\n") + "#endif\n",
  fn("static bool initialize_nvs_storage()"),
  fn("static esp_err_t configure_console()"),
  fn("void write_opening_messages_to_the_console("),
  fn("static void initialize_delayed_psram()"),
  fn("static void confirm_ota_image_is_good()"),
  fn("void setup_log_levels()"),
  fn("bool get_webui_ready_to_start(bool nvs_initialized)"),
  fn("void start_webui(bool webui_ready_to_start)"),
  fn('extern "C" void app_main()'),
].join("\n"));
write("pps_capture_under_test.h", [
  fn("static bool ptp_pps_output_available("),
  fn("static void setup_pps_input()"),
  fn("static void setup_ptp_pps_capture()"),
  fn("static void setup_ptp_pps_loopback(esp_eth_mac_t *mac)\n"),
].join("\n"));
write("sync_under_test.h", [
  fn("static int64_t days_from_civil("),
  fn("static time_t epoch_from_utc("),
  fn("static bool publish_leap_information("),
  fn("static bool refresh_leap_information("),
  fn("static bool wait_for_gnss_pvt("),
  fn("static bool current_gnss_timing_is_valid()"),
  fn("static bool acquire_sync_candidate("),
  fn("static bool first_sync_candidates_are_plausible("),
].join("\n"));
write("stationary_mode_under_test.h", [
  "#define enable_webui_satellite_diagnostics() ((void)0)",
  section(
  "        if (ubloxCompliantGnssReceiverEnabled && first_sync)",
  "\n        if (debugEnabled)\n        {\n            char date_string[16]"),
].join("\n"));
write("timestamp_under_test.h", [
  section("#define TIMING_LOGI", "static uint32_t NTP_Requests_Per_Second_Load_Shedding_Threshold ="),
  section("static std::atomic<int64_t> s_last_ntp_timing_drop_us", "static std::atomic<uint32_t> s_model_seq"),
  ...[
    "static inline uint64_t ntp64_from_unix_ns(",
    "static uint64_t ntp64_from_tai_ns(",
    "static void ptp_comp_publish(", "static bool ptp_comp_read(",
    "static void ptp_map_publish(", "static bool ptp_map_offset_at(",
    "static int64_t tai_ns_from_hardware_timestamp(",
    "static uint64_t ntp64_from_hardware_timestamp(", "static bool timestamp_is_valid(",
    "static void record_hw_tx_timestamp_result(", "static esp_err_t transmit_with_hw_timestamp(",
    "static bool ptp_write_timestamp(",
  ].map(fn),
].join("\n"));
write("transport_under_test.h", [
  section("static std::atomic<int64_t> s_last_ntp_timing_drop_us", "static std::atomic<uint32_t> s_model_seq"),
  fn("static void ethernet_transport_recovery_task("),
].join("\n"));
write("load_under_test.h", [
  section("static constexpr uint32_t NTP_ADMISSION_BURST_REQUESTS", "static esp_eth_handle_t s_eth_handle"),
  fn("static bool ntp_load_shedding_active("),
  fn("static void record_ntp_input("),
  fn("static void record_ntp_load_shedding("),
  fn("static bool admit_ntp_request("),
].join("\n"));
write("ingress_under_test.h", [
  section("static std::atomic<int64_t> s_last_ntp_timing_drop_us", "static std::atomic<uint32_t> s_model_seq"),
  fn("static esp_err_t ntp_ethernet_input("),
].join("\n"));
write("recovery_constants_under_test.h",
  section("static constexpr uint32_t ETHERNET_RECOVERY_DELAY_MS", "struct hardware_ntp_request_t"));
write("recovery_under_test.h", [
  section("enum class ethernet_recovery_result_t", "static void ethernet_recovery_worker_task("),
  fn("static void ethernet_recovery_worker_task("),
  fn("static ethernet_recovery_result_t recover_ethernet_with_timeout("),
].join("\n"));
write("network_under_test.h", [
  fn("static void ethernet_event_handler("),
  fn("static void ethernet_ip_event_handler("),
  fn("static bool configure_static_ip()\n"),
  fn("static void attach_ethernet_network()"),
  fn("static void wait_for_startup_ethernet_readiness()"),
].join("\n"));
const macAddressFunctions = [
  fn("static esp_err_t read_active_ethernet_mac(uint8_t mac[6])\n{"),
  fn("static void format_mac_address(const uint8_t mac[6], char *text, size_t text_size)\n{"),
  fn("static esp_err_t log_active_ethernet_mac()\n{"),
  fn("static esp_err_t configure_mac_address()\n{"),
].join("\n");
if (/\besp_efuse_mac_get_default\s*\(/.test(macAddressFunctions))
  throw new Error("MAC configuration must not use the expanded eFuse MAC API");
write("mac_address_under_test.h", macAddressFunctions);
write("ethernet_startup_under_test.h",
  section("    ESP_ERROR_CHECK(esp_eth_driver_install(", "\n}\n"));
const settingsTemplate = fs.readFileSync(path.join(root, "main", "DoNotPublish",
  "ESP32TimeServerSettings - Github.h"), "utf8").replace(/\r\n/g, "\n");
const mqttSettingInteger = name => {
  const match = settingsTemplate.match(new RegExp(`(?:^#define ${name} |^static constexpr (?:int|size_t) ${name} = )(\\d+)`, "m"));
  if (!match) throw new Error(`${name} not found in the settings template`);
  return Number(match[1]);
};
const mqttL2FollowerCapacity = mqttSettingInteger("ptpL2FollowerCapacity");
const mqttL3FollowerCapacity = mqttSettingInteger("ptpL3UdpFollowerCapacity");
const mqttPreferIPvX = mqttSettingInteger("PreferIPvX");
const boardSettingsStart = settingsTemplate.indexOf("#if CONFIG_IDF_TARGET_ESP32P4\n#define TIME_SERVER_BOARD_HAS_TF_CARD 1\n");
if (boardSettingsStart < 0) throw new Error("Target-specific board settings not found");
write("board_pins_fixture.h", settingsTemplate.slice(boardSettingsStart)
  .replace(/(#define S31_EXTERNAL_TF_CARD_ENABLED )\d+/, "$1TEST_S31_EXTERNAL_TF_CARD_ENABLED"));
write("board_under_test.h", [
  ...(settingsTemplate.match(/^(?:static constexpr|inline) uint32_t NTP_Requests_Per_Second_Load_Shedding_Threshold_.+?;$/gm) || []),
  section("#if FINE_LOCAL_TIMEBASE &&", "// Precision announced in NTP replies"),
  fn("static bool ptp_pps_output_available("),
  fn("static bool ntp_threshold_for_chip("),
  section("struct board_pin_t", "static esp_err_t validate_chip_configuration("),
  fn("static esp_err_t validate_chip_configuration("),
  "#if CONFIG_IDF_TARGET_ESP32S31\n" + fn("static esp_err_t yt8531_phy_init(") + "\n#endif\n",
].join("\n"));
write("tf_card_under_test.h", [
  section("struct mqtt_tf_queue_snapshot_t", "static bool mqtt_tf_queue_files("),
  "#if TIME_SERVER_BOARD_HAS_TF_CARD\n" + fn("static void setup_mqtt_tf_card_storage()") + "\n#endif\n",
  fn("static void setup_mqtt_tf_storage()"),
  fn("static void setup_mqtt_tf_queue()"),
].join("\n"));
write("mqtt_storage_under_test.h", [
  section("using mqtt_ram_queue_t", "static SemaphoreHandle_t s_mqtt_report_mutex"),
  fn("static void *mqtt_allocate_queue_storage("),
  fn("static bool mqtt_allocate_ram_queue()"),
  fn("static void mqtt_fallback_from_tf()"),
  section("struct mqtt_tf_queue_snapshot_t", "static bool mqtt_tf_queue_files("),
  fn("static bool mqtt_tf_queue_files("),
  fn("static bool mqtt_tf_refresh_queue_count()"),
  fn("static bool mqtt_tf_write_report("),
  fn("static bool mqtt_enqueue_report("),
  fn("static void mqtt_send_queued_messages()"),
].join("\n"));
write("mqtt_destination_under_test.h", fn("static void mqtt_prepare_destination_queue("));
write("mqtt_owner_under_test.h", [
  sourceSection(source, "struct mqtt_ntp_event_t\n", "\n};") + "\n};",
  fn("static void mqtt_enqueue_ntp_request(const struct sockaddr_storage &source_address)\n{"),
  fn("static void format_time_to_ISO8601("),
  fn("static bool mqtt_start_connection()"),
  fn("static void mqtt_service_task("),
  fn("static void setup_mqtt()"),
].join("\n"));
write("mqtt_storage_status_under_test.h", [
  fn("static int get_required_top_line_message()"),
  fn("static void control_RGB_LED(RGB_LED_Colour Colour, bool enabled)\n{"),
  fn("static void update_RGB_LED()"),
  fn("static const char *lcd_alert_indicator("),
].join("\n"));
write("emac_config_under_test.h", section(
  "    eth_esp32_emac_config_t emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();",
  "    esp_eth_mac_t *mac = esp_eth_mac_new_esp32"));
write("s31_lcd_under_test.h", [
  fn("static esp_err_t lcd_try_device_address("),
  fn("static esp_err_t setup_lcd()"),
  fn("static void write_lcd_line("),
  fn("static void display_lcd_text("),
  fn("static void display_line("),
  fn("static size_t lcd_ipv6_split("),
  fn("static const char *lcd_alert_indicator("),
  section("enum class lcd_button_page_t", "static void update_LED_LCD_Button_task("),
].join("\n"));
write("network_modes_under_test.h", [
  fn("static esp_err_t read_active_ethernet_mac(uint8_t mac[6])\n{"),
  fn("static void format_mac_address(const uint8_t mac[6], char *text, size_t text_size)\n{"),
  section("static_assert(PreferIPvX", "static char s_ip_address"),
  section("static bool L2_ONLY", "static void update_selected_ip_address_locked()"),
  fn("static size_t lcd_ipv6_split("),
  fn("static void display_selected_ip_address("),
  fn("void perform_health_check()"),
].join("\n"));
write("restart_under_test.h", [
  section("#define TIMING_LOGI", "static uint32_t NTP_Requests_Per_Second_Load_Shedding_Threshold ="),
  fn("static void restart_deadline_callback("),
  fn("static void controlled_restart(const char *reason)\n"),
].join("\n"));
const mqttFunction = section("using mqtt_follower_snapshot_t", "static bool mqtt_build_report_alloc(");
write("mqtt_report_limits_under_test.h", "#define MQTT_USE_TF_CARD 1\n" + section("// The report buffer is sized from the client limits",
  "static constexpr size_t MQTT_NTP_EVENT_QUEUE_DEPTH"));
{
  const reportLimits = ["MQTT_NTP_CLIENT_REPORT_LIMIT", "MQTT_PTP_CLIENT_REPORT_LIMIT", "MQTT_RAM_QUEUE_BYTES"];
  write("mqtt_report_settings_under_test.h", [
    `#define PTP_L2_FOLLOWER_CAPACITY ${mqttL2FollowerCapacity}`,
    `#define PTP_L3_UDP_FOLLOWER_CAPACITY ${mqttL3FollowerCapacity}`,
    '#include "runtime_settings_fixture.h"',
    `static constexpr int PreferIPvX = ${mqttPreferIPvX};`,
    ...reportLimits.map(name => {
      const declaration = settingsTemplate.match(new RegExp(`^static constexpr size_t ${name} = [^;\\n]+;`, "m"));
      if (!declaration) throw new Error(`${name} not found in the settings template`);
      return declaration[0];
    }),
  ].join("\n"));
}
const mqttNames = new Set(mqttFunction.match(/\bs_\w+/g));
mqttNames.add("s_ptp_service_active");
const mqttMetrics = [];
const mqttCounters = [];
for (const name of mqttNames) {
  const match = source.match(new RegExp(`static std::atomic<([^>]+)>\\s+${name}\\{[^}]*\\};`));
  if (match) mqttMetrics.push(`static std::atomic<${match[1]}> ${name}{};`);
  if (match && match[1] === "uint32_t") mqttCounters.push(`    ${name}.store(UINT32_MAX);`);
}
mqttMetrics.push(`static void mqtt_metrics_set_maximum()\n{\n${mqttCounters.join("\n")}\n}`);
write("mqtt_metrics_under_test.h", mqttMetrics.join("\n"));
write("mqtt_report_under_test.h", fn("static size_t json_append(") + mqttFunction +
  fn("static bool mqtt_build_report_alloc(char **payload, size_t *payload_length)\n{"));
write("ptp_service_under_test.h", [
  section("static uint8_t s_ptp_source_mac", "static constexpr uint8_t PTP_L2_MULTICAST_MAC"),
  section("static constexpr uint8_t PTP_L2_MULTICAST_MAC", "static void ptp_write_u16(").replace(/\n#endif\s*$/, ""),
  section("class ptp_clock_lock_t", "static bool ptp_time_qualified("),
  ...["static void ptp_write_u16(", "static void ptp_write_sync_origin(", "static bool ptp_time_qualified(",
    "static void ptp_build_message(", "static bool ptp_transmit_raw(",
    "static void ptp_l2_build_frame(", "static bool ptp_l2_transmit(",
    "static bool ptp_l2_receive_frame(", "static ptp::MessageKind ptp_l2_parse_received_frame(",
    "static bool ptp_l2_service_qualified(", "static void ptp_l2_service_task("].map(fn),
].join("\n"));
write("ptp_startup_under_test.h", fn("static bool start_ptp_l2_service()"));
write("ptp_shared_under_test.h", [
  section("static uint8_t s_ptp_source_mac", "static constexpr uint8_t PTP_L2_MULTICAST_MAC"),
  section("class ptp_clock_lock_t", "static bool ptp_time_qualified("),
  ...["static void ptp_write_u16(", "static void ptp_write_sync_origin(", "static bool ptp_time_qualified(",
    "static void ptp_build_message(", "static bool ptp_transmit_raw("].map(fn),
].join("\n"));
write("leap_fixture.h", `
#include <ctime>
#include "${path.join(root, "main", "custom", "leap_seconds.h").replace(/\\/g, "\\\\")}"
static timescale::LeapState s_leap_state;
[[maybe_unused]] static std::atomic<bool> s_timescale_requalification_required{false};
[[maybe_unused]] static time_t s_test_tai_seconds = 1700000000;
[[maybe_unused]] static time_t test_time(time_t *) { return s_test_tai_seconds; }
#define time test_time
static void set_test_leap(int64_t now_us) {
  s_leap_state.publish({true, 37, 0, 0, now_us});
}
`);

function run(command, args) {
  if (command === "cl.exe") {
    // The fixture is force-included before a test's own #defines, so pass those feature selections on the command line.
    for (const file of args.filter(value => value.endsWith(".cpp") && fs.existsSync(value))) {
      const text = fs.readFileSync(file, "utf8");
      for (const macro of [...runtimeFeatures().map(([, macro]) => macro), "RGB_LED_MODULE"]) {
        const match = text.match(new RegExp(`^#define ${macro}[ \\t]+(\\S+)`, "m"));
        if (match && !args.some(value => value.startsWith(`/D${macro}=`)))
          args.push(`/D${macro}=${match[1]}`);
      }
    }
  }
  if (command === "cl.exe" && args.some(value => value.startsWith("/std:c++")))
    args.push(`/FI${path.join(out, "runtime_settings_fixture.h")}`);
  if (command === "cl.exe") {
    if (!args.some(value => value.startsWith("/DPTP_ENABLED=")))
      args.push("/DPTP_ENABLED=PTP_L2_SERVER_ENABLED");
    if (!args.some(value => value.startsWith("/DPTP_L3_SERVER_ENABLED=")))
      args.push("/DPTP_L3_SERVER_ENABLED=0");
  }
  if (command === "cl.exe" && !args.some(value => value.startsWith("/DNTP_SERVER_ENABLED")))
    args.push("/DNTP_SERVER_ENABLED=1", "/DPTP_L2_SERVER_ENABLED=0");
  const result = spawnSync(command, args, { cwd: out, encoding: "utf8", stdio: "inherit" });
  if (result.error) throw result.error;
  if (result.status !== 0) process.exit(result.status || 1);
}
function runNetworkTests(debug) {
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
    `/DdebugEnabled=${debug}`, `/I${out}`,
    path.join(__dirname, "network_test.cpp"), `/Fenetwork-debug-${debug}.exe`]);
  run(path.join(out, `network-debug-${debug}.exe`), []);
}
function runMacAddressTests() {
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
    "/DdebugEnabled=1", `/I${out}`,
    path.join(__dirname, "mac_address_test.cpp"), "/Femac-address-tests.exe"]);
  run(path.join(out, "mac-address-tests.exe"), []);
}
function runDebugSettingsTests() {
  const settings = sourceSection(settingsTemplate, "// (Optional) debug support", "// Baud for an ESP-IDF UART console");
  const stackSetting = "static constexpr bool calculateStackSizesEnabled = false;";
  if (!settings.includes("static constexpr bool debugEnabled = false;") || !settingsTemplate.includes(stackSetting))
    throw new Error("debugEnabled or calculateStackSizesEnabled not found in the settings template");
  const stackHeader = path.join(root, "main", "custom", "determine_stack_sizes.h").replace(/\\/g, "/");
  for (const [debug, stacks] of [[false, false], [true, false], [true, true], [false, true]]) {
    const name = `debug-constexpr-${Number(debug)}-stacks-${Number(stacks)}`;
    // determine_stack_sizes.h includes ESP32TimeServerSettings.h; supply just the two settings it checks.
    write(path.join(name, "ESP32TimeServerSettings.h"), [
      "#pragma once",
      "#include <cstddef>",
      settings.replace("debugEnabled = false;", `debugEnabled = ${debug};`),
      stackSetting.replace("false;", `${stacks};`),
    ].join("\n"));
    write(`${name}.cpp`, [
      `#include "${stackHeader}"`,
      "#ifdef debugEnabled",
      '#error "debugEnabled must be a C++ constant, not a macro"',
      "#endif",
      `static_assert(debugEnabled == ${debug});`,
      debug ? "int debug_only_path() { return 7; }" : "int debug_only_path();",
      "int main() {",
      "  if (debugEnabled) return debug_only_path() == 7 ? 0 : 1;",
      "  else return 0;",
      "}",
    ].join("\n"));
    // Optimized like the firmware build. The disabled case deliberately has no definition: linking proves the
    // debug-only call is eliminated.
    const args = ["/nologo", "/EHsc", "/W4", "/WX", "/O2", "/std:c++17", `/I${path.join(out, name)}`,
      path.join(out, `${name}.cpp`), `/Fe${name}.exe`];
    run("cl.exe", args);
    run(path.join(out, `${name}.exe`), []);
  }
  console.log("PASS: constexpr debug on/off, disabled-call elimination and independent stack measurement");
}
if (process.argv.includes("--debug-only")) {
  runDebugSettingsTests();
  process.exit(0);
}
if (process.argv.includes("--mac-only")) {
  runMacAddressTests();
  process.exit(0);
}
function runNetworkModeTests(debug = 0) {
  for (const mode of [0, 1, 2, 4, 6, 7, 8, 9]) {
    for (const columns of mode === 7 ? [20, 22] : [20]) {
      for (const health of mode === 7 ? [0, 1] : [1]) {
        const name = `network-mode-${mode}-lcd-${columns}-health-${health}-debug-${debug}`;
        run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4100", "/wd4127", "/std:c++17",
          "/D_CRT_SECURE_NO_WARNINGS",
          `/DdebugEnabled=${debug}`,
          `/DTEST_NETWORK_MODE=${mode}`, `/DTEST_LCD_COLUMNS=${columns}`,
          `/DSTARTUP_HEALTH_TEST_ENABLED=${health}`,
          `/DNTP_SERVER_ENABLED=${mode === 7 ? 0 : 1}`,
          `/DPTP_L2_SERVER_ENABLED=${mode === 7 || mode === 0 ? 1 : 0}`,
          `/I${out}`, path.join(__dirname, "network_modes_test.cpp"), `/Fe${name}.exe`]);
        run(path.join(out, `${name}.exe`), []);
      }
    }
  }
}
function runBoardTests() {
  for (const [target, qos, tf] of [
    ["p4", 1, 0], ["s31", 0, 0], ["s31", 1, 0], ["s31", 2, 0],
    ["s31", 0, 1], ["s31", 1, 1], ["s31", 2, 1],
  ]) {
    const name = `board-${target}-qos-${qos}-tf-${tf}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/std:c++17", `/I${out}`,
      `/DTEST_MQTT_QOS=${qos}`, `/DTEST_S31_EXTERNAL_TF_CARD_ENABLED=${tf}`,
      `/DCONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
      `/DCONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`,
      "/DCONFIG_ESP32P4_REV_MIN_FULL=300", "/DCONFIG_ESP32P4_REV_MAX_FULL=399",
      "/DCONFIG_ESP32S31_REV_MIN_FULL=0", "/DCONFIG_ESP32S31_REV_MAX_FULL=99",
      path.join(__dirname, "board_support_test.cpp"), `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  for (const [target, tf] of [["p4", 0], ["s31", 0], ["s31", 1]]) {
    for (const qos of [0, 1, 2]) {
      for (const [debug, useTf] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
        const name = `tf-${target}-enabled-${tf}-qos-${qos}-debug-${debug}-use-${useTf}`;
        run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/std:c++17",
          "/D_CRT_SECURE_NO_WARNINGS", `/I${out}`, `/DTEST_MQTT_QOS=${qos}`,
          `/DdebugEnabled=${debug}`, `/DMQTT_USE_TF_CARD=${useTf}`, `/DTEST_S31_EXTERNAL_TF_CARD_ENABLED=${tf}`,
          `/DCONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
          `/DCONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`,
          path.join(__dirname, "tf_card_test.cpp"), `/Fe${name}.exe`]);
        run(path.join(out, `${name}.exe`), []);
      }
    }
  }
  for (const qos of [0, 1, 2]) {
    for (const [debug, abortHeap] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
      const name = `mqtt-storage-qos-${qos}-debug-${debug}-abort-${abortHeap}`;
      run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/wd4244", "/wd4505", "/std:c++17",
        "/D_CRT_SECURE_NO_WARNINGS", `/I${out}`, `/I${path.join(root, "main", "custom")}`,
        `/DTEST_MQTT_QOS=${qos}`, `/DdebugEnabled=${debug}`, `/DCONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS=${abortHeap}`,
        `/DMQTT_LIVE_DESTINATION_TEST=${abortHeap ? 0 : 1}`,
        path.join(__dirname, "mqtt_storage_test.cpp"), `/Fe${name}.exe`]);
      run(path.join(out, `${name}.exe`), []);
    }
  }
  for (const [columns, rows] of [[20, 4], [20, 2], [10, 2]]) {
    const name = `s31-lcd-${columns}x${rows}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/std:c++17",
      `/DLCD_TEST_COLUMNS=${columns}`, `/DLCD_TEST_ROWS=${rows}`, `/I${out}`,
      path.join(__dirname, "s31_lcd_test.cpp"), `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  runMqttOwnerTests();
}
function runMqttOwnerTests() {
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4505", "/wd4127", "/std:c++17",
    "/D_CRT_SECURE_NO_WARNINGS", "/DdebugEnabled=0", `/I${out}`,
    path.join(__dirname, "mqtt_live_test.cpp"), "/Femqtt-live-owner.exe"]);
  run(path.join(out, "mqtt-live-owner.exe"), []);
}
function runMqttLiveTests() {
  for (const [target, qos, tf, useTf] of [
    ["p4", 0, 0, 1], ["p4", 1, 0, 1], ["p4", 2, 0, 0],
    ["s31", 0, 1, 1], ["s31", 2, 1, 1], ["s31", 1, 0, 1]]) {
    const name = `mqtt-live-tf-${target}-${qos}-${tf}-${useTf}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/std:c++17",
      "/D_CRT_SECURE_NO_WARNINGS", `/I${out}`, `/DTEST_MQTT_QOS=${qos}`,
      "/DdebugEnabled=1", `/DMQTT_USE_TF_CARD=${useTf}`, `/DTEST_S31_EXTERNAL_TF_CARD_ENABLED=${tf}`,
      `/DCONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
      `/DCONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`,
      path.join(__dirname, "tf_card_test.cpp"), `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  for (const qos of [0, 1, 2]) {
    for (const [debug, abortHeap] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
      const name = `mqtt-live-storage-${qos}-${debug}-${abortHeap}`;
      run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/wd4244", "/wd4505",
        "/std:c++17", "/D_CRT_SECURE_NO_WARNINGS", `/I${out}`, `/I${path.join(root, "main", "custom")}`,
        `/DTEST_MQTT_QOS=${qos}`, `/DdebugEnabled=${debug}`, `/DCONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS=${abortHeap}`,
        `/DMQTT_LIVE_DESTINATION_TEST=${abortHeap ? 0 : 1}`,
        path.join(__dirname, "mqtt_storage_test.cpp"), `/Fe${name}.exe`]);
      run(path.join(out, `${name}.exe`), []);
    }
  }
  for (const details of [0, 1]) {
    const name = `mqtt-live-report-${details}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/wd4505", "/std:c++17",
      "/DNTP_SERVER_ENABLED=1", "/DPTP_L2_SERVER_ENABLED=1", "/DPTP_L3_SERVER_ENABLED=1",
      "/DPTP_ENABLED=1", "/DdebugEnabled=0", "/DNTP_AUTHENTICATION_ENABLED=1",
      `/DMQTT_CLIENT_REPORTING_ENABLED=${details}`, `/DMQTT_MEMORY_REPORTING_ENABLED=${details}`,
      `/DMQTT_HISTORICAL_REPORTING_ENABLED=${details}`, `/I${out}`,
      `/I${path.join(root, "main", "custom")}`, path.join(__dirname, "mqtt_report_test.cpp"),
      `/Fe${name}.exe`]);
    const report = spawnSync(path.join(out, `${name}.exe`), [], { encoding: "utf8" });
    if (report.status !== 0) throw new Error(report.stderr || "MQTT report failure");
    console.log(`PASS: MQTT live report snapshot ${details}`);
  }
  runMqttOwnerTests();
}
if (process.argv.includes("--mqtt-only")) {
  runMqttLiveTests();
  process.exit(0);
}
if (process.argv.includes("--board-only")) {
  runBoardTests();
  process.exit(0);
}
if (process.argv.includes("--network-only")) {
  for (const debug of [0, 1]) {
    runNetworkTests(debug);
    runNetworkModeTests(debug);
  }
  process.exit(0);
}
if (!["--gnss-only", "--auth-only", "--ptp-only"].some(option => process.argv.includes(option))) {
  run("python", ["-B", path.join(__dirname, "build_helper_test.py")]);
  console.log("PASS: isolated build profile helper");
  run(process.execPath, [path.join(__dirname, "check_build_graph_test.js")]);
  console.log("PASS: portable native build-graph audit");
  runDebugSettingsTests();
  runMacAddressTests();
  runBoardTests();
}
function runGnssTests() {
  const component = path.join(root, "main", "custom");
  const stubs = path.join(__dirname, "gnss_uart_stubs");
  const receiverStubs = path.join(__dirname, "gnss_receiver_stubs");
  for (const directory of [path.join(root, "main"), path.join(root, "main", "custom")]) {
    for (const entry of fs.readdirSync(directory, { withFileTypes: true })) {
      if (!entry.isFile() || !/\.(?:c|cpp|h|hpp)$/.test(entry.name)) continue;
      const contents = fs.readFileSync(path.join(directory, entry.name), "utf8");
      if (/#\s*include\s*[<"](?:Arduino|HardwareSerial|Stream|SparkFun_u-blox_GNSS_v3)\.h[>"]|\b(?:millis|micros|initArduino|delay)\s*\(|\b(?:HardwareSerial|SFE_UBLOX_GNSS_SERIAL)\b|\bSerial\s*\.|\bCONFIG_ARDUINO_[A-Z0-9_]+\b/.test(contents))
        throw new Error(`Obsolete Arduino or SparkFun usage remains in ${entry.name}`);
    }
  }
  const mainCmake = fs.readFileSync(path.join(root, "main", "CMakeLists.txt"), "utf8");
  const mainManifest = fs.readFileSync(path.join(root, "main", "idf_component.yml"), "utf8");
  if (/arduino-esp32|SparkFun_u-blox_GNSS_v3|time_server_gnss/.test(mainCmake + mainManifest))
    throw new Error("Application still requires a retired GNSS dependency");
  const nativeHeader = fs.readFileSync(path.join(component, "gnss_uart.h"), "utf8");
  if (/\b(?:Arduino|Stream|SFE_UBLOX|HardwareSerial)\b/.test(nativeHeader))
    throw new Error("Native UART public API exposes a compatibility type");
  console.log("PASS: application Arduino/SparkFun API and dependency ownership scan");
  for (const ublox of [0, 1]) {
    const name = `gnss-receiver-ublox-${ublox}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
      "/D_CRT_SECURE_NO_WARNINGS", `/DUBLOX_COMPLIANT_GNSS_RECEIVER_ENABLED=${ublox}`,
      `/I${stubs}`, `/I${receiverStubs}`, `/I${out}`, `/I${component}`,
      path.join(__dirname, "gnss_receiver_test.cpp"), path.join(component, "gnss_receiver.cpp"),
      `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  for (const { xtal, ublox } of [0, 1].flatMap(xtal => [0, 1].map(ublox => ({ xtal, ublox })))) {
    const name = `gnss-uart-xtal-${xtal}-ublox-${ublox}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4244", "/wd4267", "/std:c++17",
      "/D_CRT_SECURE_NO_WARNINGS", `/DSOC_UART_SUPPORT_XTAL_CLK=${xtal}`,
      `/DUBLOX_COMPLIANT_GNSS_RECEIVER_ENABLED=${ublox}`,
      `/I${stubs}`, `/I${receiverStubs}`, `/I${out}`, `/I${component}`,
      path.join(__dirname, "gnss_uart_test.cpp"),
      path.join(component, "gnss_uart.cpp"), path.join(component, "gnss_receiver.cpp"),
      `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  const startupCases = [0, 1].flatMap(consoleUart =>
    [0, 1].map(rollback => ({ consoleUart, rollback, psram: 0, bootInit: 0 })));
  startupCases.push({ consoleUart: 0, rollback: 1, psram: 1, bootInit: 0 },
    { consoleUart: 0, rollback: 1, psram: 1, bootInit: 0, isrIram: 1 },
    { consoleUart: 1, rollback: 1, psram: 1, bootInit: 1 });
  for (const { consoleUart, rollback, psram, bootInit, isrIram = 0 } of startupCases) {
    const name = `native-startup-console-${consoleUart}-rollback-${rollback}-psram-${psram}-boot-${bootInit}-iram-${isrIram}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
      `/DCONFIG_ESP_CONSOLE_UART=${consoleUart}`, `/DCONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=${rollback}`,
      `/DCONFIG_SPIRAM=${psram}`, `/DCONFIG_SPIRAM_BOOT_INIT=${bootInit}`,
      `/DCONFIG_ARDUINO_ISR_IRAM=${isrIram}`,
      "/DCONFIG_SPIRAM_BOOT_HW_INIT=1", "/DCONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=1",
      "/DCONFIG_SPIRAM_USE_MALLOC=1", "/DCONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384",
      `/I${stubs}`, `/I${out}`, path.join(__dirname, "native_startup_test.cpp"), `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  for (const { name, bootHw, protection } of [
    { name: "protection", bootHw: 1, protection: 0 },
    { name: "boot-hardware", bootHw: 0, protection: 1 }
  ]) {
    const invalidPsram = spawnSync("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
      "/DCONFIG_ESP_CONSOLE_UART=0", "/DCONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=0",
      "/DCONFIG_SPIRAM=1", "/DCONFIG_SPIRAM_BOOT_INIT=0",
      `/DCONFIG_SPIRAM_BOOT_HW_INIT=${bootHw}`,
      `/DCONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=${protection}`,
      "/DCONFIG_SPIRAM_USE_MALLOC=1", "/DCONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384",
      `/I${stubs}`, `/I${out}`, path.join(__dirname, "native_startup_test.cpp"), `/Feinvalid-psram-${name}.exe`],
      { cwd: out, encoding: "utf8" });
    if (invalidPsram.error) throw invalidPsram.error;
    if (invalidPsram.status === 0 ||
      !`${invalidPsram.stdout}\n${invalidPsram.stderr}`.includes("Delayed PSRAM initialization requires"))
      throw new Error(`Delayed PSRAM without ${name} was not explicitly rejected`);
    console.log(`PASS: delayed PSRAM without ${name} is rejected`);
  }
}
if (!process.argv.includes("--auth-only") && !process.argv.includes("--ptp-only"))
  runGnssTests();
if (process.argv.includes("--gnss-only")) process.exit(0);
write("psa\\crypto.h", `#include "${path.join(__dirname, "auth_crypto_fixture.h").replace(/\\/g, "\\\\")}"\n`);
write("esp_log.h", `#pragma once
#include <cstdarg>
#include <cstdio>
inline unsigned s_fixture_warning_logs = 0, s_fixture_error_logs = 0;
inline char s_fixture_last_log[256]{};
inline void fixture_log(bool warning, const char *format, ...) {
  ++(warning ? s_fixture_warning_logs : s_fixture_error_logs);
  va_list args;
  va_start(args, format);
  vsnprintf(s_fixture_last_log, sizeof(s_fixture_last_log), format, args);
  va_end(args);
}
inline void fixture_info(const char *, ...) {}
#define ESP_LOGE(tag, ...) ((void)(tag), fixture_log(false, __VA_ARGS__))
#define ESP_LOGW(tag, ...) ((void)(tag), fixture_log(true, __VA_ARGS__))
#define ESP_LOGI(tag, ...) ((void)(tag), fixture_info(__VA_ARGS__))
`);
write("auth_settings.h", `#pragma once
#include <array>
#include <cstdint>
#include "${path.join(root, "main", "custom", "setting_types.c").replace(/\\/g, "\\\\")}"
#define NTP_AUTHENTICATION_ENABLED 1
#ifndef PTP_L2_AUTHENTICATION_ENABLED
#define PTP_L2_AUTHENTICATION_ENABLED 1
#endif
#ifndef NTP_AUTHENTICATION_REQUIRED
#define NTP_AUTHENTICATION_REQUIRED 0
#endif
#ifndef PTP_L2_AUTHENTICATION_REQUIRED
#define PTP_L2_AUTHENTICATION_REQUIRED 0
#endif
#ifndef TEST_INVALID_PTP_KEYS
#define TEST_INVALID_PTP_KEYS 0
#endif
#ifndef TEST_EMPTY_PTP_KEYS
#define TEST_EMPTY_PTP_KEYS 0
#endif
#ifndef TEST_PTP_INIT_FAILURE
#define TEST_PTP_INIT_FAILURE 0
#endif
#ifndef TEST_PTP_IMPORT_FAILURE
#define TEST_PTP_IMPORT_FAILURE 0
#endif
#ifndef TEST_PTP_ARRAY_CONTAINER
#define TEST_PTP_ARRAY_CONTAINER 0
#endif
#define PTP_L2_AUTHENTICATION_SPP 1
#define PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID 1
static constexpr symmetric_key_t ntp_symmetric_keys[] = {{1, "abcdefghijklmnopqrstuvwxyz123456"}};
#if TEST_EMPTY_PTP_KEYS
static constexpr std::array<symmetric_key_t, 0> ptp_l2_symmetric_keys{};
#elif TEST_PTP_ARRAY_CONTAINER
static constexpr std::array<symmetric_key_t, 2> ptp_l2_symmetric_keys{{
{1, "abcdefghijklmnopqrstuvwxyz123456"}, {2, "123456abcdefghijklmnopqrstuvwxyz"},
}};
#else
static constexpr symmetric_key_t ptp_l2_symmetric_keys[] = {
#if TEST_INVALID_PTP_KEYS == 1
{1, ""},
#elif TEST_INVALID_PTP_KEYS == 2
{1, "abcdefghijklmnopqrstuvwxyz123456"}, {1, "123456abcdefghijklmnopqrstuvwxyz"},
#elif TEST_INVALID_PTP_KEYS == 3
{2, "abcdefghijklmnopqrstuvwxyz123456"},
#elif TEST_INVALID_PTP_KEYS == 4
{0, "abcdefghijklmnopqrstuvwxyz123456"},
#elif TEST_INVALID_PTP_KEYS == 5
{1, "abcdefghijklmnopqrstuvwxyz12345!"},
#elif TEST_INVALID_PTP_KEYS == 6
{1, "abcdefghijklmnopqrstuvwxyz123456"}, {2, "123456abcdefghijklmnopqrstuvwxyz"},
{3, "abcdefghijklmnopqrstuvwxyz123456"}, {4, "abcdefghijklmnopqrstuvwxyz123456"},
{5, "abcdefghijklmnopqrstuvwxyz123456"},
#elif TEST_INVALID_PTP_KEYS == 7
{1, "abcdefghijklmnopqrstuvwxyz12345"},
#elif TEST_INVALID_PTP_KEYS == 8
{1, {'a','a','a','a','a','a','a','a','a','a','a','a','a','a','a','a',
     'a','a','a','a','a','a','a','a','a','a','a','a','a','a','a','a','a'}},
#elif TEST_INVALID_PTP_KEYS == 9
{1, "abcdefghijklmnopqrstuvwxyz12345\\x80"},
#else
{1, "abcdefghijklmnopqrstuvwxyz123456"}, {2, "123456abcdefghijklmnopqrstuvwxyz"},
#endif
};
#endif
`);
write("webui_key_settings_stub.h", `#pragma once
#include <atomic>
#include <cstddef>
#include <iterator>
#include "auth_settings.h"
// Host substitute for main/custom/webui/key_settings.h: with no saved WebUI keys, the
// effective keys are the compiled key tables selected by this test variant.
namespace webui
{
struct HostKeyView
{
  const symmetric_key_t *items;
  size_t count;
  const symmetric_key_t *begin() const { return items; }
  const symmetric_key_t *end() const { return items + count; }
  size_t size() const { return count; }
  const symmetric_key_t &operator[](size_t index) const { return items[index]; }
};
template <typename Keys> struct HostKeyList
{
  const Keys &keys;
  HostKeyView entries() const { return {std::data(keys), std::size(keys)}; }
};
struct HostKeySettings
{
  HostKeyList<decltype(ntp_symmetric_keys)> ntp{ntp_symmetric_keys};
  HostKeyList<decltype(ptp_l2_symmetric_keys)> ptp{ptp_l2_symmetric_keys};
  uint32_t ptp_active = PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID;
};
inline const HostKeySettings &effective_keys()
{
  static const HostKeySettings keys;
  return keys;
}
// Host stand-in for the live WebUI active-key value; tests store a new ID to rotate signing.
inline std::atomic<uint32_t> host_ptp_active_key{PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID};
inline uint32_t effective_ptp_active_key() { return host_ptp_active_key.load(); }
inline void publish_ptp_active_key(uint32_t id) { host_ptp_active_key.store(id); }
}
`);
for (const protocol of ["ntp", "ptp_l2"])
  write(`${protocol}_auth_under_test.cpp`, fs.readFileSync(path.join(root, "main", "custom", `${protocol}_auth.cpp`), "utf8")
    .replace('"ESP32TimeServerSettings.h"', '"auth_settings.h"')
    .replace('"webui/key_settings.h"', '"webui_key_settings_stub.h"'));
const vector = Buffer.alloc(70);
vector[0] = 1; vector[1] = 0x12; vector[3] = 70;
vector[20] = 1; vector[29] = 1; vector[31] = 7; vector[32] = 1;
vector.writeUInt16BE(0x8009, 44); vector[47] = 22; vector[48] = 1; vector[53] = 1;
const icv = crypto.createHmac("sha256", "abcdefghijklmnopqrstuvwxyz123456").update(vector.subarray(0, 54)).digest().subarray(0, 16);
const rotated = Buffer.from(vector);
rotated[53] = 2;
crypto.createHmac("sha256", "123456abcdefghijklmnopqrstuvwxyz").update(rotated.subarray(0, 54)).digest().copy(rotated, 54, 0, 16);
const ntpVector = Buffer.alloc(48); ntpVector[0] = 0x23;
const ntpDigest = crypto.createHash("sha256").update("abcdefghijklmnopqrstuvwxyz123456").update(ntpVector).digest().subarray(0, 20);
write("auth_vectors.h", [
  ["EXPECTED_PTP_ICV", icv], ["ROTATED_PTP_PACKET", rotated], ["EXPECTED_NTP_DIGEST", ntpDigest],
].map(([name, bytes]) => `static constexpr uint8_t ${name}[] = {${[...bytes].join(",")}};`).join("\n"));
const authCases = [
  ...[0, 1].flatMap(ntpRequired => [0, 1].map(ptpRequired => ({ ntpRequired, ptpRequired }))),
  ...[0, 1].flatMap(ptpRequired => [
    ...[1, 2, 3, 4, 5, 6, 7, 8, 9].map(invalid => ({ ptpRequired, invalid })),
    { ptpRequired, empty: 1 }, { ptpRequired, initFailure: 1 },
    { ptpRequired, importFailure: 1 }, { ptpRequired, importFailure: 2 },
    { ptpRequired, array: 1 },
  ]),
];
for (const [index, { ntpRequired = 0, ptpRequired = 0, invalid = 0, empty = 0,
  initFailure = 0, importFailure = 0, array = 0 }] of authCases.entries()) {
  const name = `auth-${index}`;
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/std:c++17",
    `/DNTP_AUTHENTICATION_REQUIRED=${ntpRequired}`, `/DPTP_L2_AUTHENTICATION_REQUIRED=${ptpRequired}`,
    `/DTEST_INVALID_PTP_KEYS=${invalid}`, `/DTEST_EMPTY_PTP_KEYS=${empty}`,
    `/DTEST_PTP_INIT_FAILURE=${initFailure}`, `/DTEST_PTP_IMPORT_FAILURE=${importFailure}`,
    `/DTEST_PTP_ARRAY_CONTAINER=${array}`, `/I${out}`, `/I${__dirname}`, `/I${path.join(root, "main", "custom")}`,
    path.join(__dirname, "auth_test.cpp"), path.join(out, "ntp_auth_under_test.cpp"),
    path.join(out, "ptp_l2_auth_under_test.cpp"), `/Fe${name}.exe`]);
  run(path.join(out, `${name}.exe`), []);
}
if (process.argv.includes("--auth-only")) process.exit(0);
run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
  path.join(__dirname, "ptp_host_tests.cpp"), "/Feptp-host-tests.exe"]);
run(path.join(out, "ptp-host-tests.exe"), []);
run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
  path.join(__dirname, "ptp_master_selection_test.cpp"), "/Feptp-master-selection-tests.exe"]);
run(path.join(out, "ptp-master-selection-tests.exe"), []);
for (const [enabled, required, selection, empty = 0, invalid = 0] of [
  [0, 0, 0], [0, 0, 1], [1, 0, 0], [1, 0, 1], [1, 1, 0], [1, 1, 1],
  [1, 0, 0, 1], [1, 0, 1, 1], [1, 1, 0, 1], [1, 1, 1, 1],
  [1, 0, 1, 0, 1], [1, 1, 1, 0, 1],
]) {
  const name = `ptp-service-auth-${enabled}-required-${required}-selection-${selection}-empty-${empty}-invalid-${invalid}`;
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/wd4456", "/std:c++17", `/I${out}`,
    `/I${path.join(root, "main", "custom")}`, `/DPTP_L2_AUTHENTICATION_ENABLED=${enabled}`,
    `/DPTP_L2_AUTHENTICATION_REQUIRED=${required}`,
    `/DTEST_EMPTY_PTP_KEYS=${empty}`, `/DTEST_INVALID_PTP_KEYS=${invalid}`,
    `/DPTP_L2_MASTER_SELECTION_ENABLED=${selection}`,
    path.join(__dirname, "ptp_service_test.cpp"),
    path.join(out, "ptp_l2_auth_under_test.cpp"), `/Fe${name}.exe`]);
  run(path.join(out, `${name}.exe`), []);
}
run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4127", "/std:c++20", `/I${out}`,
  path.join(__dirname, "ptp_l3_udp_test.cpp"), "/Feptp-l3-udp-tests.exe"]);
run(path.join(out, "ptp-l3-udp-tests.exe"), []);
if (process.argv.includes("--ptp-only")) process.exit(0);
runWebUiTests();
run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
  path.join(__dirname, "leap_seconds_test.cpp"), "/Feleap-seconds-tests.exe"]);
run(path.join(out, "leap-seconds-tests.exe"), []);
for (const [target, minimum] of [["p4", 300], ["p4", 0], ["s31", 0]]) {
  const name = `pps-capture-${target}-${minimum}`;
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17", `/I${out}`,
    `/DCONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
    `/DCONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`,
    `/DCONFIG_ESP32P4_REV_MIN_FULL=${minimum}`,
    path.join(__dirname, "pps_capture_test.cpp"), `/Fe${name}.exe`]);
  run(path.join(out, `${name}.exe`), []);
}
const mqttLimitSetting = name => {
  const match = settingsTemplate.match(new RegExp(`static constexpr size_t ${name} = (\\d+);`));
  if (!match) throw new Error(`${name} not found in the settings template`);
  return Number(match[1]);
};
const mqttNtpClientLimit = mqttLimitSetting("MQTT_NTP_CLIENT_REPORT_LIMIT");
run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17", `/I${path.join(root, "main", "custom")}`,
  path.join(__dirname, "mqtt_queue_test.cpp"), "/Femqtt-queue-tests.exe"]);
run(path.join(out, "mqtt-queue-tests.exe"), []);
for (const [ntp, l2, l3] of [[1, 0, 0], [0, 1, 0], [0, 0, 1],
[1, 1, 0], [1, 0, 1], [0, 1, 1], [1, 1, 1]]) {
  const ptp = l2 || l3;
  // PTP services are runtime-selectable, so the follower table always covers L2 plus both L3 UDP families.
  const mqttPtpClientLimit = mqttL2FollowerCapacity + mqttL3FollowerCapacity * 2;
  for (const details of [0, 1]) {
    const name = `mqtt-${ntp}-${l2}-${l3}-${details}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4505", "/wd4127", "/std:c++17",
      `/DNTP_SERVER_ENABLED=${ntp}`, `/DPTP_L2_SERVER_ENABLED=${l2}`,
      `/DPTP_L3_SERVER_ENABLED=${l3}`, `/DPTP_ENABLED=${ptp}`, "/DdebugEnabled=0",
      "/DNTP_AUTHENTICATION_ENABLED=1", "/DMQTT_DISTINGUISH_AUTHENTICATED_REPORTING_ENABLED=1",
      `/DMQTT_CLIENT_REPORTING_ENABLED=${details}`, `/DMQTT_MEMORY_REPORTING_ENABLED=${details}`,
      `/DMQTT_HISTORICAL_REPORTING_ENABLED=${details}`, `/I${out}`, `/I${path.join(root, "main", "custom")}`,
      path.join(__dirname, "mqtt_report_test.cpp"), `/Fe${name}.exe`]);
    const result = spawnSync(path.join(out, `${name}.exe`), [], { encoding: "utf8" });
    if (result.error) throw result.error;
    if (result.status !== 0) throw new Error(result.stderr || `Report test failed: ${name}`);
    const reports = result.stdout.trim().split(/\r?\n/).map(line => JSON.parse(line));
    if (reports.length !== 6) throw new Error("Missing report snapshots");
    for (const report of reports) {
      if (("ntp" in report.this_period) !== Boolean(ntp) ||
        ("ptp" in report.this_period) !== Boolean(ptp) ||
        ("clients" in report.this_period) || ("clients_overflown" in report.this_period) ||
        (ntp && (("clients" in report.this_period.ntp) !== Boolean(details) ||
          ("clients_overflown" in report.this_period.ntp) !== Boolean(details))))
        throw new Error(`Wrong protocol report shape: ${name}`);
    }
    if (ntp && details &&
      (reports[4].this_period.ntp.clients.length !== 10 ||
        reports[5].this_period.ntp.clients.length !== mqttNtpClientLimit ||
        reports[5].this_period.ntp.clients.some(client => client.address.length !== 45)))
      throw new Error(`Missing maximum-size IPv6 client reports: ${name}`);
    if (ptp) {
      const followers = reports.map(report => report.this_period.ptp);
      if (followers[0].followers.current !== mqttPtpClientLimit ||
        followers[0].followers.max !== mqttPtpClientLimit ||
        followers[0].follower_overflow_drops !== 1 ||
        followers[1].followers.min !== mqttPtpClientLimit || followers[1].follower_overflow_drops !== 0 ||
        followers[2].followers.current !== 0 || followers[3].followers.current !== 0 ||
        followers[0].clients.length !== mqttPtpClientLimit ||
        followers[0].clients.some(client => client.active_entire_period !== false) ||
        followers[1].clients.some(client => client.active_entire_period !== true) ||
        followers[2].clients.some(client => client.active_entire_period !== false) ||
        followers[3].clients.some(client => client.active_entire_period !== false) ||
        followers[4].clients.length !== mqttPtpClientLimit ||
        followers[5].clients.length !== mqttPtpClientLimit ||
        followers[0].clients[0].mac !== "00:00:00:00:00:00")
        throw new Error(`Wrong follower lifecycle snapshots: ${name}`);
    }
    console.log(`PASS: ${name} JSON shape, frozen snapshots, expiry, withdrawal and buffer bounds`);
  }
}
run("cl.exe", ["/nologo", "/W4", "/WX", "/std:c11", "/TC", "/c",
  `/I${out}`, path.join(root, "main", "custom", "ntp_cache.c"), "/Focache.obj"]);
runNetworkModeTests();
for (const debug of [0, 1]) {
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4505", "/std:c++17",
    `/DdebugEnabled=${debug}`, `/I${out}`, `/I${path.join(root, "main", "custom")}`,
    path.join(__dirname, "test.cpp"), "cache.obj", `/Fetests-debug-${debug}.exe`]);
  run(path.join(out, `tests-debug-${debug}.exe`), []);
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
    `/DdebugEnabled=${debug}`, `/I${out}`,
    path.join(__dirname, "startup_test.cpp"), `/Festartup-debug-${debug}.exe`]);
  run(path.join(out, `startup-debug-${debug}.exe`), []);
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
    `/DdebugEnabled=${debug}`, `/I${out}`, `/I${path.join(root, "main", "custom")}`,
    path.join(__dirname, "sync_test.cpp"), `/Fesync-debug-${debug}.exe`]);
  run(path.join(out, `sync-debug-${debug}.exe`), []);
  for (const freeRunning of [0, 1]) {
    const name = `timestamps-debug-${debug}-free-${freeRunning}`;
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
      `/DdebugEnabled=${debug}`, `/DPTP_FREE_RUNNING=${freeRunning}`, `/I${out}`,
      path.join(__dirname, "timestamp_test.cpp"), `/Fe${name}.exe`]);
    run(path.join(out, `${name}.exe`), []);
  }
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
    `/DdebugEnabled=${debug}`, `/I${out}`,
    path.join(__dirname, "transport_test.cpp"), `/Fetransport-debug-${debug}.exe`]);
  run(path.join(out, `transport-debug-${debug}.exe`), []);
  for (const test of ["ingress", "load", "recovery"]) {
    run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/std:c++17",
      `/DdebugEnabled=${debug}`, `/I${out}`,
      path.join(__dirname, `${test}_test.cpp`), `/Fe${test}-debug-${debug}.exe`]);
    run(path.join(out, `${test}-debug-${debug}.exe`), []);
  }
  runNetworkTests(debug);
  run("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/wd4100", "/std:c++17",
    `/DdebugEnabled=${debug}`, `/I${out}`,
    path.join(__dirname, "restart_test.cpp"), `/Ferestart-debug-${debug}.exe`]);
  run(path.join(out, `restart-debug-${debug}.exe`), []);
}

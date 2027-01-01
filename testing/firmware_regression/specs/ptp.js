const crypto = require("node:crypto");
const fs = require("node:fs");
const path = require("node:path");

function writeFile(file, text) {
  fs.mkdirSync(path.dirname(file), { recursive: true });
  if (!fs.existsSync(file) || fs.readFileSync(file, "utf8") !== text) fs.writeFileSync(file, text);
}

// Reference HMAC-SHA256-128 (PTP) and SHA-256 (NTP) results computed independently of the firmware.
function writeAuthVectors(dir) {
  const vector = Buffer.alloc(70);
  vector[0] = 1; vector[1] = 0x12; vector[3] = 70;
  vector[20] = 1; vector[29] = 1; vector[31] = 7; vector[32] = 1;
  vector.writeUInt16BE(0x8009, 44); vector[47] = 22; vector[48] = 1; vector[53] = 1;
  const icv = crypto.createHmac("sha256", "abcdefghijklmnopqrstuvwxyz123456").update(vector.subarray(0, 54)).digest()
    .subarray(0, 16);
  const rotated = Buffer.from(vector);
  rotated[53] = 2;
  crypto.createHmac("sha256", "123456abcdefghijklmnopqrstuvwxyz").update(rotated.subarray(0, 54)).digest()
    .copy(rotated, 54, 0, 16);
  const ntpVector = Buffer.alloc(48);
  ntpVector[0] = 0x23;
  const ntpDigest = crypto.createHash("sha256").update("abcdefghijklmnopqrstuvwxyz123456").update(ntpVector).digest()
    .subarray(0, 20);
  writeFile(path.join(dir, "auth_vectors.h"), [
    ["EXPECTED_PTP_ICV", icv], ["ROTATED_PTP_PACKET", rotated], ["EXPECTED_NTP_DIGEST", ntpDigest],
  ].map(([name, bytes]) => `static constexpr uint8_t ${name}[] = {${[...bytes].join(",")}};`).join("\n") + "\n");
}

const authCases = [
  ...[0, 1].flatMap(ntpRequired => [0, 1].map(ptpRequired => ({ ntpRequired, ptpRequired }))),
  ...[0, 1].flatMap(ptpRequired => [
    ...[1, 2, 3, 4, 5, 6, 7, 8, 9].map(invalid => ({ ptpRequired, invalid })),
    { ptpRequired, empty: 1 }, { ptpRequired, initFailure: 1 },
    { ptpRequired, importFailure: 1 }, { ptpRequired, importFailure: 2 },
    // Former std::array key container; the WebUI key ring is now the only container.
    { ptpRequired, array: 1 },
  ]),
];

function runAuth({ out, build, runTest }) {
  const vectors = path.join(out, "auth_vectors");
  writeAuthVectors(vectors);
  for (const [index, { ntpRequired = 0, ptpRequired = 0, invalid = 0, empty = 0, initFailure = 0,
    importFailure = 0 }] of authCases.entries()) {
    // Case selections are a per-test header so that cases share compiled modules for each settings variant.
    const caseDir = path.join(out, "auth_cases", String(index));
    writeFile(path.join(caseDir, "auth_case.h"), [
      `#define TEST_INVALID_PTP_KEYS ${invalid}`, `#define TEST_EMPTY_PTP_KEYS ${empty}`,
      `#define TEST_PTP_INIT_FAILURE ${initFailure}`, `#define TEST_PTP_IMPORT_FAILURE ${importFailure}`, "",
    ].join("\n"));
    const settings = { ntpAuthenticationRequired: Boolean(ntpRequired), ptpL2AuthenticationRequired: Boolean(ptpRequired) };
    runTest(build({
      name: `auth-${index}`, settings, includes: [caseDir, vectors],
      // The oversized key table case compiles ptp_l2_auth.cpp into the test.
      modules: invalid === 6 ? ["ntp_auth.cpp"] : ["ntp_auth.cpp", "ptp_l2_auth.cpp"],
    }));
  }
}

const ptpServiceVariants = [
  [0, 0, 0], [0, 0, 1], [1, 0, 0], [1, 0, 1], [1, 1, 0], [1, 1, 1],
  [1, 0, 0, 1], [1, 0, 1, 1], [1, 1, 0, 1], [1, 1, 1, 1],
  [1, 0, 1, 0, 1], [1, 1, 1, 0, 1],
];

function runPtpService({ out, build, runTest }) {
  for (const [enabled, required, selection, empty = 0, invalid = 0] of ptpServiceVariants) {
    const name = `ptp-service-auth-${enabled}-required-${required}-selection-${selection}-empty-${empty}-invalid-${invalid}`;
    // Variant selections are a per-test header; the matching runtime defaults are settings.
    const caseDir = path.join(out, "ptp_service_cases", name);
    writeFile(path.join(caseDir, "ptp_service_case.h"), [
      `#define PTP_L2_AUTHENTICATION_ENABLED ${enabled}`, `#define PTP_L2_AUTHENTICATION_REQUIRED ${required}`,
      `#define PTP_L2_MASTER_SELECTION_ENABLED ${selection}`, `#define TEST_EMPTY_PTP_KEYS ${empty}`,
      `#define TEST_INVALID_PTP_KEYS ${invalid}`, "",
    ].join("\n"));
    const settings = {
      ptpL2AuthenticationEnabled: Boolean(enabled), ptpL2AuthenticationRequired: Boolean(required),
      ptpL2MasterSelectionEnabled: Boolean(selection),
    };
    runTest(build({ name, settings, includes: [caseDir], modules: ["ptp_l2_auth.cpp"] }));
  }
}

module.exports = [
  { name: "auth", sources: ["auth_test.cpp", "auth_crypto_fixture.cpp"], run: runAuth },
  { name: "ptp-host", sources: ["ptp_host_tests.cpp"] },
  { name: "ptp-master-selection", sources: ["ptp_master_selection_test.cpp"] },
  { name: "ptp-service", sources: ["ptp_service_test.cpp", "auth_crypto_fixture.cpp"], run: runPtpService },
  { name: "ptp-l3-udp", sources: ["ptp_l3_udp_test.cpp"], modules: ["ptp/ptp_common.cpp"] },
];

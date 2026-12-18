// Syntax-check feature combinations using an existing ESP-IDF build's real compiler and flags.
const fs = require("node:fs");
const path = require("node:path");
const { spawnSync } = require("node:child_process");
const root = path.resolve(__dirname, "..", "..");
if (!process.argv[2] || !process.argv[3])
  throw new Error("Usage: node check_build_variants.js <idf-build-directory> <output-directory>");
const build = path.resolve(process.argv[2]);
const out = path.resolve(process.argv[3]);
fs.mkdirSync(out, { recursive: true });
const entries = JSON.parse(fs.readFileSync(path.join(build, "compile_commands.json"), "utf8"));
const entry = entries.find(e => path.resolve(e.file) === path.join(root, "main", "main.cpp"));
if (!entry) throw new Error("main.cpp compilation command not found");
const oteEntry = entries.find(e => path.resolve(e.file) === path.join(root, "main", "custom", "native_ote.cpp"));
if (!oteEntry) throw new Error("native_ote.cpp compilation command not found");
const webuiEntry = entries.find(e => path.resolve(e.file) === path.join(root, "main", "custom", "webui", "webui.cpp"));
const space = entry.command.indexOf(" ");
const compiler = entry.command.slice(0, space);
const options = entry.command.slice(space + 1).replace(/ -o .+$/, "") + ` -I${quoted(__dirname)}`;
const copiedCustomIncludes = `-iquote ${quoted(path.join(root, "main", "custom"))}`;
const source = fs.readFileSync(path.join(root, "main", "main.cpp"), "utf8");
const settingsTemplate = fs.readFileSync(path.join(root, "main", "DoNotPublish",
  "ESP32TimeServerSettings - Github.h"), "utf8");
const expectedSecretsIncludes = [
  '#include "DoNotPublish/ESP32TimeServerSettingsSecrets.h"',
  '#include "ESP32TimeServerSettingsSecrets.h"',
];
const secretIncludes = settingsTemplate.match(/^\s*#include\s+["<](?:DoNotPublish[\\/][^">]+|ESP32TimeServerSettingsSecrets\.h)[">]/gm) || [];
if (secretIncludes.length !== 1 || !expectedSecretsIncludes.includes(secretIncludes[0].trim()))
  throw new Error("The shareable settings template must include only the expected testable secrets header");
const settings = settingsTemplate.replace(secretIncludes[0].trim(), '#include "build_variants_secrets.h"');
const oteSource = fs.readFileSync(oteEntry.file, "utf8");
const diagnosticNames = ["determine_stack_sizes", "health_check"];
const diagnosticSources = Object.fromEntries(diagnosticNames.map(name => [
  name, fs.readFileSync(path.join(root, "main", "custom", `${name}.cpp`), "utf8")
]));
const diagnosticHeaders = Object.fromEntries(diagnosticNames.map(name => [
  name, fs.readFileSync(path.join(root, "main", "custom", `${name}.h`), "utf8")
]));
const variants = [
  ...(webuiEntry ? [
    {
      name: "webui-all-transports", flags: {
        ntpServerEnabled: true, ptpL2ServerEnabled: true, ptpL3ServerEnabled: true,
        mqttEnabled: true, oteUpdatesEnabled: true, lcdEnabled: true
      }, webui: true
    },
    {
      name: "webui-ntp-without-mqtt-nmea", flags: {
        ntpServerEnabled: true, ptpL2ServerEnabled: false, ptpL3ServerEnabled: false,
        mqttEnabled: false, oteUpdatesEnabled: false, ubloxCompliantGnssReceiverEnabled: false,
        lcdEnabled: false
      }, webui: true
    },
    {
      name: "webui-no-ip", preferIPvX: 7, flags: {
        ntpServerEnabled: false, ptpL2ServerEnabled: true, ptpL3ServerEnabled: false,
        mqttEnabled: false, oteUpdatesEnabled: false
      }, webui: true
    },
  ] : []),
  ...[0, 1, 2, 4, 6, 8, 9].flatMap(preferIPvX => [
    {
      name: `udp-only-ip-${preferIPvX}`, preferIPvX, flags: {
        ntpServerEnabled: false, ptpL2ServerEnabled: false, ptpL3ServerEnabled: true,
        mqttEnabled: false, oteUpdatesEnabled: false, STARTUP_HEALTH_TEST_ENABLED: 1,
        debugEnabled: 1, calculateStackSizesEnabled: true
      }
    },
    {
      name: `all-transports-ip-${preferIPvX}`, preferIPvX, flags: {
        ntpServerEnabled: true, ptpL2ServerEnabled: true, ptpL3ServerEnabled: true
      }
    }
  ]),
  { name: "ntp-udp", flags: { ptpL2ServerEnabled: false, ptpL3ServerEnabled: true } },
  {
    name: "udp-independent-of-l2-auth", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: false, ptpL3ServerEnabled: true,
      ptpL2AuthenticationEnabled: false, ptpL2AuthenticationRequired: true
    }
  },
  { name: "l2-udp", flags: { ntpServerEnabled: false, ptpL3ServerEnabled: true } },
  // Time-service settings are runtime variables: invalid initial values compile and are corrected at startup.
  {
    name: "l2-only-mode-runtime-corrected", preferIPvX: 7,
    flags: {
      ntpServerEnabled: true, ptpL2ServerEnabled: false, ptpL3ServerEnabled: true,
      mqttEnabled: false, oteUpdatesEnabled: false
    }
  },
  {
    name: "invalid-time-settings-runtime-corrected", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: false, ptpL3ServerEnabled: false,
      ntpAuthenticationEnabled: false, ntpAuthenticationRequired: true,
      ptpL2AuthenticationEnabled: false, ptpL2AuthenticationRequired: true,
      ptpL3UdpDomain: 128, ptpL2Domain: -1
    }
  },
  { name: "default", flags: {} },
  { name: "lcd-20x2", flags: { lcdEnabled: true, lcdRows: 2, lcdCentreDisplay: true, lcdShowDateBeforeTime: false, uptimeRestartButtonEnabled: true }, webui: !!webuiEntry },
  { name: "mqtt-no-tf", flags: { mqttEnabled: true, mqttUseTFCard: false } },
  { name: "ptp-legacy-selection", flags: { ptpL2MasterSelectionEnabled: false } },
  {
    name: "ptp-legacy-selection-auth", flags: {
      ptpL2MasterSelectionEnabled: false,
      ptpL2AuthenticationEnabled: true, ptpL2AuthenticationRequired: true
    }
  },
  { name: "ptp-selection-capacity-limit", flags: { ptpL2ForeignMasterCapacity: 32 } },
  {
    name: "invalid-ptp-selection-capacity", flags: { ptpL2ServerEnabled: true, ptpL2ForeignMasterCapacity: 0 },
    rejected: true, error: /PTP foreign-master capacities must be between 1 and 32/
  },
  { name: "ptp-auth-mixed", flags: { ptpL2AuthenticationEnabled: true } },
  {
    name: "ptp-auth-required", flags: {
      ptpL2AuthenticationEnabled: true,
      ptpL2AuthenticationRequired: true
    }
  },
  {
    name: "ntp-auth-required", flags: {
      ntpAuthenticationEnabled: true,
      ntpAuthenticationRequired: true, ptpL2AuthenticationEnabled: true
    }
  },
  {
    name: "both-auth-required-health", flags: {
      ntpAuthenticationEnabled: true,
      ntpAuthenticationRequired: true, ptpL2AuthenticationEnabled: true,
      ptpL2AuthenticationRequired: true, STARTUP_HEALTH_TEST_ENABLED: 1
    }
  },
  {
    name: "ptp-auth-only", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: true,
      ntpAuthenticationEnabled: false, ptpL2AuthenticationEnabled: true
    }
  },
  {
    name: "ntp-only", flags: {
      ntpServerEnabled: true, ptpL2ServerEnabled: false,
      STARTUP_HEALTH_TEST_ENABLED: 1
    }
  },
  {
    name: "ptp-only", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: true,
      STARTUP_HEALTH_TEST_ENABLED: 1
    }
  },
  {
    name: "ptp-only-minimal", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: true,
      mqttEnabled: false, oteUpdatesEnabled: false, ntpAuthenticationEnabled: false,
      lcdEnabled: true, debugEnabled: 1,
      STARTUP_HEALTH_TEST_ENABLED: 1, calculateStackSizesEnabled: true
    }, preferIPvX: 7
  },
  {
    name: "ptp-only-with-ip", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: true,
      mqttEnabled: false, oteUpdatesEnabled: false
    }, preferIPvX: 0
  },
  // Optional features are runtime variables: L2-only mode turns OTE and MQTT off at startup.
  {
    name: "l2-only-features-runtime-corrected", flags: {
      ntpServerEnabled: false, ptpL2ServerEnabled: true, mqttEnabled: true, oteUpdatesEnabled: true
    }, preferIPvX: 7
  },
  { name: "ipv4-only", flags: {}, preferIPvX: 1 },
  { name: "ipv6-only", flags: {}, preferIPvX: 2 },
  ...[0, 1, 2].map(mqttQos => ({
    name: `mqtt-qos-${mqttQos}`, flags: { mqttEnabled: true }, mqttQos
  })),
  ...[0, 1, 2].map(mqttQos => ({
    name: `external-tf-qos-${mqttQos}`, flags: {
      S31_EXTERNAL_TF_CARD_ENABLED: 1, mqttEnabled: true, debugEnabled: 1,
      lcdEnabled: true, uptimeRestartButtonEnabled: true,
      rgbLedModule: 2
    }, mqttQos
  })),
  {
    name: "external-tf-no-mqtt", flags: {
      S31_EXTERNAL_TF_CARD_ENABLED: 1, mqttEnabled: false
    }
  },
  {
    name: "debug-lcd-ubx-loopback", flags: {
      debugEnabled: 1, lcdEnabled: true,
      uptimeRestartButtonEnabled: true, ubloxCompliantGnssReceiverEnabled: true
    }, loopback: true
  },
  {
    name: "ky016", flags: {
      debugEnabled: 1, rgbLedModule: 3, lcdEnabled: true
    }
  },
  {
    name: "ws2812", flags: {
      rgbLedModule: 1
    }
  },
  {
    name: "minimal", flags: {
      mqttEnabled: false, oteUpdatesEnabled: false,
      ntpAuthenticationEnabled: false, rgbLedModule: 0,
      PPS_ISR_LATENCY_AUTO: 0, NTP_HW_TX_TIMESTAMPS: 0
    }
  },
  {
    name: "legacy-calibration", flags: {
      debugEnabled: 1, PTP_FREE_RUNNING: 0,
      PTP_LATENCY_AUTO: 1, FINE_LOCAL_TIMEBASE: 0, lcdEnabled: true
    }
  },
  { name: "legacy-no-calibration", flags: { PTP_FREE_RUNNING: 0, PPS_ISR_LATENCY_AUTO: 0 } },
  {
    name: "health-and-stack-diagnostics", flags: {
      debugEnabled: 1,
      STARTUP_HEALTH_TEST_ENABLED: 1, calculateStackSizesEnabled: true
    }
  },
  {
    name: "health-no-auth-or-mqtt", flags: {
      STARTUP_HEALTH_TEST_ENABLED: 1, debugEnabled: 1,
      calculateStackSizesEnabled: true, ntpAuthenticationEnabled: false,
      mqttEnabled: false
    }
  },
  {
    name: "health-no-auth", flags: {
      STARTUP_HEALTH_TEST_ENABLED: 1,
      ntpAuthenticationEnabled: false
    }
  },
  {
    name: "health-no-client-reporting", flags: {
      STARTUP_HEALTH_TEST_ENABLED: 1,
      mqttClientReportingEnabled: false
    }
  },
  {
    name: "stack-without-debug", flags: {
      debugEnabled: 0,
      calculateStackSizesEnabled: true
    }
  },
  {
    name: "legacy-offset-measurement-off", flags: {
      debugEnabled: 1,
      PTP_FREE_RUNNING: 0, PTP_OFFSET_MEASUREMENT: 0
    }
  },
  {
    name: "non-ublox-lcd", flags: {
      debugEnabled: 1,
      ubloxCompliantGnssReceiverEnabled: false, lcdEnabled: true
    }
  },
  {
    name: "non-ublox-quiet", flags: {
      debugEnabled: 0,
      ubloxCompliantGnssReceiverEnabled: false, lcdEnabled: false
    }
  },
  {
    name: "delayed-psram", flags: {},
    sdkDefines: ["CONFIG_SPIRAM=1", "CONFIG_SPIRAM_BOOT_INIT=0", "CONFIG_SPIRAM_BOOT_HW_INIT=1",
      "CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=1", "CONFIG_SPIRAM_USE_MALLOC=1",
      "CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384"]
  },
  {
    name: "delayed-psram-isr-iram", flags: {},
    sdkDefines: ["CONFIG_SPIRAM=1", "CONFIG_SPIRAM_BOOT_INIT=0", "CONFIG_SPIRAM_BOOT_HW_INIT=1",
      "CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=1", "CONFIG_SPIRAM_USE_MALLOC=1",
      "CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384", "CONFIG_ARDUINO_ISR_IRAM=1"]
  },
  {
    name: "delayed-psram-without-protection", flags: {},
    sdkDefines: ["CONFIG_SPIRAM=1", "CONFIG_SPIRAM_BOOT_INIT=0", "CONFIG_SPIRAM_BOOT_HW_INIT=1",
      "CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=0"],
    rejected: true, error: /Delayed PSRAM initialization requires CONFIG_SPIRAM_BOOT_HW_INIT/
  },
  {
    name: "delayed-psram-without-boot-hardware", flags: {},
    sdkDefines: ["CONFIG_SPIRAM=1", "CONFIG_SPIRAM_BOOT_INIT=0", "CONFIG_SPIRAM_BOOT_HW_INIT=0",
      "CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=1"],
    rejected: true, error: /Delayed PSRAM initialization requires CONFIG_SPIRAM_BOOT_HW_INIT/
  },
];
// debugEnabled is a compile-time bool; other uppercase names are build-time macros.
// CamelCase names are runtime settings (initial variable values) or capacities.
function configure(text, flags) {
  for (const [name, value] of Object.entries(flags)) {
    if (name === "debugEnabled")
      text = text.replace(/(static constexpr bool debugEnabled = )false;/g, `$1${Boolean(value)};`);
    else if (/^[a-z]/.test(name))
      text = text.replace(new RegExp(`((?:inline|static constexpr) [\\w:<>]+ ${name})(?: = [^;]+|\\{[^}]*\\});`, "g"), `$1 = ${value};`);
    else
      text = text.replace(new RegExp(`(#define ${name} )\\d+`, "g"), `$1${value}`);
  }
  return text;
}
function quoted(value) { return `"${value.replace(/\\/g, "\\\\")}"`; }
for (const variant of variants) {
  const header = path.join(out, `${variant.name}_settings.h`);
  let headerText = configure(settings, { ptpL3ServerEnabled: false, ...variant.flags });
  for (const [name, value] of Object.entries(variant.flags))
    if (/^[a-z]/.test(name) &&
      !headerText.includes(`${name} = ${name === "debugEnabled" ? Boolean(value) : value};`))
      throw new Error(`Runtime setting ${name} not found in the settings template`);
  if (variant.preferIPvX !== undefined)
    headerText = headerText.replace(/(PreferIPvX = )\d+/, `$1${variant.preferIPvX}`);
  if (variant.mqttQos !== undefined) {
    if (!/(MQTT_QOS = )\d+/.test(headerText))
      throw new Error("MQTT_QOS setting not found");
    headerText = headerText.replace(/(MQTT_QOS = )\d+/, `$1${variant.mqttQos}`);
  }
  if (variant.loopback) headerText = headerText.replace("PTPPPSLoopbackPin = -1", "PTPPPSLoopbackPin = 23");
  fs.writeFileSync(header, headerText);
  const diagnosticHeaderPaths = Object.fromEntries(diagnosticNames.map(name => [
    name, path.join(out, `${variant.name}_${name}.h`)
  ]));
  function diagnosticIncludes(text) {
    for (const name of diagnosticNames)
      text = text.replace(new RegExp(`"(?:custom/)?${name}\\.h"`, "g"),
        `"${diagnosticHeaderPaths[name]}"`);
    return text.replace('"ESP32TimeServerSettings.h"', `"${header}"`);
  }
  for (const name of diagnosticNames)
    fs.writeFileSync(diagnosticHeaderPaths[name],
      diagnosticIncludes(configure(diagnosticHeaders[name], variant.flags)));
  const file = path.join(out, `${variant.name}.cpp`);
  fs.writeFileSync(file, diagnosticIncludes(configure(source, variant.flags)));
  const response = path.join(out, `${variant.name}.rsp`);
  const sdkDefines = (variant.sdkDefines || []).map(definition => `-D${definition}`).join(" ");
  fs.writeFileSync(response, `${options} ${sdkDefines} -fsyntax-only ${quoted(file)}`);
  const result = spawnSync(compiler, [`@${response}`], { cwd: entry.directory, encoding: "utf8" });
  if (result.error) throw result.error;
  if (variant.rejected) {
    if (result.status === 0 || !(variant.error || /At least one time service.*must be enabled/).test(result.stderr))
      throw new Error(`Invalid configuration was not explicitly rejected: ${variant.name}`);
    console.log(`PASS: ${variant.name} rejected`);
    continue;
  }
  if (result.status !== 0) {
    process.stderr.write(result.stderr);
    process.exit(result.status || 1);
  }
  // Both authentication modules are always built because services and authentication are selected at runtime.
  for (const protocol of ["ntp", "ptp_l2"]) {
    const authFile = path.join(out, `${variant.name}_${protocol}_auth.cpp`);
    fs.writeFileSync(authFile, fs.readFileSync(path.join(root, "main", "custom", `${protocol}_auth.cpp`), "utf8")
      .replace('"ESP32TimeServerSettings.h"', `"${header}"`)
      .replace(`"${protocol}_auth.h"`, `"${path.join(root, "main", "custom", `${protocol}_auth.h`)}"`));
    const authResponse = path.join(out, `${variant.name}_${protocol}_auth.rsp`);
    fs.writeFileSync(authResponse, `${options} ${copiedCustomIncludes} -fsyntax-only ${quoted(authFile)}`);
    const authResult = spawnSync(compiler, [`@${authResponse}`], { cwd: entry.directory, encoding: "utf8" });
    if (authResult.error) throw authResult.error;
    if (authResult.status !== 0) {
      process.stderr.write(authResult.stderr);
      process.exit(authResult.status || 1);
    }
  }
  for (const name of diagnosticNames) {
    const diagnosticFile = path.join(out, `${variant.name}_${name}.cpp`);
    fs.writeFileSync(diagnosticFile, diagnosticIncludes(diagnosticSources[name])
      .replace('"ntp_auth.h"', `"${path.join(root, "main", "custom", "ntp_auth.h")}"`));
    const diagnosticResponse = path.join(out, `${variant.name}_${name}.rsp`);
    fs.writeFileSync(diagnosticResponse, `${options} -fsyntax-only ${quoted(diagnosticFile)}`);
    const diagnosticResult = spawnSync(compiler, [`@${diagnosticResponse}`],
      { cwd: entry.directory, encoding: "utf8" });
    if (diagnosticResult.error) throw diagnosticResult.error;
    if (diagnosticResult.status !== 0) {
      process.stderr.write(diagnosticResult.stderr);
      process.exit(diagnosticResult.status || 1);
    }
  }
  const oteFile = path.join(out, `${variant.name}_ote.cpp`);
  fs.writeFileSync(oteFile, oteSource
    .replace('"ESP32TimeServerSettings.h"', `"${header}"`)
    .replace('"native_ote.h"', `"${path.join(root, "main", "custom", "native_ote.h")}"`));
  const oteSpace = oteEntry.command.indexOf(" ");
  const oteCompiler = oteEntry.command.slice(0, oteSpace);
  const oteOptions = oteEntry.command.slice(oteSpace + 1).replace(/ -o .+$/, "") + ` -I${quoted(__dirname)}`;
  const oteResponse = path.join(out, `${variant.name}_ote.rsp`);
  fs.writeFileSync(oteResponse, `${oteOptions} ${copiedCustomIncludes} -fsyntax-only ${quoted(oteFile)}`);
  const oteResult = spawnSync(oteCompiler, [`@${oteResponse}`], { cwd: oteEntry.directory, encoding: "utf8" });
  if (oteResult.error) throw oteResult.error;
  if (oteResult.status !== 0) {
    process.stderr.write(oteResult.stderr);
    process.exit(oteResult.status || 1);
  }
  if (variant.webui) {
    const webuiDir = path.dirname(webuiEntry.file);
    const inventory = path.join(out, `${variant.name}_inventory.h`);
    fs.writeFileSync(inventory, diagnosticIncludes(fs.readFileSync(path.join(webuiDir, "inventory.h"), "utf8")));
    const webuiFile = path.join(out, `${variant.name}_webui.cpp`);
    fs.writeFileSync(webuiFile, fs.readFileSync(webuiEntry.file, "utf8").replace('"inventory.h"', `"${inventory}"`));
    const webuiSpace = webuiEntry.command.indexOf(" ");
    const webuiCompiler = webuiEntry.command.slice(0, webuiSpace);
    const webuiOptions = webuiEntry.command.slice(webuiSpace + 1).replace(/ -o .+$/, "");
    const webuiResponse = path.join(out, `${variant.name}_webui.rsp`);
    fs.writeFileSync(webuiResponse,
      `${webuiOptions} -I${quoted(webuiDir)} -I${quoted(__dirname)} -fsyntax-only ${quoted(webuiFile)}`);
    const webuiResult = spawnSync(webuiCompiler, [`@${webuiResponse}`], { cwd: webuiEntry.directory, encoding: "utf8" });
    if (webuiResult.error) throw webuiResult.error;
    if (webuiResult.status !== 0) {
      process.stderr.write(webuiResult.stderr);
      process.exit(webuiResult.status || 1);
    }
  }
  console.log(`PASS: ${variant.name}`);
}

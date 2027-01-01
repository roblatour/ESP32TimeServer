// Syntax-check feature combinations using an existing ESP-IDF build's real compiler and flags.
const fs = require("node:fs");
const path = require("node:path");
const { spawn } = require("node:child_process");
const os = require("node:os");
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
const webuiDirectory = path.join(root, "main", "custom", "webui");
const webuiSources = webuiEntry ? fs.readdirSync(webuiDirectory).filter(name => /\.(?:h|cpp)$/.test(name)).sort()
  .map(name => {
    const file = path.join(webuiDirectory, name);
    const unit = name.endsWith(".cpp") ? entries.find(e => path.resolve(e.file) === file) : undefined;
    if (name.endsWith(".cpp") && !unit) throw new Error(`webui/${name} compilation command not found`);
    return { name, text: fs.readFileSync(file, "utf8"), unit: unit && commandOf(unit) };
  }) : [];
function commandOf(compileEntry) {
  const space = compileEntry.command.indexOf(" ");
  return {
    compiler: compileEntry.command.slice(0, space),
    options: compileEntry.command.slice(space + 1).replace(/ -o .+$/, ""),
    directory: compileEntry.directory,
  };
}
const compiler = commandOf(entry).compiler;
const options = commandOf(entry).options + ` -I${quoted(__dirname)}`;
const copiedCustomIncludes = `-iquote ${quoted(path.join(root, "main", "custom"))}`;
// The application is main.cpp plus the modules in main/custom/<area>/. Each variant compiles a configured mirror of
// those files. The mirror root is searched first for quoted includes, so its "custom/..." headers and its
// ESP32TimeServerSettings.h replace the originals; other headers resolve to the repository unchanged.
const applicationAreas = ["core", "timing", "net", "ntp", "ptp", "gnss", "mqtt", "ui", "app"];
const applicationFiles = ["main.cpp", ...applicationAreas.flatMap(area =>
  fs.readdirSync(path.join(root, "main", "custom", area)).filter(name => /\.(?:h|cpp)$/.test(name)).sort()
    .map(name => path.join("custom", area, name)))];
const applicationSources = applicationFiles.map(relative => {
  const file = path.join(root, "main", relative);
  const unit = relative.endsWith(".cpp")
    ? entries.find(e => path.resolve(e.file) === file) : undefined;
  if (relative.endsWith(".cpp") && !unit) throw new Error(`${relative} compilation command not found`);
  return { relative, text: fs.readFileSync(file, "utf8"), unit: unit && commandOf(unit) };
});
const jobLimit = Math.max(1, Math.min(os.cpus().length, 32));
function compileAll(jobs) {
  const results = new Array(jobs.length);
  let next = 0;
  const worker = async () => {
    while (next < jobs.length) {
      const index = next++;
      const job = jobs[index];
      results[index] = await new Promise((resolve, reject) => {
        const child = spawn(job.compiler, [`@${job.response}`], { cwd: job.directory });
        let stderr = "";
        child.stderr.on("data", chunk => { stderr += chunk; });
        child.stdout.resume();
        child.on("error", reject);
        child.on("close", status => resolve({ name: job.name, status, stderr }));
      });
    }
  };
  return Promise.all(Array.from({ length: Math.min(jobLimit, jobs.length) }, worker)).then(() => results);
}
function failWith(result) {
  process.stderr.write(`${result.name}:\n${result.stderr}`);
  process.exit(result.status || 1);
}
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
async function checkVariant(variant) {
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
  const jobs = [];
  const sdkDefines = (variant.sdkDefines || []).map(definition => `-D${definition}`).join(" ");
  const mirror = path.join(out, variant.name, "main");
  fs.rmSync(path.join(out, variant.name), { recursive: true, force: true });
  fs.mkdirSync(path.join(mirror, "custom"), { recursive: true });
  fs.writeFileSync(path.join(mirror, "ESP32TimeServerSettings.h"), headerText);
  for (const name of diagnosticNames)
    fs.writeFileSync(path.join(mirror, "custom", `${name}.h`), configure(diagnosticHeaders[name], variant.flags));
  for (const { relative, text, unit } of applicationSources) {
    const file = path.join(mirror, relative);
    fs.mkdirSync(path.dirname(file), { recursive: true });
    fs.writeFileSync(file, configure(text, variant.flags));
    if (!unit) continue;
    const response = path.join(mirror, `${relative.replace(/[\\/]/g, "_")}.rsp`);
    fs.writeFileSync(response,
      `${unit.options} -iquote ${quoted(mirror)} -I${quoted(__dirname)} ${sdkDefines} -fsyntax-only ${quoted(file)}`);
    jobs.push({ name: relative, compiler: unit.compiler, directory: unit.directory, response });
  }
  if (variant.rejected) {
    const results = await compileAll(jobs);
    const expected = variant.error || /At least one time service.*must be enabled/;
    const failed = results.filter(result => result.status !== 0);
    if (!failed.some(result => expected.test(result.stderr)))
      throw new Error(`Invalid configuration was not explicitly rejected: ${variant.name}`);
    const unexpected = failed.find(result => !expected.test(result.stderr));
    if (unexpected) failWith(unexpected);
    console.log(`PASS: ${variant.name} rejected`);
    return;
  }
  // Both authentication modules are always built because services and authentication are selected at runtime.
  for (const protocol of ["ntp", "ptp_l2"]) {
    const authFile = path.join(out, `${variant.name}_${protocol}_auth.cpp`);
    fs.writeFileSync(authFile, fs.readFileSync(path.join(root, "main", "custom", `${protocol}_auth.cpp`), "utf8")
      .replace('"ESP32TimeServerSettings.h"', `"${header}"`)
      .replace(`"${protocol}_auth.h"`, `"${path.join(root, "main", "custom", `${protocol}_auth.h`)}"`));
    const authResponse = path.join(out, `${variant.name}_${protocol}_auth.rsp`);
    fs.writeFileSync(authResponse, `${options} ${copiedCustomIncludes} -fsyntax-only ${quoted(authFile)}`);
    jobs.push({ name: `${protocol}_auth.cpp`, compiler, directory: entry.directory, response: authResponse });
  }
  for (const name of diagnosticNames) {
    const diagnosticFile = path.join(out, `${variant.name}_${name}.cpp`);
    fs.writeFileSync(diagnosticFile, diagnosticIncludes(diagnosticSources[name])
      .replace('"ntp_auth.h"', `"${path.join(root, "main", "custom", "ntp_auth.h")}"`));
    const diagnosticResponse = path.join(out, `${variant.name}_${name}.rsp`);
    fs.writeFileSync(diagnosticResponse, `${options} -fsyntax-only ${quoted(diagnosticFile)}`);
    jobs.push({ name: `${name}.cpp`, compiler, directory: entry.directory, response: diagnosticResponse });
  }
  const oteFile = path.join(out, `${variant.name}_ote.cpp`);
  fs.writeFileSync(oteFile, oteSource
    .replace('"ESP32TimeServerSettings.h"', `"${header}"`)
    .replace('"native_ote.h"', `"${path.join(root, "main", "custom", "native_ote.h")}"`));
  const ote = commandOf(oteEntry);
  const oteResponse = path.join(out, `${variant.name}_ote.rsp`);
  fs.writeFileSync(oteResponse,
    `${ote.options} -I${quoted(__dirname)} ${copiedCustomIncludes} -fsyntax-only ${quoted(oteFile)}`);
  jobs.push({ name: "native_ote.cpp", compiler: ote.compiler, directory: ote.directory, response: oteResponse });
  if (variant.webui) {
    // Every WebUI translation unit compiles from the variant mirror, where "ESP32TimeServerSettings.h" and the
    // "custom/..." diagnostic headers resolve to the configured copies.
    const webuiMirror = path.join(mirror, "custom", "webui");
    fs.mkdirSync(webuiMirror, { recursive: true });
    for (const { name, text } of webuiSources)
      fs.writeFileSync(path.join(webuiMirror, name), text.replace(/#include "\.\.\/([^"]+)"/g,
        (_, include) => `#include "${path.join(root, "main", "custom", include)}"`));
    for (const { name, unit } of webuiSources.filter(source => source.unit)) {
      const file = path.join(webuiMirror, name);
      const response = path.join(mirror, `custom_webui_${name}.rsp`);
      fs.writeFileSync(response,
        `${unit.options} -iquote ${quoted(mirror)} -I${quoted(__dirname)} -fsyntax-only ${quoted(file)}`);
      jobs.push({ name: `webui/${name}`, compiler: unit.compiler, directory: unit.directory, response });
    }
  }
  const failed = (await compileAll(jobs)).find(result => result.status !== 0);
  if (failed) failWith(failed);
  console.log(`PASS: ${variant.name}`);
}
(async () => {
  for (const variant of variants) await checkVariant(variant);
})().catch(error => {
  console.error(error);
  process.exit(1);
});

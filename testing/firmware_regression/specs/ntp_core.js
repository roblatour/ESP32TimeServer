// NTP core, PTP timestamp, PPS capture and startup host tests against the real main/custom sources.
const debugVariants = [{ debugEnabled: false }, { debugEnabled: true }];

module.exports = [
  {
    name: "tests",
    sources: ["test.cpp"],
    modules: ["core/sync_state.cpp", "timing/clock_model.cpp", "timing/pps_capture.cpp", "ptp/ptp_common.cpp"],
    variants: debugVariants,
  },
  {
    name: "startup",
    sources: ["startup_test.cpp"],
    modules: ["app/startup.cpp"],
    variants: debugVariants,
  },
  {
    name: "pps-capture",
    sources: ["pps_capture_test.cpp"],
    // The target and minimum chip revision are sdkconfig values; warnings are counted through the debug log path.
    run({ build, runTest }) {
      for (const [target, minimum] of [["p4", 300], ["p4", 0], ["s31", 0]]) {
        runTest(build({
          name: `pps-capture-${target}-${minimum}`,
          settings: { debugEnabled: true },
          defines: [`CONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
            `CONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`, `CONFIG_ESP32P4_REV_MIN_FULL=${minimum}`],
        }));
      }
    },
  },
  {
    name: "native-startup",
    sources: ["native_startup_test.cpp"],
    modules: ["core/system.cpp", "app/webui_bridge.cpp", "ptp/ptp_common.cpp"],
    // Console, rollback and PSRAM are sdkconfig choices; delayed PSRAM needs boot hardware init and memory protection.
    run({ build, runTest }) {
      const psramDefines = (bootHw, protection) => [`CONFIG_SPIRAM_BOOT_HW_INIT=${bootHw}`,
        `CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION=${protection}`, "CONFIG_SPIRAM_USE_MALLOC=1",
        "CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=16384"];
      const settings = { debugEnabled: false, serialMonitorSpeed: 57600 };
      const cases = [0, 1].flatMap(consoleUart => [0, 1].map(rollback => ({ consoleUart, rollback, psram: 0, bootInit: 0 })));
      cases.push({ consoleUart: 0, rollback: 1, psram: 1, bootInit: 0 },
        { consoleUart: 0, rollback: 1, psram: 1, bootInit: 0, isrIram: 1 },
        { consoleUart: 1, rollback: 1, psram: 1, bootInit: 1 });
      for (const { consoleUart, rollback, psram, bootInit, isrIram = 0 } of cases) {
        runTest(build({
          name: `native-startup-console-${consoleUart}-rollback-${rollback}-psram-${psram}-boot-${bootInit}-iram-${isrIram}`,
          settings,
          defines: [`CONFIG_ESP_CONSOLE_UART=${consoleUart}`, `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=${rollback}`,
            `CONFIG_SPIRAM=${psram}`, `CONFIG_SPIRAM_BOOT_INIT=${bootInit}`, `CONFIG_ARDUINO_ISR_IRAM=${isrIram}`,
            ...psramDefines(1, 1)],
        }));
      }
      for (const { name, bootHw, protection } of [
        { name: "protection", bootHw: 1, protection: 0 },
        { name: "boot-hardware", bootHw: 0, protection: 1 },
      ]) {
        // The build reports compiler output on stderr before throwing; capture it to find the explicit #error.
        let output = "";
        const write = process.stderr.write;
        process.stderr.write = chunk => { output += chunk; return true; };
        let built = false;
        try {
          build({
            name: `invalid-psram-${name}`,
            settings,
            defines: ["CONFIG_ESP_CONSOLE_UART=0", "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=0", "CONFIG_SPIRAM=1",
              "CONFIG_SPIRAM_BOOT_INIT=0", ...psramDefines(bootHw, protection)],
          });
          built = true;
        } catch {
          // Expected: the configuration must not compile.
        } finally {
          process.stderr.write = write;
        }
        if (built || !output.includes("Delayed PSRAM initialization requires"))
          throw new Error(`Delayed PSRAM without ${name} was not explicitly rejected`);
        console.log(`PASS: delayed PSRAM without ${name} is rejected`);
      }
    },
  },
  {
    name: "timestamps",
    sources: ["timestamp_test.cpp"],
    modules: ["timing/clock_model.cpp", "core/time_base.cpp", "ptp/ptp_common.cpp"],
    // PTP_FREE_RUNNING selects the PHC mapping at compile time, so each mode is a separate configuration.
    run({ build, runTest }) {
      for (const debug of [0, 1]) {
        for (const freeRunning of [0, 1]) {
          runTest(build({
            name: `timestamps-debug-${debug}-free-${freeRunning}`,
            settings: { debugEnabled: Boolean(debug) },
            defines: [`PTP_FREE_RUNNING=${freeRunning}`],
          }));
        }
      }
    },
  },
];

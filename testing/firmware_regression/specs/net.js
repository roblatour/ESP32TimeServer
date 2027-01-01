const fs = require("node:fs");
const path = require("node:path");

const debugVariants = [{ debugEnabled: false }, { debugEnabled: true }];

module.exports = [
  { name: "network", sources: ["network_test.cpp"], variants: debugVariants },
  {
    name: "mac-address",
    sources: ["mac_address_test.cpp"],
    modules: ["core/system.cpp"],
    variants: [{ debugEnabled: true }],
    check() {
      const ethernet = fs.readFileSync(path.join(__dirname, "..", "..", "..", "main", "custom", "net", "ethernet.cpp"), "utf8");
      if (ethernet.includes("esp_efuse_mac_get_default("))
        throw new Error("Ethernet MAC selection must not read the default eFuse MAC directly");
    },
  },
  { name: "recovery", sources: ["recovery_test.cpp"], variants: debugVariants },
  { name: "transport", sources: ["transport_test.cpp"], variants: debugVariants },
  { name: "restart", sources: ["restart_test.cpp"], variants: debugVariants },
  {
    name: "board",
    sources: ["board_support_test.cpp"],
    // MQTT QoS is a runtime setting that the board code does not read; the target and S31 TF card are build options.
    run({ build, runTest }) {
      for (const [target, tf] of [["p4", 1], ["s31", 0], ["s31", 1]]) {
        runTest(build({
          name: `board-${target}-tf-${tf}`,
          settings: target === "s31" ? { S31_EXTERNAL_TF_CARD_ENABLED: tf } : {},
          defines: [`CONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
            `CONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`,
            "CONFIG_ESP32P4_REV_MIN_FULL=300", "CONFIG_ESP32P4_REV_MAX_FULL=399",
            "CONFIG_ESP32S31_REV_MIN_FULL=0", "CONFIG_ESP32S31_REV_MAX_FULL=99"],
        }));
      }
    },
  },
  {
    name: "network-modes",
    sources: ["network_modes_test.cpp"],
    modules: ["net/network_addresses.cpp", "net/ethernet.cpp", "app/health.cpp"],
    run({ build, runTest }) {
      for (const { debugEnabled } of debugVariants)
        for (const mode of [0, 1, 2, 4, 6, 7, 8, 9])
          for (const columns of mode === 7 ? [20, 22] : [20])
            for (const health of mode === 7 ? [0, 1] : [1]) {
              const ntp = mode === 7 ? 0 : 1;
              const ptp = mode === 7 || mode === 0 ? 1 : 0;
              const settings = { debugEnabled, lcdColumns: columns };
              runTest(build({
                name: `network_modes-debug-${Number(debugEnabled)}-mode-${mode}-lcd-${columns}-health-${health}`,
                settings,
                defines: [`TEST_NETWORK_MODE=${mode}`, `TEST_LCD_COLUMNS=${columns}`,
                  `STARTUP_HEALTH_TEST_ENABLED=${health}`, `NTP_SERVER_ENABLED=${ntp}`, `PTP_L2_SERVER_ENABLED=${ptp}`],
              }));
            }
    },
  },
];
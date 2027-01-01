const fs = require("node:fs");
const path = require("node:path");

const receiverVariants = [{ ubloxCompliantGnssReceiverEnabled: false }, { ubloxCompliantGnssReceiverEnabled: true }];

module.exports = [
  { name: "gnss-receiver", sources: ["gnss_receiver_test.cpp"], modules: ["gnss_receiver.cpp"], variants: receiverVariants },
  // The UART clock source depends on the target; both branches of gnss_uart.cpp are covered.
  ...[0, 1].map(xtal => ({
    name: `gnss-uart-xtal-${xtal}`,
    sources: ["gnss_uart_test.cpp", "gnss_uart_status_display_test.cpp"],
    modules: ["gnss_uart.cpp", "gnss_receiver.cpp", "core/time_base.cpp", "gnss/gnss_nvs.cpp"],
    defines: [`SOC_UART_SUPPORT_XTAL_CLK=${xtal}`],
    variants: receiverVariants.map(settings => ({ ...settings, uptimeRestartButtonEnabled: true })),
  })),
  {
    name: "sync",
    sources: ["sync_test.cpp"],
    modules: ["gnss_receiver.cpp", "gnss/gnss_service.cpp", "core/time_base.cpp", "core/sync_state.cpp"],
    variants: [false, true].map(debugEnabled => ({ debugEnabled, mqttEnabled: false })),
  },
  { name: "leap-seconds", sources: ["leap_seconds_test.cpp"] },
  {
    name: "gnss-dependency-scan",
    run() {
      const root = path.join(__dirname, "..", "..", "..");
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
      const nativeHeader = fs.readFileSync(path.join(root, "main", "custom", "gnss_uart.h"), "utf8");
      if (/\b(?:Arduino|Stream|SFE_UBLOX|HardwareSerial)\b/.test(nativeHeader))
        throw new Error("Native UART public API exposes a compatibility type");
      console.log("PASS: application Arduino/SparkFun API and dependency ownership scan");
    },
  },
];
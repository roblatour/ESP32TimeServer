// MQTT host tests against the real main/custom/mqtt sources.
const fs = require("node:fs");
const path = require("node:path");
const { spawnSync } = require("node:child_process");

const settingsTemplate = fs.readFileSync(
  path.join(__dirname, "..", "..", "..", "main", "DoNotPublish", "ESP32TimeServerSettings - Github.h"), "utf8");
const sizeSetting = name => {
  const match = settingsTemplate.match(new RegExp(`static constexpr size_t ${name} = (\\d+);`));
  if (!match) throw new Error(`${name} not found in the settings template`);
  return Number(match[1]);
};

// The report test prints six report snapshots; the protocol selection decides which blocks they contain.
function checkReports(name, stdout, ntp, ptp, details) {
  const ntpClientLimit = sizeSetting("MQTT_NTP_CLIENT_REPORT_LIMIT");
  // PTP services are runtime-selectable, so the follower table always covers L2 plus both L3 UDP families.
  const ptpClientLimit = sizeSetting("ptpL2FollowerCapacity") + sizeSetting("ptpL3UdpFollowerCapacity") * 2;
  const reports = stdout.trim().split(/\r?\n/).map(line => JSON.parse(line));
  if (reports.length !== 6) throw new Error(`Missing report snapshots: ${name}`);
  for (const report of reports) {
    if (("ntp" in report.this_period) !== ntp || ("ptp" in report.this_period) !== ptp ||
      ("clients" in report.this_period) || ("clients_overflown" in report.this_period) ||
      (ntp && (("clients" in report.this_period.ntp) !== details ||
        ("clients_overflown" in report.this_period.ntp) !== details)))
      throw new Error(`Wrong protocol report shape: ${name}`);
  }
  if (ntp && details &&
    (reports[4].this_period.ntp.clients.length !== 10 ||
      reports[5].this_period.ntp.clients.length !== ntpClientLimit ||
      reports[5].this_period.ntp.clients.some(client => client.address.length !== 45)))
    throw new Error(`Missing maximum-size IPv6 client reports: ${name}`);
  if (ptp) {
    const followers = reports.map(report => report.this_period.ptp);
    if (followers[0].followers.current !== ptpClientLimit ||
      followers[0].followers.max !== ptpClientLimit ||
      followers[0].follower_overflow_drops !== 1 ||
      followers[1].followers.min !== ptpClientLimit || followers[1].follower_overflow_drops !== 0 ||
      followers[2].followers.current !== 0 || followers[3].followers.current !== 0 ||
      followers[0].clients.length !== ptpClientLimit ||
      followers[0].clients.some(client => client.active_entire_period !== false) ||
      followers[1].clients.some(client => client.active_entire_period !== true) ||
      followers[2].clients.some(client => client.active_entire_period !== false) ||
      followers[3].clients.some(client => client.active_entire_period !== false) ||
      followers[4].clients.length !== ptpClientLimit ||
      followers[5].clients.length !== ptpClientLimit ||
      followers[0].clients[0].mac !== "00:00:00:00:00:00")
      throw new Error(`Wrong follower lifecycle snapshots: ${name}`);
  }
}

module.exports = [
  { name: "mqtt-queue", sources: ["mqtt_queue_test.cpp"] },
  {
    name: "mqtt-report",
    sources: ["mqtt_report_test.cpp"],
    // Protocol and detail selections are runtime settings, so one executable covers every combination.
    run({ build }) {
      const exe = build({ name: "mqtt-report" });
      for (const [ntp, l2, l3] of [[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0], [1, 0, 1], [0, 1, 1], [1, 1, 1]]) {
        for (const details of [0, 1]) {
          const name = `mqtt-${ntp}-${l2}-${l3}-${details}`;
          // The report JSON is checked here rather than echoed.
          const result = spawnSync(exe, [ntp, l2, l3, details].map(String), { encoding: "utf8" });
          if (result.error) throw result.error;
          if (result.status !== 0) throw new Error(result.stderr || `Report test failed: ${name}`);
          checkReports(name, result.stdout, Boolean(ntp), Boolean(l2 || l3), Boolean(details));
          console.log(`PASS: ${name} JSON shape, frozen snapshots, expiry, withdrawal and buffer bounds`);
        }
      }
    },
  },

  {
    name: "mqtt-storage",
    sources: ["mqtt_storage_test.cpp"],
    // QoS is a runtime setting; allocation-failure handling and logging are build options.
    run({ build, runTest }) {
      for (const [debug, abortHeap] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
        const exe = build({
          name: `mqtt_storage-debug-${debug}-abort-${abortHeap}`,
          settings: { debugEnabled: Boolean(debug) },
          defines: [`CONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS=${abortHeap}`],
        });
        for (const qos of [0, 1, 2]) runTest(exe, [String(qos)]);
      }
    },
  },

  {
    name: "tf-card",
    sources: ["tf_card_test.cpp"],
    // QoS and mqttUseTFCard are runtime settings; the target, S31 TF card option and logging are build options.
    // P4 boards always have a TF card.
    run({ build, runTest }) {
      for (const [target, tf] of [["p4", 1], ["s31", 0], ["s31", 1]]) {
        for (const debug of [0, 1]) {
          runTest(build({
            name: `tf_card-${target}-tf-${tf}-debug-${debug}`,
            settings: { debugEnabled: Boolean(debug), S31_EXTERNAL_TF_CARD_ENABLED: tf },
            defines: [`CONFIG_IDF_TARGET_ESP32P4=${target === "p4" ? 1 : 0}`,
              `CONFIG_IDF_TARGET_ESP32S31=${target === "s31" ? 1 : 0}`],
          }));
        }
      }
    },
  },

  { name: "mqtt-owner", sources: ["mqtt_live_test.cpp"], settings: { debugEnabled: false } },

  {
    name: "s31-lcd",
    sources: ["s31_lcd_test.cpp"],
    run({ build, runTest }) {
      for (const [columns, rows] of [[20, 4], [20, 2], [10, 2]]) {
        runTest(build({
          name: `s31_lcd-${columns}x${rows}`,
          settings: { debugEnabled: true, lcdColumns: columns, lcdRows: rows },
          defines: ["CONFIG_IDF_TARGET_ESP32P4=0", "CONFIG_IDF_TARGET_ESP32S31=1"],
        }));
      }
    },
  },
];
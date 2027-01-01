// Run from a Visual Studio x64 Native Tools prompt: node run.js <output-directory> [--<group>-only]
// Host tests compile the real main/custom sources (see host_tests.js, specs/ and host/build.js).
const fs = require("node:fs");
const path = require("node:path");
const { spawnSync } = require("node:child_process");
const { runHostTests } = require("./host_tests.js");

const output = process.argv[2];
if (!output) throw new Error("Supply an output directory outside the source tree");
const out = path.resolve(output);
fs.mkdirSync(out, { recursive: true });

function run(command, args) {
  const result = spawnSync(command, args, { cwd: out, encoding: "utf8", stdio: "inherit" });
  if (result.error) throw result.error;
  if (result.status !== 0) process.exit(result.status || 1);
}

function runWebUiScriptTests() {
  run(process.execPath, [path.join(__dirname, "webui_actions_test.js")]);
  run(process.execPath, [path.join(__dirname, "webui_satellites_test.js")]);
}

const ptpTests = ["auth", "ptp-host", "ptp-master-selection", "ptp-service", "ptp-l3-udp"];
const groups = {
  "--webui-only": () => { runWebUiScriptTests(); runHostTests(out, ["webui"]); },
  "--debug-only": () => runHostTests(out, ["debug-settings"]),
  "--mac-only": () => runHostTests(out, ["mac-address"]),
  "--mqtt-only": () => runHostTests(out, ["mqtt-queue", "mqtt-report", "mqtt-storage", "tf-card", "mqtt-owner"]),
  "--board-only": () => runHostTests(out, ["board", "tf-card", "mqtt-storage", "s31-lcd"]),
  "--network-only": () => runHostTests(out, ["network", "network-modes"]),
  "--gnss-only": () => runHostTests(out, ["gnss-dependency-scan", "gnss-receiver", "gnss-uart-xtal-0",
    "gnss-uart-xtal-1", "native-startup"]),
  "--auth-only": () => runHostTests(out, ["auth"]),
  "--ptp-only": () => runHostTests(out, ptpTests),
};

const selected = Object.keys(groups).filter(option => process.argv.includes(option));
if (selected.length) {
  for (const option of selected) groups[option]();
} else {
  run("python", ["-B", path.join(__dirname, "build_helper_test.py")]);
  console.log("PASS: isolated build profile helper");
  run(process.execPath, [path.join(__dirname, "check_build_graph_test.js")]);
  console.log("PASS: portable native build-graph audit");
  runWebUiScriptTests();
  runHostTests(out);
}
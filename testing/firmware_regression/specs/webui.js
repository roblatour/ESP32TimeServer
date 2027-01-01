const fs = require("node:fs");
const path = require("node:path");
const { spawnSync } = require("node:child_process");
const { configureSettings } = require("../host/build.js");

const regressionDir = path.join(__dirname, "..");
const hostInclude = path.join(regressionDir, "host", "include");
const mainDir = path.join(regressionDir, "..", "..", "main");
const webuiDir = path.join(mainDir, "custom", "webui");

// MSVC limits one string literal to about 16 KB, so each asset is emitted as adjacent literals.
function cString(bytes) {
  const chunks = [];
  let chunk = "";
  let size = 0;
  for (const byte of bytes) {
    const c = String.fromCharCode(byte);
    chunk += c === "\"" || c === "\\" ? `\\${c}` : byte >= 0x20 && byte < 0x7f ? c
      : c === "\n" ? "\\n" : `\\${byte.toString(8).padStart(3, "0")}""`;
    if (++size === 4000) {
      chunks.push(`"${chunk}"`);
      chunk = "";
      size = 0;
    }
  }
  chunks.push(`"${chunk}"`);
  return chunks.join("\n    ");
}

// The firmware embeds these files at build time; the host test embeds the same bytes.
function writeAssets(dir) {
  const assets = [["webui_html", "index.html"], ["webui_css", "style.css"], ["webui_js", "app.js"],
    ["webui_favicon", "favicon.svg"]].map(([symbol, file]) => [symbol, fs.readFileSync(path.join(webuiDir, file))]);
  assets.push(["webui_help", Buffer.from("offline help")]);
  const text = ["#pragma once", ...assets.map(([symbol, bytes]) =>
    `extern const char ${symbol}[] =\n    ${cString(bytes)};`)].join("\n") + "\n";
  fs.mkdirSync(dir, { recursive: true });
  const file = path.join(dir, "webui_assets.h");
  if (!fs.existsSync(file) || fs.readFileSync(file, "utf8") !== text) fs.writeFileSync(file, text);
}

function buildDebugSettings(out, debug, stacks) {
  const name = `debug-constexpr-${Number(debug)}-stacks-${Number(stacks)}`;
  const dir = path.join(out, "debug-settings", name);
  fs.mkdirSync(dir, { recursive: true });
  // The real settings template, with only the two checked settings changed.
  const header = configureSettings({ debugEnabled: debug, calculateStackSizesEnabled: stacks });
  const settingsFile = path.join(dir, "ESP32TimeServerSettings.h");
  if (!fs.existsSync(settingsFile) || fs.readFileSync(settingsFile, "utf8") !== header) fs.writeFileSync(settingsFile, header);
  // Optimized like the firmware and linked without generated defaults: the disabled case deliberately has no
  // definition of the debug-only function, so linking proves the call is eliminated.
  const exe = path.join(dir, `${name}.exe`);
  const result = spawnSync("cl.exe", ["/nologo", "/EHsc", "/W4", "/WX", "/O2", "/std:c++20", "/Zc:preprocessor",
    "/permissive-", "/MT", "/FIhost_compat.h", `/DEXPECTED_DEBUG=${Number(debug)}`, `/DEXPECTED_STACKS=${Number(stacks)}`,
    `/I${dir}`, `/I${hostInclude}`, `/I${mainDir}`, `/I${regressionDir}`, path.join(regressionDir, "debug_settings_test.cpp"),
    `/Fe${exe}`, `/Fo${path.join(dir, `${name}.obj`)}`], { encoding: "utf8", cwd: dir });
  if (result.error) throw result.error;
  if (result.status !== 0) {
    process.stderr.write(`${result.stdout || ""}${result.stderr || ""}`);
    throw new Error(`Building ${name} failed`);
  }
  return exe;
}

module.exports = [
  {
    name: "webui",
    sources: ["webui_test.cpp"],
    run({ out, build, runTest }) {
      const assets = path.join(out, "webui_assets");
      writeAssets(assets);
      // The assigned-address test registers seven IPv6 addresses, as the former harness allowed.
      runTest(build({ includes: [assets], defines: ["CONFIG_LWIP_IPV6_NUM_ADDRESSES=8"] }));
    },
  },
  {
    name: "debug-settings",
    run({ out, runTest }) {
      for (const [debug, stacks] of [[false, false], [true, false], [true, true], [false, true]])
        runTest(buildDebugSettings(out, debug, stacks));
      console.log("PASS: constexpr debug on/off, disabled-call elimination and independent stack measurement");
    },
  },
];

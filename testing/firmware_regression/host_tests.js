// Host regression tests compiled against the real main/custom sources (see host/build.js). Each specs/<test>.js exports
// a list of tests; a test builds one executable per settings variant and unresolved firmware symbols receive generated
// do-nothing defaults.
//
// Test fields: name, sources (relative to this directory), modules (relative to main/custom), variants (settings
// objects, see configureSettings), defines, includes, debugCrt, args, and check(stdout, settings) for output
// verification. A test with run({ out, build, runTest }) drives its own variants instead.
const fs = require("node:fs");
const path = require("node:path");
const { buildTest, runTest } = require("./host/build.js");

const specsDir = path.join(__dirname, "specs");

function loadTests() {
  return fs.readdirSync(specsDir).filter(name => name.endsWith(".js")).sort()
    .flatMap(name => require(path.join(specsDir, name)));
}

function variantName(name, settings) {
  return [name, ...Object.entries(settings).map(([key, value]) =>
    `${key.replace(/Enabled$/, "").replace(/[A-Z]/g, c => `-${c.toLowerCase()}`)}-${Number(value)}`)].join("-");
}

function runHostTests(out, only = null) {
  for (const { variants = [{}], run, check, args = [], ...test } of loadTests()) {
    if (only && !only.includes(test.name)) continue;
    const build = (overrides = {}) => buildTest({ out, ...test, ...overrides }).exe;
    if (run) {
      run({ out, build, runTest });
      continue;
    }
    for (const settings of variants) {
      const stdout = runTest(build({ name: variantName(test.name, settings), settings: { ...test.settings, ...settings } }), args);
      if (check) check(stdout, settings);
    }
  }
}

module.exports = { runHostTests, loadTests, variantName };

if (require.main === module) {
  // node host_tests.js <out-dir> [test names...]
  if (!process.argv[2]) throw new Error("usage: node host_tests.js <out-dir> [test names...]");
  const names = process.argv.slice(3);
  runHostTests(path.resolve(process.argv[2]), names.length ? names : null);
}
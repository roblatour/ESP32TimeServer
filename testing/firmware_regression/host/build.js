// Builds host regression tests from the real firmware sources in main/custom.
// Run from a Visual Studio x64 Native Tools prompt. Each test links its own sources with the firmware modules it
// exercises; every other firmware or platform symbol they reference gets a generated do-nothing default, which a test
// replaces simply by defining the symbol itself.
const fs = require("node:fs");
const path = require("node:path");
const crypto = require("node:crypto");
const { spawnSync } = require("node:child_process");

const root = path.resolve(__dirname, "..", "..", "..");
const mainDir = path.join(root, "main");
const hostInclude = path.join(__dirname, "include");
const regressionDir = path.resolve(__dirname, "..");

const settingsTemplate = fs.readFileSync(path.join(mainDir, "DoNotPublish", "ESP32TimeServerSettings - Github.h"), "utf8");
const secretsInclude = /^\s*#include\s+"(?:DoNotPublish[\\/][^"]+|ESP32TimeServerSettingsSecrets\.h)"/m;
if (!secretsInclude.test(settingsTemplate))
  throw new Error("The shareable settings template must include the testable secrets header");

// Settings names follow check_build_variants.js: debugEnabled is a compile-time bool, other lowercase names are
// initial runtime values, uppercase names are build-time macros or constants.
function configureSettings(flags) {
  let text = settingsTemplate.replace(secretsInclude, '#include "build_variants_secrets.h"');
  for (const [name, value] of Object.entries(flags)) {
    const before = text;
    if (name === "debugEnabled")
      text = text.replace(/(static constexpr bool debugEnabled = )(?:false|true);/g, `$1${Boolean(value)};`);
    else if (/^[a-z]/.test(name))
      text = text.replace(new RegExp(`((?:inline|static constexpr) [\\w:<>]+ ${name})(?: = [^;]+|\\{[^}]*\\});`, "g"),
        `$1 = ${value};`);
    else
      text = text.replace(new RegExp(`(#define ${name} )\\S+`, "g"), `$1${value}`)
        .replace(new RegExp(`((?:inline|static constexpr) [\\w:<>]+ ${name})(?: = [^;]+|\\{[^}]*\\});`, "g"),
          `$1 = ${value};`);
    if (text === before && !before.includes(`${name} = ${name === "debugEnabled" ? Boolean(value) : value}`) &&
      !before.includes(`#define ${name} ${value}`))
      throw new Error(`Setting ${name} not found in the settings template`);
  }
  return text;
}

const APP_DEFINES = Object.entries({
  APP_PROJECT_NAME: "ESP32TimeServer", APP_PROJECT_VERSION: "0.0.0", APP_VERSION: "0.0.0", APP_COPYRIGHT: "c",
  APP_LICENSE: "l", APP_HOMEPAGE: "h", APP_BUILD_DATE: "d", APP_BUILD_TIME: "t", APP_GIT_SHA: "g",
}).map(([name, value]) => `/D${name}="${value}"`);

const CXX_FLAGS = ["/nologo", "/c", "/EHsc", "/std:c++20", "/W4", "/WX", "/Zc:preprocessor", "/permissive-",
  "/FIhost_compat.h", ...APP_DEFINES];

function exec(command, args, cwd) {
  const result = spawnSync(command, args, { encoding: "utf8", cwd, maxBuffer: 64 * 1024 * 1024 });
  if (result.error) throw result.error;
  return { status: result.status, output: `${result.stdout || ""}${result.stderr || ""}` };
}

function fail(what, output) {
  process.stderr.write(output);
  throw new Error(`${what} failed`);
}

function hash(value) { return crypto.createHash("sha256").update(value).digest("hex").slice(0, 16); }

// Cached objects depend on the host platform headers and every firmware source or header, as well as the configuration.
function digestTree(dir, digest) {
  for (const entry of fs.readdirSync(dir, { withFileTypes: true }).sort((a, b) => a.name.localeCompare(b.name))) {
    const full = path.join(dir, entry.name);
    if (entry.isDirectory()) digestTree(full, digest);
    else if (/\.(?:h|c|cpp)$/.test(entry.name)) digest.update(full).update(fs.readFileSync(full));
  }
  return digest;
}
const inputsHash = digestTree(path.join(mainDir, "custom"), digestTree(__dirname, crypto.createHash("sha256")))
  .digest("hex").slice(0, 16);

// A configuration is the generated settings header, preprocessor definitions and CRT choice; objects are cached per
// configuration, so tests sharing a configuration compile each module once.
function configuration(out, settings = {}, defines = [], debugCrt = false) {
  const header = configureSettings(settings);
  const key = hash(JSON.stringify([header, defines, debugCrt, inputsHash]));
  const dir = path.join(out, "host", key);
  const cfg = path.join(dir, "cfg");
  fs.mkdirSync(cfg, { recursive: true });
  const file = path.join(cfg, "ESP32TimeServerSettings.h");
  if (!fs.existsSync(file) || fs.readFileSync(file, "utf8") !== header) fs.writeFileSync(file, header);
  const includes = [cfg, hostInclude, mainDir, regressionDir];
  // The debug CRT lets a test observe heap operations (for example frees) through _CrtSetAllocHook.
  const crt = debugCrt ? "/MDd" : "/MT";
  return { dir, includes, defines, crt, key };
}

function compileFlags(config, extraIncludes = []) {
  return [...CXX_FLAGS, config.crt, ...config.defines.map(d => `/D${d}`),
    ...[...extraIncludes, ...config.includes].map(dir => `/I${dir}`)];
}

function compileCached(config, source, objName) {
  const obj = path.join(config.dir, objName);
  if (fs.existsSync(obj)) return obj;
  // The C sources see C-mode host headers; ntp_cache.h keeps their exports extern "C" for the C++ side.
  const flags = /\.c$/.test(source)
    ? ["/nologo", "/c", "/W4", "/WX", "/std:c11", "/TC", config.crt, `/I${path.join(__dirname, "include_c")}`]
    : compileFlags(config);
  const result = exec("cl.exe", [...flags, source, `/Fo${obj}.tmp`], config.dir);
  if (result.status !== 0) fail(`Compiling ${path.relative(root, source)}`, result.output);
  fs.renameSync(`${obj}.tmp`, obj);
  return obj;
}

function compileModule(config, module) {
  return compileCached(config, path.join(mainDir, "custom", module), `${module.replace(/[\\/]/g, "_")}.obj`);
}

function library(config, name, objs) {
  const lib = path.join(config.dir, `${name}.lib`);
  if (!fs.existsSync(lib)) {
    const result = exec("lib.exe", ["/nologo", `/OUT:${lib}.tmp`, ...objs], config.dir);
    if (result.status !== 0) fail(`Archiving ${name}`, result.output);
    fs.renameSync(`${lib}.tmp`, lib);
  }
  return lib;
}

// Libraries contribute a member only when a test leaves its symbols unresolved, so tests can still replace them.
// The C firmware sources have C-linkage symbols without signatures, so the real ones are linked this way; the host
// platform utilities are real implementations of pure functions (byte order, address text). The unattended-failure
// object is always linked.
function supportLibraries(config) {
  const hostSources = path.join(__dirname, "src");
  return [
    compileCached(config, path.join(__dirname, "runtime", "unattended.cpp"), "host_unattended.obj"),
    library(config, "firmware_c", [compileModule(config, "ntp_cache.c")]),
    library(config, "host_platform", fs.readdirSync(hostSources).filter(name => name.endsWith(".cpp")).sort()
      .map(name => compileCached(config, path.join(hostSources, name), `host_${name}.obj`))),
  ];
}

// C-linkage names carry no signature, so their defaults are listed here.
const C_DEFAULTS = {
  esp_timer_get_time: 'extern "C" int64_t esp_timer_get_time(void) { return 0; }',
  esp_timer_impl_get_counter_reg: 'extern "C" uint64_t esp_timer_impl_get_counter_reg(void) { return 0; }',
  mbedtls_ct_memcmp: 'extern "C" int mbedtls_ct_memcmp(const void *, const void *, size_t) { return 0; }',
};

function splitTopLevel(text) {
  const parts = [];
  let depth = 0, start = 0;
  for (let i = 0; i < text.length; i++) {
    const c = text[i];
    if ("(<[".includes(c)) depth++;
    else if (")>]".includes(c)) depth--;
    else if (c === "," && depth === 0) { parts.push(text.slice(start, i).trim()); start = i + 1; }
  }
  const last = text.slice(start).trim();
  if (last) parts.push(last);
  return parts;
}

function cleanType(text) {
  return text.replace(/\b(?:struct|class|enum|union) /g, "").replace(/\b__cdecl\b|\b__ptr64\b/g, "")
    .replace(/\s+/g, " ").replace(/ ([,)>&*])/g, "$1").trim();
}

function namedParameter(type, name) {
  const pointer = type.match(/^(.*?\(\s*)(\*+|&)(\s*\).*)$/);
  return pointer ? `${pointer[1]}${pointer[2]}${name}${pointer[3]}` : `${type} ${name}`;
}

// Index of the "(" that opens the parameter list of a demangled function signature.
function parameterListStart(signature) {
  let depth = 0;
  for (let i = signature.length - 1; i >= 0; i--) {
    const c = signature[i];
    if (c === ")") depth++;
    else if (c === "(" && --depth === 0) return i;
  }
  return -1;
}

function fakeDefinition(demangled) {
  const text = cleanType(demangled.replace(/^(?:public|private|protected): /, "").replace(/^static /, "")
    .replace(/^virtual /, ""));
  const open = parameterListStart(text);
  const isFunction = open > 0 && text.endsWith(")") || /\)\s*const$/.test(text);
  if (!isFunction) {
    const array = text.match(/^(.*?)\s*\[\]$/);
    if (array) return `${array[1].replace(/^const /, "extern const ")}[1] = {};`;
    // The declared type (including array bounds, which the linker omits) comes from the header.
    let depth = 0, outside = "";
    for (const c of text) {
      if (c === "<") depth++;
      else if (c === ">") depth--;
      else if (depth === 0) outside += c;
    }
    const name = outside.match(/[A-Za-z_]\w*(?:::[A-Za-z_]\w*)*(?=[^A-Za-z_]*$)/)[0];
    return `decltype(${name}) ${name}{};`;
  }
  const head = text.slice(0, open).trim();
  const close = text.lastIndexOf(")");
  const trailer = text.slice(close + 1).trim();
  const params = splitTopLevel(text.slice(open + 1, close)).filter(p => p !== "void");
  const named = params.map((p, i) => p === "..." ? p : namedParameter(p, `a${i}`)).join(", ");
  const nameStart = head.search(/[\w:~<>]+$/);
  const returnType = head.slice(0, nameStart).trim();
  const name = head.slice(nameStart);
  let body;
  if (!returnType || returnType === "void") body = "{}";
  else if (/&$/.test(returnType)) body = `{ static std::remove_reference_t<${returnType}> value{}; return value; }`;
  else body = "{ return {}; }";
  return `${returnType ? `${returnType} ` : ""}${name}(${named})${trailer ? ` ${trailer}` : ""} ${body}`;
}

// LNK2001/LNK2019 print C++ symbols as "demangled signature" (decorated) and C symbols as a bare name.
function unresolvedSymbols(linkOutput) {
  const symbols = new Map();
  for (const match of linkOutput.matchAll(/unresolved external symbol (?:"([^"\r\n]+)" \((\S+)\)|(\S+))/g))
    symbols.set(match[2] || match[3], match[1]);
  return symbols;
}

function headersUnder(base, dir, excluded) {
  const headers = [];
  (function walk(current) {
    for (const entry of fs.readdirSync(current, { withFileTypes: true })) {
      const full = path.join(current, entry.name);
      if (entry.isDirectory()) walk(full);
      else if (/\.h$/.test(entry.name) && !excluded.includes(entry.name))
        headers.push(path.relative(base, full).replace(/\\/g, "/"));
    }
  })(dir);
  return headers.sort();
}

// Defaults may be needed for any platform or firmware declaration, so the generated file sees every host platform
// header and every firmware header (build_requirements.h holds only build-wide #error checks).
function allHeaders() {
  return [...headersUnder(hostInclude, hostInclude, ["host_compat.h"]),
    ...headersUnder(mainDir, path.join(mainDir, "custom"), ["build_requirements.h"])];
}

function writeFakes(config, exeName, symbols) {
  const definitions = [];
  for (const [symbol, demangled] of symbols) {
    if (demangled) definitions.push(fakeDefinition(demangled));
    else if (C_DEFAULTS[symbol]) definitions.push(C_DEFAULTS[symbol]);
    else throw new Error(`No default for C-linkage symbol ${symbol}; add it to C_DEFAULTS in host/build.js`);
  }
  const includes = allHeaders().map(header => `#include "${header}"`);
  const text = ["// Generated default definitions; do not edit.", "#include <type_traits>", ...includes,
    "#pragma warning(disable : 4100)", ...definitions.sort(), ""].join("\n");
  const file = path.join(config.dir, `${exeName}-fakes.cpp`);
  fs.writeFileSync(file, text);
  return file;
}

// Builds an executable from test sources (relative to testing/firmware_regression), firmware modules (relative to
// main/custom) and prebuilt objects, generating defaults for every unresolved symbol.
function buildTest({ out, name, sources, modules = [], objects = [], settings = {}, defines = [], includes = [],
  debugCrt = false }) {
  const config = configuration(out, settings, defines, debugCrt);
  const moduleObjects = [...modules.map(module => compileModule(config, module)), ...supportLibraries(config)];
  const testObjects = sources.map(source => {
    const obj = path.join(config.dir, `${name}-${path.basename(source)}.obj`);
    const result = exec("cl.exe", [...compileFlags(config, includes), path.join(regressionDir, source), `/Fo${obj}`],
      config.dir);
    if (result.status !== 0) fail(`Compiling ${source}`, result.output);
    return obj;
  });
  const exe = path.join(out, `${name}.exe`);
  const link = extra => exec("link.exe", ["/nologo", `/OUT:${exe}`, ...testObjects, ...moduleObjects, ...objects,
    ...extra], config.dir);
  let result = link([]);
  let fakes = 0;
  if (result.status !== 0) {
    const symbols = unresolvedSymbols(result.output);
    if (!symbols.size) fail(`Linking ${name}`, result.output);
    const fakeSource = writeFakes(config, name, symbols);
    const fakeObj = fakeSource.replace(/\.cpp$/, ".obj");
    const compiled = exec("cl.exe", [...compileFlags(config), fakeSource, `/Fo${fakeObj}`], config.dir);
    if (compiled.status !== 0) fail(`Compiling defaults for ${name}`, compiled.output);
    fakes = symbols.size;
    result = link([fakeObj]);
    if (result.status !== 0) fail(`Linking ${name}`, result.output);
  }
  return { exe, fakes };
}

function runTest(exe, args = []) {
  const result = spawnSync(exe, args, { encoding: "utf8", stdio: ["ignore", "pipe", "pipe"] });
  process.stdout.write(result.stdout || "");
  process.stderr.write(result.stderr || "");
  if (result.status !== 0) throw new Error(`${path.basename(exe)} failed with status ${result.status}`);
  return result.stdout;
}

module.exports = { buildTest, runTest, configureSettings };

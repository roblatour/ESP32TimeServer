"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const webuiDir = path.join(__dirname, "..", "..", "main", "custom", "webui");
const source = fs.readFileSync(path.join(webuiDir, "app.js"), "utf8");
const buttons = new Map();
const confirmations = [];
const actions = [];
const recapBody = { children: [], replaceChildren(...rows) { this.children = rows; } };
const context = vm.createContext({
  $: (id) => {
    if (!buttons.has(id)) buttons.set(id, {
      disabled: false,
      setAttribute() { },
      removeAttribute() { },
      querySelector: () => recapBody,
      addEventListener(event, handler) { this[event] = handler; }
    });
    return buttons.get(id);
  },
  make: (tag, text, className) => ({
    tag, text, className, children: [],
    append(...children) { this.children.push(...children); }
  }),
  maskedKey: "********",
  holdoverFields: new Set(["ntpHoldoverDurationUs", "ptpL2HoldoverDurationUs", "ptpL3UdpHoldoverDurationUs"]),
  settingsBusy: false,
  settingsReady: true,
  snapshot: { pendingRestart: false },
  drafts: new Map(),
  rows: new Map(),
  location: { protocol: "https:" },
  capabilities: () => ({ apply: true, restart: true, defaults: true }),
  eligible: () => [],
  staticIPv4Error: () => "",
  accessError: () => "",
  ptpKeyError: () => "",
  layer2OnlyError: () => "",
  settingText: (field, value) => `${field.id}=${value}`,
  relatedRows: (id) => [id],
  layer2Fields: [], staticIPv4Fields: [], accessFields: [],
  ptpKeyRing: "ptp_l2_symmetric_keys", activePtpKey: "PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID",
  confirmAction: async (...args) => { confirmations.push(args); return false; },
  setStatus() { },
  scheduleDraftSave() { },
  commit: (...args) => actions.push(args)
});

function section(start, end) {
  const first = source.indexOf(start);
  const last = source.indexOf(end, first);
  assert.ok(first >= 0 && last > first, `Missing production section: ${start}`);
  return source.slice(first, last);
}

vm.runInContext(section("function normalize(value)", "function make("), context);
vm.runInContext(section("const commitBlocked = new Map();", "// Only the tab name"), context);
vm.runInContext(section("function updateActions()", "async function loadSettings("), context);
vm.runInContext("updateActions()", context);
assert.equal(buttons.get("restart").disabled, false, "Standalone Restart stays enabled without proposals");

for (const id of ["apply-all", "discard"]) {
  const button = buttons.get(id);
  assert.equal(button.disabled, true, `${id} must be natively disabled without changes`);
  button.click(); // Even a synthetic event must not bypass the availability guard.
}
assert.equal(buttons.get("apply-all").textContent, "Apply all proposed changes");
assert.equal(buttons.get("draft-recap").hidden, true, "No proposals, no recap table");
assert.equal(buttons.get("review-changes").hidden, true, "Review changes is hidden without proposals");
assert.equal(confirmations.length, 0);
assert.equal(actions.length, 0);

context.snapshot.pendingRestart = true;
vm.runInContext("updateActions()", context);
assert.equal(buttons.get("apply-all").disabled, false, "Stored restart changes remain actionable");
assert.equal(buttons.get("apply-all").textContent, "Apply all proposals and restart");
assert.equal(buttons.get("review-changes").hidden, true, "A pending restart is not an uncommitted proposal");
buttons.get("apply-all").click();
assert.equal(actions[0][0], "restart");
assert.equal(buttons.get("discard").disabled, true);
context.snapshot.pendingRestart = false;

const liveField = { id: "webuiDarkMode", label: "Web UI Dark Mode", group: "Web User Interface", mode: "live", default: "0", stored: "1" };
const restartField = { id: "httpEnabled", label: "Web UI HTTP Enabled", group: "Web User Interface", mode: "restart", default: "1", stored: "0" };
const testRow = (field) => ({
  field, links: new Set(), linkedHint: {}, changed: {}, error: {}, button: {},
  article: { toggleAttribute() { } }, input: { setAttribute() { }, removeAttribute() { } }
});
context.rows.set(liveField.id, testRow(liveField));
context.rows.set(restartField.id, { ...testRow(restartField), button: undefined });
context.drafts.set(liveField.id, { value: "0", raw: "0", error: "" });
context.eligible = () => [...context.drafts.keys()];
vm.runInContext("updateActions()", context);
assert.equal(context.rows.get(liveField.id).button.hidden, false, "Apply now is shown when Proposed differs from Stored");
assert.equal(buttons.get("review-changes").hidden, false, "Review changes is shown for uncommitted proposals");
assert.equal(context.rows.get(liveField.id).button.disabled, false);
for (const id of ["apply-all", "discard"]) assert.equal(buttons.get(id).disabled, false);
assert.equal(buttons.get("apply-all").textContent, "Apply all proposed changes", "Live-only proposals apply without restart");
buttons.get("apply-all").click();
assert.equal(actions[1][0], "apply");
assert.deepEqual(Array.from(actions[1][1]), [liveField.id]);
context.drafts.set(restartField.id, { value: "1", raw: "1", error: "" });
vm.runInContext("updateActions()", context);
assert.equal(buttons.get("apply-all").textContent, "Apply all proposals and restart");
buttons.get("apply-all").click();
assert.equal(actions[2][0], "restart");
assert.equal(buttons.get("draft-recap").hidden, false);
assert.deepEqual(recapBody.children.map((row) => row.children.map((cell) => cell.text)), [
  ["Web UI Dark Mode", "webuiDarkMode=0", "webuiDarkMode=1", "webuiDarkMode=0", ""],
  ["Web UI HTTP Enabled", "httpEnabled=1", "httpEnabled=0", "httpEnabled=1", "Required"]
], "Recap rows follow page order with restart marked only where required");
context.eligible = () => [liveField.id];
vm.runInContext("updateActions()", context);
assert.equal(buttons.get("apply-all").disabled, true, "Apply all is unavailable while any proposal is invalid");
assert.match(buttons.get("draft-summary").textContent, /^1 proposal cannot be applied yet\./);
context.eligible = () => [...context.drafts.keys()];
buttons.get("discard").click();
assert.equal(confirmations.length, 1, "Enabled discard still requests confirmation");
assert.deepEqual(confirmations[0].slice(2), [false, true], "Discard selects Yes/No without credentials");

context.settingsBusy = true;
vm.runInContext("updateActions()", context);
for (const id of ["apply-all", "discard"]) {
  assert.equal(buttons.get(id).disabled, true);
  buttons.get(id).click();
}
assert.equal(actions.length, 3);
assert.equal(confirmations.length, 1);
context.drafts.delete(liveField.id);
vm.runInContext("updateActions()", context);
assert.equal(buttons.get("review-changes").hidden, false, "Remaining proposals keep the link visible");
assert.equal(context.rows.get(liveField.id).button.hidden, true, "Apply now is hidden when Proposed equals Stored");
assert.equal(buttons.get("restore").disabled, false);
buttons.get("restore").click();
assert.equal(confirmations.length, 2, "Unavailable restore retains its explanatory confirmation");
context.drafts.clear();
vm.runInContext("updateActions()", context);
assert.equal(buttons.get("review-changes").hidden, true, "Cancelling the final proposal hides the link");

const keyField = {
  id: "ntp_symmetric_keys", label: "NTP Symmetric Keys", group: "NTP", mode: "live", type: "keyring",
  defaultIds: ["65535"], storedIds: ["65535", "3"]
};
context.rows.clear();
context.drafts.clear();
context.rows.set(keyField.id, { field: keyField, keys: { revealed: undefined } });
context.drafts.set(keyField.id, {
  raw: [{ id: "65535", key: "B".repeat(32) }, { id: "4", key: "********" }, { id: "", key: "" }, { id: "", key: "" }]
});
const keyRecap = () => Array.from(vm.runInContext("recapEntries()", context), (entry) =>
  [entry.default, entry.stored, entry.proposed].map((pair) => Array.from(pair)));
assert.deepEqual(keyRecap(), [
  [["65535", "********"], ["65535", "********"], ["65535", "********"]],
  [["", ""], ["3", "********"], ["4", "********"]]
], "One recap row per changed pair, masked like the key ring");
context.rows.get(keyField.id).keys.revealed = { default: ["D".repeat(32)], stored: ["A".repeat(32), "C".repeat(32)] };
assert.deepEqual(keyRecap(), [
  [["65535", "D".repeat(32)], ["65535", "A".repeat(32)], ["65535", "B".repeat(32)]],
  [["", ""], ["3", "C".repeat(32)], ["4", "C".repeat(32)]]
], "Unmasked rings show values; a changed ID retains its stored value");

console.log("PASS: WebUI single apply button, restart labelling, proposal recap table and disabled actions");

function testLoginPolicyApply() {
  const ui = vm.createContext({
    ...context, settingsBusy: false, session: null, rows: new Map(), drafts: new Map(),
    needsAuthorization: () => false
  });
  for (const [id, type, stored] of [["webuiMode", "enum", 1], ["httpEnabled", "bool", true],
    ["httpsEnabled", "bool", true], ["loginRequired", "bool", true]])
    ui.rows.set(id, testRow({ id, label: id, type, stored, mode: "restart" }));
  ui.drafts.set("loginRequired", { value: "0", raw: "0", error: "" });
  vm.runInContext(section("function booleanValue(", "function secretIndicator("), ui);
  vm.runInContext(section("function setFieldInput(", "function editableCredential("), ui);
  vm.runInContext(section("const accessFields =", "function ptpKeyError("), ui);
  vm.runInContext(section("function eligible(", "async function loadSettings("), ui);
  vm.runInContext("updateActions()", ui);
  assert.equal(buttons.get("apply-all").disabled, false,
    "Disabling login with HTTP enabled must leave Apply all actionable over HTTPS");
  assert.equal(buttons.get("draft-summary").hidden, true);
  assert.equal(buttons.get("apply-all").textContent, "Apply all proposals and restart");
  assert.equal(ui.rows.get("loginRequired").error.hidden, true);
  console.log("PASS: HTTPS login-bypass proposal is valid and Apply all remains enabled");
}

testLoginPolicyApply();

function testConfirmationLabels() {
  const yes = {}, no = {};
  const dialog = {
    open: false,
    querySelector: (selector) => selector.includes('"yes"') ? yes : no,
    showModal() { this.open = true; },
    close() { this.open = false; }
  };
  const elements = new Map([["confirmation", dialog]]);
  let focused;
  const popup = vm.createContext({
    $: (id) => {
      if (!elements.has(id)) elements.set(id, {
        setAttribute(name, value) { this[name] = value; },
        focus() { focused = id; }
      });
      return elements.get(id);
    },
    session: {},
    settleConfirmation: undefined
  });
  vm.runInContext(section("function maskAuthEntries(", "for (const id of authEntryIds)"), popup);
  vm.runInContext(section("function confirmAction(", '$("confirmation").querySelector("form")'), popup);
  vm.runInContext('confirmAction("Discard?", "Discard proposals", false, true)', popup);
  assert.equal(yes.textContent, "Yes");
  assert.equal(no.textContent, "No");
  assert.equal(focused, undefined, "Prompts without a credential keep the dialog's default focus");
  elements.get("confirmation-password").type = "text";
  elements.get("confirmation-password-eye")["aria-pressed"] = "true";
  vm.runInContext('finishConfirmation(false); confirmAction("Authorize?", "Authorize changes", true)', popup);
  assert.equal(focused, "confirmation-password", "Credential prompts focus the entry so typing goes into it");
  assert.equal(elements.get("confirmation-password").type, "password", "Credential prompts always open masked");
  assert.equal(elements.get("confirmation-password-eye")["aria-pressed"], "false");
  assert.equal(elements.get("confirmation-password-eye").disabled, false);
  assert.equal(yes.textContent, "Continue", "Other confirmation labels are preserved");
  assert.equal(no.textContent, "Cancel");
  vm.runInContext('finishConfirmation(false); confirmAction("Restart the ESP32TimeServer?", "Restart detail", true, false, "Restart the ESP32TimeServer")', popup);
  assert.equal(elements.get("confirmation-action").textContent, "Restart the ESP32TimeServer");
  assert.equal(elements.get("confirmation-action").hidden, false);
  vm.runInContext('finishConfirmation(false); session = { loginBypass: true }; confirmAction("Authorize?", "Authorize changes", true)', popup);
  assert.match(elements.get("confirmation-credential-label").textContent, /administrator password or .*webui authorize/,
    "Login bypass accepts the administrator password or a serial code");
  assert.equal(elements.get("confirmation-password").autocomplete, "current-password");
}
testConfirmationLabels();

function testSecurityEntries() {
  const html = fs.readFileSync(path.join(webuiDir, "index.html"), "utf8");
  const css = fs.readFileSync(path.join(webuiDir, "style.css"), "utf8");
  const markup = html.match(/<details class="settings-group" id="security-group"[\s\S]*?<\/details>/)?.[0];
  assert.ok(markup, "The security section remains collapsible");
  const elements = new Map();
  function element(tagName, id) {
    return {
      tagName, id, children: [], hidden: false,
      get childElementCount() { return this.children.length; },
      append(...children) {
        for (const child of children) {
          if (child.parent) child.remove();
          child.parent = this;
          this.children.push(child);
        }
      },
      replaceChildren() { this.children = []; },
      remove() { this.parent.children.splice(this.parent.children.indexOf(this), 1); },
      before(...children) {
        for (const child of children) {
          if (child.parent) child.remove();
          child.parent = this.parent;
          this.parent.children.splice(this.parent.children.indexOf(this), 0, child);
        }
      },
      after(...children) {
        for (const child of children.reverse()) {
          if (child.parent) child.remove();
          child.parent = this.parent;
          this.parent.children.splice(this.parent.children.indexOf(this) + 1, 0, child);
        }
      },
      addEventListener() { },
      setAttribute() { },
      contains() { return false; }
    };
  }
  const root = element("DIV", "settings-groups");
  elements.set(root.id, root);
  const stack = [root];
  for (const match of markup.matchAll(/<(\/?)([a-z][a-z0-9]*)\b([^>]*)>/gi)) {
    if (match[1]) { stack.pop(); continue; }
    const id = match[3].match(/\bid="([^"]+)"/)?.[1];
    const node = element(match[2].toUpperCase(), id);
    node.hidden = /\bhidden\b/.test(match[3]);
    stack.at(-1).append(node);
    if (id) elements.set(id, node);
    if (node.tagName !== "INPUT") stack.push(node);
  }
  elements.set("certificate-expiry", element("P", "certificate-expiry"));
  const security = elements.get("security-group");
  const identity = elements.get("identity");
  const form = elements.get("certificate-form");
  assert.deepEqual(security.children.map((node) => node.tagName), ["SUMMARY", "SECTION", "FORM"],
    "Identity and certificate management are independent, non-collapsible entries");
  assert.equal(elements.get("identity-title").tagName, "H4");
  assert.equal(elements.get("certificate-form-title").tagName, "H4");
  assert.match(css, /\.setting h4,\s*\.identity h4\s*\{/,
    "Both entry headings share the Web UI Login Required heading style");
  assert.match(css, /\.settings-group > \.setting \+ \.identity,\s*\.settings-group > \.certificate-form\s*\{\s*border-top: 1px solid var\(--line\);/,
    "Separators match the existing settings-row separator");
  const layout = vm.createContext({
    $: (id) => elements.get(id),
    normalize: (value) => value.toLowerCase().replace(/[^a-z0-9]/g, ""),
    addReading: (list) => list.append(element("DIV")),
    location: { protocol: "https:" }
  });
  vm.runInContext(section("function clearSettingsGroups()", "let session;"), layout);
  vm.runInContext(section("function renderIdentity(settings)", "function renderSettings()"), layout);
  layout.settings = {
    fingerprint: "ab".repeat(32), certificate: { mode: "self-signed", subject: "fixture" },
    capabilities: { certificate: true }
  };
  for (let rebuild = 0; rebuild < 2; ++rebuild) {
    identity.before(element("ARTICLE", "login-required"));
    root.append(element("DETAILS", "other-group"));
    vm.runInContext("clearSettingsGroups(); renderIdentity(settings)", layout);
    assert.deepEqual(root.children, [security]);
    assert.deepEqual(security.children, [security.children[0], identity, form],
      "Settings refresh retains both static entries and removes generated rows");
    assert.equal(identity.hidden, false);
    assert.equal(form.hidden, false);
  }
  layout.settings.certificate.mode = "uploaded";
  vm.runInContext("renderIdentity(settings)", layout);
  assert.equal(elements.get("identity-title").textContent, "HTTPS certificate identity");
  layout.location.protocol = "http:";
  vm.runInContext("renderIdentity(settings)", layout);
  assert.equal(identity.hidden, false);
  assert.equal(form.hidden, true, "Certificate management remains HTTPS-only");
  layout.location.protocol = "https:";
  layout.settings.capabilities.certificate = false;
  vm.runInContext("renderIdentity(settings)", layout);
  assert.equal(form.hidden, true, "Certificate capability is still required");
  layout.settings = { capabilities: { certificate: true } };
  vm.runInContext("renderIdentity(settings)", layout);
  assert.equal(identity.hidden, true);
  assert.equal(form.hidden, true, "Missing identity retains the prior management visibility");
  for (const id of ["pending", "commit-panel"]) elements.set(id, element("DIV", id));
  Object.assign(layout, {
    maskKeys() { },
    credentialFields: [],
    rows: new Map(),
    drafts: new Map(),
    document: { activeElement: null, documentElement: { dataset: {} }, createTextNode: (text) => ({ text }) },
    make: (tag) => element(tag.toUpperCase()),
    buildRow: (field) => element("ARTICLE", field.id),
    decimal: (value) => value,
    booleanValue: (value) => String(value),
    refreshMs: 5000,
    pollTimer: undefined
  });
  vm.runInContext(section("const groupOrder =", "// Keep the static HTTPS entries"), layout);
  vm.runInContext(section("function sortRank(", "function relatedRows("), layout);
  vm.runInContext(section("function renderSettings()", "function staticIPv4Error()"), layout);
  layout.snapshot = {
    fields: [liveField, restartField],
    fingerprint: "ab".repeat(32), certificate: { mode: "self-signed" },
    capabilities: { certificate: true }
  };
  for (const withIdentity of [true, false]) {
    layout.snapshot.fingerprint = withIdentity ? "ab".repeat(32) : "";
    layout.snapshot.certificate = withIdentity ? { mode: "self-signed" } : {};
    for (let rebuild = 0; rebuild < 2; ++rebuild) {
      vm.runInContext("renderSettings()", layout);
      assert.deepEqual(root.children, [security], "The renamed group reuses the static collapsible section");
      assert.equal(security.hidden, false);
      assert.equal(elements.get("security-group-name").textContent, "Web User Interface");
      assert.deepEqual(security.children.filter((node) => node.tagName === "ARTICLE").map((node) => node.id),
        [liveField.id, restartField.id], "Rendering preserves WebUI fields with or without HTTPS identity");
      assert.equal(identity.hidden, !withIdentity);
      vm.runInContext('expandedGroups.add(normalize("Web User Interface")); renderSettings()', layout);
      assert.equal(security.open, true, "The renamed group stays expanded after settings refresh");
      vm.runInContext("expandedGroups.clear()", layout);
    }
  }
  console.log("PASS: WebUI separate always-expanded HTTPS entries, matching headings/separators and refresh visibility");
}

testSecurityEntries();

function testHoldoverSeconds() {
  const ui = vm.createContext({
    holdoverFields: context.holdoverFields,
    drafts: new Map(), unavailable: "Unavailable",
    Event,
    make: (...args) => ({
      ...context.make(...args),
      validity: { badInput: false },
      setAttribute() { },
      addEventListener(event, handler) { this[event] = handler; },
      dispatchEvent(event) { this[event.type]?.(event); }
    })
  });
  vm.runInContext(section("const steppedHoldoverFields", "let keyReveal;"), ui);
  vm.runInContext(section("function booleanValue(", "function addReading("), ui);
  vm.runInContext(section("function fieldDescription(", "function editableCredential("), ui);
  vm.runInContext(section("function updateDraft(", "function schemaFields("), ui);
  for (const id of context.holdoverFields) {
    const field = { id, label: id, type: "integer", min: 0, max: 3596500000, unit: "us", stored: 180000000 };
    ui.field = field;
    const input = vm.runInContext("fieldInput(field, 'duration')", ui);
    assert.equal(input.min, "0");
    assert.equal(input.max, "3596.5");
    const customStep = id !== "ptpL3UdpHoldoverDurationUs";
    assert.equal(input.step, customStep ? "any" : "0.000001");
    assert.equal(vm.runInContext("settingText(field, field.stored)", ui), "180 s");
    assert.equal(vm.runInContext("holdoverSeconds(field.stored)", ui), "180");
    assert.match(vm.runInContext("fieldDescription(field)", ui), /0 to 3596\.5 seconds/);
    ui.row = { field, input: { value: "", validity: { badInput: false } } };
    for (const [seconds, microseconds] of [
      ["0", "0"], ["240", "240000000"], ["3596.5", "3596500000"], ["0.000001", "1"]
    ]) {
      ui.row.input.value = seconds;
      vm.runInContext("updateDraft(row)", ui);
      assert.equal(ui.drafts.get(id).value, microseconds);
      assert.equal(ui.drafts.get(id).error, "");
      assert.equal(vm.runInContext("settingText(field, drafts.get(field.id).value)", ui), `${seconds} s`);
    }
    for (const invalid of ["", "-1", "360000001", "3600", "3596.500001", "0.0000001", "abc"]) {
      ui.row.input.value = invalid;
      vm.runInContext("updateDraft(row)", ui);
      assert.ok(ui.drafts.get(id).error, `Reject invalid seconds: ${invalid}`);
    }
    ui.row.input.value = "180.000000";
    vm.runInContext("updateDraft(row)", ui);
    assert.equal(ui.drafts.has(id), false, "Unchanged stored duration creates no proposal");
    if (!customStep) continue;
    ui.row.input = input;
    const controls = vm.runInContext("holdoverStepper(field, row.input)", ui);
    input.addEventListener("input", () => vm.runInContext("updateDraft(row)", ui));
    for (const [start, increase, expected] of [
      ["0", true, "1"], ["180.123456", true, "181.123456"], ["3595.75", true, "3596.5"],
      ["3596", true, "3596.5"], ["3596.5", true, "3596.5"],
      ["3596.5", false, "3596"], ["3596.000001", false, "3596"], ["3596", false, "3595"],
      ["94.125", false, "93.125"], ["0.5", false, "0"], ["0", false, "0"]
    ]) {
      input.value = start;
      controls.children[increase ? 2 : 1].click();
      assert.equal(input.value, expected, `${id}: step ${increase ? "up" : "down"} from ${start}`);
    }
    input.value = "3596.5";
    let prevented = false;
    input.keydown({ key: "ArrowDown", preventDefault() { prevented = true; } });
    assert.ok(prevented);
    assert.equal(input.value, "3596");
    assert.equal(ui.drafts.get(id).value, "3596000000");
    assert.equal(ui.drafts.get(id).error, "");
  }
  console.log("PASS: WebUI one-second holdover controls, boundary steps and exact fractional proposals");
}

testHoldoverSeconds();

async function testAccessModeProposal() {
  const confirmations = [];
  const field = { id: "webuiMode", type: "enum", stored: 1 };
  const row = { field, input: { value: "2", selectedOptions: [{ disabled: false }] } };
  const drafts = new Map();
  const rows = new Map([[field.id, row]]);
  for (const [id, stored] of [["httpEnabled", false], ["httpsEnabled", false], ["loginRequired", true]])
    rows.set(id, { field: { id, type: "bool", stored } });
  let accept = false;
  const switchReads = [];
  const ui = vm.createContext({
    row, drafts, rows, location: { protocol: "https:" },
    async confirmAction(title, copy, credential, yesNo, actionLabel, okOnly) {
      confirmations.push([title, copy, okOnly === true]);
      return accept || okOnly ? {} : null;
    },
    async request(path) { assert.equal(path, "/api/switch"); return switchReads.shift(); },
    checkExpired() { return false; },
    updateActions() { }
  });
  vm.runInContext(section("function booleanValue(", "function secretIndicator("), ui);
  vm.runInContext(section("function setFieldInput(", "function editableCredential("), ui);
  vm.runInContext(section("async function externalSwitchOn(", "function schemaFields("), ui);
  vm.runInContext(section("const accessFields =", "function ptpKeyError("), ui);
  const propose = () => vm.runInContext("updateFieldProposal(row)", ui);

  // Switch off at selection and still off after OK: no proposal, the selection returns to Enabled.
  switchReads.push({ available: true, on: false }, { available: true, on: false });
  await propose();
  assert.equal(drafts.has(field.id), false);
  assert.equal(row.input.value, "1");
  assert.deepEqual(confirmations.pop().slice(0, 1), ["External switch is off"]);
  // Off at selection, turned on before OK: the proposal is created.
  row.input.value = "2";
  switchReads.push({ available: true, on: false }, { available: true, on: true });
  await propose();
  assert.equal(drafts.get(field.id).value, "2");
  assert.match(confirmations.pop()[1], /must be in the 'on' position/);
  drafts.delete(field.id);
  // Unavailable pin: no re-check and no proposal.
  row.input.value = "2";
  switchReads.push({ available: false, on: false });
  await propose();
  assert.equal(drafts.has(field.id), false);
  assert.equal(switchReads.length, 0);
  assert.equal(confirmations.pop()[0], "External switch unavailable");
  // On at selection: no popup.
  row.input.value = "2";
  switchReads.push({ available: true, on: true });
  await propose();
  assert.equal(confirmations.length, 0);
  assert.equal(drafts.get(field.id).value, "2");
  assert.match(vm.runInContext("accessError()", ui), /Enable HTTP or HTTPS/);
  row.input.value = "0";
  await propose();
  assert.equal(row.input.value, "2", "Cancel restores the previous proposal");
  assert.match(confirmations[0][1], /Web UI access will no longer be available after restart\. However, stored values will continue to govern how the ESP32TimeServer operates\..*type 'webui enable' in the serial console\./);
  row.input.value = "0";
  accept = true;
  await propose();
  assert.equal(drafts.get(field.id).value, "0");
  assert.equal(vm.runInContext("accessError()", ui), "");
  drafts.set("webuiMode", { value: "1" });
  drafts.set("httpEnabled", { value: "1" });
  drafts.set("loginRequired", { value: "0" });
  assert.equal(vm.runInContext("accessError()", ui), "",
    "HTTPS permits enabling HTTP with login bypass in the same proposal");
  rows.get("httpEnabled").field.stored = true;
  drafts.delete("httpEnabled");
  assert.equal(vm.runInContext("accessError()", ui), "",
    "HTTPS permits disabling login while HTTP is already enabled");
  drafts.set("loginRequired", { value: "1" });
  rows.get("loginRequired").field.stored = false;
  assert.equal(vm.runInContext("accessError()", ui), "", "HTTPS permits restoring login");
  ui.location.protocol = "http:";
  assert.match(vm.runInContext("accessError()", ui), /over HTTPS/,
    "HTTP still cannot change login policy");
  console.log("PASS: WebUI switch mode needs the switch on, requires a transport and disabling warns without changing stored values");
}

function testSignOutTheme() {
  for (const theme of ["dark", "light"]) {
    const document = {
      documentElement: {
        dataset: { theme },
        removeAttribute(name) { if (name === "data-theme") delete this.dataset.theme; }
      }
    };
    const ui = vm.createContext({
      document, clearTimeout() { }, idleTimer: 0, activityTimer: 0, sessionCheckTimer: undefined,
      authGeneration: 0, maskKeys() { }, resetDraftStorage() { },
      stopPolling() { }, finishConfirmation() { }, clearLive() { },
      clearSettingsGroups() { }, renderIdentity() { }, setStatus() { },
      showView() { },
      $: () => ({ reset() { } }), rows: new Map(), drafts: new Map(),
      expandedGroups: new Set()
    });
    vm.runInContext(section("function clearSession(", "function checkExpired("), ui);
    vm.runInContext('clearSession("signedOut")', ui);
    assert.equal(document.documentElement.dataset.theme, theme, "Sign-out preserves the effective theme");
  }
  console.log("PASS: Sign-out preserves both dark and light themes");
}
testSignOutTheme();

function testCertificateExpiryWarning() {
  const prompts = [];
  const ui = vm.createContext({ confirmAction: (...args) => { prompts.push(args); } });
  vm.runInContext(section("function normalize(value)", "function make("), ui);
  vm.runInContext(section("function warnCertificateExpiry(", "function setAuthBusy("), ui);
  const warn = (certificate) => { ui.certificate = certificate; vm.runInContext("warnCertificateExpiry(certificate)", ui); };
  warn(undefined);
  warn({ mode: "Self-signed", expiryWarning: false, expiresAt: "2027-06-01 08:00" });
  assert.equal(prompts.length, 0, "No pop-up unless the device flags the active certificate");
  warn({ mode: "Self-signed", expiryWarning: true, expiresAt: "2027-06-01 08:00" });
  assert.deepEqual(prompts[0].slice(0, 2), ["HTTPS certificate expires soon",
    "The HTTPS certificate expires on 2027-06-01 08:00. To renew it, run 'webui self-signed-certificate-reset' on the serial console, then download, verify and trust the new certificate."]);
  assert.deepEqual(prompts[0].slice(2), [false, false, "", true], "The warning is a single OK-only message");
  warn({ mode: "Uploaded", expiryWarning: true, expired: true, expiresAt: "", validUntil: "2027-06-01" });
  assert.deepEqual(prompts[1].slice(0, 2), ["HTTPS certificate expired",
    "The HTTPS certificate expired on 2027-06-01. To renew it, upload a replacement certificate."]);
}
testCertificateExpiryWarning();
console.log("PASS: WebUI certificate expiry pop-up is a single OK-only message with expiry time and renewal hint");

async function testCertificateNeedsGnssTime() {
  const prompts = [];
  const requests = [];
  const statuses = [];
  const element = { files: [{ size: 10 }], reset() { } };
  const ui = vm.createContext({
    $: () => element, Blob: class { constructor(parts) { this.parts = parts; } },
    settingsBusy: false, settingsReady: true, authBusy: false, view: "console", authGeneration: 1,
    location: { protocol: "https:" }, capabilities: () => ({ certificate: true }),
    snapshot: { revision: "fixture", certificate: { mode: "Self-signed" } },
    confirmAction: async (...args) => { prompts.push(args); return args[2] ? { password: "proof" } : null; },
    setStatus: (...args) => statuses.push(args), updateActions() { }, loadSettings: async () => true,
    clearSession() { }, request: async (...args) => { requests.push(args); throw ui.failure; }
  });
  vm.runInContext(section("function normalize(value)", "function make("), ui);
  vm.runInContext(section("async function updateCertificate(", "$(\"certificate-form\").addEventListener"), ui);
  ui.lastLive = { gnssInitiallySynchronized: false };
  await vm.runInContext('updateCertificate("reset")', ui);
  assert.deepEqual(prompts, [["Self-signed certificate not reset",
    "The self-signed certificate cannot be reset until a valid GNSS date and time have been established.", false, false, "", true]],
    "Reset without GNSS time is refused with an OK-only pop-up before asking for a password");
  ui.snapshot.certificate.mode = "Uploaded";
  await vm.runInContext('updateCertificate("upload")', ui);
  assert.deepEqual(prompts[1], ["HTTPS certificate not imported",
    "The HTTPS certificate cannot be imported until a valid GNSS date and time have been established.", false, false, "", true]);
  assert.equal(requests.length, 0, "Nothing is sent to the device without GNSS time");

  // The device remains authoritative: its GNSS-time rejections are also shown as an OK-only pop-up.
  ui.lastLive = { gnssInitiallySynchronized: true };
  ui.failure = Object.assign(new Error("Certificate not imported: outside its validity period."), { statusCode: 400, gnssTime: true });
  prompts.length = 0;
  await vm.runInContext('updateCertificate("upload")', ui);
  assert.equal(requests.length, 1);
  assert.deepEqual(prompts[1], ["HTTPS certificate not imported", "Certificate not imported: outside its validity period.",
    false, false, "", true]);
  assert.deepEqual(statuses.at(-1), ["certificate-status", "Certificate not imported: outside its validity period.", "error"]);
  ui.failure.gnssTime = false;
  prompts.length = 0;
  await vm.runInContext('updateCertificate("upload")', ui);
  assert.equal(prompts.length, 1, "Other certificate errors stay inline");
  console.log("PASS: WebUI certificate reset and import need device GNSS time and report GNSS-time refusals in OK-only pop-ups");
}

function testDraftPersistence() {
  const ring = { id: "ntp_symmetric_keys", type: "keyring", storedIds: ["7"] };
  const fields = [
    { id: "HostName", type: "text" },
    { id: "MQTTPassword", type: "secret" },
    { id: "OTEPassword", type: "secret" },
    ring
  ];
  const drafts = new Map([
    ["HostName", { raw: "clock\"1", value: "clock\"1", error: "" }],
    ["MQTTPassword", { raw: "", value: "", remove: true, error: "" }],
    ["OTEPassword", { raw: "ote-pass", value: "ote-pass", error: "" }],
    [ring.id, { raw: [{ id: "7", key: "********" }, { id: "9", key: "k".repeat(32) }, { id: "", key: "" }, { id: "", key: "" }] }]
  ]);
  const store = vm.createContext({
    drafts, rows: new Map(fields.map((field) => [field.id, { field }])),
    snapshot: { fields }, location: { protocol: "https:" },
    keyFields: [ring.id], credentialFields: ["MQTTUsername", "MQTTPassword", "OTEPassword"],
    authGeneration: 0, setTimeout() { }, clearTimeout() { }
  });
  vm.runInContext(section("// Uncommitted proposals are kept on the device", "const accessCopy"), store);
  vm.runInContext("draftsLoaded = true", store);
  const saved = vm.runInContext("unsavedDrafts()", store);
  assert.equal(JSON.stringify(Object.keys(JSON.parse(saved.drafts).d)), '["HostName"]', "Only non-secret proposals are readable over HTTP");
  assert.equal(JSON.stringify(Object.keys(JSON.parse(saved.secretDrafts).d)), JSON.stringify(["MQTTPassword", "OTEPassword", ring.id]));
  store.location.protocol = "http:";
  assert.equal(vm.runInContext("serializeDrafts()", store).secretDrafts, undefined, "HTTP never replaces secret proposals");
  assert.equal(vm.runInContext("draftsAtRisk()", store), true, "HTTP credential proposals stay in the page only");
  store.location.protocol = "https:";

  store.saved = saved;
  drafts.clear();
  vm.runInContext("savedDrafts = {}; restoreDrafts(saved)", store);
  assert.equal(drafts.get("HostName").raw, "clock\"1");
  assert.equal(drafts.get("MQTTPassword").remove, true);
  assert.equal(drafts.get("OTEPassword").raw, "ote-pass");
  assert.equal(JSON.stringify(drafts.get(ring.id).raw.slice(0, 2).map(({ id, key }) => [id, key])),
    JSON.stringify([["7", "********"], ["9", "k".repeat(32)]]));
  assert.equal(vm.runInContext("unsavedDrafts()", store), null, "Restored proposals match the kept copy");

  drafts.clear();
  drafts.set("HostName", { raw: "newer", value: "newer", error: "" });
  ring.storedIds = ["8"];
  vm.runInContext("restoreDrafts(saved)", store);
  assert.equal(drafts.get("HostName").raw, "newer", "Proposals made since sign-in take precedence");
  assert.equal(drafts.has(ring.id), false, "Key ring proposals referring to replaced stored keys are dropped");
  assert.equal(drafts.has("OTEPassword"), true);
  console.log("PASS: WebUI proposals round-trip through device storage, keeping secrets HTTPS-only");
}
testDraftPersistence();

async function testTakeover() {
  const requests = [];
  const logoffs = [];
  const responses = [];
  const ui = vm.createContext({
    drafts: new Map([["HostName", { raw: "clock", value: "clock", error: "" }]]),
    rows: new Map([["HostName", { field: { id: "HostName", type: "text" } }]]),
    snapshot: { fields: [{ id: "HostName", type: "text" }] }, location: { protocol: "http:" },
    keyFields: [], credentialFields: [], authGeneration: 0, settingsBusy: false,
    session: { csrf: "c".repeat(64) }, URLSearchParams, TextEncoder,
    performance: { now: () => 0 }, setTimeout() { }, clearTimeout() { }, delay: async () => { },
    finishConfirmation() { }, setStatus() { },
    clearSession: (...args) => logoffs.push(args),
    request: async (path, options) => {
      requests.push([path, options.data.toString(), options.csrf]);
      const next = responses.shift();
      if (next instanceof Error) throw next;
      return next;
    },
    ApiError: class extends Error { constructor(message, statusCode) { super(message); this.statusCode = statusCode; } }
  });
  vm.runInContext(section("// Uncommitted proposals are kept on the device", "const accessCopy"), ui);
  vm.runInContext("draftsLoaded = true", ui);
  responses.push({ saved: true, signedOut: true });
  await vm.runInContext("handOff()", ui);
  assert.equal(requests[0][0], "/api/drafts");
  const form = new URLSearchParams(requests[0][1]);
  assert.equal(form.get("handoff"), "1");
  assert.deepEqual(Object.keys(JSON.parse(form.get("drafts")).d), ["HostName"], "The handoff saves the latest proposals");
  assert.equal(logoffs[0][1], "Signed out because you signed in elsewhere.");

  const offer = { csrf: "a".repeat(64), takeover: "b".repeat(64) };
  ui.offer = offer;
  ui.confirmAction = async () => true;
  requests.length = 0;
  responses.push(new ui.ApiError("busy", 503), { takeoverPending: true }, { authenticated: true });
  const result = await vm.runInContext("takeOver(offer)", ui);
  assert.equal(result.authenticated, true, "A busy device and a pending handoff are retried until sign-in completes");
  assert.equal(requests.length, 3);
  for (const [path, data, csrf] of requests)
    assert.ok(path === "/api/login" && data === "ticket=" + offer.takeover && csrf === offer.csrf);

  ui.confirmAction = async () => false;
  requests.length = 0;
  assert.equal(await vm.runInContext("takeOver(offer)", ui), null, "Declining leaves the other session signed in");
  assert.equal(requests.length, 0);
  ui.offer = { csrf: offer.csrf, takeover: "not-a-ticket" };
  await assert.rejects(vm.runInContext("takeOver(offer)", ui));
  console.log("PASS: WebUI takeover saves the old page's proposals and retries until the other session is signed out");
}

async function testSessionAndRestart() {
  let now = 0;
  let nextTimer = 0;
  const timers = new Map();
  const logoffs = [];
  const requests = [];
  const idle = vm.createContext({
    session: { csrf: "fixture-csrf" },
    authGeneration: 0,
    authBusy: false,
    settingsBusy: false,
    document: { hidden: false },
    performance: { now: () => now },
    URLSearchParams,
    ApiError: Error,
    setTimeout: (run, delay) => {
      const id = ++nextTimer;
      timers.set(id, { run, at: now + delay });
      return id;
    },
    clearTimeout: (id) => timers.delete(id),
    clearSession: (...args) => { logoffs.push(args); },
    request: async (...args) => {
      requests.push(args);
      return { authenticated: true, automaticTimeoutMinutes: 5, idleRemainingMs: 300000 };
    },
    checkExpired: () => false,
    setStatus() { },
    drafts: new Map(),
    holdoverFields: context.holdoverFields
  });
  vm.runInContext(section("let sessionTimeoutMinutes", "function normalize("), idle);
  vm.runInContext(section("function decimal(value)", "function secretIndicator("), idle);
  vm.runInContext(section("function fieldDescription(field)", "function fieldInput("), idle);
  vm.runInContext(section("function updateDraft(row)", "function schemaFields("), idle);

  const field = { id: "webUIAutomaticTimeoutMinutes", type: "integer", min: 0, max: 60, stored: 15 };
  for (const value of ["0", "5", "60", "1", "2", "3", "4", "61", "-1", "2.5"]) {
    idle.row = { field, input: { value, validity: { badInput: false } } };
    vm.runInContext("updateDraft(row)", idle);
    assert.equal(!!idle.drafts.get(field.id).error, !["0", "5", "60"].includes(value), value);
  }
  assert.equal(vm.runInContext("fieldDescription(row.field)", idle),
    "0 (no automatic time out) or 5 to 60 minutes");

  async function advance(ms) {
    const target = now + ms;
    for (; ;) {
      const due = [...timers].filter(([, timer]) => timer.at <= target).sort((a, b) => a[1].at - b[1].at)[0];
      if (!due) break;
      timers.delete(due[0]);
      now = due[1].at;
      await due[1].run();
    }
    now = target;
  }
  vm.runInContext("setSessionTimeout(5, 60000)", idle);
  await advance(59999);
  assert.equal(logoffs.length, 0);
  await advance(1);
  assert.equal(logoffs[0][0], "signedOut", "An idle Settings page logs off at its remaining deadline");

  vm.runInContext("setSessionTimeout(0, 0); noteActivity({isTrusted:true})", idle);
  await advance(24 * 60 * 60000);
  assert.equal(logoffs.length, 1, "Zero disables automatic logout");
  assert.equal(requests.length, 0);

  vm.runInContext("setSessionTimeout(5, 300000); noteActivity({isTrusted:false})", idle);
  await advance(0);
  assert.equal(requests.length, 0, "Synthetic/background events do not refresh activity");
  vm.runInContext("noteActivity({isTrusted:true})", idle);
  await advance(0);
  assert.equal(requests.length, 1);
  assert.equal(requests[0][0], "/api/session");
  assert.ok(requests[0][1].data instanceof URLSearchParams);
  vm.runInContext("noteActivity({isTrusted:true}); noteActivity({isTrusted:true})", idle);
  await advance(29999);
  assert.equal(requests.length, 1);
  await advance(1);
  assert.equal(requests.length, 2, "Activity is bounded and the last event is sent");
  await advance(299999);
  assert.equal(logoffs.length, 1);
  await advance(1);
  assert.equal(logoffs.length, 2, "The refreshed deadline still expires after inactivity");
  for (const minutes of [1, 2, 3, 4, 61])
    assert.throws(() => vm.runInContext(`setSessionTimeout(${minutes}, ${minutes * 60000})`, idle));

  const restartLogoffs = [];
  const passwords = [];
  let submitted = 0;
  let confirmation = { password: "fixture" };
  const restartPrompts = [];
  const restart = vm.createContext({
    settingsBusy: false, settingsReady: true, authBusy: false, view: "console", authGeneration: 0,
    snapshot: { revision: "fixture", pendingRestart: true },
    session: { csrf: "fixture-csrf" },
    location: { protocol: "https:", hostname: "fixture" },
    drafts: new Map(), rows: new Map(),
    mqttBrokerFields: [], credentialFields: [], keyFields: [], transportFields: [],
    layer2Fields: [], ipModeField: "PreferIPvX",
    capabilities: () => ({ apply: true, restart: true, defaults: true }),
    proposesLayer2Only: () => false,
    confirmAction: async (...args) => { restartPrompts.push(args); return confirmation && { ...confirmation }; },
    document: { activeElement: null },
    $: () => ({ contains: () => false, setAttribute() { } }),
    updateActions() { }, setStatus() { },
    saveDrafts: async () => true,
    URLSearchParams,
    request: async (url, { data }) => { ++submitted; passwords.push(data.get("password")); return { restarting: true }; },
    clearSession: (...args) => restartLogoffs.push(args),
    loadSettings: () => { throw new Error("Do not reload Settings after scheduling a restart"); },
    checkExpired: () => false
  });
  vm.runInContext(section("async function commit(", "async function updateCertificate("), restart);
  await vm.runInContext('commit("restart", [], "all")', restart);
  assert.equal(submitted, 1);
  assert.equal(restartPrompts[0][2], true, "Apply all proposals and restart always prompts for the password");
  assert.equal(passwords[0], "fixture");
  assert.equal(restartLogoffs[0][0], "signedOut");
  await vm.runInContext('commit("defaults", [], "all")', restart);
  assert.equal(restartLogoffs[1][0], "signedOut", "Defaults requiring reboot also return to Logon");
  confirmation = null;
  await vm.runInContext('commit("restart", [], "all")', restart);
  confirmation = { password: "" };
  await vm.runInContext('commit("restart", [], "all")', restart);
  assert.equal(submitted, 2, "Cancel or a blank password does not log off or schedule a restart");
  assert.equal(restartLogoffs.length, 2);
  restart.snapshot.pendingRestart = false;
  confirmation = { password: "fixture" };
  await vm.runInContext('commit("reboot", [], "all")', restart);
  assert.equal(submitted, 3, "Standalone restart works without pending settings");
  assert.deepEqual(restartPrompts.at(-1), [
    "Restart the ESP32TimeServer?",
    "An ESP32TimeServer restart is not normally required.",
    true, false, "Continue only when needed."
  ]);
  restart.saveDrafts = async () => false;
  await vm.runInContext('commit("reboot", [], "all")', restart);
  assert.equal(submitted, 3, "Standalone restart must not lose unsaved proposals");
  console.log("PASS: WebUI timeout bounds, idle logout, zero timeout, bounded activity and restart Logon screen");
}

async function testNtpKeys() {
  assert.match(section("function buildRow(", "function updateDraft("),
    /if \(field\.type === "keyring"\) return buildSymmetricKeyRing\(field, index, number\);/);
  function make(tag, text, className) {
    return {
      tag, text, className, children: [], value: "", isConnected: true, attrs: {},
      classList: { add() { } },
      append(...children) {
        for (const child of children) child.parent = this;
        this.children.push(...children);
      },
      prepend(...children) { this.children.unshift(...children); },
      after(...children) {
        for (const child of children) child.parent = this.parent;
        this.parent.children.splice(this.parent.children.indexOf(this) + 1, 0, ...children);
      },
      get nextElementSibling() { return this.parent.children[this.parent.children.indexOf(this) + 1]; },
      setAttribute(name, value) { this.attrs[name] = value; },
      addEventListener(event, handler) { this[event] = handler; }
    };
  }
  const requests = [];
  const ui = vm.createContext({
    make, rows: new Map(), drafts: new Map(), location: { protocol: "https:" },
    ntpKeyRing: "ntp_symmetric_keys", ptpKeyRing: "ptp_l2_symmetric_keys", maskedKey: "********",
    settingsReady: true, settingsBusy: false, snapshot: { revision: "fixture" },
    authGeneration: 0, activeTab: "settings", document: { hidden: false },
    keyReveal: undefined, AbortController, URLSearchParams, crypto: require("node:crypto").webcrypto,
    addReading(list, label, value) {
      const line = make("div"), term = make("dt", label);
      line.append(term, make("dd", value));
      list.append(line);
      return term;
    },
    updateActions() { }, renderRecap() { }, commit() { }, eligible: () => [],
    confirmAction: async () => { throw new Error("Revealing keys must not prompt"); },
    checkExpired: () => false, ApiError: Error,
    setTimeout: () => { throw new Error("Revealed keys must not auto-mask"); }, clearTimeout() { },
    request: async (url, options) => {
      requests.push([url, options.data]);
      assert.equal(options.data.get("source"), "all", "One request reveals every source");
      assert.ok(!options.data.has("id"));
      const values = (letter, ids) => ids.map(() => letter.repeat(32));
      return { default: values("D", ui.field.defaultIds), stored: values("A", ui.field.storedIds) };
    }
  });
  vm.runInContext(section("function eyeButton(", "function buildSymmetricKeyRing("), ui);
  vm.runInContext(section("function buildSymmetricKeyRing(", "function buildRow("), ui);
  const numbered = vm.runInContext("fieldHeading('OTE Port', 3)", ui);
  assert.equal(numbered.text, "OTE Port", "The entry number is not part of the label");
  assert.deepEqual(numbered.children.map((child) => [child.text, child.className, child.attrs["aria-hidden"]]),
    [["03", "group-num field-num", "true"]]);
  assert.equal(vm.runInContext("fieldHeading('OTE Port', 12)", ui).children[0].text, "12");
  assert.equal(vm.runInContext("fieldHeading('OTE Port')", ui).children.length, 0);
  for (const count of [0, 1, 2, 4]) {
    ui.field = {
      id: "ntp_symmetric_keys", label: "NTP Symmetric Keys", mode: "live", maxId: 65535,
      required: false, storedIds: Array.from({ length: count }, (_, i) => String(i + 1)),
      defaultIds: ["65535"], storedCount: count, defaultCount: 1
    };
    ui.drafts.clear();
    const article = vm.runInContext("buildSymmetricKeyRing(field, 0)", ui);
    const proposal = article.children.find((child) => child.tag === "fieldset");
    const groups = proposal.children.filter((child) => child.className === "ntp-key-source");
    assert.deepEqual(groups.map((group) => group.children[0].text),
      ["Firmware default", "Stored", "Proposed"]);
    assert.ok(groups.every((group) => group.children[1].children.length === 4));
    const sourceInputs = groups.slice(0, 2).flatMap((group) =>
      group.children[1].children.map((slot) => slot.children));
    assert.ok(sourceInputs.flat().every((input) => input.readOnly));
    const slots = groups[2].children[1].children;
    assert.equal(slots.length, 4, "Always show four pairs, independent of compiled/stored count");
    const inputs = slots.map((slot) => [slot.children[0], slot.children[1]]);
    assert.ok(slots.every((slot) => slot.children[2].text === "Generate"));
    assert.ok(slots.every((slot, i) => slot.children[2].hidden === (i < count)), "Generate shows only for empty pairs");
    const buttons = proposal.children.filter((child) => child.tag === "button");
    assert.equal(buttons.length, 2, "Only one eye and one Apply button; no Add/Remove");
    assert.equal(buttons[1].text, "Apply now");
    assert.equal(buttons[1].hidden, true, "Apply now starts hidden until Proposed differs from Stored");
    assert.equal(ui.drafts.size, 0);
    for (let i = count; i < 4; ++i) assert.deepEqual(inputs[i].map((input) => input.value), ["", ""]);
    const eye = buttons[0];
    const requestCount = requests.length;
    await eye.click();
    assert.equal(requests.length, requestCount + 1, "Revealing all 12 values uses a single request");
    assert.ok(inputs.every(([, value]) => value.type === "text"));
    assert.ok(sourceInputs.every(([, value]) => value.type === "text"), "One eye reveals all 12 values");
    assert.equal(sourceInputs[0][1].value, "D".repeat(32));
    assert.equal(ui.drafts.size, 0, "Revealing does not dirty the proposal");
    if (!count) {
      await eye.click();
      assert.equal(sourceInputs[0][1].value, "********");
      continue;
    }
    const [id, key] = inputs[0];
    assert.equal(key.value, "A".repeat(32));
    assert.ok(requests.every(([, data]) => !data.has("password")), "Reveal never requests a password");
    id.value = "7";
    id.input();
    assert.ok(ui.drafts.get(ui.field.id).value.startsWith("7@1:"), "ID-only edits retain the original value");
    await eye.click();
    assert.equal(key.value, "********", "Mask clears fetched values without losing the ID draft");
    assert.ok(inputs.every(([, value]) => value.type === "password"));
    assert.ok(sourceInputs.every(([, value]) => value.type === "password"));
    key.value = "B".repeat(32);
    key.input();
    assert.ok(ui.drafts.get(ui.field.id).value.startsWith(`7:${"B".repeat(32)}`));
    id.value = "1";
    id.input();
    assert.ok(ui.drafts.get(ui.field.id).value.startsWith(`1:${"B".repeat(32)}`), "Value-only edits retain the ID");
    id.value = key.value = "";
    key.input();
    assert.ok(!ui.drafts.get(ui.field.id).ids.includes("1"), "Blanking both fields removes only that pair");
    id.value = "1";
    id.input();
    assert.equal(ui.drafts.size, 0, "Restoring the original ID with a blank value cancels the proposal");
    key.value = "********";
    id.value = "";
    id.input();
    assert.ok(ui.drafts.get(ui.field.id).error, "Clearing only the ID must not delete a still-masked pair");
  }
  ui.drafts.clear();
  const pendingReveals = [];
  ui.request = () => new Promise((resolve) => pendingReveals.push(resolve));
  const pendingArticle = vm.runInContext("buildSymmetricKeyRing(field, 0)", ui);
  const pendingProposal = pendingArticle.children.find((child) => child.tag === "fieldset");
  const proposed = pendingProposal.children.filter((child) => child.className === "ntp-key-source")[2];
  const [pendingId, pendingValue] = proposed.children[1].children[0].children;
  const revealing = pendingProposal.children.find((child) => child.className === "key-eye").click();
  pendingId.value = pendingValue.value = "";
  pendingValue.input();
  pendingReveals.forEach((resolve) => resolve({ value: "A".repeat(32) }));
  await revealing;
  assert.equal(pendingValue.value, "", "An in-flight reveal must not restore a removed proposed pair");
  vm.runInContext("maskKeys()", ui);
  ui.location.protocol = "http:";
  const insecure = vm.runInContext("buildSymmetricKeyRing(field, 0)", ui);
  const disabled = insecure.children.find((child) => child.tag === "fieldset");
  assert.ok(disabled.disabled);
  assert.equal(disabled.children.filter((child) => child.tag === "button").length, 1, "No HTTP reveal");
  ui.location.protocol = "https:";
  const ntpField = ui.field;
  const ptpField = {
    id: "ptp_l2_symmetric_keys", label: "PTP L2 Symmetric Keys", mode: "live", maxId: 4294967295,
    required: false, storedIds: ["4294967295"], defaultIds: ["4"]
  };
  ui.rows.clear();
  ui.drafts.clear();
  const ntpArticle = vm.runInContext("buildSymmetricKeyRing(field, 0)", ui);
  ui.field = ptpField;
  const ptpArticle = vm.runInContext("buildSymmetricKeyRing(field, 1)", ui);
  assert.equal(ptpArticle.children[0].children[0].text, "PTP L2 Symmetric Keys");
  assert.equal(ptpArticle.children[0].children[1].text, "Live");
  const ntpProposal = ntpArticle.children.find((child) => child.tag === "fieldset");
  const ptpProposal = ptpArticle.children.find((child) => child.tag === "fieldset");
  const ntpGroups = ntpProposal.children.filter((child) => child.className === "ntp-key-source");
  const ptpGroups = ptpProposal.children.filter((child) => child.className === "ntp-key-source");
  assert.deepEqual(ptpGroups.map((group) => group.children[0].text), ["Firmware default", "Stored", "Proposed"]);
  assert.ok(ptpGroups.every((group) => group.children[1].children.length === 4));
  const [ptpId, ptpValue] = ptpGroups[2].children[1].children[0].children;
  const ntpValue = ntpGroups[2].children[1].children[0].children[1];
  assert.equal(ptpId.maxLength, 10);
  assert.equal(ptpId.value, "4294967295");
  const ntpEye = ntpProposal.children.find((child) => child.className === "key-eye");
  const ptpEye = ptpProposal.children.find((child) => child.className === "key-eye");
  assert.equal(ptpEye.attrs["aria-label"], "Reveal or mask all Settings secrets");
  const revealOrder = [];
  ui.request = async (url, options) => {
    assert.equal(url, "/api/key/reveal");
    assert.equal(options.data.get("source"), "all");
    const ring = options.data.get("ring");
    revealOrder.push(ring);
    assert.ok(!options.data.has("password"), "Neither reveal request carries a password");
    if (ring === ptpField.id) return { default: ["D".repeat(32)], stored: ["P".repeat(32)] };
    return { default: ["D".repeat(32)], stored: ntpField.storedIds.map(() => "N".repeat(32)) };
  };
  await ntpEye.click();
  assert.deepEqual(revealOrder, [ptpField.id, ntpField.id], "Either eye reveals both rings, PTP first");
  assert.equal(ptpValue.value, "P".repeat(32));
  assert.equal(ntpValue.value, "N".repeat(32));
  assert.equal(ntpEye.attrs["aria-pressed"], "true");
  assert.equal(ptpEye.attrs["aria-pressed"], "true");
  assert.equal(ui.drafts.size, 0);
  ui.document.hidden = true;
  ui.activeTab = "live";
  assert.equal(ptpValue.value, "P".repeat(32), "Leaving the window or settings tab does not mask keys");
  assert.equal(ntpValue.value, "N".repeat(32));
  await ptpEye.click();
  assert.equal(ptpValue.value, "********", "Either eye masks both rings");
  assert.equal(ntpValue.value, "********");
  assert.equal(ntpEye.attrs["aria-pressed"], "false");
  assert.equal(ptpEye.attrs["aria-pressed"], "false");
  const emptyNtp = ntpGroups[2].children[1].children[0].children;
  const [generatedNtpId, generatedNtpValue, generateNtp] = emptyNtp;
  generatedNtpId.value = generatedNtpValue.value = "";
  generatedNtpValue.input();
  assert.equal(generateNtp.hidden, false, "Blanking both boxes shows Generate");
  generatedNtpId.value = " ";
  generatedNtpValue.value = " ";
  generatedNtpValue.input();
  assert.equal(generateNtp.hidden, false, "Whitespace-only boxes are blank");
  const random = [0, 3, 65534, 6, ...Array(32).fill(3), ...Array(32).fill(13),
    ...Array(32).fill(15), ...Array(32).fill(25)];
  ui.crypto = {
    getRandomValues(array) {
      assert.ok(random.length, "The collision test consumed only its expected random values");
      array[0] = random.shift();
      return array;
    }
  };
  await generateNtp.click();
  assert.equal(generatedNtpId.value, "7", "Reject stored/default IDs across both protocols");
  assert.equal(generatedNtpValue.value, "Z".repeat(32), "Reject default, stored and proposed key values");
  assert.equal(generateNtp.hidden, true, "Generate hides once the pair is populated");
  assert.equal(random.length, 0);
  assert.match(ui.drafts.get(ntpField.id).value, /7:Z{32}/);
  const ptpEmpty = ptpGroups[2].children[1].children[1].children;
  let ptpRandomCalls = 0;
  ui.crypto = { getRandomValues(array) { array[0] = ptpRandomCalls++ === 0 ? 4294967293 : 0; return array; } };
  await ptpEmpty[2].click();
  assert.equal(ptpEmpty[0].value, "4294967294", "PTP generation supports IDs above the NTP range");
  assert.match(ptpEmpty[1].value, /^[A-Za-z0-9]{32}$/);
  const failed = ptpGroups[2].children[1].children[2].children;
  const workingRequest = ui.request;
  ui.request = async () => { throw new Error("Generation read failed."); };
  await failed[2].click();
  assert.equal(failed[1].value, "");
  assert.equal(failed[0].value, "");
  assert.equal(failed[2].disabled, false, "Failed generation can be retried");
  assert.equal(failed[2].hidden, false);
  assert.equal(ui.rows.get(ptpField.id).keys.status.textContent, "Generation read failed.");
  let finishGeneration;
  ui.request = () => new Promise((resolve) => { finishGeneration = resolve; });
  const generating = failed[2].click();
  failed[1].value = "M".repeat(32);
  failed[0].value = "12345";
  failed[1].input();
  finishGeneration({ default: ["D".repeat(32)], stored: ntpField.storedIds.map(() => "N".repeat(32)) });
  await generating;
  assert.equal(failed[1].value, "M".repeat(32), "An in-flight generation cannot overwrite manual edits");
  assert.equal(failed[0].value, "12345");
  failed[1].value = failed[0].value = "";
  failed[1].input();
  ui.request = workingRequest;
  ptpEmpty[1].value = ptpEmpty[0].value = "";
  ptpEmpty[1].input();
  generatedNtpId.value = ntpField.storedIds[0];
  generatedNtpValue.value = "********";
  generatedNtpValue.input();
  console.log("PASS: Generated NTP/PTP keys avoid cross-ring collisions, honor ranges and preserve concurrent edits");
  ptpId.value = "4294967294";
  ptpId.input();
  assert.equal(ui.drafts.get(ptpField.id).value, "4294967294@4294967295:");
  ptpId.value = "4294967296";
  ptpId.input();
  assert.ok(ui.drafts.get(ptpField.id).error, "PTP IDs must stay within uint32 bounds");
  ui.request = async (url, options) => {
    if (options.data.get("ring") === ptpField.id) throw new Error("PTP reveal failed.");
    throw new Error("NTP must not be revealed after a failed PTP request");
  };
  await ptpEye.click();
  assert.equal(ntpValue.value, "********", "A failed reveal leaves both rings masked");
  assert.equal(ptpEye.attrs["aria-pressed"], "false");
  ui.credentialFields = ["MQTTUsername", "MQTTPassword", "OTEPassword"];
  ui.activePtpKey = "PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID";
  ui.mqttBrokerFields = ["MQTTServerIPAddress", "MQTTPort"];
  ui.holdoverFields = new Set();
  ui.steppedHoldoverFields = new Set();
  ui.staticIPv4Fields = [];
  ui.reservedFields = new Set();
  ui.protectedKeys = /symmetric/;
  ui.normalize = (value) => value.toLowerCase().replace(/[^a-z0-9]/g, "");
  ui.booleanValue = (value) => value === true ? "1" : value === false ? "0" : null;
  ui.decimal = (value) => value === undefined ? null : String(value);
  ui.settingValue = (field, value) => value === undefined ? null : String(value);
  ui.unavailable = "Unavailable";
  vm.runInContext(section("function secretIndicator(", "function holdoverSeconds("), ui);
  vm.runInContext(section("function settingText(", "function eyeButton("), ui);
  vm.runInContext(section("function buildRow(", "function sortRank("), ui);
  vm.runInContext(section("function proposedText(", "function recapCell("), ui);
  ui.fields = [
    {
      id: "MQTTUsername", label: "MQTT Broker Username", type: "text", mode: "live", min: 0, max: 127,
      default: "default-user", stored: "stored-user"
    },
    {
      id: "MQTTPassword", label: "MQTT Broker Password", type: "secret", mode: "live",
      default: true, stored: true
    },
    { id: "OTEPassword", label: "OTE Password", group: "OTE Updates", type: "secret", mode: "live", default: true, stored: true }
  ];
  const fields = vm.runInContext("schemaFields(fields)", ui);
  assert.equal(fields[0].type, "text");
  assert.equal(fields[1].credentialReplacement, true, "Live credentials remain editable");
  assert.equal(fields[2].credentialReplacement, true, "OTE replacement remains supported");
  ui.field = fields[0];
  vm.runInContext("buildRow(field, 2)", ui);
  const username = ui.rows.get("MQTTUsername");
  assert.equal(username.input.type, "text");
  assert.equal(username.input.value, "stored-user");
  username.input.value = "";
  username.input.input();
  assert.equal(ui.drafts.get("MQTTUsername").value, "", "Blank username removes it live");
  const readingLabels = (article) => article.children[1].children.map((reading) => reading.children[0].text);
  ui.field = {
    id: "ESP32_HARDWARE_MAC_ADDRESS", label: "Hardware ESP32 MAC Address", type: "text", mode: "build-only",
    effectiveSource: "hardware", default: "AA:BB:CC:DD:EE:FF", stored: null
  };
  assert.deepEqual(readingLabels(vm.runInContext("buildRow(field, 5)", ui)), ["Hardware"],
    "Hardware rows label their value Hardware");
  ui.field = { ...ui.field, id: "firmwareVersion", effectiveSource: "image" };
  assert.deepEqual(readingLabels(vm.runInContext("buildRow(field, 6)", ui)), ["Firmware default"],
    "Other read-only rows keep the Firmware default label");
  ui.field = fields[1];
  vm.runInContext("buildRow(field, 3)", ui);
  const password = ui.rows.get("MQTTPassword");
  ui.field = fields[2];
  vm.runInContext("buildRow(field, 4)", ui);
  const ote = ui.rows.get("OTEPassword");
  assert.ok(ote.button, "OTE password has a live Apply now button");
  ote.input.value = "replacement-ote";
  ote.input.input();
  ui.field = fields[1];
  assert.equal(password.input.type, "password");
  assert.ok(password.input.nextElementSibling === password.keys.eye, "Eye is directly under password input");
  password.input.value = "replacement-password";
  password.input.input();
  assert.equal(ui.drafts.get("MQTTPassword").value, "replacement-password");
  const mqttRecap = () => Array.from(vm.runInContext("recapEntries()", ui))
    .find((entry) => entry.entry === "MQTT Broker Password");
  assert.equal(mqttRecap().proposed, "********");
  ui.request = async (url, options) => {
    const ring = options.data.get("ring");
    if (ring === "MQTTPassword") return { default: 'default"password', stored: "stored-password" };
    if (ring === "OTEPassword") return { default: "default-ote", stored: "stored-ote" };
    if (ring === ptpField.id) return { default: ["D".repeat(32)], stored: ["P".repeat(32)] };
    return { default: ["D".repeat(32)], stored: ntpField.storedIds.map(() => "N".repeat(32)) };
  };
  await password.keys.eye.click();
  assert.equal(password.input.type, "text");
  assert.equal(password.input.value, "replacement-password", "Reveal preserves the proposal");
  assert.equal(ntpValue.type, "text");
  assert.equal(ptpValue.type, "text");
  assert.equal(ote.input.type, "text", "Shared toggle includes the OTE password");
  const oteRecap = Array.from(vm.runInContext("recapEntries()", ui)).find((entry) => entry.entry === "OTE Password");
  assert.equal(oteRecap.stored, "stored-ote");
  assert.equal(oteRecap.proposed, "replacement-ote");
  assert.equal(oteRecap.restart, "");
  assert.equal(mqttRecap().stored, "stored-password");
  assert.equal(mqttRecap().proposed, "replacement-password");
  await ntpEye.click();
  assert.equal(password.input.type, "password", "NTP eye masks MQTT too");
  assert.equal(password.keys.eye.attrs["aria-pressed"], "false");
  assert.equal(ote.input.type, "password");
  assert.equal(password.input.value, "replacement-password", "Mask preserves the proposal");
  assert.equal(mqttRecap().proposed, "********");
  await ptpEye.click();
  assert.equal(password.input.type, "text", "PTP eye reveals MQTT too");
  await password.keys.eye.click();
  assert.equal(ntpValue.type, "password", "MQTT eye masks NTP too");
  assert.equal(ptpValue.type, "password", "MQTT eye masks PTP too");
  password.remove.checked = true;
  password.remove.change();
  assert.equal(ui.drafts.get("MQTTPassword").remove, true);
  assert.equal(mqttRecap().proposed, "Remove stored value");
  ui.location.protocol = "http:";
  const before = ui.rows.size;
  vm.runInContext("buildRow(field, 4)", ui);
  assert.equal(ui.rows.size, before, "HTTP must not create an editable MQTT password row");
  ui.location.protocol = "https:";
  ui.drafts.clear();
  username.field.group = password.field.group = "MQTT";
  username.input.value = "";
  username.input.input();
  password.remove.checked = false;
  password.input.value = "live-password";
  password.input.input();
  assert.ok(ui.drafts.has("MQTTUsername") && ui.drafts.get("MQTTPassword")?.value === "live-password",
    "Credential proposals stay until applied or cancelled");
  ui.authBusy = false;
  ui.view = "console";
  ui.session = {};
  ui.keyFields = [ntpField.id, ptpField.id];
  ui.transportFields = [];
  ui.layer2Fields = [];
  ui.ipModeField = "PreferIPvX";
  ui.proposesLayer2Only = () => false;
  ui.capabilities = () => ({ apply: true });
  ui.confirmAction = async (...args) => {
    assert.equal(args[2], true, "Changing the MQTT username still requires authorization");
    return { password: "admin-proof" };
  };
  ui.$ = () => ({ contains: () => false, setAttribute() { } });
  ui.setStatus = () => { };
  ui.loadSettings = async () => true;
  const submissions = [];
  ui.request = async (url, { data }) => {
    submissions.push([url, Object.fromEntries(data)]);
    return { saved: true };
  };
  vm.runInContext(section("function affectsAccess(", "async function updateCertificate("), ui);
  await vm.runInContext('commit("apply", ["MQTTUsername", "MQTTPassword"])', ui);
  assert.equal(submissions.length, 1, "Live username and password proposals reach the device");
  assert.deepEqual(submissions[0], ["/api/settings", {
    revision: "fixture", action: "apply", confirm: "yes", password: "admin-proof",
    MQTTUsername: "", MQTTPassword: "live-password"
  }], "MQTT updates are submitted live, including an empty username, without restarting");
  assert.equal(ui.drafts.size, 0);
  ui.confirmAction = () => { throw new Error("Password-only Apply now must not prompt"); };
  password.input.value = "new-mqtt-password";
  password.input.input();
  await vm.runInContext('commit("apply", ["MQTTPassword"])', ui);
  assert.deepEqual(submissions[1], ["/api/settings", {
    revision: "fixture", action: "apply", MQTTPassword: "new-mqtt-password"
  }]);
  ote.input.value = "live-ote";
  ote.input.input();
  await vm.runInContext('commit("apply", ["OTEPassword"])', ui);
  assert.deepEqual(submissions[2], ["/api/settings", {
    revision: "fixture", action: "apply", OTEPassword: "live-ote"
  }]);
  console.log("PASS: Live MQTT credentials and all Settings secrets toggle together, including recap values");
}

function testHistory() {
  const nodes = { history: {}, "history-data": {}, "live-readings": {} };
  let rendered;
  const ui = vm.createContext({
    $: (id) => nodes[id], historyLimit: 20, unavailable: "Unavailable",
    scalar: (value) => value ?? "Unavailable",
    renderTable: (node, title, headers, rows) => { rendered = { headers, rows }; },
    data: {
      showDateBeforeTime: true, satellites: 99, history: [
        { dateTime: "sample one", satellites: 7, synchronized: true, ntpRequests: 20, ptpL2Followers: 2, ptpL3Followers: 3 },
        { dateTime: "sample two", satellites: 0, synchronized: false, ntpRequests: 0 },
        { dateTime: "sample three" }
      ]
    }
  });
  const renderHistory = () =>
    vm.runInContext(section('  $("history").hidden = !Array.isArray(data.history);', '\n}\n\nfunction pollingAllowed('), ui);
  renderHistory();
  assert.deepEqual(Array.from(rendered.headers), ["Date and time", "Synchronized", "NTP requests",
    "PTP L2 followers", "PTP L3 UDP Multicast followers", "GNSS satellites"]);
  assert.deepEqual(Array.from(rendered.rows[0]), ["sample one", "Synchronized", 20, 2, 3, 7]);
  assert.deepEqual(Array.from(rendered.rows[1]), ["sample two", "Not synchronized", 0, "Unavailable", "Unavailable", 0]);
  assert.equal(rendered.rows[2][5], "Unavailable", "Never replace an unavailable historical count with the current count");
  ui.data.showDateBeforeTime = false;
  ui.data.history = [
    { ...ui.data.history[0], dateTime: "11:59:53 PM -0500 2026-12-17" },
    { synchronized: false }
  ];
  renderHistory();
  assert.equal(rendered.headers[0], "Time and date");
  assert.deepEqual(Array.from(rendered.rows[0]), ["11:59:53 PM -0500 2026-12-17", "Synchronized", 20, 2, 3, 7]);
  assert.equal(rendered.rows[1][0], "Unavailable");
  console.log("PASS: Recent history renders the live date/time order, captured satellite counts and unavailable data");
}

function testPtpFollowerAddresses() {
  const nodes = new Map();
  const tables = [];
  const ui = vm.createContext({
    $: (id) => {
      if (!nodes.has(id)) nodes.set(id, { hidden: false, textContent: "", querySelectorAll: () => [] });
      return nodes.get(id);
    },
    make: (tag, text, className) => ({
      tag, text, className, dataset: {}, children: [], append(child) { this.children.push(child); }
    }),
    addReading() { },
    serviceTiming() { },
    renderService() { },
    renderTable: (node, title, headers, rows) => {
      node.firstElementChild ??= { textContent: title };
      tables.push({ title, headers, rows });
    },
    scalar: (value) => value ?? "Unavailable",
    seconds: (value) => Number.isFinite(value) ? `${value} s` : "Unavailable",
    uptime: () => "",
    historyLimit: 10,
    unavailable: "Unavailable",
    renderDeviceTime() { },
    renderSatelliteDetails() { },
    data: {
      dateTime: "sample", ppsState: "locked", satellites: 0, sampleUs: 0,
      ntpEnabled: false, ntpRequests: [], ntpRate: 0,
      ptpL2Enabled: true,
      ptpL2Followers: [[0, 0], [14, 49], [15, 50], [23, 79], [24, 80], [29, 99], [2], [0]].map(([ageSeconds, agePercentOfTimeout]) =>
        ({ ageSeconds, agePercentOfTimeout })),
      ptpL3Enabled: true,
      ptpL3Followers: [
        { family: "IPv4", address: "192.0.2.17", ageSeconds: 1, agePercentOfTimeout: 10 },
        { family: "IPv6", ageSeconds: 5, agePercentOfTimeout: 50 },
        { family: "IPv6", address: "2001:db8::17", ageSeconds: 8, agePercentOfTimeout: 80 }
      ],
      mqttEnabled: false, mqttState: "", history: []
    }
  });
  vm.runInContext(section("function renderLive(data)", "function pollingAllowed()"), ui);
  ui.renderLive(ui.data);
  const l2 = tables.find((entry) => entry.title === "Current PTP L2 followers");
  assert.ok(l2);
  const age = (cell) => {
    assert.equal(cell.tag, "span");
    assert.equal(cell.children.length, 0, "Only the elapsed time should appear in the cell");
    return [cell.text, cell.dataset.followerAge];
  };
  assert.deepEqual(Array.from(l2.rows.slice(0, 6), (row) => age(row[2])), [
    ["<=1 s", "recent"], ["14 s", "recent"],
    ["15 s", "warn"], ["23 s", "warn"],
    ["24 s", "error"], ["29 s", "error"]
  ]);
  assert.equal(l2.rows[6][2], "2 s", "Keep the age when timeout progress is unavailable");
  assert.equal(l2.rows[7][2], "<=1 s");
  const l3 = tables.find((entry) => entry.title === "Current PTP L3 UDP Multicast followers");
  assert.ok(l3);
  assert.deepEqual(Array.from(l3.rows, (row) => [row[0], row[1], ...age(row[4])]), [
    ["IPv4", "192.0.2.17", "<=1 s", "recent"],
    ["IPv6", "IP unavailable", "5 s", "warn"],
    ["IPv6", "2001:db8::17", "8 s", "error"]
  ]);
  const activity = nodes.get("ptpL3-activity");
  tables.length = 0;
  ui.renderLive({ ...ui.data, ptpL3Followers: undefined });
  assert.equal(activity.hidden, false);
  assert.equal(activity.firstElementChild.textContent, "PTP L3 UDP Multicast followers (last known)");
  assert.ok(tables.every((table) => table.title !== l3.title), "An unavailable snapshot must not replace the rows");
  ui.renderLive({ ...ui.data, ptpL3Followers: [] });
  assert.equal(activity.firstElementChild.textContent, l3.title);
  assert.equal(tables.find((table) => table.title === l3.title).rows.length, 0);
  ui.renderLive({ ...ui.data, ptpL3Enabled: false, ptpL3Followers: undefined });
  assert.equal(activity.hidden, true);
  console.log("PASS: PTP follower age colors, IPv4 and IPv6 addresses, and last-known fallback during a missed snapshot");
}

function testDeviceTime() {
  const clock = { textContent: "", dataset: {} };
  const heading = { textContent: "" };
  const ui = vm.createContext({ $: (id) => ({ "date-time": clock, "clock-title-text": heading })[id] });
  vm.runInContext(section("function renderDeviceTime(data)", "function renderLive(data)"), ui);
  const check = (data, state, text = "2026-12-12 12:34:56") => {
    ui.renderDeviceTime(data);
    assert.equal(clock.textContent, text);
    assert.equal(clock.dataset.timeState, state, JSON.stringify(data));
  };
  const base = {
    dateTime: "2026-12-12 12:34:56", gnssInitiallySynchronized: true, ppsInitiallyDisciplined: true
  };
  check({ ...base, showDateBeforeTime: false, dateTime: "12:34:56 2026-12-12" }, "locked", "12:34:56 2026-12-12");
  assert.equal(heading.textContent, "Device time and date");
  check({ ...base, showDateBeforeTime: true }, "locked");
  assert.equal(heading.textContent, "Device date and time");
  check({ ...base, gnssInitiallySynchronized: false }, "free-run", "Date and time not yet synchronized");
  check({ ...base, ppsInitiallyDisciplined: false, ntpEnabled: true, ntpState: "Free-run / withdrawn" }, "disciplining");
  for (const ntpState of ["Locked", "Holdover", "Free-run / withdrawn"]) {
    for (const ptpL2State of ["Locked", "Holdover", "Free-run / withdrawn"]) {
      for (const ptpL3State of ["Locked", "Holdover", "Free-run / withdrawn"]) {
        for (let mask = 0; mask < 8; ++mask) {
          const data = {
            ...base, ntpState, ptpL2State, ptpL3State,
            ntpEnabled: !!(mask & 1), ptpL2Enabled: !!(mask & 2), ptpL3Enabled: !!(mask & 4)
          };
          const enabledStates = [ntpState, ptpL2State, ptpL3State].filter((_, i) => mask & (1 << i));
          const expected = enabledStates.includes("Free-run / withdrawn") ? "free-run" :
            ((mask & 1) && ntpState === "Holdover") || ((mask & 2) && ptpL2State === "Holdover") ? "holdover" : "locked";
          check(data, expected);
        }
      }
    }
  }
  check(base, "locked");
  console.log("PASS: Device time startup text/colors, enabled-service precedence and L3-only holdover across all service combinations");
}

function testInventoryOrder() {
  const read = (...parts) => fs.readFileSync(path.join(webuiDir, ...parts), "utf8");
  const inventory = read("inventory.h");
  const positions = new Map();
  for (const [, group, body] of inventory.matchAll(/WEBUI_GROUP\("([^"]+)",([\s\S]*?)(?=WEBUI_GROUP\("|return true;)/g)) {
    for (const [, id] of body.matchAll(/(?:WEBUI_[A-Z]+\(\s*"?|CompiledField\{")(\w+)/g)) {
      if (!positions.has(id)) positions.set(id, new Set());
      positions.get(id).add(group);
    }
  }
  const editable = [...read("internal.h").matchAll(/\{"(\w+)", "[^"]*",\s*"([^"]+)", Field::/g)].map(([, id, group]) => [id, group]);
  assert.ok(editable.length > 0, "The editable field table was found in internal.h");
  const placed = [
    ...editable,
    ...[...read("timing_settings.h").matchAll(/TimingField\{"(\w+)", "[^"]*", "([^"]+)"/g)].map(([, id, group]) => [id, group]),
    ["ntp_symmetric_keys", "NTP"], ["ptp_l2_symmetric_keys", "PTP L2"],
    ["PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID", "PTP L2"], ["assignedAddresses", "Network/Ethernet"]
  ];
  assert.ok(placed.length > 40, "Editable and timing fields were found");
  for (const [id, group] of placed) {
    assert.deepEqual([...(positions.get(id) ?? [])], [group], `${id} is placed once in inventory.h group ${group}`);
  }
  assert.deepEqual([...positions.get("settingsRevision")], ["Hardware/Firmware"]);
  assert.ok(inventory.indexOf('CompiledField{"firmwareVersion"') < inventory.indexOf('CompiledField{"settingsRevision"'));
  assert.match(inventory, /WEBUI_SLOT\("lcdCentreDisplay"\),\s*WEBUI_TEXT\(lcdTopLineTitle, "LCD Top Line Title"\),\s*WEBUI_SLOT\("lcdShowDateBeforeTime"\)/,
    "LCD settings show centering, title, then date order");
  assert.doesNotMatch(source, /firstFields|placeAfter/, "Entry order comes only from inventory.h");
  console.log("PASS: WebUI inventory.h places every settings row in its own section");
}

testInventoryOrder();
testPtpFollowerAddresses();
testDeviceTime();

Promise.all([testAccessModeProposal(), testTakeover(), testSessionAndRestart(), testNtpKeys(), testHistory(),
  testCertificateNeedsGnssTime()]).catch((error) => {
  console.error(error);
  process.exitCode = 1;
});

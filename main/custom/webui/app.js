"use strict";

const $ = (id) => document.getElementById(id);
const unavailable = "Unavailable";
const protectedKeys = /^(?:ntp|ptp(?:l2|l3udp)?)(?:symmetric)?(?:key(?:ring|ids?|values?|\d|s)|authenticationkey)/;
const reservedFields = new Set(["revision", "action", "confirm", "password"]);
const staticIPv4Fields = ["StaticIPAddress", "Gateway", "SubnetMask", "PrimaryDNS", "SecondaryDNS"];
const ipModeField = "PreferIPvX";
const layer2Access = [["webuiMode", "0"], ["httpEnabled", "0"], ["httpsEnabled", "0"]];
const layer2Services = [["NTP_SERVER_ENABLED", "0"], ["PTP_L2_SERVER_ENABLED", "1"], ["PTP_L3_SERVER_ENABLED", "0"],
["MQTT_ENABLED", "0"], ["OTE_UPDATES_ENABLED", "0"]];
const layer2Fields = [ipModeField, ...[...layer2Access, ...layer2Services].map(([id]) => id)];
const ntpKeyRing = "ntp_symmetric_keys";
const ptpKeyRing = "ptp_l2_symmetric_keys";
const activePtpKey = "PTP_L2_AUTHENTICATION_ACTIVE_KEY_ID";
const webUISatellitesUpdateFrequency = 1;  // Update frequency for web UI satellite as a multiple of refresh rates; 1 = every refresh, 2 = every second refresh, etc.
const satelliteStaleAfterUs = 30_000_000;
const svgNamespace = "http://www.w3.org/2000/svg";
const gnssConstellations = new Map([
  [0, "GPS"], [1, "SBAS"], [2, "Galileo"], [3, "BeiDou"],
  [4, "IMES"], [5, "QZSS"], [6, "GLONASS"], [7, "NavIC"], [255, "Unknown"]
]);
const signalRatings = [
  { minimum: 45, name: "Excellent", key: "excellent", bars: 5 },
  { minimum: 35, name: "Good", key: "good", bars: 4 },
  { minimum: 25, name: "Fair / Moderate", key: "fair", bars: 3 },
  { minimum: 15, name: "Weak", key: "weak", bars: 2 },
  { minimum: 1, name: "Very Poor", key: "poor", bars: 1 }
];
const keyFields = [ntpKeyRing, ptpKeyRing, activePtpKey];
const credentialFields = ["MQTTUsername", "MQTTPassword", "OTEPassword"];
const mqttBrokerFields = ["MQTTServerIPAddress", "MQTTPort"];
const maskedKey = "********";
const holdoverFields = new Set(["ntpHoldoverDurationUs", "ptpL2HoldoverDurationUs", "ptpL3UdpHoldoverDurationUs"]);
const steppedHoldoverFields = new Set(["ntpHoldoverDurationUs", "ptpL2HoldoverDurationUs"]);
let keyReveal;
const groupOrder = [
  "NTP", "PTP L2", "PTP L3 UDP Multicast", "GNSS/PPS", "Local Time Zone",
  "Network/Ethernet", "Web User Interface",  "LCD/LED/Button/TF Card Reader",
  "MQTT", "OTE Updates", "Development", "Hardware/Firmware"
].map(normalize);
const expandedGroups = new Set();
const securityGroupKey = normalize("Web User Interface");

// Keep the static HTTPS entries when rebuilding their settings section.
function clearSettingsGroups() {
  const securityGroup = $("security-group");
  for (const child of [...$("settings-groups").children]) if (child !== securityGroup) child.remove();
  for (const child of [...securityGroup.children])
    if (child.tagName !== "SUMMARY" && child !== $("identity") && child !== $("certificate-form")) child.remove();
  securityGroup.hidden = true;
}
let session;
let view = "checking";
let activeTab = "live";
let snapshot;
let settingsReady = false;
let settingsBusy = false;
let authBusy = false;
let authGeneration = 0;
const rows = new Map();
const drafts = new Map();
let refreshMs = 5000;
let ntpLimit = 10;
let historyLimit = 20;
let satelliteDistanceMiles = false;
let liveRequest;
let pollTimer;
let staleTimer;
let livePaused = false;
let lastLive;
let lastSampleAt = 0;
let displayedSatelliteSnapshot;
let satelliteRefreshCount = 0;
let satelliteAgeBaseUs = 0;
let satelliteAgeBaseAt = 0;
let satelliteAgeTimer;
let selectedSatellite;
let satelliteDomeProjection;
let satelliteLegendKey;
const satelliteOptions = new Map();
let sessionTimeoutMinutes = 0;
let idleTimer;
let activityTimer;
let activityRequest = false;
let activityPending = false;
let lastActivitySent = -Infinity;

function setSessionTimeout(minutes, remainingMs) {
  if (!Number.isInteger(minutes) || (minutes !== 0 && (minutes < 5 || minutes > 60)) ||
    !Number.isFinite(remainingMs) || remainingMs < 0 || remainingMs > minutes * 60000) {
    throw new ApiError("The device returned an invalid session timeout.");
  }
  clearTimeout(idleTimer);
  sessionTimeoutMinutes = minutes;
  if (minutes === 0) {
    clearTimeout(activityTimer);
    activityTimer = undefined;
    activityPending = false;
    return;
  }
  const generation = authGeneration;
  idleTimer = setTimeout(() => {
    if (generation === authGeneration)
      clearSession("signedOut", "Your session ended after inactivity. Sign in again to continue.", "warn");
  }, remainingMs);
}

function scheduleActivity() {
  if (!activityPending || activityTimer !== undefined || activityRequest) return;
  const delay = Math.max(0, lastActivitySent + 30000 - performance.now());
  activityTimer = setTimeout(sendActivity, delay);
}

async function sendActivity() {
  activityTimer = undefined;
  if (!session?.csrf || sessionTimeoutMinutes === 0 || !activityPending) return;
  if (authBusy || settingsBusy) {
    activityTimer = setTimeout(sendActivity, 1000);
    return;
  }
  const generation = authGeneration;
  activityPending = false;
  activityRequest = true;
  lastActivitySent = performance.now();
  try {
    const result = await request("/api/session", { data: new URLSearchParams() });
    if (generation !== authGeneration) return;
    if (result?.authenticated !== true) throw new ApiError("Your session ended.", 401);
    setSessionTimeout(result.automaticTimeoutMinutes, result.idleRemainingMs);
  } catch (error) {
    if (generation === authGeneration && !checkExpired(error))
      setStatus("notice", `Could not refresh your session: ${error.message}`, "warn");
  } finally {
    activityRequest = false;
    scheduleActivity();
  }
}

function noteActivity(event) {
  if (!event.isTrusted || document.hidden || !session?.csrf || sessionTimeoutMinutes === 0) return;
  activityPending = true;
  scheduleActivity();
}

function normalize(value) {
  return String(value || "").toLowerCase().replace(/[^a-z0-9]/g, "");
}

function make(tag, text, className) {
  const element = document.createElement(tag);
  if (text !== undefined) element.textContent = text;
  if (className) element.className = className;
  return element;
}

function setStatus(id, text, tone) {
  const element = $(id);
  if (element.textContent !== text) element.textContent = text;
  if (tone) element.dataset.tone = tone;
  else delete element.dataset.tone;
  if (id !== "connection" && id !== "live-status" && id !== "sync") element.hidden = !text;
}

class ApiError extends Error {
  constructor(message, statusCode = 0, replaced = false, gnssTime = false) {
    super(message);
    this.statusCode = statusCode;
    this.replaced = replaced;
    this.gnssTime = gnssTime;
  }
}

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function request(path, { data, csrf = session?.csrf, controller = new AbortController(), keepalive = false, check = false } = {}) {
  const options = { signal: controller.signal, credentials: "same-origin", cache: "no-store", redirect: "error", keepalive };
  if (check) options.headers = { "X-WebUI-Check": "1" };
  if (data) {
    options.method = "POST";
    options.body = data;
    options.headers = { "Content-Type": data instanceof Blob ? "application/octet-stream" : "application/x-www-form-urlencoded" };
    if (!csrf) throw new ApiError("A valid session is required.", 401);
    options.headers["X-CSRF-Token"] = csrf;
  }
  const timeout = setTimeout(() => controller.abort(), 8000);
  try {
    const response = await fetch(path, options);
    // Another browser has confirmed a sign-in; save this page's proposals and hand over the session.
    if (response.headers?.get("X-WebUI-Takeover") === "1") void handOff();
    const body = await response.json().catch(() => undefined);
    if (!response.ok) {
      const message = typeof body?.error === "string" && body.error ? body.error : `Request failed (${response.status}).`;
      throw new ApiError(message, response.status, body?.replaced === true, body?.gnssTime === true);
    }
    if (controller.signal.aborted) throw new ApiError("The device did not respond in time.");
    return body;
  } catch (error) {
    if (error instanceof ApiError) throw error;
    throw new ApiError("The device did not respond. Check the connection and try again.");
  } finally {
    clearTimeout(timeout);
  }
}

function capabilities() {
  return { ...session?.capabilities, ...snapshot?.capabilities };
}

// Uncommitted proposals are kept on the device until applied or cancelled, so they survive tab
// changes, sign-out, timeouts, closing the browser and restarts. Credential and key proposals are
// kept separately over HTTPS only; HTTP sessions can neither read nor replace them.
const draftFormat = 1;
const draftLimits = { drafts: 2048, secretDrafts: 1536 };
const maxDraftRequest = 6144;
let draftsLoaded = false;
let savedDrafts = {};
let draftTimer;
let draftSave;
let draftWarning = "";

function secretDraft(id) {
  return keyFields.includes(id) || credentialFields.includes(id) || rows.get(id)?.field.type === "secret";
}

function httpSecretDrafts() {
  return location.protocol !== "https:" && [...drafts.keys()].some(secretDraft);
}

function serializeDrafts() {
  const sets = { drafts: {}, secretDrafts: {} };
  for (const [id, draft] of drafts) {
    const field = rows.get(id)?.field;
    // Key rings record the stored IDs that masked values refer to.
    sets[secretDraft(id) ? "secretDrafts" : "drafts"][id] = field?.type === "keyring" ?
      { k: draft.raw.map(({ id: keyId, key }) => [keyId, key]), s: field.storedIds } :
      draft.remove ? { r: 1 } : draft.raw;
  }
  const text = (entries) => Object.keys(entries).length ? JSON.stringify({ v: draftFormat, d: entries }) : "";
  const next = { drafts: text(sets.drafts) };
  if (location.protocol === "https:") next.secretDrafts = text(sets.secretDrafts);
  return next;
}

function unsavedDrafts() {
  if (!draftsLoaded) return null;
  const next = serializeDrafts();
  return Object.keys(next).some((name) => next[name] !== savedDrafts[name]) ? next : null;
}

function draftsAtRisk() {
  return drafts.size > 0 && (!draftsLoaded || !!unsavedDrafts() || httpSecretDrafts());
}

function restoreDrafts(result) {
  for (const name of ["drafts", "secretDrafts"]) {
    const text = result?.[name];
    if (typeof text !== "string") continue;
    savedDrafts[name] = text;
    let stored;
    try {
      stored = text ? JSON.parse(text) : undefined;
    } catch {
      continue;
    }
    if (stored?.v !== draftFormat || !stored.d || typeof stored.d !== "object") continue;
    for (const [id, entry] of Object.entries(stored.d)) {
      const field = snapshot.fields.find((candidate) => candidate.id === id);
      // A proposal made in this page since sign-in takes precedence over the saved one.
      if (!field || drafts.has(id)) continue;
      if (field.type === "keyring") {
        if (!Array.isArray(entry?.k) || entry.k.length !== 4 || !entry.k.every(Array.isArray) ||
          JSON.stringify(entry.s) !== JSON.stringify(field.storedIds)) continue;
        drafts.set(id, { raw: entry.k.map(([keyId, key]) => ({ id: String(keyId ?? ""), key: String(key ?? "") })) });
      } else if (entry?.r === 1) {
        drafts.set(id, { raw: "", value: "", remove: true, error: "" });
      } else if (typeof entry === "string") {
        drafts.set(id, { raw: entry, value: entry, error: "" });
      }
    }
  }
}

function setDraftWarning(message) {
  if (message === draftWarning) return;
  if (draftWarning && $("settings-status").textContent === draftWarning) setStatus("settings-status", "");
  draftWarning = message;
  if (message) setStatus("settings-status", message, "warn");
}

function httpDraftWarning() {
  return httpSecretDrafts() ? "Credential and key proposals are kept on the device only over HTTPS. Over HTTP they remain in this page only." : "";
}

function scheduleDraftSave() {
  clearTimeout(draftTimer);
  draftTimer = unsavedDrafts() ? setTimeout(() => void saveDrafts(), 250) : undefined;
  if (draftsLoaded && !draftTimer && !draftSave && (!draftWarning || draftWarning.startsWith("Credential and key")))
    setDraftWarning(httpDraftWarning());
}

async function saveDrafts(keepalive = false) {
  clearTimeout(draftTimer);
  draftTimer = undefined;
  while (draftSave) await draftSave;
  const next = unsavedDrafts();
  if (!next || !session?.csrf) return true;
  if (settingsBusy && !keepalive) {
    scheduleDraftSave();
    return false;
  }
  const data = new URLSearchParams(next);
  if (Object.keys(next).some((name) => new TextEncoder().encode(next[name]).length > draftLimits[name]) ||
    data.toString().length > maxDraftRequest) {
    setDraftWarning("Too many proposals to keep on the device. They remain in this page only; apply or cancel some of them.");
    return false;
  }
  const generation = authGeneration;
  draftSave = request("/api/drafts", { data, keepalive }).then(() => {
    if (generation !== authGeneration) return false;
    Object.assign(savedDrafts, next);
    setDraftWarning(httpDraftWarning());
    return true;
  }, (error) => {
    if (generation !== authGeneration || checkExpired(error)) return false;
    setDraftWarning(`Proposals could not be kept on the device: ${error.message}`);
    if (!error.statusCode || error.statusCode === 503) draftTimer = setTimeout(() => void saveDrafts(), 5000);
    return false;
  }).finally(() => {
    draftSave = undefined;
  });
  return draftSave;
}

function resetDraftStorage() {
  clearTimeout(draftTimer);
  draftTimer = undefined;
  draftsLoaded = false;
  savedDrafts = {};
  draftWarning = "";
}

// Only one browser may be signed in. A signed-in page checks every two seconds whether another browser has
// confirmed a takeover, so it can save its latest proposals before it is signed out.
const elsewhereMessage = "Signed out because you signed in elsewhere.";
let sessionCheckTimer;
let handingOff = false;

function signedOutElsewhere() {
  clearSession(session?.loginBypass ? "disconnected" : "signedOut", elsewhereMessage, "warn");
}

function scheduleSessionCheck() {
  clearTimeout(sessionCheckTimer);
  sessionCheckTimer = session?.csrf ? setTimeout(checkSession, 2000) : undefined;
}

async function checkSession() {
  sessionCheckTimer = undefined;
  const generation = authGeneration;
  if (session?.csrf && !document.hidden && !handingOff) {
    try {
      const result = await request("/api/session", { check: true });
      if (generation !== authGeneration || handingOff) return;
      if (result?.authenticated !== true) {
        if (result?.replaced === true) signedOutElsewhere();
        else clearSession("signedOut", "Your session ended. Sign in again to continue.", "warn");
        return;
      }
    } catch (error) {
      if (generation !== authGeneration || checkExpired(error)) return;
    }
  }
  if (generation === authGeneration) scheduleSessionCheck();
}

async function handOff() {
  if (handingOff || !session?.csrf) return;
  handingOff = true;
  const generation = authGeneration;
  try {
    finishConfirmation(false);
    clearTimeout(draftTimer);
    draftTimer = undefined;
    // Let a commit already sent finish; the device waits for it before signing this page out.
    const deadline = performance.now() + 3000;
    while ((draftSave || settingsBusy) && generation === authGeneration && performance.now() < deadline)
      await (draftSave ?? delay(100));
    if (generation !== authGeneration) return;
    const next = draftsLoaded ? serializeDrafts() : {};
    const fits = Object.keys(next).every((name) => new TextEncoder().encode(next[name]).length <= draftLimits[name]);
    const data = new URLSearchParams({ ...(fits ? next : {}), handoff: "1" });
    if (data.toString().length > maxDraftRequest) {
      data.delete("drafts");
      data.delete("secretDrafts");
    }
    await request("/api/drafts", { data }).catch(() => undefined);
    if (generation === authGeneration) signedOutElsewhere();
  } finally {
    handingOff = false;
  }
}

// Offered after the password is accepted when another browser is signed in.
async function takeOver(offer) {
  const ticket = offer?.takeover;
  const token = offer?.csrf;
  const valid = (value) => typeof value === "string" && value.length === 64 && !/[^0-9a-f]/i.test(value);
  if (!valid(ticket) || !valid(token)) throw new ApiError("The device did not provide a valid sign-in challenge. Try again.");
  setStatus("notice", "");
  const answer = await confirmAction("Terminate the other session?",
    "Another browser or computer is signed in. Only one session can be active. Its uncommitted proposals are kept. " +
    "Sign it out and continue here?", false, true);
  if (!answer) return null;
  setStatus("notice", "Signing out the other session…");
  const data = new URLSearchParams({ ticket });
  const deadline = performance.now() + 60000;
  for (; ;) {
    let result;
    try {
      result = await request("/api/login", { data, csrf: token });
    } catch (error) {
      if (error.statusCode !== 503 || performance.now() > deadline) throw error;
    }
    if (result && result.takeoverPending !== true) return result;
    await delay(500);
  }
}

// The device answers 503 while another request, such as a commit from the other session, is still running.
async function retryBusy(send) {
  const deadline = performance.now() + 30000;
  for (; ;) {
    try {
      return await send();
    } catch (error) {
      if (error.statusCode !== 503 || performance.now() > deadline) throw error;
    }
    await delay(1000);
  }
}

const accessCopy = {
  checking: ["Checking access", "Contacting the device to check your session."],
  signedOut: ["Sign in", "Use your device administrator password."],
  bootstrap: ["Replace the default password", "Use the default password esp32timeserver as your current password. You must replace it with a password of at least 6 characters and sign in again before accessing the console."],
  password: ["Change administrator password", "Changing your password ends this session. Sign in again with the new password."],
  disconnected: ["Device unavailable", "Check your network and the device’s management address, then reconnect."]
};

// Sign-in and credential confirmation entries have their own reveal buttons, independent of the Settings secrets reveal.
const authEntryIds = ["login-password", "old-password", "new-password", "repeat-password", "confirmation-password"];

function maskAuthEntries(ids = authEntryIds) {
  for (const id of ids) {
    $(id).type = "password";
    $(`${id}-eye`).setAttribute("aria-pressed", "false");
  }
}

for (const id of authEntryIds) {
  $(`${id}-eye`).addEventListener("click", () => {
    const input = $(id);
    const reveal = input.type === "password";
    input.type = reveal ? "text" : "password";
    $(`${id}-eye`).setAttribute("aria-pressed", reveal ? "true" : "false");
    input.focus();
  });
}

function authEntry(next) {
  if (next === "signedOut") return $("login-password");
  if (next === "bootstrap" || next === "password") return $("old-password");
  return null;
}

function focusAuthEntry() {
  const entry = authEntry(view);
  if (entry && !entry.disabled) entry.focus();
}

function showView(next, moveFocus = false) {
  view = next;
  const consoleOpen = next === "console";
  if (!consoleOpen) maskKeys();
  $("access").hidden = consoleOpen;
  $("console").hidden = !consoleOpen;
  $("login-form").hidden = next !== "signedOut";
  $("password-form").hidden = next !== "bootstrap" && next !== "password";
  $("cancel-password").hidden = next !== "password";
  $("old-password-label").textContent = session?.loginBypass ?
    "Current administrator password or physical serial authorization code (webui authorize, HTTPS only)" : "Current password";
  $("old-password").autocomplete = "current-password";
  $("retry-session").hidden = next !== "disconnected";
  $("logout").hidden = !session?.authenticated || !session.csrf || session.loginBypass === true;
  $("bypass-warning").hidden = session?.loginBypass !== true;
  if (!consoleOpen) {
    [$("access-title").textContent, $("access-copy").textContent] = accessCopy[next];
    stopPolling();
  }
  maskAuthEntries(authEntryIds.filter((id) => id !== "confirmation-password"));
  // A disabled entry is focused when setAuthBusy(false) re-enables it.
  if (authEntry(next)) focusAuthEntry();
  else if (moveFocus) (consoleOpen ? $(`tab-${activeTab}`) : $("access-title")).focus();
}

function clearSession(next, message = "", tone) {
  clearTimeout(idleTimer);
  clearTimeout(activityTimer);
  clearTimeout(sessionCheckTimer);
  sessionCheckTimer = undefined;
  activityTimer = undefined;
  activityPending = false;
  sessionTimeoutMinutes = 0;
  lastActivitySent = -Infinity;
  authGeneration++;
  maskKeys();
  resetDraftStorage();
  stopPolling();
  finishConfirmation(false);
  $("login-form").reset();
  $("password-form").reset();
  $("certificate-form").reset();
  setStatus("certificate-status", "");
  session = undefined;
  snapshot = undefined;
  settingsReady = false;
  settingsBusy = false;
  rows.clear();
  drafts.clear();
  clearLive();
  clearSettingsGroups();
  $("security-group").open = false;
  expandedGroups.clear();
  $("pending").hidden = true;
  renderIdentity();
  $("change-password").hidden = true;
  $("retry-settings").hidden = true;
  $("commit-panel").hidden = true;
  $("review-changes").hidden = true;
  refreshMs = 5000;
  ntpLimit = 10;
  historyLimit = 20;
  satelliteDistanceMiles = false;
  setStatus("settings-status", "");
  setStatus("notice", message, tone);
  setStatus("connection", next === "signedOut" ? "Signed out" : "Disconnected", next === "disconnected" ? "error" : undefined);
  showView(next, true);
}

function checkExpired(error) {
  if (error.statusCode !== 401) return false;
  if (error.replaced) signedOutElsewhere();
  else clearSession("signedOut", "Your session ended. Sign in again to continue.", "warn");
  return true;
}

async function acceptSession(result, moveFocus, fromSignIn = moveFocus) {
  if (typeof result?.authenticated !== "boolean" ||
    (result.authenticated && (typeof result.csrf !== "string" || !result.csrf))) {
    throw new ApiError("The device did not return valid session information.");
  }
  if (!result.authenticated) {
    if (result.replaced === true) clearSession("signedOut", elsewhereMessage, "warn");
    else clearSession("signedOut");
    return;
  }
  session = result;
  scheduleSessionCheck();
  setSessionTimeout(result.automaticTimeoutMinutes, result.idleRemainingMs);
  setStatus("connection", result.bootstrap ? "Setup required" : "Connected", result.bootstrap ? "warn" : "ok");
  // A new sign-in opens Live Action; a reload with a still-valid session returns to the last tab.
  if (!result.bootstrap) selectTab(fromSignIn ? "live" : savedTab());
  showView(result.bootstrap ? "bootstrap" : "console", moveFocus);
  if (!result.bootstrap) {
    const loaded = await loadSettings();
    startPolling();
    // Without a login, opening the console is the sign-in.
    if (loaded && (fromSignIn || result.loginBypass === true)) warnCertificateExpiry(snapshot?.certificate);
  }
}

function warnCertificateExpiry(certificate) {
  if (certificate?.expiryWarning !== true) return;
  const when = typeof certificate.expiresAt === "string" && certificate.expiresAt.trim() ? certificate.expiresAt :
    typeof certificate.validUntil === "string" ? certificate.validUntil : "";
  const expired = certificate.expired === true;
  const selfSigned = typeof certificate.mode === "string" && normalize(certificate.mode).startsWith("selfsigned");
  const renew = selfSigned ?
    "To renew it, run 'webui self-signed-certificate-reset' on the serial console, then download, verify and trust the new certificate." :
    "To renew it, upload a replacement certificate.";
  confirmAction(expired ? "HTTPS certificate expired" : "HTTPS certificate expires soon",
    `${expired ? "The HTTPS certificate expired" : "The HTTPS certificate expires"}${when ? ` on ${when}` : ""}. ${renew}`,
    false, false, "", true);
}

function setAuthBusy(busy) {
  authBusy = busy;
  for (const element of document.querySelectorAll(".auth-form input, .auth-form button, #logout, #retry-session")) {
    element.disabled = busy;
  }
  if (!busy) focusAuthEntry();
}

async function connect() {
  if (authBusy) return;
  setAuthBusy(true);
  showView("checking");
  setStatus("connection", "Connecting");
  setStatus("notice", "");
  try {
    let result = await request("/api/session");
    // Without sign-in, a second browser is offered the takeover as soon as it connects.
    if (result?.takeover) {
      result = await takeOver(result);
      if (!result) {
        clearSession("disconnected", "Another browser or computer is connected. Reconnect to sign it out and continue here.", "warn");
        return;
      }
    }
    await acceptSession(result, false);
  } catch (error) {
    clearSession("disconnected", error.message, "error");
  } finally {
    setAuthBusy(false);
  }
}

function formParams(form) {
  return new URLSearchParams(new FormData(form));
}

$("login-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (authBusy) return;
  const form = event.currentTarget;
  const data = formParams(form);
  form.reset();
  setAuthBusy(true);
  setStatus("notice", "Signing in…");
  try {
    const challenge = await request("/api/session");
    let result = challenge;
    if (challenge?.authenticated !== true) {
      const token = challenge?.csrf;
      if (typeof token !== "string" || token.length !== 64 || /[^0-9a-f]/i.test(token)) {
        throw new ApiError("The device did not provide a valid sign-in challenge. Try again.");
      }
      result = await retryBusy(() => request("/api/login", { data, csrf: token }));
      if (result?.takeover) {
        result = await takeOver(result);
        if (!result) {
          setStatus("notice", "Sign-in cancelled. The other session remains signed in.", "warn");
          return;
        }
      }
    }
    setStatus("notice", "");
    await acceptSession(result ?? await request("/api/session"), true);
  } catch (error) {
    setStatus("notice", error.message, "error");
  } finally {
    data.delete("password");
    setAuthBusy(false);
    if (view === "signedOut") $("login-password").focus();
  }
});

$("password-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (authBusy) return;
  if ($("new-password").value !== $("repeat-password").value) {
    setStatus("notice", "The new passwords do not match.", "error");
    $("repeat-password").focus();
    return;
  }
  if ($("new-password").value === "esp32timeserver") {
    setStatus("notice", "That password is reserved for system use. Choose a different password.", "error");
    $("new-password").focus();
    return;
  }
  const form = event.currentTarget;
  const data = formParams(form);
  form.reset();
  setAuthBusy(true);
  setStatus("notice", "Replacing password…");
  try {
    await request("/api/password", { data });
    const bypass = session?.loginBypass === true;
    clearSession(bypass ? "disconnected" : "signedOut",
      bypass ? "Password changed. Reconnect to the console." : "Password changed. Sign in with your new password.", "ok");
  } catch (error) {
    if (!checkExpired(error)) setStatus("notice", error.message, "error");
  } finally {
    data.delete("oldPassword");
    data.delete("password");
    setAuthBusy(false);
  }
});

$("change-password").addEventListener("click", async () => {
  if (settingsBusy || authBusy) return;
  if (!await saveDrafts() && draftsAtRisk() &&
    !await confirmAction("Leave Settings?", "Some proposals could not be kept on the device. Changing your password signs you out and discards them.")) return;
  if (view !== "console") return;
  setStatus("notice", "");
  showView("password", true);
});

$("cancel-password").addEventListener("click", () => {
  $("password-form").reset();
  setStatus("notice", "");
  showView("console", true);
});

$("logout").addEventListener("click", async () => {
  if (authBusy || settingsBusy) return;
  if (!await saveDrafts() && draftsAtRisk() &&
    !await confirmAction("Sign out?", "Some proposals could not be kept on the device. Signing out discards them.")) return;
  if (!session) return;
  setAuthBusy(true);
  stopPolling();
  try {
    await request("/api/logout", { data: new URLSearchParams() });
    clearSession("signedOut", "Signed out.", "ok");
  } catch (error) {
    if (!checkExpired(error)) {
      setStatus("notice", `Sign-out could not be verified. ${error.message}`, "error");
      startPolling();
    }
  } finally {
    setAuthBusy(false);
  }
});

function confirmAction(title, copy, credential = false, yesNo = false, actionLabel = "", okOnly = false) {
  const dialog = $("confirmation");
  if (dialog.open) return Promise.resolve(null);
  $("confirmation-title").textContent = title;
  $("confirmation-copy").textContent = copy;
  $("confirmation-action").textContent = actionLabel;
  $("confirmation-action").hidden = !actionLabel;
  dialog.querySelector('button[value="yes"]').textContent = okOnly ? "OK" : yesNo ? "Yes" : "Continue";
  dialog.querySelector('button[value="no"]').textContent = yesNo ? "No" : "Cancel";
  dialog.querySelector('button[value="no"]').hidden = okOnly;
  $("confirmation-credential").hidden = !credential;
  const bypass = session?.loginBypass === true;
  $("confirmation-credential-label").textContent = bypass ?
    "Current administrator password or physical serial authorization code (webui authorize, HTTPS only)" :
    "Current administrator password";
  const input = $("confirmation-password");
  input.autocomplete = "current-password";
  input.required = credential;
  input.disabled = !credential;
  input.value = "";
  $("confirmation-password-eye").disabled = !credential;
  maskAuthEntries(["confirmation-password"]);
  dialog.returnValue = "no";
  return new Promise((resolve) => {
    settleConfirmation = (confirmed) => {
      const data = confirmed ? { password: credential ? input.value : undefined } : null;
      input.value = "";
      resolve(data);
    };
    dialog.showModal();
    // Overrides the Cancel autofocus so typing goes straight into the credential.
    if (credential) input.focus();
  });
}

// The choice is settled synchronously: the dialog's close event is queued and can arrive after the
// next prompt opens, so it must not decide which prompt was answered.
let settleConfirmation = null;
function finishConfirmation(confirmed) {
  const dialog = $("confirmation");
  const settle = settleConfirmation;
  settleConfirmation = null;
  if (dialog.open) dialog.close(confirmed ? "yes" : "no");
  settle?.(confirmed);
}

$("confirmation").querySelector("form").addEventListener("submit", (event) => {
  event.preventDefault();
  finishConfirmation(event.submitter?.value === "yes");
});
$("confirmation").addEventListener("cancel", (event) => {
  event.preventDefault();
  finishConfirmation(false);
});
// Fallback for a close that bypassed the handlers above.
$("confirmation").addEventListener("close", () => {
  if (!$("confirmation").open && settleConfirmation) finishConfirmation(false);
});

// Enter in the password field must not implicitly choose Continue.
$("confirmation-password").addEventListener("keydown", (event) => {
  if (event.key === "Enter") event.preventDefault();
});

function booleanValue(value) {
  if ([true, 1, "1"].includes(value)) return "1";
  if ([false, 0, "0"].includes(value)) return "0";
  return null;
}

function decimal(value) {
  if ((typeof value !== "string" && !Number.isSafeInteger(value)) || !/^-?\d+$/.test(value)) return null;
  return BigInt(value).toString();
}

function scalar(value) {
  if (typeof value === "string" && value.trim()) return value;
  if (Number.isFinite(value)) return String(value);
  return unavailable;
}

function uptime(microseconds) {
  if (!Number.isFinite(microseconds) || microseconds < 0) return unavailable;
  const total = Math.floor(microseconds / 1e6);
  return `${Math.floor(total / 86400)}d ${Math.floor(total % 86400 / 3600)}h ` +
    `${Math.floor(total % 3600 / 60)}m ${total % 60}s`;
}

function settingValue(field, value) {
  if (field.type === "bool") return booleanValue(value);
  if (field.type === "integer") return decimal(value);
  if (field.type === "enum" && typeof value === "boolean") return booleanValue(value);
  if (typeof value === "string" || Number.isFinite(value)) return String(value);
  return null;
}

function secretIndicator(value) {
  const flag = typeof value === "string" ? value.toLowerCase() : value;
  if (flag === "configured" || flag === "set") return "1";
  if (flag === "not configured" || flag === "unset") return "0";
  return booleanValue(flag);
}

function holdoverSeconds(value) {
  const microseconds = decimal(value);
  return microseconds === null ? null : String(Number(microseconds) / 1000000);
}

function holdoverMicroseconds(value) {
  const match = /^([0-9]+)(?:\.([0-9]{1,6}))?$/.exec(value);
  return match ? String(BigInt(match[1]) * 1000000n + BigInt((match[2] || "").padEnd(6, "0"))) : null;
}

function settingText(field, value) {
  if (field.type === "secret") {
    if (field.id === "MQTTPassword" && value === "1") return maskedKey;
    if (value === "1") return "Configured";
    if (value === "0") return "Not configured";
    return "Not disclosed";
  }
  const current = settingValue(field, value);
  if (current === null) return unavailable;
  if (holdoverFields.has(field.id)) return `${holdoverSeconds(current)} s`;
  if (field.type === "bool") return current === "1" ? "Enabled" : "Disabled";
  if (field.type === "enum") return field.choices?.find((choice) => settingValue(field, choice?.value) === current)?.label || current;
  if (!current) return "Empty";
  return field.unit ? `${current} ${field.unit}` : current;
}

function addReading(list, label, value, different = false) {
  const box = make("div");
  const term = make("dt", label);
  if (different) box.setAttribute("data-different", "");
  box.append(term, make("dd", value));
  list.append(box);
  return term;
}

function fieldDescription(field) {
  if (holdoverFields.has(field.id))
    return `${holdoverSeconds(field.min)} to ${holdoverSeconds(field.max)} seconds (0 disables holdover)`;
  if (field.id === "webUIAutomaticTimeoutMinutes")
    return "0 (no automatic time out) or 5 to 60 minutes";
  if (field.type === "secret") {
    const spaces = field.id === "OTEPassword" ? " Spaces are not allowed." : "";
    return `Use 1–127 printable ASCII characters.${spaces} Leave blank to keep the stored value.`;
  }
  if (field.type === "text") {
    const min = textBound(field.min);
    const max = textBound(field.max);
    const length = min !== null && max !== null ? `${min} to ${max} characters` :
      min !== null ? `At least ${min} characters` : max !== null ? `At most ${max} characters` : "";
    return [length, field.unit].filter(Boolean).join(" · ");
  }
  const min = decimal(field.min);
  const max = decimal(field.max);
  let bounds = "";
  if (field.type === "integer") {
    if (min !== null && max !== null) bounds = `${min} to ${max}`;
    else if (min !== null) bounds = `Minimum ${min}`;
    else if (max !== null) bounds = `Maximum ${max}`;
  }
  return [bounds, field.unit].filter(Boolean).join(" · ");
}

function textBound(value) {
  const parsed = Number(decimal(value) ?? NaN);
  return Number.isSafeInteger(parsed) && parsed >= 0 ? parsed : null;
}

function fieldInput(field, id) {
  const input = make(field.type === "enum" ? "select" : "input");
  input.id = id;
  if (field.type === "enum") {
    const placeholder = make("option", "Select a value");
    placeholder.disabled = true;
    input.append(placeholder);
    for (const choice of field.choices) {
      const value = settingValue(field, choice?.value);
      if (value === null) continue;
      const option = make("option", scalar(choice.label));
      option.value = value;
      input.append(option);
    }
    input.selectedIndex = 0;
  } else {
    input.type = { bool: "checkbox", integer: "number", text: "text", secret: "password" }[field.type];
    input.autocomplete = "off";
    if (field.type === "integer") {
      const holdover = holdoverFields.has(field.id);
      input.step = steppedHoldoverFields.has(field.id) ? "any" : holdover ? "0.000001" : "1";
      input.inputMode = holdover ? "decimal" : decimal(field.min)?.startsWith("-") ? "text" : "numeric";
      if (decimal(field.min) !== null) input.min = holdover ? holdoverSeconds(field.min) : decimal(field.min);
      if (decimal(field.max) !== null) input.max = holdover ? holdoverSeconds(field.max) : decimal(field.max);
    }
  }
  return input;
}

function holdoverStepper(field, input) {
  const controls = make("fieldset", undefined, "holdover-stepper");
  const step = (increase) => {
    const raw = holdoverMicroseconds(input.value || "0");
    if (input.disabled || input.validity.badInput || raw === null) return;
    const current = BigInt(raw);
    const min = BigInt(field.min);
    const max = BigInt(field.max);
    const wholeMax = max / 1000000n * 1000000n;
    const next = increase ? current + 1000000n : current > wholeMax ? wholeMax : current - 1000000n;
    const value = holdoverSeconds(String(next < min ? min : next > max ? max : next));
    if (input.value !== value) {
      input.value = value;
      input.dispatchEvent(new Event("input", { bubbles: true }));
    }
  };
  const stepButton = (increase) => {
    const button = make("button", increase ? "+" : "\u2212");
    button.type = "button";
    button.setAttribute("aria-label", `${increase ? "Increase" : "Decrease"} ${field.label}`);
    button.addEventListener("click", () => step(increase));
    return button;
  };
  controls.append(input, stepButton(false), stepButton(true));
  input.addEventListener("keydown", (event) => {
    if (event.key !== "ArrowUp" && event.key !== "ArrowDown") return;
    event.preventDefault();
    step(event.key === "ArrowUp");
  });
  return controls;
}

function setFieldInput(row, value) {
  if (row.remove) {
    row.input.value = "";
    row.remove.checked = false;
  } else if (row.field.type === "bool") row.input.checked = value === "1";
  else if (value !== null) row.input.value = value;
}

function editableCredential(field) {
  return location.protocol === "https:" && field?.credentialReplacement === true &&
    ["live", "restart"].includes(field.mode);
}

function needsAuthorization(field) {
  return field?.requiresAuthorization === true || mqttBrokerFields.includes(field?.id) ||
    field?.id === "MQTTUsername";
}

function credentialError(field, value) {
  const ote = field.id === "OTEPassword";
  const forbidden = ote ? /[^\x21-\x7e]/ : /[^\x20-\x7e]/;
  if (value.length < 1 || value.length > 127 || forbidden.test(value)) {
    return ote ? "Enter 1–127 printable ASCII characters without spaces." : "Enter 1–127 printable ASCII characters.";
  }
  return "";
}

function eyeButton(label) {
  const button = make("button", "\u{1f441}", "key-eye");
  button.type = "button";
  button.setAttribute("aria-label", label);
  button.setAttribute("aria-pressed", "false");
  return button;
}

function keyRingRows() {
  return [ptpKeyRing, ntpKeyRing, "MQTTPassword", "OTEPassword"].map((id) => rows.get(id)).filter((row) => row?.keys);
}

// Settings secrets and their recap values share one reveal state.
function maskKeyReveal() {
  const reveal = keyReveal;
  keyReveal = undefined;
  if (!reveal) return;
  reveal.controller.abort();
  for (const row of keyRingRows()) row.keys.mask();
  renderRecap();
}

function maskKeys() {
  maskKeyReveal();
}

async function readKeySources(ring, revision, controller) {
  const data = new URLSearchParams({ revision, ring: ring.field.id, source: "all" });
  const result = await request("/api/key/reveal", { data, controller });
  const sources = {};
  for (const source of ["default", "stored"]) {
    const values = result?.[source];
    if (["MQTTPassword", "OTEPassword"].includes(ring.field.id)) {
      const forbidden = ring.field.id === "OTEPassword" ? /[^\x21-\x7e]/ : /[^\x20-\x7e]/;
      if (typeof values !== "string" || values.length > 127 || forbidden.test(values))
        throw new ApiError("The device did not return a valid password.");
    } else if (!Array.isArray(values) || values.length !== ring.field[`${source}Ids`].length ||
      values.some((value) => typeof value !== "string" || !/^[a-z0-9]{32}$/i.test(value)))
      throw new ApiError("The device did not return valid keys.");
    sources[source] = values;
  }
  return sources;
}

async function toggleKeyReveal() {
  if (keyReveal) { maskKeyReveal(); return; }
  if (!settingsReady || settingsBusy) return;
  const rings = keyRingRows().filter((row) => row.keys.eye.isConnected);
  if (!rings.length) return;
  for (const { keys } of rings) {
    keys.status.textContent = "";
    keys.status.hidden = true;
  }
  const revision = snapshot.revision;
  const generation = authGeneration;
  const stale = () => generation !== authGeneration || snapshot?.revision !== revision ||
    rings.some(({ keys }) => !keys.eye.isConnected);
  if (stale() || keyReveal) return;
  const controller = new AbortController();
  const reveal = { controller };
  keyReveal = reveal;
  let current = rings[0];
  try {
    const results = [];
    // Sequential requests: parallel TLS requests can exhaust the device's connections.
    for (const ring of rings) {
      current = ring;
      const sources = await readKeySources(ring, revision, controller);
      results.push(sources);
      if (keyReveal !== reveal) return;
    }
    if (stale()) {
      maskKeyReveal();
      return;
    }
    rings.forEach((ring, i) => ring.keys.show(results[i]));
    renderRecap();
  } catch (failure) {
    if (keyReveal === reveal) {
      maskKeyReveal();
      if (!checkExpired(failure)) {
        current.keys.status.textContent = failure.message;
        current.keys.status.hidden = false;
      }
    }
  }
}

// The entry number is decorative; labels and links keep using field.label.
function fieldHeading(label, number) {
  const heading = make("h4", label);
  if (number !== undefined) {
    const numberLabel = make("span", String(number).padStart(2, "0"), "group-num field-num");
    numberLabel.setAttribute("aria-hidden", "true");
    heading.prepend(numberLabel);
  }
  return heading;
}

async function generateKeyPair(row, entry, update) {
  if (entry.id.value.trim() || entry.key.value.trim() || entry.generating) return;
  if (settingsBusy || !settingsReady) {
    row.keys.status.textContent = "Wait for settings to load before generating a key.";
    row.keys.status.hidden = false;
    return;
  }
  const revision = snapshot.revision;
  const generation = authGeneration;
  const rings = [ntpKeyRing, ptpKeyRing].map((id) => rows.get(id)).filter(Boolean);
  const stale = () => generation !== authGeneration || snapshot?.revision !== revision || settingsBusy || !settingsReady ||
    rows.get(row.field.id) !== row || entry.id.value.trim() || entry.key.value.trim();
  entry.generating = true;
  entry.generate.disabled = true;
  row.keys.status.hidden = true;
  try {
    const ids = new Set();
    const values = new Set();
    for (const ring of rings) {
      const result = await readKeySources(ring, revision);
      if (stale()) return;
      for (const source of ["default", "stored"]) {
        const keys = result?.[source];
        ring.field[`${source}Ids`].forEach((id) => ids.add(Number(id)));
        keys.forEach((value) => values.add(value.toLowerCase()));
      }
    }
    for (const ring of rings) {
      for (const proposed of ring.keys.entries) {
        if (proposed.id.value.trim()) ids.add(Number(proposed.id.value));
        if (proposed.key.value.trim()) values.add(proposed.key.value.toLowerCase());
      }
    }
    const randomBelow = (limit) => {
      const ceiling = Math.floor(0x100000000 / limit) * limit;
      for (let attempt = 0; attempt < 256; ++attempt) {
        const value = crypto.getRandomValues(new Uint32Array(1))[0];
        if (value < ceiling) return value % limit;
      }
      throw new ApiError("Could not generate secure random data. Try again.");
    };
    const unique = (generate, existing, normalize = (value) => value) => {
      for (let attempt = 0; attempt < 256; ++attempt) {
        const value = generate();
        if (!existing.has(normalize(value))) return value;
      }
      throw new ApiError("Could not generate a unique key pair. Try again.");
    };
    const id = unique(() => randomBelow(row.field.maxId) + 1, ids);
    const alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
    const key = unique(() => Array.from({ length: 32 }, () => alphabet[randomBelow(alphabet.length)]).join(""), values,
      (value) => value.toLowerCase());
    entry.id.value = String(id);
    entry.key.value = key;
    entry.revealed = undefined;
    update();
    updateActions();
  } catch (failure) {
    if (!stale() && !checkExpired(failure)) {
      row.keys.status.textContent = failure.message;
      row.keys.status.hidden = false;
    }
  } finally {
    entry.generating = false;
    entry.generate.disabled = false;
    entry.generate.hidden = !!(entry.id.value.trim() || entry.key.value.trim());
  }
}

function buildSymmetricKeyRing(field, index, number) {
  const masked = maskedKey;
  const ntp = field.id === ntpKeyRing;
  const article = make("article", undefined, `setting ntp-key-setting${ntp ? "" : " ptp-key-setting"}`);
  const heading = fieldHeading(field.label, number);
  heading.id = `key-ring-${index}`;
  article.setAttribute("aria-labelledby", heading.id);
  const https = location.protocol === "https:";
  const details = make("div");
  details.append(heading, make("span", https ? "Live" : "HTTPS required", "badge"));
  article.append(details);
  const proposal = make("fieldset", undefined, "proposal key-proposal");
  const error = make("p", "", "field-error");
  const changed = make("p", "Uncommitted proposal", "field-changed");
  const linkedHint = make("p");
  const apply = make("button", "Apply now");
  apply.type = "button";
  apply.hidden = true;
  const entries = [];
  const sourceEntries = [];
  const section = (label) => {
    const group = make("fieldset", undefined, "ntp-key-source");
    const slots = make("div", undefined, "key-slots");
    group.append(make("legend", label), slots);
    proposal.append(group);
    return slots;
  };
  for (const [source, label] of [["default", "Firmware default"], ["stored", "Stored"]]) {
    const slots = section(label);
    for (let i = 0; i < 4; ++i) {
      const slot = make("div", undefined, "key-slot ntp-key-slot");
      const id = make("input");
      const key = make("input", undefined, "secret-value");
      id.type = "text";
      key.type = "password";
      id.value = https ? field[`${source}Ids`][i] || "" : "";
      key.value = id.value ? masked : "";
      id.readOnly = key.readOnly = true;
      id.setAttribute("aria-label", `${label} key ${i + 1} ID`);
      key.setAttribute("aria-label", `${label} key ${i + 1} value`);
      sourceEntries.push({ source, index: i, original: id.value, key });
      slot.append(id, key);
      slots.append(slot);
    }
  }
  const slots = section("Proposed");
  const update = () => {
    for (const entry of entries) {
      entry.generate.hidden = !!(entry.id.value.trim() || entry.key.value.trim());
      entry.generate.disabled = entry.generating;
    }
    const raw = entries.map(({ id, key, revealed }) =>
      ({ id: id.value, key: key.value === revealed ? masked : key.value }));
    const active = raw.map((entry, i) => ({ ...entry, original: field.storedIds[i] }))
      .filter(({ id, key }) => id || key);
    const ids = active.map(({ id }) => /^\d{1,10}$/.test(id) ? String(Number(id)) : "");
    let message = "";
    if (!active.length && ntp && field.required) message = "Required authentication needs at least one key.";
    else if (ids.some((id) => !id || Number(id) < 1 || Number(id) > field.maxId))
      message = `Enter IDs from 1 to ${field.maxId}.`;
    else if (new Set(ids).size !== ids.length) message = "Use a different ID for each key.";
    else if (active.some(({ key, original }) => key && key !== masked ? !/^[a-z0-9]{32}$/i.test(key) : !original))
      message = "Enter a 32-character value for each new key.";
    const dirty = raw.some(({ id, key }, i) => id !== (field.storedIds[i] || "") || (key && key !== masked));
    const value = active.map(({ key, original }, i) => {
      const retained = !key || key === masked;
      return `${ids[i]}${retained && original && ids[i] !== original ? `@${original}` : ""}:${retained ? "" : key}`;
    }).join(",");
    if (dirty || message) drafts.set(field.id, { raw, ids, value, error: message });
    else drafts.delete(field.id);
  };
  const initial = drafts.get(field.id)?.raw;
  for (let i = 0; i < 4; ++i) {
    const slot = make("div", undefined, "key-slot ntp-key-slot proposed-key-slot");
    const id = make("input");
    const key = make("input", undefined, "secret-value");
    id.value = https ? initial?.[i]?.id ?? field.storedIds[i] ?? "" : "";
    key.value = https ? initial?.[i]?.key ?? (field.storedIds[i] ? masked : "") : "";
    id.type = "text";
    key.type = "password";
    id.maxLength = ntp ? 5 : 10;
    key.maxLength = 32;
    id.inputMode = "numeric";
    id.autocomplete = key.autocomplete = "off";
    id.setAttribute("aria-label", `Proposed key ${i + 1} ID`);
    key.setAttribute("aria-label", `Proposed key ${i + 1} value`);
    id.disabled = key.disabled = !https;
    const generate = make("button", "Generate", "key-generate");
    generate.type = "button";
    generate.setAttribute("aria-label", `Generate ${field.label} proposed key ${i + 1}`);
    const entry = { id, key, generate, generating: false, revealed: undefined };
    generate.addEventListener("click", () => generateKeyPair(rows.get(field.id), entry, update));
    for (const input of [id, key]) input.addEventListener("input", () => {
      if (input === key) entry.revealed = undefined;
      update();
      updateActions();
    });
    entries.push(entry);
    slot.append(id, key, generate);
    slots.append(slot);
  }
  proposal.append(apply,
    make("p", "A Key Pair consist of a Key ID and a Key Value."),
    make("p", `Key IDs are unique whole numbers between 1 and ${field.maxId} inclusive.`),
    make("p", "Key Values are 32 ASCII characters, letters and numbers only."),
    make("p", "To remove a Key Pair, delete its Key ID and Key Value in the Proposed section above."),
    make("p", "To replace a blank Key Pair with a new random Key Pair, use the Generate button."),
    make("p", "To update a Key ID and/or Key Value, edit it in the Proposed section above."),
    linkedHint, error, changed);
  article.append(proposal);
  if (!https) { proposal.disabled = true; return article; }
  const eye = eyeButton("Reveal or mask all Settings secrets");
  // Separate from row.error, which updateActions hides whenever there is no proposal error.
  const status = make("p", "", "field-error");
  status.setAttribute("role", "status");
  status.hidden = true;
  const keys = {
    eye, status, entries, revealed: undefined,
    show(sources) {
      keys.revealed = sources;
      for (const entry of sourceEntries) {
        if (entry.original) entry.key.value = sources[entry.source][entry.index];
        entry.key.type = "text";
      }
      entries.forEach((entry, i) => {
        if (entry.id.value && entry.key.value === masked && field.storedIds[i])
          entry.key.value = entry.revealed = sources.stored[i];
        entry.key.type = "text";
      });
      eye.setAttribute("aria-pressed", "true");
    },
    mask() {
      keys.revealed = undefined;
      for (const entry of entries) {
        if (entry.revealed !== undefined && entry.key.value === entry.revealed) entry.key.value = masked;
        entry.revealed = undefined;
        entry.key.type = "password";
      }
      for (const entry of sourceEntries) {
        entry.key.value = entry.original ? masked : "";
        entry.key.type = "password";
      }
      eye.setAttribute("aria-pressed", "false");
    }
  };
  eye.addEventListener("click", toggleKeyReveal);
  proposal.prepend(eye, status);
  rows.set(field.id, { field, article, input: proposal, button: apply, error, changed, linkedHint, links: new Set(), keys });
  update();
  apply.addEventListener("click", () => commit("apply", eligible("one", field.id)));
  return article;
}

function buildRow(field, index, number) {
  if (field.type === "addresses") {
    const article = make("article", undefined, "setting assigned-addresses");
    const details = make("div");
    details.append(fieldHeading(field.label, number), make("p", field.description));
    const list = make("dl");
    for (const [key, label] of [["ipv4", "IPv4"], ["lla", "IPv6 Link Local (LLA)"],
    ["ula", "IPv6 Unique Local (ULA)"], ["gua", "IPv6 Global Unicast (GUA)"]]) {
      const line = make("div");
      line.append(make("dt", label), make("dd", field.addresses?.[key] || "unassigned"));
      list.append(line);
    }
    article.append(details, list);
    return article;
  }
  if (field.type === "keyring") return buildSymmetricKeyRing(field, index, number);
  const id = `field-${index}`;
  const article = make("article", undefined, "setting");
  const details = make("div");
  const title = fieldHeading(field.label, number);
  title.id = `${id}-title`;
  article.setAttribute("aria-labelledby", title.id);
  const managedCredential = field.type === "secret" && credentialFields.includes(field.id);
  const httpsRequired = location.protocol !== "https:" && (managedCredential || needsAuthorization(field));
  const badgeLabel = httpsRequired ? "HTTPS required" : field.effectiveSource === "hardware" ? "Hardware" : {
    "build-only": "Firmware rebuild required",
    live: "Live",
    restart: "Requires restart"
  }[field.mode];
  details.append(title, make("span", badgeLabel, "badge"));
  if (field.type === "secret" && field.pendingRestart) details.append(make("p", "Stored change pending restart."));
  if (typeof field.reason === "string" && field.reason) details.append(make("p", field.reason));
  const description = typeof field.description === "string" && field.description !== field.reason
    ? make("p", field.description) : undefined;
  const fullWidthDescription = field.id === "ESP32_HARDWARE_MAC_ADDRESS";
  if (description && !fullWidthDescription) details.append(description);
  if (typeof field.legalValues === "string" && field.legalValues)
    details.append(make("p", field.legalValues));
  const fields = make("dl", undefined, "values");
  const defaultReading = addReading(fields, field.effectiveSource === "hardware" ? "Hardware" : "Firmware default",
    settingText(field, field.default));
  let storedReading;
  if (field.mode !== "build-only" || managedCredential || httpsRequired)
    storedReading = addReading(fields, "Stored", settingText(field, field.stored));
  article.append(details, fields);
  if (description && fullWidthDescription) {
    description.className = "setting-description-wide";
    article.append(description);
  }
  const credential = editableCredential(field);
  if (httpsRequired || field.mode === "build-only" || (field.type === "secret" && !credential)) {
    if (httpsRequired && !field.reason) article.append(make("p", "Connect over HTTPS to change this value."));
    else if (!httpsRequired && field.type === "secret" && field.mode !== "build-only")
      article.append(make("p", "Secret management is not available in this interface."));
    return article;
  }

  const proposal = make("div", undefined, "proposal");
  const input = fieldInput(field, id);
  const stepper = steppedHoldoverFields.has(field.id) ? holdoverStepper(field, input) : undefined;
  const label = make("label", "Proposed");
  label.htmlFor = id;
  label.id = `${id}-label`;
  input.setAttribute("aria-labelledby", `${title.id} ${label.id}`);
  if (field.type === "bool") {
    label.className = "toggle-label";
    label.append(input);
    proposal.append(label);
  } else {
    proposal.append(label, stepper ?? input);
  }
  let remove;
  if (credential) {
    input.classList.add("secret-value");
    const removeLabel = make("label", undefined, "checkbox-label");
    remove = make("input");
    remove.type = "checkbox";
    remove.setAttribute("aria-label", `Remove stored value for ${field.label}`);
    removeLabel.append(remove, make("span", "Remove stored value"));
    proposal.append(removeLabel);
  }
  const hints = make("p", fieldDescription(field));
  hints.id = `${id}-hint`;
  const linkedHint = make("p");
  linkedHint.id = `${id}-links`;
  const error = make("p", "", "field-error");
  error.id = `${id}-error`;
  const changed = make("p", "Uncommitted proposal", "field-changed");
  // Restart settings are applied only with Apply all proposals and restart.
  let button;
  if (field.mode === "live") {
    button = make("button", "Apply now");
    button.type = "button";
    button.hidden = true;
    button.setAttribute("aria-describedby", title.id);
  }
  proposal.append(hints, linkedHint, error, changed, ...(button ? [button] : []));
  if (field.id === "HostName")
    hints.after(make("p", "Requires new WebUI Self-signed Identity / HTTPS Certificate"));
  hints.hidden = !hints.textContent;
  input.setAttribute("aria-describedby", `${hints.id} ${linkedHint.id} ${error.id}`);
  article.append(proposal);
  const row = { field, article, input, stepper, remove, button, error, changed, linkedHint, links: new Set() };
  if (credential) {
    const eye = eyeButton("Reveal or mask all Settings secrets");
    const status = make("p", "", "field-error");
    status.setAttribute("role", "status");
    status.hidden = true;
    row.keys = {
      eye, status, revealed: undefined,
      show(sources) {
        row.keys.revealed = sources;
        defaultReading.nextElementSibling.textContent = sources.default || "Empty";
        storedReading.nextElementSibling.textContent = sources.stored || "Empty";
        input.type = "text";
        eye.setAttribute("aria-pressed", "true");
      },
      mask() {
        row.keys.revealed = undefined;
        defaultReading.nextElementSibling.textContent = settingText(field, field.default);
        storedReading.nextElementSibling.textContent = settingText(field, field.stored);
        input.type = "password";
        eye.setAttribute("aria-pressed", "false");
      }
    };
    eye.addEventListener("click", toggleKeyReveal);
    input.after(eye, status);
  }
  rows.set(field.id, row);
  const draft = drafts.get(field.id);
  if (remove) {
    remove.checked = field.stored === "1" && draft?.remove === true;
    input.value = draft?.raw ?? "";
    const rejectMultiline = (event) => {
      const text = (event.clipboardData ?? event.dataTransfer)?.getData("text/plain");
      if (!/[\r\n]/.test(text ?? "")) return;
      event.preventDefault();
      input.value = "";
      drafts.set(field.id, { raw: "", value: "", error: credentialError(field, "") });
      updateActions();
    };
    input.addEventListener("paste", rejectMultiline);
    input.addEventListener("drop", rejectMultiline);
    remove.addEventListener("change", () => {
      input.value = "";
      updateDraft(row);
      updateActions();
    });
  } else {
    setFieldInput(row, draft?.raw ?? (holdoverFields.has(field.id) ?
      holdoverSeconds(field.stored) : settingValue(field, field.stored)));
  }
  if (drafts.has(field.id)) updateDraft(row);
  input.addEventListener("input", () => updateFieldProposal(row));
  button?.addEventListener("click", () => commit("apply", eligible("one", field.id)));
  return article;
}

async function externalSwitchOn() {
  try {
    const state = await request("/api/switch");
    return state?.available === false ? "unavailable" : state?.on === true ? "on" : "off";
  } catch (error) {
    return checkExpired(error) ? "expired" : "off";
  }
}

// Switch mode turns the WebUI off whenever the switch is off, so it may only be proposed while the switch is on.
async function externalSwitchReady(row) {
  let state = await externalSwitchOn();
  if (state === "on" || state === "expired") return state === "on";
  const unavailable = state === "unavailable";
  await confirmAction(unavailable ? "External switch unavailable" : "External switch is off", unavailable ?
    "The WebUI external switch input is not available on this device (its GPIO is invalid or used by another peripheral)." :
    "The physical WebUI access switch must be in the 'on' position to select 'Enabled by external switch'. " +
    "Turn the switch on, then click OK.", false, false, "", true);
  if (unavailable || rows.get(row.field.id) !== row) return false;
  state = await externalSwitchOn();
  return state === "on";
}

async function updateFieldProposal(row) {
  const { field, input } = row;
  const previous = () => drafts.get(field.id)?.raw ?? settingValue(field, field.stored);
  if (field.id === "webuiMode" && input.value === "2" && settingValue(field, field.stored) !== "2") {
    const ready = await externalSwitchReady(row);
    if (rows.get(field.id) !== row) return;
    if (!ready) {
      setFieldInput(row, previous());
      return;
    }
  }
  if (field.id === "webuiMode" && input.value === "0" && settingValue(field, field.stored) !== "0") {
    const answer = await confirmAction("Disable WebUI access?",
      "Web UI access will no longer be available after restart. However, stored values will continue to govern how the ESP32TimeServer operates. To re-enable Web UI access, attach the ESP32TimeServer to a serial monitor and type 'webui enable' in the serial console.");
    if (rows.get(field.id) !== row) return;
    if (!answer) {
      setFieldInput(row, previous());
      return;
    }
  }
  updateDraft(row);
  updateActions();
}

function updateDraft(row) {
  const { input, field } = row;
  const raw = field.type === "bool" ? (input.checked ? "1" : "0") : input.value;
  let value = raw;
  let error = "";
  if (row.remove) {
    if (row.remove.checked && field.stored === "1") {
      drafts.set(field.id, { raw: "", value: "", remove: true, error: "" });
    } else if (!raw) {
      drafts.delete(field.id);
    } else {
      drafts.set(field.id, { raw, value, error: credentialError(field, raw) });
    }
    return;
  }
  if (field.type === "integer") {
    const holdover = holdoverFields.has(field.id);
    value = holdover ? holdoverMicroseconds(raw) : decimal(raw);
    const min = decimal(field.min);
    const max = decimal(field.max);
    if (value === null || input.validity.badInput) error = holdover ?
      "Enter seconds with up to six decimal places." : "Enter a whole number.";
    else if ((min !== null && BigInt(value) < BigInt(min)) || (max !== null && BigInt(value) > BigInt(max))) {
      error = "Enter a number within the displayed bounds.";
    } else if (field.id === "webUIAutomaticTimeoutMinutes" && BigInt(value) > 0n && BigInt(value) < 5n) {
      error = "Enter 0 (no automatic time out) or 5 to 60 minutes.";
    }
  } else if (field.type === "text") {
    const min = textBound(field.min);
    const max = textBound(field.max);
    if ((min !== null && raw.length < min) || (max !== null && raw.length > max)) {
      error = "Enter text within the displayed bounds.";
    } else if (field.id === "MQTTUsername" && raw && /[^\x20-\x7e]/.test(raw)) {
      error = "Enter printable ASCII characters.";
    } else if (field.id === "HostName" && !/^[a-z0-9](?:[a-z0-9-]*[a-z0-9])?$/i.test(raw)) {
      error = "Enter one DNS label using letters, digits and interior hyphens.";
    } else if (field.id === "MACAddress" && raw &&
      (!/^[0-9a-f]{2}(?::[0-9a-f]{2}){5}$/i.test(raw) || (parseInt(raw.slice(0, 2), 16) & 1) ||
        raw === "00:00:00:00:00:00")) {
      error = "Enter a nonzero unicast MAC address, or leave this blank.";
    } else if (staticIPv4Fields.includes(field.id) && raw &&
      (!/^(?:\d{1,3}\.){3}\d{1,3}$/.test(raw) || raw.split(".").some((octet) => String(Number(octet)) !== octet || Number(octet) > 255))) {
      error = "Enter a dotted-decimal IPv4 address without leading zeros.";
    }
  } else if (field.type === "enum" && (!input.selectedOptions.length || input.selectedOptions[0].disabled)) {
    error = "Choose one of the listed values.";
  }
  if (error || value !== settingValue(field, field.stored)) drafts.set(field.id, { raw, value, error });
  else drafts.delete(field.id);
}

function schemaFields(fields) {
  const seen = new Set();
  const valid = [];
  for (const field of fields) {
    if (!field || typeof field.id !== "string" || !field.id || reservedFields.has(field.id) ||
      typeof field.label !== "string" || !field.label || seen.has(field.id) ||
      !["live", "restart", "build-only"].includes(field.mode) ||
      !["bool", "integer", "text", "enum", "secret", "keyring", "addresses"].includes(field.type)) continue;
    if (field.type === "keyring") {
      if (field.id !== ntpKeyRing && field.id !== ptpKeyRing) continue;
      const { id, label, group, mode } = field;
      const safe = { id, label, group, mode, type: "keyring", pendingRestart: field.pendingRestart === true };
      for (const column of ["default", "stored"]) {
        const n = field[`${column}Count`];
        safe[`${column}Count`] = Number.isInteger(n) && n >= 0 && n <= 4 ? n : 0;
        if (location.protocol === "https:") {
          const ids = field[`${column}Ids`];
          const max = field.id === ntpKeyRing ? 65535 : 4294967295;
          if (!Array.isArray(ids) || ids.length !== safe[`${column}Count`] ||
            ids.some((id) => !Number.isInteger(id) || id < 1 || id > max)) continue;
          safe[`${column}Ids`] = ids.map(String);
        }
      }
      if (location.protocol === "https:") {
        if (!safe.storedIds || !safe.defaultIds) continue;
        safe.maxId = id === ntpKeyRing ? 65535 : 4294967295;
        safe.required = field.required === true;
        safe.linkedIds = id === ptpKeyRing ? [activePtpKey] : [];
      }
      valid.push(safe);
      seen.add(id);
      continue;
    }
    if (field.id === activePtpKey && location.protocol !== "https:") continue;
    if (field.id === "MQTTUsername" && field.type === "text" && location.protocol === "https:") {
      valid.push({ ...field, requiresAuthorization: true });
      seen.add(field.id);
      continue;
    }
    const keyMaterial = protectedKeys.test(normalize(field.id));
    const credential = credentialFields.includes(field.id);
    if (field.type === "secret" || keyMaterial || credential) {
      const { id, label, group, mode, reason } = field;
      const indicators = field.type === "secret" ? [field.default, field.stored, field.effective] : [];
      valid.push({
        id, label, group, mode, reason, type: "secret",
        pendingRestart: field.pendingRestart === true,
        credentialReplacement: credential && field.type === "secret" && ["live", "restart"].includes(mode),
        default: secretIndicator(indicators[0]), stored: secretIndicator(indicators[1]), effective: secretIndicator(indicators[2])
      });
    } else {
      if (field.type === "enum" && !Array.isArray(field.choices)) continue;
      valid.push(field);
    }
    seen.add(field.id);
  }
  return valid;
}

function sortRank(order, key) {
  const index = order.findIndex((entry) => Array.isArray(entry) ? entry.includes(key) : entry === key);
  return index < 0 ? order.length : index;
}

function relatedRows(id) {
  const linked = new Set([id]);
  const layer2 = proposesLayer2Only();
  for (const member of linked) {
    for (const link of rows.get(member)?.links ?? []) linked.add(link);
    if (layer2 && layer2Fields.includes(member)) {
      for (const link of layer2Fields) if (rows.has(link)) linked.add(link);
    }
  }
  return [...linked];
}

function renderIdentity(settings) {
  const rawFingerprint = settings?.fingerprint;
  const fingerprint = typeof rawFingerprint === "string" &&
    /^(?:[0-9a-f]{2}:){31}[0-9a-f]{2}$|^[0-9a-f]{64}$/i.test(rawFingerprint) ? rawFingerprint : "";
  const certificate = settings?.certificate;
  const metadata = $("certificate-metadata");
  metadata.replaceChildren();
  for (const [key, label] of [
    ["mode", "Mode"], ["subject", "Subject"], ["san", "Subject alternative names"],
    ["validFrom", "Valid from"], ["validUntil", "Valid until"]
  ]) {
    let value = certificate?.[key];
    if (key === "san" && Array.isArray(value)) {
      value = value.filter((name) => typeof name === "string" && name.trim()).join(", ");
    }
    if ((typeof value === "string" && value.trim()) || Number.isFinite(value)) addReading(metadata, label, value);
  }
  const mode = typeof certificate?.mode === "string" ? normalize(certificate.mode) : "";
  $("identity-title").textContent = mode && !mode.startsWith("selfsigned") ? "HTTPS certificate identity" : "Web UI Security Self-signed HTTPS Identity";
  $("fingerprint").textContent = fingerprint;
  $("fingerprint").hidden = $("fingerprint-help").hidden = !fingerprint;
  metadata.hidden = !metadata.childElementCount;
  $("identity").hidden = !fingerprint && metadata.hidden;
  $("certificate-expiry").hidden = certificate?.expired !== true;
  $("certificate-form").hidden = $("identity").hidden ||
    settings?.capabilities?.certificate !== true || location.protocol !== "https:";
}

function renderSettings() {
  maskKeys();
  const focused = [...rows.values()].find((row) => row.article.contains(document.activeElement));
  const focusedButton = focused?.button === document.activeElement;
  const groupRoot = $("settings-groups");
  const securityGroup = $("security-group");
  for (const id of credentialFields) {
    const row = rows.get(id);
    if (row?.remove) setFieldInput(row, "");
  }
  rows.clear();
  clearSettingsGroups();
  renderIdentity(snapshot);
  const groups = new Map();
  for (const field of snapshot.fields) {
    const group = typeof field.group === "string" && field.group ? field.group : "Other settings";
    if (!groups.has(group)) groups.set(group, []);
    groups.get(group).push(field);
  }
  if (!$("identity").hidden && ![...groups.keys()].some((group) => normalize(group) === securityGroupKey)) {
    groups.set("Web User Interface", []);
  }
  const sorted = [...groups].sort(([a], [b]) => sortRank(groupOrder, normalize(a)) - sortRank(groupOrder, normalize(b)));
  let index = 0;
  const children = sorted.map(([group, fields], groupIndex) => {
    const groupKey = normalize(group);
    const number = String(groupIndex + 1).padStart(2, "0");
    let section;
    if (groupKey === securityGroupKey && securityGroup.hidden) {
      section = securityGroup;
      section.hidden = false;
      $("security-group-num").textContent = number;
      $("security-group-name").textContent = group;
    } else {
      section = make("details", undefined, "settings-group");
      section.addEventListener("toggle", () => {
        if (section.open) expandedGroups.add(groupKey);
        else expandedGroups.delete(groupKey);
      });
      const summary = make("summary");
      const heading = make("h3");
      heading.id = `group-${groupIndex}`;
      const numberLabel = make("span", number, "group-num");
      numberLabel.setAttribute("aria-hidden", "true");
      heading.append(numberLabel, document.createTextNode(group));
      summary.append(heading);
      section.append(summary);
    }
    section.open = expandedGroups.has(groupKey);
    // Entries keep the firmware's order, which follows main/custom/webui/inventory.h.
    for (const [fieldIndex, field] of fields.entries()) {
      const row = buildRow(field, index++, fieldIndex + 1);
      if (section === securityGroup) $("identity").before(row);
      else section.append(row);
    }
    return section;
  });
  const securityIndex = children.indexOf(securityGroup);
  if (securityIndex < 0) {
    groupRoot.append(...children);
  } else {
    securityGroup.before(...children.slice(0, securityIndex));
    securityGroup.after(...children.slice(securityIndex + 1));
  }
  for (const id of drafts.keys()) if (!rows.has(id)) drafts.delete(id);
  for (const [id, row] of rows) {
    for (const linkedId of Array.isArray(row.field.linkedIds) ? row.field.linkedIds : []) {
      if (linkedId === id || typeof linkedId !== "string" || !rows.has(linkedId)) continue;
      row.links.add(linkedId);
      rows.get(linkedId).links.add(id);
    }
  }
  const effective = (key) => snapshot.fields.find((field) => normalize(field.id) === key)?.effective;
  const bounded = (value, min, max, fallback) => {
    const number = Number(decimal(value));
    return number >= min && number <= max ? number : fallback;
  };
  const priorRefresh = refreshMs;
  refreshMs = bounded(effective("webuiliveactionrefreshrate"), 1, 60, 5) * 1000;
  ntpLimit = bounded(effective("webuiliveactionntpcount"), 1, 50, 10);
  historyLimit = bounded(effective("webuiliveactionhistorycount"), 1, 60, 20);
  satelliteDistanceMiles = decimal(effective("webuisatellitedistanceunit")) === "1";
  document.documentElement.dataset.theme = booleanValue(effective("webuidarkmode")) === "1" ? "dark" : "light";
  document.documentElement.dataset.referenceNumbers = booleanValue(effective("webuishowreferencenumbers")) === "1" ? "shown" : "hidden";
  if (refreshMs !== priorRefresh && pollTimer) {
    stopPolling();
    startPolling();
  }
  $("pending").hidden = !snapshot.pendingRestart;
  // Keep all three commit buttons reachable whenever settings are shown.
  $("commit-panel").hidden = false;
  const restoreFocus = rows.get(focused?.field.id);
  if (restoreFocus) {
    const button = restoreFocus.button;
    (focusedButton && button && !button.disabled && !button.hidden ? button : restoreFocus.input).focus();
  }
}

function staticIPv4Error() {
  if (!staticIPv4Fields.every((id) => rows.has(id))) return "";
  const [address, gateway, subnet, ...dns] = staticIPv4Fields.map((id) =>
    drafts.get(id)?.value ?? settingValue(rows.get(id).field, rows.get(id).field.stored));
  if (!address && (gateway || subnet || dns.some(Boolean))) return "Clear the address, gateway, subnet and DNS fields together to use DHCP.";
  if (address && (!gateway || !subnet)) return "Static IPv4 requires both a gateway and a subnet mask.";
  if (!address || staticIPv4Fields.some((id) => drafts.get(id)?.error)) return "";
  const asIPv4 = (text) => text.split(".").reduce((n, octet) => n * 256 + Number(octet), 0);
  const unicast = (value) => {
    const first = value >>> 24;
    return first > 0 && first !== 127 && first < 224;
  };
  const ip = asIPv4(address);
  const mask = asIPv4(subnet);
  const router = asIPv4(gateway);
  const hostBits = ~mask >>> 0;
  if (mask === 0 || (hostBits & (hostBits + 1)) !== 0 || hostBits < 3)
    return "Enter a contiguous /1 through /30 subnet mask.";
  const host = ip & hostBits;
  if (!unicast(ip) || host === 0 || host === hostBits)
    return "Enter a unicast host address, not the network or broadcast address.";
  const routerHost = router & hostBits;
  if (router !== 0 && (!unicast(router) || router === ip || (router & mask) !== (ip & mask) ||
    routerHost === 0 || routerHost === hostBits))
    return "Use 0.0.0.0 or a different usable gateway address on the same subnet.";
  if (dns.some((entry) => entry && !unicast(asIPv4(entry)))) return "Enter unicast DNS addresses or leave them blank.";
  return "";
}

const accessFields = ["webuiMode", "httpEnabled", "httpsEnabled", "loginRequired"];
const transportFields = accessFields.slice(1);

function accessEnabled(id, proposed = true) {
  const value = (proposed ? drafts.get(id)?.value : undefined) ??
    settingValue(rows.get(id).field, rows.get(id).field.stored);
  return value === "1" || (id === "webuiMode" && value === "2");
}

function accessError() {
  if (!accessFields.every((id) => rows.has(id))) return "";
  const http = accessEnabled("httpEnabled");
  const https = accessEnabled("httpsEnabled");
  if (accessEnabled("webuiMode") && !http && !https) return "Enable HTTP or HTTPS, or disable the WebUI.";
  if (location.protocol !== "https:" &&
    (drafts.has("loginRequired") || (session?.loginBypass && transportFields.some((id) => drafts.has(id)))))
    return "Change login bypass over HTTPS or use webui access-defaults on the physical serial console.";
  return "";
}

function ptpKeyError() {
  if (!rows.has(ptpKeyRing) || !rows.has(activePtpKey)) return "";
  const ids = drafts.get(ptpKeyRing)?.ids ?? rows.get(ptpKeyRing).field.storedIds;
  const active = drafts.get(activePtpKey)?.value ?? settingValue(rows.get(activePtpKey).field, rows.get(activePtpKey).field.stored);
  if (rows.has("PTP_L2_AUTHENTICATION_REQUIRED") && accessEnabled("PTP_L2_AUTHENTICATION_REQUIRED")) {
    if (rows.has("PTP_L2_AUTHENTICATION_ENABLED") && !accessEnabled("PTP_L2_AUTHENTICATION_ENABLED"))
      return "Required PTP authentication needs PTP authentication enabled.";
    if (!ids.length) return "Required PTP authentication needs at least one key.";
  }
  return ids.length ? (ids.includes(active) ? "" : "Choose an active ID from the proposed PTP key ring.") :
    (active === "0" ? "" : "Set the active PTP key ID to 0 for an empty ring.");
}

function proposesLayer2Only() {
  return drafts.get(ipModeField)?.value === "7";
}

function layer2OnlyError() {
  if (!proposesLayer2Only()) return "";
  const resultingValue = (id, absent) => {
    const field = rows.get(id)?.field ?? snapshot?.fields?.find((entry) => entry.id === id);
    if (!field) return absent;
    if (field.mode === "build-only") return booleanValue(field.effective ?? field.stored);
    return booleanValue(drafts.get(id)?.value ?? field.stored);
  };
  if (layer2Access.every(([id, expected]) => resultingValue(id, null) === expected) &&
    layer2Services.every(([id, expected]) => resultingValue(id, "0") === expected)) return "";
  return "Layer 2 only requires Web UI Enabled set to Disabled, HTTP and HTTPS off, NTP, PTP L3, MQTT and OTE Updates off, and PTP L2 on.";
}

function eligible(scope, oneId) {
  const ids = scope === "one" ? [oneId] : [...drafts.keys()];
  const selected = new Set();
  const layer2Error = layer2OnlyError();
  for (const id of ids) {
    if (!drafts.has(id)) continue;
    const linked = relatedRows(id).filter((member) => drafts.has(member));
    if (linked.some((member) => drafts.get(member).error ||
      (location.protocol !== "https:" && needsAuthorization(rows.get(member)?.field)) ||
      (layer2Fields.includes(member) && layer2Error) ||
      (staticIPv4Fields.includes(member) && staticIPv4Error()) ||
      (accessFields.includes(member) && accessError()) ||
      ([ptpKeyRing, activePtpKey].includes(member) && ptpKeyError()) ||
      (scope === "one" && rows.get(member)?.field.mode !== "live"))) continue;
    for (const member of linked) selected.add(member);
  }
  return [...selected];
}

function updateActions() {
  const caps = capabilities();
  const applyBlocked = settingsBusy || !settingsReady || caps.apply === false;
  const possible = eligible("all");
  const ipv4Error = staticIPv4Error();
  const managementError = accessError();
  const activeKeyError = ptpKeyError();
  const layer2Error = layer2OnlyError();
  for (const [id, row] of rows) {
    const draft = drafts.get(id);
    const links = relatedRows(id).filter((link) => link !== id).map((link) => rows.get(link).field.label);
    const hint = links.length ? `Apply with related proposals: ${links.join(", ")}.` : "";
    row.linkedHint.hidden = !hint;
    if (row.linkedHint.textContent !== hint) row.linkedHint.textContent = hint;
    row.article.toggleAttribute("data-dirty", !!draft);
    row.changed.hidden = !draft;
    row.input.disabled = applyBlocked || row.remove?.checked === true;
    if (row.stepper) row.stepper.disabled = row.input.disabled;
    if (row.remove) row.remove.disabled = applyBlocked || row.field.stored !== "1";
    const error = draft?.error || (draft && layer2Fields.includes(id) ? layer2Error : "") ||
      (draft && staticIPv4Fields.includes(id) ? ipv4Error : "") ||
      (draft && accessFields.includes(id) ? managementError : "") ||
      (draft && [ptpKeyRing, activePtpKey].includes(id) ? activeKeyError : "");
    if (error) row.input.setAttribute("aria-invalid", "true");
    else row.input.removeAttribute("aria-invalid");
    row.error.textContent = error;
    row.error.hidden = !error;
    if (row.button) {
      row.button.hidden = !draft;
      row.button.disabled = applyBlocked || !eligible("one", id).length;
    }
  }
  const notReady = settingsBusy ? "A settings request is already in progress." :
    !settingsReady ? "Settings are not loaded. Refresh settings first." : "";
  const count = drafts.size;
  $("review-changes").hidden = !settingsReady || !count;
  const blocked = count - possible.length;
  const restart = proposalsNeedRestart();
  const applyLabel = restart ? "Apply all proposals and restart" : "Apply all proposed changes";
  if ($("apply-all").textContent !== applyLabel) $("apply-all").textContent = applyLabel;
  setCommitBlocked("apply-all", notReady ||
    (caps.apply === false && count ? "This session cannot apply settings." : "") ||
    (restart && caps.restart === false ? "This session cannot restart the device." : "") ||
    (!count && !restart ? "There are no uncommitted proposals to apply." : "") ||
    (blocked ? "Fix or cancel the proposals that cannot be applied first." : ""));
  setCommitBlocked("discard", (settingsBusy ? notReady : "") ||
    (!count ? "There are no uncommitted proposals to cancel." : ""));
  setCommitBlocked("restore", notReady ||
    (caps.defaults !== true ? "This session cannot restore firmware defaults." : "") ||
    (location.protocol !== "https:" ? "Restoring firmware defaults requires an HTTPS connection." : ""));
  $("retry-settings").disabled = settingsBusy;
  $("change-password").hidden = caps.changePassword !== true;
  $("change-password").disabled = settingsBusy;
  for (const id of ["certificate-chain", "certificate-key", "certificate-upload", "certificate-revert", "certificate-reset"])
    $(id).disabled = settingsBusy || !settingsReady ||
      (id === "certificate-revert" && normalize(snapshot?.certificate?.mode ?? "") !== "uploaded") ||
      (id === "certificate-reset" && normalize(snapshot?.certificate?.mode ?? "") !== "selfsigned");
  const text = blocked ? `${blocked} proposal${blocked === 1 ? "" : "s"} cannot be applied yet. ` +
    "Fix invalid values and any linked proposals to include them." : "";
  if ($("draft-summary").textContent !== text) $("draft-summary").textContent = text;
  $("draft-summary").hidden = !text;
  renderRecap();
  scheduleDraftSave();
}

// A committed restart setting that is not yet in use can still be applied without new proposals.
function proposalsNeedRestart() {
  if (!drafts.size) return snapshot?.pendingRestart === true;
  return [...drafts.keys()].some((id) => rows.get(id)?.field.mode === "restart");
}

function proposedText(field, draft) {
  if (field.type === "secret" && credentialFields.includes(field.id) && !draft.remove)
    return rows.get(field.id)?.keys.revealed ? draft.raw : maskedKey;
  if (field.type === "secret") return draft.remove ? "Remove stored value" : "New value (not shown)";
  if (draft.error) return draft.raw === "" ? "Empty" : String(draft.raw);
  return settingText(field, draft.value);
}

// One recap entry per changed setting, or per changed key pair, in the order shown on the page.
function recapEntries() {
  const entries = [];
  for (const [id, row] of rows) {
    const draft = drafts.get(id);
    if (!draft) continue;
    const { field } = row;
    const common = {
      entry: field.label,
      restart: field.mode === "restart" ? "Required" : ""
    };
    if (field.type !== "keyring") {
      const revealed = row.keys?.revealed;
      entries.push({
        ...common,
        default: revealed ? revealed.default || "Empty" : settingText(field, field.default),
        stored: revealed ? revealed.stored || "Empty" : settingText(field, field.stored),
        proposed: proposedText(field, draft)
      });
      continue;
    }
    const revealed = row.keys?.revealed;
    const pair = (source, i) => {
      const keyId = field[`${source}Ids`]?.[i];
      return keyId ? [keyId, revealed ? revealed[source][i] : maskedKey] : ["", ""];
    };
    draft.raw.forEach(({ id: keyId, key }, i) => {
      const original = field.storedIds[i] || "";
      const typed = !!key && key !== maskedKey;
      if (keyId === original && !typed) return;
      const value = typed ? (revealed ? key : maskedKey) : keyId && original ? pair("stored", i)[1] : "";
      entries.push({ ...common, default: pair("default", i), stored: pair("stored", i), proposed: [keyId, value] });
    });
  }
  return entries;
}

function recapCell(value) {
  if (!Array.isArray(value)) return make("td", value);
  const cell = make("td", undefined, "recap-key");
  if (value[0] || value[1]) cell.append(make("span", value[0], "recap-key-id"), " ", make("span", value[1]));
  return cell;
}

function renderRecap() {
  const recap = $("draft-recap");
  const entries = recapEntries();
  recap.hidden = !entries.length;
  recap.querySelector("tbody").replaceChildren(...entries.map((entry) => {
    const line = make("tr");
    line.append(...[entry.entry, entry.default, entry.stored, entry.proposed, entry.restart]
      .map(recapCell));
    return line;
  }));
}

async function loadSettings(success = "") {
  const generation = authGeneration;
  settingsBusy = true;
  settingsReady = false;
  updateActions();
  setStatus("settings-status", success || "Reading settings…");
  try {
    const result = await request("/api/settings");
    if (generation !== authGeneration) return false;
    if (typeof result?.revision !== "string" || !result.revision || !Array.isArray(result.fields)) {
      throw new ApiError("The device did not return valid settings.");
    }
    snapshot = { ...result, fields: schemaFields(result.fields) };
    const timeout = snapshot.fields.find((field) => field.id === "webUIAutomaticTimeoutMinutes");
    if (timeout) {
      const value = decimal(timeout.effective);
      const minutes = value === null ? NaN : Number(value);
      setSessionTimeout(minutes, minutes * 60000);
    }
    if (!draftsLoaded) {
      try {
        const stored = await request("/api/drafts");
        if (generation !== authGeneration) return false;
        restoreDrafts(stored);
        draftsLoaded = true;
        draftWarning = "";
      } catch (error) {
        if (generation !== authGeneration || checkExpired(error)) return false;
        // Saving stays off until the stored proposals are read, so they are never overwritten.
        draftWarning = `Saved proposals could not be read: ${error.message} Refresh settings to try again.`;
      }
    }
    settingsBusy = false;
    settingsReady = true;
    renderSettings();
    $("retry-settings").hidden = true;
    setStatus("settings-status", success || (snapshot.fields.length ? "" : "No settings were supplied by the device."), success ? "ok" : undefined);
    if (draftWarning) setStatus("settings-status", success ? `${success} ${draftWarning}` : draftWarning, "warn");
    setStatus("connection", "Connected", "ok");
    return true;
  } catch (error) {
    if (generation !== authGeneration || checkExpired(error)) return false;
    $("retry-settings").hidden = false;
    setStatus("settings-status", `${success ? `${success} ` : ""}${error.message} Refresh settings before trying another change.`, "error");
    if (!error.statusCode) setStatus("connection", "Disconnected", "error");
    return false;
  } finally {
    if (generation === authGeneration) {
      settingsBusy = false;
      updateActions();
    }
  }
}

function affectsAccess(field) {
  if (mqttBrokerFields.includes(field.id)) return false;
  return (field.requiresConfirmation === true && !needsAuthorization(field)) ||
    normalize(field.group) === "ethernetnetwork" ||
    /^(hostname|webuimode|httpenabled|httpsenabled|loginrequired|preferipvx|macaddress)$/.test(normalize(field.id));
}

async function commit(action, ids, scope = "all", refusalTitle = "") {
  // Recheck availability if state changed after a commit-area button was activated.
  const refuse = (reason) => refusalTitle ? refuseCommit(refusalTitle, reason) : undefined;
  if (settingsBusy || !settingsReady || authBusy || view !== "console")
    return refuse("Settings are busy or not loaded. Wait for them to load, then try again.");
  const caps = capabilities();
  if (action === "reboot" && caps.restart === false)
    return refuse("This session cannot restart the device.");
  if (action === "defaults" && (caps.defaults !== true || location.protocol !== "https:"))
    return refuse("Restoring firmware defaults requires an HTTPS connection with permission to reset.");
  if (action === "apply" && (caps.apply === false || !ids.length))
    return refuse("There are no valid changes that this session can apply without a restart.");
  if (action === "restart" && (caps.restart === false || (caps.apply === false && ids.length) ||
    (!ids.length && !snapshot.pendingRestart)))
    return refuse("There are no valid changes or committed restart settings that this session can apply.");
  const changingBroker = ids.some((id) => mqttBrokerFields.includes(id));
  const authorizationRequired = changingBroker || ids.some((id) => needsAuthorization(rows.get(id)?.field));
  if (authorizationRequired && location.protocol !== "https:")
    return refuse("Some of these changes require an HTTPS connection.");
  const brokerWarning = changingBroker ?
    " Existing MQTT credentials will be sent to the new broker when applied unless you replace or remove them. Continue only if you trust the new destination." : "";
  const credentials = ids.filter((id) => credentialFields.includes(id));
  const validCredential = (id) => {
    const draft = drafts.get(id);
    const field = rows.get(id)?.field;
    if (id === "MQTTUsername")
      return location.protocol === "https:" && field?.type === "text" && field.mode === "live" &&
        draft && !draft.error && draft.value.length <= 127 && !/[^\x20-\x7e]/.test(draft.value);
    return editableCredential(field) && draft && !draft.error &&
      (draft.remove ? field.stored === "1" && draft.value === "" : !credentialError(field, draft.value));
  };
  if (credentials.length && credentials.some((id) => !validCredential(id)))
    return refuse("Credential changes need valid values over HTTPS. MQTT and OTE credentials apply live.");
  const selectingLayer2 = proposesLayer2Only() && ids.some((id) => layer2Fields.includes(id));
  if (selectingLayer2 && (!ids.includes(ipModeField) || layer2OnlyError() ||
    relatedRows(ipModeField).some((id) => drafts.has(id) && !ids.includes(id))))
    return refuse("Layer 2 only must be valid and applied with its linked IP mode changes using Apply all proposals and restart.");
  const storedIpMode = rows.get(ipModeField)?.field.stored;
  const warnLayer2 = selectingLayer2 ||
    (action === "restart" && !ids.includes(ipModeField) && String(storedIpMode) === "7");
  const layer2Warning = "After reboot, no IP access or WebUI will remain. To restore network access, run webui network-defaults on the physical serial console.";
  const accessChange = ids.some((id) => affectsAccess(rows.get(id).field));
  const changingKeys = ids.some((id) => keyFields.includes(id));
  const stagingKeys = ids.some((id) => rows.get(id).field.mode === "restart" && keyFields.includes(id));
  // Every WebUI restart requires the administrator password (or serial authorization code under login bypass).
  const requireAuthorization = action === "restart" || action === "reboot" || authorizationRequired || ids.includes("loginRequired") ||
    changingKeys ||
    (session?.loginBypass === true && ids.some((id) => transportFields.includes(id)));
  const needsProof = action === "defaults" || requireAuthorization;
  const proposedTransport = (id) => rows.has(id) && accessEnabled(id, ids.includes(id) || action === "restart");
  let transportWarning = "";
  if (proposedTransport("httpEnabled") && (ids.includes("httpEnabled") || action === "restart"))
    transportWarning += " HTTP sends passwords and configuration in clear text. Use only a trusted, isolated network.";
  if (rows.has("httpsEnabled") && !proposedTransport("httpsEnabled") &&
    (ids.includes("httpsEnabled") || action === "restart"))
    transportWarning += proposedTransport("httpEnabled") ?
      ` Connect using http://${location.hostname} or use serial recovery if the address changes.` :
      " Neither transport will be available. Recover access using the physical serial console.";
  if (ids.includes("loginRequired") && !proposedTransport("loginRequired"))
    transportWarning += " Login bypass grants anyone on this network access to ordinary controls.";
  const revision = snapshot.revision;
  const generation = authGeneration;
  let confirmed;
  if (action === "reboot") {
    confirmed = await confirmAction("Restart the ESP32TimeServer?",
      "An ESP32TimeServer restart is not normally required.",
      true, false, "Continue only when needed.");
  } else if (action === "defaults") {
    confirmed = await confirmAction("Restore firmware defaults?", "This discards uncommitted proposals, restores the self-signed certificate and all stored settings to their firmware defaults. The WebUI signs out and its password is reset to the default value of 'esp32timeserver'. If needed the device restarts and may move to a different IP address. Optimal GNSS baud rate settings (where applicable) and time calibration (PPS interrupt latency) data is retained.", true);
  } else if (action === "restart") {
    const recovery = warnLayer2 ? ` ${layer2Warning}` : accessChange || !authorizationRequired ?
      ` If the management address or access mode changes, reconnect at the new address or use serial recovery.${transportWarning}` : "";
    confirmed = await confirmAction("Apply all proposals and restart?", `Enter the administrator password to apply all proposals and perform a controlled restart. Time services will be temporarily interrupted.${recovery}${brokerWarning}`, true);
  } else if (selectingLayer2) {
    confirmed = await confirmAction("Save Layer 2 only settings?", layer2Warning + brokerWarning, requireAuthorization);
  } else if (accessChange) {
    confirmed = await confirmAction("Change device access?", `These settings can move or disable the console when they take effect. Have the new management address or serial recovery available.${transportWarning}${brokerWarning}`, requireAuthorization);
  } else if (changingBroker) {
    confirmed = await confirmAction("Change MQTT broker destination?", brokerWarning.trim(), true);
  } else if (credentials.length && requireAuthorization) {
    confirmed = await confirmAction("Save credential changes?", "MQTT and OTE credential replacements and removals take effect live.", true);
  } else if (changingKeys && !authorizationRequired) {
    confirmed = await confirmAction("Save symmetric-key changes?", stagingKeys ?
      "The selected changes take effect after a reboot. Clients and followers may need updated keys." :
      ids.includes(ptpKeyRing) ?
        "PTP key changes apply immediately. Followers need matching keys and an active key ID in the new ring." :
        "NTP key changes apply immediately. Outgoing PTP messages use a changed active key ID immediately when its ring is unchanged. Clients and followers need matching keys.", true);
  } else if (requireAuthorization) {
    confirmed = await confirmAction("Confirm sensitive settings changes?", "Authorize the selected changes before saving them.", true);
  }
  if (generation !== authGeneration || settingsBusy || !settingsReady ||
    view !== "console" || snapshot.revision !== revision) {
    if (confirmed?.password) confirmed.password = "";
    return;
  }
  if (confirmed === null || (needsProof && !confirmed?.password) ||
    credentials.some((id) => !validCredential(id))) {
    if (confirmed?.password) confirmed.password = "";
    return;
  }
  const data = new URLSearchParams({ revision, action });
  if (confirmed) data.set("confirm", "yes");
  if (needsProof) {
    data.set("password", confirmed.password);
    confirmed.password = "";
  }
  const restartField = ids.some((id) => rows.get(id).field.mode === "restart");
  for (const id of ids) data.set(id, drafts.get(id).value);
  const focusWasInSettings = $("settings-panel").contains(document.activeElement);
  settingsBusy = true;
  updateActions();
  $("settings-status").setAttribute("tabindex", "-1");
  setStatus("settings-status", "Submitting the proposal to the device…");
  if (focusWasInSettings) $("settings-status").focus();
  try {
    if (action === "reboot") {
      if (!await saveDrafts(true)) return;
      if (generation !== authGeneration || snapshot?.revision !== revision) return;
    }
    const result = await request("/api/settings", { data });
    data.delete("password");
    for (const id of credentials) data.delete(id);
    if (generation !== authGeneration) return;
    for (const id of ids) drafts.delete(id);
    if (action === "defaults") {
      clearSession(result.reconnect && !result.restarting ? "disconnected" : "signedOut",
        "Defaults restored. Sign in again with the default password esp32timeserver.", "ok");
      return;
    }
    if (result.restarting === true) {
      clearSession("signedOut", "Restart requested. Sign in again after the device restarts.", "ok");
      return;
    }
    const message = action === "restart" ? "Restart requested. You may need to reconnect to the device." :
      restartField ? "Settings saved. This change will take effect after Apply all proposals and restart." :
        "Settings applied.";
    const refreshed = await loadSettings(message);
    if (generation === authGeneration && action !== "apply") {
      $("retry-settings").hidden = false;
      if (!refreshed) setStatus("notice",
        "The device accepted the request. If the console moved or stopped, use the new management address or serial recovery.", "warn");
    }
  } catch (error) {
    data.delete("password");
    for (const id of credentials) data.delete(id);
    if (generation !== authGeneration || checkExpired(error)) return;
    if (error.statusCode === 409) {
      const refreshed = await loadSettings();
      if (refreshed) setStatus("settings-status", `${error.message} Review your remaining proposals against the refreshed settings before applying again.`, "warn");
    } else {
      if (!error.statusCode) {
        settingsReady = false;
        $("retry-settings").hidden = false;
        setStatus("connection", "Disconnected", "error");
      }
      const uncertainty = error.statusCode ? "" : " The outcome is unknown. Refresh settings before retrying; the device may have moved or restarted.";
      setStatus("settings-status", error.message + uncertainty, "error");
    }
  } finally {
    for (const id of keyFields) data.delete(id);
    if (generation === authGeneration) {
      settingsBusy = false;
      updateActions();
    }
  }
}

async function updateCertificate(action) {
  const certificatePrompts = {
    upload: ["Replace the HTTPS identity?",
      "This closes HTTPS connections and signs you out. Verify the new certificate fingerprint against the physical serial console before signing in again."],
    revert: ["Restore the self-signed identity?",
      "This closes HTTPS connections and signs you out. Verify the new certificate fingerprint against the physical serial console before signing in again."],
    reset: ["Self-signed certificate reset?",
      "Warning: This action replaces ESP32TimeServer's self-signed certificate with a new one. If HTTP access is currently disabled it will be re-enabled. " +
      "When complete, you will be signed out and secured HTTPS access to ESP32TimeServer will be unavailable on this and all other computers until " +
      "its new self-signed certificate is authorized for use on them."]
  };
  if (settingsBusy || !settingsReady || authBusy || view !== "console" ||
    capabilities().certificate !== true || location.protocol !== "https:") return;
  const mode = normalize(snapshot?.certificate?.mode ?? "");
  if ((action === "revert" && mode !== "uploaded") || (action === "reset" && mode !== "selfsigned")) return;
  const upload = action === "upload";
  const chain = $("certificate-chain").files[0];
  const key = $("certificate-key").files[0];
  if (upload && (!chain?.size || chain.size > 4095 || !key?.size || key.size > 767)) {
    setStatus("certificate-status", "Choose a PEM certificate chain (up to 4095 bytes) and private key (up to 767 bytes).", "error");
    return;
  }
  const generation = authGeneration;
  const revision = snapshot.revision;
  // Certificates are created and checked only against the device's GNSS date and time, never the browser's clock.
  const gnssTitle = upload ? "HTTPS certificate not imported" : "Self-signed certificate not reset";
  if (action !== "revert" && lastLive && lastLive.gnssInitiallySynchronized !== true) {
    await confirmAction(gnssTitle, upload ?
      "The HTTPS certificate cannot be imported until a valid GNSS date and time have been established." :
      "The self-signed certificate cannot be reset until a valid GNSS date and time have been established.",
      false, false, "", true);
    return;
  }
  const confirmed = await confirmAction(...certificatePrompts[action], true);
  if (!confirmed || generation !== authGeneration || settingsBusy || !settingsReady || snapshot?.revision !== revision) return;
  if (/[\u0000-\u001f\u007f]/.test(confirmed.password)) {
    confirmed.password = "";
    $("certificate-form").reset();
    setStatus("certificate-status", "The password cannot contain control characters.", "error");
    return;
  }
  const header = `${revision}\n${action}\n${confirmed.password}\n`;
  confirmed.password = "";
  const data = new Blob(upload ? [header, `${chain.size}\n`, chain, key] : [header]);
  $("certificate-form").reset();
  settingsBusy = true;
  updateActions();
  setStatus("certificate-status", action === "reset" ? "Creating a new self-signed certificate…" :
    "Verifying and saving the HTTPS identity…");
  try {
    const result = await request("/api/certificate", { data });
    if (generation !== authGeneration) return;
    if (result.reconnect) {
      clearSession("disconnected", action === "reset" ?
        "Self-signed certificate reset and HTTP access enabled. Verify the new certificate fingerprint against the physical serial console and trust it again before signing in over HTTPS." :
        "HTTPS identity updated. Reconnect and verify the fingerprint against the physical serial console before signing in.", "warn");
      return;
    }
    setStatus("certificate-status", "The selected identity is already active.", "ok");
  } catch (error) {
    if (generation !== authGeneration) return;
    if (error.statusCode === 409) await loadSettings();
    if (generation === authGeneration) {
      const uncertainty = error.statusCode ? "" : " The outcome is unknown. Verify the certificate before retrying.";
      setStatus("certificate-status", error.message + uncertainty, "error");
      if (error.gnssTime) void confirmAction(gnssTitle, error.message, false, false, "", true);
    }
  } finally {
    if (generation === authGeneration) {
      settingsBusy = false;
      updateActions();
    }
  }
}

$("certificate-form").addEventListener("submit", (event) => {
  event.preventDefault();
  updateCertificate("upload");
});
$("certificate-revert").addEventListener("click", () => updateCertificate("revert"));
$("certificate-reset").addEventListener("click", () => updateCertificate("reset"));
$("security-group").addEventListener("toggle", () => {
  if ($("security-group").open) expandedGroups.add(securityGroupKey);
  else expandedGroups.delete(securityGroupKey);
});
$("retry-session").addEventListener("click", connect);
$("retry-settings").addEventListener("click", () => loadSettings());
$("review-changes").addEventListener("click", (event) => {
  event.preventDefault();
  const target = $("commit-title");
  target.scrollIntoView({ block: "start" });
  target.focus({ preventScroll: true });
});
// Restore keeps its explanatory confirmation when unavailable; other blocked actions are disabled.
const commitBlocked = new Map();
const commitTitles = {
  apply: "Apply all proposals?",
  restart: "Apply all proposals and restart?",
  discard: "Cancel all proposed changes?",
  restore: "Restore firmware defaults?"
};

function setCommitBlocked(id, reason) {
  commitBlocked.set(id, reason);
  $(id).disabled = id !== "restore" && !!reason;
  $(id).setAttribute("aria-disabled", String(!!reason));
  if (reason) $(id).title = reason;
  else $(id).removeAttribute("title");
}

async function refuseCommit(title, reason) {
  if (!await confirmAction(title, `${reason} Nothing will be changed.`)) return;
  setStatus("settings-status", reason, "warn");
  $("settings-status").setAttribute("tabindex", "-1");
  $("settings-status").focus();
}

function commitButton(id, run) {
  $(id).addEventListener("click", () => {
    const reason = commitBlocked.get(id);
    if (reason && id === "restore") refuseCommit(commitTitles[id], reason);
    else if (reason) return;
    else run();
  });
}

commitButton("apply-all", () => {
  const restart = proposalsNeedRestart();
  commit(restart ? "restart" : "apply", eligible("all"), "all", commitTitles[restart ? "restart" : "apply"]);
});
commitButton("restore", () => commit("defaults", [], "all", commitTitles.restore));
$("restart").addEventListener("click", () => commit("reboot", [], "all", "Restart the ESP32TimeServer?"));
commitButton("discard", async () => {
  if (!await confirmAction(commitTitles.discard,
    "Return every Proposed value to its Stored value.", false, true)) return;
  if (!snapshot || settingsBusy) return;
  drafts.clear();
  // Rebuilding from the snapshot resets every Proposed control, including key rings, to its Stored value.
  renderSettings();
  updateActions();
  void saveDrafts();
  setStatus("settings-status", "Uncommitted proposals cancelled.", "ok");
  $("settings-status").setAttribute("tabindex", "-1");
  $("settings-status").focus();
});

// Only the tab name is kept, per browser tab, so a refresh returns to it.
const tabStorageKey = "esp32timeserver.activeTab";

function savedTab() {
  try {
    return sessionStorage.getItem(tabStorageKey) === "settings" ? "settings" : "live";
  } catch {
    return "live";
  }
}

function selectTab(name, focus = false) {
  activeTab = name;
  try {
    sessionStorage.setItem(tabStorageKey, name);
  } catch {
    // Storage may be disabled; the tab simply resets to Live Action on refresh.
  }
  if (name !== "settings") void saveDrafts();
  for (const tab of ["settings", "live"]) {
    const selected = name === tab;
    $(`tab-${tab}`).setAttribute("aria-selected", String(selected));
    $(`tab-${tab}`).tabIndex = selected ? 0 : -1;
    $(`${tab}-panel`).hidden = !selected;
  }
  if (focus) $(`tab-${name}`).focus();
  if (name === "live") startPolling();
  else stopPolling();
}

for (const tab of ["settings", "live"]) {
  const button = $(`tab-${tab}`);
  button.addEventListener("click", () => selectTab(tab));
  button.addEventListener("keydown", (event) => {
    const destinations = {
      Home: "settings", End: "live", ArrowLeft: tab === "settings" ? "live" : "settings",
      ArrowRight: tab === "settings" ? "live" : "settings"
    };
    if (!Object.hasOwn(destinations, event.key)) return;
    event.preventDefault();
    selectTab(destinations[event.key], true);
  });
}

function renderTable(section, title, headers, entries, empty, showTitle = true) {
  if (!section.firstElementChild) {
    const wrapper = make("div", undefined, "table-wrap");
    wrapper.tabIndex = 0;
    wrapper.setAttribute("role", "region");
    wrapper.setAttribute("aria-label", title);
    const table = make("table");
    table.setAttribute("aria-label", title);
    const header = table.createTHead().insertRow();
    for (const label of headers) {
      const cell = make("th", label);
      cell.scope = "col";
      header.append(cell);
    }
    table.createTBody();
    wrapper.append(table);
    const heading = make("h4", title);
    heading.hidden = !showTitle;
    section.append(heading, make("p", empty), wrapper);
  }
  const [, message, wrapper] = section.children;
  const scrollLeft = wrapper.scrollLeft;
  message.hidden = entries.length !== 0;
  wrapper.hidden = entries.length === 0;
  const body = wrapper.firstElementChild.tBodies[0];
  const fragment = document.createDocumentFragment();
  for (const entry of entries) {
    const row = make("tr");
    for (const value of entry) {
      if (value instanceof Node) {
        const cell = make("td");
        cell.append(value);
        row.append(cell);
      } else {
        row.append(make("td", value));
      }
    }
    fragment.append(row);
  }
  body.replaceChildren(fragment);
  if (entries.length && wrapper.scrollLeft !== scrollLeft) wrapper.scrollLeft = scrollLeft;
}

function renderService(id, name, enabled, readings) {
  const content = $(`${id}-readings`);
  if (enabled === true && readings.childElementCount) content.replaceChildren(readings);
  else if (enabled === true) content.replaceChildren();
  else content.replaceChildren(make("p", enabled === false ? `${name} is disabled.` : "Service state unavailable."));
}

function seconds(value) {
  return Number.isFinite(value) && value >= 0 ? `${value} s` : unavailable;
}

function serviceTiming(list, state, remaining) {
  if (typeof state === "string" && state) {
    addReading(list, "Service state", state).dataset.currentLabel = "Service state";
  }
  if (Number.isFinite(remaining)) {
    addReading(list, "Holdover remaining", seconds(remaining)).dataset.currentLabel = "Holdover remaining";
  }
}

function markLiveFreshness(current) {
  if (!lastLive) return;
  const synchronized = lastLive.synchronized;
  const syncLabel = synchronized ? "Synchronized" : "Not synchronized";
  setStatus("sync", current ? syncLabel : `Last known: ${synchronized ? "synchronized" : "not synchronized"}`,
    current && synchronized ? "ok" : "warn");
  for (const label of $("live-readings").querySelectorAll("[data-current-label]")) {
    const text = label.dataset.currentLabel + (current ? "" : " (last known)");
    if (label.textContent !== text) label.textContent = text;
  }
}

function renderDeviceTime(data) {
  const clock = $("date-time");
  $("clock-title-text").textContent = data.showDateBeforeTime === false ? "Device time and date" : "Device date and time";
  clock.textContent = data.gnssInitiallySynchronized ? data.dateTime : "Date and time not yet synchronized";
  clock.dataset.timeUnsynchronized = String(!data.gnssInitiallySynchronized);
  let state = "locked";
  if (!data.gnssInitiallySynchronized) state = "free-run";
  else if (!data.ppsInitiallyDisciplined) state = "disciplining";
  else if ((data.ntpEnabled && data.ntpState === "Free-run / withdrawn") ||
    (data.ptpL2Enabled && data.ptpL2State === "Free-run / withdrawn") ||
    (data.ptpL3Enabled && data.ptpL3State === "Free-run / withdrawn")) state = "free-run";
  else if ((data.ntpEnabled && data.ntpState === "Holdover") ||
    (data.ptpL2Enabled && data.ptpL2State === "Holdover")) state = "holdover";
  clock.dataset.timeState = state;
}

function constellationName(id) {
  return gnssConstellations.get(id) || `Other (${id})`;
}

function satelliteSignalRating(cno) {
  return Number.isSafeInteger(cno) && cno > 0
    ? signalRatings.find((rating) => cno >= rating.minimum)
    : undefined;
}

function satelliteKey(satellite) {
  return `${satellite.constellation}:${satellite.id}`;
}

function normalizeSatelliteRecords(satellites) {
  const seen = new Set();
  return satellites.filter((satellite) => satellite && typeof satellite === "object" &&
    Number.isSafeInteger(satellite.constellation) && satellite.constellation >= 0 && satellite.constellation <= 255 &&
    Number.isSafeInteger(satellite.id) && satellite.id >= 0 && satellite.id <= 65535)
    .map((satellite) => {
      const key = satelliteKey(satellite);
      if (seen.has(key)) return undefined;
      seen.add(key);
      return {
        constellation: satellite.constellation,
        id: satellite.id,
        cno: Number.isSafeInteger(satellite.cno) && satellite.cno > 0 && satellite.cno <= 255 ? satellite.cno : undefined,
        elevation: Number.isSafeInteger(satellite.elevation) && satellite.elevation >= -90 && satellite.elevation <= 90
          ? satellite.elevation : undefined,
        azimuth: Number.isSafeInteger(satellite.azimuth) && satellite.azimuth >= 0 && satellite.azimuth <= 360
          ? satellite.azimuth % 360 : undefined
      };
    }).filter(Boolean)
    .sort((left, right) => (right.cno ?? -1) - (left.cno ?? -1) ||
      Number(right.cno !== undefined) - Number(left.cno !== undefined) ||
      left.constellation - right.constellation || left.id - right.id);
}

function renderSatelliteSignal(cno) {
  const content = make("span", undefined, "satellite-signal");
  const rating = satelliteSignalRating(cno);
  const bars = svgElement("svg", {
    class: `signal-bars${rating ? ` quality-${rating.key}` : ""}`,
    viewBox: "0 0 34 20", role: "img",
    "aria-label": rating ? `Signal ${rating.name}, ${cno} dB-Hz` : "Signal unavailable"
  });
  bars.append(svgElement("title", {}, rating ? `Signal ${rating.name}` : "Signal unavailable"));
  const heights = [4, 7, 10, 13, 16];
  for (let index = 0; index < heights.length; index += 1) {
    const bar = svgElement("rect", { x: 2 + index * 6, y: 18 - heights[index], width: 4, height: heights[index], rx: 1 });
    if (rating && index < rating.bars) bar.setAttribute("class", "active");
    bars.append(bar);
  }
  content.append(bars, make("span", rating ? `${cno} dB-Hz` : "Signal unavailable"));
  return content;
}

function renderSatelliteTable(satellites) {
  const rows = $("satellite-rows");
  const focusKey = rows.contains(document.activeElement) ? document.activeElement.dataset.satelliteRow : undefined;
  const selectedKey = selectedSatellite && satelliteKey(selectedSatellite);
  const fragment = document.createDocumentFragment();
  let focusedRow;
  for (const satellite of satellites) {
    const key = satelliteKey(satellite);
    const row = make("tr", undefined, "satellite-row");
    row.dataset.satelliteRow = key;
    row.tabIndex = 0;
    row.title = "Inspect this satellite";
    if (key === selectedKey) row.classList.add("satellite-row-selected");
    if (key === focusKey) focusedRow = row;
    const signal = make("td");
    signal.append(renderSatelliteSignal(satellite.cno));
    row.append(make("td", constellationName(satellite.constellation)), make("td", String(satellite.id)), signal);
    fragment.append(row);
  }
  rows.replaceChildren(fragment);
  focusedRow?.focus({ preventScroll: true });
}

function markSelectedSatelliteRow(key) {
  for (const row of $("satellite-rows").querySelectorAll("tr")) {
    const selected = row.dataset.satelliteRow === key;
    if (row.classList.contains("satellite-row-selected") !== selected) row.classList.toggle("satellite-row-selected", selected);
  }
}

function compareSatelliteOptions(a, b) {
  return constellationName(a.constellation).localeCompare(constellationName(b.constellation), "en") ||
    a.constellation - b.constellation || a.id - b.id;
}

function svgElement(name, attributes = {}, text) {
  const element = document.createElementNS(svgNamespace, name);
  for (const [key, value] of Object.entries(attributes)) element.setAttribute(key, value);
  if (text !== undefined) element.textContent = text;
  return element;
}

function syncSatelliteOptions(satellites) {
  const select = $("satellite-select");
  const entries = new Map(satellites.map((satellite) => [satelliteKey(satellite), satellite]));
  if (!selectedSatellite) selectedSatellite = satellites[0];
  if (selectedSatellite) entries.set(satelliteKey(selectedSatellite), selectedSatellite);
  for (const [key, { option }] of satelliteOptions) {
    if (!entries.has(key)) {
      option.remove();
      satelliteOptions.delete(key);
    }
  }
  // Sort by constellation name, then satellite number, independent of signal strength so updates do not
  // disturb the native control.
  const ordered = [...entries.values()].sort(compareSatelliteOptions);
  ordered.forEach((satellite, index) => {
    const key = satelliteKey(satellite);
    if (satelliteOptions.has(key)) return;
    const option = make("option", `${constellationName(satellite.constellation)} ${satellite.id}`);
    option.value = key;
    select.insertBefore(option, select.options[index + 1] || null);
    satelliteOptions.set(key, { option, satellite });
  });
  const hasOptions = entries.size > 0;
  if (select.options[0].hidden !== hasOptions) select.options[0].hidden = hasOptions;
  if (select.disabled !== !hasOptions) select.disabled = !hasOptions;
  const key = selectedSatellite ? satelliteKey(selectedSatellite) : "";
  if (select.value !== key) select.value = key;
}

function satelliteHasSkyPosition(satellite) {
  return satellite.elevation !== undefined && satellite.elevation >= 0 && satellite.azimuth !== undefined;
}

function satelliteDomeGlyph(constellation) {
  return svgElement("use", {
    href: `#sky-shape-${["circle", "diamond", "square", "triangle"][constellation % 4]}`,
    class: `sky-glyph constellation-${constellation}`
  });
}

function renderSatelliteLegend(satellites) {
  const constellations = [...new Set(satellites.map((satellite) => satellite.constellation))].sort((a, b) => a - b);
  const key = constellations.join(",");
  if (key === satelliteLegendKey) return;
  satelliteLegendKey = key;
  $("satellite-legend").hidden = !constellations.length;
  $("satellite-legend-items").replaceChildren(...constellations.map((id) => {
    const item = make("li");
    const icon = svgElement("svg", { viewBox: "-10 -10 20 20", "aria-hidden": "true" });
    icon.append(satelliteDomeGlyph(id));
    item.append(icon, make("span", constellationName(id)));
    return item;
  }));
}

function satelliteRadians(degrees) {
  return degrees * Math.PI / 180;
}

function approximateSatelliteDistance(satellite) {
  if (satellite?.elevation === undefined || satellite.elevation < 0) return unavailable;
  const altitudes = {
    0: [20200], 1: [35786], 2: [23222], 3: [21500, 35786],
    5: [35786], 6: [19100], 7: [35786]
  }[satellite.constellation];
  if (!altitudes) return unavailable;
  // Intersect the sightline with a spherical orbit at each nominal altitude.
  const earthRadius = 6371;
  const kmPerMile = 1.609344;
  const vertical = earthRadius * Math.sin(satelliteRadians(satellite.elevation));
  const distances = altitudes.map((altitude) => {
    const km = Math.sqrt(altitude * (2 * earthRadius + altitude) + vertical ** 2) - vertical;
    const distance = satelliteDistanceMiles ? km / kmPerMile : km;
    return (Math.round(distance / 100) * 100).toLocaleString("en-US");
  });
  return `${distances.join("–")} ${satelliteDistanceMiles ? "miles" : "km"}`;
}

function satelliteDomeXY({ x, y }) {
  return `${x.toFixed(1)} ${y.toFixed(1)}`;
}

function satelliteDomeCurves(project, start, end, step) {
  const paths = { near: "", far: "" };
  let previous;
  for (let angle = start; angle <= end; angle += step) {
    const point = project(angle);
    const side = point.depth < 0 ? "far" : "near";
    if (!previous) paths[side] += `M${satelliteDomeXY(point)}`;
    else if ((previous.depth < 0) !== (point.depth < 0)) {
      const fraction = previous.depth / (previous.depth - point.depth);
      const cross = satelliteDomeXY({ x: previous.x + fraction * (point.x - previous.x),
        y: previous.y + fraction * (point.y - previous.y) });
      paths[side === "far" ? "near" : "far"] += `L${cross}`;
      paths[side] += `M${cross}L${satelliteDomeXY(point)}`;
    } else paths[side] += `L${satelliteDomeXY(point)}`;
    previous = point;
  }
  return paths;
}

function drawSatelliteDomeGrid() {
  const orbit = $("satellite-orbit");
  const tilt = $("satellite-tilt");
  for (const input of [orbit, tilt]) {
    $(`${input.id}-value`).value = `${input.value}°`;
    input.setAttribute("aria-valuetext", `${input.value} degrees`);
  }
  const bearing = Number(orbit.value);
  const sinTilt = Math.sin(satelliteRadians(Number(tilt.value)));
  const cosTilt = Math.cos(satelliteRadians(Number(tilt.value)));
  // Leave space for the zenith label even at the steepest tilt.
  const radius = Math.min(195, 343 / (1 + sinTilt));
  const radiusY = radius * sinTilt;
  const cx = 320, cy = Math.min(276, 390 - radiusY);
  // The camera rotates about the receiver; depth separates the front and back of the dome.
  const project = (azimuth, elevation, length = 1) => {
    const az = satelliteRadians(azimuth - bearing), el = satelliteRadians(elevation);
    const horizontal = length * Math.cos(el);
    const near = horizontal * Math.cos(az), up = length * Math.sin(el);
    return {
      x: cx - radius * horizontal * Math.sin(az),
      y: cy + radius * (near * sinTilt - up * cosTilt),
      depth: near * cosTilt + up * sinTilt
    };
  };
  const path = (d, className) => svgElement("path", { d, class: className });
  const text = (x, y, label, anchor = "middle") =>
    svgElement("text", { x, y, "text-anchor": anchor, class: "sky-label" }, label);
  const upper = `M${cx - radius} ${cy}a${radius} ${radius} 0 0 1 ${2 * radius} 0`;
  const horizon = satelliteDomeCurves((azimuth) => project(azimuth, 0), 0, 360, 5);
  const curves = [15, 30, 45, 60, 75].map((elevation) =>
    satelliteDomeCurves((azimuth) => project(azimuth, elevation), 0, 360, 6));
  const ground = [];
  for (let azimuth = 0; azimuth < 360; azimuth += 45) {
    curves.push(satelliteDomeCurves((elevation) => project(azimuth, elevation), 0, 90, 5));
    ground.push(`M${cx} ${cy}L${satelliteDomeXY(project(azimuth, 0))}`);
  }
  const zenith = project(0, 90);
  const domeTop = cy - radius;
  const nodes = [
    path(`${upper}a${radius} ${radiusY} 0 0 1 ${-2 * radius} 0Z`, "sky-dome-fill"),
    svgElement("ellipse", { cx, cy, rx: radius, ry: radiusY, class: "sky-horizon-fill" }),
    path(curves.map(({ far }) => far).join(""), "sky-grid sky-far"),
    path(ground.join(""), "sky-ground"),
    path(curves.map(({ near }) => near).join(""), "sky-grid"),
    path(upper, "sky-outline"),
    path(horizon.far, "sky-rim sky-far"),
    path(horizon.near, "sky-rim"),
    svgElement("circle", { cx, cy, r: 4.5, class: "sky-landmark" }),
    svgElement("circle", { cx: zenith.x, cy: zenith.y, r: 4.5, class: "sky-landmark" }),
    path(`M${satelliteDomeXY(zenith)}V${domeTop - 5}`, "sky-grid sky-far"),
    path(`M88 372h26L${satelliteDomeXY(project(bearing + 75, 0))}`, "sky-outline")
  ];
  const labels = [
    text(zenith.x, domeTop - 14, "90° Zenith"),
    text(16, 400, "0° Horizon", "start")
  ];
  for (const [azimuth, label] of [[0, "N"], [90, "E"], [180, "S"], [270, "W"]]) {
    const point = project(azimuth, 0);
    const edge = project(azimuth, 0, 1.13);
    nodes.push(path(`M${satelliteDomeXY(point)}L${satelliteDomeXY(edge)}`, "sky-outline"));
    labels.push(text(edge.x, edge.y + (point.y < cy ? -7 : 12), label));
  }
  $("satellite-plot-grid").replaceChildren(...nodes);
  $("satellite-plot-labels").replaceChildren(...labels);
  satelliteDomeProjection = project;
}

function drawSatelliteDomeMarkers(plotted) {
  if (!satelliteDomeProjection) drawSatelliteDomeGrid();
  const project = satelliteDomeProjection;
  const key = selectedSatellite && satelliteKey(selectedSatellite);
  const guide = $("satellite-plot-guide");
  const markers = $("satellite-plot-markers");
  const focusKey = document.activeElement?.getAttribute("data-satellite-key");
  const nodes = document.createDocumentFragment();
  let focusedMarker;
  let selectedMarker;
  for (const satellite of plotted) {
    const markerKey = satelliteKey(satellite);
    const selected = markerKey === key;
    const point = project(satellite.azimuth, satellite.elevation);
    const name = `${constellationName(satellite.constellation)} ${satellite.id}`;
    const marker = svgElement("g", {
      class: `sky-point${selected ? " sky-selected" : ""}`,
      "data-satellite-key": markerKey,
      role: "button", tabindex: 0, "aria-label": name, "aria-pressed": selected,
      transform: `translate(${satelliteDomeXY(point)})`
    });
    if (markerKey === focusKey) focusedMarker = marker;
    marker.append(svgElement("title", {}, name));
    if (selected) marker.append(svgElement("circle", { class: "sky-halo", r: 11 }));
    marker.append(satelliteDomeGlyph(satellite.constellation));
    if (selected) {
      const foot = project(satellite.azimuth, 0, Math.cos(satelliteRadians(satellite.elevation)));
      const [line, dot] = guide.children;
      for (const [attribute, value] of Object.entries({ x1: point.x, y1: point.y, x2: foot.x, y2: foot.y })) {
        line.setAttribute(attribute, value.toFixed(1));
      }
      dot.setAttribute("cx", foot.x.toFixed(1));
      dot.setAttribute("cy", foot.y.toFixed(1));
      selectedMarker = marker;
    } else nodes.append(marker);
  }
  if (selectedMarker) nodes.append(selectedMarker);
  guide.toggleAttribute("hidden", !selectedMarker);
  markers.replaceChildren(nodes);
  if (focusKey) (focusedMarker ?? $("satellite-select")).focus({ preventScroll: true });
}

function renderSatelliteDistance(selected) {
  const text = approximateSatelliteDistance(selected);
  const distance = $("satellite-distance");
  if (distance.textContent !== text) distance.textContent = text;
}

function renderSatelliteSkyChart(snapshot) {
  const satellites = snapshot?.satellites ?? [];
  if (snapshot) syncSatelliteOptions(satellites);
  const key = selectedSatellite && satelliteKey(selectedSatellite);
  const selected = key && satellites.find((satellite) => satelliteKey(satellite) === key);
  let status = "";
  if (selected) {
    if (selected.azimuth === undefined || selected.elevation === undefined) status = "Sky position unavailable.";
    else if (selected.elevation < 0) status = "Below the horizon.";
  } else if (key) {
    if (!snapshot) status = "Satellite report unavailable.";
    else status = snapshot.truncated ? "Not included in this report" : "No longer in view";
  }
  $("satellite-azimuth").textContent = selected?.azimuth === undefined ? unavailable : `${selected.azimuth}°`;
  $("satellite-elevation").textContent = selected?.elevation === undefined ? unavailable : `${selected.elevation}°`;
  renderSatelliteDistance(selected);
  const signal = $("satellite-inspector-signal");
  const cno = selected?.cno ?? "";
  if (signal.dataset.cno !== String(cno)) {
    signal.dataset.cno = String(cno);
    signal.replaceChildren(renderSatelliteSignal(selected?.cno));
  }
  setStatus("satellite-selection-status", status);
  const plotted = satellites.filter(satelliteHasSkyPosition);
  $("satellite-position-state").hidden = plotted.length > 0;
  renderSatelliteLegend(satellites);
  markSelectedSatelliteRow(key);
  drawSatelliteDomeMarkers(plotted);
}

function initializeSatelliteSkyChart() {
  const orbit = $("satellite-orbit");
  const tilt = $("satellite-tilt");
  const drawView = () => {
    drawSatelliteDomeGrid();
    drawSatelliteDomeMarkers(displayedSatelliteSnapshot?.satellites.filter(satelliteHasSkyPosition) ?? []);
  };
  orbit.addEventListener("input", drawView);
  tilt.addEventListener("input", drawView);
  $("satellite-view-reset").addEventListener("click", () => {
    orbit.value = orbit.defaultValue;
    tilt.value = tilt.defaultValue;
    drawView();
  });
  const select = $("satellite-select");
  const inspect = (key) => {
    const entry = satelliteOptions.get(key);
    if (!entry) return;
    selectedSatellite = entry.satellite;
    renderSatelliteSkyChart(displayedSatelliteSnapshot);
  };
  select.addEventListener("change", () => inspect(select.value));
  const markers = $("satellite-plot-markers");
  const inspectMarker = (event) => {
    const marker = event.target.closest("[data-satellite-key]");
    if (marker) inspect(marker.getAttribute("data-satellite-key"));
  };
  markers.addEventListener("click", inspectMarker);
  markers.addEventListener("keydown", (event) => {
    if (event.key !== "Enter" && event.key !== " ") return;
    event.preventDefault();
    inspectMarker(event);
  });
  const rows = $("satellite-rows");
  const inspectRow = (event) => {
    const row = event.target.closest("[data-satellite-row]");
    if (row) inspect(row.dataset.satelliteRow);
  };
  rows.addEventListener("click", inspectRow);
  rows.addEventListener("keydown", (event) => {
    if (event.key !== "Enter" && event.key !== " ") return;
    event.preventDefault();
    inspectRow(event);
  });
  renderSatelliteSkyChart();
}

function satelliteAgeAllowed() {
  return view === "console" && activeTab === "live" && !document.hidden;
}

function renderSatelliteAge() {
  if (!displayedSatelliteSnapshot) return;
  const ageUs = Math.max(0, satelliteAgeBaseUs + (performance.now() - satelliteAgeBaseAt) * 1000);
  const stale = ageUs >= satelliteStaleAfterUs;
  const count = displayedSatelliteSnapshot.satellites.length;
  const countLabel = displayedSatelliteSnapshot.truncated ? "shown (report limited)" : "reported";
  $("satellite-summary").textContent = `${stale ? "Last known: " : ""}${count} ${count === 1 ? "satellite" : "satellites"} ${countLabel}`;
  setStatus("satellite-state", stale ? "Last known satellite report is stale." :
    count === 0 ? "No satellites reported in this snapshot." : "");
}

function scheduleSatelliteAgeUpdate() {
  clearTimeout(satelliteAgeTimer);
  satelliteAgeTimer = undefined;
  if (!displayedSatelliteSnapshot || !satelliteAgeAllowed()) return;
  satelliteAgeTimer = setTimeout(() => {
    satelliteAgeTimer = undefined;
    renderSatelliteAge();
    scheduleSatelliteAgeUpdate();
  }, 1000);
}

function renderSatelliteDetails(data) {
  const details = data.satelliteDetails;
  const available = details?.available === true;
  if (!available || details.reported !== true || !Number.isSafeInteger(details.generation) ||
    details.generation < 1 || !Number.isSafeInteger(details.ageUs) || details.ageUs < 0 ||
    !Array.isArray(details.satellites)) {
    if (displayedSatelliteSnapshot) renderSatelliteSkyChart();
    displayedSatelliteSnapshot = undefined;
    satelliteRefreshCount = 0;
    clearTimeout(satelliteAgeTimer);
    satelliteAgeTimer = undefined;
    $("satellite-rows").replaceChildren();
    $("satellites").textContent = Number.isSafeInteger(data.satellites) && data.satellites >= 0 ? data.satellites : unavailable;
    const message = available ? "Waiting for the first satellite report." : "Satellite details unavailable on this device.";
    $("satellite-summary").textContent = message;
    setStatus("satellite-state", message);
    return;
  }

  const incoming = {
    generation: details.generation,
    truncated: details.truncated === true,
    satellites: normalizeSatelliteRecords(details.satellites)
  };
  let changed = false;
  if (!displayedSatelliteSnapshot) {
    changed = true;
  } else {
    satelliteRefreshCount += 1;
    changed = incoming.generation !== displayedSatelliteSnapshot.generation &&
      satelliteRefreshCount % webUISatellitesUpdateFrequency === 0;
  }
  if (changed) {
    displayedSatelliteSnapshot = incoming;
    satelliteAgeBaseUs = details.ageUs;
    satelliteAgeBaseAt = performance.now();
    renderSatelliteTable(incoming.satellites);
    renderSatelliteSkyChart(incoming);
  } else if (incoming.generation === displayedSatelliteSnapshot.generation) {
    satelliteAgeBaseUs = details.ageUs;
    satelliteAgeBaseAt = performance.now();
  }
  const { satellites, truncated } = displayedSatelliteSnapshot;
  $("satellites").textContent = truncated ? `At least ${satellites.length}` : satellites.length;
  // The unit of distance is a live setting, so apply it on every poll rather than only on new reports.
  const key = selectedSatellite && satelliteKey(selectedSatellite);
  renderSatelliteDistance(key && satellites.find((satellite) => satelliteKey(satellite) === key));
  renderSatelliteAge();
  scheduleSatelliteAgeUpdate();
}

function renderLive(data) {
  renderDeviceTime(data);
  $("pps-state").textContent = scalar(data.ppsState);
  $("sample").textContent = uptime(data.sampleUs);
  renderSatelliteDetails(data);
  const ntp = make("dl");
  addReading(ntp, "Requests per second", Number.isFinite(data.ntpRate) && data.ntpRate >= 0 ? data.ntpRate : unavailable);
  serviceTiming(ntp, data.ntpState, data.ntpHoldoverRemainingSeconds);
  renderService("ntp", "NTP", data.ntpEnabled, ntp);
  const requests = $("ntp-activity");
  const healthTests = $("ntp-health-tests");
  requests.hidden = data.ntpEnabled !== true || !Array.isArray(data.ntpRequests);
  healthTests.hidden = requests.hidden || typeof data.ntpIncludesHealthTests !== "boolean";
  if (!requests.hidden) {
    const entries = data.ntpRequests.slice(0, 50)
      .map((entry) => typeof entry === "string" ? { address: entry } : entry)
      .filter((entry) => entry && typeof entry === "object");
    if (entries.every((entry) => Number.isFinite(entry.sampleUs))) entries.sort((a, b) => b.sampleUs - a.sampleUs);
    renderTable(requests, "Recent requests", ["Source IP", "Local date and time", "Stratum"], entries.slice(0, ntpLimit).map((entry) =>
      [scalar(entry.address ?? entry.ip), scalar(entry.dateTime), scalar(entry.stratum)]), "No recent requests.");
  }

  function ptp(layer3) {
    const enabled = layer3 ? data.ptpL3Enabled : data.ptpL2Enabled;
    const prefix = layer3 ? "ptpL3" : "ptpL2";
    const name = layer3 ? "PTP L3 UDP Multicast" : "PTP L2";
    const readings = make("dl");
    serviceTiming(readings, data[`${prefix}State`], data[`${prefix}HoldoverRemainingSeconds`]);
    renderService(prefix, name, enabled, readings);
    const activity = $(`${prefix}-activity`);
    const followers = data[`${prefix}Followers`];
    if (enabled !== true) {
      activity.hidden = true;
      return;
    }
    if (!Array.isArray(followers)) {
      if (!activity.hidden && activity.firstElementChild) {
        activity.firstElementChild.textContent = `${name} followers (last known)`;
      }
      return;
    }
    activity.hidden = false;
    const title = `Current ${name} followers`;
    const headers = layer3 ? ["Family", "Source IP", "MAC", "Port identity", "Last seen"] : ["MAC", "Port identity", "Last seen"];
    const entries = followers.slice(0, 60).filter((entry) => entry && typeof entry === "object").map((entry) => {
      let lastSeen = entry.ageSeconds === 0 || entry.ageSeconds === 1 ? "<=1 s" : seconds(entry.ageSeconds);
      const percent = entry.agePercentOfTimeout;
      if (lastSeen !== unavailable && Number.isInteger(percent) && percent >= 0 && percent < 100) {
        lastSeen = make("span", lastSeen);
        lastSeen.dataset.followerAge = percent >= 80 ? "error" : percent >= 50 ? "warn" : "recent";
      }
      const common = [scalar(entry.mac), scalar(entry.portIdentity), lastSeen];
      const ip = scalar(entry.address ?? entry.ip);
      return layer3 ? [scalar(entry.family), ip === unavailable ? "IP unavailable" : ip, ...common] : common;
    });
    renderTable(activity, title, headers, entries, "No current followers.");
    if (activity.firstElementChild.textContent !== title) activity.firstElementChild.textContent = title;
  }

  ptp(false);
  ptp(true);
  const mqtt = make("dl");
  if (typeof data.mqttState === "string" && data.mqttState) addReading(mqtt, "State", data.mqttState);
  addReading(mqtt, "Messages queued", Number.isSafeInteger(data.mqttQueued) && data.mqttQueued >= 0 ? data.mqttQueued : unavailable);
  const next = Object.hasOwn(data, "nextPublicationSeconds") ? data.nextPublicationSeconds : data.mqtt?.nextPublicationSeconds;
  addReading(mqtt, "Next publication", next === null ? "Not scheduled" : seconds(next));
  renderService("mqtt", "MQTT", data.mqttEnabled, mqtt);
  $("history").hidden = !Array.isArray(data.history);
  if (!$("history").hidden) {
    const history = data.history.slice(0, historyLimit).filter((entry) => entry && typeof entry === "object");
    renderTable($("history-data"), "Recent history",
      [data.showDateBeforeTime === false ? "Time and date" : "Date and time", "Synchronized", "NTP requests",
        "PTP L2 followers", "PTP L3 UDP Multicast followers", "GNSS satellites"],
      history.map((entry) => [scalar(entry.dateTime),
        typeof entry.synchronized === "boolean" ? (entry.synchronized ? "Synchronized" : "Not synchronized") : unavailable,
        scalar(entry.ntpRequests), scalar(entry.ptpL2Followers), scalar(entry.ptpL3Followers), scalar(entry.satellites)]),
      "No history since boot.", false);
  }
  $("live-readings").hidden = false;
}

function pollingAllowed() {
  return view === "console" && activeTab === "live" && !document.hidden && !livePaused;
}

function stopPolling() {
  clearTimeout(pollTimer);
  clearTimeout(staleTimer);
  clearTimeout(satelliteAgeTimer);
  pollTimer = staleTimer = satelliteAgeTimer = undefined;
  const previous = liveRequest;
  liveRequest = undefined;
  previous?.abort();
}

function clearLive() {
  lastLive = undefined;
  lastSampleAt = 0;
  satelliteAgeBaseUs = 0;
  satelliteAgeBaseAt = 0;
  livePaused = false;
  $("live-readings").hidden = true;
  $("retry-live").hidden = true;
  $("history").hidden = true;
  for (const id of ["ntp-readings", "ntp-activity", "ptpL2-readings", "ptpL2-activity",
    "ptpL3-readings", "ptpL3-activity", "mqtt-readings", "history-data"]) $(id).replaceChildren();
  selectedSatellite = undefined;
  syncSatelliteOptions([]);
  renderSatelliteDetails({});
  setStatus("satellite-selection-status", "");
  $("pps-label").textContent = "PPS state";
  $("ntp-health-tests").textContent = "";
  for (const id of ["sync", "date-time", "pps-state", "satellites", "sample"]) $(id).textContent = "";
  setStatus("live-status", "Awaiting sample");
  setStatus("live-message", "");
}

function staleStatus(message) {
  markLiveFreshness(false);
  setStatus("live-status", "Stale sample", "warn");
  setStatus("live-message", `${message} The readings below are not current.`, "warn");
}

function startPolling() {
  if (!pollingAllowed() || liveRequest || pollTimer) return;
  if (lastLive) staleStatus("Checking for a new sample.");
  else setStatus("live-status", "Awaiting sample");
  void pollLive();
}

async function pollLive() {
  pollTimer = undefined;
  if (!pollingAllowed() || liveRequest) return;
  const controller = new AbortController();
  liveRequest = controller;
  try {
    const data = await request("/api/live", { controller });
    if (liveRequest !== controller || !pollingAllowed()) return;
    if (!Number.isFinite(data?.sampleUs) || typeof data.synchronized !== "boolean" ||
      typeof data.dateTime !== "string" || typeof data.ppsState !== "string") {
      throw new ApiError("The device did not return a valid live sample.");
    }
    const now = performance.now();
    if (!lastLive || data.sampleUs !== lastLive.sampleUs) lastSampleAt = now;
    lastLive = data;
    renderLive(data);
    setStatus("connection", "Connected", "ok");
    clearTimeout(staleTimer);
    const untilStale = (refreshMs * 2 + 1000) - (now - lastSampleAt);
    if (data.stale === true || untilStale <= 0) staleStatus("The device has not provided a current sample.");
    else {
      markLiveFreshness(true);
      setStatus("live-status", "Receiving samples", "ok");
      setStatus("live-message", "");
      staleTimer = setTimeout(() => staleStatus("Waiting for a new device sample."), untilStale);
    }
  } catch (error) {
    if (liveRequest !== controller || checkExpired(error)) return;
    if (error.statusCode === 403) {
      livePaused = true;
      setStatus("live-status", "Access denied", "error");
    } else if (error.statusCode === 429 || error.statusCode === 503) {
      if (lastLive) staleStatus("The device is busy.");
      else setStatus("live-message", "The device is busy. Waiting to retry.", "warn");
      return;
    } else {
      livePaused = true;
      setStatus("live-status", "Disconnected", "error");
      if (!error.statusCode) setStatus("connection", "Disconnected", "error");
    }
    clearTimeout(staleTimer);
    markLiveFreshness(false);
    setStatus("live-message", lastLive ? `${error.message} Showing the last received sample.` : error.message, "error");
    $("retry-live").hidden = false;
  } finally {
    if (liveRequest === controller) {
      liveRequest = undefined;
      if (pollingAllowed()) pollTimer = setTimeout(pollLive, refreshMs);
    }
  }
}

function resumeLive() {
  livePaused = false;
  $("retry-live").hidden = true;
  setStatus("live-message", "");
  startPolling();
}

$("retry-live").addEventListener("click", resumeLive);
initializeSatelliteSkyChart();
document.addEventListener("visibilitychange", () => {
  if (document.hidden) {
    void saveDrafts(true);
    stopPolling();
  }
  else startPolling();
});
window.addEventListener("offline", () => {
  stopPolling();
  livePaused = true;
  markLiveFreshness(false);
  setStatus("connection", "Disconnected", "error");
  setStatus("live-status", "Disconnected", "error");
  setStatus("live-message", lastLive ? "Network unavailable. Showing the last received sample." : "Network unavailable.", "error");
  $("retry-live").hidden = false;
});
window.addEventListener("online", () => {
  if (view === "console" && activeTab === "live") resumeLive();
});
window.addEventListener("beforeunload", (event) => {
  // Saved proposals survive closing the page; warn only while the latest edits are not yet on the device.
  if (!draftsAtRisk()) return;
  void saveDrafts(true);
  event.preventDefault();
  event.returnValue = "";
});
window.addEventListener("pagehide", (event) => {
  void saveDrafts(true);
  maskKeys();
  stopPolling();
  if (event.persisted) clearSession("disconnected");
});
window.addEventListener("pageshow", (event) => {
  if (event.persisted) void connect();
});
for (const event of ["pointerdown", "keydown", "input", "wheel"])
  document.addEventListener(event, noteActivity, { passive: true });

$("http-warning").hidden = location.protocol !== "http:";
void connect();

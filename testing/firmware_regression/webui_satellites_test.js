"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const app = fs.readFileSync(path.join(__dirname, "..", "..", "main", "custom", "webui", "app.js"), "utf8");
const html = fs.readFileSync(path.join(__dirname, "..", "..", "main", "custom", "webui", "index.html"), "utf8");

function sourceFunction(signature) {
  const start = app.indexOf(signature);
  assert.ok(start >= 0, `Missing production function: ${signature}`);
  const indent = app.slice(app.lastIndexOf("\n", start) + 1, start);
  const end = `\n${indent}}\n`;
  const finish = app.indexOf(end, start);
  assert.ok(finish >= 0, `Unterminated production function: ${signature}`);
  return app.slice(start, finish + end.length);
}

class Element {
  constructor(tag) {
    this.tag = tag;
    this.children = [];
    this.attributes = {};
    this.dataset = {};
    this.textContent = "";
    this.listeners = {};
    Object.defineProperty(this, "classes", { value: new Set() });
  }
  get classList() {
    const classes = this.classes;
    return {
      add: (name) => classes.add(name),
      contains: (name) => classes.has(name),
      toggle: (name, force) => (force ?? !classes.has(name)) ? classes.add(name) : classes.delete(name)
    };
  }
  contains(node) {
    for (let current = node; current; current = current.parent) if (current === this) return true;
    return false;
  }
  focus() { context.document.activeElement = this; }
  querySelectorAll(tag) {
    return this.children.flatMap((child) => [...(child.tag === tag ? [child] : []), ...child.querySelectorAll(tag)]);
  }
  append(...children) {
    for (const child of children) this.insertBefore(child, null);
  }
  insertBefore(child, next) {
    this.children.splice(next === null ? this.children.length : this.children.indexOf(next), 0, child);
    Object.defineProperty(child, "parent", { value: this, configurable: true });
  }
  remove() { this.parent.children.splice(this.parent.children.indexOf(this), 1); }
  replaceChildren(...children) { this.children = []; this.append(...children); }
  setAttribute(name, value) { this.attributes[name] = String(value); }
  getAttribute(name) { return this.attributes[name] ?? null; }
  closest(selector) {
    if (selector === "[data-satellite-key]" && this.getAttribute("data-satellite-key") !== null) return this;
    if (selector === "[data-satellite-row]" && this.dataset.satelliteRow !== undefined) return this;
    return this.parent?.closest(selector);
  }
  toggleAttribute(name, enabled) { if (enabled) this.setAttribute(name, ""); else delete this.attributes[name]; }
  addEventListener(name, callback) { this.listeners[name] = callback; }
  get options() { return this.children; }
}

const elements = new Map();
for (const id of [
  "rows", "summary", "state", "select", "orbit", "tilt", "orbit-value", "tilt-value", "view-reset",
  "plot-grid", "plot-guide", "plot-markers", "plot-labels", "position-state", "azimuth", "elevation", "inspector-signal", "distance",
  "selection-status", "legend", "legend-items"
]) elements.set(`satellite-${id}`, new Element("fixture"));
const get = (name) => elements.get(`satellite-${name}`);
elements.set("satellites", new Element("dd"));
get("select").append(new Element("option"));
get("select").value = "";
get("plot-guide").append(new Element("line"), new Element("circle"));
get("orbit").id = "satellite-orbit";
get("tilt").id = "satellite-tilt";
get("orbit").value = get("orbit").defaultValue = "155";
get("tilt").value = get("tilt").defaultValue = "26";
const context = vm.createContext({
  $: (id) => elements.get(id),
  make: (tag, text, className) => {
    const element = new Element(tag);
    if (text !== undefined) element.textContent = text;
    if (className) element.className = className;
    return element;
  },
  document: {
    createElement: (tag) => new Element(tag),
    createElementNS: (namespace, tag) => new Element(tag),
    createDocumentFragment: () => new Element("fragment")
  },
  performance: { now: () => 0 },
  setStatus: (id, text) => { elements.get(id).textContent = text; },
  unavailable: "Unavailable",
  clearTimeout: () => {},
  scheduleSatelliteAgeUpdate: () => {}
});

const constantsStart = app.indexOf("const webUISatellitesUpdateFrequency");
const constantsEnd = app.indexOf("const keyFields =", constantsStart);
assert.ok(constantsStart >= 0 && constantsEnd > constantsStart);
vm.runInContext(app.slice(constantsStart, constantsEnd), context);
const satelliteFunctionsStart = app.indexOf("function constellationName(");
const satelliteFunctionsEnd = app.indexOf("function satelliteAgeAllowed(", satelliteFunctionsStart);
assert.ok(satelliteFunctionsStart >= 0 && satelliteFunctionsEnd > satelliteFunctionsStart);
vm.runInContext(app.slice(satelliteFunctionsStart, satelliteFunctionsEnd), context);
vm.runInContext(sourceFunction("function renderSatelliteAge("), context);
vm.runInContext(sourceFunction("function renderSatelliteDetails("), context);
vm.runInContext(`let displayedSatelliteSnapshot, satelliteAgeTimer;
  let satelliteRefreshCount = 0, satelliteAgeBaseUs = 0, satelliteAgeBaseAt = 0;
  let selectedSatellite, satelliteDomeProjection, satelliteLegendKey;
  let satelliteDistanceMiles = false;
  const satelliteOptions = new Map();
  initializeSatelliteSkyChart();`, context);

for (const [cno, expected] of [
  [0, undefined], [1, "poor"], [14, "poor"], [15, "weak"], [24, "weak"],
  [25, "fair"], [34, "fair"], [35, "good"], [44, "good"], [45, "excellent"]
]) {
  const rating = vm.runInContext(`satelliteSignalRating(${cno})`, context);
  assert.equal(rating?.key, expected, `Unexpected C/N0 rating at ${cno} dB-Hz`);
}
assert.equal(vm.runInContext("satelliteSignalRating(null)", context), undefined);

const normalized = vm.runInContext(`normalizeSatelliteRecords(${JSON.stringify([
  { constellation: 2, id: 8, cno: 41 },
  { constellation: 0, id: 9, cno: 45 },
  { constellation: 0, id: 3, cno: 41 },
  { constellation: 1, id: 4, cno: 0 },
  { constellation: 1, id: 4, cno: 30 },
  { constellation: 6, id: 2, cno: null },
  { constellation: 1, cno: 50 }
])})`, context);
assert.deepEqual(Array.from(normalized, (satellite) => [satellite.constellation, satellite.id, satellite.cno]), [
  [0, 9, 45], [0, 3, 41], [2, 8, 41], [1, 4, undefined], [6, 2, undefined]
]);

context.testRecords = vm.runInContext("normalizeSatelliteRecords([{constellation:0,id:1,cno:1}])", context);
vm.runInContext("renderSatelliteTable(testRecords)", context);
let row = elements.get("satellite-rows").children[0].children[0];
let bars = row.children[2].children[0].children[0];
assert.deepEqual(Array.from(bars.children.slice(1), (bar) => bar.attributes.class || ""), [
  "active", "", "", "", ""
], "Very poor signal must illuminate only the leftmost bar");

context.testRecords = vm.runInContext("normalizeSatelliteRecords([{constellation:0,id:1,cno:0}])", context);
vm.runInContext("renderSatelliteTable(testRecords)", context);
row = elements.get("satellite-rows").children[0].children[0];
bars = row.children[2].children[0].children[0];
assert.ok(Array.from(bars.children.slice(1)).every((bar) => !bar.attributes.class));
assert.equal(row.children[2].children[0].children[1].textContent, "Signal unavailable");

assert.match(html, /id="satellite-plot"[\s\S]*?id="satellite-table"/);
vm.runInContext("renderSatelliteDetails({satelliteDetails: {available: true}})", context);
assert.equal(get("position-state").hidden, false);

function report(generation, satellites, truncated = false) {
  const satelliteDetails = { available: true, reported: true, generation, ageUs: 0, truncated, satellites };
  vm.runInContext(`renderSatelliteDetails(${JSON.stringify({ satellites: 0, satelliteDetails })})`, context);
}
const gps = { constellation: 0, id: 17, cno: 49 };
const galileo = { constellation: 2, id: 17, cno: 35, elevation: 30, azimuth: 90 };
const below = { constellation: 3, id: 2, cno: 20, elevation: -5, azimuth: 180 };
const markers = () => get("plot-markers").children[0].children;
const signal = () => get("inspector-signal").children[0];
report(1, [galileo, below, gps]);
assert.equal(elements.get("satellites").textContent, 3, "Detailed report overrides a conflicting fix count");
assert.deepEqual(get("legend-items").children.map((item) => item.children[1].textContent), ["GPS", "Galileo", "BeiDou"]);
assert.equal(get("select").value, "0:17", "Select strongest even without a plottable position");
assert.deepEqual(signal(), get("rows").children[0].children[0].children[2].children[0]);
assert.equal(get("azimuth").textContent, "Unavailable");
assert.equal(get("distance").textContent, "Unavailable");
assert.equal(get("selection-status").textContent, "Sky position unavailable.");
assert.deepEqual(Array.from(markers(), (marker) => marker.attributes["data-satellite-key"]), ["2:17"]);
const option = get("select").options.find((entry) => entry.value === "0:17");

const movedGps = { ...gps, cno: 31, azimuth: 85, elevation: 42 };
report(2, [{ ...galileo, cno: 51 }, movedGps]);
assert.equal(get("select").value, "0:17", "Keep the original selection when signal ranking changes");
assert.ok(get("select").options.includes(option), "Do not rebuild the native option on a signal update");
assert.equal(get("azimuth").textContent, "85°");
assert.equal(get("elevation").textContent, "42°");
assert.deepEqual(signal(), get("rows").children[0].children[1].children[2].children[0]);
assert.equal(get("plot-guide").children[0].attributes.x1, get("plot-guide").children[0].attributes.x2);
assert.ok(Number(get("plot-guide").children[0].attributes.y1) < Number(get("plot-guide").children[0].attributes.y2));
const initialTransform = markers()[0].attributes.transform;
get("orbit").value = "225";
get("orbit").listeners.input();
assert.notEqual(markers()[0].attributes.transform, initialTransform);
get("view-reset").listeners.click();
assert.equal(markers()[0].attributes.transform, initialTransform);
const rendered = get("plot-markers").children[0];
report(2, []);
assert.equal(get("plot-markers").children[0], rendered, "Repeated generation must retain the existing plot");

report(3, [galileo], true);
assert.equal(elements.get("satellites").textContent, "At least 1");
assert.equal(get("selection-status").textContent, "Not included in this report");
report(4, [galileo]);
assert.equal(get("selection-status").textContent, "No longer in view");
assert.equal(get("select").value, "0:17");
assert.ok(get("select").options.includes(option));
assert.equal(signal().children[1].textContent, "Signal unavailable");
report(5, [galileo, movedGps]);
assert.equal(get("selection-status").textContent, "");
assert.equal(get("elevation").textContent, "42°");

get("select").value = "2:17";
get("select").listeners.change();
report(6, [movedGps, { ...galileo, cno: 21 }]);
assert.equal(get("select").value, "2:17", "Manual selection survives later readings");
assert.equal(signal().children[1].textContent, "21 dB-Hz");
const sbas = { constellation: 1, id: 133, cno: 35, elevation: 0, azimuth: 180 };
report(7, [movedGps, galileo, sbas]);
assert.deepEqual(get("select").options.slice(1).map((entry) => entry.textContent), ["Galileo 17", "GPS 17", "SBAS 133"],
  "Options sort by constellation name, then satellite number");
const tableRows = () => get("rows").querySelectorAll("tr");
const galileoRow = tableRows().find((row) => row.dataset.satelliteRow === "2:17");
assert.ok(galileoRow.classList.contains("satellite-row-selected"), "The inspected satellite's row is highlighted");
const gpsRow = tableRows().find((row) => row.dataset.satelliteRow === "0:17");
get("rows").listeners.click({ target: gpsRow.children[2] });
assert.equal(get("select").value, "0:17", "Clicking a table row selects that constellation and satellite");
assert.ok(gpsRow.classList.contains("satellite-row-selected") && !galileoRow.classList.contains("satellite-row-selected"));
get("rows").listeners.keydown({ key: "Enter", target: galileoRow, preventDefault() {} });
assert.equal(get("select").value, "2:17", "Enter on a focused row selects it");
galileoRow.focus();
report(70, [movedGps, galileo, sbas]);
assert.equal(context.document.activeElement.dataset.satelliteRow, "2:17", "Row focus survives a table refresh");
context.document.activeElement = undefined;
assert.ok(get("rows").children[0].children.some((entry) => entry.children[0].textContent === "SBAS"));
assert.ok(get("legend-items").children.some((entry) => entry.children[1].textContent === "SBAS"));
const sbasMarker = markers().find((marker) => marker.getAttribute("data-satellite-key") === "1:133");
get("plot-markers").listeners.click({ target: sbasMarker.children.at(-1) });
assert.equal(get("select").value, "1:133", "Clicking the glyph selects that constellation and ID");
assert.equal(get("distance").textContent, "41,700 km");
report(8, [{ ...sbas, elevation: 90 }, movedGps]);
assert.equal(get("distance").textContent, "35,800 km");
vm.runInContext("satelliteDistanceMiles = true", context);
report(8, [{ ...sbas, elevation: 90 }, movedGps]);
assert.equal(get("distance").textContent, "22,200 miles", "A live unit change applies at the next refresh");
assert.equal(vm.runInContext("approximateSatelliteDistance({constellation:3,elevation:90})", context),
  "13,400–22,200 miles");
vm.runInContext("satelliteDistanceMiles = false", context);
const gpsMarker = markers().find((marker) => marker.getAttribute("data-satellite-key") === "0:17");
get("plot-markers").listeners.keydown({ key: "Enter", target: gpsMarker, preventDefault() {} });
assert.equal(get("select").value, "0:17");
assert.equal(vm.runInContext("approximateSatelliteDistance({constellation:3,elevation:90})", context),
  "21,500–35,800 km");
assert.equal(vm.runInContext("approximateSatelliteDistance({constellation:255,elevation:90})", context), "Unavailable");
vm.runInContext("renderSatelliteDetails({satellites: 7})", context);
assert.equal(elements.get("satellites").textContent, 7, "Preserve the receiver count when no detailed report is available");
assert.equal(get("select").value, "0:17");
assert.equal(get("distance").textContent, "Unavailable");
assert.notEqual(get("selection-status").textContent, "No longer in view", "An unavailable report does not establish loss of view");
console.log("PASS: satellite counts, live legend and selection, signal parity, and approximate distance");

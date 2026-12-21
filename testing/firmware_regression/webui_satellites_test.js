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
  }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(name, value) { this.attributes[name] = String(value); }
  get firstElementChild() { return this.children[0]; }
}

const elements = new Map([
  ["satellite-rows", new Element("tbody")],
  ["satellite-chart-content", new Element("div")],
  ["satellite-summary", new Element("p")]
]);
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
  setStatus: () => {},
  clearTimeout: () => {},
  scheduleSatelliteAgeUpdate: () => {}
});

const constantsStart = app.indexOf("const webUISatellitesUpdateFrequency");
const constantsEnd = app.indexOf("const keyFields =", constantsStart);
assert.ok(constantsStart >= 0 && constantsEnd > constantsStart);
vm.runInContext(app.slice(constantsStart, constantsEnd), context);
vm.runInContext(sourceFunction("function constellationName("), context);
vm.runInContext(sourceFunction("function satelliteSignalRating("), context);
vm.runInContext(sourceFunction("function normalizeSatelliteRecords("), context);
vm.runInContext(sourceFunction("function renderSatelliteTable("), context);
vm.runInContext(sourceFunction("function svgElement("), context);
vm.runInContext(sourceFunction("function renderSatelliteSkyChart("), context);
vm.runInContext(sourceFunction("function renderSatelliteAge("), context);
vm.runInContext(sourceFunction("function renderSatelliteDetails("), context);
vm.runInContext(`let displayedSatelliteSnapshot, satelliteAgeTimer;
  let satelliteRefreshCount = 0, satelliteAgeBaseUs = 0, satelliteAgeBaseAt = 0;`, context);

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

context.testRecords = vm.runInContext(`normalizeSatelliteRecords(${JSON.stringify([
  { constellation: 0, id: 1, elevation: 0, azimuth: 0 },
  { constellation: 2, id: 2, elevation: 0, azimuth: 90 },
  { constellation: 6, id: 3, elevation: 90, azimuth: 360 }
])})`, context);
vm.runInContext("renderSatelliteSkyChart(testRecords)", context);
const svg = elements.get("satellite-chart-content").children[0];
const points = svg.children.filter((child) => child.attributes.class?.includes("sky-point"));
assert.deepEqual(Array.from(points, (point) => [point.attributes.cx, point.attributes.cy]), [
  ["160.00", "36.00"], ["284.00", "160.00"], ["160.00", "160.00"]
], "Azimuths must plot north-up, east-right, with zenith at the center");
assert.ok(svg.children.some((element) => element.textContent === "30°"));
assert.ok(svg.children.some((element) => element.textContent === "60°"));
assert.ok(svg.children.some((element) => element.textContent === "N"));
assert.ok(svg.children.some((element) => element.textContent === "E"));
assert.ok(svg.children.some((element) => element.textContent === "S"));
assert.ok(svg.children.some((element) => element.textContent === "W"));

assert.match(html, /<section class="sky-chart"[^>]*>[\s\S]*?id="satellite-chart-content"[\s\S]*?<\/section>/);
const chart = elements.get("satellite-chart-content");
chart.replaceChildren();
vm.runInContext("renderSatelliteDetails({satelliteDetails: {available: true}})", context);
assert.equal(chart.children[0].tag, "svg");
assert.equal(chart.children[1].textContent, "Sky position unavailable.");
vm.runInContext(`renderSatelliteDetails({satelliteDetails: {
  available: true, reported: true, generation: 1, ageUs: 0, truncated: true,
  satellites: [{constellation: 2, id: 301, cno: 41, elevation: 30, azimuth: 90}]
}})`, context);
const rendered = chart.children[0];
assert.ok(rendered.children.some((element) => element.textContent === "301"));
assert.equal(elements.get("satellite-summary").textContent, "1 satellite shown (report limited)");
vm.runInContext(`renderSatelliteDetails({satelliteDetails: {
  available: true, reported: true, generation: 1, ageUs: 1000000, satellites: []
}})`, context);
assert.equal(chart.children[0], rendered, "Repeated generation must retain the existing plot");
console.log("PASS: satellite signal ratings, ordering and permanently visible sky chart");

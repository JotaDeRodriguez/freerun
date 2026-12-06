// OSM buildings → blocky axis-aligned boxes at real scale.
//   node tools/build-city.mjs [in.json] [out.json] [res]
//
// 1. Project lat/lon to metres around ORIGIN (local equirectangular; error is
//    millimetres over a few km).
// 2. Rotate so the dominant street grid lines up with the X/Z axes (Manhattan's
//    grid is ~29° off true north) — then most walls are exact AABB faces.
// 3. Scanline-rasterise every footprint into a `res`-metre grid (even-odd, so
//    multipolygon courtyards work). building:part heights win over the outline
//    (Simple 3D Buildings), which gives setbacks and spires.
// 4. Greedy-merge runs of cells with the same (building, height) into boxes.
import { readFileSync, writeFileSync } from 'node:fs';

const IN = process.argv[2] || 'data/osm-midtown.json';
const OUT = process.argv[3] || 'public/nyc-midtown.json';
const RES = Number(process.argv[4] || 1.5);
const ORIGIN = { lat: 40.7537, lon: -73.9839 }; // Bryant Park lawn

const PLACES = {
  'Bryant Park': [40.7537, -73.9839],
  'Times Square': [40.7580, -73.9855],
  'Empire State': [40.7480, -73.9862],
  'Grand Central': [40.7527, -73.9772],
  'Rockefeller': [40.7590, -73.9790],
  'Hudson Yards': [40.7540, -74.0010],
  'Central Park S': [40.7660, -73.9790],
};

const PALETTE = ['#c9b9a6', '#a9b4bf', '#d6cfc2', '#9aa5a8', '#c4a98f', '#b8bec7', '#8f9aa6', '#d9d4cc', '#b7a99a', '#a3aeb0', '#b48f7a', '#c7b08f'];
const GLASS = ['#8fa3b5', '#9db0c0', '#7f93a6', '#a7b6c4', '#93a7a9'];

const t0 = performance.now();
const osm = JSON.parse(readFileSync(IN, 'utf8'));

// ---------------------------------------------------------------- projection
const phi = ORIGIN.lat * Math.PI / 180;
const mLat = 111132.92 - 559.82 * Math.cos(2 * phi) + 1.175 * Math.cos(4 * phi);
const mLon = 111412.84 * Math.cos(phi) - 93.5 * Math.cos(3 * phi);
const en = (lat, lon) => [(lon - ORIGIN.lon) * mLon, (lat - ORIGIN.lat) * mLat];

// ---------------------------------------------------------------- tags
function parseLen(s) {
  if (s == null) return NaN;
  s = String(s).trim().replace(',', '.');
  const v = parseFloat(s);
  if (!isFinite(v)) return NaN;
  if (/ft|'/.test(s)) return v * 0.3048;
  return v;
}
function heightOf(t) {
  let h = parseLen(t.height);
  if (!(h > 0)) {
    const lv = parseFloat(t['building:levels']);
    if (lv > 0) h = lv * 3.6 + 2;
  }
  if (!(h > 0)) h = 10;
  return h;
}
const SKIP = new Set(['roof', 'canopy', 'carport', 'no']);

// ---------------------------------------------------------------- polygons
const items = []; // { part, h, tags, edges: [[e,n,e,n], ...] }
const angHist = new Float64Array(900); // edge orientation mod 90°, 0.1° bins
for (const el of osm.elements) {
  const t = el.tags || {};
  const isPart = !!t['building:part'] && !t.building;
  const kind = isPart ? t['building:part'] : t.building;
  if (SKIP.has(kind)) continue;
  if (t.location === 'underground' || parseFloat(t.layer) < 0) continue;
  const rings = [];
  if (el.type === 'way' && el.geometry) rings.push(el.geometry);
  else if (el.type === 'relation') for (const m of el.members || []) if (m.geometry && (m.role === 'outer' || m.role === 'inner' || m.role === '')) rings.push(m.geometry);
  if (!rings.length) continue;
  const edges = [];
  for (const g of rings) {
    for (let i = 0; i + 1 < g.length; i++) {
      if (!g[i] || !g[i + 1]) continue;
      const [e0, n0] = en(g[i].lat, g[i].lon), [e1, n1] = en(g[i + 1].lat, g[i + 1].lon);
      edges.push([e0, n0, e1, n1]);
      const L = Math.hypot(e1 - e0, n1 - n0);
      let a = Math.atan2(n1 - n0, e1 - e0) * 180 / Math.PI;
      a = ((a % 90) + 90) % 90;
      angHist[Math.min(899, Math.floor(a * 10))] += L;
    }
  }
  items.push({ part: isPart, h: heightOf(t), tags: t, edges, id: `${el.type}/${el.id}` });
}

// dominant grid angle (smoothed histogram peak)
let peak = 0, best = -1;
for (let i = 0; i < 900; i++) {
  let s = 0;
  for (let k = -5; k <= 5; k++) s += angHist[(i + k + 900) % 900];
  if (s > best) { best = s; peak = i; }
}
const peakDeg = (peak + 0.5) / 10;
const rotDeg = peakDeg > 45 ? 90 - peakDeg : -peakDeg; // CCW rotation that axis-aligns the grid
const ra = rotDeg * Math.PI / 180, ca = Math.cos(ra), sa = Math.sin(ra);
// world: X = rotated east, Z = -rotated north (three.js: -Z is "uptown")
const toXZ = (e, n) => [e * ca - n * sa, -(e * sa + n * ca)];

let minX = Infinity, minZ = Infinity, maxX = -Infinity, maxZ = -Infinity;
for (const it of items) {
  it.xz = it.edges.map(([e0, n0, e1, n1]) => {
    const [x0, z0] = toXZ(e0, n0), [x1, z1] = toXZ(e1, n1);
    minX = Math.min(minX, x0, x1); maxX = Math.max(maxX, x0, x1);
    minZ = Math.min(minZ, z0, z1); maxZ = Math.max(maxZ, z0, z1);
    return [x0, z0, x1, z1];
  });
}
const gx0 = Math.floor(minX / RES) * RES, gz0 = Math.floor(minZ / RES) * RES;
const W = Math.ceil((maxX - gx0) / RES) + 1, D = Math.ceil((maxZ - gz0) / RES) + 1;
console.log(`${items.length} footprints, grid angle ${peakDeg.toFixed(1)}° → rotate ${rotDeg.toFixed(1)}°, raster ${W}×${D} @ ${RES} m`);

// ---------------------------------------------------------------- raster
function fill(it, cb) {
  const segs = it.xz.map(([x0, z0, x1, z1]) => [(x0 - gx0) / RES, (z0 - gz0) / RES, (x1 - gx0) / RES, (z1 - gz0) / RES]);
  let lo = Infinity, hi = -Infinity;
  for (const s of segs) { lo = Math.min(lo, s[1], s[3]); hi = Math.max(hi, s[1], s[3]); }
  const xs = [];
  for (let j = Math.max(0, Math.floor(lo)); j <= Math.min(D - 1, Math.ceil(hi)); j++) {
    const yc = j + 0.5;
    xs.length = 0;
    for (const [ax, ay, bx, by] of segs) {
      if ((ay <= yc) === (by <= yc)) continue;
      xs.push(ax + (yc - ay) * (bx - ax) / (by - ay));
    }
    if (xs.length < 2) continue;
    xs.sort((a, b) => a - b);
    for (let k = 0; k + 1 < xs.length; k += 2) {
      const i0 = Math.max(0, Math.ceil(xs[k] - 0.5)), i1 = Math.min(W - 1, Math.floor(xs[k + 1] - 0.5));
      for (let i = i0; i <= i1; i++) cb(j * W + i);
    }
  }
}

const N = W * D;
const bid = new Int32Array(N).fill(-1);
const bldH = new Float32Array(N);
const partH = new Float32Array(N);
const partBid = new Int32Array(N).fill(-1);
const blds = items.filter(it => !it.part), parts = items.filter(it => it.part);
blds.forEach((it, k) => fill(it, c => { if (it.h > bldH[c]) { bldH[c] = it.h; bid[c] = k; } }));
const partCells = new Int32Array(blds.length), minPart = new Float32Array(blds.length).fill(Infinity);
parts.forEach((it, k) => fill(it, c => {
  if (it.h > partH[c]) { partH[c] = it.h; partBid[c] = blds.length + k; }
  const b = bid[c];
  if (b >= 0) { partCells[b]++; minPart[b] = Math.min(minPart[b], it.h); }
}));

// final heights (whole metres) + owner id for colour
const H = new Uint16Array(N), OWN = new Int32Array(N).fill(-1);
for (let c = 0; c < N; c++) {
  let h = 0, o = -1;
  const b = bid[c];
  if (partH[c] > 0) { h = partH[c]; o = b >= 0 ? b : partBid[c]; }
  else if (b >= 0) { h = partCells[b] > 0 ? Math.min(bldH[c], minPart[b]) : bldH[c]; o = b; }
  if (h > 0) { H[c] = Math.max(2, Math.round(h)); OWN[c] = o; }
}

// ---------------------------------------------------------------- colours
const colors = [], colorIdx = new Map();
const cidx = (s) => { if (!colorIdx.has(s)) { colorIdx.set(s, colors.length); colors.push(s); } return colorIdx.get(s); };
const hash = (s) => { let h = 2166136261; for (let i = 0; i < s.length; i++) h = Math.imul(h ^ s.charCodeAt(i), 16777619); return h >>> 0; };
const ownerColor = new Map();
function colorOf(o, h) {
  const key = o * 1024 + (h > 120 ? 1 : 0);
  if (ownerColor.has(key)) return ownerColor.get(key);
  const it = o < blds.length ? blds[o] : parts[o - blds.length];
  const tc = it.tags['building:colour'] || it.tags.colour;
  let s;
  if (tc && /^(#[0-9a-f]{3,6}|[a-z]+)$/i.test(tc.trim())) s = tc.trim().toLowerCase();
  else {
    const r = hash(it.id);
    s = h > 120 ? GLASS[r % GLASS.length] : PALETTE[r % PALETTE.length];
  }
  const i = cidx(s);
  ownerColor.set(key, i);
  return i;
}

// ---------------------------------------------------------------- greedy merge
const done = new Uint8Array(N);
const boxes = [];
const r2 = (v) => Math.round(v * 100) / 100;
for (let j = 0; j < D; j++) {
  for (let i = 0; i < W; i++) {
    const c = j * W + i;
    if (done[c] || !H[c]) continue;
    const h = H[c], o = OWN[c];
    let w = 1;
    while (i + w < W && !done[c + w] && H[c + w] === h && OWN[c + w] === o) w++;
    let d = 1;
    grow: while (j + d < D) {
      const row = (j + d) * W + i;
      for (let k = 0; k < w; k++) if (done[row + k] || H[row + k] !== h || OWN[row + k] !== o) break grow;
      d++;
    }
    for (let jj = 0; jj < d; jj++) done.fill(1, (j + jj) * W + i, (j + jj) * W + i + w);
    boxes.push(r2(gx0 + i * RES), r2(gz0 + j * RES), r2(gx0 + (i + w) * RES), r2(gz0 + (j + d) * RES), h, colorOf(o, h));
  }
}

const places = {};
for (const [k, [lat, lon]] of Object.entries(PLACES)) {
  const [x, z] = toXZ(...en(lat, lon));
  places[k] = [r2(x), r2(z)];
}

const out = {
  name: 'Midtown Manhattan',
  attribution: '© OpenStreetMap contributors (ODbL)',
  origin: ORIGIN, rotationDeg: rotDeg, res: RES,
  bounds: [r2(gx0), r2(gz0), r2(gx0 + W * RES), r2(gz0 + D * RES)],
  colors, places, boxes,
};
writeFileSync(OUT, JSON.stringify(out));
let tallest = 0;
for (let k = 4; k < boxes.length; k += 6) tallest = Math.max(tallest, boxes[k]);
console.log(`${boxes.length / 6} boxes, ${colors.length} colours, tallest ${tallest} m, ` +
  `${((maxX - minX) / 1000).toFixed(2)} × ${((maxZ - minZ) / 1000).toFixed(2)} km → ${OUT} ` +
  `(${(JSON.stringify(out).length / 1e6).toFixed(1)} MB) in ${((performance.now() - t0) / 1000).toFixed(1)} s`);

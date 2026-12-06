// Midtown Manhattan from every free official NYC dataset, layered over OSM.
//   node tools/build-nyc.mjs [out.json]          (raw downloads cached under data/raw/nyc/)
//
// Layers (per cell the highest priority with data wins, see tools/lib/citybuild.mjs):
//   osm / osm:parts        10 / 11  OpenStreetMap buildings + Simple 3D parts (base)
//   nyc:under               5       NYC footprint where OSM parts already model a post-model building
//   nyc                    20       NYC Building Footprints (OTI), current outlines + height_roof
//   gml                    30       NYC 3D Building Model 2014 (DoITT LOD2 CityGML), roof surfaces
//   lidar (masked)         40       USGS 3DEP NYC 2017 LiDAR (EPT), denoised per building
// Ground: OSM ground, then NYC Planimetric sidewalk, roadbed, parking, open space, hydrography.
//
// Recency: footprints are current; the 3D model (2014) and LiDAR (2017) are only used for a
// building when its current footprint (by BIN / by its cells) agrees with them, see decide().
import { createReadStream, existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { createInflateRaw, gzipSync, gunzipSync } from 'node:zlib';
import { createRequire } from 'node:module';
import { createHash } from 'node:crypto';
import { CityBuilder } from './lib/citybuild.mjs';
import { cached, fetchRetry, RemoteZip } from './lib/net.mjs';
import { fetchOsm, addOsmBuildings, addOsmGround, osmHeight } from './lib/osm.mjs';

const OUT = process.argv[2] || 'public/nyc-midtown.json';
const RAW = 'data/raw/nyc';
const ORIGIN = { lat: 40.7537, lon: -73.9839 };
const BBOX = [40.742, -74.006, 40.768, -73.966]; // S, W, N, E
const RES = 1.5;
const ROT = 28.95; // = the OSM-only build's auto rotation; pinned so world coordinates (spawns) don't move
const EPT = 'https://s3-us-west-2.amazonaws.com/usgs-lidar-public/NY_NewYorkCity/';
const EPT_DEPTH = 8; // ≈ 3.7 pts/m² over Midtown (depth 9 = full density ≈ 5.8)
const GML_ZIP = 'https://s-media.nyc.gov/agencies/oti/DA_WISE_GML.zip';
const SODA = 'https://data.cityofnewyork.us/resource/';
const FT = 1200 / 3937; // US survey foot
const PLACES = [
  ['Bryant Park', 40.7537, -73.9839], ['Times Square', 40.7580, -73.9855], ['Empire State', 40.7480, -73.9862],
  ['Grand Central', 40.7527, -73.9772], ['Rockefeller', 40.7590, -73.9790], ['Hudson Yards', 40.7540, -74.0010],
  ['Central Park S', 40.7660, -73.9790],
];
const ATTRIBUTION = '© OpenStreetMap contributors (ODbL) · NYC OTI/DoITT: Building Footprints, 3D Building Model, ' +
  'Planimetric Database (NYC Open Data) · USGS 3DEP / NYC 2017 LiDAR (public domain)';

const T = {}; let tLast = performance.now();
const lap = (k) => { const t = performance.now(); T[k] = ((t - tLast) / 1000).toFixed(1) + ' s'; tLast = t; console.log(`[${k}] ${T[k]}`); };
const median = (a) => { if (!a.length) return NaN; const s = Float64Array.from(a).sort(); return s[s.length >> 1]; };
const pct = (a, p) => { if (!a.length) return NaN; const s = Float64Array.from(a).sort(); return s[Math.min(s.length - 1, Math.floor(p * s.length))]; };
mkdirSync(RAW, { recursive: true });

// ------------------------------------------------------------------ projections
// EPSG:2263 NAD83 / New York Long Island (ftUS): Lambert Conformal Conic 2SP on GRS80 (EPSG guidance note 7-2)
const lcc = (() => {
  const a = 6378137, f = 1 / 298.257222101, e2 = 2 * f - f * f, e = Math.sqrt(e2), d2r = Math.PI / 180;
  const p1 = (40 + 2 / 3) * d2r, p2 = (41 + 1 / 30) * d2r, p0 = (40 + 1 / 6) * d2r, l0 = -74 * d2r, FE = 984250 * FT;
  const m = (p) => Math.cos(p) / Math.sqrt(1 - e2 * Math.sin(p) ** 2);
  const t = (p) => Math.tan(Math.PI / 4 - p / 2) / ((1 - e * Math.sin(p)) / (1 + e * Math.sin(p))) ** (e / 2);
  const n = (Math.log(m(p1)) - Math.log(m(p2))) / (Math.log(t(p1)) - Math.log(t(p2)));
  const F = m(p1) / (n * t(p1) ** n), r0 = a * F * t(p0) ** n;
  return {
    fwd(lat, lon) { const r = a * F * t(lat * d2r) ** n, th = n * (lon * d2r - l0); return [(FE + r * Math.sin(th)) / FT, (r0 - r * Math.cos(th)) / FT]; },
    inv(X, Y) {
      const x = X * FT - FE, y = r0 - Y * FT, r = Math.hypot(x, y), tt = (r / (a * F)) ** (1 / n), th = Math.atan2(x, y);
      let p = Math.PI / 2 - 2 * Math.atan(tt);
      for (let i = 0; i < 6; i++) { const s = e * Math.sin(p); p = Math.PI / 2 - 2 * Math.atan(tt * ((1 - s) / (1 + s)) ** (e / 2)); }
      return [p / d2r, (th / n + l0) / d2r];
    },
  };
})();
// round trip; the real check (model vs current footprints of the same BIN, incl. the Empire State) is below
{
  const [X, Y] = lcc.fwd(40.748441, -73.985664), [la, lo] = lcc.inv(X, Y);
  if (Math.abs(la - 40.748441) > 1e-9 || Math.abs(lo + 73.985664) > 1e-9) throw new Error(`EPSG:2263 round trip failed: ${la} ${lo}`);
}
const R3857 = 6378137;
const fromMerc = (x, y) => [90 - 360 / Math.PI * Math.atan(Math.exp(-y / R3857)), x / R3857 * 180 / Math.PI];
const toMerc = (lat, lon) => [R3857 * lon * Math.PI / 180, R3857 * Math.log(Math.tan(Math.PI / 4 + lat * Math.PI / 360))];

// ------------------------------------------------------------------ builder + our own copy of its raster frame
const b = new CityBuilder({ name: 'Midtown Manhattan', attribution: ATTRIBUTION, origin: ORIGIN, res: RES, rotateDeg: ROT, clip: BBOX });
const ra = ROT * Math.PI / 180, ca = Math.cos(ra), sa = Math.sin(ra);
const toXZ = (e, n) => [e * ca - n * sa, -(e * sa + n * ca)];
const fromXZ = (x, z) => [x * ca - z * sa, -x * sa - z * ca];
// Grid cells coincide with the builder's (its origin is a multiple of RES in the same rotated frame).
const G = (() => {
  const [e0, n0] = b.en(BBOX[0], BBOX[1]), [e1, n1] = b.en(BBOX[2], BBOX[3]);
  let x0 = Infinity, z0 = Infinity, x1 = -Infinity, z1 = -Infinity;
  for (const [e, n] of [[e0, n0], [e1, n0], [e0, n1], [e1, n1]]) { const [x, z] = toXZ(e, n); x0 = Math.min(x0, x); x1 = Math.max(x1, x); z0 = Math.min(z0, z); z1 = Math.max(z1, z); }
  const I0 = Math.floor(x0 / RES) - 2, J0 = Math.floor(z0 / RES) - 2;
  const W = Math.ceil(x1 / RES) + 2 - I0, D = Math.ceil(z1 / RES) + 2 - J0;
  return { I0, J0, W, D, N: W * D, e0, n0, e1, n1 };
})();
const cellOf = (e, n) => { const [x, z] = toXZ(e, n); const i = Math.floor(x / RES) - G.I0, j = Math.floor(z / RES) - G.J0; return i < 0 || j < 0 || i >= G.W || j >= G.D ? -1 : j * G.W + i; };
const nb4 = (c, f) => { const i = c % G.W; if (i > 0) f(c - 1); if (i < G.W - 1) f(c + 1); if (c >= G.W) f(c - G.W); if (c < G.N - G.W) f(c + G.W); };
const cellCentre = (c) => fromXZ((c % G.W + G.I0 + 0.5) * RES, (Math.floor(c / G.W) + G.J0 + 0.5) * RES);
// even-odd scanline fill of rings ([[e,n],...]) with the builder's cell-centre rule
// sub > 1: a finer grid, sub × sub cells per builder cell (same origin)
function fillCells(rings, cb, sub = 1) {
  const segs = [], r_ = RES / sub, W = G.W * sub, D = G.D * sub;
  for (const r of rings) {
    const g = r.map(p => { const [x, z] = toXZ(p[0], p[1]); return [x / r_ - G.I0 * sub, z / r_ - G.J0 * sub]; });
    for (let k = 0; k < g.length; k++) { const a = g[k], q = g[(k + 1) % g.length]; if (a[0] !== q[0] || a[1] !== q[1]) segs.push([a[0], a[1], q[0], q[1]]); }
  }
  let lo = Infinity, hi = -Infinity;
  for (const s of segs) { lo = Math.min(lo, s[1], s[3]); hi = Math.max(hi, s[1], s[3]); }
  const xs = [];
  for (let j = Math.max(0, Math.floor(lo)); j <= Math.min(D - 1, Math.ceil(hi)); j++) {
    const yc = j + 0.5; xs.length = 0;
    for (const [ax, ay, bx, by] of segs) if ((ay <= yc) !== (by <= yc)) xs.push(ax + (yc - ay) * (bx - ax) / (by - ay));
    xs.sort((a, q) => a - q);
    for (let k = 0; k + 1 < xs.length; k += 2) {
      const i0 = Math.max(0, Math.ceil(xs[k] - 0.5)), i1 = Math.min(W - 1, Math.floor(xs[k + 1] - 0.5));
      for (let i = i0; i <= i1; i++) cb(j * W + i);
    }
  }
}
const inBBox = (lat, lon) => lat >= BBOX[0] && lat <= BBOX[2] && lon >= BBOX[1] && lon <= BBOX[3];

// ------------------------------------------------------------------ 1. OSM
const osmB = JSON.parse(readFileSync('data/osm-midtown.json', 'utf8'));
const osmG = await fetchOsm(BBOX, 'ground', `${RAW}/osm-ground.json`);
lap('osm');

// ------------------------------------------------------------------ Socrata (NYC Open Data)
const POLY = `POLYGON((${BBOX[1]} ${BBOX[0]}, ${BBOX[3]} ${BBOX[0]}, ${BBOX[3]} ${BBOX[2]}, ${BBOX[1]} ${BBOX[2]}, ${BBOX[1]} ${BBOX[0]}))`;
async function soda(id, select, file) {
  if (existsSync(file)) return JSON.parse(readFileSync(file, 'utf8'));
  const rows = [];
  for (let off = 0; ; off += 20000) {
    const q = new URLSearchParams({ $select: select, $where: `intersects(the_geom, '${POLY}')`, $order: ':id', $limit: '20000', $offset: String(off) });
    const page = await (await fetchRetry(`${SODA}${id}.json?${q}`, {}, 10)).json();
    rows.push(...page);
    if (page.length < 20000) break;
  }
  writeFileSync(file, JSON.stringify(rows));
  console.log(`soda ${id}: ${rows.length} rows → ${file}`);
  return rows;
}
const geomRings = (g) => { // GeoJSON (Multi)Polygon → [[[e,n],...], ...] (all rings, even-odd)
  const polys = g.type === 'MultiPolygon' ? g.coordinates : g.type === 'Polygon' ? [g.coordinates] : [];
  const out = [];
  for (const p of polys) for (const r of p) if (r.length >= 4) out.push(r.slice(0, -1).map(([lon, lat]) => b.en(lat, lon)));
  return out;
};

// ------------------------------------------------------------------ 2. NYC Building Footprints
const fpRows = await soda('5zhs-2jue', 'the_geom,bin,doitt_id,height_roof,ground_elevation,construction_year,last_status_type,feature_code',
  `${RAW}/footprints.json`);
const B = []; // buildings
const BID = new Int32Array(G.N).fill(-1); // cell → building index (current footprints)
for (const r of fpRows) {
  const rings = geomRings(r.the_geom);
  if (!rings.length) continue;
  const hRoof = parseFloat(r.height_roof) * 0.3048;
  const bld = { bin: r.bin, rings, hRoof, gElev: parseFloat(r.ground_elevation) * FT, year: parseInt(r.construction_year) || 0,
    status: r.last_status_type || '', feat: r.feature_code, cells: [], src: '' };
  // 2100 building, 5100 under construction, 5110 garage, 2110 skybridge, 1001/1002/1003/1004/1005/1006 misc structures
  if (!(hRoof > 0)) continue;
  if (bld.feat === '2110') continue; // skybridges float: the heightfield can't hold them
  const k = B.length; B.push(bld);
  fillCells(rings, (c) => { BID[c] = k; });
}
for (let c = 0; c < G.N; c++) if (BID[c] >= 0) B[BID[c]].cells.push(c);
console.log(`footprints: ${fpRows.length} rows, ${B.length} buildings with heights`);
lap('footprints');

// ------------------------------------------------------------------ 3. NYC 3D Building Model (CityGML LOD2, EPSG:2263, ft)
// The archive is 916 MB; we fetch only the compressed entries of the delivery areas overlapping the bbox
// and stream-inflate them (an entry inflates to up to 1.4 GB, past Node's max string length).
async function gmlBuildings() {
  const cacheFile = `${RAW}/gml/midtown-roofs.json`;
  if (existsSync(cacheFile)) return JSON.parse(readFileSync(cacheFile, 'utf8'));
  const zip = await RemoteZip.open(GML_ZIP);
  // which delivery areas: DeliveryArea.shp polygons vs the bbox (sampled)
  const shp = await zip.readCached(zip.entries.find(e => e.name === 'DeliveryArea.shp'), `${RAW}/gml/DeliveryArea.shp`);
  const dbf = await zip.readCached(zip.entries.find(e => e.name === 'DeliveryArea.dbf'), `${RAW}/gml/DeliveryArea.dbf`);
  const prj = (await zip.readCached(zip.entries.find(e => e.name === 'DeliveryArea.prj'), `${RAW}/gml/DeliveryArea.prj`)).toString();
  if (!/Long_Island/.test(prj) || !/Foot_US/.test(prj)) throw new Error('unexpected DeliveryArea projection: ' + prj);
  const nrec = dbf.readUInt32LE(4), hlen = dbf.readUInt16LE(8), rlen = dbf.readUInt16LE(10), fields = [];
  for (let p = 32; dbf[p] !== 0x0d; p += 32) fields.push([dbf.toString('latin1', p, p + 11).replace(/\0.*/, ''), dbf[p + 16]]);
  const recs = [];
  for (let i = 0; i < nrec; i++) { let o = hlen + i * rlen + 1; const r = {}; for (const [k, l] of fields) { r[k] = dbf.toString('latin1', o, o + l).trim(); o += l; } recs.push(r); }
  const [bx0, by0] = lcc.fwd(BBOX[0], BBOX[1]), [bx1, by1] = lcc.fwd(BBOX[2], BBOX[3]);
  const das = [];
  for (let p = 100, i = 0; p < shp.length; i++) {
    const len = shp.readInt32BE(p + 4) * 2, c = p + 8, np = shp.readInt32LE(c + 36), npt = shp.readInt32LE(c + 40), b0 = c + 44 + 4 * np;
    const pts = []; for (let k = 0; k < npt; k++) pts.push([shp.readDoubleLE(b0 + 16 * k), shp.readDoubleLE(b0 + 16 * k + 8)]);
    let hits = 0;
    for (let gx = 0; gx <= 60; gx++) for (let gy = 0; gy <= 60; gy++) {
      const x = bx0 + (bx1 - bx0) * gx / 60, y = by0 + (by1 - by0) * gy / 60;
      let ins = false;
      for (let a = 0, q = npt - 1; a < npt; q = a++) { const [xi, yi] = pts[a], [xj, yj] = pts[q]; if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) ins = !ins; }
      if (ins) hits++;
    }
    if (hits) das.push(recs[i].DELIVERY_A);
    p = c + len;
  }
  console.log(`3D model delivery areas over the bbox: ${das.join(', ')}`);
  const M = 300; // ft margin
  const out = [];
  for (const da of das) {
    const e = zip.entries.find(e => e.name.endsWith(`/DA${da}_3D_Buildings_Merged.gml`));
    const raw = `${RAW}/gml/DA${da}.gml.deflate`;
    if (!existsSync(raw)) { // compressed bytes only, cached
      const h = Buffer.from(await (await fetchRetry(GML_ZIP, { headers: { Range: `bytes=${e.off}-${e.off + 29}` } })).arrayBuffer());
      const start = e.off + 30 + h.readUInt16LE(26) + h.readUInt16LE(28);
      console.log(`downloading DA${da} (${(e.csize / 1e6).toFixed(0)} MB compressed)`);
      const buf = Buffer.from(await (await fetchRetry(GML_ZIP, { headers: { Range: `bytes=${start}-${start + e.csize - 1}` } })).arrayBuffer());
      if (buf.length !== e.csize) throw new Error(`DA${da}: short read`);
      writeFileSync(raw, buf);
    }
    let rest = '', nb = 0, kept = 0, bytes = 0;
    const parseMember = (m) => {
      nb++;
      const first = /<gml:posList[^>]*>\s*([-\d.]+)\s+([-\d.]+)/.exec(m);
      if (!first) return;
      const fx = +first[1], fy = +first[2];
      if (fx < bx0 - M || fx > bx1 + M || fy < by0 - M || fy > by1 + M) return;
      const bin = (/name="BIN">\s*<gen:value>([^<]*)</.exec(m) || [])[1] || '';
      let zmin = Infinity;
      for (const pl of m.matchAll(/<gml:posList[^>]*>([^<]*)</g)) {
        const v = pl[1].trim().split(/\s+/);
        for (let k = 2; k < v.length; k += 3) { const z = +v[k]; if (z < zmin) zmin = z; }
      }
      const roofs = [];
      for (const s of m.matchAll(/<bldg:RoofSurface\b[\s\S]*?<\/bldg:RoofSurface>/g)) {
        for (const pg of s[0].matchAll(/<gml:Polygon\b[\s\S]*?<\/gml:Polygon>/g)) {
          const rings = [];
          for (const rr of pg[0].matchAll(/<gml:(exterior|interior)>[\s\S]*?<gml:posList[^>]*>([^<]*)</g)) {
            const v = rr[2].trim().split(/\s+/).map(Number), ring = [];
            for (let k = 0; k + 2 < v.length; k += 3) ring.push(Math.round(v[k] * 10) / 10, Math.round(v[k + 1] * 10) / 10, Math.round(v[k + 2] * 10) / 10);
            if (ring.length >= 9) rings.push(ring);
          }
          if (rings.length) roofs.push(rings);
        }
      }
      kept++;
      out.push({ bin, zmin, roofs });
    };
    const inf = createReadStream(raw).pipe(createInflateRaw());
    for await (const chunk of inf) {
      bytes += chunk.length;
      rest += chunk.toString('latin1');
      const endTag = '</core:cityObjectMember>';
      let last = rest.lastIndexOf(endTag);
      if (last < 0) continue;
      last += endTag.length;
      const block = rest.slice(0, last);
      rest = rest.slice(last);
      let p = 0;
      for (;;) {
        const s = block.indexOf('<core:cityObjectMember>', p);
        if (s < 0) break;
        const t = block.indexOf(endTag, s);
        parseMember(block.slice(s, t));
        p = t + endTag.length;
      }
    }
    console.log(`DA${da}: ${(bytes / 1e6).toFixed(0)} MB inflated, ${nb} buildings, ${kept} near the bbox`);
  }
  mkdirSync(`${RAW}/gml`, { recursive: true });
  writeFileSync(cacheFile, JSON.stringify(out));
  return out;
}
const gmlRaw = await gmlBuildings();
// per BIN: roof rings in local metres with z above the model building's lowest point
const GML = new Map();
for (const g of gmlRaw) {
  if (!g.bin || !g.roofs.length || !isFinite(g.zmin)) continue;
  let top = 0, minRoof = Infinity;
  const polys = g.roofs.map(rings => rings.map(r => {
    const ring = [];
    for (let k = 0; k < r.length; k += 3) {
      const [lat, lon] = lcc.inv(r[k], r[k + 1]), [e, n] = b.en(lat, lon), z = (r[k + 2] - g.zmin) * FT;
      ring.push([e, n, z]); top = Math.max(top, z); minRoof = Math.min(minRoof, z);
    }
    return ring;
  }));
  const prev = GML.get(g.bin);
  if (prev) { prev.polys.push(...polys); prev.top = Math.max(prev.top, top); prev.minRoof = Math.min(prev.minRoof, minRoof); }
  else GML.set(g.bin, { polys, top, minRoof });
}
console.log(`3D model: ${gmlRaw.length} buildings near the bbox, ${GML.size} BINs with roofs`);
// projection check against independent data: model roof vertices (EPSG:2263 → inverse LCC) must fall on the
// current WGS84 footprint of the same BIN (Empire State, BIN 1015862, printed explicitly)
{
  const byBin = new Map(B.map(x => [x.bin, x]));
  let tot = 0, inside = 0;
  for (const [bin, g] of GML) {
    const bld = byBin.get(bin);
    if (!bld || !bld.cells.length) continue;
    const own = new Set(bld.cells);
    let t = 0, ins = 0;
    for (const rings of g.polys) for (const [e, n] of rings[0]) { t++; const c = cellOf(e, n); let hit = own.has(c); if (!hit) nb4(c, (q) => { hit ||= own.has(q); }); if (hit) ins++; }
    tot += t; inside += ins;
    if (bin === '1015862') console.log(`  Empire State: ${ins}/${t} model roof vertices on its current footprint (±1 cell)`);
  }
  console.log(`  model roof vertices on the same BIN's current footprint (±1.5 m): ${(100 * inside / tot).toFixed(1)} %`);
  if (inside < 0.8 * tot) throw new Error('3D model does not line up with the footprints: projection bug?');
}
lap('3d-model');

// ------------------------------------------------------------------ 4. LiDAR (USGS 3DEP NYC 2017, EPT, EPSG:3857, m)
// Per builder cell: highest and 2nd-highest return (non-noise) and lowest ground (class 2) return.
// A return only counts for a cell's roof if it lies on that cell's own building on a 0.5 m sub-grid that is
// eroded by one sub-cell (so edge cells don't pick up a taller neighbour's roof or wall returns).
const SUB = 3;
async function lidarGrid() {
  const fpHash = createHash('sha1').update(readFileSync(`${RAW}/footprints.json`)).digest('hex').slice(0, 8);
  const cacheFile = `${RAW}/ept/grid-d${EPT_DEPTH}-r${RES}-rot${ROT}-${G.W}x${G.D}-fp${fpHash}.bin.gz`;
  if (existsSync(cacheFile)) {
    const u = gunzipSync(readFileSync(cacheFile));
    const i16 = new Int16Array(u.buffer, u.byteOffset, u.length / 2), N = G.N;
    const dec = (k) => { const a = new Float32Array(N); for (let c = 0; c < N; c++) { const v = i16[k * N + c]; a[c] = v === -32768 ? NaN : v / 10; } return a; };
    const cnt = new Uint16Array(N); for (let c = 0; c < N; c++) cnt[c] = i16[3 * N + c];
    return { top1: dec(0), top2: dec(1), gmin: dec(2), cnt };
  }
  const ept = JSON.parse(await cached(EPT + 'ept.json', `${RAW}/ept/ept.json`));
  if (ept.dataType !== 'laszip' || ept.srs.horizontal !== '3857') throw new Error('unexpected EPT format');
  const [mx0, my0] = toMerc(BBOX[0], BBOX[1]), [mx1, my1] = toMerc(BBOX[2], BBOX[3]);
  const EB = ept.bounds, hier = new Map(), nodes = [];
  const loadH = async (key) => { for (const [k, v] of Object.entries(JSON.parse(await cached(`${EPT}ept-hierarchy/${key}.json`, `${RAW}/ept/h/${key}.json`)))) if (!hier.has(k) || hier.get(k) === -1) hier.set(k, v); };
  await loadH('0-0-0-0');
  const walk = async (d, x, y, z) => {
    const key = `${d}-${x}-${y}-${z}`;
    let n = hier.get(key);
    if (n === undefined) return;
    if (n === -1) { await loadH(key); n = hier.get(key); }
    const w = (EB[3] - EB[0]) / 2 ** d, nx = EB[0] + x * w, ny = EB[1] + y * w;
    if (nx > mx1 || nx + w < mx0 || ny > my1 || ny + w < my0) return;
    if (n > 0) nodes.push({ key, n });
    if (d < EPT_DEPTH) for (let k = 0; k < 8; k++) await walk(d + 1, 2 * x + (k & 1), 2 * y + ((k >> 1) & 1), 2 * z + ((k >> 2) & 1));
  };
  await walk(0, 0, 0, 0);
  console.log(`EPT: ${nodes.length} nodes to depth ${EPT_DEPTH}, ${(nodes.reduce((s, q) => s + q.n, 0) / 1e6).toFixed(1)} M points`);
  const require = createRequire(import.meta.url);
  const { createLazPerf } = require('laz-perf');
  const L = await createLazPerf();
  const FW = G.W * SUB, FD = G.D * SUB, FB = new Int16Array(FW * FD).fill(-1);
  B.forEach((bld, k) => fillCells(bld.rings, (c) => { FB[c] = k; }, SUB));
  const own = new Int16Array(FW * FD).fill(-1); // eroded
  for (let j = 1; j < FD - 1; j++) for (let i = 1; i < FW - 1; i++) {
    const c = j * FW + i, k = FB[c];
    if (k >= 0 && FB[c - 1] === k && FB[c + 1] === k && FB[c - FW] === k && FB[c + FW] === k) own[c] = k;
  }
  const N = G.N, top1 = new Float32Array(N).fill(NaN), top2 = new Float32Array(N).fill(NaN), gmin = new Float32Array(N).fill(NaN), cnt = new Uint16Array(N);
  const hist = {}; let kept = 0, dlBytes = 0, done = 0;
  const decode = (buf) => {
    const p = L._malloc(buf.length); L.HEAPU8.set(buf, p);
    const zf = new L.LASZip(); zf.open(p, buf.length);
    const n = zf.getCount(), len = zf.getPointLength(), fmt = zf.getPointFormat();
    const sx = buf.readDoubleLE(131), sy = buf.readDoubleLE(139), sz = buf.readDoubleLE(147), ox = buf.readDoubleLE(155), oy = buf.readDoubleLE(163), oz = buf.readDoubleLE(171);
    const pt = L._malloc(len), cOff = fmt >= 6 ? 16 : 15, cMask = fmt >= 6 ? 255 : 31;
    for (let i = 0; i < n; i++) {
      zf.getPoint(pt);
      const H = L.HEAPU8, dv = new DataView(H.buffer, pt, len); // HEAP may grow: re-wrap each point
      const cls = H[pt + cOff] & cMask;
      hist[cls] = (hist[cls] || 0) + 1;
      if (cls === 7 || cls === 18) continue; // low / high noise
      const mx = dv.getInt32(0, true) * sx + ox, my = dv.getInt32(4, true) * sy + oy, Z = dv.getInt32(8, true) * sz + oz;
      if (mx < mx0 || mx > mx1 || my < my0 || my > my1) continue;
      const [lat, lon] = fromMerc(mx, my), [e, nn] = b.en(lat, lon), [x, z] = toXZ(e, nn);
      const fi = Math.floor(x / RES * SUB) - G.I0 * SUB, fj = Math.floor(z / RES * SUB) - G.J0 * SUB;
      if (fi < 0 || fj < 0 || fi >= FW || fj >= FD) continue;
      const c = Math.floor(fj / SUB) * G.W + Math.floor(fi / SUB);
      kept++;
      if (cls === 2 && !(gmin[c] <= Z)) gmin[c] = Z;
      const k = own[fj * FW + fi];
      if (k < 0 || k !== BID[c]) continue;
      if (cnt[c] < 65535) cnt[c]++;
      if (!(top1[c] >= Z)) { top2[c] = top1[c]; top1[c] = Z; } else if (!(top2[c] >= Z)) top2[c] = Z;
    }
    L._free(pt); zf.delete(); L._free(p);
  };
  let next = 0;
  const worker = async () => {
    while (next < nodes.length) {
      const { key } = nodes[next++];
      const buf = await cached(`${EPT}ept-data/${key}.laz`, `${RAW}/ept/d/${key}.laz`);
      dlBytes += buf.length;
      decode(buf);
      if (++done % 50 === 0) console.log(`  lidar ${done}/${nodes.length} nodes, ${(dlBytes / 1e6).toFixed(0)} MB, ${(kept / 1e6).toFixed(1)} M pts kept`);
    }
  };
  await Promise.all(Array.from({ length: 8 }, worker));
  console.log(`LiDAR: ${(kept / 1e6).toFixed(1)} M points in the bbox from ${(dlBytes / 1e6).toFixed(0)} MB; classes ${JSON.stringify(hist)}`);
  const i16 = new Int16Array(4 * N);
  const enc = (a, k) => { for (let c = 0; c < N; c++) i16[k * N + c] = Number.isNaN(a[c]) ? -32768 : Math.round(a[c] * 10); };
  enc(top1, 0); enc(top2, 1); enc(gmin, 2); for (let c = 0; c < N; c++) i16[3 * N + c] = Math.min(32767, cnt[c]);
  writeFileSync(cacheFile, gzipSync(Buffer.from(i16.buffer)));
  return { top1, top2, gmin, cnt };
}
const LID = await lidarGrid();
lap('lidar');

// ------------------------------------------------------------------ per-building ground + LiDAR heights
const { W: GW, D: GD } = G;
// LiDAR ground of a building: median lowest ground return in non-building cells within ~9 m of it
let gDiff = [];
for (const bld of B) {
  if (!bld.cells.length) continue;
  const g = [], seen = new Set(bld.cells);
  let ring = bld.cells;
  for (let step = 0; step < 6; step++) {
    const nxt = [];
    for (const c of ring) nb4(c, (q) => { if (!seen.has(q)) { seen.add(q); nxt.push(q); if (BID[q] < 0 && LID.gmin[q] === LID.gmin[q]) g.push(LID.gmin[q]); } });
    ring = nxt;
  }
  bld.ground = g.length >= 4 ? pct(g, 0.3) : NaN;
  if (isFinite(bld.ground) && isFinite(bld.gElev)) gDiff.push(bld.ground - bld.gElev);
}
const gOff = median(gDiff); // LiDAR vertical datum vs footprint ground_elevation (should be ~0: both NAVD88)
for (const bld of B) if (!isFinite(bld.ground)) bld.ground = isFinite(bld.gElev) ? bld.gElev + gOff : NaN;
console.log(`ground: LiDAR − footprint ground_elevation median ${gOff.toFixed(2)} m (${gDiff.length} buildings)`);

// raw LiDAR height per building cell (2nd-highest return: one stray return can't make a spike)
for (const bld of B) {
  const hs = [];
  bld.lh = new Float32Array(bld.cells.length);
  bld.cells.forEach((c, k) => {
    const z = LID.cnt[c] >= 2 ? LID.top2[c] : LID.top1[c];
    const h = z - bld.ground;
    bld.lh[k] = isFinite(h) ? h : NaN;
    if (isFinite(h)) hs.push(h);
  });
  bld.lCover = bld.cells.length ? hs.length / bld.cells.length : 0;
  bld.lTop = pct(hs, 0.98); // robust max
}

// OSM heights per cell, parts (OSMP) and parts-else-outlines (OSMA), to judge whether OSM already models a
// building the older layers miss
const OSMP = new Float32Array(G.N), OSMO = new Float32Array(G.N), OSMA = new Float32Array(G.N);
for (const el of osmB.elements) {
  const t = el.tags || {}, isPart = !!t['building:part'] && !t.building;
  if (!isPart && !t.building) continue;
  if (['roof', 'canopy', 'carport', 'no'].includes(isPart ? t['building:part'] : t.building)) continue;
  // parts with a min_height are kept here (unlike addOsmBuildings): on top of a roof they're spires/masts
  const h = osmHeight(t);
  if (!(h > 0)) continue;
  const R = isPart ? OSMP : OSMO;
  const rs = el.type === 'way' && el.geometry ? [el.geometry] : (el.members || []).filter(m => m.geometry).map(m => m.geometry);
  fillCells(rs.map(g => g.filter(Boolean).map(p => b.en(p.lat, p.lon))).filter(r => r.length >= 3), (c) => { if (h > R[c]) R[c] = h; });
}
for (let c = 0; c < G.N; c++) OSMA[c] = OSMP[c] > 0 ? OSMP[c] : OSMO[c];
lap('analysis');

// ------------------------------------------------------------------ recency / agreement decision per building
// tol: how far an older survey's top may sit from today's height_roof and still be "the same building"
const tol = (h) => Math.max(4, 0.12 * h);
const agree = (top, ref) => Math.abs(top - ref) <= tol(ref) + (top > ref ? 6 : 0); // + rooftop bulkheads / water tanks
let spires = 0;
const stats = { lidar: 0, gml: 0, osm: 0, footprint: 0, newer: 0, disagreeL: 0, disagreeG: 0 };
const disagreements = [];
for (const bld of B) {
  if (!bld.cells.length) { bld.src = 'footprint'; continue; }
  const g = GML.get(bld.bin);
  bld.gTop = g ? g.top : NaN;
  // LiDAR (flown spring 2017): building must predate it and the 2017 surface must match today's roof height
  // (or match the 2014 model of the same BIN: two independent older surveys agreeing = unchanged 2014→2017,
  // and height_roof is sometimes the main roof only; but never when today's roof is *higher* than both surveys:
  // that's a building that grew on the same BIN, e.g. Steinway Tower on Steinway Hall's)
  const lOk = bld.year <= 2016 && bld.lCover >= 0.4 && (agree(bld.lTop, bld.hRoof) ||
    (g && bld.year <= 2013 && agree(bld.lTop, g.top) && bld.hRoof <= Math.max(bld.lTop, g.top) + tol(bld.hRoof)));
  // 3D model (2014 delivery): same idea, joined by BIN
  const gOk = g && bld.year <= 2013 && agree(g.top, bld.hRoof);
  if (lOk) bld.src = 'lidar';
  else if (gOk) bld.src = 'gml';
  else {
    // newer than both surveys: OSM (mapped from current imagery, often with building:parts) if it covers the
    // footprint and its top matches height_roof; else the flat footprint at height_roof
    const hs = [];
    for (const c of bld.cells) if (OSMA[c] > 0) hs.push(OSMA[c]);
    bld.src = hs.length >= 0.7 * bld.cells.length && agree(Math.max(...hs), bld.hRoof) ? 'osm' : 'footprint';
    bld.osmMed = median(hs);
  }
  stats[bld.src]++;
  if (bld.year > 2016) stats.newer++;
  if (!lOk && bld.year <= 2016 && bld.lCover >= 0.4) stats.disagreeL++;
  if (!gOk && g && bld.year <= 2013) stats.disagreeG++;
  if (bld.hRoof > 120 && bld.src !== 'lidar') disagreements.push(`${bld.bin} y${bld.year} roof ${bld.hRoof.toFixed(0)} lidar ${bld.lTop.toFixed(0)} (cov ${bld.lCover.toFixed(2)}) model ${bld.gTop.toFixed(0)} → ${bld.src}`);
}
console.log('source per building:', JSON.stringify(stats));
if (process.env.VERBOSE) for (const s of disagreements) console.log('  tall, not LiDAR:', s);
// calibration: how well do the older layers agree with height_roof on buildings that certainly predate them?
{
  const dl = B.filter(x => x.year && x.year < 2005 && x.lCover >= 0.4 && x.hRoof > 8).map(x => x.lTop - x.hRoof);
  const dg = B.filter(x => x.year && x.year < 2005 && isFinite(x.gTop) && x.hRoof > 8).map(x => x.gTop - x.hRoof);
  console.log(`agreement on pre-2005 buildings: LiDAR−roof p10/50/90 ${[0.1, 0.5, 0.9].map(p => pct(dl, p).toFixed(1)).join('/')} m (n=${dl.length}); ` +
    `model−roof ${[0.1, 0.5, 0.9].map(p => pct(dg, p).toFixed(1)).join('/')} m (n=${dg.length})`);
}

// ------------------------------------------------------------------ LiDAR denoising (per building, in builder cells)
// 3×3 median → fill holes → snap to the building's dominant roof levels (±1.5 m) → remove specks.
function denoise(bld) {
  const { cells } = bld, n = cells.length, idx = new Map(cells.map((c, k) => [c, k]));
  let h = Float32Array.from(bld.lh);
  const around = (k, f) => { const c = cells[k], i = c % GW; for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) { if (!di && !dj) continue; if (i + di < 0 || i + di >= GW) continue; const q = idx.get(c + dj * GW + di); if (q !== undefined) f(q); } };
  // 3×3 median (only over this building's cells)
  const m = new Float32Array(n), win = [];
  for (let k = 0; k < n; k++) {
    win.length = 0; if (h[k] === h[k]) win.push(h[k]);
    around(k, (q) => { if (h[q] === h[q]) win.push(h[q]); });
    m[k] = win.length ? (win.sort((a, q) => a - q), win[win.length >> 1]) : NaN;
  }
  h = m;
  // holes: grow from neighbours
  for (let it = 0, holes = 1; holes && it < 50; it++) {
    holes = 0; const nh = Float32Array.from(h);
    for (let k = 0; k < n; k++) if (h[k] !== h[k]) {
      let s = 0, c = 0; around(k, (q) => { if (h[q] === h[q]) { s += h[q]; c++; } });
      if (c) nh[k] = s / c; else holes++;
    }
    h = nh;
  }
  for (let k = 0; k < n; k++) if (h[k] !== h[k]) h[k] = bld.hRoof;
  // dominant levels: 1 m histogram peaks holding ≥ 4 cells and ≥ 2 % of the roof
  const hist = new Map();
  for (let k = 0; k < n; k++) { const v = Math.round(h[k]); hist.set(v, (hist.get(v) || 0) + 1); }
  const minC = Math.max(4, 0.02 * n), levels = [];
  for (const [v, c] of hist) {
    if (c < minC || (hist.get(v - 1) || 0) > c || (hist.get(v + 1) || 0) >= c) continue;
    let s = 0, w = 0; for (const d of [-1, 0, 1]) { const cc = hist.get(v + d) || 0; s += (v + d) * cc; w += cc; }
    levels.push(s / w);
  }
  for (let k = 0; k < n; k++) {
    let best = Infinity, lv = NaN;
    for (const L of levels) { const d = Math.abs(h[k] - L); if (d < best) { best = d; lv = L; } }
    h[k] = Math.round(best <= 1.5 ? lv : h[k]);
  }
  // specks: connected equal-height groups under 3 cells take their neighbours' most common height
  for (let pass = 0; pass < 2; pass++) {
    const comp = new Int32Array(n).fill(-1);
    for (let k = 0; k < n; k++) {
      if (comp[k] >= 0) continue;
      const stack = [k], members = []; comp[k] = k;
      while (stack.length) { const q = stack.pop(); members.push(q); around(q, (r) => { if (comp[r] < 0 && h[r] === h[k]) { comp[r] = k; stack.push(r); } }); }
      if (members.length >= 3) continue;
      const votes = new Map();
      for (const q of members) around(q, (r) => { if (h[r] !== h[k]) votes.set(h[r], (votes.get(h[r]) || 0) + 1); });
      let bestV = h[k], bc = 0; for (const [v, c] of votes) if (c > bc) { bc = c; bestV = v; }
      for (const q of members) h[q] = bestV;
    }
  }
  // spires / masts: too thin for the 2017 point density (Empire State mast, Chrysler crown). Where OSM
  // building:parts rise > 3 m above the LiDAR roof over a small area (≤ 30 cells ≈ 70 m²), keep them.
  let top = 0; for (let k = 0; k < n; k++) top = Math.max(top, h[k]);
  const spire = []; for (let k = 0; k < n; k++) if (OSMP[cells[k]] > top + 3) spire.push(k);
  if (spire.length && spire.length <= 30) { for (const k of spire) h[k] = OSMP[cells[k]]; spires++; }
  return h;
}

// ------------------------------------------------------------------ feed the builder
// OSM: drop outlines/parts that no current NYC footprint covers (demolished or never built); OSM still wins
// where it alone has a building (rare: OSM-only structures fully inside the city's footprints are kept).
{
  const keep = [];
  let dropped = 0;
  for (const el of osmB.elements) {
    const t = el.tags || {};
    if (!t.building && !t['building:part']) { keep.push(el); continue; }
    const rs = el.type === 'way' && el.geometry ? [el.geometry] : (el.members || []).filter(m => m.geometry && m.role !== 'inner').map(m => m.geometry);
    let tot = 0, cov = 0;
    fillCells(rs.map(g => g.filter(Boolean).map(p => b.en(p.lat, p.lon))).filter(r => r.length >= 3), (c) => { tot++; if (BID[c] >= 0) cov++; });
    if (tot && cov < 0.3 * tot) { dropped++; continue; }
    keep.push(el);
  }
  const r = addOsmBuildings(b, { elements: keep }, { layer: 'osm', priority: 10 });
  console.log(`OSM: ${r.outlines} outlines, ${r.parts} parts kept; ${dropped} not on any current NYC footprint dropped`);
}
b.layer('nyc:under', { priority: 5 });
b.layer('nyc', { priority: 20 });
b.layer('gml', { priority: 30 });
b.layer('lidar', { priority: 40, maskToBuildings: true });
let lidarPts = 0, gmlSurfaces = 0;
const lidarXYZ = [];
for (const bld of B) {
  const o = b.owner(`nyc/bin/${bld.bin}`);
  if (bld.src === 'lidar') {
    b.footprint(o, bld.rings, bld.hRoof, 'nyc');
    const h = denoise(bld);
    bld.cells.forEach((c, k) => { const [e, n] = cellCentre(c); lidarXYZ.push(e, n, Math.max(2, h[k])); });
    lidarPts += bld.cells.length;
  } else if (bld.src === 'gml') {
    const g = GML.get(bld.bin);
    // under the roof surfaces: the lowest roof level (cells the 2014 roofs miss don't become a max-height wall)
    b.footprint(o, bld.rings, Math.max(2, Math.min(bld.hRoof, g.minRoof)), 'nyc');
    for (const rings of g.polys) { b.surface(o, rings, 'gml'); gmlSurfaces++; }
  } else if (bld.src === 'osm') b.footprint(o, bld.rings, Math.max(2, bld.osmMed), 'nyc:under'); // fills OSM's gaps
  else b.footprint(o, bld.rings, bld.hRoof, 'nyc');
}
b.points('lidar', Float64Array.from(lidarXYZ));
console.log(`fed: ${lidarPts} LiDAR cells, ${gmlSurfaces} model roof surfaces, ${spires} OSM spires on LiDAR roofs`);

// ------------------------------------------------------------------ 5. ground: OSM, then NYC Planimetric Database
addOsmGround(b, osmG);
const plan = {
  sidewalk: await soda('52n9-sdep', 'the_geom,feat_code,sub_code', `${RAW}/plan-sidewalk.json`),
  roadbed: await soda('i36f-5ih7', 'the_geom,feat_code,sub_code', `${RAW}/plan-roadbed.json`),
  parking: await soda('7cgt-uhhz', 'the_geom,feat_code,sub_code', `${RAW}/plan-parking.json`),
  openspace: await soda('y6ja-fw4f', 'the_geom,feat_code,sub_code,landuse,park_name', `${RAW}/plan-openspace.json`),
  hydro: await soda('pjs3-c3z5', 'the_geom,feat_code,sub_code,name', `${RAW}/plan-hydro.json`),
};
const groundKind = {
  sidewalk: () => 'sidewalk', roadbed: () => 'road', parking: () => 'parking', hydro: () => 'water',
  openspace: (r) => /plaza|mall|triangle|pedestrian|strip/i.test(r.landuse || '') ? 'plaza' : 'park',
};
for (const [k, rows] of Object.entries(plan)) {
  const kinds = {};
  for (const r of rows) {
    const rings = r.the_geom ? geomRings(r.the_geom) : [];
    if (!rings.length) continue;
    const kind = groundKind[k](r);
    kinds[kind] = (kinds[kind] || 0) + 1;
    b.groundPolygon(kind, rings);
  }
  console.log(`planimetric ${k}: ${rows.length} polygons ${JSON.stringify(kinds)}`);
}
lap('feed');

for (const [k, lat, lon] of PLACES) b.place(k, lat, lon);
const out = b.write(OUT);
lap('build');
console.log('timings:', JSON.stringify(T));

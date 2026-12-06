// Rotterdam centre from 3DBAG (LoD2.2 for every building in the Netherlands)
// with OpenStreetMap for buildings 3DBAG lacks and for the ground map.
//   node tools/build-netherlands.mjs [out.json] [--no-check]
//
// Sources (cached under data/raw/netherlands/, so re-runs are offline):
//   3DBAG tile index: WFS layer BAG3D:tiles at data.3dbag.nl/api/BAG3D/wfs (GeoJSON, EPSG:28992)
//   3DBAG tiles:      CityJSON 2.0, <version>/tiles/<z>/<x>/<y>/<z>-<x>-<y>.city.json.gz (~1 km² each)
//   OSM:              Overpass (tools/lib/osm.mjs)
// 3DBAG is EPSG:7415 = RD New (EPSG:28992) + NAP heights; RD → WGS84 below uses the
// standard RD polynomial approximation (~1 m), then CityBuilder's local projection.
import { mkdirSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';
import { CityBuilder } from './lib/citybuild.mjs';
import { cached } from './lib/net.mjs';
import { fetchOsm, addOsmBuildings, addOsmGround } from './lib/osm.mjs';

const OUT = process.argv.slice(2).find(a => !a.startsWith('--')) || 'public/rotterdam-centrum.json';
const CHECK = !process.argv.includes('--no-check');
const RAW = 'data/raw/netherlands';
const BAG_VERSION = 'v20250903';
const BAG_TILES = `https://3dbag.fsn1.your-objectstorage.com/${BAG_VERSION}/tiles`;
const BAG_WFS = 'https://data.3dbag.nl/api/BAG3D/wfs';
// [south, west, north, east]: Euromast / Centraal Station / Blaak / Kop van Zuid, ~2.65 × 3.1 km
const BBOX = [51.8995, 4.4615, 51.9275, 4.5000];
const T0 = performance.now();
const lap = (s) => console.log(`[${((performance.now() - T0) / 1000).toFixed(1)} s] ${s}`);

// ---------------------------------------------------------------- RD New ↔ WGS84
// Schreutelaar / Strang van Hees polynomial approximation (not RDNAPTRANS); ~1 m in the Randstad.
const X0 = 155000, Y0 = 463000, PHI0 = 52.15517440, LAM0 = 5.38720621;
const KP = [[0, 1, 3235.65389], [2, 0, -32.58297], [0, 2, -0.24750], [2, 1, -0.84978], [0, 3, -0.06550], [2, 2, -0.01709],
  [1, 0, -0.00738], [4, 0, 0.00530], [2, 3, -0.00039], [4, 1, 0.00033], [1, 1, -0.00012]];
const LP = [[1, 0, 5260.52916], [1, 1, 105.94684], [1, 2, 2.45656], [3, 0, -0.81885], [1, 3, 0.05594], [3, 1, -0.05607],
  [0, 1, 0.01199], [3, 2, -0.00256], [1, 4, 0.00128], [0, 2, 0.00022], [2, 0, -0.00022], [5, 0, 0.00026]];
const RP = [[0, 1, 190094.945], [1, 1, -11832.228], [2, 1, -114.221], [0, 3, -32.391], [1, 0, -0.705], [3, 1, -2.340],
  [1, 3, -0.608], [0, 2, -0.008], [2, 3, 0.148]];
const SP = [[1, 0, 309056.544], [0, 2, 3638.893], [2, 0, 73.077], [1, 2, -157.984], [3, 0, 59.788], [0, 1, 0.433],
  [2, 2, -6.439], [1, 1, -0.032], [0, 4, 0.092], [1, 4, -0.054]];
function rdToWgs(x, y) {
  const dx = (x - X0) * 1e-5, dy = (y - Y0) * 1e-5;
  let p = 0, l = 0;
  for (const [a, b, c] of KP) p += c * dx ** a * dy ** b;
  for (const [a, b, c] of LP) l += c * dx ** a * dy ** b;
  return [PHI0 + p / 3600, LAM0 + l / 3600];
}
function wgsToRd(lat, lon) {
  const f = 0.36 * (lat - PHI0), g = 0.36 * (lon - LAM0);
  let x = X0, y = Y0;
  for (const [a, b, c] of RP) x += c * f ** a * g ** b;
  for (const [a, b, c] of SP) y += c * f ** a * g ** b;
  return [x, y];
}

// ---------------------------------------------------------------- builder
const b = new CityBuilder({
  name: 'Rotterdam Centrum',
  // 3DBAG's required credit (docs.3dbag.nl/en/copyright): "© 3DBAG by tudelft3d and 3DGI"
  attribution: '© 3DBAG by tudelft3d and 3DGI (CC BY 4.0, docs.3dbag.nl/en/copyright; simplified to boxes) · © OpenStreetMap contributors (ODbL)',
  origin: { lat: 51.9120, lon: 4.4820 }, // Erasmusbrug north landing (Willemsplein)
  res: 1.5, clip: BBOX,
});
const BAG_LAYER = b.layer('3dbag', { priority: 10 });

// sanity check of the RD conversion against the Erasmusbrug pylon (51.9094 N, 4.4868 E)
{
  const [x, y] = wgsToRd(51.9094, 4.4868), [lat, lon] = rdToWgs(x, y);
  const [e, n] = b.en(lat, lon), [e0, n0] = b.en(51.9094, 4.4868);
  console.log(`RD check: Erasmusbrug pylon → RD (${x.toFixed(1)}, ${y.toFixed(1)}) → ${lat.toFixed(6)}, ${lon.toFixed(6)} (round trip ${Math.hypot(e - e0, n - n0).toFixed(3)} m)`);
}

// ---------------------------------------------------------------- 3DBAG tiles
const [rx0, ry0] = wgsToRd(BBOX[0], BBOX[1]), [rx1, ry1] = wgsToRd(BBOX[2], BBOX[3]);
const rdBox = [Math.min(rx0, rx1) - 50, Math.min(ry0, ry1) - 50, Math.max(rx0, rx1) + 50, Math.max(ry0, ry1) + 50].map(v => Math.round(v));
const idxFile = `${RAW}/3dbag-${BAG_VERSION}-tiles-${rdBox.join('_')}.json`;
const idxUrl = `${BAG_WFS}?service=WFS&version=2.0.0&request=GetFeature&typeNames=BAG3D:tiles&outputFormat=application/json&bbox=${rdBox.join(',')},EPSG:28992`;
const tileIdx = JSON.parse(await cached(idxUrl, idxFile));
const tiles = tileIdx.features.map(f => f.properties.tile_id).sort();
lap(`3DBAG ${BAG_VERSION}: ${tiles.length} tiles over RD ${rdBox.join(',')}`);

const seen = new Set();
const bagFoot = []; // LoD0 footprints in local e/n, for the OSM gap filter
const bagInfo = new Map(); // BAG pand id → { e, n, bb, h } (footprint centroid + bbox, highest roof vertex above ground)
const stat = { buildings: 0, parts: 0, roofs: 0, fallbackLod: 0, noGeom: 0, noGround: 0, outside: 0, bytes: 0 };
const [ce0, cn0] = b.en(BBOX[0], BBOX[1]), [ce1, cn1] = b.en(BBOX[2], BBOX[3]);
for (const tid of tiles) {
  const name = tid.replaceAll('/', '-');
  // the bucket serves the .gz with Content-Encoding: gzip, so fetch() usually hands us plain JSON
  const raw = await cached(`${BAG_TILES}/${tid}/${name}.city.json.gz`, `${RAW}/3dbag-${BAG_VERSION}/${name}.city.json`);
  stat.bytes += raw.length;
  const cj = JSON.parse(raw[0] === 0x1f && raw[1] === 0x8b ? gunzipSync(raw) : raw);
  const [sx, sy, sz] = cj.transform.scale, [tx, ty, tz] = cj.transform.translate;
  const V = cj.vertices, nv = V.length;
  const E = new Float64Array(nv), N = new Float64Array(nv), Z = new Float64Array(nv), done = new Uint8Array(nv);
  const vert = (i) => {
    if (!done[i]) {
      const v = V[i], [lat, lon] = rdToWgs(v[0] * sx + tx, v[1] * sy + ty);
      [E[i], N[i]] = b.en(lat, lon); Z[i] = v[2] * sz + tz; done[i] = 1;
    }
    return i;
  };
  const CO = cj.CityObjects;
  for (const [id, o] of Object.entries(CO)) {
    if (o.type !== 'Building' || seen.has(id)) continue;
    seen.add(id);
    const a = o.attributes || {};
    // LoD0 footprint: bbox test + gap mask
    const g0 = (o.geometry || []).find(g => g.lod === '0');
    let foot = null;
    if (g0) {
      foot = g0.boundaries.flatMap(s => s.map(r => r.map(i => { vert(i); return [E[i], N[i]]; })));
      let inside = false;
      for (const r of foot) for (const [e, n] of r) if (e >= ce0 - 30 && e <= ce1 + 30 && n >= cn0 - 30 && n <= cn1 + 30) { inside = true; break; }
      if (!inside) { stat.outside++; continue; }
      bagFoot.push(foot);
      let se = 0, sn = 0, k = 0;
      const bb = [Infinity, Infinity, -Infinity, -Infinity];
      for (const [e, n] of foot[0]) {
        se += e; sn += n; k++;
        bb[0] = Math.min(bb[0], e); bb[1] = Math.min(bb[1], n); bb[2] = Math.max(bb[2], e); bb[3] = Math.max(bb[3], n);
      }
      bagInfo.set(id.replace('NL.IMBAG.Pand.', ''), { e: se / k, n: sn / k, bb, h: 0 });
    }
    let ground = a.b3_h_maaiveld;
    if (!(typeof ground === 'number' && isFinite(ground))) {
      stat.noGround++;
      ground = Infinity; // fall back to the lowest vertex of the model
      for (const cid of o.children || []) for (const g of CO[cid]?.geometry || []) for (const sh of g.type === 'Solid' ? g.boundaries : [g.boundaries])
        for (const s of sh) for (const r of s) for (const i of r) { vert(i); ground = Math.min(ground, Z[i]); }
      if (!isFinite(ground)) { stat.noGeom++; continue; }
    }
    const owner = b.owner(`3dbag/${id.replace('NL.IMBAG.Pand.', '')}`);
    const info = bagInfo.get(id.replace('NL.IMBAG.Pand.', ''));
    let any = false;
    for (const cid of o.children || []) {
      const c = CO[cid];
      if (!c || !c.geometry) continue;
      const geoms = c.geometry;
      const g = geoms.find(x => x.lod === '2.2') || geoms.find(x => x.lod === '1.3') || geoms.find(x => x.lod === '1.2');
      if (!g) continue;
      if (g.lod !== '2.2') stat.fallbackLod++;
      stat.parts++;
      const surfs = g.semantics?.surfaces || [];
      const shells = g.type === 'Solid' ? g.boundaries : [g.boundaries];
      const vals = g.semantics ? (g.type === 'Solid' ? g.semantics.values : [g.semantics.values]) : null;
      shells.forEach((sh, si) => sh.forEach((s, k) => {
        const st = vals ? surfs[vals[si]?.[k]]?.type : null;
        if (st === 'WallSurface' || st === 'GroundSurface' || st === 'OuterCeilingSurface' || st === 'ClosureSurface') return;
        const rings = s.map(r => r.map(i => { vert(i); return [E[i], N[i], Z[i] - ground]; }));
        if (rings[0].length < 3) return;
        b.surface(owner, rings, BAG_LAYER); // vertical faces are dropped by the builder
        if (info) for (const p of rings[0]) info.h = Math.max(info.h, p[2]);
        stat.roofs++; any = true;
      }));
    }
    if (any) stat.buildings++; else stat.noGeom++;
  }
}
lap(`3DBAG: ${stat.buildings} buildings, ${stat.parts} parts, ${stat.roofs} roof surfaces ` +
  `(${stat.fallbackLod} parts without LoD2.2, ${stat.noGeom} without geometry, ${stat.noGround} without b3_h_maaiveld, ` +
  `${stat.outside} outside the box); ${(stat.bytes / 1e6).toFixed(1)} MB of tiles`);

// ---------------------------------------------------------------- OSM
// Library workaround: osm.mjs treats every relation member way as its own ring, but
// big multipolygons (the Nieuwe Maas, harbours) are split into open ways. Join them
// into closed rings first (per role), otherwise the river fills along chords.
function joinRelations(osm) {
  const key = (p) => `${p.lat},${p.lon}`;
  for (const el of osm.elements) {
    if (el.type !== 'relation' || !el.members) continue;
    const out = [];
    for (const role of ['outer', 'inner', '']) {
      const ways = el.members.filter(m => (m.role || '') === role && m.type === 'way' && m.geometry?.length >= 2)
        .map(m => m.geometry.filter(Boolean)).filter(g => g.length >= 2);
      const open = [];
      for (const g of ways) (key(g[0]) === key(g.at(-1)) && g.length >= 4 ? out.push({ type: 'way', role, geometry: g }) : open.push(g));
      while (open.length) {
        let ring = open.pop();
        for (let grown = true; grown && key(ring[0]) !== key(ring.at(-1));) {
          grown = false;
          for (let k = 0; k < open.length; k++) {
            const g = open[k], e = key(ring.at(-1));
            if (key(g[0]) === e) ring = ring.concat(g.slice(1));
            else if (key(g.at(-1)) === e) ring = ring.concat(g.slice(0, -1).reverse());
            else if (key(g.at(-1)) === key(ring[0])) ring = g.concat(ring.slice(1));
            else if (key(g[0]) === key(ring[0])) ring = g.slice(1).reverse().concat(ring);
            else continue;
            open.splice(k, 1); grown = true; break;
          }
        }
        if (ring.length >= 3) out.push({ type: 'way', role, geometry: ring }); // unclosed leftovers get closed implicitly
      }
    }
    el.members = out;
  }
  return osm;
}

const osmB = joinRelations(await fetchOsm(BBOX, 'buildings', `${RAW}/osm-rotterdam-buildings.json`));
const osmG = joinRelations(await fetchOsm(BBOX, 'ground', `${RAW}/osm-rotterdam-ground.json`));
lap(`OSM: ${osmB.elements.length} building elements, ${osmG.elements.length} ground elements`);

// OSM buildings only where 3DBAG has nothing: rasterise the 3DBAG footprints at 1 m
// and drop OSM outlines/parts that are more than 25 % covered (otherwise slightly
// offset OSM outlines leave fringes at OSM heights around every 3DBAG building).
const GR = 1, gE0 = ce0 - 50, gN0 = cn0 - 50, GW = Math.ceil((ce1 - ce0 + 100) / GR), GD = Math.ceil((cn1 - cn0 + 100) / GR);
const cover = new Uint8Array(GW * GD);
function scan(rings, cb) { // even-odd scanline over local e/n rings on the 1 m mask grid
  const segs = [];
  for (const r of rings) for (let i = 0; i < r.length; i++) {
    const p = r[i], q = r[(i + 1) % r.length];
    segs.push([(p[0] - gE0) / GR, (p[1] - gN0) / GR, (q[0] - gE0) / GR, (q[1] - gN0) / GR]);
  }
  let lo = Infinity, hi = -Infinity;
  for (const s of segs) { lo = Math.min(lo, s[1], s[3]); hi = Math.max(hi, s[1], s[3]); }
  const xs = [];
  for (let j = Math.max(0, Math.floor(lo)); j <= Math.min(GD - 1, Math.ceil(hi)); j++) {
    const yc = j + 0.5;
    xs.length = 0;
    for (const [ax, ay, bx, by] of segs) if ((ay <= yc) !== (by <= yc)) xs.push(ax + (yc - ay) * (bx - ax) / (by - ay));
    xs.sort((u, v) => u - v);
    for (let k = 0; k + 1 < xs.length; k += 2)
      for (let i = Math.max(0, Math.ceil(xs[k] - 0.5)); i <= Math.min(GW - 1, Math.floor(xs[k + 1] - 0.5)); i++) cb(j * GW + i);
  }
}
for (const f of bagFoot) scan(f, (c) => { cover[c] = 1; });
const osmRings = (el) => (el.type === 'way' ? [el.geometry] : (el.members || []).filter(m => m.role !== 'inner').map(m => m.geometry))
  .filter(g => g && g.length >= 3).map(g => g.filter(Boolean).map(p => b.en(p.lat, p.lon)));
// RD conversion check against independent data: OSM-NL buildings carry ref:bag, so
// their outline centroids should sit on top of the matching 3DBAG LoD0 footprints.
{
  const d = [];
  for (const el of osmB.elements) {
    const ref = el.tags?.['ref:bag'], m = ref && bagInfo.get(ref.padStart(16, '0'));
    if (!m || el.type !== 'way' || !el.geometry) continue;
    const g = el.geometry.slice(0, -1);
    let se = 0, sn = 0;
    for (const p of g) { const [e, n] = b.en(p.lat, p.lon); se += e; sn += n; }
    d.push([se / g.length - m.e, sn / g.length - m.n]);
  }
  const med = (a) => a.sort((u, v) => u - v)[a.length >> 1];
  console.log(`RD check vs OSM ref:bag outlines: ${d.length} matched, median offset east ${med(d.map(x => x[0])).toFixed(2)} m, ` +
    `north ${med(d.map(x => x[1])).toFixed(2)} m, median distance ${med(d.map(x => Math.hypot(...x))).toFixed(2)} m`);
}
// 51.9094 N 4.4868 E, moved onto the deck centreline (OSM Erasmusbrug ways): the shaft above the deck is centred on it
const ERASMUS_PYLON = b.en(51.9094, 4.4866);
const keptOsm = [], gapStats = { covered: 0, piers: 0, kept: 0 };
for (const el of osmB.elements) {
  const t = el.tags || {};
  if (t['bridge:support'] === 'pier') { gapStats.piers++; continue; } // no deck in a heightfield: lone piers just litter the river
  const rs = osmRings(el);
  if (!rs.length) continue;
  let tot = 0, cov = 0;
  scan(rs, (c) => { tot++; cov += cover[c]; });
  if (tot === 0) { const [e, n] = rs[0][0], c = Math.floor((n - gN0) / GR) * GW + Math.floor((e - gE0) / GR); tot = 1; cov = cover[c] || 0; }
  if (cov / tot > 0.25) { gapStats.covered++; continue; }
  keptOsm.push(el); gapStats.kept++;
}
const osmGap = addOsmBuildings(b, { elements: keptOsm }, { layer: 'osm', priority: 0 });
console.log('  tallest OSM-only:', keptOsm.map(el => [parseFloat(el.tags.height) || 0, el.tags.name || el.tags['building:part'] && 'part' || el.tags.building, el.type[0] + el.id])
  .sort((u, v) => v[0] - u[0]).slice(0, 6).map(x => x.join(' ')).join(', '));
lap(`OSM gap fill: kept ${gapStats.kept} (${osmGap.outlines} outlines, ${osmGap.parts} parts), dropped ${gapStats.covered} covered by 3DBAG, ${gapStats.piers} bridge piers`);
addOsmGround(b, osmG);
// Library workaround: addOsmGround paints water last, which hides every bridge deck
// (Erasmusbrug, Willemsbrug and all the canal bridges). Repaint bridge ways on top.
{
  const W = { trunk: 14, primary: 13, secondary: 12, tertiary: 10, residential: 8, unclassified: 7, service: 5, living_street: 6 };
  const WALK = { pedestrian: 6, footway: 3, cycleway: 3, path: 2.5, steps: 3 };
  const lines = [];
  for (const el of osmG.elements) {
    const t = el.tags || {};
    if (el.type !== 'way' || !el.geometry || !t.highway || !t.bridge || t.bridge === 'no') continue;
    const road = W[t.highway.replace('_link', '')], w = parseFloat(t.width) || road || WALK[t.highway];
    if (w) lines.push({ kind: road ? 'road' : 'sidewalk', pts: el.geometry.filter(Boolean).map(p => b.en(p.lat, p.lon)), w });
  }
  for (const kind of ['sidewalk', 'road']) for (const l of lines) if (l.kind === kind) b.groundLine(kind, l.pts, l.w);
  console.log(`  repainted ${lines.length} bridge ways over the water`);
}

// Erasmusbrug's pylon ("De Zwaan", 139 m) is neither a BAG building nor an OSM building
// outline, and it is the best swing anchor on the river: add its upper shaft by hand
// as a 6 × 6 m column (the deck and the splayed legs can't exist in a heightfield).
{
  const [pe, pn] = ERASMUS_PYLON, a = 40 * Math.PI / 180; // square's u axis along the deck (bearing ~130°, NW–SE)
  const ring = [[-3, -3], [3, -3], [3, 3], [-3, 3]].map(([u, v]) => [pe + u * Math.cos(a) + v * Math.sin(a), pn - u * Math.sin(a) + v * Math.cos(a)]);
  b.layer('manual', { priority: 20 });
  b.footprint(b.owner('manual/erasmusbrug-pylon', { color: '#dfe6ea' }), [ring], 139, 'manual');
}

// ---------------------------------------------------------------- places
const PLACES = [
  ['Erasmusbrug', 51.9120, 4.4820],        // north landing, Willemsplein
  ['De Rotterdam', 51.9067, 4.4881],
  ['Markthal', 51.9200, 4.4869],
  ['Kubuswoningen', 51.9201, 4.4905],
  ['Rotterdam Centraal', 51.9240, 4.4690],
  ['Stadhuis Coolsingel', 51.9224, 4.4795],
  ['Euromast', 51.9054, 4.4666],
  ['Wilhelminapier', 51.9045, 4.4846],     // Wilhelminakade near the pier tip (Hotel New York, World Port Center)
];
for (const [k, lat, lon] of PLACES) b.place(k, lat, lon);

mkdirSync('public', { recursive: true });
const out = b.write(OUT);
lap('written');

// ---------------------------------------------------------------- checks
if (CHECK) {
  const { World } = await import('../src/world.js');
  const THREE = await import('three');
  const t = performance.now();
  const w = new World(null, null, out);
  let top = null;
  for (const bx of w.boxes) if (!top || bx.max.y > top.max.y) top = bx;
  const ra = out.rotationDeg * Math.PI / 180, ca = Math.cos(ra), sa = Math.sin(ra);
  const toXZ = (lat, lon) => { const [e, n] = b.en(lat, lon); return [e * ca - n * sa, -(e * sa + n * ca)]; };
  const [tlat, tlon] = (() => { const x = (top.min.x + top.max.x) / 2, z = (top.min.z + top.max.z) / 2; return b.latlon(x * ca - z * sa, -x * sa - z * ca); })();
  console.log(`world: ${w.boxes.length} boxes in ${(performance.now() - t).toFixed(0)} ms; tallest ${top.max.y} m at ${tlat.toFixed(5)}, ${tlon.toFixed(5)}`);
  for (const [k, [x, z]] of Object.entries(out.places)) {
    const p = w.findOpen(x, z);
    const moved = Math.hypot(p.x - x, p.z - z);
    const up = w.raycast(new THREE.Vector3(p.x, 1, p.z), new THREE.Vector3(0, 1, 0), 1000, 0, false);
    console.log(`  ${k.padEnd(20)} open spot ${moved < 119 ? 'yes' : 'NO '} (moved ${moved.toFixed(1)} m), sky ${up ? 'BLOCKED' : 'clear'}`);
  }
  const maxNear = (lat, lon, r) => {
    const [x, z] = toXZ(lat, lon);
    let h = 0;
    for (const bx of w.boxes) {
      const dx = Math.max(bx.min.x - x, 0, x - bx.max.x), dz = Math.max(bx.min.z - z, 0, z - bx.max.z);
      if (dx * dx + dz * dz <= r * r) h = Math.max(h, bx.max.y);
    }
    return h;
  };
  // positions: OSM outline centroids of the named buildings; Delftse Poort's 151 m tower
  // is the far corner of a 118 × 109 m complex (its second tower is 93 m), hence the radius
  for (const [k, lat, lon, ref, R] of [
    ['Maastoren', 51.90881, 4.49341, 165, 30], ['De Rotterdam', 51.90667, 4.48812, 149, 30], ['Markthal', 51.92011, 4.48687, 40, 30],
    ['Delftse Poort', 51.92379, 4.47197, 151, 60], ['Zalmhaven', 51.91035, 4.48070, 215, 30], ['Euromast', 51.90540, 4.46661, 185, 30],
    ['Erasmusbrug pylon', 51.9094, 4.4868, 139, 30],
  ]) {
    const [e, n] = b.en(lat, lon);
    let bag = 0;
    for (const m of bagInfo.values()) {
      const dx = Math.max(m.bb[0] - e, 0, e - m.bb[2]), dn = Math.max(m.bb[1] - n, 0, n - m.bb[3]);
      if (Math.hypot(dx, dn) <= R && m.h > bag) bag = m.h;
    }
    console.log(`  ${k.padEnd(18)} max box within ${R} m: ${String(maxNear(lat, lon, R)).padStart(4)} m  ` +
      `(3DBAG LoD2.2 top nearby: ${bag ? bag.toFixed(1) + ' m' : 'none'}; published ≈ ${ref} m)`);
  }
}
lap('done');

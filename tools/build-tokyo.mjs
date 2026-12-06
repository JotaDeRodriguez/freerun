// Nishi-Shinjuku + Shinjuku station from Project PLATEAU (MLIT) CityGML, OSM underneath.
//   node tools/build-tokyo.mjs [out.json]
//
// Source: the current PLATEAU release for these wards is the Tokyo Metropolitan
// Government's per-ward FY2025 CityGML (spec 5.0; LOD2.2 in the urban-renewal
// areas, LOD1 everywhere). The 23-ku-wide 13100 datasets are older (2020–2023).
// Building files are per JIS X 0410 3rd-order mesh (~1 km) and every ward zip
// that touches a mesh carries the same full-mesh file, so each mesh is read out
// of the first zip that has it, with HTTP Range requests (RemoteZip), and kept in
// data/raw/tokyo/. Mesh → file listing: https://api.plateau.reearth.io/datacatalog/citygml/m:<mesh>
//
// EPSG:6697: posList is "lat lon height" (JGD2011 + TP). Per building the highest
// LOD present wins (LOD4/3 if ever present, else LOD2 boundary surfaces +
// outer installations, else the LOD1 solid); heights are made relative to that
// building's lowest vertex. Non-vertical faces go to CityBuilder.surface, so real
// roof shapes come through. OSM buildings are added only where PLATEAU has
// (almost) nothing (newer towers, kiosks); OSM ground paints streets/parks/water.
// Second run: everything comes from data/raw/tokyo/ (~600 MB), ~6 s.
import { existsSync, readFileSync, statSync } from 'node:fs';
import { CityBuilder } from './lib/citybuild.mjs';
import { RemoteZip } from './lib/net.mjs';
import { fetchOsm, addOsmBuildings, addOsmGround } from './lib/osm.mjs';

const OUT = process.argv[2] || 'public/tokyo-shinjuku.json';
const RAW = 'data/raw/tokyo';
const T0 = performance.now();
const lap = (s) => console.log(`[${((performance.now() - T0) / 1000).toFixed(1)} s] ${s}`);

// zips, in preference order (all FY2025, spec 5.0)
const ZIPS = [
  'https://assets.cms.plateau.reearth.io/assets/84/48ebed-93d8-4196-bdda-e1db9590d3d1/13104_shinjuku-ku_pref_2025_citygml_1_op.zip',
  'https://assets.cms.plateau.reearth.io/assets/fd/21cbf7-ee57-42bb-a445-ea9c46f8c1b3/13113_shibuya-ku_pref_2025_citygml_1_op.zip',
];

// stage extent [south, west, north, east]: Shinjuku Central Park / Park Tower in the
// west, Kabukicho in the north, Shinjuku Gyoen in the east, Docomo Tower in the south
const CLIP = [35.6790, 139.6876, 35.6995, 139.7160];
const ORIGIN = { lat: 35.6900, lon: 139.7004 }; // Shinjuku station

// JIS X 0410 3rd-order mesh code of a point
function mesh3(lat, lon) {
  const p = Math.floor(lat * 1.5), u = Math.floor(lon - 100);
  const q = Math.floor((lat * 1.5 - p) * 8), v = Math.floor((lon - 100 - u) * 8);
  const r = Math.floor(((lat * 1.5 - p) * 8 - q) * 10), w = Math.floor(((lon - 100 - u) * 8 - v) * 10);
  return `${p}${u}${q}${v}${r}${w}`;
}
const meshes = new Set();
for (let lat = CLIP[0]; lat <= CLIP[2] + 1e-9; lat += 0.002) for (let lon = CLIP[1]; lon <= CLIP[3] + 1e-9; lon += 0.002) meshes.add(mesh3(Math.min(lat, CLIP[2]), Math.min(lon, CLIP[3])));
for (const [lat, lon] of [[CLIP[0], CLIP[1]], [CLIP[0], CLIP[3]], [CLIP[2], CLIP[1]], [CLIP[2], CLIP[3]]]) meshes.add(mesh3(lat, lon));
const MESHES = [...meshes].sort();
lap(`meshes: ${MESHES.join(' ')}`);

// ------------------------------------------------------------ download (cached)
const gmlPath = (m) => `${RAW}/${m}_bldg_6697_op.gml`;
const zipCache = new Map();
async function openZip(url) {
  if (!zipCache.has(url)) zipCache.set(url, RemoteZip.open(url));
  return zipCache.get(url);
}
const files = [];
for (const m of MESHES) {
  const f = gmlPath(m);
  if (existsSync(f)) { files.push({ m, f, src: 'cache' }); continue; }
  let got = false;
  for (const url of ZIPS) {
    const z = await openZip(url);
    const e = z.entries.find(e => e.name.endsWith(`udx/bldg/${m}_bldg_6697_op.gml`));
    if (!e) continue;
    const t = performance.now();
    await z.readCached(e, f);
    console.log(`  ${m} ← ${url.split('/').pop()} (${(e.csize / 1e6).toFixed(1)} MB zipped, ${(e.size / 1e6).toFixed(0)} MB) ${((performance.now() - t) / 1000).toFixed(1)} s`);
    files.push({ m, f, src: url.split('/').pop() });
    got = true;
    break;
  }
  if (!got) console.log(`  ${m}: no building file in any zip (outside the wards?) — OSM only there`);
}
lap(`PLATEAU files: ${files.map(x => `${x.m}${x.src === 'cache' ? '' : '*'}`).join(' ')} (* = downloaded now)`);

// ------------------------------------------------------------ builder
const b = new CityBuilder({
  name: 'Shinjuku, Tokyo',
  attribution: '3D city model: Project PLATEAU (MLIT Japan) — 3D都市モデル（Project PLATEAU）新宿区・渋谷区（2025年度）, ' +
    'CC BY 4.0, processed/modified · © OpenStreetMap contributors (ODbL)',
  origin: ORIGIN, clip: CLIP,
});
b.layer('plateau', { priority: 20 });
const [ce0, cn0] = b.en(CLIP[0], CLIP[1]), [ce1, cn1] = b.en(CLIP[2], CLIP[3]);

// 1 m coverage mask of PLATEAU roofs (to keep OSM only where PLATEAU has nothing)
const MR = 1, MW = Math.ceil((ce1 - ce0) / MR) + 41, MD = Math.ceil((cn1 - cn0) / MR) + 41;
const mask = new Uint8Array(MW * MD);
const mx = (e) => (e - ce0) / MR + 20, my = (n) => (n - cn0) / MR + 20;
function scan(rings, cb) { // even-odd scanline over mask cells
  let lo = Infinity, hi = -Infinity;
  const segs = [];
  for (const r of rings) for (let i = 0; i < r.length; i++) {
    const a = r[i], c = r[(i + 1) % r.length];
    const ax = mx(a[0]), ay = my(a[1]), bx = mx(c[0]), by = my(c[1]);
    segs.push([ax, ay, bx, by]); lo = Math.min(lo, ay, by); hi = Math.max(hi, ay, by);
  }
  const xs = [];
  for (let j = Math.max(0, Math.floor(lo)); j <= Math.min(MD - 1, Math.ceil(hi)); j++) {
    const yc = j + 0.5; xs.length = 0;
    for (const [ax, ay, bx, by] of segs) if ((ay <= yc) !== (by <= yc)) xs.push(ax + (yc - ay) * (bx - ax) / (by - ay));
    xs.sort((a, c) => a - c);
    for (let k = 0; k + 1 < xs.length; k += 2)
      for (let i = Math.max(0, Math.ceil(xs[k] - 0.5)); i <= Math.min(MW - 1, Math.floor(xs[k + 1] - 0.5)); i++) cb(j * MW + i);
  }
}

// ------------------------------------------------------------ CityGML parsing
// One <core:cityObjectMember> at a time (Buffer.indexOf → small strings), then a
// tag-stack scan collecting polygons with their LOD / surface type context.
const TAG = /<(\/?)([A-Za-z_][\w.-]*(?::[\w.-]+)?)((?:[^>"']|"[^"]*"|'[^']*')*?)(\/?)>/g;
const SURF = /^bldg:(RoofSurface|WallSurface|GroundSurface|ClosureSurface|OuterCeilingSurface|OuterFloorSurface)$/;
const SKIPCTX = /^bldg:(interiorRoom|Room|interiorBuildingInstallation|IntBuildingInstallation|opening|Window|Door|interiorFurniture)$/;

function parseBuilding(s) {
  const id = (s.match(/<bldg:Building\s+gml:id="([^"]+)"/) || [])[1] || 'anon';
  const name = (s.match(/<gml:name[^>]*>([^<]*)</) || [])[1] || '';
  const mh = parseFloat((s.match(/<bldg:measuredHeight[^>]*>([^<]+)</) || [])[1]);
  const stack = [];
  const polys = [];
  let cur = null;
  TAG.lastIndex = 0;
  let m;
  while ((m = TAG.exec(s))) {
    const [, close, tag, , self] = m;
    if (close) {
      // pop to the matching tag
      let k = stack.length - 1;
      while (k >= 0 && stack[k] !== tag) k--;
      if (k >= 0) stack.length = k;
      if ((tag === 'gml:Polygon' || tag === 'gml:Triangle') && cur) { if (cur.rings.length) polys.push(cur); cur = null; }
      continue;
    }
    if (self) continue;
    stack.push(tag);
    if (tag === 'gml:Polygon' || tag === 'gml:Triangle') {
      let lod = -1, kind = '', inst = false, skip = false;
      for (let k = stack.length - 1; k >= 0; k--) {
        const t = stack[k];
        if (lod < 0) { const lm = /^bldg:lod(\d)/.exec(t); if (lm) lod = +lm[1]; }
        if (!kind) { const sm = SURF.exec(t); if (sm) kind = sm[1]; }
        if (t === 'bldg:BuildingInstallation') inst = true;
        if (SKIPCTX.test(t)) skip = true;
      }
      cur = skip || lod < 1 ? { skip: true, rings: [] } : { lod, kind, inst, rings: [] };
    } else if (tag === 'gml:posList' && cur && !cur.skip) {
      const end = s.indexOf('<', TAG.lastIndex);
      const v = s.slice(TAG.lastIndex, end).trim().split(/\s+/);
      const ring = [];
      for (let k = 0; k + 2 < v.length; k += 3) ring.push([+v[k], +v[k + 1], +v[k + 2]]);
      if (ring.length > 3) { const a = ring[0], z = ring.at(-1); if (a[0] === z[0] && a[1] === z[1] && a[2] === z[2]) ring.pop(); }
      if (ring.length >= 3) cur.rings.push(ring);
      TAG.lastIndex = end;
    }
  }
  return { id, name, mh, polys: polys.filter(p => !p.skip) };
}

const stats = { buildings: 0, outside: 0, lod: [0, 0, 0, 0, 0], polys: 0, noGeom: 0 };
const named = []; // { name, mh, top, lat, lon, lod }
for (const { m, f } of files) {
  const t = performance.now();
  const buf = readFileSync(f);
  const OPEN = Buffer.from('<core:cityObjectMember'), CLOSE = Buffer.from('</core:cityObjectMember>');
  let p = buf.indexOf(OPEN), n = 0;
  while (p >= 0) {
    const q = buf.indexOf(CLOSE, p);
    if (q < 0) break;
    const s = buf.toString('utf8', p, q);
    p = buf.indexOf(OPEN, q);
    if (!s.includes('<bldg:Building')) continue;
    n++; stats.buildings++;
    const bd = parseBuilding(s);
    if (!bd.polys.length) { stats.noGeom++; continue; }
    let lod = 0;
    for (const pl of bd.polys) lod = Math.max(lod, pl.lod);
    const use = bd.polys.filter(pl => pl.lod === lod);
    // quick reject: entirely outside the clip box
    let la0 = Infinity, la1 = -Infinity, lo0 = Infinity, lo1 = -Infinity;
    for (const pl of use) for (const q3 of pl.rings[0]) {
      if (q3[0] < la0) la0 = q3[0]; if (q3[0] > la1) la1 = q3[0]; if (q3[1] < lo0) lo0 = q3[1]; if (q3[1] > lo1) lo1 = q3[1];
    }
    if (la1 < CLIP[0] || la0 > CLIP[2] || lo1 < CLIP[1] || lo0 > CLIP[3]) { stats.outside++; continue; }
    // ground: lowest vertex of the building's own shell (installations excluded unless that's all there is)
    let g = Infinity, top = -Infinity;
    const shell = use.some(pl => !pl.inst) ? use.filter(pl => !pl.inst) : use;
    for (const pl of shell) for (const r of pl.rings) for (const q3 of r) if (q3[2] < g) g = q3[2];
    stats.lod[lod]++;
    const o = b.owner(`plateau/${bd.id}`);
    for (const pl of use) {
      if (pl.kind === 'GroundSurface' || pl.kind === 'ClosureSurface') continue;
      const rings = pl.rings.map(r => r.map(([lat, lon, h]) => { const [e, nn] = b.en(lat, lon); return [e, nn, Math.max(0, h - g)]; }));
      for (const r of rings) for (const q3 of r) if (q3[2] > top) top = q3[2];
      const before = b.prims.length;
      b.surface(o, rings, 'plateau');
      if (b.prims.length > before) { stats.polys++; scan(rings, (c) => { mask[c] = 1; }); }
    }
    if (bd.name || bd.mh > 150 || top > 150) {
      const [la, lo] = [(la0 + la1) / 2, (lo0 + lo1) / 2];
      named.push({ name: bd.name, mh: bd.mh, top, lat: la, lon: lo, lod });
    }
  }
  console.log(`  ${m}: ${n} buildings, ${((performance.now() - t) / 1000).toFixed(1)} s`);
}
lap(`PLATEAU: ${stats.buildings} buildings read, ${stats.outside} outside the clip, ${stats.noGeom} without geometry; ` +
  `in: LOD1 ${stats.lod[1]}, LOD2 ${stats.lod[2]}, LOD3 ${stats.lod[3]}, LOD4 ${stats.lod[4]}; ${stats.polys} non-vertical faces`);
named.sort((a, c) => c.top - a.top);
console.log('  tallest PLATEAU buildings (geometry top above own lowest vertex | measuredHeight):');
for (const x of named.slice(0, 15)) console.log(`    ${x.top.toFixed(1).padStart(6)} m | ${String(x.mh).padStart(5)}  LOD${x.lod} ${x.name || '(unnamed)'} @ ${x.lat.toFixed(5)}, ${x.lon.toFixed(5)}`);

// ------------------------------------------------------------ OSM
const OB = [CLIP[0] - 0.001, CLIP[1] - 0.001, CLIP[2] + 0.001, CLIP[3] + 0.001].map(v => +v.toFixed(4));
const osmB = await fetchOsm(OB, 'buildings', `${RAW}/osm-buildings.json`);
const osmG = await fetchOsm(OB, 'ground', `${RAW}/osm-ground.json`);
lap(`OSM: ${osmB.elements.length} building elements, ${osmG.elements.length} ground elements`);
// keep OSM buildings only where PLATEAU has (almost) nothing — PLATEAU covers every
// building in its meshes, so this mostly fills mesh gaps and post-survey buildings
let kept = 0, dropped = 0;
const fill = [];
for (const el of osmB.elements) {
  const geoms = el.type === 'way' ? [el.geometry] : (el.members || []).filter(mm => mm.role === 'outer').map(mm => mm.geometry);
  const rings = geoms.filter(Boolean).map(gm => gm.filter(Boolean).map(pt => b.en(pt.lat, pt.lon))).filter(r => r.length >= 3);
  if (!rings.length) continue;
  let tot = 0, cov = 0;
  scan(rings, (c) => { tot++; if (mask[c]) cov++; });
  if (tot && cov / tot < 0.3) {
    fill.push(el); kept++;
    if (process.env.DEBUG_OSM) console.log('   osm fill', el.type, el.id, tot, 'm²', cov, JSON.stringify(el.tags));
  } else dropped++;
}
// gap fill goes into the PLATEAU layer itself (max wins per cell), so e.g. a tower PLATEAU
// lacks still rises above a PLATEAU podium; its parts land one priority higher
const r = addOsmBuildings(b, { elements: fill }, { layer: 'plateau', priority: 20 });
lap(`OSM buildings: ${kept} kept as gap fill (${r.outlines} outlines, ${r.parts} parts), ${dropped} dropped (covered by PLATEAU)`);
addOsmGround(b, osmG);

// ------------------------------------------------------------ places
const PLACES = [
  ['Shinjuku Station', 35.6903, 139.6996],
  ['Tokyo Metropolitan Govt Bldg', 35.6896, 139.6921],
  ['Mode Gakuen Cocoon Tower', 35.6917, 139.6966],
  ['Shinjuku Park Tower', 35.6857, 139.6906],
  ['Kabukicho', 35.6950, 139.7015],
  ['Shinjuku Gyoen', 35.6852, 139.7100],
  ['Docomo Tower', 35.6836, 139.7020],
  ['Shinjuku Central Park', 35.6903, 139.6890],
];
for (const [k, lat, lon] of PLACES) b.place(k, lat, lon);

b.write(OUT);
lap(`done (${(statSync(OUT).size / 1e6).toFixed(2)} MB)`);

// Berlin Mitte from the official LoD2 building model (Senatsverwaltung für
// Stadtentwicklung, Bauen und Wohnen / Geoportal Berlin, CityGML 1.0,
// EPSG:25833 + DHHN2016, licence dl-de/zero-2-0), with OSM buildings as a
// gap filler and OSM ground classes.
//   node tools/build-berlin.mjs [out.json]
//   BERLIN_TV_SPHERE=1  also build the Fernsehturm sphere (as a 32 m column: the
//                       world is a y=0 heightfield, so it can't overhang the shaft)
//
// Source: INSPIRE ATOM feed https://gdi.berlin.de/data/a_lod2/atom → 0.atom →
// 1 × 1 km zips LoD2_<E km>_<N km>.zip (one CityGML .xml each, ~3–7 MB zipped).
// Everything downloaded is cached in data/raw/berlin/.
import { existsSync, readFileSync } from 'node:fs';
import { inflateRawSync } from 'node:zlib';
import { CityBuilder } from './lib/citybuild.mjs';
import { cached } from './lib/net.mjs';
import { fetchOsm, addOsmBuildings, addOsmGround, parseLen } from './lib/osm.mjs';

const OUT = process.argv[2] || 'public/berlin-mitte.json';
const RAW = 'data/raw/berlin';
const ATOM = 'https://gdi.berlin.de/data/a_lod2/atom';
const T0 = performance.now();
const lap = (s) => console.log(`[${((performance.now() - T0) / 1000).toFixed(1)} s] ${s}`);

// ------------------------------------------------------------ EPSG:25833
// UTM zone 33N on GRS80 (Krüger n-series, 3rd order: < 1 mm here).
const UTM = (() => {
  const a = 6378137, f = 1 / 298.257222101, k0 = 0.9996, E0 = 500000, lam0 = 15 * Math.PI / 180;
  const n = f / (2 - f), A = a / (1 + n) * (1 + n * n / 4 + n ** 4 / 64);
  const al = [n / 2 - 2 * n * n / 3 + 5 * n ** 3 / 16, 13 * n * n / 48 - 3 * n ** 3 / 5, 61 * n ** 3 / 240];
  const be = [n / 2 - 2 * n * n / 3 + 37 * n ** 3 / 96, n * n / 48 + n ** 3 / 15, 17 * n ** 3 / 480];
  const de = [2 * n - 2 * n * n / 3 - 2 * n ** 3, 7 * n * n / 3 - 8 * n ** 3 / 5, 56 * n ** 3 / 15];
  const c = 2 * Math.sqrt(n) / (1 + n);
  return {
    fwd(lat, lon) {
      const phi = lat * Math.PI / 180, lam = lon * Math.PI / 180 - lam0;
      const t = Math.sinh(Math.atanh(Math.sin(phi)) - c * Math.atanh(c * Math.sin(phi)));
      const xi = Math.atan(t / Math.cos(lam)), eta = Math.atanh(Math.sin(lam) / Math.sqrt(1 + t * t));
      let E = eta, N = xi;
      for (let j = 1; j <= 3; j++) { E += al[j - 1] * Math.cos(2 * j * xi) * Math.sinh(2 * j * eta); N += al[j - 1] * Math.sin(2 * j * xi) * Math.cosh(2 * j * eta); }
      return [E0 + k0 * A * E, k0 * A * N];
    },
    inv(E, N) {
      const xi = N / (k0 * A), eta = (E - E0) / (k0 * A);
      let xp = xi, ep = eta;
      for (let j = 1; j <= 3; j++) { xp -= be[j - 1] * Math.sin(2 * j * xi) * Math.cosh(2 * j * eta); ep -= be[j - 1] * Math.cos(2 * j * xi) * Math.sinh(2 * j * eta); }
      const chi = Math.asin(Math.sin(xp) / Math.cosh(ep));
      let phi = chi;
      for (let j = 1; j <= 3; j++) phi += de[j - 1] * Math.sin(2 * j * chi);
      return [phi * 180 / Math.PI, (lam0 + Math.atan(Math.sinh(ep) / Math.cos(xp))) * 180 / Math.PI];
    },
  };
})();

// ------------------------------------------------------------ area
// UTM rectangle: Brandenburger Tor / Potsdamer Platz (W) … Alexanderplatz (E),
// Leipziger Str. (S) … Oranienburger Str. (N). 3.3 × 2.3 km.
const AREA = { e0: 389450, n0: 5818550, e1: 392750, n1: 5820850 };
const [S, W] = UTM.inv(AREA.e0, AREA.n0), [N_, E_] = UTM.inv(AREA.e1, AREA.n1);
const CLIP = [S, W, N_, E_];
const PAD = 0.002; // OSM fetch a little wider than the clip
const OSM_BBOX = [S - PAD, W - PAD * 1.6, N_ + PAD, E_ + PAD * 1.6].map(v => +v.toFixed(5));

// Fernsehturm: centre of the LoD2 model's shaft part (checked against the
// published 52.52086 N 13.40940 E below). Profile from known dimensions:
// 368 m total, shaft Ø 32 m at the foot flaring to Ø ~9.5 m at 250 m,
// sphere Ø 32 m centred at ~213 m, antenna 250 → 368 m.
const TV = { e: 392080.5, n: 5820156.9, lat: 52.52086, lon: 13.40940 };

const b = new CityBuilder({
  name: 'Berlin Mitte',
  attribution: 'Geoportal Berlin / 3D-Gebäudemodelle im Level of Detail 2 (LoD 2), dl-de/zero-2-0 · © OpenStreetMap contributors',
  origin: { lat: 52.51860, lon: 13.39970 }, // Lustgarten, Museumsinsel
  clip: CLIP,
});
const en = (E, N) => { const [la, lo] = UTM.inv(E, N); return b.en(la, lo); };

{ // projection sanity check
  const [E, N] = UTM.fwd(TV.lat, TV.lon), [la, lo] = UTM.inv(TV.e, TV.n);
  const [x, y] = en(TV.e, TV.n), [x2, y2] = b.en(TV.lat, TV.lon);
  console.log(`UTM check: Fernsehturm ${TV.lat}, ${TV.lon} → E ${E.toFixed(1)} N ${N.toFixed(1)}; ` +
    `LoD2 shaft centre → ${la.toFixed(5)}, ${lo.toFixed(5)} (${Math.hypot(x - x2, y - y2).toFixed(1)} m apart)`);
}

// ------------------------------------------------------------ local zip
function unzip(buf) {
  let eocd = -1;
  for (let i = buf.length - 22; i >= Math.max(0, buf.length - 65557); i--) if (buf.readUInt32LE(i) === 0x06054b50) { eocd = i; break; }
  if (eocd < 0) throw new Error('zip: no EOCD');
  const count = buf.readUInt16LE(eocd + 10);
  let p = buf.readUInt32LE(eocd + 16);
  const out = [];
  for (let k = 0; k < count; k++) {
    if (buf.readUInt32LE(p) !== 0x02014b50) throw new Error('zip: bad central directory');
    const method = buf.readUInt16LE(p + 10), csize = buf.readUInt32LE(p + 20);
    const nlen = buf.readUInt16LE(p + 28), xlen = buf.readUInt16LE(p + 30), clen = buf.readUInt16LE(p + 32);
    const off = buf.readUInt32LE(p + 42), name = buf.subarray(p + 46, p + 46 + nlen).toString();
    const start = off + 30 + buf.readUInt16LE(off + 26) + buf.readUInt16LE(off + 28);
    const data = buf.subarray(start, start + csize);
    out.push({ name, data: method === 8 ? inflateRawSync(data) : data });
    p += 46 + nlen + xlen + clen;
  }
  return out;
}

// ------------------------------------------------------------ CityGML
const nums = (s) => { const v = s.trim().split(/\s+/); const o = new Float64Array(v.length); for (let i = 0; i < v.length; i++) o[i] = +v[i]; return o; };
// → [{ id, roofs: [[ring, hole...], ...] (UTM xyz), ground: z, zmax, box: [e0,n0,e1,n1],
//      pieces: [{ foot: [ring...] (UTM xyz), zmax }] }]   (one piece per BuildingPart, or the building)
// Building height reference: the lowest GroundSurface vertex of the whole building.
function parseCityGML(xml) {
  const out = [];
  const members = xml.split('<core:cityObjectMember>');
  for (let m = 1; m < members.length; m++) {
    const s = members[m];
    const id = /gml:id="([^"]+)"/.exec(s)?.[1];
    const roofs = [], pieces = [];
    let gmin = Infinity, zmin = Infinity, zmax = -Infinity, e0 = Infinity, n0 = Infinity, e1 = -Infinity, n1 = -Infinity;
    for (const chunk of s.split('<bldg:consistsOfBuildingPart>')) {
      const pc = { foot: [], zmax: -Infinity };
      for (const sm of chunk.matchAll(/<bldg:(RoofSurface|GroundSurface|WallSurface|ClosureSurface|OuterCeilingSurface)\b[\s\S]*?<\/bldg:\1>/g)) {
        const kind = sm[1];
        for (const pg of sm[0].matchAll(/<gml:Polygon\b[\s\S]*?<\/gml:Polygon>/g)) {
          const rings = [...pg[0].matchAll(/<gml:posList[^>]*>([^<]*)</g)].map(q => nums(q[1]));
          for (const r of rings) for (let i = 0; i < r.length; i += 3) {
            const z = r[i + 2];
            if (z < zmin) zmin = z; if (z > zmax) zmax = z; if (z > pc.zmax) pc.zmax = z;
            if (kind === 'GroundSurface' && z < gmin) gmin = z;
            if (r[i] < e0) e0 = r[i]; if (r[i] > e1) e1 = r[i]; if (r[i + 1] < n0) n0 = r[i + 1]; if (r[i + 1] > n1) n1 = r[i + 1];
          }
          if (kind === 'RoofSurface' || kind === 'OuterCeilingSurface') roofs.push(rings);
          else if (kind === 'GroundSurface') pc.foot.push(...rings);
        }
      }
      if (pc.foot.length) pieces.push(pc);
    }
    if (!roofs.length) continue;
    out.push({ id, roofs, pieces, ground: isFinite(gmin) ? gmin : zmin, zmax, box: [e0, n0, e1, n1] });
  }
  return out;
}

// ------------------------------------------------------------ LoD2 tiles
const tiles = [];
for (let e = Math.floor(AREA.e0 / 1000); e <= Math.floor(AREA.e1 / 1000); e++)
  for (let n = Math.floor(AREA.n0 / 1000); n <= Math.floor(AREA.n1 / 1000); n++) tiles.push(`LoD2_${e}_${n}`);
const L2 = b.layer('lod2', { priority: 20 });
const seen = new Set();
const lodFoot = []; // { ring (en), h } per LoD2 building piece: where LoD2 has buildings, and how tall
let nb = 0, nroof = 0, skipped = 0, tvFound = null;
for (const t of tiles) {
  const file = `${RAW}/${t}.zip`, hit = existsSync(file);
  const zip = await cached(`${ATOM}/${t}.zip`, file);
  const xmls = unzip(zip).filter(z => /\.(xml|gml)$/i.test(z.name));
  let k = 0;
  for (const x of xmls) for (const bd of parseCityGML(x.data.toString('utf8'))) {
    if (seen.has(bd.id)) continue;
    seen.add(bd.id);
    const [e0, n0, e1, n1] = bd.box;
    if (e1 < AREA.e0 - 150 || e0 > AREA.e1 + 150 || n1 < AREA.n0 - 150 || n0 > AREA.n1 + 150) { skipped++; continue; }
    for (const pc of bd.pieces) for (const r of pc.foot) {
      const ring = []; for (let i = 0; i < r.length; i += 3) ring.push(en(r[i], r[i + 1]));
      lodFoot.push({ ring, h: pc.zmax - bd.ground });
    }
    // the LoD2 Fernsehturm is a 36 m prism up to 253 m: replaced by the hand-built tower
    if (bd.zmax - bd.ground > 150 && Math.hypot((e0 + e1) / 2 - TV.e, (n0 + n1) / 2 - TV.n) < 30) {
      tvFound = bd; continue;
    }
    const o = b.owner(`lod2/${bd.id}`);
    for (const rings of bd.roofs) {
      const r3 = rings.map(r => { const ring = []; for (let i = 0; i < r.length; i += 3) ring.push([...en(r[i], r[i + 1]), r[i + 2] - bd.ground]); return ring; });
      b.surface(o, r3, L2);
      nroof++;
    }
    nb++; k++;
  }
  lap(`${t}: ${k} buildings${hit ? ' (cached)' : ' (downloaded)'}`);
}
lap(`LoD2: ${nb} buildings, ${nroof} roof polygons (${skipped} outside the area)`);
if (tvFound) {
  const [e0, n0, e1, n1] = tvFound.box, [la, lo] = UTM.inv((e0 + e1) / 2, (n0 + n1) / 2);
  console.log(`LoD2 Fernsehturm ${tvFound.id}: ${(e1 - e0).toFixed(0)} × ${(n1 - n0).toFixed(0)} m prism, top ${(tvFound.zmax - tvFound.ground).toFixed(0)} m ` +
    `at ${la.toFixed(5)}, ${lo.toFixed(5)} → replaced by hand-built tower`);
}

// ------------------------------------------------------------ Fernsehturm by hand
{
  const L = b.layer('landmark', { priority: 40 });
  const shaft = b.owner('fernsehturm/shaft', { color: '#cfcac0' });
  const mast = b.owner('fernsehturm/antenna', { color: '#d24b3c' });
  const sphere = process.env.BERLIN_TV_SPHERE === '1';
  const sph = b.owner('fernsehturm/sphere', { color: '#9aa3ab' });
  const rFoot = 16, rTop = 4.75, hTop = 250; // flared shaft: r(z) = rTop + (rFoot - rTop)(1 - z/hTop)^3
  const shaftZ = (d) => d <= rTop ? hTop : hTop * (1 - Math.cbrt((d - rTop) / (rFoot - rTop)));
  const disc = (r) => { const p = []; for (let k = 0; k < 48; k++) { const a = k / 48 * 2 * Math.PI; p.push(en(TV.e + r * Math.cos(a), TV.n + r * Math.sin(a))); } return [p]; };
  for (let r = rFoot; r > rTop; r -= 0.5) {
    const z = shaftZ(r);
    if (sphere && r < 16) b.footprint(sph, disc(r), 213 + Math.sqrt(256 - r * r), L);
    if (z > 2) b.footprint(shaft, disc(r), z, L);
  }
  b.footprint(shaft, disc(rTop), hTop, L);
  b.footprint(mast, disc(2.3), 368, L); // antenna: ~3 cells wide so a rope can find it
  console.log(`Fernsehturm: shaft Ø ${2 * rFoot}→${2 * rTop} m to ${hTop} m, antenna to 368 m${sphere ? ', sphere column Ø 32 m to 229 m' : ' (no sphere: it would be a 32 m column; BERLIN_TV_SPHERE=1)'}`);
}

// ------------------------------------------------------------ OSM
const osmB = await fetchOsm(OSM_BBOX, 'buildings', `${RAW}/osm-buildings.json`);
const osmG = await fetchOsm(OSM_BBOX, 'ground', `${RAW}/osm-ground.json`);
{
  // 1 m raster of LoD2 coverage: max LoD2 height of the building piece covering each cell (0 = no LoD2 building)
  const R = 1, [ex0, ny0] = en(AREA.e0 - 300, AREA.n0 - 300), [ex1, ny1] = en(AREA.e1 + 300, AREA.n1 + 300);
  const MW = Math.ceil((ex1 - ex0) / R), MH = Math.ceil((ny1 - ny0) / R), lodH = new Float32Array(MW * MH);
  for (const { ring, h } of lodFoot) { // even-odd scanline per ring (ground surfaces are simple polygons)
    let lo = Infinity, hi = -Infinity;
    for (const p of ring) { lo = Math.min(lo, p[1]); hi = Math.max(hi, p[1]); }
    for (let j = Math.max(0, Math.floor((lo - ny0) / R)); j <= Math.min(MH - 1, Math.ceil((hi - ny0) / R)); j++) {
      const y = ny0 + (j + 0.5) * R, xs = [];
      for (let i = 0, k = ring.length - 1; i < ring.length; k = i++) {
        const [ax, ay] = ring[k], [bx, by] = ring[i];
        if ((ay <= y) !== (by <= y)) xs.push(ax + (y - ay) * (bx - ax) / (by - ay));
      }
      xs.sort((a, c) => a - c);
      for (let q = 0; q + 1 < xs.length; q += 2)
        for (let i = Math.max(0, Math.ceil((xs[q] - ex0) / R - 0.5)); i <= Math.min(MW - 1, Math.floor((xs[q + 1] - ex0) / R - 0.5)); i++)
          lodH[j * MW + i] = Math.max(lodH[j * MW + i], h, 0.01);
    }
  }
  const inside = (rs, x, y) => { let c = false; for (const r of rs) for (let i = 0, k = r.length - 1; i < r.length; k = i++) { const [xi, yi] = r[i], [xk, yk] = r[k]; if ((yi > y) !== (yk > y) && x < (xk - xi) * (y - yi) / (yk - yi) + xi) c = !c; } return c; };
  const [tvx, tvy] = en(TV.e, TV.n);
  // OSM element → en rings + how much of it LoD2 covers, and LoD2's max height there
  const look = (el) => {
    const geoms = el.type === 'way' ? [el.geometry] : (el.members || []).filter(m => m.geometry).map(m => m.geometry);
    const rs = geoms.filter(Boolean).map(g => g.filter(Boolean).map(p => b.en(p.lat, p.lon))).filter(r => r.length >= 3);
    if (!rs.length) return null;
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const r of rs) for (const [x, y] of r) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
    const st = Math.max(0.5, Math.min(4, Math.sqrt((x1 - x0) * (y1 - y0)) / 15));
    let tot = 0, cov = 0, hmax = 0;
    for (let y = y0 + st / 2; y < y1; y += st) for (let x = x0 + st / 2; x < x1; x += st) {
      if (!inside(rs, x, y)) continue;
      tot++;
      const i = Math.floor((x - ex0) / R), j = Math.floor((y - ny0) / R);
      const h = i >= 0 && j >= 0 && i < MW && j < MH ? lodH[j * MW + i] : 0;
      if (h > 0) { cov++; hmax = Math.max(hmax, h); }
    }
    return { rs, tot, frac: tot ? cov / tot : 0, hmax, box: [x0, y0, x1, y1], nearTV: Math.hypot((x0 + x1) / 2 - tvx, (y0 + y1) / 2 - tvy) < 40 };
  };

  // (a) gap fillers: OSM buildings LoD2 doesn't have (else their outlines would leave fringes round LoD2's)
  let kept = 0, keptIn = 0, dropped = 0;
  const looks = new Map();
  const elements = osmB.elements.filter(el => {
    const t = el.tags || {};
    if (!t.building && !t['building:part']) return true;
    const L = look(el);
    if (!L) return false;
    looks.set(el, L);
    const keep = L.tot > 0 && L.frac < 0.3 && !L.nearTV;
    keep ? kept++ : dropped++;
    if (keep && b.clip) { const [c0, c1, c2, c3] = b.clip, mx = (L.box[0] + L.box[2]) / 2, my = (L.box[1] + L.box[3]) / 2; if (mx > c0 && mx < c2 && my > c1 && my < c3) keptIn++; }
    return keep;
  });
  const r = addOsmBuildings(b, { elements }, { layer: 'osm', priority: 0 });
  lap(`OSM buildings: ${kept} gap fillers kept (${keptIn} inside the clip), ${dropped} already in LoD2 (${r.outlines} outlines, ${r.parts} parts)`);

  // (b) detail LoD2 lacks: its roofs are generalised standard shapes, so domes, towers and
  // lanterns are often cut off (the Berliner Dom is a flat 43 m block). OSM building:parts
  // with a height that stand on LoD2 buildings and rise ≥ 5 m above LoD2 there are added
  // on top; domes/pyramids as concentric terraces.
  const LD = b.layer('osm-detail', { priority: 30 });
  let nd = 0;
  const tallest = new Map(); // outline → tallest detail part { h, cx, cy }
  const outlines = osmB.elements.filter(el => el.tags?.building && el.tags.height && looks.get(el));
  for (const el of osmB.elements) {
    const t = el.tags || {};
    if (!t['building:part'] || t.building) continue;
    const L = looks.get(el), h = parseLen(t.height);
    if (!L || !(h > 0) || L.nearTV || L.frac < 0.5 || h < L.hmax + 5) continue;
    const minH = parseLen(t.min_height) || 0, shape = t['roof:shape'] || 'flat';
    const [x0, y0, x1, y1] = L.box, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    let rh = parseLen(t['roof:height']);
    const curved = /^(dome|onion|round|half-dome)$/.test(shape), pointed = /^(pyramidal|cone|conical|spire)$/.test(shape);
    if (!(rh > 0)) rh = curved ? Math.min(x1 - x0, y1 - y0) / 2 : pointed ? Math.min(x1 - x0, y1 - y0) : 0;
    rh = Math.min(rh, h - minH);
    const o = b.owner(`osm/${el.type}/${el.id}`, { color: t['building:colour'] || t['roof:colour'] || null });
    const wall = h - rh;
    if (rh > 0.5 && (curved || pointed)) {
      for (let k = 0; k < 10; k++) {
        const f = 1 - k / 10; // ring scale around the part's centre
        const top = wall + rh * (curved ? Math.sqrt(1 - f * f) : 1 - f);
        b.footprint(o, L.rs.map(ring => ring.map(([x, y]) => [cx + (x - cx) * f, cy + (y - cy) * f])), Math.max(top, L.hmax), LD);
      }
      b.footprint(o, L.rs.map(ring => ring.map(([x, y]) => [cx + (x - cx) * 0.08, cy + (y - cy) * 0.08])), h, LD);
    } else b.footprint(o, L.rs, h, LD);
    nd++;
    if (process.env.BERLIN_DEBUG) console.log(`  detail ${el.type}/${el.id} ${t.name || ''} h ${h} (LoD2 ${L.hmax.toFixed(1)}) ${shape} at ${cx.toFixed(0)},${cy.toFixed(0)}`);
    for (const ol of outlines) {
      const [a0, b0, a1, b1] = looks.get(ol).box;
      if (cx < a0 || cx > a1 || cy < b0 || cy > b1 || !inside(looks.get(ol).rs, cx, cy)) continue;
      const cur = tallest.get(ol);
      if (!cur || h > cur.h) tallest.set(ol, { h, cx, cy });
    }
  }
  // spire/cross/lantern above the tallest part of a church or tower whose outline says it's taller
  let ns = 0;
  for (const ol of outlines) {
    const t = ol.tags, H = parseLen(t.height), top = tallest.get(ol);
    if (!top || !/^(church|cathedral|chapel|tower)$/.test(t.building) || !(H > top.h + 8)) continue;
    const disc = []; for (let k = 0; k < 12; k++) { const a = k / 12 * 2 * Math.PI; disc.push([top.cx + 1.2 * Math.cos(a), top.cy + 1.2 * Math.sin(a)]); }
    b.footprint(b.owner(`osm/${ol.type}/${ol.id}/spire`), [disc], H, LD);
    ns++;
    console.log(`  spire: ${t.name || ol.id} ${top.h} → ${H} m`);
  }
  lap(`OSM detail on LoD2: ${nd} parts taller than LoD2, ${ns} spires`);
}
addOsmGround(b, osmG);
lap(`OSM ground: ${osmG.elements.length} elements`);

// ------------------------------------------------------------ places
for (const [k, lat, lon] of [
  ['Alexanderplatz', 52.52190, 13.41320], ['Fernsehturm', 52.52086, 13.40940], ['Berliner Dom', 52.51907, 13.40106],
  ['Museumsinsel', 52.51860, 13.39970], ['Hackescher Markt', 52.52250, 13.40250], ['Gendarmenmarkt', 52.51370, 13.39280],
  ['Brandenburger Tor', 52.51627, 13.37770], ['Potsdamer Platz', 52.50960, 13.37600],
]) b.place(k, lat, lon);

b.write(OUT);
lap('done');

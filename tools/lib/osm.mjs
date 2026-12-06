// OpenStreetMap → CityBuilder: buildings (+ Simple 3D Buildings parts) and
// ground features (streets, sidewalks, parks, water, rail). Input is Overpass
// JSON with `out geom` (see tools/fetch-osm.mjs).
import { fetchRetry } from './net.mjs';
import { writeFileSync, existsSync, readFileSync, mkdirSync } from 'node:fs';
import { dirname } from 'node:path';

const OVERPASS = ['https://overpass-api.de/api/interpreter', 'https://overpass.private.coffee/api/interpreter',
  'https://maps.mail.ru/osm/tools/overpass/api/interpreter', 'https://overpass.kumi.systems/api/interpreter'];

// kind: 'buildings' | 'ground'; bbox: [south, west, north, east]
export async function fetchOsm(bbox, kind, file) {
  if (existsSync(file)) return JSON.parse(readFileSync(file, 'utf8'));
  const bb = bbox.join(',');
  const body = kind === 'buildings'
    ? `way["building"](${bb});relation["building"](${bb});way["building:part"](${bb});relation["building:part"](${bb});`
    : `way["highway"](${bb});way["area:highway"](${bb});
       way["leisure"~"^(park|garden|pitch|playground|track)$"](${bb});relation["leisure"~"^(park|garden)$"](${bb});
       way["landuse"~"^(grass|recreation_ground|village_green|cemetery|forest|meadow|railway|construction)$"](${bb});
       relation["landuse"~"^(grass|recreation_ground|forest)$"](${bb});
       way["natural"~"^(water|wood|scrub|grassland|sand|beach)$"](${bb});relation["natural"="water"](${bb});
       way["waterway"~"^(riverbank|canal|river|dock)$"](${bb});relation["waterway"="riverbank"](${bb});
       way["water"](${bb});relation["water"](${bb});
       way["amenity"="parking"](${bb});way["railway"~"^(rail|light_rail|tram|subway)$"]["tunnel"!="yes"](${bb});
       way["place"="square"](${bb});way["man_made"="pier"](${bb});`;
  const q = `[out:json][timeout:300];(${body});out geom;`;
  let last;
  for (let a = 0; a < 12; a++) {
    const url = OVERPASS[a % OVERPASS.length];
    if (a >= OVERPASS.length) await new Promise(r => setTimeout(r, 5000 * (a - OVERPASS.length + 1)));
    try {
      console.log(`overpass ${kind} ← ${url}`);
      const res = await fetchRetry(url, { method: 'POST', body: 'data=' + encodeURIComponent(q),
        headers: { 'Content-Type': 'application/x-www-form-urlencoded' } }, 1);
      const txt = await res.text();
      const j = JSON.parse(txt);
      mkdirSync(dirname(file), { recursive: true });
      writeFileSync(file, txt);
      console.log(`saved ${file}: ${j.elements.length} elements, ${(txt.length / 1e6).toFixed(1)} MB`);
      return j;
    } catch (e) { last = e; console.log('failed:', e.message); }
  }
  throw last;
}

export function parseLen(s) {
  if (s == null) return NaN;
  s = String(s).trim().replace(',', '.');
  const v = parseFloat(s);
  if (!isFinite(v)) return NaN;
  if (/ft|'/.test(s)) return v * 0.3048;
  return v;
}
export function osmHeight(t) {
  let h = parseLen(t.height);
  if (!(h > 0)) {
    const lv = parseFloat(t['building:levels']);
    if (lv > 0) h = lv * 3.6 + 2 + (parseFloat(t['roof:levels']) > 0 ? parseFloat(t['roof:levels']) * 3 : 0);
  }
  return h > 0 ? h : NaN;
}

// Multipolygon member ways are often open pieces of one ring (rivers, big
// parks): chain them end to end, per role, into closed rings.
function joinWays(ways) {
  const key = (p) => p.lat.toFixed(7) + ',' + p.lon.toFixed(7);
  const open = [], out = [];
  for (const w of ways) {
    const g = w.filter(Boolean);
    if (g.length < 2) continue;
    if (key(g[0]) === key(g.at(-1))) out.push(g); else open.push(g);
  }
  while (open.length) {
    let ring = open.pop();
    for (let grew = true; grew && key(ring[0]) !== key(ring.at(-1));) {
      grew = false;
      const end = key(ring.at(-1));
      for (let i = 0; i < open.length; i++) {
        const w = open[i];
        if (key(w[0]) === end) ring = ring.concat(w.slice(1));
        else if (key(w.at(-1)) === end) ring = ring.concat(w.slice(0, -1).reverse());
        else continue;
        open.splice(i, 1);
        grew = true;
        break;
      }
    }
    out.push(ring); // unclosed leftovers (clipped by the bbox) still close along a chord
  }
  return out;
}

// OSM element (way or multipolygon relation, `out geom`) → rings in local e/n metres.
export function osmRings(b, el) {
  let gs = [];
  if (el.type === 'way' && el.geometry) gs = [el.geometry];
  else if (el.type === 'relation') {
    const by = { outer: [], inner: [] };
    for (const m of el.members || []) if (m.geometry) (m.role === 'inner' ? by.inner : by.outer).push(m.geometry);
    gs = [...joinWays(by.outer), ...joinWays(by.inner)];
  }
  return gs.map(g => g.filter(Boolean).map(p => b.en(p.lat, p.lon))).filter(r => r.length >= 3);
}
const rings = osmRings;

function pointIn(rs, x, y) {
  let inside = false;
  for (const r of rs) for (let i = 0, j = r.length - 1; i < r.length; j = i++) {
    const [xi, yi] = r[i], [xj, yj] = r[j];
    if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

const SKIP = new Set(['roof', 'canopy', 'carport', 'no']);

// Adds outlines to layer `layer` and building:parts to `layer + ':parts'` (one
// priority higher). An outline that has parts drops to its lowest part height
// where no part covers it (outlines usually carry the tallest part's height).
// Missing heights: defaultHeight (number or fn(tags) → number).
export function addOsmBuildings(b, osm, { layer = 'osm', priority = 0, defaultHeight = 10, filter = null } = {}) {
  b.layer(layer, { priority });
  b.layer(layer + ':parts', { priority: priority + 1 });
  const outl = [], parts = [];
  for (const el of osm.elements) {
    if (filter && !filter(el)) continue;
    const t = el.tags || {};
    const isPart = !!t['building:part'] && !t.building;
    const kind = isPart ? t['building:part'] : t.building;
    if (!kind || SKIP.has(kind)) continue;
    if (t.location === 'underground' || parseFloat(t.layer) < 0) continue;
    const rs = rings(b, el);
    if (!rs.length) continue;
    let h = osmHeight(t);
    if (!(h > 0)) h = typeof defaultHeight === 'function' ? defaultHeight(t) : defaultHeight;
    const color = t['building:colour'] || t.colour || null;
    const glass = /glass/.test(t['building:material'] || '');
    (isPart ? parts : outl).push({ id: `osm/${el.type}/${el.id}`, rs, h, color, glass, minH: parseLen(t.min_height) });
  }
  for (const o of outl) {
    let minPart = Infinity;
    for (const p of parts) {
      const [x, y] = p.rs[0][0];
      if (pointIn(o.rs, x, y)) minPart = Math.min(minPart, p.h);
    }
    const top = isFinite(minPart) ? Math.min(o.h, minPart) : o.h;
    b.footprint(b.owner(o.id, { color: o.color, glass: o.glass }), o.rs, top, layer);
  }
  for (const p of parts) {
    // parts with min_height (spires, crowns, upper setbacks) are filled down to
    // the ground: the heightfield can't float them, and they usually sit on a
    // lower part anyway
    b.footprint(b.owner(p.id, { color: p.color, glass: p.glass }), p.rs, p.h, layer + ':parts');
  }
  return { outlines: outl.length, parts: parts.length };
}

const ROAD_W = { motorway: 14, trunk: 14, primary: 13, secondary: 12, tertiary: 10, residential: 8, unclassified: 7,
  living_street: 6, service: 4.5, pedestrian: 6, footway: 2.5, path: 2, cycleway: 2, steps: 2.5, track: 3,
  motorway_link: 7, trunk_link: 7, primary_link: 7, secondary_link: 7, tertiary_link: 6 };
const SIDEWALK = new Set(['primary', 'secondary', 'tertiary', 'residential', 'unclassified', 'living_street', 'trunk']);

// Ground classes from OSM. Paint order: green/water first, then streets with
// sidewalks (sidewalk band = road + 2 × 3 m, road on top), then explicit areas.
export function addOsmGround(b, osm) {
  const polys = { park: [], grass: [], water: [], plaza: [], parking: [], sand: [], track: [], rail: [] };
  const lines = [];
  for (const el of osm.elements) {
    const t = el.tags || {};
    const rs = rings(b, el);
    if (!rs.length && !(el.type === 'way' && el.geometry)) continue;
    const closed = el.type === 'relation' || (el.geometry && el.geometry.length > 3 &&
      el.geometry[0].lat === el.geometry.at(-1).lat && el.geometry[0].lon === el.geometry.at(-1).lon);
    if (t.highway && !(t.area === 'yes' && closed)) {
      if (t.tunnel === 'yes' || t.layer < 0 || t.indoor === 'yes') continue;
      const w = parseLen(t.width) || ROAD_W[t.highway] || 0;
      if (w) lines.push({ kind: ['footway', 'path', 'steps', 'pedestrian', 'cycleway'].includes(t.highway) ? 'sidewalk' : 'road',
        pts: el.geometry.map(p => b.en(p.lat, p.lon)), w, sw: SIDEWALK.has(t.highway), bridge: !!t.bridge && t.bridge !== 'no' });
      continue;
    }
    if (t.railway) { lines.push({ kind: 'rail', pts: el.geometry.map(p => b.en(p.lat, p.lon)), w: 4 }); continue; }
    if (!closed || !rs.length) continue;
    if (t.natural === 'water' || t.water || t.waterway) polys.water.push(rs);
    else if (t.leisure === 'track') polys.track.push(rs);
    else if (t.leisure === 'pitch' || t.landuse === 'grass' || t.landuse === 'village_green' || t.natural === 'grassland' || t.natural === 'meadow') polys.grass.push(rs);
    else if (t.leisure || t.landuse === 'recreation_ground' || t.landuse === 'cemetery' || t.landuse === 'forest' || t.natural === 'wood' || t.natural === 'scrub') polys.park.push(rs);
    else if (t.natural === 'sand' || t.natural === 'beach') polys.sand.push(rs);
    else if (t.amenity === 'parking') polys.parking.push(rs);
    else if (t.landuse === 'railway') polys.rail.push(rs);
    else if (t['area:highway'] || t.highway || t.place === 'square' || t.man_made === 'pier' || t.landuse === 'construction')
      polys.plaza.push({ rs, road: /^(primary|secondary|tertiary|residential|unclassified|service|trunk|motorway)/.test(t['area:highway'] || '') });
  }
  for (const k of ['park', 'grass', 'sand', 'track', 'parking', 'rail']) for (const rs of polys[k]) b.groundPolygon(k, rs);
  for (const l of lines) if (l.sw) b.groundLine('sidewalk', l.pts, l.w + 6);
  for (const p of polys.plaza) if (!p.road) b.groundPolygon('plaza', p.rs);
  for (const l of lines) b.groundLine(l.kind, l.pts, l.w);
  for (const p of polys.plaza) if (p.road) b.groundPolygon('road', p.rs);
  for (const rs of polys.water) b.groundPolygon('water', rs);
  // bridge decks go back on top of the water they cross
  for (const l of lines) if (l.bridge && l.sw) b.groundLine('sidewalk', l.pts, l.w + 6);
  for (const l of lines) if (l.bridge) b.groundLine(l.kind, l.pts, l.w);
}

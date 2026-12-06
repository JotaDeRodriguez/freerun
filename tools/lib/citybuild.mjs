// Shared city builder: any source → the game's box format (see src/world.js _buildCity).
//
//   const b = new CityBuilder({ name, attribution, origin: { lat, lon } });
//   const [e, n] = b.en(lat, lon);                     // local metres (east, north) around origin
//   const L = b.layer('lidar', { priority: 30, maskToBuildings: true });
//   const o = b.owner('osm/way/123', { color: '#c9b9a6' }); // one per building (colour + identity)
//   b.footprint(o, rings, top, 'osm');                 // flat extrusion; rings = [[[e,n],...], ...] even-odd
//   b.surface(o, ring3d, '3d');                        // planar 3D polygon [[e,n,z],...], z = metres above
//                                                     //   the building's ground; walls are skipped
//   b.points('lidar', xyz);                            // Float64Array/Array e,n,z,e,n,z,... (max per cell)
//   b.groundPolygon('park', rings); b.groundLine('road', pts, widthM);
//   b.place('Times Square', lat, lon);
//   b.write('public/x.json');
//
// Layers: per cell, the highest-priority layer that has a height there wins
// (within a layer, the max wins). A layer with maskToBuildings only counts in
// cells some *other* layer marks as building (keeps trees/cranes/cars out of
// LiDAR). Colour comes from the highest-priority layer that has an owner in the
// cell. The default layer is 'base' (priority 0).
//
// Raster: res-metre cells in a frame rotated so the dominant edge direction is
// axis-aligned (rotateDeg: 'auto' | number), heights snapped to hstep metres,
// equal neighbouring cells greedily merged into boxes. Ground kinds become a
// run-length-encoded class raster the client paints onto the ground plane.
import { writeFileSync } from 'node:fs';

export const PALETTE = ['#c9b9a6', '#a9b4bf', '#d6cfc2', '#9aa5a8', '#c4a98f', '#b8bec7', '#8f9aa6', '#d9d4cc', '#b7a99a', '#a3aeb0', '#b48f7a', '#c7b08f'];
export const GLASS = ['#8fa3b5', '#9db0c0', '#7f93a6', '#a7b6c4', '#93a7a9'];
// ground kinds, in paint order (later calls overwrite earlier ones regardless)
export const GROUND = {
  road: '#55585e', sidewalk: '#9b9a95', plaza: '#b3ada3', park: '#6f8f5a', grass: '#7c9a63',
  water: '#4f7896', rail: '#6b5f55', parking: '#68696c', sand: '#cdbf9a', track: '#a86a52',
};

export const hash = (s) => { let h = 2166136261; s = String(s); for (let i = 0; i < s.length; i++) h = Math.imul(h ^ s.charCodeAt(i), 16777619); return h >>> 0; };

export function localProjector(origin) {
  const phi = origin.lat * Math.PI / 180;
  const mLat = 111132.92 - 559.82 * Math.cos(2 * phi) + 1.175 * Math.cos(4 * phi);
  const mLon = 111412.84 * Math.cos(phi) - 93.5 * Math.cos(3 * phi);
  return {
    en: (lat, lon) => [(lon - origin.lon) * mLon, (lat - origin.lat) * mLat],
    latlon: (e, n) => [origin.lat + n / mLat, origin.lon + e / mLon],
  };
}

export class CityBuilder {
  constructor({ name, attribution, origin, res = 1.5, hstep = 1, minHeight = 2, rotateDeg = 'auto', clip = null }) {
    Object.assign(this, { name, attribution, origin, res, hstep, minHeight, rotateDeg });
    const p = localProjector(origin);
    this.en = p.en; this.latlon = p.latlon;
    // clip: [south, west, north, east] (lat/lon) — the raster never extends past it
    this.clip = clip ? (() => { const [a, b] = this.en(clip[0], clip[1]), [c, d] = this.en(clip[2], clip[3]); return [a, b, c, d]; })() : null;
    this.layers = new Map();
    this.layer('base', { priority: 0 });
    this.owners = []; this.ownerIdx = new Map();
    this.prims = []; // { t: 'fp'|'sf', layer, owner, rings|ring, top }
    this.pointSets = []; // { layer, xyz }
    this.groundPrims = []; // { kind, rings } | { kind, pts, width }
    this.places = {};
    this.angHist = new Float64Array(900);
    this.ext = [Infinity, Infinity, -Infinity, -Infinity];
  }

  layer(name, { priority = 0, maskToBuildings = false } = {}) {
    if (!this.layers.has(name)) this.layers.set(name, { name, priority, maskToBuildings });
    else Object.assign(this.layers.get(name), { priority, maskToBuildings });
    return name;
  }

  owner(id, { color = null, glass = false } = {}) {
    let k = this.ownerIdx.get(id);
    if (k === undefined) {
      k = this.owners.length;
      this.owners.push({ id, color, glass });
      this.ownerIdx.set(id, k);
    } else if (color && !this.owners[k].color) this.owners[k].color = color;
    return k;
  }

  _edges(ring, close = true) {
    const n = ring.length;
    for (let i = 0; i < n; i++) {
      const a = ring[i], b = ring[(i + 1) % n];
      if (!close && i === n - 1) break;
      const L = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (L > 0.5) {
        let ang = Math.atan2(b[1] - a[1], b[0] - a[0]) * 180 / Math.PI;
        ang = ((ang % 90) + 90) % 90;
        this.angHist[Math.min(899, Math.floor(ang * 10))] += L;
      }
      this.ext[0] = Math.min(this.ext[0], a[0]); this.ext[1] = Math.min(this.ext[1], a[1]);
      this.ext[2] = Math.max(this.ext[2], a[0]); this.ext[3] = Math.max(this.ext[3], a[1]);
    }
  }

  footprint(owner, rings, top, layer = 'base') {
    if (!(top > 0) || !rings.length) return;
    if (!this.layers.has(layer)) this.layer(layer);
    for (const r of rings) this._edges(r);
    this.prims.push({ t: 'fp', layer, owner, rings, top });
  }

  // Planar polygon (outer ring, optional holes as extra rings) with z = height above ground.
  surface(owner, rings3d, layer = 'base') {
    if (!this.layers.has(layer)) this.layer(layer);
    if (typeof rings3d[0][0] === 'number') rings3d = [rings3d];
    // Newell normal of the outer ring: skip (near-)vertical faces
    const r = rings3d[0];
    let nx = 0, ny = 0, nz = 0;
    for (let i = 0; i < r.length; i++) {
      const a = r[i], b = r[(i + 1) % r.length];
      nx += (a[1] - b[1]) * (a[2] + b[2]); ny += (a[2] - b[2]) * (a[0] + b[0]); nz += (a[0] - b[0]) * (a[1] + b[1]);
    }
    const len = Math.hypot(nx, ny, nz);
    if (!(len > 0) || Math.abs(nz) / len < 0.08) return false;
    for (const rr of rings3d) this._edges(rr);
    this.prims.push({ t: 'sf', layer, owner, rings: rings3d });
    return true; // kept (false: vertical/degenerate, skipped)
  }

  points(layer, xyz) {
    if (!this.layers.has(layer)) this.layer(layer);
    this.pointSets.push({ layer, xyz });
  }

  groundPolygon(kind, rings) { if (rings.length) this.groundPrims.push({ kind, rings }); }
  groundLine(kind, pts, width) { if (pts.length > 1) this.groundPrims.push({ kind, pts, width }); }
  place(name, lat, lon) { this.places[name] = this.en(lat, lon); }

  // ------------------------------------------------------------------ build
  build() {
    const t0 = performance.now();
    const { res } = this;
    let rotDeg = this.rotateDeg;
    if (rotDeg === 'auto') {
      let peak = 0, best = -1;
      for (let i = 0; i < 900; i++) {
        let s = 0;
        for (let k = -5; k <= 5; k++) s += this.angHist[(i + k + 900) % 900];
        if (s > best) { best = s; peak = i; }
      }
      const peakDeg = (peak + 0.5) / 10;
      rotDeg = peakDeg > 45 ? 90 - peakDeg : -peakDeg;
    }
    const ra = rotDeg * Math.PI / 180, ca = Math.cos(ra), sa = Math.sin(ra);
    // world: X = rotated east, Z = -rotated north (three.js: -Z is "north")
    const toXZ = (e, n) => [e * ca - n * sa, -(e * sa + n * ca)];

    // raster extent: footprint/surface extent, cut to the clip box (in rotated space: its 4 corners)
    let [e0, n0, e1, n1] = this.ext;
    if (this.clip) { e0 = Math.max(e0, this.clip[0]); n0 = Math.max(n0, this.clip[1]); e1 = Math.min(e1, this.clip[2]); n1 = Math.min(n1, this.clip[3]); }
    let minX = Infinity, minZ = Infinity, maxX = -Infinity, maxZ = -Infinity;
    for (const p of this.prims) for (const r of p.rings) for (const q of r) {
      if (q[0] < e0 || q[0] > e1 || q[1] < n0 || q[1] > n1) continue;
      const [x, z] = toXZ(q[0], q[1]);
      if (x < minX) minX = x; if (x > maxX) maxX = x; if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    }
    if (!isFinite(minX)) throw new Error('nothing to build');
    const gx0 = Math.floor(minX / res) * res, gz0 = Math.floor(minZ / res) * res;
    const W = Math.ceil((maxX - gx0) / res) + 1, D = Math.ceil((maxZ - gz0) / res) + 1, N = W * D;
    // cells outside the (rotated) clip rectangle are dropped
    const inClip = (i, j) => {
      if (!this.clip) return true;
      const x = gx0 + (i + 0.5) * res, z = gz0 + (j + 0.5) * res;
      // inverse rotation: e = x ca - z sa ... from toXZ: x = e ca - n sa, -z = e sa + n ca
      const e = x * ca - z * sa, n = -x * sa - z * ca;
      return e >= e0 && e <= e1 && n >= n0 && n <= n1;
    };
    console.log(`${this.name}: ${this.prims.length} polygons, ${this.pointSets.reduce((s, p) => s + p.xyz.length / 3, 0)} points, ` +
      `rotate ${rotDeg.toFixed(1)}°, raster ${W}×${D} @ ${res} m`);

    const toGrid = (e, n) => { const [x, z] = toXZ(e, n); return [(x - gx0) / res, (z - gz0) / res]; };
    // scanline fill (even-odd over all rings), cb(cellIndex, i, j)
    const fillSegs = (segs, cb) => {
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
          for (let i = i0; i <= i1; i++) cb(j * W + i, i, j);
        }
      }
    };
    const ringSegs = (rings) => {
      const segs = [];
      for (const r of rings) {
        const g = r.map(p => toGrid(p[0], p[1]));
        for (let i = 0; i < g.length; i++) {
          const a = g[i], b = g[(i + 1) % g.length];
          if (a[0] === b[0] && a[1] === b[1]) continue;
          segs.push([a[0], a[1], b[0], b[1]]);
        }
      }
      return segs;
    };

    // per-layer grids
    const L = [...this.layers.values()].sort((a, b) => b.priority - a.priority);
    for (const l of L) { l.H = null; l.O = null; }
    const grid = (l) => { if (!l.H) { l.H = new Float32Array(N); l.O = new Int32Array(N).fill(-1); } return l; };
    for (const p of this.prims) {
      const l = grid(this.layers.get(p.layer));
      const segs = ringSegs(p.rings);
      if (p.t === 'fp') {
        fillSegs(segs, (c) => { if (p.top > l.H[c]) { l.H[c] = p.top; l.O[c] = p.owner; } });
      } else {
        // plane through the outer ring in grid space: h = A i + B j + C
        const pts = p.rings[0].map(q => { const [i, j] = toGrid(q[0], q[1]); return [i, j, q[2]]; });
        let nx = 0, ny = 0, nz = 0, cx = 0, cy = 0, cz = 0;
        for (let k = 0; k < pts.length; k++) {
          const a = pts[k], b = pts[(k + 1) % pts.length];
          nx += (a[1] - b[1]) * (a[2] + b[2]); ny += (a[2] - b[2]) * (a[0] + b[0]); nz += (a[0] - b[0]) * (a[1] + b[1]);
          cx += a[0]; cy += a[1]; cz += a[2];
        }
        cx /= pts.length; cy /= pts.length; cz /= pts.length;
        if (Math.abs(nz) < 1e-9) continue;
        const A = -nx / nz, B = -ny / nz, C = cz - A * cx - B * cy;
        let zmin = Infinity, zmax = -Infinity;
        for (const q of pts) { zmin = Math.min(zmin, q[2]); zmax = Math.max(zmax, q[2]); }
        let hit = false;
        const put = (c, i, j) => {
          hit = true;
          const h = Math.min(zmax, Math.max(zmin, A * (i + 0.5) + B * (j + 0.5) + C));
          if (h > l.H[c]) { l.H[c] = h; l.O[c] = p.owner; }
        };
        fillSegs(segs, put);
        if (!hit) { // sliver smaller than a cell: stamp its centroid so thin parts (spires) survive
          const i = Math.floor(cx), j = Math.floor(cy);
          if (i >= 0 && j >= 0 && i < W && j < D) { const c = j * W + i; if (cz > l.H[c]) { l.H[c] = cz; l.O[c] = p.owner; } }
        }
      }
    }
    for (const ps of this.pointSets) {
      const l = grid(this.layers.get(ps.layer));
      const a = ps.xyz;
      for (let k = 0; k + 2 < a.length; k += 3) {
        const [gi, gj] = toGrid(a[k], a[k + 1]);
        const i = Math.floor(gi), j = Math.floor(gj);
        if (i < 0 || j < 0 || i >= W || j >= D) continue;
        const c = j * W + i;
        if (a[k + 2] > l.H[c]) l.H[c] = a[k + 2];
      }
    }

    // building mask (any un-masked layer) for masked layers
    const used = L.filter(l => l.H);
    let mask = null;
    if (used.some(l => l.maskToBuildings)) {
      mask = new Uint8Array(N);
      for (const l of used) if (!l.maskToBuildings) for (let c = 0; c < N; c++) if (l.H[c] > 0) mask[c] = 1;
    }
    const { hstep, minHeight } = this;
    const H = new Float32Array(N), OWN = new Int32Array(N).fill(-1);
    for (let j = 0; j < D; j++) for (let i = 0; i < W; i++) {
      const c = j * W + i;
      if (!inClip(i, j)) continue;
      let h = 0, o = -1;
      for (const l of used) {
        if (l.maskToBuildings && !mask[c]) continue;
        if (!h && l.H[c] > 0) h = l.H[c];
        if (o < 0 && l.O[c] >= 0) o = l.O[c];
        if (h && o >= 0) break;
      }
      if (h > 0.5) { H[c] = Math.max(minHeight, Math.round(h / hstep) * hstep); OWN[c] = o; }
    }

    // colours
    const colors = [], colorIdx = new Map();
    const cidx = (s) => { if (!colorIdx.has(s)) { colorIdx.set(s, colors.length); colors.push(s); } return colorIdx.get(s); };
    const ownCol = new Map();
    const colorOf = (o, h) => {
      const key = o * 2 + (h > 120 ? 1 : 0);
      if (ownCol.has(key)) return ownCol.get(key);
      let s;
      const ow = o >= 0 ? this.owners[o] : null;
      if (ow && ow.color && /^(#[0-9a-f]{3}([0-9a-f]{3})?|[a-z]+)$/i.test(ow.color.trim())) s = ow.color.trim().toLowerCase();
      else {
        const r = hash(ow ? ow.id : 'none');
        s = (h > 120 || (ow && ow.glass)) ? GLASS[r % GLASS.length] : PALETTE[r % PALETTE.length];
      }
      const v = cidx(s);
      ownCol.set(key, v);
      return v;
    };

    // greedy merge (colour per owner)
    const done = new Uint8Array(N), boxes = [];
    const r2 = (v) => Math.round(v * 100) / 100;
    for (let j = 0; j < D; j++) for (let i = 0; i < W; i++) {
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
      boxes.push(r2(gx0 + i * res), r2(gz0 + j * res), r2(gx0 + (i + w) * res), r2(gz0 + (j + d) * res), r2(h), colorOf(o, h));
    }

    // ground classes (0 = none → client's asphalt)
    let ground = null;
    if (this.groundPrims.length) {
      const kinds = Object.keys(GROUND);
      const G = new Uint8Array(N);
      for (const g of this.groundPrims) {
        const k = kinds.indexOf(g.kind) + 1;
        if (!k) throw new Error(`unknown ground kind ${g.kind}`);
        if (g.rings) fillSegs(ringSegs(g.rings), (c) => { G[c] = k; });
        else {
          const hw = g.width / 2 / res;
          const P = g.pts.map(p => toGrid(p[0], p[1]));
          for (let s = 0; s + 1 < P.length; s++) {
            const [ax, ay] = P[s], [bx, by] = P[s + 1];
            const dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
            const i0 = Math.max(0, Math.floor(Math.min(ax, bx) - hw)), i1 = Math.min(W - 1, Math.ceil(Math.max(ax, bx) + hw));
            const j0 = Math.max(0, Math.floor(Math.min(ay, by) - hw)), j1 = Math.min(D - 1, Math.ceil(Math.max(ay, by) + hw));
            for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) {
              const px = i + 0.5 - ax, py = j + 0.5 - ay;
              const t = L2 > 0 ? Math.max(0, Math.min(1, (px * dx + py * dy) / L2)) : 0;
              const qx = px - t * dx, qy = py - t * dy;
              if (qx * qx + qy * qy <= hw * hw) G[j * W + i] = k;
            }
          }
        }
      }
      for (let j = 0; j < D; j++) for (let i = 0; i < W; i++) if (!inClip(i, j)) G[j * W + i] = 0;
      // RLE: [kind byte, run varint]...
      const out = [];
      for (let c = 0; c < N;) {
        const k = G[c];
        let r = 1;
        while (c + r < N && G[c + r] === k) r++;
        out.push(k);
        let v = r;
        while (v >= 128) { out.push((v & 127) | 128); v >>>= 7; }
        out.push(v);
        c += r;
      }
      ground = { res, x0: r2(gx0), z0: r2(gz0), w: W, d: D, palette: ['', ...kinds.map(k => GROUND[k])], rle: Buffer.from(out).toString('base64') };
    }

    const places = {};
    for (const [k, [e, n]] of Object.entries(this.places)) { const [x, z] = toXZ(e, n); places[k] = [r2(x), r2(z)]; }
    const out = {
      name: this.name, attribution: this.attribution, origin: this.origin, rotationDeg: rotDeg, res,
      bounds: [r2(gx0), r2(gz0), r2(gx0 + W * res), r2(gz0 + D * res)],
      colors, places, boxes, ground,
    };
    let tallest = 0;
    for (let k = 4; k < boxes.length; k += 6) tallest = Math.max(tallest, boxes[k]);
    this.stats = { boxes: boxes.length / 6, colors: colors.length, tallest, w: W * res, d: D * res, ms: performance.now() - t0 };
    return out;
  }

  write(path) {
    const out = this.build();
    const s = JSON.stringify(out);
    writeFileSync(path, s);
    const st = this.stats;
    console.log(`${st.boxes} boxes, ${st.colors} colours, tallest ${st.tallest} m, ${(st.w / 1000).toFixed(2)} × ${(st.d / 1000).toFixed(2)} km` +
      `${out.ground ? ', ground map' : ''} → ${path} (${(s.length / 1e6).toFixed(1)} MB) in ${(st.ms / 1000).toFixed(1)} s`);
    return out;
  }
}

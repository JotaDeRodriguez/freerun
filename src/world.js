// Box world (procedural city, real buildings from OSM via tools/build-city.mjs,
// or a stage's own build function, see stages.js) +
// spatial queries (raycast, segment test) accelerated by a uniform XZ grid.
import * as THREE from 'three';

function mulberry32(a) {
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const PALETTE = ['#c9b9a6', '#a9b4bf', '#d6cfc2', '#9aa5a8', '#c4a98f', '#b8bec7', '#8f9aa6', '#d9d4cc', '#b7a99a', '#a3aeb0'];
const STEEL = '#6f7680';

export class World {
  constructor(scene, renderer, city = null, build = null) {
    this.boxes = [];
    this.cell = 16;
    this.grid = new Map();
    this._empty = [];
    this._stamp = 0;
    this._cl = []; this._ct = []; // scratch: grid cells along a segment + their exit params
    this.city = city;
    this.bounds = city ? city.bounds : null; // [x0, z0, x1, z1] sizes the ground
    if (city) this._buildCity(city); else if (build) build(this); else this._build();
    if (scene) this._makeMeshes(scene, renderer);
  }

  // ------------------------------------------------------------ building
  addBox(x0, y0, z0, x1, y1, z1, color, kind = 'building') {
    const box = {
      min: new THREE.Vector3(x0, y0, z0), max: new THREE.Vector3(x1, y1, z1),
      color: color instanceof THREE.Color ? color : new THREE.Color(color), kind, _s: 0,
    };
    this.boxes.push(box);
    const c = this.cell;
    for (let gx = Math.floor((x0 - 1) / c); gx <= Math.floor((x1 + 1) / c); gx++) {
      for (let gz = Math.floor((z0 - 1) / c); gz <= Math.floor((z1 + 1) / c); gz++) {
        const k = gx * 73856093 ^ gz * 19349663;
        let l = this.grid.get(k);
        if (!l) this.grid.set(k, (l = []));
        l.push(box);
      }
    }
    return box;
  }

  // Real city: flat [x0, z0, x1, z1, height, colourIndex, ...] from build-city.mjs.
  _buildCity(city) {
    const neutral = new THREE.Color('#b8b4ac');
    const cols = city.colors.map((s, i) => {
      const ok = /^#[0-9a-f]{3}([0-9a-f]{3})?$/i.test(s) || s in THREE.Color.NAMES;
      if (!ok) return new THREE.Color(PALETTE[i % PALETTE.length]);
      // OSM colour tags are often pure CSS names ("red"): tint rather than paint
      return new THREE.Color(s).lerp(neutral, 0.45);
    });
    const b = city.boxes;
    for (let i = 0; i < b.length; i += 6) this.addBox(b[i], 0, b[i + 1], b[i + 2], b[i + 4], b[i + 3], cols[b[i + 5]]);
  }

  // Nearest point (spiral search) with no building within `clear` metres.
  findOpen(x, z, clear = 2.5) {
    const free = (px, pz) => {
      for (const b of this.query(px, pz)) {
        if (px > b.min.x - clear && px < b.max.x + clear && pz > b.min.z - clear && pz < b.max.z + clear) return false;
      }
      return true;
    };
    for (let r = 0; r <= 120; r += 1) {
      const n = Math.max(1, Math.round(2 * Math.PI * r / 1.5));
      for (let k = 0; k < n; k++) {
        const a = (k / n) * 2 * Math.PI, px = x + r * Math.cos(a), pz = z + r * Math.sin(a);
        if (free(px, pz)) return new THREE.Vector3(px, 0, pz);
      }
    }
    return new THREE.Vector3(x, 0, z);
  }

  // Tallest flat roof near (x, z): the top of a box at least minSide wide with
  // nothing built on top of its middle. Returns the spawn point on it, or null.
  findRoof(x, z, radius = 150, minSide = 10) {
    const seen = new Set();
    let best = null, bestH = 0;
    for (let px = x - radius; px <= x + radius; px += this.cell / 2) {
      for (let pz = z - radius; pz <= z + radius; pz += this.cell / 2) {
        for (const b of this.query(px, pz)) {
          if (seen.has(b)) continue;
          seen.add(b);
          if (b.max.x - b.min.x < minSide || b.max.z - b.min.z < minSide || b.max.y <= bestH) continue;
          const cx = (b.min.x + b.max.x) / 2, cz = (b.min.z + b.max.z) / 2;
          if (Math.hypot(cx - x, cz - z) > radius) continue;
          let top = 0;
          for (const o of this.query(cx, cz)) {
            if (cx >= o.min.x && cx <= o.max.x && cz >= o.min.z && cz <= o.max.z) top = Math.max(top, o.max.y);
          }
          if (top > b.max.y + 1e-3) continue; // something stands on it here
          best = new THREE.Vector3(cx, b.max.y, cz);
          bestH = b.max.y;
        }
      }
    }
    return best;
  }

  _build() {
    const rng = mulberry32(20261206);
    const BLOCK = 44, R = 7;
    const singles = new Map();
    const key = (a, b) => a * 1000 + b;

    for (let gx = -R; gx <= R; gx++) {
      for (let gz = -R; gz <= R; gz++) {
        const cx = gx * BLOCK, cz = gz * BLOCK;
        if (gx === 0 && gz === 0) { this._plaza(); continue; }
        if (rng() < 0.07) continue; // park
        const dist = Math.hypot(gx, gz);
        const centre = Math.max(0.25, 1.15 - dist / (R * 1.2));
        const color = PALETTE[Math.floor(rng() * PALETTE.length)];
        if (rng() < 0.6) {
          const w = 18 + rng() * 10, d = 18 + rng() * 10;
          let h = 14 + Math.pow(rng(), 1.5) * 95 * centre;
          if (rng() < 0.1) h += 60 * centre;
          const box = this.addBox(cx - w / 2, 0, cz - d / 2, cx + w / 2, h, cz + d / 2, color);
          singles.set(key(gx, gz), box);
          if (h > 45 && rng() < 0.5) {
            const tw = w * (0.4 + rng() * 0.3), td = d * (0.4 + rng() * 0.3);
            this.addBox(cx - tw / 2, h, cz - td / 2, cx + tw / 2, h + h * (0.15 + rng() * 0.3), cz + td / 2, color);
          }
        } else {
          for (const ox of [-7.5, 7.5]) {
            for (const oz of [-7.5, 7.5]) {
              if (rng() < 0.15) continue;
              const s = 8 + rng() * 4.5, s2 = 8 + rng() * 4.5;
              const h = 8 + Math.pow(rng(), 1.4) * 55 * centre;
              const c2 = PALETTE[Math.floor(rng() * PALETTE.length)];
              this.addBox(cx + ox - s / 2, 0, cz + oz - s2 / 2, cx + ox + s / 2, h, cz + oz + s2 / 2, c2);
            }
          }
        }
      }
    }

    // skybridges between neighbouring single towers
    for (let gx = -R; gx <= R; gx++) {
      for (let gz = -R; gz <= R; gz++) {
        const a = singles.get(key(gx, gz));
        if (!a) continue;
        for (const [dx, dz] of [[1, 0], [0, 1]]) {
          const b = singles.get(key(gx + dx, gz + dz));
          if (!b || rng() > 0.4) continue;
          const top = Math.min(a.max.y, b.max.y) - 6;
          if (top < 16) continue;
          const y = 14 + rng() * (top - 14);
          if (dx) {
            const lo = Math.max(a.min.z, b.min.z) + 2.5, hi = Math.min(a.max.z, b.max.z) - 2.5;
            if (hi <= lo) continue;
            const zc = lo + rng() * (hi - lo);
            this.addBox(a.max.x, y, zc - 2, b.min.x, y + 2.5, zc + 2, STEEL, 'steel');
          } else {
            const lo = Math.max(a.min.x, b.min.x) + 2.5, hi = Math.min(a.max.x, b.max.x) - 2.5;
            if (hi <= lo) continue;
            const xc = lo + rng() * (hi - lo);
            this.addBox(xc - 2, y, a.max.z, xc + 2, y + 2.5, b.min.z, STEEL, 'steel');
          }
        }
      }
    }
  }

  // Test area at the origin: a skybridge between two towers.
  _plaza() {
    // two towers + skybridge (z = 0), 30 m up
    this.addBox(-16, 0, -3, -10, 38, 3, '#b9bfc8');
    this.addBox(10, 0, -3, 16, 38, 3, '#b9bfc8');
    this.addBox(-10, 30, -2, 10, 32, 2, STEEL, 'steel');
    // low ledge to practise landing
    this.addBox(-6, 0, -14, 6, 3, -10, '#9aa5a8');
  }

  _makeMeshes(scene, renderer) {
    // facade texture: one 4 m × 4 m floor bay
    const cv = document.createElement('canvas');
    cv.width = cv.height = 128;
    const ctx = cv.getContext('2d');
    ctx.fillStyle = '#eeeae2';
    ctx.fillRect(0, 0, 128, 128);
    const gr = ctx.createLinearGradient(0, 22, 0, 98);
    gr.addColorStop(0, '#5f7894');
    gr.addColorStop(1, '#2c3a4d');
    ctx.fillStyle = gr;
    ctx.fillRect(18, 22, 92, 76);
    ctx.fillStyle = '#eeeae2';
    ctx.fillRect(62, 22, 4, 76);
    ctx.fillStyle = 'rgba(0,0,0,0.12)';
    ctx.fillRect(0, 104, 128, 6);
    const tex = new THREE.CanvasTexture(cv);
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = renderer.capabilities.getMaxAnisotropy();

    const geo = this._boxGeometry();
    const mat = new THREE.MeshStandardMaterial({ map: tex, vertexColors: true, roughness: 0.85, metalness: 0.05 });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    scene.add(mesh);

    // ground: asphalt with an 8 m grid for speed/altitude reference
    const gc = document.createElement('canvas');
    gc.width = gc.height = 256;
    const g = gc.getContext('2d');
    g.fillStyle = '#55585e';
    g.fillRect(0, 0, 256, 256);
    for (let i = 0; i < 1400; i++) {
      const v = 70 + Math.random() * 30;
      g.fillStyle = `rgba(${v},${v},${v + 4},0.35)`;
      g.fillRect(Math.random() * 256, Math.random() * 256, 2, 2);
    }
    g.fillStyle = 'rgba(255,255,255,0.10)';
    g.fillRect(0, 0, 256, 3);
    g.fillRect(0, 0, 3, 256);
    const gt = new THREE.CanvasTexture(gc);
    gt.wrapS = gt.wrapT = THREE.RepeatWrapping;
    gt.colorSpace = THREE.SRGBColorSpace;
    gt.anisotropy = renderer.capabilities.getMaxAnisotropy();
    let gsize = 4000, gcx = 0, gcz = 0;
    if (this.bounds) {
      const [x0, z0, x1, z1] = this.bounds;
      gsize = Math.ceil((Math.max(x1 - x0, z1 - z0) + 3000) / 8) * 8;
      gcx = Math.round((x0 + x1) / 16) * 8; gcz = Math.round((z0 + z1) / 16) * 8;
    }
    gt.repeat.set(gsize / 8, gsize / 8);
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(gsize, gsize),
      new THREE.MeshStandardMaterial({ map: gt, roughness: 0.95 })
    );
    ground.rotation.x = -Math.PI / 2;
    ground.position.set(gcx, 0, gcz);
    ground.receiveShadow = true;
    scene.add(ground);
    if (this.city && this.city.ground) scene.add(this._groundMap(this.city.ground, renderer));
  }

  // Street/sidewalk/park/water map from build-city (RLE class raster, one
  // pixel per cell) laid just above the asphalt; class 0 is transparent.
  _groundMap(g, renderer) {
    const bin = atob(g.rle);
    const cls = new Uint8Array(g.w * g.d);
    for (let p = 0, c = 0; p < bin.length;) {
      const k = bin.charCodeAt(p++);
      let run = 0, sh = 0, v;
      do { v = bin.charCodeAt(p++); run |= (v & 127) << sh; sh += 7; } while (v & 128);
      cls.fill(k, c, c + run);
      c += run;
    }
    const pal = g.palette.map(s => (s ? { r: parseInt(s.slice(1, 3), 16) / 255, g: parseInt(s.slice(3, 5), 16) / 255, b: parseInt(s.slice(5, 7), 16) / 255 } : null)); // sRGB bytes
    const cv = document.createElement('canvas');
    cv.width = g.w; cv.height = g.d;
    const ctx = cv.getContext('2d');
    const img = ctx.createImageData(g.w, g.d), px = img.data;
    let seed = 1;
    for (let c = 0; c < cls.length; c++) {
      const col = pal[cls[c]];
      if (!col) continue;
      seed = (seed * 1103515245 + 12345) & 0x7fffffff;
      const n = 0.93 + 0.14 * (seed / 0x7fffffff); // speckle so big areas aren't flat
      px[c * 4] = Math.min(255, col.r * 255 * n); px[c * 4 + 1] = Math.min(255, col.g * 255 * n);
      px[c * 4 + 2] = Math.min(255, col.b * 255 * n); px[c * 4 + 3] = 255;
    }
    ctx.putImageData(img, 0, 0);
    let src = cv;
    const max = renderer.capabilities.maxTextureSize;
    if (g.w > max || g.d > max) { // shrink to fit the GPU
      const s = max / Math.max(g.w, g.d);
      src = document.createElement('canvas');
      src.width = Math.floor(g.w * s); src.height = Math.floor(g.d * s);
      src.getContext('2d').drawImage(cv, 0, 0, src.width, src.height);
    }
    const tex = new THREE.CanvasTexture(src);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = renderer.capabilities.getMaxAnisotropy();
    const W = g.w * g.res, D = g.d * g.res;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(W, D),
      new THREE.MeshStandardMaterial({ map: tex, roughness: 0.95, transparent: true, alphaTest: 0.5, depthWrite: false,
        polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1 }));
    mesh.rotation.x = -Math.PI / 2;
    mesh.position.set(g.x0 + W / 2, 0.02, g.z0 + D / 2);
    mesh.receiveShadow = true;
    return mesh;
  }

  // All boxes in one indexed buffer: 5 faces each (bottoms on the ground are
  // skipped), world-scale facade UVs, roofs darkened, vertex colours per box.
  _boxGeometry() {
    // [normal axis, normal sign, origin corner, u edge, v edge] with u × v = n
    const FACES = [
      [0, 1, [1, 0, 1], [0, 0, -1], [0, 1, 0]],
      [0, -1, [0, 0, 0], [0, 0, 1], [0, 1, 0]],
      [2, 1, [0, 0, 1], [1, 0, 0], [0, 1, 0]],
      [2, -1, [1, 0, 0], [-1, 0, 0], [0, 1, 0]],
      [1, 1, [0, 1, 1], [1, 0, 0], [0, 0, -1]],
      [1, -1, [0, 0, 0], [1, 0, 0], [0, 0, 1]],
    ];
    let nf = 0;
    for (const b of this.boxes) nf += b.min.y > 0.01 ? 6 : 5;
    const pos = new Float32Array(nf * 12), nor = new Float32Array(nf * 12), uv = new Float32Array(nf * 8), col = new Float32Array(nf * 12);
    const idx = new Uint32Array(nf * 6);
    let f = 0;
    const lo = [0, 0, 0], ext = [0, 0, 0];
    for (const b of this.boxes) {
      lo[0] = b.min.x; lo[1] = b.min.y; lo[2] = b.min.z;
      ext[0] = b.max.x - lo[0]; ext[1] = b.max.y - lo[1]; ext[2] = b.max.z - lo[2];
      for (const [ax, sg, o, u, v] of FACES) {
        if (ax === 1 && sg < 0 && b.min.y <= 0.01) continue;
        const plain = b.kind !== 'building' || ax === 1;
        const shade = b.kind === 'building' && ax === 1 ? 0.72 : 1;
        const r = b.color.r * shade, g = b.color.g * shade, bl = b.color.b * shade;
        for (let k = 0; k < 4; k++) {
          const su = k === 1 || k === 2 ? 1 : 0, sv = k >= 2 ? 1 : 0;
          const vi = f * 4 + k;
          for (let a = 0; a < 3; a++) pos[vi * 3 + a] = lo[a] + (o[a] + u[a] * su + v[a] * sv) * ext[a];
          nor[vi * 3 + ax] = sg;
          col[vi * 3] = r; col[vi * 3 + 1] = g; col[vi * 3 + 2] = bl;
          if (plain) { uv[vi * 2] = 0.01; uv[vi * 2 + 1] = 0.01; }
          else { uv[vi * 2] = pos[vi * 3 + (ax === 0 ? 2 : 0)] / 4; uv[vi * 2 + 1] = pos[vi * 3 + 1] / 4; }
        }
        const i0 = f * 4;
        idx.set([i0, i0 + 1, i0 + 2, i0, i0 + 2, i0 + 3], f * 6);
        f++;
      }
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
    geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
    geo.setIndex(new THREE.BufferAttribute(idx, 1));
    geo.computeBoundingSphere();
    return geo;
  }

  // ------------------------------------------------------------- queries
  query(x, z) {
    const c = this.cell;
    const k = Math.floor(x / c) * 73856093 ^ Math.floor(z / c) * 19349663;
    return this.grid.get(k) || this._empty;
  }

  // Grid cells crossed by the XZ projection of a→b, in order. Fills this._cl with
  // the cells' box lists and this._ct with the segment parameter (0..1) at which
  // the segment leaves each cell. Returns the count.
  _cells(ax, az, bx, bz) {
    const c = this.cell, cl = this._cl || (this._cl = []), ct = this._ct || (this._ct = []);
    let ix = Math.floor(ax / c), iz = Math.floor(az / c);
    const dx = bx - ax, dz = bz - az;
    const sx = dx > 0 ? 1 : -1, sz = dz > 0 ? 1 : -1;
    const tdx = dx !== 0 ? Math.abs(c / dx) : Infinity, tdz = dz !== 0 ? Math.abs(c / dz) : Infinity;
    let tmx = dx !== 0 ? ((ix + (dx > 0 ? 1 : 0)) * c - ax) / dx : Infinity;
    let tmz = dz !== 0 ? ((iz + (dz > 0 ? 1 : 0)) * c - az) / dz : Infinity;
    let n = 0;
    for (let guard = 0; guard < 4096; guard++) {
      const te = Math.min(tmx, tmz, 1);
      const l = this.grid.get(ix * 73856093 ^ iz * 19349663);
      if (l) { cl[n] = l; ct[n] = te; n++; }
      if (te >= 1) break;
      if (tmx < tmz) { tmx += tdx; ix += sx; } else { tmz += tdz; iz += sz; }
    }
    return n;
  }

  // Ray vs boxes (+ ground plane). Returns {distance, point, normal} or null.
  raycast(o, d, maxDist, minDist = 0, includeGround = true, shrink = 0) {
    let best = maxDist, axis = -1, sign = 0;
    if (includeGround && d.y < -1e-9) {
      const t = -o.y / d.y;
      if (t >= minDist && t < best) { best = t; axis = 1; sign = 1; }
    }
    const ix = 1 / d.x, iy = 1 / d.y, iz = 1 / d.z;
    const stamp = this._stamp = (this._stamp | 0) + 1;
    const nc = this._cells(o.x, o.z, o.x + d.x * maxDist, o.z + d.z * maxDist);
    for (let ci = 0; ci < nc; ci++) {
     if (ci > 0 && best <= this._ct[ci - 1] * maxDist) break; // later cells can't hold a nearer hit
     const list = this._cl[ci];
     for (let li = 0; li < list.length; li++) {
      const b = list[li];
      if (b._s === stamp) continue;
      b._s = stamp;
      let t1 = (b.min.x + shrink - o.x) * ix, t2 = (b.max.x - shrink - o.x) * ix;
      let tmin = Math.min(t1, t2), tmax = Math.max(t1, t2), ax = 0;
      t1 = (b.min.y + shrink - o.y) * iy; t2 = (b.max.y - shrink - o.y) * iy;
      let a = Math.min(t1, t2);
      if (a > tmin) { tmin = a; ax = 1; }
      tmax = Math.min(tmax, Math.max(t1, t2));
      t1 = (b.min.z + shrink - o.z) * iz; t2 = (b.max.z - shrink - o.z) * iz;
      a = Math.min(t1, t2);
      if (a > tmin) { tmin = a; ax = 2; }
      tmax = Math.min(tmax, Math.max(t1, t2));
      if (!(tmax >= tmin) || tmin < minDist || tmin >= best) continue;
      best = tmin; axis = ax;
      sign = -Math.sign(ax === 0 ? d.x : ax === 1 ? d.y : d.z);
     }
    }
    if (axis < 0) return null;
    const normal = new THREE.Vector3(axis === 0 ? sign : 0, axis === 1 ? sign : 0, axis === 2 ? sign : 0);
    return { distance: best, point: o.clone().addScaledVector(d, best), normal };
  }

  // First box the segment a→b passes through (boxes shrunk by `shrink` so a rope
  // lying along a face doesn't count; the first `skip` metres are ignored).
  segmentBox(a, b, shrink = 0.06, skip = 0.03) {
    const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    const len = Math.sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-6) return null;
    const t0 = skip / len;
    const ix = 1 / dx, iy = 1 / dy, iz = 1 / dz;
    let best = null, bestT = 1;
    const stamp = this._stamp = (this._stamp | 0) + 1;
    const nc = this._cells(a.x, a.z, b.x, b.z);
    for (let ci = 0; ci < nc; ci++) {
     if (ci > 0 && best && bestT <= this._ct[ci - 1]) break;
     const list = this._cl[ci];
     for (let li = 0; li < list.length; li++) {
      const bx = list[li], mn = bx.min, mx = bx.max;
      if (bx._s === stamp) continue;
      bx._s = stamp;
      let t1 = (mn.x + shrink - a.x) * ix, t2 = (mx.x - shrink - a.x) * ix;
      let tmin = t1 < t2 ? t1 : t2, tmax = t1 < t2 ? t2 : t1;
      t1 = (mn.y + shrink - a.y) * iy; t2 = (mx.y - shrink - a.y) * iy;
      if (t1 > t2) { const q = t1; t1 = t2; t2 = q; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      t1 = (mn.z + shrink - a.z) * iz; t2 = (mx.z - shrink - a.z) * iz;
      if (t1 > t2) { const q = t1; t1 = t2; t2 = q; }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (!(tmax >= tmin) || tmax < t0) continue;
      const te = tmin > t0 ? tmin : t0;
      if (te <= bestT) { bestT = te; best = bx; }
     }
    }
    return best;
  }

  // The edge of `box` closest to segment P→Q: where a rope sweeping onto the box
  // first touches it. Returns the wrap point (nudged just outside the edge) and
  // the edge direction.
  contactEdge(box, P, Q) {
    const mn = box.min, mx = box.max;
    const lo = [mn.x, mn.y, mn.z], hi = [mx.x, mx.y, mx.z];
    let bestD = Infinity, best = null;
    const e0 = [0, 0, 0], e1 = [0, 0, 0];
    for (let a = 0; a < 3; a++) {
      const b = (a + 1) % 3, c = (a + 2) % 3;
      for (let sb = 0; sb < 2; sb++) {
        for (let sc = 0; sc < 2; sc++) {
          e0[a] = lo[a]; e1[a] = hi[a];
          e0[b] = e1[b] = sb ? hi[b] : lo[b];
          e0[c] = e1[c] = sc ? hi[c] : lo[c];
          // skip the edge the rope is already bent around (it passes through the pivot)
          if (closestSegSeg(P.x, P.y, P.z, P.x, P.y, P.z, e0[0], e0[1], e0[2], e1[0], e1[1], e1[2]).d2 < 0.12 * 0.12) continue;
          const r = closestSegSeg(P.x, P.y, P.z, Q.x, Q.y, Q.z, e0[0], e0[1], e0[2], e1[0], e1[1], e1[2]);
          if (r.d2 < bestD) {
            bestD = r.d2;
            const out = [0, 0, 0];
            out[b] = sb ? 1 : -1; out[c] = sc ? 1 : -1;
            const pt = [e0[0] + (e1[0] - e0[0]) * r.t, e0[1] + (e1[1] - e0[1]) * r.t, e0[2] + (e1[2] - e0[2]) * r.t];
            const dir = [0, 0, 0]; dir[a] = 1;
            best = { pt, out, dir };
          }
        }
      }
    }
    if (!best) return null;
    const nudge = 0.04;
    return {
      p: new THREE.Vector3(best.pt[0] + best.out[0] * nudge, best.pt[1] + best.out[1] * nudge, best.pt[2] + best.out[2] * nudge),
      dir: new THREE.Vector3(best.dir[0], best.dir[1], best.dir[2]),
    };
  }

  // Does the segment a→b pass through geometry (ignoring the last `trim` metres at b)?
  segmentBlocked(a, b, trim = 0.3) {
    const d = new THREE.Vector3().subVectors(b, a);
    const len = d.length();
    if (len <= trim + 0.05) return false;
    d.divideScalar(len);
    return !!this.raycast(a, d, len - trim, 0.05, false, 0.08);
  }
}

// Closest points between segments p1→q1 and p2→q2 (Ericson, RTCD 5.1.9).
// Returns t on the second segment and the squared distance.
const _cs = { t: 0, d2: 0 };
function closestSegSeg(p1x, p1y, p1z, q1x, q1y, q1z, p2x, p2y, p2z, q2x, q2y, q2z) {
  const d1x = q1x - p1x, d1y = q1y - p1y, d1z = q1z - p1z;
  const d2x = q2x - p2x, d2y = q2y - p2y, d2z = q2z - p2z;
  const rx = p1x - p2x, ry = p1y - p2y, rz = p1z - p2z;
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;
  let s = 0, t = 0;
  if (a < 1e-12 && e < 1e-12) { s = t = 0; }
  else if (a < 1e-12) { s = 0; t = Math.min(1, Math.max(0, f / e)); }
  else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e < 1e-12) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
    else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      s = denom > 1e-12 ? Math.min(1, Math.max(0, (b * f - c * e) / denom)) : 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
      else if (t > 1) { t = 1; s = Math.min(1, Math.max(0, (b - c) / a)); }
    }
  }
  const cx = p1x + d1x * s - (p2x + d2x * t), cy = p1y + d1y * s - (p2y + d2y * t), cz = p1z + d1z * s - (p2z + d2z * t);
  _cs.t = t; _cs.d2 = cx * cx + cy * cy + cz * cz;
  return _cs;
}

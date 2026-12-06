// Load the OSM city headlessly; check spawn points, query speed, and that the
// grid-accelerated raycast/segmentBox agree with brute force.
import * as THREE from 'three';
import { readFileSync } from 'node:fs';
import { World } from '../src/world.js';
const city = JSON.parse(readFileSync('public/nyc-midtown.json', 'utf8'));
let t = performance.now();
const w = new World(null, null, city);
console.log(`world: ${w.boxes.length} boxes, ${w.grid.size} cells, built in ${(performance.now() - t).toFixed(0)} ms`);
let maxList = 0, sum = 0; for (const l of w.grid.values()) { maxList = Math.max(maxList, l.length); sum += l.length; }
console.log(`boxes per cell: avg ${(sum / w.grid.size).toFixed(1)}, max ${maxList}`);
for (const [k, [x, z]] of Object.entries(city.places)) {
  const p = w.findOpen(x, z);
  const up = w.raycast(new THREE.Vector3(p.x, 1, p.z), new THREE.Vector3(0, 1, 0), 1000, 0, false);
  console.log(`  ${k.padEnd(15)} (${x}, ${z}) → open (${p.x.toFixed(1)}, ${p.z.toFixed(1)}) moved ${Math.hypot(p.x - x, p.z - z).toFixed(1)} m, sky ${up ? 'BLOCKED' : 'clear'}`);
}
// brute-force reference
function bruteRay(o, d, maxD) {
  let best = maxD, hit = false;
  for (const b of w.boxes) {
    let tmin = 0, tmax = maxD;
    for (const a of ['x', 'y', 'z']) {
      const inv = 1 / d[a]; let t1 = (b.min[a] - o[a]) * inv, t2 = (b.max[a] - o[a]) * inv;
      if (t1 > t2) [t1, t2] = [t2, t1];
      tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
    }
    if (tmax >= tmin && tmin < best) { best = tmin; hit = true; }
  }
  return hit ? best : null;
}
let rng = 12345; const rnd = () => ((rng = (rng * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
let mism = 0, n = 2000;
const o = new THREE.Vector3(), d = new THREE.Vector3();
t = performance.now();
const rays = [];
for (let i = 0; i < n; i++) {
  const p = w.findOpen((rnd() - 0.5) * 2000, (rnd() - 0.5) * 2000, 1);
  o.set(p.x, 1 + rnd() * 40, p.z); d.set(rnd() - 0.5, rnd() * 0.8, rnd() - 0.5).normalize();
  rays.push([o.clone(), d.clone()]);
}
t = performance.now();
const fast = rays.map(([o, d]) => w.raycast(o, d, 600, 0, false));
const dtFast = performance.now() - t;
t = performance.now();
for (let i = 0; i < n; i++) {
  const ref = bruteRay(rays[i][0], rays[i][1], 600), f = fast[i];
  if ((ref == null) !== (f == null) || (ref != null && Math.abs(ref - f.distance) > 1e-6)) mism++;
}
const dtBrute = performance.now() - t;
console.log(`raycast 600 m: ${(dtFast / n * 1000).toFixed(1)} µs/ray grid vs ${(dtBrute / n * 1000).toFixed(0)} µs brute, mismatches ${mism}/${n}`);
// segment queries like the rope does (90 m)
t = performance.now();
let hits = 0;
for (let i = 0; i < 20000; i++) {
  const [o, d] = rays[i % n];
  if (w.segmentBox(o, o.clone().addScaledVector(d, 90))) hits++;
}
console.log(`segmentBox 90 m: ${((performance.now() - t) / 20000 * 1000).toFixed(1)} µs each (${hits} hits)`);

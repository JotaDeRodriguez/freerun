// Headless check of public/berlin-mitte.json: box count, tallest box, spawn
// spots, and landmark heights (max box top near each one's lat/lon).
//   node tools/berlin-test.mjs [city.json]
import * as THREE from 'three';
import { readFileSync, statSync } from 'node:fs';
import { World } from '../src/world.js';
import { localProjector } from './lib/citybuild.mjs';

const FILE = process.argv[2] || 'public/berlin-mitte.json';
const city = JSON.parse(readFileSync(FILE, 'utf8'));
let t = performance.now();
const w = new World(null, null, city);
console.log(`${FILE}: ${(statSync(FILE).size / 1e6).toFixed(2)} MB, ${w.boxes.length} boxes, world built in ${(performance.now() - t).toFixed(0)} ms`);
let top = w.boxes[0];
for (const b of w.boxes) if (b.max.y > top.max.y) top = b;
console.log(`tallest box: ${top.max.y} m, ${(top.max.x - top.min.x).toFixed(1)} × ${(top.max.z - top.min.z).toFixed(1)} m at (${top.min.x}, ${top.min.z})`);

for (const [k, [x, z]] of Object.entries(city.places)) {
  const p = w.findOpen(x, z);
  const up = w.raycast(new THREE.Vector3(p.x, 1, p.z), new THREE.Vector3(0, 1, 0), 1000, 0, false);
  console.log(`  ${k.padEnd(18)} (${x}, ${z}) → open (${p.x.toFixed(1)}, ${p.z.toFixed(1)}) moved ${Math.hypot(p.x - x, p.z - z).toFixed(1)} m, sky ${up ? 'BLOCKED' : 'clear'}`);
}

const P = localProjector(city.origin), ra = city.rotationDeg * Math.PI / 180, ca = Math.cos(ra), sa = Math.sin(ra);
const xz = (lat, lon) => { const [e, n] = P.en(lat, lon); return [e * ca - n * sa, -(e * sa + n * ca)]; };
const maxNear = (lat, lon, r) => {
  const [x, z] = xz(lat, lon);
  let h = 0, at = null;
  for (const b of w.boxes) {
    const dx = Math.max(b.min.x - x, 0, x - b.max.x), dz = Math.max(b.min.z - z, 0, z - b.max.z);
    if (Math.hypot(dx, dz) <= r && b.max.y > h) { h = b.max.y; at = b; }
  }
  return [h, at ? Math.hypot((at.min.x + at.max.x) / 2 - x, (at.min.z + at.max.z) / 2 - z) : NaN];
};
console.log('landmark heights (max box top within r):');
for (const [k, lat, lon, r, ref] of [
  ['Fernsehturm', 52.52086, 13.40940, 30, 368], ['Berliner Dom', 52.51907, 13.40106, 40, 98],
  ['Park Inn Alexanderplatz', 52.52290, 13.41305, 30, 125], ['Kollhoff Tower', 52.50964, 13.37507, 25, 103],
  ['Brandenburger Tor', 52.51627, 13.37770, 20, 26],
  ['Rotes Rathaus', 52.51860, 13.40830, 50, 74], ['Französischer Dom', 52.51427, 13.39209, 20, 69],
]) {
  const [h, d] = maxNear(lat, lon, r);
  console.log(`  ${k.padEnd(24)} ${String(h).padStart(5)} m (real ≈ ${ref} m; box centre ${d.toFixed(0)} m from point)`);
}
// tower cross-sections: how many 1.5 m cells reach each height near the shaft
{
  const [x, z] = xz(52.52082, 13.40941);
  const near = []; for (const b of w.boxes) if (Math.hypot((b.min.x + b.max.x) / 2 - x, (b.min.z + b.max.z) / 2 - z) < 25) near.push(b);
  const sec = (y) => { let a = 0; for (const b of near) if (b.max.y >= y) a += (b.max.x - b.min.x) * (b.max.z - b.min.z); return Math.sqrt(a / Math.PI) * 2; };
  console.log('Fernsehturm equivalent diameter at height: ' + [2, 50, 100, 150, 200, 240, 260, 360].map(y => `${y} m: ${sec(y).toFixed(1)} m`).join(', '));
}

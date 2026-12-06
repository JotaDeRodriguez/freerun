// Headless check of the Shinjuku stage: load it into World, check spawn spots,
// and spot-check skyscraper heights against their real lat/lon.
//   node tools/tokyo-test.mjs [public/tokyo-shinjuku.json]
import * as THREE from 'three';
import { readFileSync, statSync } from 'node:fs';
import { World } from '../src/world.js';
import { localProjector } from './lib/citybuild.mjs';

const FILE = process.argv[2] || 'public/tokyo-shinjuku.json';
const city = JSON.parse(readFileSync(FILE, 'utf8'));
let t = performance.now();
const w = new World(null, null, city);
let tallest = null;
for (const b of w.boxes) if (!tallest || b.max.y > tallest.max.y) tallest = b;
console.log(`${FILE}: ${(statSync(FILE).size / 1e6).toFixed(2)} MB, ${w.boxes.length} boxes, built in ${(performance.now() - t).toFixed(0)} ms`);
console.log(`tallest box ${tallest.max.y} m at (${((tallest.min.x + tallest.max.x) / 2).toFixed(0)}, ${((tallest.min.z + tallest.max.z) / 2).toFixed(0)})`);
console.log(`attribution: ${city.attribution}`);

console.log('places:');
for (const [k, [x, z]] of Object.entries(city.places)) {
  const p = w.findOpen(x, z);
  const moved = Math.hypot(p.x - x, p.z - z);
  const up = w.raycast(new THREE.Vector3(p.x, 1, p.z), new THREE.Vector3(0, 1, 0), 1000, 0, false);
  const ok = moved < 120 && !up;
  console.log(`  ${ok ? 'OK  ' : 'FAIL'} ${k.padEnd(30)} (${x}, ${z}) → open (${p.x.toFixed(1)}, ${p.z.toFixed(1)}) moved ${moved.toFixed(1)} m, sky ${up ? 'BLOCKED' : 'clear'}`);
}

// world XZ of a lat/lon (same transform as CityBuilder)
const P = localProjector(city.origin);
const ra = city.rotationDeg * Math.PI / 180, ca = Math.cos(ra), sa = Math.sin(ra);
const xz = (lat, lon) => { const [e, n] = P.en(lat, lon); return [e * ca - n * sa, -(e * sa + n * ca)]; };
const maxNear = (x, z, r) => {
  let m = 0;
  for (const b of w.boxes) {
    const dx = Math.max(b.min.x - x, 0, x - b.max.x), dz = Math.max(b.min.z - z, 0, z - b.max.z);
    if (dx * dx + dz * dz <= r * r) m = Math.max(m, b.max.y);
  }
  return m;
};
console.log('spot checks (max box height within 30 m / 60 m of the lat/lon):');
for (const [k, lat, lon, real] of [
  ['Tokyo Metropolitan Govt Bldg No.1', 35.68950, 139.69172, 243],
  ['Mode Gakuen Cocoon Tower', 35.69158, 139.69709, 204],
  ['Shinjuku Park Tower', 35.68549, 139.69075, 235],
  ['NTT Docomo Yoyogi Bldg', 35.68440, 139.70312, 240],
  ['Shinjuku Mitsui Bldg', 35.69191, 139.69390, 225],
  ['Tokyu Kabukicho Tower', 35.69586, 139.70068, 225],
]) {
  const [x, z] = xz(lat, lon);
  console.log(`  ${k.padEnd(34)} real ≈ ${real} m → ${maxNear(x, z, 30)} m / ${maxNear(x, z, 60)} m`);
}

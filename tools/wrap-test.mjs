// Rope wrapping checks (node tools/wrap-test.mjs)
import * as THREE from 'three';
import { Body, DEFAULTS, S, A, N } from '../src/physics.js';
import { World } from '../src/world.js';
const STEP = 1 / 120;

function makeWorld(boxes) {
  const w = Object.create(World.prototype);
  w.boxes = []; w.grid = new Map(); w.cell = 16; w._empty = []; w._geoms = [];
  for (const b of boxes) {
    // reuse addBox's grid insert without geometry
    const box = { min: new THREE.Vector3(...b[0]), max: new THREE.Vector3(...b[1]) };
    w.boxes.push(box);
    for (let gx = Math.floor((box.min.x - 1) / 16); gx <= Math.floor((box.max.x + 1) / 16); gx++)
      for (let gz = Math.floor((box.min.z - 1) / 16); gz <= Math.floor((box.max.z + 1) / 16); gz++) {
        const k = gx * 73856093 ^ gz * 19349663; let l = w.grid.get(k); if (!l) w.grid.set(k, (l = [])); l.push(box);
      }
  }
  return w;
}
function place(b, offset) { for (let i = 0; i < N; i++) { b.x[i].add(offset); b.prev[i].copy(b.x[i]); b.xr[i].copy(b.x[i]); } }

// 1) Tetherball, zero gravity: pillar 1×1 m, rope anchored on its +x face.
{
  const world = makeWorld([[[-0.5, 0, -0.5], [0.5, 100, 0.5]]]);
  const b = new Body({ ...DEFAULTS, gravity: 0, dragCoef: 0, autoClimb: false }, world);
  b.reset(new THREE.Vector3(0, 50, 0), 0);
  place(b, new THREE.Vector3(8, 0, 0));
  b.groundContact = false; b.coyote = 0;
  const anchor = new THREE.Vector3(0.5, b.x[A].y, 0);
  b.attachRope(0, anchor);
  for (let i = 0; i < N; i++) b.v[i].set(0, 0, 6); // tangential
  const e0 = b.stats({}).energy;
  let maxWraps = 0, minFree = 99, pen = 0, bad = false;
  for (let k = 0; k < 6 / STEP; k++) {
    b.step(STEP);
    const r = b.ropes[0];
    maxWraps = Math.max(maxWraps, r.wraps.length);
    minFree = Math.min(minFree, r.length - r.fixed);
    if (Math.abs(b.x[A].x) < 0.5 && Math.abs(b.x[A].z) < 0.5) pen++;
    if (!isFinite(b.x[A].x)) { bad = true; break; }
    // the free segment must never pass through the pillar
    if (world.segmentBox(Body.pivot(r), b.x[A])) pen++;
  }
  const s = b.stats({}), r = b.ropes[0];
  console.log(`TETHERBALL: wraps ${r.wraps.length} (max ${maxWraps}), free ${(r.length - r.fixed).toFixed(2)} m (min ${minFree.toFixed(2)}), speed ${s.speed.toFixed(2)} m/s, dE ${(s.energy - e0).toFixed(1)} J of ${e0.toFixed(0)}, rope-through-pillar frames ${pen}, NaN ${bad}`);
  // now reverse: velocity flips → should unwrap
  for (let i = 0; i < N; i++) b.v[i].negate();
  let minW = 99;
  for (let k = 0; k < 9 / STEP; k++) { b.step(STEP); minW = Math.min(minW, b.ropes[0].wraps.length); }
  console.log(`  reversed 9s: wraps now ${b.ropes[0].wraps.length} (min ${minW}), free ${(b.ropes[0].length - b.ropes[0].fixed).toFixed(2)}`);
}

// 2) Swing around a building corner with gravity: anchor high on the -z face near the +x corner,
//    body starts out to the side and swings past the corner.
{
  const world = makeWorld([[[-20, 0, 0], [0, 40, 20]]]); // building occupying x<0, z>0
  const b = new Body({ ...DEFAULTS, autoClimb: false }, world);
  b.reset(new THREE.Vector3(0, 0, 0), 0);
  const anchor = new THREE.Vector3(-3, 35, 0); // on the -z face (z=0), 3 m from the corner
  // start hanging at (-3, 15, -12): out in front of the face; then give it +x,+z velocity to swing round the corner
  place(b, new THREE.Vector3(-3, 15, -12).sub(b.x[A]));
  b.groundContact = false; b.coyote = 0;
  b.attachRope(0, anchor);
  for (let i = 0; i < N; i++) b.v[i].set(10, 0, 8);
  let maxW = 0, through = 0, eMax = 0;
  const e0 = b.stats({}).energy;
  for (let k = 0; k < 5 / STEP; k++) {
    b.step(STEP);
    const r = b.ropes[0];
    maxW = Math.max(maxW, r.wraps.length);
    if (world.segmentBox(Body.pivot(r), b.x[A])) through++;
    eMax = Math.max(eMax, b.stats({}).energy - e0 - b.muscleWork); // gain the muscles do not account for
  }
  const r = b.ropes[0];
  console.log(`CORNER: max wraps ${maxW}, end wraps ${r.wraps.length}${r.wraps.length ? ' at ' + r.wraps.map(w => w.p.toArray().map(v => v.toFixed(2)).join(',')).join(' | ') : ''}, rope-through-building frames ${through}, max unexplained energy gain ${eMax.toFixed(1)} J (muscle work ${b.muscleWork.toFixed(0)} J)`);
}

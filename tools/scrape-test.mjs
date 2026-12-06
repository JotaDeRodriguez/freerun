// Swing whose arc dips below the ground: the body should scrape and lose energy, never gain it.
import * as THREE from 'three';
import { Body, DEFAULTS, S, F, N } from '../src/physics.js';
const noWorld = { query: () => [] };
const STEP = 1 / 120;
export function scrape(params = {}, label = '') {
  const b = new Body({ ...DEFAULTS, ...params }, noWorld);
  const anchor = new THREE.Vector3(0, 25, 0);
  b.reset(new THREE.Vector3(0, 0, 0), 0);
  // place body hanging from a 26 m rope at 50 deg, released from rest
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 50 * Math.PI / 180);
  const hang = b.x.map((p) => p.clone().sub(b.x[S]).add(new THREE.Vector3(0, -26, 0)));
  for (let i = 0; i < N; i++) { b.x[i].copy(hang[i]).applyQuaternion(q).add(anchor); b.prev[i].copy(b.x[i]); b.xr[i].copy(b.x[i]); b.v[i].set(0, 0, 0); }
  b.groundContact = false; b.coyote = 0;
  b.attachRope(0, anchor);
  let gainWhileGrounded = 0, maxBounceY = 0, groundedSteps = 0, lastE = b.stats({}).energy, touched = false, maxVy = 0;
  for (let k = 0; k < 6 / STEP; k++) {
    b.step(STEP);
    const s = b.stats({});
    if (b.groundContact) { groundedSteps++; touched = true; if (s.energy > lastE) gainWhileGrounded += s.energy - lastE; }
    if (touched) { maxBounceY = Math.max(maxBounceY, b.x[F].y); maxVy = Math.max(maxVy, s.vel.y); }
    lastE = s.energy;
  }
  console.log(`${label.padEnd(18)} grounded ${(groundedSteps * STEP).toFixed(2)}s  energy gained while grounded ${(gainWhileGrounded / 1000).toFixed(2)} kJ  max feet y after touch ${maxBounceY.toFixed(2)} m  max COM vy ${maxVy.toFixed(2)}`);
}
scrape({}, 'current');
scrape({ uprightStiffness: 0, uprightDamping: 0, legUprightStiffness: 0, legUprightDamping: 0 }, 'no balance');

// Headless checks of the body physics (node tools/physics-test.mjs)
import * as THREE from 'three';
import { Body, DEFAULTS, S, F, A, N } from '../src/physics.js';

const noWorld = { query: () => [] };
const STEP = 1 / 120;

function audit() {
  const p = { ...DEFAULTS, gravity: 0, dragCoef: 0 };
  const b = new Body(p, noWorld);
  b.reset(new THREE.Vector3(0, 100, 0), 0);
  b.groundContact = false; b.coyote = 0;
  for (let i = 0; i < N; i++) b.v[i].set(1, 0.5, -2); // drift
  const s0 = b.stats({}); const P0 = s0.P.clone(); const L0 = s0.L.clone();
  let t = 0;
  for (let k = 0; k < 600; k++) {
    t += STEP;
    b.ctrl.move.set(Math.sin(t * 5), 0, Math.cos(t * 3)); // flail legs
    b.step(STEP);
  }
  const s1 = b.stats({});
  console.log('AUDIT zero-g flailing 5s: |dP| =', s1.P.clone().sub(P0).length().toExponential(2),
    ' |dL(about COM)| =', s1.L.clone().sub(L0).length().toExponential(2), ' L0=', L0.length().toFixed(3));
}

function swing(mode, seconds = 40) {
  const p = { ...DEFAULTS, dragCoef: 0.25 };
  const b = new Body(p, noWorld);
  b.reset(new THREE.Vector3(0, 50, 0), 0);
  // hang from an anchor 8 m above shoulders, displaced 15 deg
  const anchor = new THREE.Vector3(0, b.x[A].y + 8, 0);
  b.groundContact = false; b.coyote = 0;
  b.attachRope(0, anchor);
  // tilt whole body about anchor by 15deg around x axis
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 15 * Math.PI / 180);
  for (let i = 0; i < N; i++) { b.x[i].sub(anchor).applyQuaternion(q).add(anchor); b.prev[i].copy(b.x[i]); b.xr[i].copy(b.x[i]); }
  const e0 = b.stats({}).energy;
  let maxAng = 0, t = 0, work0 = 0;
  for (let k = 0; k < seconds / STEP; k++) {
    t += STEP;
    // swing phase: rope angle and angular velocity in the y-z plane
    const r = b.x[A].clone().sub(anchor);
    const ang = Math.atan2(r.z, -r.y);
    const vz = b.v[A].z;
    if (mode === 'legs') {
      // kick legs forward (direction of motion) while moving, like a child
      b.ctrl.move.set(0, 0, Math.sign(vz));
    } else if (mode === 'reel') {
      // shorten at the bottom, pay out near the extremes
      b.ctrl.climb = Math.abs(ang) < 0.12 ? 1 : (Math.abs(vz) < 0.8 ? -0.35 : 0);
    } else b.ctrl.move.set(0, 0, 0);
    b.step(STEP);
    if (t > seconds - 6) maxAng = Math.max(maxAng, Math.abs(ang));
  }
  const s = b.stats({});
  console.log(`SWING ${mode.padEnd(5)} ${seconds}s: amplitude ${(maxAng * 180 / Math.PI).toFixed(1)} deg (start 15), dE=${((s.energy - e0) / 1000).toFixed(2)} kJ, muscle work=${(b.muscleWork / 1000).toFixed(2)} kJ, rope=${b.ropes[0].length.toFixed(2)} m`);
}

function standing() {
  const p = { ...DEFAULTS };
  const b = new Body(p, noWorld);
  b.reset(new THREE.Vector3(0, 0, 0), 0);
  for (let k = 0; k < 240; k++) b.step(STEP);
  console.log('STAND 2s: shoulder y', b.x[S].y.toFixed(3), 'feet y', b.x[F].y.toFixed(3), 'grounded', b.groundContact);
  b.ctrl.move.set(1, 0, 0);
  for (let k = 0; k < 240; k++) b.step(STEP);
  console.log('RUN 2s: speed', b.stats({}).speed.toFixed(2), 'shoulder y', b.x[S].y.toFixed(3), 'x', b.x[S].x.toFixed(2));
  b.jumpRequest = true;
  let maxY = 0;
  for (let k = 0; k < 240; k++) { b.step(STEP); maxY = Math.max(maxY, b.x[F].y); }
  console.log('JUMP: max feet height', maxY.toFixed(2), 'grounded after', b.groundContact, 'shoulder y', b.x[S].y.toFixed(3));
}

audit();
standing();
swing('none');
swing('legs');
swing('reel');

import * as THREE from 'three';
import { Body, DEFAULTS, S, N } from '../src/physics.js';
const noWorld = { query: () => [] };
const STEP = 1 / 120;

function run(strategy, extra = {}, seconds = 40, ropeLen = 8) {
  const p = { ...DEFAULTS, ...extra };
  const b = new Body(p, noWorld);
  b.reset(new THREE.Vector3(0, 50, 0), 0);
  const anchor = new THREE.Vector3(0, b.x[S].y + ropeLen, 0);
  b.groundContact = false; b.coyote = 0;
  b.attachRope(0, anchor);
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 15 * Math.PI / 180);
  for (let i = 0; i < N; i++) { b.x[i].sub(anchor).applyQuaternion(q).add(anchor); b.prev[i].copy(b.x[i]); b.xr[i].copy(b.x[i]); }
  let maxAng = 0, t = 0;
  for (let k = 0; k < seconds / STEP; k++) {
    t += STEP;
    const r = b.x[S].clone().sub(anchor);
    const ang = Math.atan2(r.z, -r.y);
    const om = (r.y * b.v[S].z - r.z * b.v[S].y) / r.lengthSq(); // sign of angular velocity
    strategy(b, ang, -om, t);
    b.step(STEP);
    if (t > seconds - 6) maxAng = Math.max(maxAng, Math.abs(ang));
  }
  return { amp: maxAng * 180 / Math.PI, work: b.muscleWork / 1000, len: b.ropes[0].length };
}

console.log('baseline', run(() => {}));
// legs: target = sign(cos(phase+off)) where phase = atan2(om*k, ang)
for (const off of [0, 45, 90, 135, 180, 225, 270, 315]) {
  const o = off * Math.PI / 180;
  const res = run((b, ang, om) => {
    const ph = Math.atan2(om * 1.0, ang);
    b.ctrl.move.set(0, 0, Math.sign(Math.cos(ph + o)));
  });
  console.log('legs off', off, res.amp.toFixed(1), 'work', res.work.toFixed(2));
}
// reel: climb near bottom, pay out near extremes, regulated to keep mean length
const reel = (b, ang, om) => {
  const L = b.ropes[0].length;
  if (Math.abs(ang) < 0.1) b.ctrl.climb = 1;
  else if (Math.abs(om) < 0.25 && L < 8) b.ctrl.climb = -1;
  else b.ctrl.climb = 0;
};
console.log('reel 600W', run(reel));
console.log('reel 1200W', run(reel, { climbPower: 1200, climbMaxSpeed: 3 }));

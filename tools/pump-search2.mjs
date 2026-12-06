import * as THREE from 'three';
import { Body, DEFAULTS, S, N } from '../src/physics.js';
const noWorld = { query: () => [] };
const STEP = 1 / 120;
function run(strategy, extra = {}, seconds = 40) {
  const b = new Body({ ...DEFAULTS, ...extra }, noWorld);
  b.reset(new THREE.Vector3(0, 50, 0), 0);
  const anchor = new THREE.Vector3(0, b.x[S].y + 8, 0);
  b.groundContact = false; b.coyote = 0; b.attachRope(0, anchor);
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 15 * Math.PI / 180);
  for (let i = 0; i < N; i++) { b.x[i].sub(anchor).applyQuaternion(q).add(anchor); b.prev[i].copy(b.x[i]); b.xr[i].copy(b.x[i]); }
  let maxAng = 0, t = 0;
  for (let k = 0; k < seconds / STEP; k++) {
    t += STEP;
    const r = b.x[S].clone().sub(anchor);
    const ang = Math.atan2(r.z, -r.y);
    const om = -(r.y * b.v[S].z - r.z * b.v[S].y) / r.lengthSq();
    strategy(b, ang, om); b.step(STEP);
    if (t > seconds - 6) maxAng = Math.max(maxAng, Math.abs(ang));
  }
  return (maxAng * 180 / Math.PI).toFixed(1);
}
console.log('no drag, passive:', run(() => {}, { dragCoef: 0 }));
console.log('no drag, compliance 0:', run(() => {}, { dragCoef: 0, ropeCompliance: 0 }));
console.log('no drag, hipDamping 0:', run(() => {}, { dragCoef: 0, hipDamping: 0 }));
const best = (off) => (b, ang, om) => { const ph = Math.atan2(om, ang); b.ctrl.move.set(0, 0, Math.sign(Math.cos(ph + off))); };
for (const cfg of [{}, { hipMaxTorque: 300, hipFlex: 120, hipExt: 60 }, { mFeet: 16, mHips: 19, hipMaxTorque: 300, hipFlex: 120, hipExt: 60 }]) {
  let row = [];
  for (const off of [0, 90, 135, 225]) row.push(run(best(off * Math.PI / 180), cfg));
  console.log(JSON.stringify(cfg), '->', row.join(' / '));
}

import * as THREE from 'three';
import { Body, DEFAULTS, S, H, F, N } from '../src/physics.js';
const noWorld = { query: () => [] };
const STEP = 1 / 120;
const b = new Body({ ...DEFAULTS }, noWorld);
const anchor = new THREE.Vector3(0, 25, 0);
b.reset(new THREE.Vector3(0, 0, 0), 0);
const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 50 * Math.PI / 180);
const hang = b.x.map((p) => p.clone().sub(b.x[S]).add(new THREE.Vector3(0, -26, 0)));
for (let i = 0; i < N; i++) { b.x[i].copy(hang[i]).applyQuaternion(q).add(anchor); b.prev[i].copy(b.x[i]); b.xr[i].copy(b.x[i]); b.v[i].set(0, 0, 0); }
b.groundContact = false; b.coyote = 0; b.recover = 0;
b.attachRope(0, anchor);
let lastE = b.stats({}).energy;
for (let k = 0; k < 6 / STEP; k++) {
  b.step(STEP);
  const s = b.stats({});
  const dE = s.energy - lastE; lastE = s.energy;
  if (k % 6 === 0 || dE > 20) console.log(`t=${(k*STEP).toFixed(2)} dE=${dE.toFixed(0).padStart(5)} E=${(s.energy/1000).toFixed(2)} g=${+b.groundContact} stand=${b.standFactor.toFixed(2)} rec=${b.recover.toFixed(2)} T=${b.ropes[0].tension.toFixed(0)} spd=${s.speed.toFixed(1)} vy=${s.vel.y.toFixed(2)} Sy=${b.x[S].y.toFixed(2)} Hy=${b.x[H].y.toFixed(2)} Fy=${b.x[F].y.toFixed(2)}`);
}

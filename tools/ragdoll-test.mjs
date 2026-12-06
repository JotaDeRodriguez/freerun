// How much does the body flop around while swinging? (node tools/ragdoll-test.mjs)
//   tilt   = angle between the torso axis (hips→shoulders) and the rope
//   tumble = torso angular speed about axes across the rope
//   twist  = torso angular speed about the rope axis
//   flight = torso angular speed after letting go
import * as THREE from 'three';
import * as P from '../src/physics.js';
const { Body, DEFAULTS, S, H, F, N } = P;
const R = P.A ?? S; // particle the rope is tied to
const STEP = 1 / 120;
const noWorld = { query: () => [] };
const DEG = 180 / Math.PI;

// OLD = the previous body: rope tied at the shoulders (free hinge, weightless arm),
// drag on the centre of mass only (share = mass share)
const OLD = process.argv.includes('--old');
function run(label, stick, { hold = 3.5, swing = 8, flight = 2 } = {}) {
  const b = new Body({ ...DEFAULTS, ...(OLD ? { shoulderMaxTorque: 0, mHands: 0.1, mShoulders: 30 } : {}) }, noWorld);
  if (OLD) b.dragShare = Array.from(b.m, (m) => m / b.totalMass);
  b.reset(new THREE.Vector3(0, 0, 0), Math.PI);
  for (let k = 0; k < 60; k++) b.step(STEP);
  b.attachRope(0, new THREE.Vector3(0, 70, -35));
  const acc = { n: 0, tilt: 0, tiltMax: 0, tumble: 0, twist: 0, fl: 0, fn: 0 };
  const up = new THREE.Vector3(), rope = new THREE.Vector3(), w = new THREE.Vector3();
  let t = 0, rel = 0, tEnd = Infinity;
  for (; t < tEnd; t += STEP) {
    if (!b.ropes[0] && tEnd === Infinity && t > swing) tEnd = t + flight;
    // let go near the bottom of the arc (or give up 3 s later)
    if (b.ropes[0] && t >= swing) {
      const rv = rope.subVectors(Body.pivot(b.ropes[0]), b.x[R]).normalize();
      if (rv.y > 0.985 || t > swing + 3) { b.releaseRope(0); rel = b.stats({}).speed; }
    }
    b.ctrl.climb = t < hold ? 1 : 0;
    stick(b, t, b.ctrl.move.set(0, 0, 0));
    b.step(STEP);
    b._torsoState();
    w.copy(b._omegaT);
    if (b.ropes[0] && !b.groundContact && t > 0.5) {
      up.subVectors(b.x[S], b.x[H]).normalize();
      rope.subVectors(Body.pivot(b.ropes[0]), b.x[R]).normalize();
      const tilt = Math.acos(Math.min(1, up.dot(rope))) * DEG;
      const tw = w.dot(rope);
      acc.n++; acc.tilt += tilt; acc.tiltMax = Math.max(acc.tiltMax, tilt);
      acc.twist += tw * tw; acc.tumble += w.lengthSq() - tw * tw;
    } else if (!b.ropes[0] && b.x[F].y > 1.5 && b.x[S].y > 1.5) { acc.fl += w.lengthSq(); acc.fn++; }
  }
  const rms = (s, n) => Math.sqrt(s / Math.max(1, n)).toFixed(2).padStart(5);
  console.log(`${label.padEnd(8)} tilt avg ${(acc.tilt / acc.n).toFixed(0).padStart(3)}° max ${acc.tiltMax.toFixed(0).padStart(3)}°` +
    `  tumble ${rms(acc.tumble, acc.n)} rad/s  twist ${rms(acc.twist, acc.n)} rad/s  flight ${rms(acc.fl, acc.fn)} rad/s` +
    `  (let go at ${rel.toFixed(1)} m/s)`);
}

const vdir = (b, out) => { // horizontal direction of travel
  out.set(b.v[S].x, 0, b.v[S].z);
  return out.lengthSq() > 0.01 ? out.normalize() : out.set(0, 0, 0);
};
run('idle', () => {});
run('pump', (b, t, mv) => vdir(b, mv));
run('flail', (b, t, mv) => mv.set(Math.sin(t * 5), 0, Math.cos(t * 3.3)));
run('forward', (b, t, mv) => mv.set(0, 0, -1));

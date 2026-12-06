// Headless checks of the ground animation (node tools/gait-test.mjs):
// planted feet must not slide, legs must reach their feet, cadence must follow
// speed, and landings must trigger the right squat / roll / heavy landing.
import * as THREE from 'three';
import { Body, DEFAULTS, S, H, F, N } from '../src/physics.js';
import { CharacterView } from '../src/character.js';

const flat = { query: () => [], raycast: (o, d, max) => (d.y < 0 && o.y > 0 && o.y / -d.y < max ? { distance: o.y / -d.y, point: new THREE.Vector3(o.x, 0, o.z), normal: new THREE.Vector3(0, 1, 0) } : null) };
const STEP = 1 / 120, FRAME = 1 / 60;
const LEG = 0.96;

function sim({ seconds, ctrl, start = new THREE.Vector3(0, 0, 0), vel = null, onFrame }) {
  const b = new Body({ ...DEFAULTS }, flat);
  b.reset(start, Math.PI);
  if (vel) for (let i = 0; i < N; i++) b.v[i].copy(vel);
  if (start.y > 0) { b.groundContact = false; b.coyote = 0; b.airTime = 1; }
  const view = new CharacterView(new THREE.Scene(), flat);
  let t = 0;
  for (let k = 0; k < seconds / FRAME; k++) {
    ctrl(b, t);
    b.step(STEP); b.step(STEP);
    t += FRAME;
    view.update(b.x, [null, null], b.groundContact, FRAME, b);
    onFrame && onFrame(view, b, t);
  }
  return { b, view };
}

function gait(speedFrac, sprint, label) {
  let slip = 0, reachErr = 0, swings = 0, minHip = 9, maxHip = -9, frames = 0;
  const last = [new THREE.Vector3(), new THREE.Vector3()], wasPlanted = [false, false], wasSwing = [false, false];
  sim({
    seconds: 6,
    ctrl: (b) => { b.ctrl.move.set(0, 0, -speedFrac); b.ctrl.sprint = sprint; },
    onFrame: (v, b, t) => {
      if (t < 2) return; // steady state
      frames++;
      for (let i = 0; i < 2; i++) {
        const leg = v.legs[i];
        if (leg.planted && wasPlanted[i]) slip = Math.max(slip, Math.hypot(leg.plant.x - last[i].x, leg.plant.z - last[i].z));
        if (leg.swing && !wasSwing[i]) swings++;
        wasPlanted[i] = leg.planted; wasSwing[i] = leg.swing; last[i].copy(leg.plant);
        reachErr = Math.max(reachErr, v.feet[i].distanceTo(leg.pos));
      }
      const hipH = v.p[H].y - (b.x[F].y - 0.1);
      minHip = Math.min(minHip, hipH); maxHip = Math.max(maxHip, hipH);
    },
  });
  const secs = frames * FRAME;
  console.log(`${label.padEnd(8)} steps/s ${(swings / secs).toFixed(2)}  slip ${(slip * 1000).toFixed(1)} mm  foot miss ${(reachErr * 100).toFixed(1)} cm  hip ${minHip.toFixed(2)}–${maxHip.toFixed(2)} m`);
}

function idleTurn() {
  let steps = 0, was = [false, false];
  sim({
    seconds: 4,
    ctrl: (b, t) => { b.ctrl.move.set(0, 0, 0); if (t > 1 && t < 1.15) b.ctrl.move.set(1, 0, 0).multiplyScalar(0.12); },
    onFrame: (v) => { for (let i = 0; i < 2; i++) { if (v.legs[i].swing && !was[i]) steps++; was[i] = v.legs[i].swing; } },
  });
  const { view } = sim({ seconds: 0.5, ctrl: () => {} });
  const w = view.legs[0].plant.distanceTo(view.legs[1].plant);
  console.log(`IDLE     settle steps after a nudge: ${steps}   stance width ${w.toFixed(2)} m`);
}

function landing(label, height, hvel, stick) {
  let maxSquat = 0, rolled = false, maxTilt = 0, lands = 0;
  const mode = new Set();
  const { b } = sim({
    seconds: 3,
    start: new THREE.Vector3(0, height, 0),
    vel: new THREE.Vector3(0, 0, -hvel),
    ctrl: (b) => { b.ctrl.move.set(0, 0, -stick); },
    onFrame: (v, b) => {
      maxSquat = Math.max(maxSquat, v.land.squat); mode.add(v.loco.mode);
      if (v.loco.mode === 'roll') rolled = true;
      if (b.lands > 0) { const t = b.x[S].clone().sub(b.x[H]); maxTilt = Math.max(maxTilt, Math.acos(t.y / t.length()) * 57.3); }
      lands = b.lands;
    },
  });
  const ok = !b.curl && maxTilt < 60 && lands === 1;
  console.log(`LAND ${label.padEnd(16)} impact ${b.landImpact.toFixed(1).padStart(4)} m/s  squat ${maxSquat.toFixed(2)} m  max tilt ${maxTilt.toFixed(0).padStart(3)}°  ${[...mode].join('/').padEnd(16)} ${rolled ? 'ROLL ' : ''}${b.curl ? 'CURLED ' : ''}speed after ${b.stats({}).speed.toFixed(1)}  ${ok ? 'ok' : 'FAIL'}`);
}

gait(0.25, false, 'walk');
gait(0.5, false, 'jog');
gait(1, false, 'run');
gait(1, true, 'sprint');
idleTurn();
landing('hop 1 m', 1, 0, 0);
landing('jump 5 m still', 5, 0, 0);
landing('jump 5 m run', 5, 7, 1);
landing('drop 8 m still', 8, 0, 0);
landing('drop 10 m still', 10, 0, 0);
landing('drop 10 m run', 10, 7, 1);
landing('drop 15 m still', 15, 0, 0);
landing('drop 15 m run', 15, 9, 1);

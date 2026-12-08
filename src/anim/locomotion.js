// Locomotion: the ON-GROUND full-body animator (idle, walk, jog, run, sprint, landing
// squat, heavy three-point landing, parkour landing roll).
//
// Reads the physics particles (never writes them) and builds a Pose for the rig:
//   * pelvis on the physics hip particle x[H] (+ a few cm of stride bob / sway; more
//     only in a heavy landing squat), torso frame from the physics torso (up = H→S,
//     fwd = B→C) with layered pelvis rotation / obliquity, spine counter-rotation and
//     breathing on top; the overall lean is the physics lean.
//   * feet: a stride clock (cadence, stride length and duty factor by speed). Each foot
//     is locked to the floor while in stance (heel strike → flat → heel-off → toe-off
//     rolling about the ball) and swings to its next footfall, predicted from the hip
//     velocity, on a clearance arc (heel recovery behind the body when running).
//     Footfalls sit on the real floor height (world boxes: roofs, steps).
//   * legs by two-bone IK, knees along the foot direction; the hips sink and the
//     heel rises if a planted foot would be out of reach (no sliding feet).
//   * arms swing against the legs from the shoulder (+ clavicle), elbows ~straight
//     walking, ~90° running; head stabilised on the horizon / travel direction.
//   * landing: the physics leg compression (|H−F| < legRest) is drawn as a squat
//     (hips back, chest forward, arms forward); body.stunT → deep three-point landing
//     with the right hand on the floor; body.rollT → a shoulder roll (the whole pose
//     turns once about a pivot travelling along the floor).
//
// Allocation-free per frame. dt is clamped (≤ 1/30, substepped at 1/60); dt = 0 just
// re-poses. A teleport (hip jumps > 2 m, or feet far out of reach) re-plants the feet.
import * as THREE from 'three';
import { SEGMENTS, frameFromUpFwd } from './rig.js';
import { S, C, B, H, F, N as NP } from '../physics.js'; // NP: particle count (N is the bone-name helper below)

const TAU = Math.PI * 2;
const Yax = new THREE.Vector3(0, 1, 0);

const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const lerp = (a, b, t) => a + (b - a) * t;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const smoother = (t) => { t = clamp(t, 0, 1); return t * t * t * (t * (t * 6 - 15) + 10); };
const damp = (dt, k) => 1 - Math.exp(-k * dt);
const frac = (x) => x - Math.floor(x);
const table = (T, v) => {
  if (v <= T[0][0]) return T[0][1];
  for (let i = 1; i < T.length; i++) {
    if (v <= T[i][0]) { const a = T[i - 1], b = T[i]; return lerp(a[1], b[1], (v - a[0]) / (b[0] - a[0])); }
  }
  return T[T.length - 1][1];
};

// ---------------------------------------------------------------- tuning tables (by speed, m/s)
// hip travel while one foot is on the ground (m)
export const STANCE_LEN = [[0, 0.32], [0.8, 0.62], [1.4, 0.86], [2.4, 0.9], [4, 0.95], [6, 0.98], [8, 0.95], [10, 0.92]];
// duty factor: share of the stride cycle a foot is on the ground (> 0.5 walk, < 0.5 run)
export const DUTY = [[0, 0.66], [1.4, 0.62], [2.0, 0.56], [2.8, 0.42], [4, 0.34], [6, 0.27], [8, 0.23], [10, 0.2]];
// where the foot lands, as a share of the stance travel ahead of the hip
export const FRONT = [[0, 0.5], [1.4, 0.47], [3, 0.4], [6, 0.35], [10, 0.34]];

const TUNE = {
  idleDrop: 0.03,        // m the hips sit below the physics hip at rest (soft knees)
  runDrop: 0.03,         // m extra at a run
  runBob: 0.03,          // m mid-stance compression at a run
  maxReachDrop: 0.06,    // m the hips may sink for a planted foot's reach
  walkSway: 0.022,       // m pelvis sway over the stance foot (walk)
  pelvisYaw: 0.13,       // rad pelvis rotation with the stride (walk; run ×0.8)
  obliquity: 0.07,       // rad pelvis list (swing side drops)
  chestCounter: 0.55,    // share of the pelvis yaw the shoulders counter-rotate
  cadenceMin: 0.75, cadenceMax: 2.3, // strides / s
  squatRange: 0.3,       // m of physics leg compression for a full landing squat
  settleErr: 0.17,       // m (idle) a foot steps back under the body beyond this
  heavyHip: 0.44,        // m: pelvis height over the floor in the heavy landing
};

const SIDES = [1, -1]; // left (model +X = "side" axis), right
const SUF = ['_l', '_r'];
const N = (pre) => [pre + '_l', pre + '_r']; // bone names per side (no string building per frame)
const THIGH = N('thigh'), CALF = N('calf'), FOOT = N('foot'), BALL = N('ball'), CLAV = N('clavicle');
const UARM = N('upperarm'), LARM = N('lowerarm'), HAND = N('hand');
const SPINE = ['spine_01', 'spine_02', 'spine_03'];

export class Locomotion {
  constructor(rig, world = null, opts = {}) {
    this.rig = rig;
    this.world = world;
    this.tune = Object.assign({}, TUNE, opts);
    this.pose = rig.newPose();
    this._tuck = rig.newPose();
    this._R = {};
    for (const n of SEGMENTS) this._R[n] = new THREE.Quaternion();
    this._e = new THREE.Euler();

    // public state
    this.footPlanted = [true, true];
    this.speed = 0;
    this.facing = new THREE.Vector3(0, 0, 1);
    this.grip = [0.3, 0.3];          // suggested rig.grip amounts (l, r) after rig.apply
    this.vel = new THREE.Vector3();  // smoothed horizontal body velocity
    this.dir = new THREE.Vector3(0, 0, 1); // travel direction
    this.acc = new THREE.Vector3();

    // gait
    this.moving = false; this.gaitW = 0; this.phase = 0;
    this.beta = 0.62; this.f = 1; this.stanceLen = 0.5; this.runK = 0; this.sprintK = 0;
    this.settleCd = 0; this.idleT = 0; this.time = 0; this.yawRate = 0;
    this.groundY = 0; this.squat = 0; this.heavy = 0; this.reachDrop = 0;
    this._lastLands = -1; this._lastH = new THREE.Vector3(); this._inited = false;

    // foot geometry in the foot's yaw frame (X = side, Y = up, Z = toes), origin = the
    // ball's contact point on the floor
    const r = rig.restP;
    this.feet = [0, 1].map((i) => {
      const sf = SUF[i];
      const ank = new THREE.Vector3(r['foot' + sf].x - r['ball' + sf].x, r['foot' + sf].y, r['foot' + sf].z - r['ball' + sf].z);
      return {
        i, s: SIDES[i], sf,
        ankOff: ank,                                  // ankle from the ball contact
        heelZ: ank.z - 0.06,                          // heel contact point (z) from the ball
        P: new THREE.Vector3(), yaw: new THREE.Vector3(0, 0, 1),
        theta: 0, h: 0, toe: 0,                       // pitch (+ heel up), lift, toe bend share
        planted: true, kind: 'stride', t: 0, dur: 0.3, lift: 0.1, lag: 0, landTheta: 0,
        from: new THREE.Vector3(), fromRel: new THREE.Vector3(), fromYaw: new THREE.Vector3(0, 0, 1), fromTheta: 0,
        tgt: new THREE.Vector3(), tgtYaw: new THREE.Vector3(0, 0, 1),
        ankle: new THREE.Vector3(), stanceT: 0, over: false,
      };
    });

    // scratch
    this._up = new THREE.Vector3(); this._fw = new THREE.Vector3(); this._sd = new THREE.Vector3();
    this._hs = new THREE.Vector3(); // horizontal side (model left) of the facing
    this._qt = new THREE.Quaternion(); this._qa = new THREE.Quaternion(); this._qb = new THREE.Quaternion();
    this._qc = new THREE.Quaternion(); this._qd = new THREE.Quaternion(); this._qy = new THREE.Quaternion();
    this._qp = new THREE.Quaternion(); this._qs = new THREE.Quaternion();
    this._v1 = new THREE.Vector3(); this._v2 = new THREE.Vector3(); this._v3 = new THREE.Vector3();
    this._v4 = new THREE.Vector3(); this._v5 = new THREE.Vector3(); this._v6 = new THREE.Vector3();
    this._pel = new THREE.Vector3(); this._piv = new THREE.Vector3();
    this._x = new THREE.Vector3();
    this._armSwing = [0, 0];
    // rest palm normal of each hand (character frame), from the knuckle line
    this._palm = [0, 1].map((i) => {
      const sf = SUF[i], hb = rig.B['hand' + sf], ib = rig.B['index_01' + sf], pb = rig.B['pinky_01' + sf];
      const n = new THREE.Vector3(-SIDES[i], -0.6, 0).normalize();
      if (!ib || !pb) return n;
      rig.root.updateMatrixWorld(true);
      const hp = hb.getWorldPosition(new THREE.Vector3()), hq = hb.getWorldQuaternion(new THREE.Quaternion());
      const m = rig.restQ['hand' + sf].clone().multiply(hq.invert());
      const a = ib.getWorldPosition(new THREE.Vector3()).sub(pb.getWorldPosition(new THREE.Vector3())).applyQuaternion(m);
      n.crossVectors(rig.restDir['hand' + sf], a).normalize();
      if (n.x * SIDES[i] > 0) n.negate(); // faces the body in the A-pose
      return n;
    });
    this._invRest = {};
    for (const n of ['spine_03']) this._invRest[n] = rig.restQ[n].clone().invert();
    this.legLen = rig.len.thigh_l + rig.len.calf_l;
  }

  // After a respawn / teleport: feet re-planted under the body on the next update.
  reset() {
    this._inited = false;
    this.moving = false; this.gaitW = 0; this.phase = 0; this.reachDrop = 0;
    this.squat = 0; this.heavy = 0; this.vel.set(0, 0, 0); this.acc.set(0, 0, 0); this.speed = 0;
  }

  // ------------------------------------------------------------------ floor
  // Height of the walkable floor under (x, z) near `ref` (a step up to 0.45 m, down to 0.6 m;
  // otherwise ref — a foot never reaches down a cliff).
  _floorAt(x, z, ref) {
    let best = -Infinity;
    if (0 <= ref + 0.45) best = 0;
    if (this.world && this.world.query) {
      const list = this.world.query(x, z);
      for (let k = 0; k < list.length; k++) {
        const b = list[k];
        if (x < b.min.x || x > b.max.x || z < b.min.z || z > b.max.z) continue;
        const top = b.max.y;
        if (top <= ref + 0.45 && top > best) best = top;
      }
    }
    return best < ref - 0.6 ? ref : best;
  }

  // ------------------------------------------------------------------ public
  update(x, body, dt) {
    dt = dt > 0 ? Math.min(dt, 1 / 30) : 0;
    const T = this.tune;
    if (!this._inited || this._lastH.distanceToSquared(x[H]) > 4) this._init(x, body);
    this._lastH.copy(x[H]);
    this._state(x, body, dt);
    // events: a new touchdown re-plants the feet where they come down
    if (this._wasAir && body.groundContact) { this._wasAir = false; this._land(x, body); }
    const lands = body.lands | 0;
    if (lands !== this._lastLands) { if (this._lastLands >= 0) this._land(x, body); this._lastLands = lands; }
    // airborne (a real flight, not a stride's float): legs hang under the hips, the
    // feet re-plant on the next touchdown (the lead normally blends to the air pose here)
    const air = !body.groundContact && (body.airTime || 0) > 0.12 && !(body.rollT > 0);
    if (air) this._air(x, body);
    else if (dt > 0) {
      const n = dt > 1 / 55 ? 2 : 1;
      for (let k = 0; k < n; k++) this._gait(x, body, dt / n);
    }
    this._build(x, body, dt);
    return this.pose;
  }

  // ------------------------------------------------------------------ state
  _init(x, body) {
    this._inited = true;
    this._lastLands = body.lands | 0;
    this._lastH.copy(x[H]);
    const fx = x[C].x - x[B].x, fz = x[C].z - x[B].z, fl = Math.hypot(fx, fz);
    if (fl > 1e-3) this.facing.set(fx / fl, 0, fz / fl);
    this.dir.copy(this.facing);
    this.groundY = x[F].y - (body.radius ? body.radius[F] : 0.1);
    this.moving = false; this.gaitW = 0; this.reachDrop = 0;
    for (const ft of this.feet) this._plantHome(ft, x, 0);
  }

  // put a foot at its standing spot under the hips (+ `fwd` m along the facing)
  _plantHome(ft, x, fwd, width = 0.12) {
    const f = this.facing, sx = f.z, sz = -f.x;
    const px = x[H].x + f.x * (0.07 + fwd) + sx * ft.s * width;
    const pz = x[H].z + f.z * (0.07 + fwd) + sz * ft.s * width;
    ft.P.set(px, this._floorAt(px, pz, this.groundY), pz);
    this._toeOut(ft, ft.yaw);
    ft.planted = true; ft.theta = 0; ft.h = 0; ft.toe = 0; ft.stanceT = 0; ft.landTheta = 0;
  }

  _toeOut(ft, out) {
    const f = this.facing;
    return out.set(f.x + f.z * ft.s * 0.12, 0, f.z - f.x * ft.s * 0.12).normalize();
  }

  // touchdown after a flight: feet come down under the physics feet
  _land(x, body) {
    const stun = body.stunT > 0;
    const d = this.dir;
    // stagger along the travel direction, the leading foot is the one already further forward
    const lead = (this.feet[0].P.x - x[H].x) * d.x + (this.feet[0].P.z - x[H].z) * d.z >
      (this.feet[1].P.x - x[H].x) * d.x + (this.feet[1].P.z - x[H].z) * d.z ? 0 : 1;
    const gy = x[F].y - (body.radius ? body.radius[F] : 0.1);
    this.groundY = gy;
    const st = stun ? 0.14 : clamp(this.speed * 0.04, 0.05, 0.25);
    for (const ft of this.feet) {
      const fwd = (ft.i === lead ? 1 : -1) * st + (x[F].x - x[H].x) * this.facing.x + (x[F].z - x[H].z) * this.facing.z;
      this._plantHome(ft, x, fwd, stun ? 0.17 : 0.12);
    }
    if (this.moving) {
      // keep the clock running: the rear foot is the next one to lift
      this.phase = frac(this.beta - 0.5 * (1 - lead) - 0.02);
    }
  }

  _state(x, body, dt) {
    // body velocity (mass-weighted), smoothed
    let vx = 0, vz = 0, m = 0;
    for (let i = 0; i < NP; i++) { const mi = body.m ? body.m[i] : 1; vx += body.v[i].x * mi; vz += body.v[i].z * mi; m += mi; }
    vx /= m; vz /= m;
    if (!Number.isFinite(vx) || !Number.isFinite(vz)) { vx = 0; vz = 0; }
    if (dt > 0) {
      const k = damp(dt, 14);
      const nx = this.vel.x + (vx - this.vel.x) * k, nz = this.vel.z + (vz - this.vel.z) * k;
      const ka = damp(dt, 6);
      this.acc.x += ((nx - this.vel.x) / dt - this.acc.x) * ka;
      this.acc.z += ((nz - this.vel.z) / dt - this.acc.z) * ka;
      this.vel.set(nx, 0, nz);
    }
    this.speed = Math.hypot(this.vel.x, this.vel.z);
    if (this.speed > 0.2 && dt > 0) {
      const kd = damp(dt, 12);
      this.dir.x += (this.vel.x / this.speed - this.dir.x) * kd;
      this.dir.z += (this.vel.z / this.speed - this.dir.z) * kd;
      this.dir.y = 0;
      if (this.dir.lengthSq() < 1e-6) this.dir.copy(this.facing);
      this.dir.normalize();
    }
    const fx = x[C].x - x[B].x, fz = x[C].z - x[B].z, fl = Math.hypot(fx, fz);
    if (fl > 1e-3) {
      const kf = dt > 0 ? damp(dt, 25) : 0;
      const ox = this.facing.x, oz = this.facing.z;
      this.facing.x += (fx / fl - this.facing.x) * kf; this.facing.z += (fz / fl - this.facing.z) * kf;
      this.facing.y = 0;
      if (this.facing.lengthSq() < 1e-6) this.facing.set(fx / fl, 0, fz / fl);
      this.facing.normalize();
      if (dt > 0) { // yaw rate (+ = turning toward the model's left)
        const w = Math.asin(clamp(oz * this.facing.x - ox * this.facing.z, -1, 1)) / dt;
        this.yawRate += (clamp(w, -10, 10) - this.yawRate) * damp(dt, 10);
      }
    }
    this._hs.set(this.facing.z, 0, -this.facing.x);

    // floor under the feet
    if (body.groundContact) {
      const gy = x[F].y - (body.radius ? body.radius[F] : 0.1);
      if (Math.abs(gy - this.groundY) > 0.3) this.groundY = gy;
      else this.groundY += (gy - this.groundY) * (dt > 0 ? damp(dt, 20) : 0);
    }
    // landing squat: the physics knees' compression
    const legRest = body.legRest || this.legLen;
    const comp = Math.max(0, legRest - x[H].distanceTo(x[F]) - 0.03);
    const sqT = clamp(comp / this.tune.squatRange, 0, 1);
    if (dt > 0) {
      this.squat += (sqT - this.squat) * damp(dt, sqT > this.squat ? 30 : 9);
      this.heavy += ((body.stunT > 0 ? 1 : 0) - this.heavy) * damp(dt, body.stunT > 0 ? 12 : 3.5);
    }
    this.time += dt;
  }

  _air(x, body) {
    const f = this.facing, sd = this._hs, rF = body.radius ? body.radius[F] : 0.1;
    this.moving = false;
    for (const ft of this.feet) {
      ft.planted = false; ft.kind = 'air'; ft.t = 0;
      ft.P.set(x[F].x + f.x * 0.07 + sd.x * ft.s * 0.11, x[F].y - rF, x[F].z + f.z * 0.07 + sd.z * ft.s * 0.11);
      ft.theta = 0.35; ft.h = 0; ft.toe = 0.6; ft.landTheta = 0;
      this._toeOut(ft, ft.yaw);
    }
    this.footPlanted[0] = this.footPlanted[1] = false;
    this._wasAir = true;
  }

  // ------------------------------------------------------------------ gait
  _startSwing(ft, dur, lift, kind, hip) {
    ft.planted = false; ft.kind = kind;
    ft.from.copy(ft.P);
    ft.fromRel.subVectors(ft.P, hip); ft.fromYaw.copy(ft.yaw); ft.fromTheta = ft.theta;
    ft.t = 0; ft.dur = Math.max(0.1, dur); ft.lift = lift;
    ft.lag = 0;
  }

  _gait(x, body, h) {
    const v = this.speed, T = this.tune;
    const ctrl = body.ctrl;
    const stick = ctrl && ctrl.move ? ctrl.move.lengthSq() > 0.01 : false;
    const stunned = body.stunT > 0;
    if (!this.moving && !stunned && (v > 0.45 || (stick && v > 0.15))) {
      this.moving = true;
      const hp = x[H], d = this.dir;
      const back = (ft) => (ft.P.x - hp.x) * d.x + (ft.P.z - hp.z) * d.z;
      const first = back(this.feet[0]) <= back(this.feet[1]) ? 0 : 1;
      this.beta = table(DUTY, v);
      this.phase = frac(this.beta - 0.5 * first - 1e-4);
    } else if (this.moving && ((v < 0.22 && !stick) || stunned)) this.moving = false;

    this.runK += (smooth(1.8, 3.4, v) - this.runK) * damp(h, 5);
    this.sprintK += (smooth(7, 9.5, v) - this.sprintK) * damp(h, 5);
    this.gaitW += ((this.moving ? 1 : 0) - this.gaitW) * damp(h, this.moving ? 7 : 4);
    this.beta = table(DUTY, v);
    const L = table(STANCE_LEN, v);
    this.f = clamp(v * this.beta / L, T.cadenceMin, T.cadenceMax);
    this.stanceLen = v * this.beta / this.f; // actual hip travel per stance
    const runK = this.runK, sprintK = this.sprintK;
    const hp = x[H], f = this.facing, sd = this._hs;

    if (this.moving) {
      const adv = this.f * h;
      for (const ft of this.feet) {
        const psi = frac(this.phase + 0.5 * ft.i);
        // lift when the phase enters the swing window (or is still early in it: starting off)
        const inWin = psi >= this.beta && psi < this.beta + 0.5 * (1 - this.beta);
        if (ft.planted && (frac(this.beta - psi) < adv || (inWin && ft.stanceT > 0.06))) {
          this._startSwing(ft, Math.max(0.12, (1 - Math.max(psi, this.beta)) / this.f), lerp(0.075, 0.3, runK) + 0.14 * sprintK, 'stride', hp);
        }
      }
      this.phase = frac(this.phase + adv);
      this.idleT = 0;
    } else this.idleT += h;

    // idle: a foot steps back under the body when you have turned or drifted off it
    this.settleCd -= h;
    if (!this.moving && this.settleCd <= 0 && this.feet[0].planted && this.feet[1].planted && this.gaitW < 0.6) {
      let worst = null, err = T.settleErr;
      const turning = Math.abs(this.yawRate) > 0.6;
      for (const ft of this.feet) {
        const hx = hp.x + f.x * 0.07 + sd.x * ft.s * 0.12, hz = hp.z + f.z * 0.07 + sd.z * ft.s * 0.12;
        let e = Math.hypot(ft.P.x - hx, ft.P.z - hz);
        if (ft.yaw.x * f.x + ft.yaw.z * f.z < (turning ? 0.94 : 0.82)) e += 0.25; // turned more than ~20° / 35°
        if (turning && ft.s * this.yawRate > 0) e += 0.03; // the inside foot opens the turn
        if (e > err) { err = e; worst = ft; }
      }
      if (worst && !stunned) { this._startSwing(worst, turning ? 0.24 : 0.3, 0.06, 'settle', hp); this.settleCd = turning ? 0.02 : 0.12; }
    }

    const width = lerp(0.12, 0.075, runK) - 0.02 * sprintK;
    const lead = table(FRONT, v) * Math.min(this.stanceLen, 1.1) * this.gaitW;
    for (const ft of this.feet) {
      const s = ft.s;
      // safety: a planted foot left far behind / out of reach steps (only if the other one holds us)
      if (ft.planted) {
        const other = this.feet[1 - ft.i];
        const ox = ft.P.x - hp.x, oz = ft.P.z - hp.z;
        if ((other.planted || this.moving) && !stunned && (Math.hypot(ox, oz) > 0.95 || Math.abs(ft.P.y - this.groundY) > 0.5 || ft.over)) {
          this._startSwing(ft, clamp((1 - this.beta) / this.f, 0.15, 0.3), lerp(0.08, 0.25, runK), 'stride', hp);
        }
      }
      if (!ft.planted) {
        ft.t += h;
        const sw = Math.min(1, ft.t / ft.dur);
        const tRem = Math.max(0, ft.dur - ft.t);
        const g = ft.kind === 'stride' ? 1 : 0;
        // where it lands: half a stance ahead of where the hips will be
        const tx = hp.x + this.vel.x * tRem + this.dir.x * lead * g + f.x * 0.07 + sd.x * s * (g ? width : 0.12);
        const tz = hp.z + this.vel.z * tRem + this.dir.z * lead * g + f.z * 0.07 + sd.z * s * (g ? width : 0.12);
        ft.tgt.set(tx, this._floorAt(tx, tz, this.groundY), tz);
        this._toeOut(ft, ft.tgtYaw);
        if (!g) { // a turning step lands already turned a little further
          const a = clamp(this.yawRate * 0.2, -0.5, 0.5), c = Math.cos(a), sn = Math.sin(a), ty = ft.tgtYaw;
          const yx = ty.x * c + ty.z * sn, yz = ty.z * c - ty.x * sn; ty.x = yx; ty.z = yz;
        }
        const u = smoother((sw - ft.lag) / (1 - ft.lag));
        ft.P.x = lerp(ft.from.x, ft.tgt.x, u);
        ft.P.z = lerp(ft.from.z, ft.tgt.z, u);
        ft.P.y = lerp(ft.from.y, ft.tgt.y, u);
        // running: the recovery is drawn relative to the hips (the heel folds up under the
        // body and the knee drives through) — blended in only mid-swing, so lift-off and
        // touchdown stay locked to the floor
        const wRel = g * this.runK * Math.pow(Math.sin(Math.PI * sw), 0.45);
        if (wRel > 1e-4) {
          const e = smooth(0.02, 0.9, sw);
          const lx = ft.tgt.x - (hp.x + this.vel.x * tRem), lz = ft.tgt.z - (hp.z + this.vel.z * tRem);
          const rx = hp.x + lerp(ft.fromRel.x, lx, e), rz = hp.z + lerp(ft.fromRel.z, lz, e);
          ft.P.x = lerp(ft.P.x, rx, wRel);
          ft.P.z = lerp(ft.P.z, rz, wRel);
        }
        // a step up: clear the edge early
        const rise = Math.max(0, ft.tgt.y - ft.from.y);
        ft.h = ft.lift * Math.sin(Math.PI * Math.pow(sw, lerp(1, 0.62, runK * g))) + rise * 0.8 * Math.sin(Math.PI * u);
        ft.yaw.copy(ft.fromYaw).lerp(ft.tgtYaw, u).normalize();
        // toe clearance over a step edge just ahead of the swinging foot
        if (this.world && sw > 0.05 && sw < 0.95) {
          const dx = ft.tgt.x - ft.P.x, dz = ft.tgt.z - ft.P.z, dl = Math.hypot(dx, dz);
          if (dl > 0.02) {
            const k = Math.min(dl, 0.15) / dl;
            const fy = this._floorAt(ft.P.x + dx * k, ft.P.z + dz * k, Math.max(ft.P.y, ft.tgt.y));
            ft.h = Math.max(ft.h, fy + 0.03 - ft.P.y);
          }
        }
        if (g) {
          const thLand = lerp(-0.32, 0.04, runK) + 0.12 * sprintK;
          ft.landTheta = thLand;
          ft.theta = lerp(ft.fromTheta, thLand, smooth(0.2, 0.92, sw)) + runK * 0.45 * Math.sin(Math.PI * smooth(0, 0.7, sw));
        } else {
          ft.landTheta = -0.05;
          ft.theta = lerp(ft.fromTheta, -0.05, smooth(0.1, 0.9, sw)) - 0.15 * Math.sin(Math.PI * sw);
        }
        ft.toe = smooth(0, 0.35, sw) * (1 - smooth(0.8, 1, sw));
        if (sw >= 1) {
          ft.planted = true; ft.P.copy(ft.tgt); ft.h = 0; ft.stanceT = 0; ft.toe = 0;
        }
      } else {
        ft.stanceT += h;
        ft.h = 0; ft.toe = 0;
        // stance roll: heel (or forefoot) contact → flat → heel-off → toe-off about the ball
        const flat = ft.landTheta * (1 - smooth(0, lerp(0.09, 0.04, runK), ft.stanceT));
        let tgt = flat;
        if (this.moving) {
          const prog = clamp(frac(this.phase + 0.5 * ft.i) / this.beta, 0, 1);
          tgt += lerp(0.7, 1.0, runK) * smooth(lerp(0.5, 0.3, runK), 1, prog) * this.gaitW;
          ft.theta = tgt;
        } else {
          ft.theta += (flat - ft.theta) * damp(h, 10);
        }
      }
    }
    this.footPlanted[0] = this.feet[0].planted;
    this.footPlanted[1] = this.feet[1].planted;
  }

  // ankle (world) for a foot description; also returns it in ft.ankle
  _ankle(ft, theta) {
    const o = ft.ankOff, sd = this._v1.copy(ft.yaw).cross(Yax).negate(); // up × yaw = model left
    const c = Math.cos(theta), s = Math.sin(theta);
    let y, z;
    if (theta >= 0) { y = o.y * c - o.z * s; z = o.y * s + o.z * c; }
    else {
      const ry = o.y, rz = o.z - ft.heelZ;
      y = ry * c - rz * s; z = ry * s + rz * c + ft.heelZ;
    }
    return ft.ankle.copy(ft.P).addScaledVector(sd, o.x).addScaledVector(ft.yaw, z).setY(ft.P.y + y + ft.h);
  }

  // ------------------------------------------------------------------ pose
  _rel(name, x, y, z) { return this._R[name].setFromEuler(this._e.set(x, y, z, 'XYZ')); }

  _build(x, body, dt) {
    const rig = this.rig, pose = this.pose, R = this._R, T = this.tune;
    const f = this.facing, hs = this._hs;
    const gw = this.gaitW, runK = this.runK, sprintK = this.sprintK;
    const sq = this.squat, hw = this.heavy;

    // ---- torso frame from the physics
    const up = this._up.subVectors(x[S], x[H]);
    if (up.lengthSq() < 1e-8) up.set(0, 1, 0);
    up.normalize();
    const qt = frameFromUpFwd(up, this._fw.subVectors(x[C], x[B]), this._qt);
    const tF = this._fw.set(0, 0, 1).applyQuaternion(qt);
    const tSide = this._sd.crossVectors(up, tF);
    const leanF = Math.asin(clamp(up.x * f.x + up.z * f.z, -1, 1));

    // ---- gait signals
    const psiL = frac(this.phase), psiR = frac(this.phase + 0.5), beta = this.beta;
    const gL = Math.cos(TAU * psiL);                                       // left leg forwardness (1 = just landed, ahead)
    const stanceL = Math.cos(TAU * (psiL - beta / 2));                     // 1 = mid-stance on the left
    const walkAmp = gw * smooth(0.15, 1.1, this.speed);
    let bob = 0;
    for (const ft of this.feet) {
      if (!ft.planted || !this.moving) continue;
      const prog = clamp(frac(this.phase + 0.5 * ft.i) / beta, 0, 1);
      bob = Math.max(bob, Math.sin(Math.PI * prog));
    }
    bob *= gw * runK;
    const breath = Math.sin(TAU * this.time * lerp(0.25, 0.55, runK * gw));
    const idleW = Math.sin(TAU * this.time * 0.11) * (1 - gw);  // slow weight shift

    // ---- pelvis position
    const pel = this._pel.copy(x[H]);
    const sway = T.walkSway * (1 - runK) * walkAmp * stanceL + 0.018 * idleW;
    pel.addScaledVector(hs, sway);
    pel.addScaledVector(f, -(0.11 * sq + 0.08 * hw));
    let drop = T.idleDrop * (1 - gw * runK) + T.runDrop * runK * gw + T.runBob * bob + this.reachDrop;
    drop += hw * Math.max(0, x[H].y - drop - (this.groundY + T.heavyHip));
    pel.y -= drop;

    // ---- relative rotations
    for (const n of SEGMENTS) R[n].identity();
    const pYaw = -T.pelvisYaw * lerp(1, 0.8, runK) * walkAmp * gL;
    const pRoll = T.obliquity * walkAmp * stanceL * lerp(1, 0.7, runK) + 0.04 * idleW;
    const pPitch = -0.35 * leanF + 0.55 * sq + 0.45 * hw;
    const qp = this._qp.setFromEuler(this._e.set(pPitch, pYaw, pRoll, 'XYZ'));
    const cPitch = 0.75 * sq + 1.0 * hw - 0.015 * breath + 0.04 * runK * gw;
    const qc = this._qs.setFromEuler(this._e.set(cPitch, -T.chestCounter * pYaw, -0.5 * pRoll, 'XYZ'));
    R.pelvis.copy(qp);
    // spine: from the pelvis rotation to the chest rotation over the three segments
    const qa = this._qa, qb = this._qb;
    qa.copy(qp);
    for (let k = 0; k < 3; k++) {
      qb.slerpQuaternions(qp, qc, (k + 1) / 3);
      R[SPINE[k]].copy(qa).invert().multiply(qb);
      qa.copy(qb);
    }
    // clavicles: breathing lift + protraction with the arm swing / landing reach
    const armSwing = this._armSwing;
    armSwing[0] = -Math.cos(TAU * (psiL - 0.03)); armSwing[1] = -Math.cos(TAU * (psiR - 0.03));
    for (let i = 0; i < 2; i++) {
      const s = SIDES[i];
      const sw = armSwing[i] * gw;
      const pro = (0.1 + 0.08 * runK) * sw * walkAmp + 0.15 * sq;
      this._rel(CLAV[i], 0, -s * pro, s * (0.02 * breath * (1 - runK) - 0.08 * sq));
    }
    rig.fromRel(pose, pel, qt, R);

    // ---- legs: hips sink if a planted foot is out of reach, then the heel rises
    const L = this.legLen, Lr = L * 0.985;
    let need = 0;
    for (const ft of this.feet) {
      const hip = pose.p[THIGH[ft.i]];
      const a = this._ankle(ft, ft.theta);
      if (!ft.planted) continue;
      const dh = Math.hypot(a.x - hip.x, a.z - hip.z);
      need = Math.max(need, hip.y - a.y - Math.sqrt(Math.max(0, Lr * Lr - dh * dh)));
    }
    need = clamp(need, 0, T.maxReachDrop);
    if (dt > 0) this.reachDrop += (need - this.reachDrop) * damp(dt, need > this.reachDrop ? 40 : 10);
    else this.reachDrop = Math.max(this.reachDrop, need);
    const extra = Math.max(0, need - this.reachDrop);
    if (extra > 0) { pose.pos.y -= extra; rig.fk(pose); }

    for (const ft of this.feet) {
      const hip = pose.p[THIGH[ft.i]];
      let th = ft.theta;
      let a = this._ankle(ft, th);
      // residual reach: roll the foot (heel up behind the hip, toes up in front) — the contact point stays put
      for (let it = 0; it < 6; it++) {
        const d = a.distanceTo(hip);
        if (d <= Lr) break;
        const ahead = (a.x - hip.x) * ft.yaw.x + (a.z - hip.z) * ft.yaw.z > 0.05 && th <= 0.05;
        th = ahead ? Math.max(-0.4, th - Math.min(0.25, (d - Lr) / 0.07)) : Math.min(1.35, th + Math.min(0.25, (d - Lr) / 0.08));
        a = this._ankle(ft, th);
      }
      if (ft.planted) ft.theta = th; // (keeps the stance roll continuous into the swing)
      ft.over = ft.planted && a.distanceTo(hip) > L * 0.995; // can't stay planted: step
      const pole = this._v2.copy(ft.yaw).addScaledVector(Yax, -0.15);
      rig.ik2(pose, THIGH[ft.i], CALF[ft.i], a, pole);
      // foot + toes
      const qy = frameFromUpFwd(Yax, ft.yaw, this._qy);
      // pose.q = qy · Rx(th) · rest  (Rx in the foot's yaw frame)
      this._qc.setFromAxisAngle(this._v4.set(1, 0, 0), th);
      pose.q[FOOT[ft.i]].copy(qy).multiply(this._qc).multiply(rig.restQ[FOOT[ft.i]]);
      // toes: flat on the floor while the heel is up in stance; follow the foot in the air
      const toeTh = th > 0 ? th * lerp(0.0, 0.75, ft.toe) : th;
      this._qc.setFromAxisAngle(this._v4.set(1, 0, 0), toeTh);
      pose.q[BALL[ft.i]].copy(qy).multiply(this._qc).multiply(rig.restQ[BALL[ft.i]]);
    }
    rig.fk(pose);

    // ---- arms
    const up2 = up, fw2 = tF, sd2 = tSide;
    for (let i = 0; i < 2; i++) {
      const s = SIDES[i], sf = SUF[i];
      const ua = UARM[i], la = LARM[i], hn = HAND[i];
      const sw = armSwing[i] * walkAmp;
      const amp = lerp(0.3, 0.52, runK) + 0.3 * sprintK;
      let al = lerp(0.05, 0.12, runK) + amp * sw;                                   // shoulder flexion
      let ph = lerp(0.2 + 0.18 * Math.max(0, sw), 1.4 + 0.25 * sw, runK * gw) + 0.06 * Math.max(0, sw) + 0.1 * sprintK; // elbow
      let ab = 0.1 + 0.08 * runK * gw + 0.02 * idleW * s;                               // abduction
      let cross = runK * gw * (0.02 + 0.2 * Math.max(0, sw));                         // hand toward the midline
      // landing: arms forward for balance
      al += 0.85 * sq; ph += 0.35 * sq * (1 - runK); ab += 0.18 * sq;
      if (i === 0) { al = lerp(al, 0.75, hw); ab = lerp(ab, 0.55, hw); ph = lerp(ph, 0.55, hw); }
      ph = clamp(ph, 0.05, 2.3);
      const ca = Math.cos(al), sa = Math.sin(al);
      const sh = pose.p[ua];
      const dU = this._v1.copy(up2).multiplyScalar(-ca).addScaledVector(fw2, sa).addScaledVector(sd2, s * Math.sin(ab)).normalize();
      const perp = this._v2.copy(fw2).multiplyScalar(ca).addScaledVector(up2, sa);
      perp.addScaledVector(dU, -perp.dot(dU)).normalize();
      const elbow = this._v3.copy(sh).addScaledVector(dU, rig.len[ua]);
      const dF = this._v4.copy(dU).multiplyScalar(Math.cos(ph)).addScaledVector(perp, Math.sin(ph)).addScaledVector(sd2, -s * cross).normalize();
      const hand = this._v5.copy(elbow).addScaledVector(dF, rig.len[la]);
      const pole = this._v6.copy(elbow).sub(sh).addScaledVector(perp, -0.6).addScaledVector(sd2, s * 0.25);
      if (i === 1 && hw > 0.001) {
        // heavy landing: the right hand goes down to the floor in front, between the feet
        const px = x[H].x + f.x * 0.36 - hs.x * 0.16, pz = x[H].z + f.z * 0.36 - hs.z * 0.16;
        const py = this._floorAt(px, pz, this.groundY) + 0.045;
        hand.lerp(this._x.set(px, py, pz), smooth(0, 1, hw));
        pole.lerp(this._x.copy(f).multiplyScalar(-1).addScaledVector(hs, -0.5).addScaledVector(Yax, 0.3), hw);
      }
      rig.ik2(pose, ua, la, hand, pole);
      // hand: wrist neutral (in line with the forearm, slightly flexed), palm toward the body
      const fa = this._v1.subVectors(pose.p[hn], pose.p[la]).normalize();
      const palm = this._v2.copy(sd2).multiplyScalar(-s).addScaledVector(fw2, -0.35 * (1 - runK * gw));
      palm.addScaledVector(fa, -palm.dot(fa)).normalize();
      const hd = this._v3.copy(fa).addScaledVector(palm, 0.18).normalize();
      rig.aim(pose, hn, hd, palm, this._palm[i]);
      if (i === 1 && hw > 0.001) {
        this._qb.copy(pose.q[hn]);
        rig.aim(pose, hn, this._x.copy(f).addScaledVector(hs, -0.25).addScaledVector(Yax, -0.15), Yax, Yax);
        pose.q[hn].slerpQuaternions(this._qb, pose.q[hn], hw);
      }
    }
    this.grip[0] = lerp(lerp(0.3, 0.68, runK * gw), 0.25, hw);
    this.grip[1] = lerp(lerp(0.3, 0.68, runK * gw), 0.08, hw);

    // ---- head + neck: level gaze toward the travel direction
    const look = this._v1.copy(f);
    if (this.speed > 0.5 && this.dir.dot(f) > 0) look.lerp(this.dir, 0.5 * smooth(0.5, 2, this.speed)).normalize();
    const pitchDown = lerp(0.1, 0.04, runK * gw) - 0.05 * sq - 0.1 * hw; // looks ahead/up when squatting
    look.multiplyScalar(Math.cos(pitchDown)).addScaledVector(Yax, -Math.sin(pitchDown));
    const qh = frameFromUpFwd(this._v2.copy(Yax).lerp(up, 0.2), look, this._qd);
    const qch = this._qc.copy(pose.q.spine_03).multiply(this._invRest.spine_03);
    // the neck only turns so far relative to the chest
    const ang = 2 * Math.acos(clamp(Math.abs(qch.dot(qh)), 0, 1));
    if (ang > 1.3) qh.copy(this._qb.copy(qch).slerp(qh, 1.3 / ang));
    pose.q.neck_01.copy(this._qb.copy(qch).slerp(qh, 0.45)).multiply(rig.restQ.neck_01);
    pose.q.head.copy(qh).multiply(rig.restQ.head);
    rig.fk(pose);

    // ---- landing roll
    if (body.rollT > 0 && body.p && body.p.rollTime > 0) this._roll(x, body);
    return pose;
  }

  // Parkour shoulder roll: the pose tucks and turns once forward about a pivot that
  // rolls along the floor; the gait keeps running underneath so it comes out running.
  _roll(x, body) {
    const rig = this.rig, pose = this.pose, tuck = this._tuck, R = this._R;
    const u = clamp(1 - body.rollT / body.p.rollTime, 0, 1);
    const env = smooth(0, 0.16, u) * (1 - smooth(0.74, 1, u));
    const th = TAU * smooth(0.05, 0.86, u);
    if (env < 1e-4 && (th < 1e-4 || th > TAU - 1e-4)) return;
    const rd = this._v1.set(body.rollDir.x, 0, body.rollDir.z);
    if (rd.lengthSq() < 1e-6) rd.copy(this.facing); else rd.normalize();

    // tucked shape, right shoulder leading, chin to the left chest
    for (const n of SEGMENTS) R[n].identity();
    this._rel('pelvis', 0.3, 0.38, 0.3);
    this._rel('spine_01', 0.35, 0, 0); this._rel('spine_02', 0.4, 0, 0); this._rel('spine_03', 0.35, 0, 0);
    this._rel('neck_01', 0.45, 0.3, 0.2); this._rel('head', 0.3, 0.45, 0.25);
    this._rel('thigh_l', -2.2, 0, -0.12); this._rel('calf_l', 2.5, 0, 0); this._rel('foot_l', 0.45, 0, 0);
    this._rel('thigh_r', -2.0, 0, 0.12); this._rel('calf_r', 2.45, 0, 0); this._rel('foot_r', 0.45, 0, 0);
    this._rel('upperarm_l', -0.9, 0, -0.55); this._rel('lowerarm_l', -1.2, 0, 0);
    this._rel('upperarm_r', -1.5, 0, 0.5); this._rel('lowerarm_r', -0.5, 0, 0);
    const qr = frameFromUpFwd(Yax, rd, this._qa);
    rig.fromRel(tuck, this._x.set(0, 0, 0), qr, R);
    // centre the tucked body on the pivot
    const K = this._piv.set(x[H].x, lerp(x[H].y, this.groundY + 0.5, env), x[H].z);
    const cen = this._v2.set(0, 0, 0);
    cen.add(tuck.p.pelvis).add(tuck.p.spine_03).add(tuck.p.calf_l).add(tuck.p.calf_r).multiplyScalar(0.25);
    tuck.pos.copy(K).sub(cen);
    rig.fk(tuck);

    pose.blend(pose, tuck, env);
    // rotate the whole body about the pivot (head goes forward over the leading shoulder)
    const axis = this._v3.crossVectors(Yax, rd).normalize();
    const q = this._qb.setFromAxisAngle(axis, th);
    // pivot: blend of the body's middle (upright) and the ball centre (tucked)
    const P = this._v4.addVectors(pose.p.pelvis, pose.p.spine_03).multiplyScalar(0.5).lerp(K, env);
    pose.pos.sub(P).applyQuaternion(q).add(P);
    for (const n of SEGMENTS) pose.q[n].premultiply(q);
    rig.fk(pose);
  }
}

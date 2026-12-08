// Strict-physics body for rope swinging.
//
// The body is 7 point masses:
//   S  shoulders (head + upper torso)
//   C  chest-front  \  C and B give the torso real roll/yaw inertia so the
//   B  back         /  torso is a proper 3D rigid body (S, C, B, H)
//   H  hips (pelvis + upper-leg mass)
//   F  feet (lower-leg mass, so the legs have realistic inertia about the hip)
//   AL, AR  left / right hand (each carries its arm's mass)
//
// Arms: each hand hangs from its own shoulder joint (a virtual point fixed to the
// torso either side of S) by a distance constraint solved against the torso as a
// rigid body, so a pull on one hand rolls and twists the torso for real. The elbows
// shorten an arm for a pull-up (power-limited under rope tension) and give way above
// armYield (eccentric, dissipative: the arms soak up a hard catch).
//
// Ropes: rope 0 is tied to the left hand, rope 1 to the right; an arm without a rope
// is free (out to the side for balance, or where the plan puts it). A rope is a
// one-sided XPBD constraint hand ↔ pivot, its compliance growing with the free length,
// with a dashpot on its stretch rate (ropeDamping). It wraps frictionlessly around
// building edges. A gripping hand carries a small moment into the rope (grip moment),
// so rope + braced body swing as one pendulum rather than a double pendulum.
//
// Pose planner (planner.js): runs once per step and writes body.plan, the shape the
// body should hold for its trajectory. The hip, shoulder, knee and elbow muscles drive
// toward it. In the air and on a rope the left stick is intent (where the momentum
// should go: the planner times the shapes); on the ground (running) and under the
// canopy the stick drives the body directly.
//
// Air drag acts on every part separately (by frontal area), so fast motion
// makes the high-drag parts trail and spinning limbs feel the air.
//
// Wingsuit: lift + drag from the suit (flat-wing model on airspeed and angle of
// attack, glide ratio ~2.5–3). The pilot steers by reshaping the body against the
// air, modelled as an aerodynamic torque toward the attitude the stick asks for,
// limited to (authority × dynamic pressure): no airspeed, no steering.
//
// Parachute (double-tap ✕ in the air): a ram-air canopy above the shoulders,
// same lift/drag model with the canopy's own attitude (heading + trim pitch).
// Toggles: stick left/right yaws and banks it, stick back pulls the brakes (flare).
//
// Ground: the feet drive toward the stick's run velocity at groundAccel /
// groundDecel (so a landing carries its speed into the run and brakes from
// there). The knees flex: hips↔feet is a capped spring-damper in compression,
// which is what absorbs a landing. In free flight and on a rope the legs follow
// the plan. A touchdown faster than hardLanding is a roll when moving (speed kept;
// the roll itself is drawn by the view) or a heavy landing when still (a held squat).
//
// Crashes: hitting something at ≥ crashBody (feet: crashFeet), or sliding along
// a floor faster than crashSlideBody (feet: crashSlideFeet). A crash makes the
// body curl into a ball (hip + shoulder muscles tuck, knees bend so the leg is
// half as long, elbows bend and the hands grab the shins) until it has stopped.
// Curled, the body meets the world as one rounded ball (the curved back), so
// friction turns sliding into rolling and rolling resistance bleeds the speed off.
//
// Rules for honesty:
//   * The only external forces are gravity, air drag, rope tension and contact
//     (ground / walls / roofs, including friction).
//   * The hip and shoulder muscles are pure internal torques. The hip: +tau on
//     the legs, -tau on the torso, each realised as a force couple. Net force = 0, net torque = 0,
//     so it can't move the centre of mass or spin the body as a whole. It can
//     only change the body's shape, which is exactly how a child pumps a swing.
//   * Climbing the rope (shortening it) is power-limited: rate <= P / tension.
//   * Balance torques while standing only exist while the feet touch the
//     ground (they are the ground's reaction through the feet).
//
// Integrator: XPBD-style substepping (positions + constraint projection).

import * as THREE from 'three';
import { PosePlanner } from './planner.js';

export const S = 0, C = 1, B = 2, H = 3, F = 4, AL = 5, AR = 6;
export const N = 7;
export const HANDS = [AL, AR];
const isHand = (i) => i === AL || i === AR;
const TORSO = [S, C, B, H];
const ALL = [S, C, B, H, F, AL, AR];
const UP = new THREE.Vector3(0, 1, 0);
const DEG = Math.PI / 180;
const clampLen = (v, m) => { const l = v.length(); if (l > m) v.multiplyScalar(m / l); return v; };
const lerp = (a, b, t) => a + (b - a) * t;
const smoothstep = (a, b, x) => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };

export const DEFAULTS = {
  // body masses (kg) — total 75
  mShoulders: 24, mChest: 5, mBack: 5, mHips: 27, mFeet: 8, mHands: 6, // mHands: both arms (half each)
  // geometry (m)
  torsoLen: 0.55, legLen: 0.9, chestDepth: 0.28, armLen: 0.62, // armLen: per arm, shoulder → hand
  shoulderHalfWidth: 0.19, // m, each shoulder joint's offset from the shoulder point S

  // shoulder muscles (internal torque between each arm and the torso). Values are
  // for both arms together; each arm gets half. Holding a rope an arm goes along it
  // (the rope sets its direction) within what a shoulder can reach; free arms hang,
  // or go up and forward in the air ready to shoot.
  shoulderStiffness: 700,  // N·m / rad
  shoulderDamping: 70,     // N·m·s / rad
  shoulderMaxTorque: 220,  // N·m (two arms, ~110 each)
  // holding a rope the arms brace: the shoulders hold the torso in line with the
  // felt pull (the plan's lean aside) instead of letting it pivot freely about them
  shoulderBraceDamping: 420, // N·m·s / rad (both arms) for roped arms: ≈ 0.6 of critical
                             // for the whole body rocking about the hands
  pullSpeed: 1.2,         // m/s the elbows bend / straighten for a pull-up (a smooth pull, no jerk)
  pullFrac: 0.55,          // deepest pull-up (plan.pull = 1) as a share of the arm length

  // hip muscle (internal torque)
  hipStiffness: 900,   // N·m / rad
  hipDamping: 130,     // N·m·s / rad (≈ 0.85 of critical for the legs about the hip: no ringing)
  hipMaxTorque: 250,   // N·m (athletic hip flexors)
  hipFlex: 110,        // deg, legs forward
  hipExt: 50,          // deg, legs back
  hipSide: 30,         // deg, legs sideways

  // rope
  autoClimb: true,       // holding a rope reels in; △ holds length, ✕ rappels
  ropeRange: 90,         // m, max shot distance from hands
  ropeSpeed: 120,        // m/s the web flies at before it grabs (0 = instant)
  ropeCompliance: 1e-5,  // m/N (XPBD), 0 = inextensible
  ropeComplianceLen: 2e-5, // m/N per metre of free rope, added to the above: a rope stretches in
                         // proportion to its length (~1.5 % at body weight): a catch is a firm,
                         // slightly springy arrest instead of a rigid-rod snap
  ropeDamping: 1000,     // N·s/m: dashpot on the rope's rate of stretch, only while taut and
                         // never pushing (≈ 0.6 of critical for the body on a 6 m rope)
  // grip: a hand carries some moment into the rope —
  // the rope near a grip is not a perfect hinge. Spring-damper on the kink between the
  // rope line and the arm at the hand; the rope takes the reaction (a moment at its end,
  // balanced by a lateral force at the hand about its pinned pivot). It is what makes
  // rope + braced body swing as one pendulum instead of a flailing double pendulum.
  gripStiffness: 160,    // N·m / rad per roped hand
  gripDamping: 60,       // N·m·s / rad
  gripMaxTorque: 90,     // N·m per hand
  armYield: 1100,        // N per arm: above this rope pull a bent arm gives (eccentric elbows)…
  armYieldDamping: 2500, // N·s/m … extending at (pull − armYield) / this: the arms soak up a catch
  climbPower: 4000,      // W per rope: each held rope is reeled with its own power budget (superhuman; ~600 is an athlete)
  climbMaxSpeed: 8,      // m/s with one rope; both ropes held → each hand on its own rope, twice as fast
  climbBoost: 4,         // R1 multiplies arm power and climb speed cap (so both ropes + R1 = 8×)
  descendSpeed: 5,       // m/s (paying out rope dissipates energy, no power cost)
  minRopeLen: 1.2,
  ropeWraps: true,       // rope bends around building edges (frictionless)
  freeAimCone: 22,       // deg, half-angle each stick sweeps in L1 free aim
  freeAimCurve: 1.8,     // stick response exponent (>1 = finer near the centre)
  freeAimSpread: 10,     // deg, the left / right cones are centred this far either side of the view
  freeAimBulletTime: false, // time slows while L1 free aim is held

  // ground
  friction: 0.9,
  runSpeed: 7,
  sprintSpeed: 10,      // m/s (36 km/h, a fast human sprinter)
  jumpSpeed: 10.1,      // m/s (~5.2 m jump; height = v²/2g)
  groundAccel: 16,      // m/s² the legs can speed you up (0 → run in ~0.45 s)
  groundDecel: 26,      // m/s² braking / turning (also bleeds off speed carried in from a swing)
  hardLanding: 13,      // m/s fall speed (~8.6 m drop): moving → roll, still → heavy landing
  rollTime: 0.7,        // s, landing roll (keeps your speed)
  landStun: 0.4,        // s of heavy landing at hardLanding (more for harder hits)
  // legs: the knees flex. Hips↔feet is a muscle spring-damper in compression
  // (an internal force, equal and opposite), rigid at full extension and at the
  // deepest squat. That's what soaks up a landing instead of a rigid-rod bounce.
  legStiffness: 22000,  // N/m
  legDamping: 2400,     // N·s/m (≈ critically damped under the upper body)
  legMaxForce: 20000,   // N (≈ 30 g on the upper body, superhuman: a 15 m drop fits in the squat)
  legMinFrac: 0.5,      // deepest squat as a share of the leg length
  uprightStiffness: 1500, uprightDamping: 150,
  legUprightStiffness: 5000, legUprightDamping: 1200,

  // wingsuit (✕ in the air with no rope)
  wingArea: 0.9,         // m² effective (suit + body): ~43 m/s forward, ~15 m/s sink, like real suits
  wingCL: 1.2,           // lift coefficient scale: CL = wingCL·sin 2α
  wingCD0: 0.15,         // drag at zero angle of attack (CD = CD0 + sin²α)
  wingAoA: 15,           // deg, trim angle of attack (stick forward → 3°, back → 35°)
  wingBank: 60,          // deg, bank at full stick left/right
  wingAuthority: 0.6,    // N·m of steering torque per Pa of dynamic pressure

  // parachute (double-tap ✕ in the air)
  chuteArea: 20,         // m² (sport ram-air canopy)
  chuteCL: 1.0, chuteCD0: 0.12,
  chuteTrim: 8,          // deg canopy pitched nose-down: ~10 m/s forward, ~5 m/s sink
  chuteTurn: 80,         // deg/s yaw at full toggle
  chuteOpenTime: 1.6,    // s to inflate

  // crashes (m/s)
  crashBody: 9, crashFeet: 20, crashSlideBody: 8, crashSlideFeet: 15,
  ballRadius: 0.5,       // m, tucked body as a ball
  rollResistance: 0.3,   // rolling resistance coefficient (≈3 m/s² of slowing)

  // air
  gravity: 9.81,
  airDensity: 1.225,
  dragCoef: 0.25,  // N / (m/s)^2 for the whole body (0.5·rho·Cd·A), split by part area

  // sim
  timeScale: 1,
  substeps: 5,     // per 1/120 s step
  iterations: 2,
};

const V = () => new THREE.Vector3();

export class Body {
  constructor(params, world) {
    this.p = params;
    this.world = world;
    const mk = () => Array.from({ length: N }, V);
    this.x = mk(); this.v = mk(); this.prev = mk(); this.f = mk();
    this.xr = mk(); // positions at the previous fixed step (render interpolation)
    this.m = new Float64Array(N);
    this.w = new Float64Array(N);
    this.radius = [0.22, 0.12, 0.12, 0.17, 0.1, 0.08, 0.08];
    // share of the body's frontal area (drag) per part: S C B H F AL AR. Placed so the
    // centre of pressure of the upright body sits at its centre of mass (as on a
    // real person), else plain forward flight tips the body over.
    this.dragShare = [0.32, 0.09, 0.09, 0.26, 0.12, 0.06, 0.06];
    this.cons = [];
    this.contacts = Array.from({ length: N }, () => ({ active: false, n: V(), depth: 0 }));
    this.ropes = [null, null];
    this.groundContact = false;
    this.coyote = 0;
    this.jumpRequest = false;
    this.ctrl = { move: V(), climb: 0, sprint: false, boost: false, stickX: 0, stickY: 0, toggleL: 0, toggleR: 0 };
    this.wing = false;      // wingsuit deployed
    this.chute = false;     // parachute open
    this.chuteT = 0;
    this.chuteHeading = new THREE.Vector3(0, 0, -1);
    this.chuteForce = new THREE.Vector3(); // last canopy force (render: line direction)
    this.curl = false;      // crashed: tucked into a ball until stopped
    this.curlT = 0;
    this.crash = -1;        // crash severity this step (m/s over the limit), -1 = none
    this.slideBody = 0; this.slideFeet = 0;
    this.hitBody = 0;       // largest impact speed this step (m/s), head/torso/hips
    this.hitFeet = 0;       // … and feet
    this.muscleWork = 0;
    this.hipPower = 0;
    this.armPower = 0;
    // ground locomotion: the velocity the feet are driving toward (ramped by
    // groundAccel / groundDecel), and landing events for the animation
    this.runVel = V();
    this.lands = 0;         // touchdowns so far (after ≥ 0.15 s in the air)
    this.landImpact = 0;    // fall speed of the last touchdown (m/s)
    this.landSpeed = 0;     // horizontal speed at the last touchdown
    this.rolls = 0;         // landing rolls so far
    this.rollT = 0;         // s left in the current roll
    this.rollDir = new THREE.Vector3(0, 0, -1);
    this.stunT = 0;         // s left of a heavy landing (legs absorbing, can't run)
    this.catchT = 0;        // s left of just-landed (wider balance limits)

    // scratch
    this._com = V(); this._vcom = V(); this._Iinv = new THREE.Matrix3(); this._omegaT = V();
    this._alpha = V(); this._r = V(); this._tmp = V(); this._tmp2 = V();
    this._down = V(); this._fwd = V(); this._right = V(); this._target = V();
    this._l = V(); this._ld = V(); this._ax = V(); this._wl = V(); this._tau = V();
    this._tgt = V(); this._vt = V();
    this._wc = V(); this._wt = V(); this._ws = V(); this._armTgt = V();
    this._bc = V(); this._bv = V(); this._bw = V(); this._bL = V(); this._bI = new THREE.Matrix3(); this._bIm = new THREE.Matrix3();
    this._cv = V(); this._cn = V(); this._cf = V(); this._cr = V(); this._cl = V(); this._cF = V();
    this._av = V(); this._au = V(); this._an = V(); this._al = V(); this._ar = V(); this._ah = V(); this._ad = V(); this._ae = V();
    this._sd = V(); this._sf = V(); this._sr = V(); this._sp = V(); this._sn = V(); this._sc = V(); this._sa = V(); this._sI = new THREE.Matrix3();
    this._gq = V(); this._gd = V();
    this._tf = V(); this._tr = V(); this._ta = V(); this._mP = V(); this._mv = V();
    this._fu = V(); this._armRef = [V(), V()]; this._armRefOK = [false, false];

    // shape planner: picks the shape for the trajectory; the muscles below drive toward it
    this.planner = new PosePlanner();
    this.plan = this.planner.plan;

    this.reset(new THREE.Vector3(), 0);
  }

  updateMasses() {
    const p = this.p;
    const m = [p.mShoulders, p.mChest, p.mBack, p.mHips, p.mFeet, p.mHands / 2, p.mHands / 2];
    this.totalMass = 0;
    for (let i = 0; i < N; i++) {
      this.m[i] = Math.max(0.1, m[i]);
      this.w[i] = 1 / this.m[i];
      this.totalMass += this.m[i];
    }
  }

  reset(pos, yaw) {
    this.updateMasses();
    const p = this.p, x = this.x;
    const fwd = new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw));
    x[F].set(pos.x, pos.y + this.radius[F], pos.z); // feet just touching (a gap would start the get-up timer)
    x[H].copy(x[F]); x[H].y += p.legLen;
    x[S].copy(x[H]); x[S].y += p.torsoLen;
    const mid = this._tmp.addVectors(x[S], x[H]).multiplyScalar(0.5);
    x[C].copy(mid).addScaledVector(fwd, p.chestDepth);
    x[B].copy(mid).addScaledVector(fwd, -p.chestDepth);
    for (let k = 0; k < 2; k++) { // arms hanging, each from its own shoulder
      const a = x[HANDS[k]];
      this.shoulder(k, a).addScaledVector(fwd, 0.1);
      a.y -= Math.sqrt(Math.max(0, p.armLen * p.armLen - 0.01));
    }
    for (let i = 0; i < N; i++) {
      this.v[i].set(0, 0, 0);
      this.prev[i].copy(x[i]);
      this.xr[i].copy(x[i]);
    }
    const pairs = [[S, H], [S, C], [S, B], [H, C], [H, B], [C, B], [H, F]];
    this.cons = pairs.map(([a, b]) => [a, b, x[a].distanceTo(x[b])]);
    this.legCon = this.cons[6]; // hip–feet: shortens when the knees bend (curl)
    this.legRest = this.legCon[2];
    // arms: [hand, shoulder index, length], shoulder joint (on the torso) → hand;
    // they shorten when the elbows bend (curl)
    this.armRest = p.armLen;
    this.armCons = [[AL, 0, p.armLen], [AR, 1, p.armLen]];
    this.gripCons = [[AL, F, 0], [AR, F, 0]]; // curled: hands holding the shins
    this.ropes = [null, null];
    this.muscleWork = 0;
    this.jumpRequest = false;
    this.groundContact = true;
    this.recover = 1;
    this.standFactor = 1;
    this.coyote = 0.1;
    this.airTime = 0;
    this.wing = false; this.chute = false; this.curl = false; this.crash = -1;
    this.runVel.set(0, 0, 0);
    this.rollT = 0; this.stunT = 0; this.catchT = 0;
    this.planner.reset();
  }

  attachRope(hand, anchor) {
    this.wing = false; // firing a rope stows the wingsuit
    this.chute = false; // … and cuts the canopy away
    const len = this.x[HANDS[hand]].distanceTo(anchor);
    this.ropes[hand] = {
      anchor: anchor.clone(),
      length: Math.max(this.p.minRopeLen, len), // total length, anchor → wraps → hands
      wraps: [],   // {p, dir, sign}: edges the rope bends around, anchor-side first
      fixed: 0,    // length of the rope locked between the anchor and the last wrap
      lambda: 0,
      tension: 0,
    };
  }

  // Point the free part of the rope swings around (last wrap, or the anchor).
  static pivot(r) { return r.wraps.length ? r.wraps[r.wraps.length - 1].p : r.anchor; }

  // Torso frame from the current positions: down (S→H), fwd (back→chest, ⊥ down),
  // right = up × fwd (which points to the body's LEFT: the left shoulder is at +right).
  frame(down, fwd, right) {
    const x = this.x;
    down.subVectors(x[H], x[S]).normalize();
    fwd.subVectors(x[C], x[B]);
    fwd.addScaledVector(down, -fwd.dot(down)).normalize();
    right.crossVectors(fwd, down);
  }

  // World position of shoulder joint i (0 = left, 1 = right): a point fixed to the torso.
  shoulder(i, out) {
    const d = this._sd, f = this._sf, r = this._sr;
    this.frame(d, f, r);
    const hw = this.p.shoulderHalfWidth;
    return out.copy(this.x[S]).addScaledVector(r, i === 0 ? hw : -hw).addScaledVector(d, 0.04);
  }

  // Midpoint of the two hands.
  handMid(out) { return out.addVectors(this.x[AL], this.x[AR]).multiplyScalar(0.5); }

  // Rope wrapping. The free segment pivot→hands sweeps through space; when it
  // starts to pass through a box, the first contact is an edge of that box, so
  // the rope bends there and the edge becomes the new pivot. A wrap is undone
  // when the rope straightens back past that edge. Total length is unchanged,
  // so this is a frictionless edge: no energy added or removed.
  _updateWraps(r, hand) {
    const world = this.world;
    if (!this.p.ropeWraps || !world.segmentBox) return;
    const S0 = this.prev[hand], S1 = this.x[hand];
    const cr = this._wc, tmp = this._wt;
    for (let iter = 0; iter < 4; iter++) {
      // --- unwrap?
      if (r.wraps.length) {
        const w = r.wraps[r.wraps.length - 1];
        const before = r.wraps.length > 1 ? r.wraps[r.wraps.length - 2].p : r.anchor;
        cr.subVectors(w.p, before).cross(tmp.subVectors(S1, w.p));
        if (cr.dot(w.dir) * w.sign <= 0 && !world.segmentBox(before, S1)) {
          r.fixed -= w.p.distanceTo(before);
          r.wraps.pop();
          continue;
        }
      }
      // --- wrap?
      const P = Body.pivot(r);
      if (!world.segmentBox(P, S1)) break;
      // find the moment in this substep the rope first touched (binary search on the sweep)
      let lo = 0, hi = 1;
      const Sc = this._ws;
      if (world.segmentBox(P, S0)) lo = hi = 1; // already blocked at start (tunnelled): use end pose
      else {
        for (let k = 0; k < 12; k++) {
          const mid = (lo + hi) / 2;
          Sc.lerpVectors(S0, S1, mid);
          if (world.segmentBox(P, Sc)) hi = mid; else lo = mid;
        }
      }
      Sc.lerpVectors(S0, S1, hi);
      const box = world.segmentBox(P, Sc);
      if (!box) break;
      const wrap = world.contactEdge(box, P, Sc);
      if (!wrap || wrap.p.distanceTo(P) < 0.05) break;
      cr.subVectors(wrap.p, P).cross(tmp.subVectors(S1, wrap.p));
      let sign = Math.sign(cr.dot(wrap.dir));
      if (!sign) sign = Math.sign(cr.subVectors(wrap.p, P).cross(tmp.subVectors(S1, S0)).dot(wrap.dir)) || 1;
      r.fixed += wrap.p.distanceTo(P);
      r.wraps.push({ p: wrap.p, dir: wrap.dir, sign });
    }
    // the free segment can't be shorter than what's physically there
    const minFree = 0.3;
    if (r.length - r.fixed < minFree) r.length = r.fixed + minFree;
  }

  releaseRope(hand) { this.ropes[hand] = null; }

  openChute() {
    this.wing = false;
    this.chute = true;
    this.chuteT = 0;
    // canopy faces the way you're travelling (or the way the chest faces)
    const h = this.chuteHeading.set(0, 0, 0);
    for (let i = 0; i < N; i++) h.addScaledVector(this.v[i], this.m[i]);
    h.y = 0;
    if (h.lengthSq() < 1) h.subVectors(this.x[C], this.x[B]).setY(0);
    if (h.lengthSq() < 1e-6) h.set(0, 0, -1);
    h.normalize();
  }

  get anyRope() { return !!(this.ropes[0] || this.ropes[1]); }

  step(dt) {
    for (let i = 0; i < N; i++) this.xr[i].copy(this.x[i]);
    this.hitBody = 0; this.hitFeet = 0; this.slideBody = 0; this.slideFeet = 0; this.crash = -1;
    const n = Math.max(1, Math.round(this.p.substeps));
    const h = dt / n;
    this.planner.update(this, dt);
    for (let s = 0; s < n; s++) this._substep(h);
  }

  // ---------------------------------------------------------------- substep
  _substep(h) {
    const p = this.p, x = this.x, v = this.v, f = this.f;
    for (let i = 0; i < N; i++) f[i].set(0, 0, 0);
    if (this.rollT > 0) this.rollT = Math.max(0, this.rollT - h);
    if (this.stunT > 0) this.stunT = Math.max(0, this.stunT - h);
    if (this.catchT > 0) this.catchT = Math.max(0, this.catchT - h);

    this._torsoState();

    const down = this._down, fwd = this._fwd, right = this._right;
    this.frame(down, fwd, right);

    // ---- can we actually stand? Feet down, torso roughly upright, not faster than
    // a run, and not being carried by the rope. Otherwise we're tumbling/sliding
    // and the ground only gets to push back through normal contact + friction.
    let stand = 0;
    if (this.groundContact) {
      // hips over the feet? (by horizontal offset against the full leg, so a squat still counts as upright)
      const off = Math.hypot(x[H].x - x[F].x, x[H].z - x[F].z) / p.legLen;
      const legUp = x[H].y > x[F].y ? Math.sqrt(Math.max(0, 1 - off * off)) : -1;
      // just landed: the feet can catch a leaning body (the ground pushes back
      // through them while they're planted), so the limits are wider for a moment
      const c = smoothstep(0, 0.15, this.catchT);
      const tiltF = smoothstep(Math.cos((55 + 25 * c) * DEG), Math.cos((30 + 20 * c) * DEG), -down.y) *
        smoothstep(Math.cos((50 + 20 * c) * DEG), Math.cos((25 + 20 * c) * DEG), legUp);
      const vc = this._tmp.set(0, 0, 0);
      for (let i = 0; i < N; i++) vc.addScaledVector(v[i], this.m[i]);
      const hs = Math.hypot(vc.x, vc.z) / this.totalMass;
      const vmax = Math.max(p.runSpeed, p.sprintSpeed); // fastest the legs can carry you
      const speedF = 1 - smoothstep(vmax + 1, vmax + 4, hs);
      let T = 0;
      for (const r of this.ropes) if (r) T += r.tension;
      const ropeF = 1 - smoothstep(0.5, 0.9, T / (this.totalMass * p.gravity));
      // slow get-up after coming to rest in a heap
      if (hs < 1.5 && ropeF > 0.5) this.recover = Math.min(1, this.recover + h / 0.8);
      else this.recover = Math.max(0, this.recover - h / 0.15);
      stand = Math.max(tiltF * speedF, this.recover) * ropeF;
      if (this.rollT > 0) stand = Math.max(stand, ropeF); // landing roll: the feet keep carrying you
      if (this.curl) stand = 0; // no standing up mid-tumble
    } else if (this.airTime > 0.1) { // a stride's flight phase or a 1 cm drop doesn't count
      this.recover = Math.max(0, this.recover - h / 0.15);
    }
    this.standFactor = stand;

    // ---- hip muscle target, relative to the torso. In the air and on a rope it is the
    // plan's shape (the stick is only intent there: the planner times the shapes)
    const target = this._target.copy(down);
    const mv = this.ctrl.move;
    let lying = false, planned = false;
    if (!this.curl && !this.groundContact && !this.anyRope && v[H].lengthSq() < 2.25) {
      for (let i = 0; i < N; i++) if (i !== F && !isHand(i) && this.contacts[i].active) { lying = true; break; }
    }
    if (this.curl) { // crash: knees to the chest
      const th = 130 * DEG;
      target.multiplyScalar(Math.cos(th)).addScaledVector(fwd, Math.sin(th));
    } else if (lying) { // lying still with the feet up: drop them to the floor to get up
      target.set(0, -1, 0);
    } else if (stand < 0.5 && !this.wing && !this.chute) {
      // free flight and ropes: legs where the plan wants them (blended in by plan.k
      // from the default: legs in line with the body)
      const pl = this.plan, k = pl.k;
      planned = true;
      const aF = Math.max(-p.hipExt * DEG, Math.min(p.hipFlex * DEG, pl.hipFlex * k));
      const aR = Math.max(-p.hipSide * DEG, Math.min(p.hipSide * DEG, pl.hipSide * k));
      const th = Math.hypot(aF, aR);
      if (th > 1e-4) {
        const s = Math.sin(th) / th;
        target.multiplyScalar(Math.cos(th)).addScaledVector(fwd, s * aF).addScaledVector(right, s * aR);
      }
    } else if (stand < 0.5 && this.chute && !this.wing && mv.lengthSq() > 1e-4) { // under the canopy the legs follow the stick
      const sf = mv.dot(fwd), sr = mv.dot(right);
      const aF = sf >= 0 ? sf * p.hipFlex * DEG : sf * p.hipExt * DEG;
      const aR = sr * p.hipSide * DEG;
      const th = Math.hypot(aF, aR);
      if (th > 1e-4) {
        const s = Math.sin(th) / th;
        target.multiplyScalar(Math.cos(th))
          .addScaledVector(fwd, s * aF)
          .addScaledVector(right, s * aR);
      }
    }
    // a held plan shape braces the body (stiffer, and damped near critical)
    const stiff = planned ? 1 + (Math.max(1, this.plan.stiff) - 1) * this.plan.k : 1;
    this._planned = planned;
    this._hipMotor(target, h, stiff);
    this._shoulderMotor(down, fwd, right, stand, h, stiff);
    this._gripMoment(h);
    this._legSpring(h, stand);

    if (stand > 0) this._groundBalance(down, fwd, stand, Math.max(smoothstep(0, 0.15, this.catchT), this.rollT > 0 ? 1 : 0));

    // ---- air drag on each part (quadratic in that part's own speed); the
    // wingsuit model includes the body's own drag
    if (this.chute) this._chuteAero(h);
    if (this.wing) this._wingAero();
    else if (p.dragCoef > 0) {
      for (let i = 0; i < N; i++) f[i].addScaledVector(v[i], -p.dragCoef * this.dragShare[i] * v[i].length());
    }

    // ---- jump: ground impulse through the feet
    if (this.jumpRequest) {
      this.jumpRequest = false;
      if (this.coyote > 0 && this.stunT <= 0) { // a heavy landing has to be absorbed first
        for (let i = 0; i < N; i++) v[i].y = Math.max(v[i].y, 0) + p.jumpSpeed;
        this.coyote = 0;
        this.groundContact = false;
        this.rollT = 0; // jumping out of a roll
      }
    }

    // ---- integrate
    for (let i = 0; i < N; i++) {
      v[i].addScaledVector(f[i], this.w[i] * h);
      v[i].y -= p.gravity * h;
      this.prev[i].copy(x[i]);
      x[i].addScaledVector(v[i], h);
    }

    for (let k = 0; k < 2; k++) if (this.ropes[k]) this._updateWraps(this.ropes[k], HANDS[k]);
    this._ropeControl(h);

    // ---- constraints
    for (const r of this.ropes) if (r) r.lambda = 0;
    const iters = Math.max(1, Math.round(p.iterations));
    for (let it = 0; it < iters; it++) {
      this._solveDistances();
      this._solveRopes(h);
    }
    this._collide();
    this._crashCheck(h);

    // ---- velocities
    const ih = 1 / h;
    for (let i = 0; i < N; i++) v[i].subVectors(x[i], this.prev[i]).multiplyScalar(ih);

    this._friction(h);
    if (this.curl) this._ballRoll(h);
    // knees bend to half the leg length, elbows to ~0.35 m, when curled; both
    // straighten after (~0.2 s). The grip pulls the hands onto the shins.
    // In the air / on a rope the plan bends the knees (tuck: same muscle-limited rate
    // and minimum as the curl) and the elbows of the arms on a rope (pull-up: shortening
    // an arm under rope tension costs arm power, rate ≤ climbPower / tension).
    const ease = (c, want, rate = 2.5) => { const d = Math.max(-rate * h, Math.min(rate * h, want - c[2])); c[2] += d; return d; };
    const pk = this._planned ? this.plan.k : 0;
    ease(this.legCon, this.curl ? this.legRest * 0.5 : this.legRest * (1 - 0.5 * Math.min(1, Math.max(0, this.plan.knee)) * pk));
    for (let k = 0; k < 2; k++) {
      const c = this.armCons[k];
      if (this.curl) { ease(c, 0.35); continue; }
      const r = this.ropes[k];
      if (!r || !this._planned) { ease(c, this.armRest); continue; }
      const T = r.tension;
      if (T > p.armYield) { // a hard pull opens bent elbows (eccentric, dissipative): shock absorber
        c[2] = Math.min(this.armRest, c[2] + (T - p.armYield) / p.armYieldDamping * h);
        continue;
      }
      const pull = Math.min(1, Math.max(0, this.plan.pull)) * pk;
      const d = ease(c, this.armRest * (1 - p.pullFrac * pull), Math.min(p.pullSpeed, p.climbPower / Math.max(T, 1)));
      if (d < 0) this.muscleWork += -d * T;
    }
    if (this.curl) for (const c of this.gripCons) ease(c, 0.15);

    // rope tension (filtered) for HUD + climb power limit
    const a = Math.min(1, h / 0.02);
    for (const r of this.ropes) {
      if (!r) continue;
      const raw = -r.lambda / (h * h);
      r.tension += (Math.max(0, raw) - r.tension) * a;
    }
  }

  // Torso rigid-body state: COM, inverse inertia, angular velocity.
  _torsoState() {
    const x = this.x, v = this.v, m = this.m;
    const com = this._com.set(0, 0, 0), vcom = this._vcom.set(0, 0, 0);
    let M = 0;
    for (const i of TORSO) {
      com.addScaledVector(x[i], m[i]);
      vcom.addScaledVector(v[i], m[i]);
      M += m[i];
    }
    com.divideScalar(M); vcom.divideScalar(M);
    this._MT = M;
    this._inertia(TORSO, com, this._Iinv).invert();
    this._angMom(TORSO, com, vcom, this._omegaT).applyMatrix3(this._Iinv); // omega
  }

  // Inertia tensor of particles idx about com → out (Matrix3).
  _inertia(idx, com, out) {
    const x = this.x, m = this.m, r = this._r;
    let Ixx = 0, Iyy = 0, Izz = 0, Ixy = 0, Ixz = 0, Iyz = 0;
    for (const i of idx) {
      r.subVectors(x[i], com);
      const mi = m[i], rr = r.lengthSq();
      Ixx += mi * (rr - r.x * r.x); Iyy += mi * (rr - r.y * r.y); Izz += mi * (rr - r.z * r.z);
      Ixy -= mi * r.x * r.y; Ixz -= mi * r.x * r.z; Iyz -= mi * r.y * r.z;
    }
    return out.set(Ixx, Ixy, Ixz, Ixy, Iyy, Iyz, Ixz, Iyz, Izz);
  }

  // Angular momentum of particles idx about com (moving at vcom) → out.
  _angMom(idx, com, vcom, out) {
    const x = this.x, v = this.v, m = this.m, r = this._r, dv = this._tmp2;
    out.set(0, 0, 0);
    for (const i of idx) {
      r.subVectors(x[i], com);
      dv.subVectors(v[i], vcom);
      out.addScaledVector(dv.cross(r).negate(), m[i]); // r × dv
    }
    return out;
  }

  // Apply pure torque to the torso rigid body: f_i = m_i (alpha × r_i).
  // Sum f_i = 0 and sum r_i × f_i = I alpha = tau, exactly.
  _applyTorsoTorque(tau) {
    const alpha = this._alpha.copy(tau).applyMatrix3(this._Iinv);
    const r = this._r, fi = this._tmp2;
    for (const i of TORSO) {
      r.subVectors(this.x[i], this._com);
      fi.crossVectors(alpha, r).multiplyScalar(this.m[i]);
      this.f[i].add(fi);
    }
  }

  // Internal hip torque: +tau on legs, -tau on torso.
  _hipMotor(target, h, stiff = 1) {
    const p = this.p, x = this.x, v = this.v;
    const l = this._l.subVectors(x[F], x[H]);
    const ll = l.lengthSq();
    const ld = this._ld.copy(l).divideScalar(Math.sqrt(ll));
    const ax = this._ax.crossVectors(ld, target);
    const sinA = ax.length(), cosA = ld.dot(target);
    const ang = Math.atan2(sinA, cosA);
    if (sinA > 1e-9) ax.multiplyScalar(ang / sinA); else ax.set(0, 0, 0);

    const wl = this._wl.crossVectors(l, this._tmp.subVectors(v[F], v[H])).divideScalar(ll);
    wl.sub(this._omegaT); // relative angular velocity legs vs torso

    const tau = this._tau.copy(ax).multiplyScalar(p.hipStiffness * stiff).addScaledVector(wl, -p.hipDamping * stiff);
    tau.addScaledVector(ld, -tau.dot(ld)); // a segment can't take torque along its own axis
    const tm = tau.length();
    if (tm > p.hipMaxTorque) tau.multiplyScalar(p.hipMaxTorque / tm);

    this.hipPower = tau.dot(wl);
    if (this.hipPower > 0) this.muscleWork += this.hipPower * h;

    // couple on the legs: force at F, opposite at H (moment = tau)
    const fF = this._tmp.crossVectors(tau, l).divideScalar(ll);
    this.f[F].add(fF);
    this.f[H].sub(fF);
    // reaction on the torso
    this._applyTorsoTorque(tau.negate());
  }

  // A force F applied at the world point `at` of the torso rigid body:
  // f_i = m_i (F / M + alpha × r_i), alpha = I⁻¹ ((at − com) × F). Same net force and
  // moment as F at `at`.
  _applyTorsoForce(F, at) {
    const tq = this._ta.subVectors(at, this._com).cross(F);
    const alpha = this._alpha.copy(tq).applyMatrix3(this._Iinv);
    const r = this._r, fi = this._tmp2, M = this._MT;
    for (const i of TORSO) {
      r.subVectors(this.x[i], this._com);
      fi.crossVectors(alpha, r).multiplyScalar(this.m[i]).addScaledVector(F, this.m[i] / M);
      this.f[i].add(fi);
    }
  }

  // Internal shoulder torques, one per arm (shoulder joint → hand): +tau on the arm,
  // -tau on the torso. Each arm has half of the stiffness / damping / max torque.
  // An arm holding a rope goes along the rope (the rope sets its direction; the
  // muscle only keeps it inside what a shoulder can reach: overhead, out to the side
  // to a T, a little behind, not far across the chest). With one rope the free arm
  // goes out to its side for balance. No rope: arms by the sides, blending to up
  // and forward once airborne (ready to shoot), back along the suit when flying,
  // hugging the knees when curled; in the air the plan's arm directions blend in.
  // Braced on a rope (plan.k): a roped arm's target is fixed in the torso frame (see
  // below), tilted by plan.lean, so the torso hangs in line under the hands instead of
  // pivoting freely about the shoulders; damped by shoulderBraceDamping. Still a pure
  // internal couple.
  _shoulderMotor(down, fwd, right, stand, h, stiff = 1) {
    const p = this.p, x = this.x, v = this.v;
    const tgt = this._armTgt;
    const ks = p.shoulderStiffness / 2 * stiff, kd = p.shoulderDamping / 2 * stiff, tmax = p.shoulderMaxTorque / 2;
    const pl = this.plan;
    // braced on a rope: the lean the plan wants, as a torso rotation (axis, angle)
    // (a slack rope about to catch: plan.catch → arms aim along the rope instead)
    const brace = this._planned && this.anyRope ? pl.k * (1 - Math.min(1, Math.max(0, pl.catch))) : 0;
    const ln = brace > 0 ? Math.min(0.6, pl.lean.length() * pl.k) : 0;
    if (ln > 1e-4) this._fu.crossVectors(pl.lean, UP).normalize(); // turning the torso +ln about this tips the feet toward lean
    const kdr = p.shoulderBraceDamping / 2 * stiff;
    const air = stand > 0.5 ? 0 : smoothstep(0.1, 0.4, this.airTime);
    for (let k = 0; k < 2; k++) {
      const a = HANDS[k], sd = k === 0 ? 1 : -1; // sd·right = this arm's side
      const P = this.shoulder(k, this._mP);
      const roped = !!this.ropes[k];
      if (roped) tgt.subVectors(Body.pivot(this.ropes[k]), P); // along the rope
      else if (this.ropes[1 - k]) tgt.copy(right).multiplyScalar(sd * 0.94).addScaledVector(down, 0.34); // out to the side, balancing
      else if (this.curl) tgt.copy(down).multiplyScalar(0.35).addScaledVector(fwd, 0.94); // hugging the knees
      else if (this.wing) tgt.copy(down).multiplyScalar(0.94).addScaledVector(fwd, -0.34).addScaledVector(right, sd * 0.2); // back along the suit
      else tgt.copy(down).multiplyScalar(0.985 - 1.785 * air).addScaledVector(fwd, 0.17 + 0.43 * air).addScaledVector(right, sd * (0.12 + 0.05 * air));
      if (tgt.lengthSq() < 1e-12) tgt.copy(down).negate();
      tgt.normalize();
      if (roped && brace > 0) {
        // Braced: the arm's target is fixed in the TORSO frame (so the spring is a
        // conservative internal one; a target that follows the rope or the arm itself
        // is a follower torque and flutters). One rope: the hand over the body line, i.e.
        // the body hangs in line under it (a one-arm hang). Two ropes: a slowly
        // low-passed copy of the arm's own torso-frame direction (spring to a lagging
        // reference = a passive Maxwell element: it only soaks up the wobble).
        const ref = this._armRef[k], ad = this._tf.subVectors(x[a], P).normalize();
        const lx = ad.dot(right), ly = -ad.dot(down), lz = ad.dot(fwd);
        if (!this._armRefOK[k]) { ref.set(lx, ly, lz); this._armRefOK[k] = true; }
        if (!this.ropes[1 - k]) { // one rope: that hand over the body line
          const sx = Math.min(0.9, p.shoulderHalfWidth / p.armLen);
          ref.set(-sd * sx, Math.sqrt(1 - sx * sx - 0.01), 0.1);
        } else ref.lerp(this._tr.set(lx, ly, lz), Math.min(1, h / 0.5)).normalize();
        const bt = this._tr.copy(right).multiplyScalar(ref.x).addScaledVector(down, -ref.y).addScaledVector(fwd, ref.z);
        if (ln > 1e-4) bt.applyAxisAngle(this._fu, -ln); // arms turned back = torso turned forward by the lean
        tgt.lerp(bt.normalize(), brace).normalize();
      } else if (!roped) this._armRefOK[k] = false;
      if (!roped && this._planned && pl.arms[k].w > 0) { // the plan's arm direction (torso frame → world)
        const a = pl.arms[k], d = a.dir, wa = Math.min(1, a.w) * pl.k;
        const pw = this._tr.copy(right).multiplyScalar(d.x).addScaledVector(down, -d.y).addScaledVector(fwd, d.z);
        if (pw.lengthSq() > 1e-12) tgt.lerp(pw.normalize(), wa);
        if (tgt.lengthSq() < 1e-6) tgt.copy(pw);
        tgt.normalize();
      }
      if (roped) { // the shoulder's reach: ≤ 35° behind the torso plane, and inward ≤ 45°
        // (the hand ≤ ~30° past the body's midline; reaching it takes ~18°)
        this._clampDir(tgt, fwd, -Math.sin(35 * DEG));
        this._clampDir(tgt, this._tr.copy(right).multiplyScalar(sd), -Math.sin(45 * DEG));
      }
      const l = this._l.subVectors(x[a], P);
      const ll = l.lengthSq();
      if (ll < 1e-9) continue;
      const ld = this._ld.copy(l).divideScalar(Math.sqrt(ll));
      const ax = this._ax.crossVectors(ld, tgt);
      const sinA = ax.length(), cosA = ld.dot(tgt);
      if (sinA > 1e-9) ax.multiplyScalar(Math.atan2(sinA, cosA) / sinA);
      else if (cosA < 0) ax.crossVectors(ld, fwd).normalize().multiplyScalar(Math.PI); // exactly opposite: pick a side
      else ax.set(0, 0, 0);
      // arm angular velocity relative to the torso (the shoulder moves with the torso)
      const vP = this._mv.subVectors(P, this._com);
      vP.crossVectors(this._omegaT, vP).add(this._vcom);
      const wl = this._wl.crossVectors(l, this._tmp.subVectors(v[a], vP)).divideScalar(ll);
      wl.sub(this._omegaT);
      const tau = this._tau.copy(ax).multiplyScalar(ks).addScaledVector(wl, -lerp(kd, kdr, roped ? brace : 0));
      tau.addScaledVector(ld, -tau.dot(ld));
      const tm = tau.length();
      if (tm > tmax) tau.multiplyScalar(tmax / tm);
      const pw = tau.dot(wl);
      if (pw > 0) this.muscleWork += pw * h;
      // couple on the arm: fA at the hand, −fA at the shoulder (on the torso); −tau on the torso
      const fA = this._tmp.crossVectors(tau, l).divideScalar(ll);
      this.f[a].add(fA);
      this._applyTorsoForce(fA.negate(), P);
      this._applyTorsoTorque(tau.negate());
    }
  }

  // Keep unit vector t at least `min` along unit axis n (t·n ≥ min), keeping its direction around n.
  _clampDir(t, n, min) {
    const c = t.dot(n);
    if (c >= min) return t;
    t.addScaledVector(n, -c);
    const l = t.length();
    if (l < 1e-9) return t.copy(n).multiplyScalar(min >= 0 ? 1 : -1);
    return t.multiplyScalar(Math.sqrt(Math.max(0, 1 - min * min)) / l).addScaledVector(n, min);
  }

  // Standing balance. Only runs while the feet are on a surface: this is the
  // ground pushing back through the feet, so it's an external torque.
  // `landing` (0..1): just landed / rolling — the planted feet brace harder so
  // a hard touchdown doesn't fold the body forward over them.
  _groundBalance(down, fwd, k = 1, landing = 0) {
    const p = this.p, x = this.x, v = this.v;
    // torso upright (+ yaw toward run direction)
    const up = this._tmp.copy(down).negate();
    const ax = this._ax.crossVectors(up, UP);
    const s = ax.length(), c = up.dot(UP);
    if (s > 1e-9) ax.multiplyScalar(Math.atan2(s, c) / s); else ax.set(0, 0, 0);
    const mv = this.ctrl.move;
    if (mv.lengthSq() > 0.02) {
      const fx = fwd.x, fz = fwd.z, fl = Math.hypot(fx, fz);
      const ml = Math.hypot(mv.x, mv.z);
      if (fl > 1e-3 && ml > 1e-3) {
        const cx = fx / fl, cz = fz / fl, dx = mv.x / ml, dz = mv.z / ml;
        const yawErr = Math.atan2(cz * dx - cx * dz, cx * dx + cz * dz);
        ax.y += yawErr * 0.5;
      }
    }
    // rate-limited righting: pursue a capped angular velocity instead of a raw spring,
    // so getting up from a heap is a smooth rise rather than a launch
    const tau = this._tau.copy(ax).multiplyScalar(p.uprightDamping > 0 ? p.uprightStiffness / p.uprightDamping : 0);
    clampLen(tau, 2.5 + 2 * landing);
    tau.sub(this._omegaT).multiplyScalar(p.uprightDamping * k);
    const tm = tau.length(), tmax = 900 * k * (1 + 2 * landing);
    if (tm > tmax) tau.multiplyScalar(tmax / tm);
    this._applyTorsoTorque(tau);

    // legs upright about the feet
    const l = this._l.subVectors(x[H], x[F]);
    const ll = l.lengthSq();
    const ld = this._ld.copy(l).divideScalar(Math.sqrt(ll));
    const a2 = this._ax.crossVectors(ld, UP);
    const s2 = a2.length(), c2 = ld.dot(UP);
    if (s2 > 1e-9) a2.multiplyScalar(Math.atan2(s2, c2) / s2); else a2.set(0, 0, 0);
    const wl = this._wl.crossVectors(l, this._tmp.subVectors(v[H], v[F])).divideScalar(ll);
    const tl = this._tau.copy(a2).multiplyScalar(p.legUprightDamping > 0 ? p.legUprightStiffness / p.legUprightDamping : 0);
    clampLen(tl, 1.8);
    tl.sub(wl).multiplyScalar(p.legUprightDamping * k);
    tl.addScaledVector(ld, -tl.dot(ld));
    const tlm = tl.length(), tlmax = 1600 * k;
    if (tlm > tlmax) tl.multiplyScalar(tlmax / tlm);
    const fH = this._tmp.crossVectors(tl, l).divideScalar(ll);
    this.f[H].add(fH);
    this.f[F].sub(fH);
  }

  // Knees: pushes the hips away from the feet when the leg is shorter than it
  // wants to be (spring-damper, capped at legMaxForce, never pulls). Internal:
  // +F on the hips, −F on the feet. After a heavy landing it holds a squat.
  // Standing on a floor the push goes straight up through the planted foot
  // rather than along a slanted hip→foot line: a planted foot steers its ground
  // reaction (the same ground torque _groundBalance stands for), so a hard
  // landing on a slightly tilted leg doesn't fire the hips sideways.
  _legSpring(h, stand) {
    if (this.curl) return; // curled: the knees are held bent (rigid constraint)
    const p = this.p, x = this.x, v = this.v, c = this.legCon;
    const d = this._l.subVectors(x[H], x[F]);
    const len = d.length();
    if (len < 1e-6) return;
    d.divideScalar(len);
    let rest = c[2];
    if (this.stunT > 0) rest = lerp(rest, rest * p.legMinFrac + 0.12, smoothstep(0, 0.2, this.stunT));
    const comp = rest - len;
    if (comp <= 0) return;
    const vrel = this._tmp.subVectors(v[H], v[F]).dot(d); // > 0 extending
    // the spring part is capped (~4 g), so a deep squat stands back up at a
    // controlled ~1 m/s instead of springing the feet off the floor; the
    // damping part (soaking up an impact) goes up to legMaxForce
    const spring = Math.min(p.legStiffness * comp, 4 * this.totalMass * p.gravity);
    const force = Math.min(p.legMaxForce, Math.max(0, spring - p.legDamping * vrel));
    if (this.groundContact && stand > 0 && d.y > 0) d.lerp(UP, stand).normalize();
    this.f[H].addScaledVector(d, force);
    this.f[F].addScaledVector(d, -force);
    if (vrel > 0) this.muscleWork += force * vrel * h;
  }

  // Climb (shorten) is limited by arm power; paying out is free (dissipative).
  // Each rope is reeled by its own power budget (rate <= P / that rope's tension),
  // so with both ropes held the load splits and you climb about twice as fast.
  _ropeControl(h) {
    const p = this.p;
    let count = 0;
    for (const r of this.ropes) if (r) count++;
    this.armPower = 0;
    if (!count) return;
    const c = this.ctrl.climb;
    const maxLen = p.ropeRange * 1.5;
    if (c > 0) {
      const k = this.ctrl.boost ? p.climbBoost : 1;
      const cap = p.climbMaxSpeed * count * k, P = p.climbPower * k;
      for (const r of this.ropes) {
        if (!r) continue;
        const rate = Math.min(cap, P / Math.max(r.tension, 1)) * c;
        r.length = Math.max(r.fixed + p.minRopeLen, r.length - rate * h);
        this.armPower += rate * r.tension;
      }
      this.muscleWork += this.armPower * h;
    } else if (c < 0) {
      const rate = p.descendSpeed * -c;
      for (const r of this.ropes) if (r) r.length = Math.min(r.fixed + maxLen, r.length + rate * h);
    }
  }

  _solveDistances() {
    const x = this.x, w = this.w, d = this._tmp;
    const softLeg = !this.curl, minLeg = this.legCon[2] * this.p.legMinFrac;
    for (const con of this.cons) {
      const [a, b] = con;
      let rest = con[2];
      d.subVectors(x[b], x[a]);
      const len = d.length();
      if (len < 1e-9) continue;
      if (con === this.legCon && softLeg) { // knees: free between the deepest squat and straight
        if (len > rest) { /* straight: rigid */ } else if (len < minLeg) rest = minLeg; else continue;
      }
      const corr = (len - rest) / (len * (w[a] + w[b]));
      x[a].addScaledVector(d, corr * w[a]);
      x[b].addScaledVector(d, -corr * w[b]);
    }
    this._solveArms();
    if (this.curl) for (const [a, b, rest] of this.gripCons) { // hands on the shins (one-sided: can't push them apart)
      d.subVectors(x[b], x[a]);
      const len = d.length();
      if (len > rest && len > 1e-9) {
        const corr = (len - rest) / (len * (w[a] + w[b]));
        x[a].addScaledVector(d, corr * w[a]);
        x[b].addScaledVector(d, -corr * w[b]);
      }
    }
  }

  // Moment of a gripped rope on the arm holding it (see gripStiffness): rotates the arm
  // (couple: hand / shoulder) toward the rope line, damped on the arm's rotation
  // relative to the rope's; the rope takes −τ, i.e. a lateral force τ × d / |d|² at the
  // hand (d = pivot → hand), which is how a pinned rope balances a moment at its end.
  _gripMoment(h) {
    const p = this.p, x = this.x, v = this.v;
    const kg = p.gripStiffness, cg = p.gripDamping, tmax = p.gripMaxTorque;
    if (!(kg > 0 || cg > 0) || this.curl) return;
    for (let k = 0; k < 2; k++) {
      const r = this.ropes[k];
      if (!r || r.tension < 20) continue; // a slack rope carries nothing
      const a = HANDS[k];
      const P = this.shoulder(k, this._mP);
      const l = this._l.subVectors(x[a], P), ll = l.lengthSq();
      const d = this._gd.subVectors(x[a], Body.pivot(r)), dd = d.lengthSq();
      if (ll < 1e-9 || dd < 1e-6) continue;
      const ld = this._ld.copy(l).divideScalar(Math.sqrt(ll));
      const ru = this._gq.copy(d).divideScalar(-Math.sqrt(dd)); // hand → pivot
      const ax = this._ax.crossVectors(ld, ru);
      const sA = ax.length(), cA = ld.dot(ru);
      if (sA > 1e-9) ax.multiplyScalar(Math.atan2(sA, cA) / sA); else ax.set(0, 0, 0);
      // arm and rope angular velocities
      const vP = this._mv.subVectors(P, this._com);
      vP.crossVectors(this._omegaT, vP).add(this._vcom);
      const wa = this._wl.crossVectors(l, this._tmp.subVectors(v[a], vP)).divideScalar(ll);
      const wr = this._tmp2.crossVectors(d, v[a]).divideScalar(dd);
      wa.sub(wr);
      const tau = this._tau.copy(ax).multiplyScalar(kg).addScaledVector(wa, -cg);
      tau.addScaledVector(ld, -tau.dot(ld));
      const tm = tau.length();
      if (tm > tmax) tau.multiplyScalar(tmax / tm);
      // couple on the arm (hand +f, shoulder −f on the torso)
      const f = this._tmp.crossVectors(tau, l).divideScalar(ll);
      this.f[a].add(f);
      this._applyTorsoForce(f.negate(), P);
      // the rope's balancing lateral force on the hand: −(τ × d)/|d|²
      this.f[a].addScaledVector(this._tmp.crossVectors(tau, d), -1 / dd);
    }
  }

  // Arms: rigid distance from each shoulder joint (a point fixed to the torso) to
  // its hand. The torso side is solved as a rigid body at the shoulder: generalized
  // inverse mass 1/M + (r×n)·I⁻¹(r×n), correction = translation + small rotation of
  // S, C, B, H. So a pull on one hand rolls / twists the torso about its COM.
  _solveArms() {
    const x = this.x, w = this.w, m = this.m;
    // torso COM + inverse inertia from the current positions
    const com = this._sc.set(0, 0, 0);
    let M = 0;
    for (const i of TORSO) { com.addScaledVector(x[i], m[i]); M += m[i]; }
    com.divideScalar(M);
    const Ii = this._inertia(TORSO, com, this._sI).invert();
    const r = this._r;
    const P = this._sp, n = this._sn, rn = this._sa, dth = this._tmp2;
    for (const con of this.armCons) {
      const [a, k, rest] = con;
      this.shoulder(k, P);
      n.subVectors(x[a], P);
      const len = n.length();
      if (len < 1e-9) continue;
      n.divideScalar(len);
      r.subVectors(P, com);
      rn.crossVectors(r, n);
      const wt = 1 / M + this._tmp.copy(rn).applyMatrix3(Ii).dot(rn);
      const lam = (len - rest) / (w[a] + wt); // hand moves −n·lam·w, torso point +n·lam·wt
      x[a].addScaledVector(n, -lam * w[a]);
      dth.copy(rn).applyMatrix3(Ii).multiplyScalar(lam); // small rotation
      for (const i of TORSO) {
        const xi = x[i];
        this._tmp.subVectors(xi, com);
        xi.addScaledVector(n, lam / M).add(this._tmp.crossVectors(dth, this._tmp));
      }
      com.addScaledVector(n, lam / M);
    }
  }

  // One-sided (rope) XPBD constraint between each rope's hand and its static pivot.
  // Compliance grows with the free length; damping is XPBD constraint damping (a
  // dashpot on the stretch rate, gamma = alpha * beta / h), and the total multiplier is
  // clamped to pulling only, so the rope never pushes.
  _solveRopes(h) {
    const p = this.p, x = this.x, d = this._tmp;
    for (let k = 0; k < 2; k++) {
      const r = this.ropes[k];
      if (!r) continue;
      const a = HANDS[k], ws = this.w[a];
      d.subVectors(x[a], Body.pivot(r));
      const len = d.length();
      const free = r.length - r.fixed;
      const Cc = len - free;
      if (Cc <= 0 || len < 1e-9) continue;
      const alpha = p.ropeCompliance + p.ropeComplianceLen * free;
      const alphaT = alpha / (h * h);
      const gamma = alpha * p.ropeDamping / h;
      const rate = (d.dot(this._tmp2.subVectors(x[a], this.prev[a]))) / len; // stretch this substep (m)
      let dl = (-Cc - alphaT * r.lambda - gamma * rate) / ((1 + gamma) * ws + alphaT);
      dl = Math.min(dl, -r.lambda); // λ ≤ 0: pull only
      r.lambda += dl;
      x[a].addScaledVector(d, (dl * ws) / len);
    }
  }

  _collide() {
    const x = this.x, boxes = this.world;
    for (let i = 0; i < N; i++) {
      const c = this.contacts[i];
      c.active = false; c.depth = 0;
      if (this.curl) continue; // curled: only the ball touches the world (_ballRoll)
      const p = x[i], r = this.radius[i];
      if (p.y < r) {
        c.active = true; c.depth = r - p.y; c.n.set(0, 1, 0);
        p.y = r;
      }
      const list = boxes.query(p.x, p.z);
      for (let k = 0; k < list.length; k++) {
        const b = list[k];
        const mn = b.min, mx = b.max;
        if (p.x <= mn.x - r || p.x >= mx.x + r || p.y <= mn.y - r || p.y >= mx.y + r ||
            p.z <= mn.z - r || p.z >= mx.z + r) continue;
        const dxn = p.x - (mn.x - r), dxp = mx.x + r - p.x;
        const dyn = p.y - (mn.y - r), dyp = mx.y + r - p.y;
        const dzn = p.z - (mn.z - r), dzp = mx.z + r - p.z;
        let d = dxn, ax = 0, sgn = -1;
        if (dxp < d) { d = dxp; ax = 0; sgn = 1; }
        if (dyn < d) { d = dyn; ax = 1; sgn = -1; }
        if (dyp < d) { d = dyp; ax = 1; sgn = 1; }
        if (dzn < d) { d = dzn; ax = 2; sgn = -1; }
        if (dzp < d) { d = dzp; ax = 2; sgn = 1; }
        if (ax === 0) p.x += sgn * d; else if (ax === 1) p.y += sgn * d; else p.z += sgn * d;
        if (d > c.depth || !c.active) {
          c.depth = Math.max(d, c.depth);
          c.n.set(ax === 0 ? sgn : 0, ax === 1 ? sgn : 0, ax === 2 ? sgn : 0);
        }
        c.active = true;
      }
      if (c.active) {
        // impact speed: how fast this part was moving into the surface
        const vin = -this.v[i].dot(c.n);
        if (i === F) this.hitFeet = Math.max(this.hitFeet, vin);
        else if (!isHand(i)) this.hitBody = Math.max(this.hitBody, vin);
        if (!isHand(i)) this.wing = false; // touching anything with the body stows the suit
        if (!isHand(i) && c.n.y > 0.6) { // on a floor/roof: how fast is it sliding?
          const vt = Math.sqrt(Math.max(0, this.v[i].lengthSq() - vin * vin));
          if (i === F) this.slideFeet = Math.max(this.slideFeet, vt);
          else this.slideBody = Math.max(this.slideBody, vt);
          this.chute = false; // landed: the canopy collapses
        }
      }
    }
  }

  // Curled: the body touches the world as one ball of radius ballRadius around
  // its COM. Rigid-body contact: no bounce, Coulomb friction at the contact
  // point (sliding → rolling), plus rolling resistance.
  _ballRoll(h) {
    const p = this.p, x = this.x, v = this.v, M = this.totalMass, R = p.ballRadius;
    this.bodyState();
    const com = this._bc;
    // deepest contact: ground plane or a box
    let depth = R - com.y;
    const n = this._cn.set(0, 1, 0), d = this._cf;
    for (const b of this.world.query(com.x, com.z)) {
      d.set(Math.max(b.min.x, Math.min(com.x, b.max.x)), Math.max(b.min.y, Math.min(com.y, b.max.y)), Math.max(b.min.z, Math.min(com.z, b.max.z)));
      d.subVectors(com, d);
      const dist = d.length();
      if (dist > 1e-6 && R - dist > depth) { depth = R - dist; n.copy(d).divideScalar(dist); }
    }
    this.ballTouch = depth > 0;
    if (depth <= 0) return;
    for (let i = 0; i < N; i++) x[i].addScaledVector(n, depth); // push the ball out (rigid shift)
    const Ii = this._bI, w = this._bw;
    const r = this._cr.copy(n).multiplyScalar(-R); // COM → contact point
    const tmp = this._cl, tmp2 = this._cF;
    const kOf = (dir) => 1 / M + dir.dot(tmp.crossVectors(r, dir).applyMatrix3(Ii).cross(r));
    const contactVel = (out) => out.crossVectors(w, r).add(this._bv);
    const apply = (J, atContact) => { // impulse J at the contact (or the COM)
      const dv = tmp2.copy(J).divideScalar(M);
      const dw = atContact ? this._ae.crossVectors(r, J).applyMatrix3(Ii) : this._ae.set(0, 0, 0);
      this._bv.add(dv); w.add(dw);
      for (let i = 0; i < N; i++) v[i].add(dv).add(tmp.subVectors(x[i], com).cross(dw).negate());
    };
    // normal: no bounce
    const vcp = contactVel(this._ah);
    const vn = vcp.dot(n);
    let Jn = 0;
    if (vn < 0) { Jn = -vn / kOf(n); apply(this._ad.copy(n).multiplyScalar(Jn), true); }
    Jn = Math.max(Jn, M * p.gravity * h * Math.max(0, n.y)); // resting support
    // friction at the contact point: remove slip, at most μ·Jn
    contactVel(vcp);
    const vt = vcp.addScaledVector(n, -vcp.dot(n));
    const slip = vt.length();
    if (slip > 1e-6) {
      const t = this._ad.copy(vt).divideScalar(slip);
      const Jt = Math.min(slip / kOf(t), p.friction * Jn);
      apply(t.multiplyScalar(-Jt), true);
    }
    // rolling resistance on the COM's tangential motion
    const vct = this._ah.copy(this._bv).addScaledVector(n, -this._bv.dot(n));
    const sp = vct.length();
    if (sp > 1e-6) apply(vct.multiplyScalar(-Math.min(p.rollResistance * Jn, M * sp) / sp), false);
  }

  // A crash (hard hit or fast slide) curls the body into a ball until it has
  // come to rest (or has been airborne/still for a moment).
  _crashCheck(h) {
    const p = this.p;
    if (!this.curl) {
      const sev = Math.max(this.hitBody - p.crashBody, this.hitFeet - p.crashFeet,
        this.slideBody - p.crashSlideBody, this.slideFeet - p.crashSlideFeet);
      if (sev >= 0) {
        this.crash = Math.max(this.crash, sev);
        this.curl = true; this.curlT = 0; this.curlAir = 0; this.ballTouch = true;
        for (const g of this.gripCons) g[2] = this.x[g[0]].distanceTo(this.x[F]); // grab from where the hands are
        this.wing = false; this.chute = false;
      }
      return;
    }
    const touching = !!this.ballTouch;
    const sp = this.v[H].length();
    if (touching && sp < 2) this.curlT += h; else if (touching) this.curlT = 0;
    this.curlAir = touching ? 0 : (this.curlAir || 0) + h; // thrown clear / swinging away
    if (this.curlT > 0.6 || this.curlAir > 1.2) { this.curl = false; this.curlAir = 0; }
  }

  // Parachute: canopy force at the harness (shoulders/chest), so the body hangs below it.
  _chuteAero(h) {
    const p = this.p, f = this.f, m = this.m, v = this.v;
    this.chuteT += h;
    const open = smoothstep(0, p.chuteOpenTime, this.chuteT);
    const vc = this._cv.set(0, 0, 0);
    for (let i = 0; i < N; i++) vc.addScaledVector(v[i], m[i]);
    vc.divideScalar(this.totalMass);
    const sp = vc.length();
    // toggles (L2 / R2 pull the left / right lines; the stick adds a little):
    // one side yaws + banks the canopy that way, both together are the brakes
    const tl = this.ctrl.toggleL, tr = this.ctrl.toggleR;
    const sx = Math.max(-1, Math.min(1, tr - tl + 0.3 * this.ctrl.stickX));
    const brake = Math.min(1, Math.min(tl, tr) + 0.3 * Math.max(0, -this.ctrl.stickY));
    const hd = this.chuteHeading, yaw = -sx * p.chuteTurn * DEG * h;
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    hd.set(hd.x * cy + hd.z * sy, 0, -hd.x * sy + hd.z * cy).normalize();
    this.chuteForce.set(0, 0, 0);
    if (sp < 0.3 || open <= 0) return;
    const tau = (p.chuteTrim - 14 * brake) * DEG;
    const nc = this._cn.copy(UP).multiplyScalar(Math.cos(tau)).addScaledVector(hd, Math.sin(tau));
    const right = this._cr.crossVectors(hd, UP);
    const bank = sx * 20 * DEG;
    nc.multiplyScalar(Math.cos(bank)).addScaledVector(right, Math.sin(bank));
    const vh = this._cf.copy(vc).divideScalar(sp);
    const q = 0.5 * p.airDensity * sp * sp;
    const sa = Math.max(-1, Math.min(1, -vh.dot(nc)));      // air hitting the canopy's underside
    const alpha = Math.asin(sa);
    const CL = p.chuteCL * (1 + 0.6 * brake) * Math.sin(2 * alpha);
    const CD = p.chuteCD0 + 0.25 * brake + 0.1 * Math.abs(tr - tl) + sa * sa;
    const lift = this._cl.copy(nc).addScaledVector(vh, -nc.dot(vh));
    const ll = lift.length();
    if (ll > 1e-6) lift.divideScalar(ll); else lift.set(0, 0, 0);
    const F = this._cF.copy(lift).multiplyScalar(q * p.chuteArea * open * CL).addScaledVector(vh, -q * p.chuteArea * open * CD);
    this.chuteForce.copy(F);
    f[S].addScaledVector(F, 0.6); f[C].addScaledVector(F, 0.2); f[B].addScaledVector(F, 0.2);
  }

  // Whole-body state (all particles): COM _bc, velocity _bv, angular momentum _bL,
  // inertia _bIm, its inverse _bI and angular velocity _bw. Also read by the planner.
  bodyState() {
    const x = this.x, v = this.v, m = this.m;
    const com = this._bc.set(0, 0, 0), vcom = this._bv.set(0, 0, 0);
    for (let i = 0; i < N; i++) { com.addScaledVector(x[i], m[i]); vcom.addScaledVector(v[i], m[i]); }
    com.divideScalar(this.totalMass); vcom.divideScalar(this.totalMass);
    this._bI.copy(this._inertia(ALL, com, this._bIm)).invert();
    this._bw.copy(this._angMom(ALL, com, vcom, this._bL)).applyMatrix3(this._bI); // omega
  }

  // Wingsuit aerodynamics: lift + drag at the COM, plus the pilot's steering torque.
  _wingAero() {
    const p = this.p, x = this.x, f = this.f, m = this.m;
    this.bodyState();
    const vc = this._bv, sp = vc.length();
    if (sp < 0.5) return;
    const vh = this._av.copy(vc).divideScalar(sp);
    const head = this._au.subVectors(x[S], x[H]).normalize();
    const belly = this._an.subVectors(x[C], x[B]);
    belly.addScaledVector(head, -belly.dot(head)).normalize();
    const q = 0.5 * p.airDensity * sp * sp;
    // angle of attack: air hitting the belly is positive
    const sa = Math.max(-1, Math.min(1, vh.dot(belly)));
    const alpha = Math.asin(sa);
    const CL = p.wingCL * Math.sin(2 * alpha);
    const CD = p.wingCD0 + sa * sa;
    const lift = this._al.copy(belly).negate().addScaledVector(vh, sa); // -belly, perpendicular to v
    const ll = lift.length();
    if (ll > 1e-6) lift.divideScalar(ll); else lift.set(0, 0, 0);
    const Fx = this._ar.copy(lift).multiplyScalar(q * p.wingArea * CL).addScaledVector(vh, -q * p.wingArea * CD);
    for (let i = 0; i < N; i++) f[i].addScaledVector(Fx, m[i] / this.totalMass);

    // pilot: wanted attitude = flight path + angle of attack, banked by the stick
    const u = this._ah.copy(UP).addScaledVector(vh, -vh.dot(UP));
    if (u.lengthSq() < 0.01) u.copy(head).addScaledVector(vh, -vh.dot(head)); // falling straight down
    if (u.lengthSq() < 1e-6) return;
    u.normalize();
    const right = this._ad.crossVectors(vh, u);
    const bank = this.ctrl.stickX * p.wingBank * DEG;
    u.multiplyScalar(Math.cos(bank)).addScaledVector(right, Math.sin(bank));
    const sy = this.ctrl.stickY;
    const aT = (p.wingAoA + (sy > 0 ? -sy * (p.wingAoA - 3) : -sy * (35 - p.wingAoA))) * DEG;
    const ca = Math.cos(aT), sn = Math.sin(aT);
    const hD = this._ae.copy(vh).multiplyScalar(ca).addScaledVector(u, sn);        // head wanted
    const nD = right.copy(vh).multiplyScalar(sn).addScaledVector(u, -ca);           // belly wanted
    const err = this._tmp.crossVectors(head, hD).add(this._tmp2.crossVectors(belly, nD)).multiplyScalar(0.5);
    const tau = this._tau.copy(err).multiplyScalar(160).addScaledVector(this._bw, -50);
    const tmax = p.wingAuthority * q, tm = tau.length();
    if (tm > tmax) tau.multiplyScalar(tmax / tm);
    // apply as a pure torque on the whole body: f_i = m_i (I⁻¹τ × r_i)
    const al = this._alpha.copy(tau).applyMatrix3(this._bI), r = this._r, fi = this._tmp2;
    for (let i = 0; i < N; i++) {
      r.subVectors(x[i], this._bc);
      fi.crossVectors(al, r).multiplyScalar(m[i]);
      f[i].add(fi);
    }
  }

  // Horizontal COM velocity → out.
  _comVelH(out) {
    out.set(0, 0, 0);
    for (let i = 0; i < N; i++) out.addScaledVector(this.v[i], this.m[i]);
    return out.divideScalar(this.totalMass).setY(0);
  }

  // Touchdown after a real flight. A hard one (≥ hardLanding) becomes a roll
  // when you're moving (keeps the speed) or a heavy landing when you're not
  // (the legs soak it up: no running or jumping for a moment).
  _touchdown(impact) {
    const p = this.p, vh = this._comVelH(this._cv);
    this.lands++;
    this.landImpact = impact;
    this.catchT = 0.5;
    this.landSpeed = vh.length();
    if (this.curl || impact < p.hardLanding) return;
    const mv = this.ctrl.move;
    if (this.landSpeed > 3 || mv.lengthSq() > 0.09) {
      this.rollT = p.rollTime;
      this.rolls++;
      if (this.landSpeed > 1) this.rollDir.copy(vh).normalize();
      else this.rollDir.set(mv.x, 0, mv.z).normalize();
    } else {
      const over = (impact - p.hardLanding) / Math.max(1, p.crashFeet - p.hardLanding);
      this.stunT = p.landStun * (1 + 1.5 * Math.min(1, over));
    }
  }

  // The velocity the feet drive toward: the stick's run velocity, reached at
  // groundAccel (speeding up) or groundDecel (braking / turning). In the air it
  // just follows the body, so a landing carries its speed into the run and
  // brakes from there. A roll keeps its speed; a heavy landing can barely move.
  _runTarget(h) {
    const p = this.p, rv = this.runVel;
    if (!this.groundContact) { this._comVelH(rv); return; }
    const want = this._tgt.copy(this.ctrl.move).setY(0)
      .multiplyScalar((this.ctrl.sprint ? p.sprintSpeed : p.runSpeed) * this.standFactor);
    let rate;
    if (this.rollT > 0) { want.copy(rv); rate = 0; }
    else {
      if (this.stunT > 0) want.multiplyScalar(0.15);
      rate = want.dot(rv) >= rv.lengthSq() - 1e-6 ? p.groundAccel : p.groundDecel;
    }
    const dv = want.sub(rv);
    clampLen(dv, rate * h);
    rv.add(dv);
  }

  // Coulomb friction at the velocity level. The feet pursue the run velocity,
  // but only as hard as friction allows (|dv_t| <= mu * dv_n).
  _friction(h) {
    const p = this.p, v = this.v;
    const cf = this.contacts[F];
    const was = this.groundContact, flight = this.airTime;
    this.groundContact = cf.active && cf.n.y > 0.6;
    if (this.groundContact && !was && flight > 0.15) this._touchdown(Math.max(this.hitFeet, this._fall || 0));
    if (this.groundContact) { this.coyote = 0.12; this.airTime = 0; } else { this.coyote -= h; this.airTime += h; }
    this._fall = Math.max(0, -this.v[H].y);
    this._runTarget(h);
    const standGrip = smoothstep(0, 0.5, this.standFactor);

    for (let i = 0; i < N; i++) {
      const c = this.contacts[i];
      if (!c.active) continue;
      const n = c.n, vi = v[i];
      let vn = vi.dot(n);
      if (vn < 0) { vi.addScaledVector(n, -vn); vn = 0; }
      if (this.curl) { vi.copy(n).multiplyScalar(vn).add(this._vt.copy(vi).addScaledVector(n, -vn)); continue; } // the ball does the friction
      const tgt = this._tgt.set(0, 0, 0);
      if (i === F && this.groundContact) {
        tgt.copy(this.runVel).multiplyScalar(standGrip);
        tgt.addScaledVector(n, -tgt.dot(n));
      }
      const vt = this._vt.copy(vi).addScaledVector(n, -vn).sub(tgt);
      const mag = vt.length();
      const maxD = p.friction * c.depth / h;
      if (mag <= maxD) vt.set(0, 0, 0); else vt.multiplyScalar(1 - maxD / mag);
      vi.copy(n).multiplyScalar(vn).add(vt).add(tgt);
    }
  }

  // ----------------------------------------------------------------- stats
  stats(out = {}) {
    const x = this.x, v = this.v, m = this.m, g = this.p.gravity;
    const com = out.com || (out.com = V());
    const vel = out.vel || (out.vel = V());
    const P = out.P || (out.P = V());
    const L = out.L || (out.L = V());
    com.set(0, 0, 0); vel.set(0, 0, 0);
    let ke = 0, pe = 0;
    for (let i = 0; i < N; i++) {
      com.addScaledVector(x[i], m[i]);
      vel.addScaledVector(v[i], m[i]);
      ke += 0.5 * m[i] * v[i].lengthSq();
      pe += m[i] * g * x[i].y;
    }
    P.copy(vel);
    com.divideScalar(this.totalMass);
    vel.divideScalar(this.totalMass);
    L.set(0, 0, 0);
    const r = this._r, t = this._tmp2;
    for (let i = 0; i < N; i++) {
      r.subVectors(x[i], com);
      t.crossVectors(r, v[i]).multiplyScalar(m[i]);
      L.add(t);
    }
    out.ke = ke; out.pe = pe; out.energy = ke + pe;
    out.speed = vel.length();
    return out;
  }
}

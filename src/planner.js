// Pose planner: picks the body shape an acrobat would hold for the current trajectory.
//
// Runs once per physics frame (Body.step calls planner.update before the substeps) and
// writes body.plan. The physics muscles (hip, shoulders, knees via the leg length,
// elbows via the arm length) drive toward the plan — internal torques / internal
// constraints only, so the planner can change the body's shape (and through it the
// spin rate, the swing) but never the momentum. The animation (AirPoser + Ragdoll)
// reads the same plan so what you see is what the physics is doing.
//
// CONTRACT (other modules rely on exactly these fields; keep them, add freely):
//
// body.plan = {
//   shape:   string   one of SHAPES below
//   k:       0..1     how committed the body is to `shape` (ramps up after a switch;
//                     consumers blend their default behaviour → the plan by k)
//   hipFlex: rad      legs relative to the torso line: + = legs forward (pike/tuck),
//                     − = legs back (arch)
//   hipSide: rad      legs swung toward the body's left (+) / right (−)
//   knee:    0..1     0 = straight legs, 1 = deepest tuck (physics: hip–feet length
//                     from legLen down to its curl minimum; anim: knee bend)
//   spine:   rad      + = hollow / rounded forward, − = arched back (anim only)
//   arms:    [left, right], each { dir: Vector3, w: 0..1 }: wanted arm direction
//                     from that shoulder in the TORSO FRAME (x = side = up × fwd = the
//                     body's LEFT, y = up (hips → shoulders), z = fwd (chest)); w = how
//                     much the plan wants it (0 = leave the default). Ignored for an
//                     arm holding a rope (the rope sets it).
//   tone:    { legs, arms, spine, head } 0..1   ragdoll muscle tone for this shape
//   stiff:   ≥ 1      physics shoulder/hip stiffness & damping multiplier while
//                     holding the shape (a held shape is a braced body)
//   pull:    0..1     (added) rope only: elbows bent, a pull-up on the rope (physics:
//                     shoulder→hand length shortened by up to pullFrac; anim: elbow bend).
//                     0 = arms straight.
//   lean:    Vector3  (added) rope only, world, horizontal, |·| = rad: how far the body
//                     line (hands → feet) is tilted away from the felt-force line, toward
//                     this direction. 0 = hang in line with the pull (the braced default;
//                     the planner currently always leaves it 0, physics honours it).
//   catch:   0..1     (added) rope only: the rope is slack and about to go taut (a drop
//                     onto it, a fresh attach while falling). Physics: roped arms aim
//                     along the rope ahead of the pull (instead of the braced overhead
//                     hold), elbows pre-bent (pull) so they can give under the jerk.
//   pred: {           what the planner saw (for consumers and the debug HUD)
//     phase:  string  'ground' | 'rope' | 'flight' | 'fall' | 'wing' | 'chute' | 'curl'
//     tLand:  s       predicted time to the next contact (Infinity if none in horizon)
//     land:   Vector3 predicted contact point (valid if tLand finite)
//     landN:  Vector3 surface normal there
//     spin:   rad/s   body angular velocity about its own side axis (+ = forward flip)
//     felt:   Vector3 specific force (accel − gravity), world, m/s²: the "down" an
//                     acrobat feels is −felt (rope pull through the hands on a swing;
//                     ~0 in free flight)
//     swing:  -1..1   rope swing phase: sign = moving toward the chest side (+) or
//                     the back side (−), magnitude = how far up the arc
//     intent: Vector3 world, horizontal, |·| ≤ 1: the left stick (body.ctrl.move) —
//                     where the player WANTS momentum to go
//     pump:   -1..1   what the plan is doing about it: + = adding energy toward
//                     intent, − = braking, 0 = just holding a stable shape
//     amp:    rad     (added) rope: current swing amplitude (energy-based)
//     slack:  m       (added) rope: smallest slack of the held ropes (> 0 = slack)
//     tTaut:  s       (added) rope: time until a slack rope goes taut (Infinity if not closing)
//     tuck:   0..1    (added) flight: the tuck amount the spin controller wants
//                     (0 = open/layout, 1 = full tuck)
//     rot:    rad     (added) flight: body-line rotation still needed (about the side
//                     axis, in the spin's direction) to arrive feet-first
//   }
// }
//
// PLAYER CONTROL IS INDIRECT. In the air and on a rope the left stick no longer bends
// the hips directly: it is a suggestion of where the momentum should go, and the
// planner times its shapes to get there (pump a swing in the stick's direction by
// piking / extending at the right phase, steer the swing plane, brake against it,
// in flight arrange the body to land feet-first carrying momentum toward the stick).
// No stick = hold the most stable shape for the trajectory (no energy added).
// On the ground the stick still means "run there" (Body handles that, not the plan).
//
// How the rope pumping works (all internal): parametric, twice per swing. Pull up +
// pike + knees up from just before the bottom until near the end of the rise (the COM
// goes up where the rope pulls hardest), straighten on the way back (it comes down
// where the rope pulls least). Each half swing gains ~3·Δh/L of its energy (Δh ≈ 0.4 m
// of COM travel, L = pivot → COM), so short ropes pump fast and long ones slowly; a
// swing at exact rest can't be pumped (there is nothing to time against).
// Hanging from a grip the COM stays close to the rope line (the grip is nearly a free
// pivot: its moment is small), so leaning or kicking at the swing frequency does essentially nothing — that
// was tried and measured; the parametric pump is the mechanism that works, as on a real
// rope. Braking (stick pressed against the motion, latched while held) is the same
// pump a quarter swing late (up at the ends, down through the bottom). Stick across the
// swing: the current swing is braked (the plane itself can't be turned from a point grip).
//
// How the flight works: angular momentum about the COM is fixed in the air, so the spin
// rate is L / I. The planner predicts the landing (time + surface), computes how far the
// body line still has to turn to arrive feet-first, and solves for the tuck amount whose
// inertia makes that rotation happen by tLand (re-solved every frame: closed loop).
// In the last landT seconds it opens to 'land' (legs toward the surface, knees soft).
//
// SHAPES
export const SHAPES = ['ground', 'hang', 'hollow', 'arch', 'pike', 'tuck', 'layout', 'land', 'skydive', 'wing', 'chute', 'curl'];

import * as THREE from 'three';

// particle indices (same as physics.js; not imported to keep the module graph acyclic)
const H = 3, F = 4, HANDS = [5, 6];
const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const smoothstep = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const lerp = (a, b, t) => a + (b - a) * t;
const pivotOf = (r) => (r.wraps.length ? r.wraps[r.wraps.length - 1].p : r.anchor);

// Tuning (seconds, radians, metres)
export const PLAN = {
  minHold: 0.25,     // s a shape label is kept at least (commitment)
  kRamp: 0.3,        // s for k to go 0 → 1
  smooth: 0.05,      // s low-pass on the numeric targets
  stickDead: 0.15,   // |stick| below this = no intent
  // rope
  hangFlex: 0.1,     // rad, legs slightly forward: a hollow hang
  braceStiff: 1.6,   // plan.stiff while holding a shape on a rope
  pumpPike: 0.9,     // rad, peak leg raise through the bottom (parametric pump)
  pumpPull: 1.0,     // peak pull-up through the bottom (0..1)
  slackMin: 0.05,    // m of slack that counts as a slack rope
  catchHold: 0.5,    // s the catch shape is held after the rope goes taut
  catchPull: 0.5,    // elbows pre-bent before a catch (they give under the jerk)
  pumpKnee: 0.5,     // knees drawn up with it
  pumpOn: 0.3,       // |swing| (descending) where the pull-up starts: just before the bottom
  pumpOff: 0.85,     // |swing| (rising) where it lets go: near the end of the arc
  // flight
  horizon: 2.0,      // s, landing prediction horizon
  predDt: 1 / 30,    // s, prediction step
  feetClear: 1.05,   // m, feet below the COM (feet-first) for floors
  landT: 0.25,       // s before contact: open to 'land'
  landLean: 0.25,    // how far the landing attitude leans toward the stick (×|stick|)
  tuckHip: 1.9,      // rad, hip flexion in a full tuck
  tuckReach: 0.6,   // share of a commanded tuck the planner counts on getting
  formT: 0.2,        // s a new flight shape takes to form (muscles + leg length rate)
  flightStiff: 1.4,  // plan.stiff in a held flight shape
  skydiveV: 10,      // m/s fall speed with no landing in sight → skydive
};

const TONE = {
  ground: [0.6, 0.5, 0.6, 0.6], hang: [0.8, 0.9, 0.8, 0.7], hollow: [0.8, 0.9, 0.8, 0.7],
  arch: [0.8, 0.9, 0.8, 0.7], pike: [0.85, 0.9, 0.8, 0.7], tuck: [0.85, 0.9, 0.8, 0.7],
  layout: [0.8, 0.85, 0.8, 0.7], land: [0.8, 0.8, 0.8, 0.7], skydive: [0.7, 0.7, 0.7, 0.6],
  wing: [0.8, 0.8, 0.8, 0.6], chute: [0.5, 0.6, 0.5, 0.5], curl: [0.9, 0.9, 0.9, 0.8],
};

const V = () => new THREE.Vector3();
const AIR = { rope: true, flight: true, fall: true }; // phases the plan drives
// flight arm direction (torso frame y, z) at tuck amount s: overhead (layout) → on the shins
// (tuck); and for the landing. Shared by the commanded shape and its inertia model.
const armY = (s) => lerp(1, -0.55, s), armZ = (s) => lerp(0.1, 0.83, s);
const LAND_ARM_Y = 0.25, LAND_ARM_Z = 0.97;
const tuckKnee = (s) => smoothstep(0.3, 1, s);

export class PosePlanner {
  constructor() {
    this.plan = {
      shape: 'ground', k: 0,
      hipFlex: 0, hipSide: 0, knee: 0, spine: 0,
      arms: [{ dir: new THREE.Vector3(0, -1, 0), w: 0 }, { dir: new THREE.Vector3(0, -1, 0), w: 0 }],
      tone: { legs: 0.5, arms: 0.5, spine: 0.5, head: 0.5 },
      stiff: 1,
      pull: 0,
      lean: V(),
      catch: 0,
      pred: {
        phase: 'ground', tLand: Infinity, land: V(), landN: new THREE.Vector3(0, 1, 0),
        spin: 0, felt: V(), swing: 0, intent: V(), pump: 0, amp: 0, tuck: 0, rot: 0, slack: 0, tTaut: Infinity,
      },
    };
    // wanted values this frame (before commitment / smoothing)
    this.want = {
      shape: 'ground', hipFlex: 0, hipSide: 0, knee: 0, spine: 0, stiff: 1, pull: 0, catch: 0,
      lean: V(), arms: [{ dir: V(), w: 0 }, { dir: V(), w: 0 }],
    };
    // kinematics (copied from the body each frame)
    this.com = V(); this.vcom = V(); this.L = V(); this.omega = V();
    this.I = new THREE.Matrix3();
    this.down = V(); this.up = V(); this.fwd = V(); this.right = V();
    this._a = V(); this._b = V(); this._c = V(); this._d = V(); this._e = V();
    this._latch = V();
    this.reset();
  }

  reset() {
    const pl = this.plan;
    pl.shape = 'ground'; pl.k = 0; pl.hipFlex = 0; pl.hipSide = 0; pl.knee = 0; pl.spine = 0;
    pl.stiff = 1; pl.pull = 0; pl.lean.set(0, 0, 0); pl.catch = 0;
    this.catchT = 0; this.slackT = 0; // s left of holding the catch shape after a slack rope went taut
    for (const a of pl.arms) a.w = 0;
    pl.pred.phase = 'ground'; pl.pred.tLand = Infinity; pl.pred.pump = 0; pl.pred.swing = 0;
    this.held = 0;
    this.pumpMode = 0;   // rope: +1 pump, −1 brake, 0 none (latched while the stick is held)
    this.landLatch = false;
  }

  // body: physics Body (reads x, v, m, ropes, flags, world), dt: frame time (s)
  update(body, dt) {
    const pl = this.plan, pred = pl.pred, w = this.want;
    if (!(dt > 0)) return pl;
    this._kinematics(body);

    // intent: the stick, horizontal, |·| ≤ 1
    const mv = body.ctrl.move;
    pred.intent.set(mv.x, 0, mv.z);
    if (pred.intent.lengthSq() > 1) pred.intent.normalize();

    // felt specific force: rope tension through the hands / mass (≈ 0 in free flight)
    pred.felt.set(0, 0, 0);
    for (let k = 0; k < 2; k++) {
      const r = body.ropes[k];
      if (!r) continue;
      const d = this._a.subVectors(pivotOf(r), body.x[HANDS[k]]);
      const l = d.length();
      if (l > 1e-6) pred.felt.addScaledVector(d, r.tension / (l * body.totalMass));
    }

    // spin about the side axis (+ = forward flip: up rotates toward the chest)
    pred.spin = this.omega.dot(this.right);

    // phase
    const prevPhase = pred.phase;
    let phase;
    if (body.curl) phase = 'curl';
    else if (body.wing) phase = 'wing';
    else if (body.chute) phase = 'chute';
    else if (body.anyRope) phase = 'rope';
    else if (body.groundContact || body.airTime < 0.15) phase = 'ground';
    else phase = 'flight';

    if (phase === 'flight') this._predictLanding(body);
    else { pred.tLand = Infinity; pred.landN.set(0, 1, 0); }
    if (phase === 'flight' && !Number.isFinite(pred.tLand) && this.vcom.y < -PLAN.skydiveV) phase = 'fall';
    if (phase !== 'flight') this.landLatch = false;
    if (phase !== 'rope') { this.pumpMode = 0; pred.swing = 0; pred.amp = 0; }
    pred.phase = phase;
    pred.pump = 0; pred.tuck = 0; pred.rot = 0;

    // defaults: neutral shape, arms left to the physics defaults
    w.hipFlex = 0; w.hipSide = 0; w.knee = 0; w.spine = 0; w.stiff = 1; w.pull = 0; w.lean.set(0, 0, 0); w.catch = 0;
    w.arms[0].w = 0; w.arms[1].w = 0;
    w.shape = phase === 'wing' || phase === 'chute' || phase === 'curl' ? phase : 'ground';

    if (phase === 'rope') this._rope(body, dt);
    else if (phase === 'flight') this._flight(body);
    else if (phase === 'fall') this._fall();

    // ---- commitment: a new phase switches the label at once; within a phase a new
    // shape label must wait minHold. k restarts from 0 only when entering the air /
    // rope from a pass-through mode (ground, wing, chute, curl); between air shapes it
    // stays high and the numeric fields blend instead (so the drawn body never eases
    // back toward the old default pose mid-air).
    this.held += dt;
    if (phase !== prevPhase) {
      pl.shape = w.shape; this.held = 0;
      if (!AIR[prevPhase] && AIR[phase]) pl.k = 0;
    } else if (w.shape !== pl.shape && this.held >= PLAN.minHold) {
      pl.shape = w.shape; this.held = 0;
    }
    pl.k = Math.min(1, pl.k + dt / PLAN.kRamp);

    // ---- numeric targets, low-passed (the muscles see a smooth command)
    const a = 1 - Math.exp(-dt / PLAN.smooth);
    pl.hipFlex += (w.hipFlex - pl.hipFlex) * a;
    pl.hipSide += (w.hipSide - pl.hipSide) * a;
    pl.knee += (w.knee - pl.knee) * a;
    pl.spine += (w.spine - pl.spine) * a;
    pl.stiff += (w.stiff - pl.stiff) * a;
    pl.pull += (w.pull - pl.pull) * a;
    pl.catch += (w.catch - pl.catch) * Math.min(1, 2 * a);
    pl.lean.lerp(w.lean, a);
    for (let i = 0; i < 2; i++) {
      const pa = pl.arms[i], wa = w.arms[i];
      if (wa.w > 0) {
        if (pa.w < 1e-3) pa.dir.copy(wa.dir);
        else pa.dir.lerp(wa.dir, a).normalize();
      }
      pa.w += (wa.w - pa.w) * a;
    }
    const t = TONE[pl.shape] || TONE.ground;
    pl.tone.legs = t[0]; pl.tone.arms = t[1]; pl.tone.spine = t[2]; pl.tone.head = t[3];
    return pl;
  }

  // ------------------------------------------------------------------ kinematics
  // Whole-body COM, velocity, angular momentum about the COM, inertia, angular
  // velocity (Body.bodyState), and the torso frame (down = shoulders → hips, fwd =
  // chest, right = up × fwd = the body's left).
  _kinematics(body) {
    body.bodyState();
    this.com.copy(body._bc); this.vcom.copy(body._bv); this.L.copy(body._bL);
    this.I.copy(body._bIm); this.omega.copy(body._bw);
    body.frame(this.down, this.fwd, this.right);
    this.up.copy(this.down).negate();
  }

  // ------------------------------------------------------------------ rope
  _rope(body, dt) {
    const pl = this.plan, pred = pl.pred, w = this.want, p = body.p, g = p.gravity;
    // effective pivot: tension-weighted pivots (one rope: its pivot)
    const Pe = this._c.set(0, 0, 0);
    let wsum = 0;
    for (let k = 0; k < 2; k++) {
      const r = body.ropes[k];
      if (!r) continue;
      const wk = r.tension + 1;
      Pe.addScaledVector(pivotOf(r), wk); wsum += wk;
    }
    Pe.divideScalar(wsum);
    const disp = this._d.subVectors(this.com, Pe);          // pivot → COM
    const Lr = Math.max(0.5, disp.length());
    const dh = this._e.set(disp.x, 0, disp.z);              // horizontal displacement
    const theta = Math.atan2(dh.length(), Math.max(1e-6, -disp.y));
    const vc = this.vcom;
    const vh = Math.hypot(vc.x, vc.z);
    // swing amplitude from energy: cos θmax = cos θ − v⊥² / (2 g L)
    const vr = vc.dot(disp) / Lr;
    const vt2 = Math.max(0, vc.lengthSq() - vr * vr);
    const cmax = clamp(Math.cos(theta) - vt2 / (2 * g * Lr), -1, 1);
    const amp = Math.acos(cmax);
    pred.amp = amp;
    const s = amp > 0.03 ? clamp(theta / amp, 0, 1) : 0;    // how far up the arc
    const fh = Math.hypot(this.fwd.x, this.fwd.z);
    const towardChest = fh > 1e-3 ? (vc.x * this.fwd.x + vc.z * this.fwd.z) / fh : 0;
    pred.swing = (towardChest >= 0 ? 1 : -1) * s;
    const descending = dh.x * vc.x + dh.z * vc.z < 0;

    w.stiff = PLAN.braceStiff;
    w.knee = 0;
    w.spine = 0.1;

    // slack rope about to go taut (or just caught): brace for the jerk — straight hollow
    // body in line with the rope, arms aimed along it, elbows pre-bent to give
    let slack = Infinity, tTaut = Infinity;
    for (let k = 0; k < 2; k++) {
      const r = body.ropes[k];
      if (!r) continue;
      const hd = body.x[HANDS[k]], d = this._a.subVectors(hd, pivotOf(r));
      const dist = Math.max(1e-6, d.length());
      const sl = r.length - r.fixed - dist;
      slack = Math.min(slack, sl);
      const vr = body.v[HANDS[k]].dot(d) / dist; // > 0: moving away from the pivot
      if (sl > 0 && vr > 0.05) tTaut = Math.min(tTaut, sl / vr);
    }
    pred.slack = slack; pred.tTaut = tTaut;
    // a real slack rope (not the momentary dip of a pull-up): slack for a while, or a lot
    this.slackT = slack > PLAN.slackMin ? (this.slackT || 0) + dt : 0;
    const slackRope = this.slackT > 0.12 || slack > 0.3;
    if (slackRope) this.catchT = PLAN.catchHold;
    else this.catchT = Math.max(0, this.catchT - dt);
    if (slackRope || this.catchT > 0) {
      this.pumpMode = 0;
      w.shape = 'hollow';
      w.hipFlex = PLAN.hangFlex; w.knee = 0.1;
      w.catch = slackRope ? 1 : 0;
      w.pull = slackRope && tTaut < 0.6 ? PLAN.catchPull : 0;
      return;
    }
    const it = pred.intent, im = it.length();
    if (im < PLAN.stickDead) { // no stick: braced hollow hang in line with the pull
      this.pumpMode = 0;
      w.shape = 'hang';
      w.hipFlex = PLAN.hangFlex;
      return;
    }
    const ix = it.x / im, iz = it.z / im;
    // latch pump / brake when the stick is pressed (or swung > 60° to a new direction):
    // pressed against the current motion = brake, otherwise pump
    if (this.pumpMode === 0 || ix * this._latch.x + iz * this._latch.z < 0.5) {
      this.pumpMode = vh > 1 && (vc.x * ix + vc.z * iz) / vh < -0.3 ? -1 : 1;
      this._latch.set(ix, 0, iz);
    }
    const mode = this.pumpMode;
    const gain = smoothstep(PLAN.stickDead, 0.6, im);
    // velocity along the stick axis
    const va = vc.x * ix + vc.z * iz;
    // parametric: how aligned the swing is with the stick (−1 across … +1 along)
    const al = vh > 0.3 ? Math.abs(va) / vh : 1;
    const gp = mode * (2 * al * al - 1);
    // pumping: up (pulled in, legs raised) from just before the bottom until near the
    // end of the rise, down (long) on the way back: the COM goes up where the rope pulls
    // hardest and down where it pulls least. Braking: the same thing a quarter swing late.
    const bottom = descending ? smoothstep(PLAN.pumpOn + 0.1, PLAN.pumpOn - 0.1, s) : 1 - smoothstep(PLAN.pumpOff - 0.07, PLAN.pumpOff + 0.07, s);
    const act = gain * (gp >= 0 ? gp * bottom : -gp * (1 - bottom));
    w.pull = PLAN.pumpPull * act;
    w.hipFlex = PLAN.hangFlex + PLAN.pumpPike * act;
    w.knee = PLAN.pumpKnee * act;
    w.spine = 0.1 + 0.2 * act;
    pred.pump = gain * clamp(mode * (al > 0.7 ? 1 : 2 * al * al - 1), -1, 1);
    w.shape = act > 0.3 ? 'pike' : 'hollow';
  }

  // ------------------------------------------------------------------ flight
  // Body line "up": the torso, pulled toward the legs' line when piked/tucked (when
  // the body opens, torso and legs meet roughly there).
  _bodyUp(body, out) {
    const x = body.x;
    const legsUp = this._b.subVectors(x[H], x[F]).normalize();
    return out.copy(this.up).addScaledVector(legsUp, 0.5).normalize();
  }

  // Inertia about the side axis of the body in tuck amount s (0 = layout, arms
  // overhead … 1 = full tuck, hands on the shins). Same masses/geometry as physics.
  _shapeI(p, s, landing = false) {
    const hip = landing ? 0.2 : PLAN.tuckHip * s;
    const knee = landing ? 0.2 : tuckKnee(s);
    const ay = landing ? LAND_ARM_Y : armY(s), az = landing ? LAND_ARM_Z : armZ(s);
    const al = Math.hypot(ay, az);
    const m = [p.mShoulders, p.mChest, p.mBack, p.mHips, p.mFeet, p.mHands];
    const ll = p.legLen * (1 - 0.5 * knee);
    const sy = p.torsoLen - 0.04;
    // (y, z) in the torso frame, hips at the origin
    const pts = [[p.torsoLen, 0], [p.torsoLen / 2, p.chestDepth], [p.torsoLen / 2, -p.chestDepth], [0, 0],
      [-ll * Math.cos(hip), ll * Math.sin(hip)], [sy + p.armLen * ay / al, p.armLen * az / al]];
    let M = 0, cy = 0, cz = 0;
    for (let i = 0; i < 6; i++) { M += m[i]; cy += m[i] * pts[i][0]; cz += m[i] * pts[i][1]; }
    cy /= M; cz /= M;
    let I = 0;
    for (let i = 0; i < 6; i++) I += m[i] * ((pts[i][0] - cy) ** 2 + (pts[i][1] - cz) ** 2);
    return I + 1.5; // + the parts' own (spread) inertia, roughly
  }

  _flight(body) {
    const pl = this.plan, pred = pl.pred, w = this.want, p = body.p;
    const tL = pred.tLand;
    w.stiff = PLAN.flightStiff;
    const it = pred.intent;
    if (!Number.isFinite(tL)) { // no landing in sight: hold a stable open shape
      w.shape = Math.abs(pred.spin) > 2 ? 'layout' : 'hollow';
      if (w.shape === 'layout') this._setArms(0, 1, 0.1, 1);
      w.hipFlex = w.shape === 'hollow' ? 0.1 : 0;
      w.spine = w.shape === 'hollow' ? 0.1 : 0;
      return;
    }
    // where the body line should point at touchdown: along the surface normal, leaning
    // a little toward the stick (feet land behind the COM → the run carries on)
    const tgt = this._c.copy(pred.landN).addScaledVector(it, PLAN.landLean);
    tgt.normalize();
    if (this.landLatch || tL < PLAN.landT) {
      this.landLatch = true;
      w.shape = 'land';
      // legs reach toward the contact (expressed in the torso frame), knees soft
      const l = this._d.copy(tgt).negate();
      const ld = l.dot(this.down);
      w.hipFlex = 0.15 + clamp(Math.atan2(l.dot(this.fwd), Math.max(0.2, ld)), -0.5, 0.6);
      w.hipSide = clamp(Math.atan2(l.dot(this.right), Math.max(0.2, ld)), -0.4, 0.4);
      w.knee = 0.2;
      w.spine = 0.1;
      this._setArms(0, LAND_ARM_Y, LAND_ARM_Z, 1);
      return;
    }
    // spin control: how far the body line still has to turn (about the side axis)
    const right = this.right;
    const b = this._bodyUp(body, this._d);
    const tp = this._e.copy(tgt).addScaledVector(right, -tgt.dot(right));
    const bp = this._a.copy(b).addScaledVector(right, -b.dot(right));
    const psi = tp.lengthSq() > 1e-6 && bp.lengthSq() > 1e-6
      ? Math.atan2(this._b.crossVectors(bp, tp).dot(right), bp.dot(tp)) : 0;
    const Ls = this._b.copy(this.L).dot(right);            // angular momentum about the side axis
    // the model's inertias, calibrated by the measured inertia of the current pose
    // (ratio to the model at the current tuck amount, read from the hip angle)
    const Imeas = this._b.copy(right).applyMatrix3(this.I).dot(right);
    const legs = this._e.subVectors(body.x[F], body.x[H]).normalize();
    const hipNow = Math.atan2(legs.dot(this.fwd), legs.dot(this.down));
    const sNow = clamp(hipNow / PLAN.tuckHip, 0, 1);
    const cal = Imeas / this._shapeI(p, sNow);
    const T2 = Math.min(tL, PLAN.landT), T1 = Math.max(0, tL - T2 - PLAN.formT), T0 = tL - T2 - T1;
    const Iland = this._shapeI(p, 0, true) * cal;
    // T0: the shape is still forming (≈ current inertia), T1: the held shape, T2: landing
    // planned conservatively: a spinning body only gets part of the commanded tuck
    // (the legs are flung outward against the hip's torque limit)
    const rotOf = (s) => Ls * (T0 / Imeas + T1 / (this._shapeI(p, s * PLAN.tuckReach) * cal) + T2 / Iland);
    let s = 0, need = psi;
    const sg = Math.sign(Ls);
    if (Math.abs(Ls) > 1.5 && sg !== 0) {
      const r0 = sg * rotOf(0), r1 = sg * rotOf(1);
      let c = sg * psi; // rotation still needed, in the spin's direction
      while (c < -Math.PI) c += 2 * Math.PI;
      while (c > Math.PI) c -= 2 * Math.PI;
      // smallest candidate ≥ what the open body does, if the tuck can make it
      let best = null, bestErr = Infinity, bestS = 0;
      for (let n = 0; n < 4; n++) {
        const cn = c + 2 * Math.PI * n;
        if (cn >= r0 && cn <= r1) { best = cn; bestErr = 0; break; }
        const err = cn < r0 ? r0 - cn : cn - r1;
        if (err < bestErr) { bestErr = err; best = cn; bestS = cn < r0 ? 0 : 1; }
      }
      if (bestErr === 0) { // bisection on the tuck amount
        let lo = 0, hi = 1;
        for (let i = 0; i < 18; i++) { const mid = 0.5 * (lo + hi); if (sg * rotOf(mid) < best) lo = mid; else hi = mid; }
        s = 0.5 * (lo + hi);
      } else s = bestS;
      need = sg * best;
    } else if (Math.abs(psi) > 1.0) s = 1; // barely spinning and upside down: tuck (max spin)
    pred.tuck = s;
    pred.rot = need;
    w.shape = s > 0.6 ? 'tuck' : s > 0.25 ? 'pike' : 'layout';
    w.hipFlex = PLAN.tuckHip * s;
    w.knee = tuckKnee(s);
    w.spine = 0.4 * s;
    this._setArms(0, armY(s), armZ(s), 1);
  }

  _fall() {
    const w = this.want;
    w.shape = 'skydive';
    w.stiff = PLAN.flightStiff;
    w.hipFlex = -0.3; w.knee = 0.25; w.spine = -0.3;
    const a = w.arms;
    a[0].dir.set(0.8, 0.5, -0.2).normalize(); a[0].w = 1;
    a[1].dir.set(-0.8, 0.5, -0.2).normalize(); a[1].w = 1;
  }

  _setArms(x, y, z, wt) {
    const a = this.want.arms;
    a[0].dir.set(x + 0.15, y, z).normalize(); a[0].w = wt;  // a little out to each side
    a[1].dir.set(x - 0.15, y, z).normalize(); a[1].w = wt;
  }

  // Ballistic COM path (gravity + whole-body drag) against the world over `horizon`:
  // tLand, land, landN. Floors/roofs are met by the feet (feetClear below the COM),
  // walls by the COM path.
  _predictLanding(body) {
    const pred = this.plan.pred, p = body.p, world = body.world;
    const pos = this._a.copy(this.com), vel = this._b.copy(this.vcom);
    const kd = p.dragCoef / body.totalMass, g = p.gravity, dt = PLAN.predDt;
    const fa = this._c, fb = this._d, prev = this._e;
    pred.tLand = Infinity;
    for (let t = 0; t < PLAN.horizon; t += dt) {
      prev.copy(pos);
      const sp = vel.length();
      vel.y -= g * dt;
      vel.multiplyScalar(Math.max(0, 1 - kd * sp * dt));
      pos.addScaledVector(vel, dt);
      fa.copy(prev); fa.y -= PLAN.feetClear;
      fb.copy(pos); fb.y -= PLAN.feetClear;
      if (fb.y <= 0) {
        const f = fa.y > 0 ? fa.y / (fa.y - fb.y) : 0;
        pred.tLand = t + f * dt;
        pred.land.lerpVectors(fa, fb, f);
        pred.landN.set(0, 1, 0);
        return;
      }
      if (!world || !world.segmentBox) continue;
      let box = world.segmentBox(fa, fb, 0, 0), a = fa, bb = fb;
      if (!box) { box = world.segmentBox(prev, pos, 0, 0); a = prev; bb = pos; }
      if (box) {
        const f = this._entry(box, a, bb, pred.landN);
        pred.tLand = t + f * dt;
        pred.land.lerpVectors(a, bb, f);
        return;
      }
    }
  }

  // Slab entry of segment a→b into the box: returns the entry fraction, writes the
  // face normal to n.
  _entry(box, a, b, n) {
    const lo = [box.min.x, box.min.y, box.min.z], hi = [box.max.x, box.max.y, box.max.z];
    const pa = [a.x, a.y, a.z], d = [b.x - a.x, b.y - a.y, b.z - a.z];
    let tmin = 0, ax = 1, sg = 1;
    for (let i = 0; i < 3; i++) {
      if (Math.abs(d[i]) < 1e-9) continue;
      const t1 = (lo[i] - pa[i]) / d[i], t2 = (hi[i] - pa[i]) / d[i];
      const te = Math.min(t1, t2);
      if (te > tmin) { tmin = te; ax = i; sg = d[i] > 0 ? -1 : 1; }
    }
    n.set(ax === 0 ? sg : 0, ax === 1 ? sg : 0, ax === 2 ? sg : 0);
    if (tmin === 0) n.set(0, 1, 0); // started inside: call it a floor
    return clamp(tmin, 0, 1);
  }
}

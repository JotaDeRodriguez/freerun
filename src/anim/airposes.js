// AirPoser: target poses for every off-the-ground state (jump / fall / rope / wingsuit /
// parachute / crash curl). Pure visual layer: reads the physics, never writes it.
//
// Every pose is authored in the torso frame of the physics body (pelvis at x[H], up = H→S,
// fwd = B→C) with rig.fromRel (joint rotations within human limits), then the arms are
// placed with two-bone IK to wrist targets given relative to the shoulder joints, and the
// grip hands are aimed so the hand TIP (rig.tipOff, middle knuckle) sits on the rope.
// On ropes each fist sits on its own physics hand particle (x[HANDS[i]], rope i is tied
// there); the other states place the hands from the rig shoulders.
// The legs always follow the physics leg (H→F): the authored leg pose is turned as a whole
// by the rotation that takes the torso's "down" to H→F (weighted per state).
//
// States switch with a short blend (BLEND s) done in the torso frame (so it survives
// fast motion and teleports), continuous parameters (fall speed, toggles, climbing) are
// smoothed on their own.
import * as THREE from 'three';
import { SEGMENTS, frameFromUpFwd } from './rig.js';
import { S, C, B, H, F, N, HANDS } from '../physics.js';

const clamp = THREE.MathUtils.clamp, lerp = THREE.MathUtils.lerp;
const smooth = (x, a, b) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const damp = (dt, rate) => 1 - Math.exp(-dt * rate);
const V = () => new THREE.Vector3();
// bone names per side (no per-frame string building)
// leg poses [hip flex (− = forward), hip abduct, knee bend, ankle plantarflex] (rad)
const LEG_FALL_LEAD = [-0.22, 0.08, 0.45, 0.35], LEG_FALL_TRAIL = [-0.06, 0.08, 0.28, 0.35]; // relaxed drop
const LEG_JUMP_LEAD = [-1.05, 0.08, 1.45, 0.3], LEG_JUMP_TRAIL = [0.32, 0.06, 1.15, 0.45];  // stride jump
const LEG_SKYDIVE = [0.12, 0.22, 1.25, 0.6];                                                 // box position
const setLeg = (L, a, b, c, d) => { L[0] = a; L[1] = b; L[2] = c; L[3] = d; };
const AIRFAM = { jump: true, fall: true };
const NM = {};
for (const sd of ['l', 'r']) {
  NM[sd] = {};
  for (const b of ['calf', 'clavicle', 'foot', 'hand', 'lowerarm', 'thigh', 'upperarm']) NM[sd][b] = `${b}_${sd}`;
}
const Q = () => new THREE.Quaternion();

// ---- tuning
export const AIR_TUNING = {
  BLEND: 0.2,            // s, state switch blend
  GRIP_ALONG: 0.02,      // m, grip moved this far along the rope from the physics hand
  FREE_ON: 0.06,         // m, one rope: the free hand grips once the physics puts it this close
  FREE_OFF: 0.1,         // m … to the rope line, and lets go beyond this (hysteresis)
  FIST_IN: 0.022,        // m, rope axis from the knuckle tip toward the palm (match GEAR_TUNING.FIST_IN)
  ROPE_GRIP: 0.72,       // finger curl around the rope (1 = tight fist, no room for the rope)
  CLIMB_AMP: 0.11,       // m, hand-over-hand: each hand ± this along the rope …
  CLIMB_MID: -0.12,      // m … around this point along the rope from the physics hand (below it)
  CLIMB_RATE: 7,         // rad/s of the climb cycle at full climb input
  SHRUG_HANG: 0.55,      // rad clavicle elevation hanging
  ARCH_V0: 9, ARCH_V1: 26, // m/s: relaxed fall → full skydive arch
  TOGGLE_UP: 0.40,       // m above the shoulder joint, toggles released
  TOGGLE_DOWN: -0.30,    // m, toggles fully pulled (waist)
};
const T = AIR_TUNING;

export class AirPoser {
  constructor(rig) {
    this.rig = rig;
    this.out = rig.newPose();   // returned pose
    this.tgt = rig.newPose();   // this frame's raw target
    this._snap = {};            // blend source, in the torso frame
    for (const n of SEGMENTS) this._snap[n] = Q();
    this._bt = {};              // per-bone blend progress 0..1
    for (const n of SEGMENTS) this._bt[n] = 1;
    this._armBones = [['clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'], ['clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r']];
    this._R = {};
    for (const n of SEGMENTS) this._R[n] = Q();
    this.result = {
      pose: this.out,
      hands: [null, null],
      feet: [null, null],
      tone: { legs: 0.5, arms: 0.5, spine: 0.5, head: 0.5 },
      state: 'fall',
      grip: [0.3, 0.3], // suggested finger curl (rig.grip) per hand: [left, right]
    };
    this._hands = [V(), V()];
    this._feet = [V(), V()];
    // scratch
    this._up = V(); this._fwd = V(); this._side = V(); this._vel = V();
    this._Fq = Q(); this._Fqi = Q(); this._q = Q(); this._q2 = Q(); this._q3 = Q();
    this._a = V(); this._b = V(); this._c = V(); this._d = V(); this._e = V(); this._p = V(); this._t = V();
    this._u = [V(), V()];
    this._pf = V();
    this._legs = [[0, 0, 0, 0], [0, 0, 0, 0]];
    this._shrug = [0, 0];
    this._spineSum = 0;
    this._setSpine = (a0, a1, a2, neck, head) => {
      this._rel('spine_01', a0); this._rel('spine_02', a1); this._rel('spine_03', a2);
      this._rel('neck_01', neck); this._rel('head', head);
      this._spineSum = a0 + a1 + a2;
    };
    this._ax = V(); this._pm = V(); this._qf = Q(); this._qh = Q();
    this._e3 = new THREE.Euler();
    this._dn = new THREE.Vector3(0, -1, 0);
    // rest palm normals (world rest frame = character frame), from the finger curl direction
    this.palmRest = { l: this._palm('l'), r: this._palm('r') };
    this.reset();
  }

  // palm normal of the rest hand: where the curled fingertips go
  _palm(side) {
    const rig = this.rig, n = `middle_03_${side}`;
    const bone = rig.B[n] || rig.B[`middle_01_${side}`];
    rig.grip(side, 0);
    rig.model.updateMatrixWorld(true);
    const p0 = bone.getWorldPosition(V());
    rig.grip(side, 1);
    rig.model.updateMatrixWorld(true);
    const p1 = bone.getWorldPosition(V());
    rig.grip(side, 0);
    rig.model.updateMatrixWorld(true);
    // bone positions are scaled by the root; directions only
    const d = p1.sub(p0);
    const ax = rig.restDir[`hand_${side}`];
    d.addScaledVector(ax, -d.dot(ax));
    if (d.lengthSq() < 1e-10) d.set(side === 'l' ? -1 : 1, 0, 0);
    return d.normalize();
  }

  reset() {
    this.state = '';
    this.blendT = 1;
    if (this._bt) for (const n of SEGMENTS) this._bt[n] = 1;
    this._freeOn = [true, true];
    this.lead = 0;
    this.k = { rise: 0, arch: 0, pull: [0, 0], climbPh: 0, climbRate: 0, climb: 0, legW: 1, fly: [0, 0] };
    this._init = false;
  }

  // world vector from torso-frame components (x = side / model-left, y = up, z = fwd)
  _L(out, x, y, z) {
    return out.set(0, 0, 0).addScaledVector(this._side, x).addScaledVector(this._up, y).addScaledVector(this._fwd, z);
  }

  _rel(name, x, y = 0, z = 0) {
    this._e3.set(x, y, z, 'XYZ');
    return this._R[name].setFromEuler(this._e3);
  }

  // q[name] = parent's rotation, then joint rotation R (character axes, parent at rest)
  _setChild(pose, name, R) {
    const rig = this.rig, par = rig.parent[name];
    pose.q[name].copy(pose.q[par]).multiply(this._q3.copy(rig.restQ[par]).invert()).multiply(R).multiply(rig.restQ[name]);
  }

  // Give the hand's roll about the forearm to the forearm (pronation lives there).
  _twistToForearm(pose, sd) {
    const rig = this.rig, lo = NM[sd].lowerarm, ha = NM[sd].hand;
    const ax = this._t.subVectors(pose.p[ha], pose.p[lo]).normalize();
    // hand rotation the forearm would give at a neutral wrist
    const q0 = this._q.copy(pose.q[lo]).multiply(this._q3.copy(rig.restQ[lo]).invert()).multiply(rig.restQ[ha]);
    const D = this._q2.copy(pose.q[ha]).multiply(q0.invert()); // world delta
    const d = D.x * ax.x + D.y * ax.y + D.z * ax.z;
    const tw = this._q.set(ax.x * d, ax.y * d, ax.z * d, D.w);
    if (tw.lengthSq() < 1e-12) return;
    tw.normalize();
    // limit to ±85° of forearm roll
    let ang = 2 * Math.acos(clamp(tw.w, -1, 1));
    if (ang > Math.PI) ang -= 2 * Math.PI;
    const lim = 1.5;
    if (Math.abs(ang) > lim) {
      const sgn = Math.sign(tw.x * ax.x + tw.y * ax.y + tw.z * ax.z) || 1;
      tw.setFromAxisAngle(ax, sgn * Math.sign(ang) * lim);
    }
    pose.q[lo].premultiply(tw);
  }

  // Arm: wrist to `wrist` (world), elbow toward `pole`. Hand keeps a relaxed wrist.
  _armRelaxed(pose, sd, wrist, pole, flex = 0.15) {
    const rig = this.rig;
    rig.ik2(pose, NM[sd].upperarm, NM[sd].lowerarm, wrist, pole);
    // relaxed wrist: slight flexion toward the palm, about palm × fingers (rest frame)
    const ax = this._ax.crossVectors(this.palmRest[sd], rig.restDir[NM[sd].hand]).normalize();
    this._setChild(pose, NM[sd].hand, this._qf.setFromAxisAngle(ax, -flex));
  }

  // Arm to `wrist` with a neutral wrist line (fingers continue the forearm, flexed by
  // `flex` toward the palm) and the palm turned toward `palmHint` (forearm roll).
  _armHand(pose, sd, wrist, pole, palmHint, flex = 0.15) {
    const rig = this.rig, hn = NM[sd].hand;
    rig.ik2(pose, NM[sd].upperarm, NM[sd].lowerarm, wrist, pole);
    const d = this._ax.subVectors(pose.p[hn], pose.p[NM[sd].lowerarm]).normalize();
    const pm = this._pm.copy(palmHint).addScaledVector(d, -palmHint.dot(d));
    if (pm.lengthSq() < 1e-8) return;
    pm.normalize();
    // flex: fingers tip toward the palm
    d.multiplyScalar(Math.cos(flex)).addScaledVector(pm, Math.sin(flex));
    pm.addScaledVector(d, -pm.dot(d)).normalize();
    rig.aim(pose, hn, d, pm, this.palmRest[sd]);
    this._twistToForearm(pose, sd);
  }

  // Arm with an aimed hand: hand tip on `tip`, fingers along `dir`, palm facing `palm`.
  _armAimed(pose, sd, tip, dir, palm, pole) {
    const rig = this.rig, hn = NM[sd].hand;
    rig.aim(pose, hn, dir, palm, this.palmRest[sd]);
    const w = this._p.copy(rig.tipOff[hn]).applyQuaternion(pose.q[hn]);
    w.subVectors(tip, w);
    rig.ik2(pose, NM[sd].upperarm, NM[sd].lowerarm, w, pole);
    this._twistToForearm(pose, sd);
  }

  // climbing: hand over hand, both hands cycling below their physics points (already at
  // full reach); the hand travelling up loosens its grip
  _along(hangOff, h) {
    const k = this.k;
    return lerp(hangOff, T.CLIMB_MID + T.CLIMB_AMP * Math.sin(k.climbPh + h * Math.PI), k.climb);
  }
  _climbGrip(h) {
    const k = this.k;
    return T.ROPE_GRIP - 0.45 * k.climb * Math.max(0, Math.cos(k.climbPh + h * Math.PI) * Math.sign(k.climbRate || 1));
  }

  // start a blend of these bones from the current output (kept in the torso frame)
  _snapBones(names, Fqi) {
    if (!this._init) return;
    for (const n of names) { this._snap[n].copy(Fqi).multiply(this.out.q[n]); this._bt[n] = 0; }
  }

  // x: particle positions, body: physics Body, ropes: [left, right], dt (s)
  update(x, body, ropes, dt) {
    const rig = this.rig, k = this.k, res = this.result;
    dt = clamp(dt || 0, 0, 1 / 30);
    if (!(dt > 0)) dt = 1e-4;
    this._dt = dt;

    // ---- torso frame
    const up = this._up.subVectors(x[S], x[H]);
    if (up.lengthSq() < 1e-8) up.set(0, 1, 0);
    up.normalize();
    const fwd = this._fwd.subVectors(x[C], x[B]);
    fwd.addScaledVector(up, -fwd.dot(up));
    if (fwd.lengthSq() < 1e-8) fwd.set(0, 0, 1).addScaledVector(up, -up.z);
    fwd.normalize();
    const side = this._side.crossVectors(up, fwd);
    const Fq = frameFromUpFwd(up, fwd, this._Fq);
    const Fqi = this._Fqi.copy(Fq).invert();

    // ---- body velocity
    const vel = this._vel.set(0, 0, 0);
    if (body && body.v) {
      let m = 0;
      for (let i = 0; i < N; i++) { const mi = body.m ? body.m[i] : 1; vel.addScaledVector(body.v[i], mi); m += mi; }
      vel.divideScalar(m || 1);
    }
    if (!(vel.lengthSq() < 1e6)) vel.set(0, 0, 0);
    const speed = vel.length();

    // ---- ropes: attached (not flying) ones
    const attached = [false, false];
    let nAtt = 0;
    for (let h = 0; h < 2; h++) {
      const r = ropes && ropes[h];
      if (r && !r.flying) { attached[h] = true; nAtt++; }
      const flyT = r && r.flying ? 1 : 0;
      k.fly[h] += (flyT - k.fly[h]) * damp(dt, flyT ? 20 : 8);
    }

    // ---- state
    let state;
    if (body && body.curl) state = 'curl';
    else if (nAtt) state = 'rope';
    else if (body && body.chute) state = 'chute';
    else if (body && body.wing) state = 'wing';
    else state = (vel.y > -4 && (!body || body.airTime < 0.9)) ? 'jump' : 'fall';
    const prev = this.state;
    if (state !== prev) {
      if (this._init && !(AIRFAM[state] && AIRFAM[prev])) {
        this._snapBones(SEGMENTS, Fqi);
      }
      if (state === 'jump' && !AIRFAM[prev]) { this.lead = 1 - this.lead; k.rise = 1; }
      this.state = state;
    }

    // rope configuration changed (second rope attached / one released): re-blend the arms
    const ropeKey = nAtt === 2 ? 3 : nAtt === 1 ? (attached[0] ? 1 : 2) : 0;
    if (state === 'rope' && prev === 'rope' && ropeKey !== this._ropeKey) {
      this._snapBones(this._armBones[0], Fqi); this._snapBones(this._armBones[1], Fqi);
    }
    this._ropeKey = ropeKey;

    // ---- continuous parameters
    const riseT = state === 'jump' ? smooth(vel.y, -1, 3) : 0;
    k.rise += (riseT - k.rise) * damp(dt, riseT > k.rise ? 12 : 4);
    // the skydive arch is for a body lying on the airflow (chest toward the direction of
    // travel, belly to the wind); falling upright or on the back stays relaxed
    const belly = speed > 1 ? fwd.dot(vel) / speed : 0;
    const archT = state === 'fall' ? smooth(speed, T.ARCH_V0, T.ARCH_V1) * smooth(belly, 0.35, 0.8) : 0;
    k.arch += (archT - k.arch) * damp(dt, 3);
    const climbIn = body && body.ctrl ? clamp(body.ctrl.climb || 0, -1, 1) : 0;
    k.climb += ((state === 'rope' ? Math.abs(climbIn) : 0) - k.climb) * damp(dt, 8);
    k.climbPh += dt * T.CLIMB_RATE * climbIn * (state === 'rope' ? 1 : 0);
    k.climbRate = climbIn;
    if (Math.abs(k.climbPh) > 1e4) k.climbPh %= 2 * Math.PI;
    if (body && body.ctrl) {
      const c = body.ctrl;
      const pl = clamp((c.toggleL || 0) + 0.3 * Math.max(0, -(c.stickX || 0)) + 0.3 * Math.max(0, -(c.stickY || 0)), 0, 1);
      const pr = clamp((c.toggleR || 0) + 0.3 * Math.max(0, c.stickX || 0) + 0.3 * Math.max(0, -(c.stickY || 0)), 0, 1);
      k.pull[0] += (pl - k.pull[0]) * damp(dt, 10);
      k.pull[1] += (pr - k.pull[1]) * damp(dt, 10);
    }

    // ---- author the target
    const pose = this.tgt, R = this._R;
    for (const n of SEGMENTS) R[n].identity();
    let legW = 1, tone = res.tone;
    res.grip[0] = res.grip[1] = 0.3;
    res.hands[0] = res.hands[1] = null;
    // legs: thigh (flex, abduct), knee bend, ankle plantarflex — per side (0 = left, 1 = right)
    const legs = this._legs, shrug = this._shrug;
    shrug[0] = shrug[1] = 0;
    const setSpine = this._setSpine;

    if (state === 'curl') {
      setSpine(0.38, 0.38, 0.3, 0.35, 0.3);
      setLeg(legs[0], -2.4, 0.2, 2.55, 0.55); setLeg(legs[1], -2.4, 0.2, 2.55, 0.55);
      legW = 0; shrug[0] = shrug[1] = 0.1;
      tone.legs = 0.9; tone.arms = 0.9; tone.spine = 0.9; tone.head = 0.8;
    } else if (state === 'rope') {
      const hk = 1 - 0.15 * k.climb;
      setSpine(-0.03, -0.04, -0.02, -0.08, -0.15);
      setLeg(legs[0], -0.18, 0.05, 0.32, 0.35); setLeg(legs[1], -0.08, 0.05, 0.22, 0.3);
      shrug[0] = shrug[1] = T.SHRUG_HANG * hk;
      tone.legs = 0.4; tone.arms = 0.9; tone.spine = 0.5; tone.head = 0.5;
    } else if (state === 'wing') {
      setSpine(-0.06, -0.06, -0.04, -0.4, -0.4);
      setLeg(legs[0], 0.04, 0.3, 0.08, 0.7); setLeg(legs[1], 0.04, 0.3, 0.08, 0.7);
      shrug[0] = shrug[1] = 0.15;
      tone.legs = 0.8; tone.arms = 0.85; tone.spine = 0.8; tone.head = 0.6;
    } else if (state === 'chute') {
      setSpine(0.06, 0.04, 0.0, -0.05, -0.12);
      setLeg(legs[0], -0.42, 0.1, 0.55, 0.35); setLeg(legs[1], -0.3, 0.08, 0.45, 0.3);
      shrug[0] = shrug[1] = 0.2;
      tone.legs = 0.25; tone.arms = 0.6; tone.spine = 0.4; tone.head = 0.5;
    } else {
      // jump (stride, rising) ↔ relaxed fall ↔ skydive arch
      const ri = k.rise, ar = k.arch;
      const sp = lerp(lerp(0.04, 0.08, ri), -0.1, ar);
      setSpine(sp, sp, sp * 0.6, lerp(0.0, -0.15, ar), lerp(-0.05, -0.3, ar));
      const ld = this.lead;
      for (let i = 0; i < 2; i++) {
        const isLead = i === ld;
        // relaxed fall: legs nearly straight, slightly bent, one a bit more
        const rf = isLead ? LEG_FALL_LEAD : LEG_FALL_TRAIL;
        const jp = isLead ? LEG_JUMP_LEAD : LEG_JUMP_TRAIL;
        const sk = LEG_SKYDIVE;
        for (let j = 0; j < 4; j++) legs[i][j] = lerp(lerp(rf[j], jp[j], ri), sk[j], ar);
      }
      tone.legs = lerp(lerp(0.35, 0.6, ri), 0.6, ar);
      tone.arms = lerp(lerp(0.3, 0.5, ri), 0.65, ar);
      tone.spine = lerp(lerp(0.4, 0.65, ri), 0.65, ar);
      tone.head = lerp(0.45, 0.55, ar);
    }

    // pelvis tilt: half the spine curve goes into the pelvis so the chest stays on H→S
    this._rel('pelvis', -0.5 * this._spineSum);
    const pelInv = this._q.copy(R.pelvis).invert();
    // leg-follow rotation: torso down → H→F (character frame)
    const qd = this._q2.identity();
    const lf = this._a.subVectors(x[F], x[H]);
    if (lf.lengthSq() > 1e-6) {
      lf.normalize().applyQuaternion(Fqi);
      qd.setFromUnitVectors(this._dn, lf);
      if (legW < 1) qd.slerp(this._q3.identity(), 1 - legW);
    }
    for (let i = 0; i < 2; i++) {
      const sd = i ? 'r' : 'l', s = i ? -1 : 1, L = legs[i];
      this._rel(NM[sd].thigh, L[0], 0, s * L[1]);
      R[NM[sd].thigh].premultiply(qd).premultiply(pelInv);
      this._rel(NM[sd].calf, L[2]);
      this._rel(NM[sd].foot, L[3] - 0.0);
      this._rel(NM[sd].clavicle, 0, 0, s * shrug[i]);
    }
    // arms start from rest relative to the clavicle; IK below
    rig.fromRel(pose, x[H], Fq, R);

    // ---- arms
    const sh = this._b, wr = this._c, pole = this._d;
    for (let i = 0; i < 2; i++) {
      const sd = i ? 'r' : 'l', s = i ? -1 : 1;
      sh.copy(pose.p[NM[sd].upperarm]);
      if (state === 'curl') {
        // hands on the shins just below the knees, elbows out
        const kn = pose.p[NM[sd].calf], an = pose.p[NM[sd].foot];
        const tip = this._e.lerpVectors(kn, an, 0.3).addScaledVector(this._fwd, 0.05).addScaledVector(this._side, s * 0.03);
        const dir = this._a.copy(this._side).multiplyScalar(-s).addScaledVector(this._up, -0.4).normalize();
        const pm = this._p.copy(this._up).multiplyScalar(-0.2).addScaledVector(this._fwd, -1).normalize();
        this._L(pole, s * 0.9, -0.4, 0.1);
        this._armAimed(pose, sd, tip, dir, pm, pole);
        res.grip[i] = 0.85;
      } else if (state === 'rope') {
        this._ropeArm(pose, i, x, ropes, attached, nAtt, res);
      } else if (state === 'wing') {
        const dir = this._L(this._a, s * 0.92, -0.4, -0.12).normalize();
        const tip = this._e.copy(sh).addScaledVector(dir, 0.6);
        this._L(pole, 0, 0.15, -1);
        this._armAimed(pose, sd, tip, dir, this._fwd, pole);
        res.grip[i] = 0.12;
      } else if (state === 'chute') {
        const pu = k.pull[i];
        // toggles: above the risers when released, in front of the hips pulled down
        const yy = lerp(T.TOGGLE_UP, T.TOGGLE_DOWN, pu);
        this._L(wr, s * lerp(0.04, -0.04, pu), yy, lerp(0.06, 0.24, pu) + 0.08 * Math.sin(Math.PI * pu)).add(sh);
        this._L(pole, s * lerp(1, 0.55, pu), lerp(-0.1, -0.5, pu), lerp(-0.1, -0.7, pu));
        this._armHand(pose, sd, wr, pole, this._L(this._t, -s * 0.7, lerp(0, -0.6, pu), lerp(0.7, -0.3, pu)), 0.2);
        res.grip[i] = 0.9;
      } else {
        const ri = k.rise, ar = k.arch, fwdArm = (i !== this.lead);
        // relaxed fall: out and a little forward for balance
        const rx = s * 0.26, ry = -0.36, rz = 0.18;
        // stride jump: arm opposite the lead leg forward, the other beside the hip
        const jx = s * (fwdArm ? 0.1 : 0.14), jy = fwdArm ? -0.16 : -0.44, jz = fwdArm ? 0.36 : -0.1;
        // skydive box: upper arms out, forearms toward the head
        const ax = s * 0.38, ay = 0.18, az = -0.03;
        this._L(wr, lerp(lerp(rx, jx, ri), ax, ar), lerp(lerp(ry, jy, ri), ay, ar), lerp(lerp(rz, jz, ri), az, ar)).add(sh);
        this._L(pole, s * lerp(0.5, 0.45, ar), lerp(-0.4, -0.7, ar), lerp(-0.8, -0.2, ar));
        if (ar > 0.05) {
          const dir = this._a.subVectors(wr, sh); dir.addScaledVector(this._up, 0.3).normalize();
          dir.lerp(this._L(this._t, s * 0.3, 0.9, 0.1), 0.5).normalize();
          const tip = this._e.copy(wr).addScaledVector(dir, 0.09);
          this._armAimed(pose, sd, tip, dir, this._fwd, pole);
          // fade the aimed hand in with the arch
          if (ar < 1) {
            const hq = this._qh.copy(pose.q[NM[sd].hand]);
            this._armRelaxed(pose, sd, wr, pole);
            pose.q[NM[sd].hand].slerp(hq, ar);
          }
        } else this._armRelaxed(pose, sd, wr, pole);
        // a rope shot in flight: that arm points along it
        const fl = k.fly[i];
        if (fl > 0.01 && ropes && ropes[i] && ropes[i].anchor) {
          const dir = this._a.subVectors(ropes[i].anchor, sh);
          if (dir.lengthSq() > 1e-6) {
            dir.normalize();
            const rw = this._e.copy(sh).addScaledVector(dir, 0.48);
            wr.lerp(rw, fl);
            this._L(pole, s * 0.6, -0.6, -0.3);
            this._armRelaxed(pose, sd, wr, pole, 0.05);
          }
        }
        res.grip[i] = lerp(lerp(0.3, 0.2, ar), 0.85, k.fly[i]);
      }
    }
    rig.fk(pose);

    // ---- blend from the previous state (torso frame) into the target
    const out = this.out;
    if (!this._init) { out.copy(pose); this._init = true; for (const n of SEGMENTS) this._bt[n] = 1; }
    else {
      out.pos.copy(pose.pos);
      for (const n of SEGMENTS) {
        const bt = this._bt[n];
        if (bt < 1) {
          this._bt[n] = Math.min(1, bt + dt / T.BLEND);
          const a = this._q3.copy(Fq).multiply(this._snap[n]);
          out.q[n].slerpQuaternions(a, pose.q[n], smooth(this._bt[n], 0, 1));
        } else out.q[n].copy(pose.q[n]);
      }
      rig.fk(out);
    }

    // ---- outputs
    res.feet[0] = this._feet[0].copy(out.p.foot_l);
    res.feet[1] = this._feet[1].copy(out.p.foot_r);
    res.state = state;
    return res;
  }

  // Elbow pole (world direction the elbow points) for an arm from shoulder `sh` to hand
  // `hand`, s = +1 left / -1 right. Hand overhead: elbow out to the side and a little
  // forward; hand out to the side (arms spread in a T between two ropes): elbow down and
  // back. Kept well off the shoulder→hand line so rig.ik2 never flips a straight arm.
  _elbowPole(out, sh, hand, s) {
    const a = this._t.subVectors(hand, sh);
    const l = a.length();
    if (l < 1e-6) return this._L(out, s * 0.85, -0.1, 0.45);
    a.divideScalar(l);
    const t = smooth(s * a.dot(this._side), 0.3, 0.8);
    this._L(out, lerp(s * 0.85, 0, t), lerp(-0.1, -1, t), lerp(0.45, -0.3, t));
    // fallbacks if the pole still lies within ~12° of the arm line
    let r = out.dot(a);
    if (out.lengthSq() - r * r < 0.04 * out.lengthSq()) {
      this._L(out, 0, -0.3, -1);
      r = out.dot(a);
      if (out.lengthSq() - r * r < 0.04 * out.lengthSq()) this._L(out, s, 0, 0);
    }
    return out;
  }

  // Rope arm i (0 = left). Each fist sits on its own physics hand point x[HANDS[i]]
  // (rope i is tied there). One rope: the free hand grips the same rope when the physics
  // has pulled it onto it (just below the holding hand), otherwise it reaches out for
  // balance with the wrist where the physics has it.
  _ropeArm(pose, i, x, ropes, attached, nAtt, res) {
    const sd = i ? 'r' : 'l', s = i ? -1 : 1;
    const fwd = this._fwd, side = this._side;
    // rope direction per attached rope (from its hand toward the pivot)
    for (let h = 0; h < 2; h++) {
      if (!attached[h]) continue;
      const u = this._u[h], r = ropes[h];
      const pv = r.wraps && r.wraps.length ? r.wraps[r.wraps.length - 1].p : r.anchor;
      u.subVectors(pv, x[HANDS[h]]);
      if (u.lengthSq() < 1e-8) u.copy(this._up); else u.normalize();
    }
    const hand = x[HANDS[i]], tip = this._e, sh = pose.p[NM[sd].upperarm];
    const pole = this._elbowPole(this._d, sh, hand, s);
    let u;
    if (attached[i]) {
      // own rope (two ropes, or the holding hand on one)
      u = this._u[i];
      tip.copy(hand).addScaledVector(u, this._along(T.GRIP_ALONG, nAtt === 2 ? i : 0));
    } else {
      // free hand, one rope: on it if the physics hand is close to the rope line through
      // the holding hand
      const o = 1 - i, ho = x[HANDS[o]];
      u = this._u[o];
      const d = this._pf.subVectors(hand, ho);
      const along = d.dot(u);
      d.addScaledVector(u, -along);
      const dist = d.length();
      const on = this._freeOn[i] ? dist < T.FREE_OFF : dist < T.FREE_ON; // hysteresis
      if (on !== this._freeOn[i]) { this._freeOn[i] = on; this._snapBones(this._armBones[i], this._Fqi); }
      if (!on) {
        // rope off to the side: the free arm reaches out for balance (wrist on the physics hand)
        this._armRelaxed(pose, sd, hand, pole, 0.1);
        res.grip[i] = 0.3;
        return;
      }
      // grip on the rope line at the physics hand's height along it
      tip.copy(ho).addScaledVector(u, along + this._along(T.GRIP_ALONG, 1));
    }
    // fist around the rope, thumb side up: knuckles toward the rope's far side and forward,
    // the rope running through the fist (index → pinky roughly along the rope)
    const dir = this._a.copy(side).multiplyScalar(-s * 0.75).addScaledVector(fwd, 0.35).addScaledVector(u, 0.3).normalize();
    const palm = this._t.crossVectors(dir, u).multiplyScalar(s);
    if (palm.lengthSq() < 1e-8) palm.copy(fwd).negate(); else palm.normalize();
    // the rope runs through the fist centre: the knuckle tip sits FIST_IN off it, on the back
    tip.addScaledVector(palm, -T.FIST_IN);
    this._armAimed(pose, sd, tip, dir, palm, pole);
    const hv = this._hands[i].copy(tip);
    res.hands[i] = hv;
    res.grip[i] = this._climbGrip(nAtt === 2 ? i : (attached[i] ? 0 : 1));
  }
}

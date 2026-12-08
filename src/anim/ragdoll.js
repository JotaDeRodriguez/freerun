// Ragdoll: an ACTIVE (powered) ragdoll over the rig's skeleton, used while the
// character is off the ground (jumps, falls, rope swings, crashes, wingsuit, chute).
//
// Model
//   * 15 rigid bodies (position, orientation, linear + angular velocity):
//       pelvis (KINEMATIC, pinned to the physics torso), chest (spine_01..03 +
//       clavicles, one body), head (neck_01 + head), upper arm, forearm, hand,
//       thigh, shin, foot (+ ball) per side. Masses: Winter's segment fractions
//       of the body mass; inertia from capsule / box shapes sized from the rig.
//       Each body's frame IS its main bone's world frame (pose.q[main]); x is its
//       centre of mass.
//   * Solver: XPBD for rigid bodies (Müller et al. 2020, "Detailed Rigid Body
//       Simulation with Extended Position Based Dynamics"): substeps of ≤ 1/240 s,
//       one constraint pass per substep, velocities from positions, then a small
//       velocity pass (joint damping).
//   * Joints: ball / hinge joints at the skeleton's joints; swing-twist limits in
//       an anatomical joint frame built from the rig's rest pose (twist axis = the
//       child bone, first swing axis = flexion axis). Ball joints use an elliptical
//       (hip: squarish, power 4) swing cone with a different semi-axis per quadrant
//       (asymmetric: e.g. hip flexion 120° / extension 20°); hinges (knee, elbow)
//       clamp per component, so a knee only bends one way and never sideways.
//       Limits run three times per substep (after the drives and twice at the end).
//   * Muscles: per joint an XPBD angular drive toward the target pose's joint
//       rotation, with a stiffness given as a natural frequency (ω = wMax·tone) of
//       the whole distal chain about the joint (boost = I_subtree,joint / I_child,com),
//       plus damping of the joint's relative angular velocity, applied to the WHOLE
//       distal chain as a rigid turn about the joint (a damper on the child body alone
//       hardly slows a heavy limb's swing: the joint hands the motion back to it). ζ goes
//       from just under critical (relaxed) to overdamped (braced, tone 1), plus a little
//       passive damping; tone is smoothed (no sudden stiffness steps). tone 0 = only
//       passive damping: genuinely limp.
//   * Torso: the pelvis follows opts.torso (kinematic, interpolated over the
//       substeps). The target pose is first rotated so that ITS torso line
//       (pelvis → neck, chest forward) matches the physics torso frame; the chest
//       is driven very stiffly to that and may deviate by at most SPINE_CAP.
//   * Self collision: capsules (arms vs chest / pelvis / head / thighs, leg vs
//       leg, shins / feet vs chest / pelvis / head), soft and speed-capped. World:
//       every dynamic body except the chest (its world contact is the physics S
//       particle's) vs the ground plane y = 0 and world boxes (sampled spheres along
//       each capsule), positional Coulomb friction with persistent static anchors
//       (no creep), contact damping, and a "settle" damping once torso and body are
//       slow (no jitter at rest).
//   * Air drag RELATIVE to the torso's: the torso's drag deceleration per unit
//       mass is estimated from its pinned trajectory (κ = D / |v|², smoothed, only
//       updated at speed) and every limb gets −(1+ε)·κ·|v|·v, so in a steady fall
//       the limbs decelerate like the torso (no "pretzel"), ε lets them trail a
//       little. The torso's acceleration perpendicular to its velocity (wingsuit
//       lift) is shared with the limbs when no rope is held.
//
// Units: metres, seconds, kilograms, radians.
import * as THREE from 'three';
import { SEGMENTS, X, Y, Z, frameFromUpFwd } from './rig.js';

const DEG = Math.PI / 180;

export const RAGDOLL_DEFAULTS = {
  mass: 75,            // kg, whole body
  gravity: 9.81,
  maxSubstep: 1 / 240, // s
  maxSubsteps: 8,
  wMax: 30,            // rad/s muscle natural frequency at tone 1
  zeta: 0.95,          // muscle damping ratio at tone 0 …
  zetaBraced: 1.25,    // … rising to this at tone 1 (a braced shape settles, never rings)
  toneUp: 12,          // 1/s tone smoothing when tensing …
  toneDown: 6,         // 1/s … and when relaxing
  passiveDamp: 1.6,    // 1/s passive joint damping (tone 0)
  spineW: [22, 40],    // rad/s chest drive (tone.spine 0 → 1): the physics torso is the truth
  spineCap: 0.3,       // rad, max chest deviation from the target spine
  neckW0: 2.5,         // rad/s minimum neck tone (a head is never completely free)
  footW: 7,            // rad/s soft feet attractors
  friction: 0.7,       // ground / roof Coulomb friction (sliding)
  staticFriction: 1.2, // static friction (a limp body at rest must not creep)
  selfMaxPush: 1.5,    // m/s: self-collision depenetration speed cap (no flinging out of overlaps)
  selfStiff: 0.4,      // self-collision correction per substep (soft tissue; avoids squeezing fights)
  settleSpeed: 0.1,    // m/s: torso slower than this and bodies slower than 5× (spin × 0.15 m) → settling
  settleDamp: 30,      // 1/s velocity damping while settled
  contactDamp: 6,      // 1/s velocity damping of bodies touching the world
  dragK: 0.25 / 75,    // initial drag κ (1/m) before the torso's trajectory is measured
  dragExtra: 0.12,     // ε: limbs get (1+ε)× the torso's drag per unit mass (they trail a little)
  maxRelSpeed: 40,     // m/s, cap of a body's speed relative to the torso
  maxSpin: 40,         // rad/s
  teleport: 2.5,       // m: a torso jump larger than this (+ 80 m/s·dt) resets the ragdoll
};

// ---------------------------------------------------------------- scratch
const _v1 = new THREE.Vector3(), _v2 = new THREE.Vector3(), _v3 = new THREE.Vector3(), _v4 = new THREE.Vector3();
const _v5 = new THREE.Vector3(), _v6 = new THREE.Vector3(), _v7 = new THREE.Vector3(), _v8 = new THREE.Vector3();
const _r1 = new THREE.Vector3(), _r2 = new THREE.Vector3(), _n = new THREE.Vector3(), _t = new THREE.Vector3();
const _ia = new THREE.Vector3(), _ib = new THREE.Vector3();
const _q1 = new THREE.Quaternion(), _q2 = new THREE.Quaternion(), _q3 = new THREE.Quaternion(), _qi = new THREE.Quaternion();
const _ca = new THREE.Vector3(), _cb = new THREE.Vector3(), _cc = new THREE.Vector3(), _cd = new THREE.Vector3();

class RBody {
  constructor(name, main, merge) {
    this.name = name; this.main = main; this.merge = merge;
    this.x = new THREE.Vector3(); this.v = new THREE.Vector3();
    this.q = new THREE.Quaternion(); this.w = new THREE.Vector3();
    this.xp = new THREE.Vector3(); this.qp = new THREE.Quaternion();
    this.m = 1; this.im = 1; this.touch = false; this.Ii = new Float64Array(9); this.kin = false;
    this.com = new THREE.Vector3(); // COM in the main bone's frame, from the bone origin
    this.shapes = [];
  }
}

// world inverse inertia × v
function invI(b, v, out) {
  if (b.kin) return out.set(0, 0, 0);
  out.copy(v).applyQuaternion(_qi.copy(b.q).conjugate());
  const m = b.Ii, x = out.x, y = out.y, z = out.z;
  out.set(m[0] * x + m[1] * y + m[2] * z, m[3] * x + m[4] * y + m[5] * z, m[6] * x + m[7] * y + m[8] * z);
  return out.applyQuaternion(b.q);
}
// generalised inverse mass of a point at world offset r along n
function genW(b, r, n) {
  if (!b || b.kin) return 0;
  _t.crossVectors(r, n);
  return b.im + _t.dot(invI(b, _t, _ia));
}
function addRot(b, x, y, z) {
  const q = b.q, qx = q.x, qy = q.y, qz = q.z, qw = q.w;
  q.x += 0.5 * (x * qw + y * qz - z * qy);
  q.y += 0.5 * (y * qw + z * qx - x * qz);
  q.z += 0.5 * (z * qw + x * qy - y * qx);
  q.w += 0.5 * (-x * qx - y * qy - z * qz);
  q.normalize();
}
// Positional correction: moves the point r1 of b1 toward the point r2 of b2 (or the
// world, b2 = null) by d = p2 − p1 (world). frac ∈ (0,1] = XPBD stiffness factor.
// Returns the positional "impulse" λ.
function posCorr(b1, r1, b2, r2, d, frac) {
  const c = d.length();
  if (c < 1e-9) return 0;
  const n = _n.copy(d).divideScalar(c);
  const w1 = genW(b1, r1, n), w2 = genW(b2, r2, n);
  const w = w1 + w2;
  if (w < 1e-12) return 0;
  const lam = c * frac / w;
  if (!b1.kin) {
    b1.x.addScaledVector(n, lam * b1.im);
    _t.crossVectors(r1, n).multiplyScalar(lam); invI(b1, _t, _ib); addRot(b1, _ib.x, _ib.y, _ib.z);
  }
  if (b2 && !b2.kin) {
    b2.x.addScaledVector(n, -lam * b2.im);
    _t.crossVectors(r2, n).multiplyScalar(-lam); invI(b2, _t, _ib); addRot(b2, _ib.x, _ib.y, _ib.z);
  }
  return lam;
}
// Angular correction: rotate b1 by +angle about n (world, unit), b2 by the reaction.
function angCorr(b1, b2, n, angle, frac) {
  const w = (b1.kin ? 0 : n.dot(invI(b1, n, _ia))) + (b2.kin ? 0 : n.dot(invI(b2, n, _ia)));
  if (w < 1e-12) return;
  const lam = angle * frac / w;
  if (!b1.kin) { invI(b1, n, _ib); addRot(b1, _ib.x * lam, _ib.y * lam, _ib.z * lam); }
  if (!b2.kin) { invI(b2, n, _ib); addRot(b2, -_ib.x * lam, -_ib.y * lam, -_ib.z * lam); }
}
// rotation that takes body b's orientation to qT: e = qT·q⁻¹ → (axis _n, angle)
function rotErr(qT, q) {
  const e = _q3.copy(qT).multiply(_qi.copy(q).conjugate());
  if (e.w < 0) { e.x = -e.x; e.y = -e.y; e.z = -e.z; e.w = -e.w; }
  const s = Math.hypot(e.x, e.y, e.z);
  if (s < 1e-9) return 0;
  _n.set(e.x / s, e.y / s, e.z / s);
  return 2 * Math.atan2(s, e.w);
}

// Swing-twist clamp of a relative rotation q (joint-frame coordinates, twist axis = x).
// L = { a: [min,max] swing about axis 1, b: [min,max] about axis 2, t: [min,max] twist,
// box }. Writes the clamped rotation to out; returns true if it had to clamp.
function clampRel(q, L, out) {
  let x = q.x, y = q.y, z = q.z, w = q.w;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const tl = Math.hypot(x, w);
  let tx = 0, tw = 1;
  if (tl > 1e-9) { tx = x / tl; tw = w / tl; }
  let tAng = 2 * Math.atan2(tx, tw);
  const sw = w * tw + x * tx, sy = y * tw - z * tx, sz = y * tx + z * tw;
  const vl = Math.hypot(sy, sz);
  const ang = 2 * Math.atan2(vl, sw);
  let s1 = vl > 1e-9 ? ang * sy / vl : 0, s2 = vl > 1e-9 ? ang * sz / vl : 0;
  let hit = false;
  if (tAng < L.t[0]) { tAng = L.t[0]; hit = true; } else if (tAng > L.t[1]) { tAng = L.t[1]; hit = true; }
  if (L.box) {
    if (s1 < L.a[0]) { s1 = L.a[0]; hit = true; } else if (s1 > L.a[1]) { s1 = L.a[1]; hit = true; }
    if (s2 < L.b[0]) { s2 = L.b[0]; hit = true; } else if (s2 > L.b[1]) { s2 = L.b[1]; hit = true; }
  } else {
    const a1 = Math.max(0.02, s1 >= 0 ? L.a[1] : -L.a[0]), a2 = Math.max(0.02, s2 >= 0 ? L.b[1] : -L.b[0]);
    const pw = L.pw, e = Math.pow(Math.abs(s1 / a1), pw) + Math.pow(Math.abs(s2 / a2), pw);
    if (e > 1) { const k = Math.pow(e, -1 / pw); s1 *= k; s2 *= k; hit = true; }
  }
  if (!hit) return false;
  const a = Math.hypot(s1, s2);
  const sh = a > 1e-9 ? Math.sin(a / 2) / a : 0.5;
  const ay = s1 * sh, az = s2 * sh, aw = Math.cos(a / 2);
  const bx = Math.sin(tAng / 2), bw = Math.cos(tAng / 2);
  out.set(aw * bx, ay * bw + az * bx, -ay * bx + az * bw, aw * bw);
  return true;
}

// closest points between segments p1q1 and p2q2 → c1, c2 (Ericson)
function segSeg(p1, q1, p2, q2, c1, c2) {
  const d1 = _v5.subVectors(q1, p1), d2 = _v6.subVectors(q2, p2), r = _v7.subVectors(p1, p2);
  const a = d1.dot(d1), e = d2.dot(d2), f = d2.dot(r);
  let s, t;
  if (a < 1e-10 && e < 1e-10) { s = t = 0; }
  else if (a < 1e-10) { s = 0; t = Math.min(1, Math.max(0, f / e)); }
  else {
    const c = d1.dot(r);
    if (e < 1e-10) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
    else {
      const b = d1.dot(d2), den = a * e - b * b;
      s = den > 1e-10 ? Math.min(1, Math.max(0, (b * f - c * e) / den)) : 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
      else if (t > 1) { t = 1; s = Math.min(1, Math.max(0, (b - c) / a)); }
    }
  }
  c1.copy(p1).addScaledVector(d1, s);
  c2.copy(p2).addScaledVector(d2, t);
}

// 3x3 helpers (row-major Float64Array / arrays) — construction time only
function inv3(m, out) {
  const [a, b, c, d, e, f, g, h, i] = m;
  const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
  const det = a * A + b * B + c * C;
  const k = 1 / det;
  out[0] = A * k; out[1] = -(b * i - c * h) * k; out[2] = (b * f - c * e) * k;
  out[3] = B * k; out[4] = (a * i - c * g) * k; out[5] = -(a * f - c * d) * k;
  out[6] = C * k; out[7] = -(a * h - b * g) * k; out[8] = (a * e - b * d) * k;
  return out;
}

const SIDES = ['l', 'r'];
const NO_TONE = {};

export class Ragdoll {
  constructor(rig, world, options = {}) {
    this.rig = rig; this.world = world;
    this.P = Object.assign({}, RAGDOLL_DEFAULTS, options);
    const P = this.P;
    const R = rig.restP, RQ = rig.restQ, k = rig.k;
    const V = (x, y, z) => new THREE.Vector3(x, y, z);

    // ---- bodies: [name, main bone, merged bones, mass fraction (Winter)]
    const defs = [
      ['pelvis', 'pelvis', [], 0.142],
      ['chest', 'spine_01', ['spine_02', 'spine_03', 'clavicle_l', 'clavicle_r'], 0.355],
      ['head', 'neck_01', ['head'], 0.081],
    ];
    for (const s of SIDES) defs.push(
      ['upperarm_' + s, 'upperarm_' + s, [], 0.028], ['lowerarm_' + s, 'lowerarm_' + s, [], 0.016], ['hand_' + s, 'hand_' + s, [], 0.006],
      ['thigh_' + s, 'thigh_' + s, [], 0.100], ['calf_' + s, 'calf_' + s, [], 0.0465], ['foot_' + s, 'foot_' + s, ['ball_' + s], 0.0145]);
    this.bodies = []; this.B = {};
    for (const [name, main, merge, frac] of defs) {
      const b = new RBody(name, main, merge);
      b.m = frac * P.mass; b.im = 1 / b.m;
      this.bodies.push(b); this.B[name] = b;
    }
    this.B.pelvis.kin = true; this.B.pelvis.im = 0;

    // ---- geometry in the REST world frame (character frame), then to body local
    // shapes: [a, b, radius] capsule endpoints (rest world); inertia from a box/capsule
    const geo = {};
    const along = (n, t, extra = 0) => R[n].clone().addScaledVector(rig.restDir[n], rig.len[n] * t + extra);
    geo.pelvis = { com: R.pelvis.clone(), shapes: [[V(0.085 * k, R.pelvis.y, -0.01), V(-0.085 * k, R.pelvis.y, -0.01), 0.11 * k]] };
    const sp = R.spine_01, nk = R.neck_01;
    geo.chest = {
      com: V(0, sp.y + (nk.y - sp.y) * 0.5, sp.z + 0.01), box: [0.34 * k, nk.y - sp.y + 0.05, 0.22 * k],
      shapes: [[V(0, sp.y + 0.05 * k, -0.025), V(0, nk.y - 0.13 * k, -0.04), 0.125 * k],
        [V(0.13 * k, R.upperarm_l.y - 0.07 * k, -0.07), V(-0.13 * k, R.upperarm_r.y - 0.07 * k, -0.07), 0.085 * k]],
    };
    const hc = R.head.clone().add(V(0, 0.085 * k, 0.025 * k));
    geo.head = { com: hc.clone().lerp(R.neck_01, 0.15), sphere: 0.1 * k, shapes: [[hc.clone(), hc.clone(), 0.105 * k]] };
    for (const s of SIDES) {
      const ua = 'upperarm_' + s, la = 'lowerarm_' + s, ha = 'hand_' + s, th = 'thigh_' + s, ca = 'calf_' + s, fo = 'foot_' + s;
      geo[ua] = { com: along(ua, 0.436), cap: [R[ua], along(ua, 1), 0.05 * k], shapes: [[along(ua, 0, 0.03), along(ua, 1), 0.05 * k]] };
      geo[la] = { com: along(la, 0.43), cap: [R[la], along(la, 1), 0.04 * k], shapes: [[along(la, 0, 0.02), along(la, 1), 0.04 * k]] };
      const tip = rig.tipOff[ha].clone().applyQuaternion(RQ[ha]).add(R[ha]);
      const tipX = tip.clone().addScaledVector(rig.restDir[ha], 0.06 * k);
      geo[ha] = { com: R[ha].clone().lerp(tipX, 0.4), cap: [R[ha], tipX, 0.035 * k], shapes: [[R[ha].clone().lerp(tipX, 0.15), tipX, 0.032 * k]] };
      geo[th] = { com: along(th, 0.433), cap: [R[th], along(th, 1), 0.075 * k], shapes: [[along(th, 0, 0.08), along(th, 1), 0.075 * k]] };
      geo[ca] = { com: along(ca, 0.433), cap: [R[ca], along(ca, 1), 0.05 * k], shapes: [[along(ca, 0, 0.03), along(ca, 1, -0.02), 0.05 * k]] };
      const ball = R['ball_' + s];
      const heel = V(R[fo].x, 0.04 * k, R[fo].z - 0.06 * k), toe = V(ball.x, 0.035 * k, ball.z + 0.06 * k);
      geo[fo] = { com: heel.clone().lerp(toe, 0.45).setY(0.05 * k), cap: [heel, toe, 0.045 * k], shapes: [[heel, toe, 0.035 * k]] };
      this['grip_' + s] = R[ha].clone().lerp(tip, 0.55); // rope grip point (rest world)
    }
    // rest world → body local (relative to the COM) helper
    const toLocal = (b, pw) => pw.clone().sub(R[b.main]).applyQuaternion(RQ[b.main].clone().invert()).sub(b.com);
    for (const b of this.bodies) {
      const g = geo[b.name];
      b.com.copy(g.com).sub(R[b.main]).applyQuaternion(RQ[b.main].clone().invert());
      if (b.kin) b.com.set(0, 0, 0); // pelvis body sits on the pelvis joint
      for (const [a, c, r] of g.shapes) b.shapes.push({ a: toLocal(b, a), b: toLocal(b, c), r, wa: new THREE.Vector3(), wb: new THREE.Vector3(), long: a.distanceTo(c) > 0.2, anc: [new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3()], ancOn: [false, false, false] });
      // inertia (rest world) → local → inverse
      let Iw;
      const m = b.m;
      if (g.box) {
        const [w, h, d] = g.box;
        Iw = [m * (h * h + d * d) / 12, 0, 0, 0, m * (w * w + d * d) / 12, 0, 0, 0, m * (w * w + h * h) / 12];
      } else if (g.sphere) {
        const I = 0.4 * m * g.sphere * g.sphere * 1.3; Iw = [I, 0, 0, 0, I, 0, 0, 0, I];
      } else if (g.cap) {
        const [a, c, r] = g.cap, L = a.distanceTo(c), ax = c.clone().sub(a).normalize();
        const Ip = m * (3 * r * r + L * L) / 12, Ia = 0.5 * m * r * r;
        Iw = [];
        const comp = [ax.x, ax.y, ax.z];
        for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Iw.push(Ip * ((i === j ? 1 : 0) - comp[i] * comp[j]) + Ia * comp[i] * comp[j]);
      } else { Iw = [1, 0, 0, 0, 1, 0, 0, 0, 1]; }
      // small end bodies (hands, feet) get 2× inertia: the usual ragdoll trick against
      // jitter of tiny bodies squeezed between contacts and joints
      if (/^(hand|foot)_/.test(b.name)) Iw = Iw.map((x) => x * 2);
      b.Iperp = Math.max(Iw[0], Iw[4], Iw[8]); // ~ inertia across the segment (about its COM)
      // local = Rᵀ Iw R, R = rotation of restQ[main] (local → world)
      const Rm = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(RQ[b.main]));
      const Rt = Rm.clone().transpose();
      const Im = new THREE.Matrix3().set(...Iw);
      const Il = Rt.clone().multiply(Im).multiply(Rm);
      const e = Il.elements; // column-major
      const rowMajor = [e[0], e[3], e[6], e[1], e[4], e[7], e[2], e[5], e[8]];
      inv3(rowMajor, b.Ii);
    }

    // ---- joints: [parent, child, primary (flexion) axis in rest world, limits, tone group]
    const L = (a, b, t, box = false, pw = 2) => ({ a: [a[0] * DEG, a[1] * DEG], b: [b[0] * DEG, b[1] * DEG], t: [t[0] * DEG, t[1] * DEG], box, pw });
    const mir = (r) => [-r[1], -r[0]];
    const hinge = (u, c) => new THREE.Vector3().crossVectors(rig.restDir[u], rig.restDir[c]).normalize();
    const J = [
      ['pelvis', 'chest', X, L([-25, 50], [-30, 30], [-30, 30]), 'spine'],
      ['chest', 'head', X, L([-50, 50], [-35, 35], [-65, 65]), 'head'],
    ];
    for (const s of SIDES) {
      const m = s === 'l' ? (r) => r : mir;
      J.push(
        // shoulder: axis 1 (+) = extension (behind the body ≤ 50°), axis 2 (+) = abduction (left)
        ['chest', 'upperarm_' + s, X, L([-165, 50], m([-60, 135]), [-85, 85]), 'arms'],
        // elbow hinge: + = flexion; rest is already ~26° flexed
        ['upperarm_' + s, 'lowerarm_' + s, hinge('upperarm_' + s, 'lowerarm_' + s), L([-24, 118], [-10, 10], [-80, 80], true), 'arms'], // (±10°: carrying angle)
        ['lowerarm_' + s, 'hand_' + s, hinge('upperarm_' + s, 'lowerarm_' + s), L([-70, 75], [-30, 30], [-15, 15], false, 3), 'arms'],
        // hip: axis 1 (+) = extension, axis 2 (+) = abduction (left)
        // (squarish cone, power 4: a deeply flexed hip still abducts — the frog / tuck)
        ['pelvis', 'thigh_' + s, X, L([-120, 20], m([-20, 45]), [-35, 35], false, 4), 'legs'],
        // knee hinge: + = flexion, never sideways
        // (axis = the character's side axis, as the animators bend knees with rig.rel(+x);
        // the rest pose's 7° knee bend is too small to define the axis from)
        ['thigh_' + s, 'calf_' + s, X, L([-6, 145], [-4, 4], [-15, 15], true), 'legs'],
        // ankle: + = plantarflexion
        ['calf_' + s, 'foot_' + s, X, L([-25, 45], [-15, 15], [-22, 22], false, 3), 'legs'],
      );
    }
    this.joints = [];
    for (const [pn, cn, ax, lim, group] of J) {
      const p = this.B[pn], c = this.B[cn];
      const T = rig.restDir[c.main].clone();
      const a1 = ax.clone().addScaledVector(T, -ax.dot(T)).normalize();
      const a2 = new THREE.Vector3().crossVectors(T, a1);
      const J0 = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(T, a1, a2));
      const pBone = rig.parent[c.main];
      this.joints.push({
        p, c, pBone, lim, group,
        fRest: RQ[pBone].clone().invert().multiply(J0),           // joint frame in pBone's frame
        fc: RQ[c.main].clone().invert().multiply(J0),             // joint frame in the child's frame
        fp: new THREE.Quaternion(),                               // joint frame in the parent body's frame (per step)
        ap: new THREE.Vector3(), ac: c.com.clone().negate(),      // anchors (body local, from the COM)
        qt: new THREE.Quaternion(),                               // target relative rotation (joint frame)
        w: 0, cap: 0,
        boost: 1,
      });
    }
    // Drive strength: a drive turns the child about its COM and the joint then pulls the
    // COM back, undoing part of the turn; and a proximal joint carries the whole distal
    // chain. boost = I(subtree about the joint) / I(child about its COM) makes `ω` the
    // natural frequency of the whole distal chain about the joint (so tone means the same
    // sag everywhere).
    for (const j of this.joints) {
      const jp = R[j.c.main];
      let Isub = 0;
      j.sub = [];
      const visit = (body) => {
        Isub += body.Iperp + body.m * geo[body.name].com.distanceToSquared(jp);
        j.sub.push(body);
        for (const k of this.joints) if (k.p === body) visit(k.c);
      };
      visit(j.c);
      j.boost = Isub / j.c.Iperp;
    }
    this._tone = { legs: 0.3, arms: 0.3, spine: 0.3, head: 0.3 }; this._toneOn = false;
    this.jHand = SIDES.map((s) => this.joints.find((j) => j.c.name === 'hand_' + s));
    this.ropeBodies = SIDES.map((s) => this.B[(rig.exo ? 'lowerarm_' : 'hand_') + s]);
    if (rig.exo) for (const s of SIDES) this['grip_' + s].copy(rig.exo.restOutlet[s]);
    this.gripL = SIDES.map((s, i) => toLocal(this.ropeBodies[i], this['grip_' + s]));
    this.ankleL = SIDES.map((s) => this.B['foot_' + s].com.clone().negate());
    this.shoulderJ = SIDES.map((s) => this.joints.find((j) => j.c.name === 'upperarm_' + s));
    this.reach = SIDES.map((s) => rig.exo
      ? rig.len['upperarm_' + s] + this['grip_' + s].distanceTo(R['lowerarm_' + s])
      : rig.len['upperarm_' + s] + rig.len['lowerarm_' + s] + this['grip_' + s].distanceTo(R['hand_' + s]));

    // ---- self-collision pairs (shape index lists)
    const pairs = [];
    const add = (a, b) => pairs.push([this.B[a], this.B[b]]);
    for (const s of SIDES) {
      const o = s === 'l' ? 'r' : 'l';
      for (const seg of ['lowerarm_', 'hand_']) for (const t of ['chest', 'pelvis', 'head', 'thigh_l', 'thigh_r', 'calf_l', 'calf_r']) add(seg + s, t);
      add('upperarm_' + s, 'head'); add('upperarm_' + s, 'pelvis'); add('upperarm_' + s, 'thigh_' + s);
      for (const seg of ['calf_', 'foot_']) add(seg + s, 'chest'); // (thigh root vs belly = the groin fold: no pair)
      add('calf_' + s, 'pelvis'); add('foot_' + s, 'pelvis'); add('calf_' + s, 'head'); add('foot_' + s, 'head');
      add('calf_' + s, 'thigh_' + o); add('foot_' + s, 'calf_' + o); add('foot_' + s, 'thigh_' + o);
    }
    add('thigh_l', 'thigh_r'); add('calf_l', 'calf_r'); add('foot_l', 'foot_r');
    this.pairs = pairs;

    // ---- target alignment: the torso measure of the rest pose
    this._M0 = this._measure(rig.rest, new THREE.Quaternion());
    this._tgt = rig.newPose();   // aligned target
    this._off = {};              // merged bone rotation relative to its body (from the target)
    for (const b of this.bodies) for (const m of b.merge) this._off[m] = new THREE.Quaternion();
    this.pose = rig.newPose();   // output

    // ---- torso tracking
    this._pelStart = new THREE.Vector3(); this._pelQStart = new THREE.Quaternion();
    this._pelEnd = new THREE.Vector3(); this._pelQEnd = new THREE.Quaternion();
    this._lastT = new THREE.Vector3(); this._vT = new THREE.Vector3(); this._aT = new THREE.Vector3();
    this._lift = new THREE.Vector3(); this._g = new THREE.Vector3(0, -P.gravity, 0);
    this._kappa = P.dragK; this._still = 0; this._settle = 0;
    this._ready = false;
    this._pin = [new THREE.Vector3(), new THREE.Vector3()]; this._pinOn = [false, false];
    this._foot = [new THREE.Vector3(), new THREE.Vector3()]; this._footOn = [false, false];
    this.handErr = [0, 0]; // m: how far a pinned hand point was out of reach (clamped)
    this.contacts = 0;     // world contacts in the last substep
  }

  // torso frame measured on a pose: up = pelvis → neck, fwd = chest forward
  _measure(pose, out) {
    const up = _v1.subVectors(pose.p.neck_01, pose.p.pelvis);
    const f = _v2.copy(Z).applyQuaternion(_q1.copy(this.rig.restQ.spine_03).invert()).applyQuaternion(pose.q.spine_03);
    return frameFromUpFwd(up, f, out);
  }

  // align `target` to the physics torso → this._tgt (fk done); merged-bone offsets; joint frames
  _align(target, torso) {
    const rig = this.rig, T = this._tgt;
    T.copy(target); rig.fk(T);
    // G = F · M0 · M(target)⁻¹
    const M = this._measure(T, _q2);
    const G = _q1.copy(torso.q).multiply(this._M0).multiply(M.invert());
    T.pos.copy(torso.pos);
    for (const n of SEGMENTS) T.q[n].premultiply(G);
    rig.fk(T);
    for (const b of this.bodies) for (const m of b.merge) this._off[m].copy(T.q[b.main]).invert().multiply(T.q[m]);
    for (const j of this.joints) {
      const pm = j.p.main;
      // joint frame in the parent body's frame: (A[pMain]⁻¹ A[pBone]) · fRest
      j.fp.copy(T.q[pm]).invert().multiply(T.q[j.pBone]).multiply(j.fRest);
      j.ap.subVectors(T.p[j.c.main], T.p[pm]).applyQuaternion(_q3.copy(T.q[pm]).invert()).sub(j.p.com);
      // target relative rotation = (A[p]·fp)⁻¹ (A[c]·fc)
      j.qt.copy(T.q[pm]).multiply(j.fp).invert().multiply(_q3.copy(T.q[j.c.main]).multiply(j.fc));
    }
  }

  // ------------------------------------------------------------ public
  reset(pose, prevPose = pose, dt = 1 / 60) {
    const rig = this.rig;
    dt = Math.max(dt, 1e-3);
    for (const b of this.bodies) {
      b.q.copy(pose.q[b.main]);
      b.x.copy(b.com).applyQuaternion(b.q).add(pose.p[b.main]);
      _v1.copy(b.com).applyQuaternion(prevPose.q[b.main]).add(prevPose.p[b.main]);
      b.v.subVectors(b.x, _v1).divideScalar(dt);
      const e = _q1.copy(pose.q[b.main]).multiply(_q2.copy(prevPose.q[b.main]).conjugate());
      if (e.w < 0) { e.x = -e.x; e.y = -e.y; e.z = -e.z; e.w = -e.w; }
      b.w.set(e.x, e.y, e.z).multiplyScalar(2 / dt);
      b.xp.copy(b.x); b.qp.copy(b.q);
      for (const sh of b.shapes) sh.ancOn[0] = sh.ancOn[1] = sh.ancOn[2] = false;
    }
    this._lastT.copy(pose.pos);
    this._vT.subVectors(pose.pos, prevPose.pos).divideScalar(dt);
    this._aT.set(0, 0, 0); this._lift.set(0, 0, 0); this._kappa = this.P.dragK;
    this._ready = true; this._toneOn = false;
    this.pose.copy(pose); rig.fk(this.pose);
  }

  step(dt, target, opts) {
    const P = this.P, rig = this.rig, torso = opts.torso;
    dt = Math.min(Math.max(dt || 0, 1e-4), 1 / 30);
    const tp = torso.pos, tq = torso.q;
    if (!Number.isFinite(tp.x + tp.y + tp.z + tq.x + tq.y + tq.z + tq.w)) return this.pose; // bad input: hold
    this._align(target, torso);
    const T = this._tgt;

    // teleport / first frame / corrupted state → restart from the aligned target
    const jump = this._lastT.distanceTo(torso.pos);
    if (!this._ready || !(jump < P.teleport + 80 * dt) || !Number.isFinite(this.bodies[1].x.x)) {
      this.reset(T, T, dt);
    }

    // ---- torso velocity, acceleration → drag κ and lift
    const vT = _v8.subVectors(torso.pos, this._lastT).divideScalar(dt);
    const aNew = _v1.subVectors(vT, this._vT).divideScalar(dt);
    const sa = 1 - Math.exp(-dt / 0.12);
    if (aNew.lengthSq() < 1e6) this._aT.lerp(aNew, sa);
    this._vT.copy(vT); this._lastT.copy(torso.pos);
    const sp = vT.length(), g = P.gravity;
    const hands = opts.hands || null, feet = opts.feet || null;
    const roped = !!(hands && (hands[0] || hands[1]));
    if (sp > 6) {
      const aNg = _v2.copy(this._aT).sub(this._g);           // non-gravitational torso acceleration
      const vh = _v3.copy(vT).divideScalar(sp);
      const D = Math.min(Math.max(-aNg.dot(vh), 0), 1.2 * g);  // drag deceleration
      const sk = 1 - Math.exp(-dt / 0.5);
      this._kappa += (D / (sp * sp) - this._kappa) * sk;
      const perp = aNg.addScaledVector(vh, -aNg.dot(vh));     // ⊥ velocity: lift (or rope)
      if (roped || opts.lift === 0) perp.set(0, 0, 0);
      else { if (opts.lift != null) perp.multiplyScalar(opts.lift); const pl = perp.length(); if (pl > 2 * g) perp.multiplyScalar(2 * g / pl); }
      this._lift.lerp(perp.divideScalar(sp * sp), 1 - Math.exp(-dt / 0.25));
    } else {
      this._lift.multiplyScalar(Math.exp(-dt / 0.25));
    }
    const kap = (opts.drag != null ? opts.drag : this._kappa) * (1 + P.dragExtra);

    // ---- muscle stiffness per joint (tone smoothed per group)
    const tone = opts.tone || NO_TONE, ts = this._tone;
    for (const g in ts) {
      const tv = tone[g];
      const t = Math.min(1, Math.max(0, tv != null && tv === tv ? tv : 0.3));
      if (!this._toneOn) ts[g] = t;
      else ts[g] += (t - ts[g]) * (1 - Math.exp(-dt * (t > ts[g] ? P.toneUp : P.toneDown)));
    }
    this._toneOn = true;
    for (const j of this.joints) {
      const t = ts[j.group];
      if (j.group === 'spine') { j.w = P.spineW[0] + (P.spineW[1] - P.spineW[0]) * t; j.cap = P.spineCap; }
      else if (j.group === 'head') { j.w = Math.max(P.neckW0, P.wMax * t); j.cap = 0; }
      else { j.w = P.wMax * t; j.cap = 0; }
      j.damp = P.passiveDamp + 2 * (P.zeta + (P.zetaBraced - P.zeta) * t) * j.w;
    }

    // ---- pins
    for (let i = 0; i < 2; i++) {
      this._pinOn[i] = !!(hands && hands[i]);
      if (this._pinOn[i]) this._pin[i].copy(hands[i]);
      this._footOn[i] = !!(feet && feet[i]);
      if (this._footOn[i]) this._foot[i].copy(feet[i]);
    }

    // ---- kinematic pelvis path
    const pel = this.B.pelvis;
    this._pelStart.copy(pel.x); this._pelQStart.copy(pel.q);
    this._pelEnd.copy(T.pos); this._pelQEnd.copy(T.q.pelvis);
    pel.v.copy(vT);

    // settling: when the torso is still and every body is slow, damp hard (a body at
    // rest on the ground must not wobble on marginal contacts)
    let vmax = 0;
    for (let i = 1; i < this.bodies.length; i++) {
      const b = this.bodies[i];
      vmax = Math.max(vmax, _v1.subVectors(b.v, vT).length(), b.w.length() * 0.15);
    }
    this._vmax = vmax;
    this._still = sp < P.settleSpeed && vmax < P.settleSpeed * 5 ? this._still + dt : 0;
    this._settle = this._still > 0.25 ? P.settleDamp : 0;

    const n = Math.min(P.maxSubsteps, Math.max(2, Math.ceil(dt / P.maxSubstep)));
    const h = dt / n;
    for (let s = 1; s <= n; s++) this._substep(h, s / n, kap, this._vT);

    // ---- output pose
    const out = this.pose;
    out.pos.copy(torso.pos);
    for (const b of this.bodies) {
      out.q[b.main].copy(b.q);
      for (const m of b.merge) out.q[m].copy(b.q).multiply(this._off[m]);
    }
    out.q.pelvis.copy(T.q.pelvis);
    rig.fk(out);
    if (!Number.isFinite(out.p.hand_l.x + out.p.foot_r.y)) { this.reset(T, T, dt); out.copy(T); }
    return out;
  }

  // ------------------------------------------------------------ one substep
  _substep(h, f, kap, vT) {
    const P = this.P, bodies = this.bodies;
    const pel = this.B.pelvis;
    // kinematic pelvis
    pel.xp.copy(pel.x); pel.qp.copy(pel.q);
    pel.x.lerpVectors(this._pelStart, this._pelEnd, f);
    pel.q.slerpQuaternions(this._pelQStart, this._pelQEnd, f);
    // integrate
    const gy = -P.gravity, lift = this._lift;
    for (let i = 1; i < bodies.length; i++) {
      const b = bodies[i];
      b.xp.copy(b.x); b.qp.copy(b.q);
      const v = b.v, vl = v.length();
      let ax = -kap * vl * v.x + lift.x * vl * vl, ay = gy - kap * vl * v.y + lift.y * vl * vl, az = -kap * vl * v.z + lift.z * vl * vl;
      // keep the aerodynamic part sane (≤ 2.5 g)
      const am = Math.hypot(ax, ay - gy, az), cap = 2.5 * P.gravity;
      if (am > cap) { const k = cap / am; ax *= k; ay = gy + (ay - gy) * k; az *= k; }
      v.x += ax * h; v.y += ay * h; v.z += az * h;
      b.x.addScaledVector(v, h);
      addRot(b, b.w.x * h, b.w.y * h, b.w.z * h);
    }

    // ---- muscles (drives) and limits
    for (const j of this.joints) {
      const p = j.p, c = j.c;
      const qpF = _q1.copy(p.q).multiply(j.fp);                 // parent joint frame (world)
      // drive: child target orientation = qpF · qt · fc⁻¹
      const qT = _q2.copy(qpF).multiply(j.qt).multiply(_qi.copy(j.fc).conjugate());
      let ang = rotErr(qT, c.q);
      if (ang > 1e-6) {
        if (j.cap > 0 && ang > j.cap) { angCorr(c, p, _n, ang - j.cap, 1); ang = j.cap; }
        if (j.w > 0) { const wh = j.w * h, fr = Math.min(0.5, j.boost * (wh * wh) / (1 + wh * wh)); angCorr(c, p, _n, ang, fr); }
      }
    }
    this._limits();

    // ---- self collision
    for (let k = 0; k < this.pairs.length; k++) {
      const A = this.pairs[k][0], Bb = this.pairs[k][1];
      for (let ia = 0; ia < A.shapes.length; ia++) {
        const sa = A.shapes[ia];
        sa.wa.copy(sa.a).applyQuaternion(A.q).add(A.x); sa.wb.copy(sa.b).applyQuaternion(A.q).add(A.x);
        for (let ib = 0; ib < Bb.shapes.length; ib++) {
          const sb = Bb.shapes[ib];
          sb.wa.copy(sb.a).applyQuaternion(Bb.q).add(Bb.x); sb.wb.copy(sb.b).applyQuaternion(Bb.q).add(Bb.x);
          segSeg(sa.wa, sa.wb, sb.wa, sb.wb, _ca, _cb);
          const d = _cc.subVectors(_ca, _cb), dist = d.length(), rr = sa.r + sb.r;
          if (dist >= rr) continue;
          if (dist > 1e-6) d.divideScalar(dist); else d.set(0, 1, 0);
          // contact points on the surfaces
          _r1.copy(_ca).addScaledVector(d, -sa.r).sub(A.x);
          _r2.copy(_cb).addScaledVector(d, sb.r).sub(Bb.x);
          posCorr(A, _r1, Bb, _r2, _cd.copy(d).multiplyScalar(Math.min(rr - dist, P.selfMaxPush * h)), P.selfStiff);
        }
      }
    }

    // ---- joints (positional)
    this._joints();

    // ---- world contacts
    this._world();

    // ---- rope hands (hard) and feet (soft)
    for (let i = 0; i < 2; i++) {
      const hand = this.ropeBodies[i];
      if (this._pinOn[i]) {
        // clamp the pin to the arm's reach from the shoulder joint
        const sj = this.shoulderJ[i];
        const sh = _v3.copy(sj.ap).applyQuaternion(sj.p.q).add(sj.p.x);
        const tgt = _v4.subVectors(this._pin[i], sh);
        const dl = tgt.length(), reach = this.reach[i] * 0.985;
        this.handErr[i] = Math.max(0, dl - reach);
        if (dl > reach) tgt.multiplyScalar(reach / dl);
        tgt.add(sh);
        _r1.copy(this.gripL[i]).applyQuaternion(hand.q);
        const d = _v3.copy(tgt).sub(hand.x).sub(_r1);
        posCorr(hand, _r1, null, null, d, 1);
      } else this.handErr[i] = 0;
      if (this._footOn[i]) {
        const foot = bodies[i === 0 ? 8 : 14];
        _r1.copy(this.ankleL[i]).applyQuaternion(foot.q);
        const d = _v3.copy(this._foot[i]).sub(foot.x).sub(_r1);
        const wh = P.footW * h;
        posCorr(foot, _r1, null, null, d, (wh * wh) / (1 + wh * wh));
      }
    }
    // limits + joints once more so the chain ends connected and inside its limits
    for (let it = 0; it < 2; it++) { this._limits(); this._joints(); }

    // ---- velocities
    const ih = 1 / h;
    for (let i = 0; i < bodies.length; i++) {
      const b = bodies[i];
      b.v.subVectors(b.x, b.xp).multiplyScalar(ih);
      const e = _q1.copy(b.q).multiply(_q2.copy(b.qp).conjugate());
      const sg = e.w < 0 ? -2 * ih : 2 * ih;
      b.w.set(e.x * sg, e.y * sg, e.z * sg);
    }
    // joint damping: the relative angular velocity of the child is taken out of the
    // whole distal chain as a rigid turn about the joint (Δω, Δv = Δω × r), so it slows
    // the limb's swing and not just the child's spin about its own centre. (Parents run
    // first; a chain turned rigidly keeps the relative velocities of its inner joints.)
    for (const j of this.joints) {
      const p = j.p, c = j.c;
      const wr = _v1.subVectors(c.w, p.w);
      if (wr.lengthSq() < 1e-12) continue;
      const dw = wr.multiplyScalar(-(1 - Math.exp(-j.damp * h)));
      const piv = _v2.copy(j.ap).applyQuaternion(p.q).add(p.x);
      for (let k = 0; k < j.sub.length; k++) {
        const b = j.sub[k];
        b.w.add(dw);
        b.v.add(_v3.crossVectors(dw, _v4.subVectors(b.x, piv)));
      }
    }
    // safety clamps; bodies touching the world lose a little energy (rolling
    // resistance / soft tissue) so a body at rest settles instead of jittering
    const cd = Math.exp(-P.contactDamp * h), sd = Math.exp(-this._settle * h);
    for (let i = 1; i < bodies.length; i++) {
      const b = bodies[i];
      if (b.touch) { b.w.multiplyScalar(cd); b.v.sub(vT).multiplyScalar(cd).add(vT); }
      if (this._settle > 0) { b.w.multiplyScalar(sd); b.v.sub(vT).multiplyScalar(sd).add(vT); }
      const rv = _v1.subVectors(b.v, vT), rl = rv.length();
      if (rl > P.maxRelSpeed) b.v.copy(vT).addScaledVector(rv, P.maxRelSpeed / rl);
      const wl = b.w.length();
      if (wl > P.maxSpin) b.w.multiplyScalar(P.maxSpin / wl);
    }
  }

  _limits() {
    for (const j of this.joints) {
      const p = j.p, c = j.c;
      // relative rotation in the joint frame, swing-twist clamped
      _q1.copy(p.q).multiply(j.fp);
      const rel = _q2.copy(_q1).conjugate().multiply(_q3.copy(c.q).multiply(j.fc));
      if (clampRel(rel, j.lim, _q2)) {
        const qC = _q1.multiply(_q2).multiply(_qi.copy(j.fc).conjugate());
        const a = rotErr(_q2.copy(qC), c.q);
        if (a > 1e-7) angCorr(c, p, _n, a, 1);
      }
    }
  }

  _joints() {
    for (const j of this.joints) {
      const p = j.p, c = j.c;
      _r1.copy(j.ap).applyQuaternion(p.q);
      _r2.copy(j.ac).applyQuaternion(c.q);
      // d = p_parent − p_child: move the child's anchor onto the parent's
      const d = _v2.copy(p.x).add(_r1).sub(c.x).sub(_r2);
      posCorr(c, _r2, p, _r1, d, 1);
    }
  }

  _world() {
    const bodies = this.bodies, world = this.world, mu = this.P.friction, mus = this.P.staticFriction;
    let nc = 0;
    for (let i = 1; i < bodies.length; i++) {
      const b = bodies[i];
      b.touch = false;
      if (i === 1) continue; // the chest is the physics torso's (its S particle meets the world)
      for (let si = 0; si < b.shapes.length; si++) {
        const sh = b.shapes[si];
        const ns = sh.long ? 3 : (sh.a.distanceToSquared(sh.b) > 1e-6 ? 2 : 1);
        for (let k = 0; k < ns; k++) {
          const t = ns === 1 ? 0 : k / (ns - 1);
          const lc = _v4.copy(sh.a).lerp(sh.b, t);           // sample centre, body local
          const c = _v5.copy(lc).applyQuaternion(b.q).add(b.x);
          const r = sh.r;
          // ground
          let depth = r - c.y, nx = 0, ny = 1, nz = 0;
          if (world && world.query) {
            const list = world.query(c.x, c.z);
            for (let q = 0; q < list.length; q++) {
              const bx = list[q], mn = bx.min, mx = bx.max;
              if (c.x <= mn.x - r || c.x >= mx.x + r || c.y <= mn.y - r || c.y >= mx.y + r || c.z <= mn.z - r || c.z >= mx.z + r) continue;
              const px = Math.max(mn.x, Math.min(c.x, mx.x)), py = Math.max(mn.y, Math.min(c.y, mx.y)), pz = Math.max(mn.z, Math.min(c.z, mx.z));
              let dx = c.x - px, dy = c.y - py, dz = c.z - pz;
              const dl = Math.hypot(dx, dy, dz);
              let dd;
              if (dl > 1e-7) { dd = r - dl; dx /= dl; dy /= dl; dz /= dl; }
              else { // centre inside the box: nearest face
                const f = [c.x - mn.x, mx.x - c.x, c.y - mn.y, mx.y - c.y, c.z - mn.z, mx.z - c.z];
                let m = 3; for (let u = 0; u < 6; u++) if (f[u] < f[m]) m = u;
                dd = f[m] + r; dx = m === 0 ? -1 : m === 1 ? 1 : 0; dy = m === 2 ? -1 : m === 3 ? 1 : 0; dz = m === 4 ? -1 : m === 5 ? 1 : 0;
              }
              if (dd > depth) { depth = dd; nx = dx; ny = dy; nz = dz; }
            }
          }
          if (depth <= 0) { sh.ancOn[k] = false; continue; }
          nc++; b.touch = true;
          const n = _v6.set(nx, ny, nz);
          // contact point on the surface (body offset from the COM)
          const r1 = _r1.copy(c).addScaledVector(n, -r).sub(b.x);
          const lamN = posCorr(b, r1, null, null, _v7.copy(n).multiplyScalar(depth), 1);
          // positional Coulomb friction on the body-fixed point under the sphere
          // (lc − q⁻¹·n·r). Static: it is pulled back to where it first touched (a
          // persistent anchor, so tiny per-substep slips can't add up to a creep);
          // sliding: kinetic friction against this substep's slip, anchor follows.
          const cl = _v8.copy(n).applyQuaternion(_qi.copy(b.q).conjugate()).multiplyScalar(-r).add(lc);
          const pNow = _v7.copy(cl).applyQuaternion(b.q).add(b.x);
          if (!sh.ancOn[k]) { sh.anc[k].copy(cl).applyQuaternion(b.qp).add(b.xp); sh.ancOn[k] = true; }
          const dp = pNow.sub(sh.anc[k]);
          dp.addScaledVector(n, -dp.dot(n));
          const sl = dp.length();
          _r1.copy(lc).applyQuaternion(b.q).addScaledVector(n, -r);
          if (sl < 1e-9) continue;
          const wt = genW(b, _r1, _v3.copy(dp).divideScalar(sl));
          const lamT = sl / Math.max(wt, 1e-9);
          if (lamT <= mus * lamN && sl < 0.002) posCorr(b, _r1, null, null, dp.multiplyScalar(-1), 1);
          else {
            posCorr(b, _r1, null, null, dp.multiplyScalar(-1), (mu * lamN) / lamT);
            sh.anc[k].copy(lc).applyQuaternion(b.q).add(b.x).addScaledVector(n, -r);
          }
        }
      }
    }
    this.contacts = nc;
  }
}

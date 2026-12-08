// Rig: the skinned MaleBase model (UE5 mannequin skeleton) and a small pose toolkit
// shared by the animators (locomotion, air / rope poses) and the ragdoll.
//
// CONVENTIONS — read these before writing a pose
//   * Character frame: X = SIDE = up × fwd (this points to the MODEL'S LEFT: *_l bones
//     sit at +X), Y = UP, Z = FWD (where the chest faces). The model's rest pose is an
//     A-pose standing at the origin facing +Z, feet on y = 0, already scaled (rig.k) so
//     its leg (thigh + shin) is as long as the physics leg. In the game code the same
//     X axis is called `right` (right = up × fwd) — it is the model's left side.
//   * A Pose holds WORLD-space data for the SEGMENTS below:
//       pose.pos     pelvis joint position (world)
//       pose.q[name] bone world rotation (Quaternion). The bone's rest world rotation is
//                    rig.restQ[name]; a body turned by frame quaternion F with every
//                    joint at rest has pose.q[name] = F · restQ[name].
//       pose.p[name] joint world positions, filled by rig.fk(pose).
//   * Easiest way to author a pose: rig.fromRel(pose, rootPos, rootQ, R), where R[name]
//     is a joint rotation expressed in the character frame axes *as if every parent
//     were at rest* (so a hip flexion is a rotation about X whatever the spine does),
//     accumulated down the chain. Rotation about +X by +θ turns +Y toward +Z and -Y
//     toward -Z: a downward-pointing leg swings BACKWARD (hip flexion = negative),
//     a knee bends with a POSITIVE angle on the calf, an upward segment (spine, neck)
//     bends FORWARD with a positive angle, an arm hanging down swings forward with a
//     negative angle. See rig.rel() for a shorthand. Verified: R = { thigh_l: rel(-1.2),
//     calf_l: rel(1.4) } gives a raised knee, shin hanging down.
//   * Then adjust with rig.aim / rig.ik2 (world space), call rig.fk, and finally
//     rig.apply(pose) to write it to the bones.
//   * Bones not in SEGMENTS (fingers, twist bones, face) keep their rest rotation
//     relative to their parent, unless you set them through rig.B directly after apply.
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

// parents always before children
export const SEGMENTS = [
  'pelvis', 'spine_01', 'spine_02', 'spine_03', 'neck_01', 'head',
  'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l',
  'clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r',
  'thigh_l', 'calf_l', 'foot_l', 'ball_l',
  'thigh_r', 'calf_r', 'foot_r', 'ball_r',
];
// the bone each segment points at (for its length / rest direction)
export const CHILD = {
  pelvis: 'spine_01', spine_01: 'spine_02', spine_02: 'spine_03', spine_03: 'neck_01', neck_01: 'head',
  clavicle_l: 'upperarm_l', upperarm_l: 'lowerarm_l', lowerarm_l: 'hand_l', hand_l: 'middle_01_l',
  clavicle_r: 'upperarm_r', upperarm_r: 'lowerarm_r', lowerarm_r: 'hand_r', hand_r: 'middle_01_r',
  thigh_l: 'calf_l', calf_l: 'foot_l', foot_l: 'ball_l',
  thigh_r: 'calf_r', calf_r: 'foot_r', foot_r: 'ball_r',
};
export const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);

const _v = new THREE.Vector3(), _w = new THREE.Vector3(), _x = new THREE.Vector3();
const _q = new THREE.Quaternion(), _q2 = new THREE.Quaternion();
const _m = new THREE.Matrix4(), _m2 = new THREE.Matrix4();
const _ikN = new THREE.Vector3(), _ikMid = new THREE.Vector3(), _ikEnd = new THREE.Vector3(), _ikRb = new THREE.Vector3(), _ikD = new THREE.Vector3();

export class Pose {
  constructor() {
    this.pos = new THREE.Vector3();
    this.q = {}; this.p = {};
    for (const n of SEGMENTS) { this.q[n] = new THREE.Quaternion(); this.p[n] = new THREE.Vector3(); }
  }
  copy(o) {
    this.pos.copy(o.pos);
    for (const n of SEGMENTS) { this.q[n].copy(o.q[n]); this.p[n].copy(o.p[n]); }
    return this;
  }
  // this = a → b by t (rotations slerped, positions lerped; call rig.fk after if you
  // need exact joint positions)
  blend(a, b, t) {
    this.pos.lerpVectors(a.pos, b.pos, t);
    for (const n of SEGMENTS) { this.q[n].slerpQuaternions(a.q[n], b.q[n], t); this.p[n].lerpVectors(a.p[n], b.p[n], t); }
    return this;
  }
}

// quaternion of the frame with columns (side, up, fwd); side = up × fwd
export function frameQ(side, up, fwd, out = new THREE.Quaternion()) {
  return out.setFromRotationMatrix(_m.makeBasis(side, up, fwd));
}
// frame quaternion from up + forward (forward is orthogonalised against up)
export function frameFromUpFwd(up, fwd, out = new THREE.Quaternion()) {
  const u = _v.copy(up).normalize();
  const f = _w.copy(fwd).addScaledVector(u, -fwd.dot(u));
  if (f.lengthSq() < 1e-8) f.set(0, 0, 1).addScaledVector(u, -u.z);
  f.normalize();
  const s = _x.crossVectors(u, f);
  return out.setFromRotationMatrix(_m.makeBasis(s, u, f));
}

export class Rig {
  // Loads the model into `scene`; resolves to a ready Rig. legLength: physics leg (m).
  static load(url, scene, legLength) {
    return new Promise((resolve, reject) => {
      new GLTFLoader().load(url, (gltf) => resolve(new Rig(gltf, scene, legLength)), undefined, reject);
    });
  }

  constructor(gltf, scene, legLength) {
    this.root = new THREE.Group();
    this.root.name = 'character';
    this.model = gltf.scene;
    this.model.traverse((o) => {
      if (o.isMesh) { o.castShadow = true; o.receiveShadow = false; o.frustumCulled = false; }
    });
    this.root.add(this.model);
    scene.add(this.root);
    this.B = {};
    this.model.traverse((o) => { if (o.isBone) this.B[o.name] = o; });
    for (const n of SEGMENTS) if (!this.B[n]) throw new Error('rig: missing bone ' + n);

    // scale so thigh + shin = the physics leg
    this.root.updateMatrixWorld(true);
    const wp = (n) => this.B[n].getWorldPosition(new THREE.Vector3());
    const leg = wp('thigh_l').distanceTo(wp('calf_l')) + wp('calf_l').distanceTo(wp('foot_l'));
    this.k = legLength / leg;
    this.root.scale.setScalar(this.k);
    this.root.updateMatrixWorld(true);

    this.parent = {}; this.restQ = {}; this.restP = {}; this.localOff = {}; this.len = {}; this.restDir = {};
    this.restLocalQ = {}; // every bone's rest local rotation (for resets)
    this.model.traverse((o) => { if (o.isBone) this.restLocalQ[o.name] = o.quaternion.clone(); });
    for (const n of SEGMENTS) {
      let p = this.B[n].parent;
      while (p && !SEGMENTS.includes(p.name)) p = p.parent;
      this.parent[n] = p && p.isBone ? p.name : null;
      this.restQ[n] = this.B[n].getWorldQuaternion(new THREE.Quaternion());
      this.restP[n] = wp(n);
    }
    for (const n of SEGMENTS) {
      const par = this.parent[n];
      if (par) this.localOff[n] = this.restP[n].clone().sub(this.restP[par]).applyQuaternion(this.restQ[par].clone().invert());
      const c = CHILD[n] && this.B[CHILD[n]] ? wp(CHILD[n]) : null;
      if (c) { this.len[n] = c.distanceTo(this.restP[n]); this.restDir[n] = c.sub(this.restP[n]).normalize(); }
    }
    // the tip of the hand (middle finger base) and of the foot (ball) in the bone's local frame
    this.tipOff = {};
    for (const n of ['hand_l', 'hand_r', 'foot_l', 'foot_r', 'head']) {
      const c = n === 'head' ? this.restP.head.clone().add(new THREE.Vector3(0, 0.12 * this.k, 0)) : wp(CHILD[n]);
      this.tipOff[n] = c.sub(this.restP[n]).applyQuaternion(this.restQ[n].clone().invert());
    }
    this.pelvisHeight = this.restP.pelvis.y; // rest pelvis height over the floor
    this.ankleHeight = this.restP.foot_l.y;  // rest ankle height over the floor
    this.rest = this.newPose();
    for (const n of SEGMENTS) this.rest.q[n].copy(this.restQ[n]);
    this.rest.pos.copy(this.restP.pelvis);
    this.fk(this.rest);
    this._acc = {};
    for (const n of SEGMENTS) this._acc[n] = new THREE.Quaternion();
    // finger flexion axes, taken at rest (world): along the knuckle line, signed so a
    // positive curl closes the hand toward the palm (index → pinky for the left hand)
    this._restWQ = {};
    this.model.traverse((o) => { if (o.isBone) this._restWQ[o.name] = o.getWorldQuaternion(new THREE.Quaternion()); });
    this._knuckleAx = {};
    for (const sd of ['l', 'r']) {
      const a = this.B[`index_01_${sd}`], b = this.B[`pinky_01_${sd}`];
      const ax = new THREE.Vector3(0, 0, sd === 'l' ? -1 : 1);
      if (a && b) {
        const k = wp(`index_01_${sd}`).sub(wp(`pinky_01_${sd}`)).normalize();
        if (k.dot(ax) < 0) k.negate();
        ax.copy(k);
      }
      this._knuckleAx[sd] = ax;
    }
  }

  newPose() { return new Pose(); }

  // Joint world positions from pose.pos + pose.q.
  fk(pose) {
    for (const n of SEGMENTS) {
      const par = this.parent[n];
      if (!par) pose.p[n].copy(pose.pos);
      else pose.p[n].copy(this.localOff[n]).applyQuaternion(pose.q[par]).add(pose.p[par]);
    }
    return pose;
  }

  // World position of a point given in a segment's rest-local frame (e.g. rig.tipOff.hand_l).
  point(pose, name, localOff, out = new THREE.Vector3()) {
    return out.copy(localOff).applyQuaternion(pose.q[name]).add(pose.p[name]);
  }

  // Pose from relative joint rotations (see the header). R: { name: Quaternion }, any
  // missing = identity. rootQ: the character frame (frameQ / frameFromUpFwd).
  // rootPos: pelvis world position. Fills q and p.
  fromRel(pose, rootPos, rootQ, R = {}) {
    pose.pos.copy(rootPos);
    for (const n of SEGMENTS) {
      const par = this.parent[n];
      const acc = this._acc[n];
      if (par) acc.copy(this._acc[par]); else acc.identity();
      if (R[n]) acc.multiply(R[n]);
      pose.q[n].copy(rootQ).multiply(acc).multiply(this.restQ[n]);
    }
    return this.fk(pose);
  }

  // Shorthand for a relative rotation: rig.rel(x, y, z) = Euler XYZ (radians) in the
  // character frame axes (X = side/model-left, Y = up, Z = fwd).
  rel(x = 0, y = 0, z = 0, out = new THREE.Quaternion()) {
    return out.setFromEuler(new THREE.Euler(x, y, z, 'XYZ'));
  }

  // Turn segment `name` (world) so its rest direction lies along `dir` and its rest
  // side `restSide` (a character-frame direction, e.g. Z for a knee) turns toward
  // `side` (world). Children are NOT moved: call fk after a chain of edits.
  aim(pose, name, dir, side, restSide) {
    const rd = this.restDir[name];
    const basis = (a, b, m) => {
      const x = _v.copy(a).normalize();
      const y = _w.copy(b).addScaledVector(x, -b.dot(x));
      if (y.lengthSq() < 1e-10) y.copy(Math.abs(x.y) < 0.9 ? Y : Z).addScaledVector(x, -(Math.abs(x.y) < 0.9 ? x.y : x.z));
      y.normalize();
      return m.makeBasis(x, y, _x.crossVectors(x, y));
    };
    basis(rd, restSide, _m2);
    basis(dir, side, _m);
    _m.multiply(_m2.transpose());
    pose.q[name].setFromRotationMatrix(_m).multiply(this.restQ[name]);
    return pose;
  }

  // Two-bone IK on a pose (world): a = upper segment (thigh / upperarm), b = lower
  // (calf / lowerarm); the end joint (foot / hand) reaches `target` (clamped to
  // reach), the middle joint bending toward `pole` (world direction the knee / elbow
  // points). Keeps the end segment's world rotation. Calls fk.
  ik2(pose, a, b, target, pole) {
    this.fk(pose);
    const root = pose.p[a];
    const la = this.len[a], lb = this.len[b];
    const u = _v.subVectors(target, root);
    const d = Math.min(Math.max(u.length(), 1e-4 + Math.abs(la - lb)), (la + lb) * 0.9995);
    u.normalize();
    const x = (la * la - lb * lb + d * d) / (2 * d);
    const y = Math.sqrt(Math.max(0, la * la - x * x));
    // (module scratch, not allocated per call; aim() clobbers _v/_w/_x so these are separate)
    const n = _ikN.copy(pole).addScaledVector(u, -pole.dot(u));
    if (n.lengthSq() < 1e-8) n.copy(Math.abs(u.y) < 0.9 ? Y : Z).addScaledVector(u, -u.dot(Math.abs(u.y) < 0.9 ? Y : Z));
    n.normalize();
    const mid = _ikMid.copy(root).addScaledVector(u, x).addScaledVector(n, y);
    const end = _ikEnd.copy(root).addScaledVector(u, d);
    const rb = a.startsWith('thigh') ? _ikRb.copy(Z) : _ikRb.set(0, 0, -1); // knees point forward, elbows back at rest
    this.aim(pose, a, _ikD.subVectors(mid, root), n, rb);
    this.aim(pose, b, _ikD.subVectors(end, mid), n, rb);
    return this.fk(pose);
  }

  // Write a pose to the bones (pelvis position + every segment's rotation).
  apply(pose) {
    const pel = this.B.pelvis;
    pel.parent.updateMatrixWorld(true);
    pel.position.copy(pose.pos);
    pel.parent.worldToLocal(pel.position);
    for (const n of SEGMENTS) {
      const bone = this.B[n];
      bone.parent.getWorldQuaternion(_q2);
      bone.quaternion.copy(_q2.invert()).multiply(pose.q[n]);
      bone.updateMatrixWorld(true);
    }
  }

  // Curl every finger of one hand: amount 0 = open (rest), 1 = fist. Optional thumb.
  grip(side, amount, thumb = amount) {
    const fingers = ['index', 'middle', 'ring', 'pinky'];
    for (const f of fingers) for (let j = 1; j <= 3; j++) this._curl(`${f}_0${j}_${side}`, amount * (j === 1 ? 1.25 : 1.45));
    for (let j = 2; j <= 3; j++) this._curl(`thumb_0${j}_${side}`, thumb * 0.7);
  }
  _curl(name, ang) {
    const bone = this.B[name];
    if (!bone) return;
    // bend about the bone's own local axis that is closest to the hand's side axis
    if (!this._curlAxis) this._curlAxis = {};
    let ax = this._curlAxis[name];
    if (!ax) {
      const side = name.endsWith('_l') ? 1 : -1;
      // world rest: fingers curl about the knuckle line (toward the palm); the thumb about
      // the old axis. Expressed in the bone's local frame from its REST world rotation
      // (not the current pose, which may already be posed when grip is first called).
      const qw = this._restWQ[name].clone();
      const w = name.startsWith('thumb') ? new THREE.Vector3(0, 0, -side) : this._knuckleAx[side > 0 ? 'l' : 'r'];
      ax = w.clone().applyQuaternion(qw.invert()).normalize();
      this._curlAxis[name] = ax;
    }
    bone.quaternion.copy(this.restLocalQ[name]).multiply(_q.setFromAxisAngle(ax, ang));
  }
}

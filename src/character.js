// Visual skin over the 6-particle body. Purely cosmetic: nothing here feeds back into physics.
//
// The physics has one foot point sliding at run speed. On top of it this draws:
//   * a gait with planted feet: each foot is locked to the ground while it
//     carries the body and swings to where the body will be when it lands,
//     driven by a stride clock whose cadence, stride length and ground-contact
//     share (duty factor) follow the speed — walk → jog → run → sprint;
//   * idle stepping: standing still the feet shuffle back under the hips when
//     you turn or stop off-balance;
//   * posture: knees soft, hips bobbing, the torso leaning with speed and
//     acceleration and banking into turns, shoulders counter-rotating, elbows bent;
//   * flight: a stride jump off the ground, legs reaching for the floor just
//     before touchdown (one ray down);
//   * landings: the physics legs flex on impact; the squat is drawn from that
//     (hips back, chest over the knees, arms out front), a heavy landing plants
//     a hand, and a hard landing on the move is drawn as a forward roll.
// Switching between these (ground ↔ air ↔ rope …) blends the feet and hands
// from where they were drawn last, so nothing pops.
import * as THREE from 'three';
import { S, C, B, H, F, A } from './physics.js';

const Y = new THREE.Vector3(0, 1, 0);
const THIGH = 0.48, SHIN = 0.48, LEG = THIGH + SHIN;
const UARM = 0.3, FARM = 0.31, ARM = UARM + FARM;
const ANKLE = 0.08;    // ankle height over the floor (shoe sole on the floor)
const FOOT_R = 0.1;    // physics foot radius: F sits this high over the floor
const HIP_W = 0.1;     // hip joint half-width
const V = () => new THREE.Vector3();
const clamp = THREE.MathUtils.clamp, lerp = THREE.MathUtils.lerp;
const smooth = (x, a, b) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const damp = (dt, rate) => 1 - Math.exp(-dt * rate);
const frac = (x) => x - Math.floor(x);
// piecewise-linear [x, y] table
const table = (t, x) => {
  if (x <= t[0][0]) return t[0][1];
  for (let i = 1; i < t.length; i++) {
    if (x <= t[i][0]) { const [x0, y0] = t[i - 1], [x1, y1] = t[i]; return y0 + (y1 - y0) * (x - x0) / (x1 - x0); }
  }
  return t[t.length - 1][1];
};
// distance a foot travels under the body while planted (m), by speed (m/s)
const STANCE_LEN = [[0, 0.35], [1, 0.7], [1.6, 0.85], [3, 0.92], [5, 1.0], [7, 1.05], [10, 1.15]];
// share of the stride cycle each foot is on the ground: > 0.5 walking, < 0.5 running (flight phase)
const DUTY = [[0, 0.65], [1.6, 0.6], [2.6, 0.45], [4, 0.34], [7, 0.25], [10, 0.21]];

export class CharacterView {
  constructor(scene, world = null) {
    this.scene = scene;
    this.world = world; // optional: ground probes for foot placement and landing anticipation
    const suit = new THREE.MeshStandardMaterial({ color: '#2a3140', roughness: 0.55 });
    const accent = new THREE.MeshStandardMaterial({ color: '#ff8a1f', roughness: 0.4 });
    const visor = new THREE.MeshStandardMaterial({ color: '#9fe3ff', roughness: 0.15, metalness: 0.3, emissive: '#1a4a60' });
    const mk = (geo, mat) => {
      const m = new THREE.Mesh(geo, mat);
      m.castShadow = true;
      scene.add(m);
      return m;
    };
    this.torso = mk(new THREE.CapsuleGeometry(0.16, 0.28, 6, 14), suit);
    this.torso.matrixAutoUpdate = false;
    this.belt = mk(new THREE.CylinderGeometry(0.17, 0.17, 0.06, 14), accent);
    this.belt.matrixAutoUpdate = false;
    this.head = mk(new THREE.SphereGeometry(0.12, 16, 12), suit);
    this.visor = mk(new THREE.BoxGeometry(0.17, 0.06, 0.06), visor);
    this.visor.matrixAutoUpdate = false;
    const thighGeo = new THREE.CapsuleGeometry(0.08, 1, 4, 10);
    const shinGeo = new THREE.CapsuleGeometry(0.068, 1, 4, 10);
    const uarmGeo = new THREE.CapsuleGeometry(0.06, 1, 4, 10);
    const farmGeo = new THREE.CapsuleGeometry(0.052, 1, 4, 10);
    this.thighs = [mk(thighGeo, suit), mk(thighGeo, suit)];
    this.shins = [mk(shinGeo, suit), mk(shinGeo, suit)];
    this.uarms = [mk(uarmGeo, suit), mk(uarmGeo, suit)];
    this.farms = [mk(farmGeo, suit), mk(farmGeo, suit)];
    this.shoes = [mk(new THREE.BoxGeometry(0.11, 0.08, 0.24), accent), mk(new THREE.BoxGeometry(0.11, 0.08, 0.24), accent)];
    this.gloves = [mk(new THREE.SphereGeometry(0.065, 10, 8), accent), mk(new THREE.SphereGeometry(0.065, 10, 8), accent)];
    for (const s of this.shoes) s.matrixAutoUpdate = false;

    // wingsuit membranes: arm wings (shoulder–hand–hip–knee) and the leg wing (crotch–feet)
    const wg = new THREE.BufferGeometry();
    wg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(5 * 3 * 3), 3));
    this.wingMesh = new THREE.Mesh(wg, new THREE.MeshStandardMaterial({ color: '#ff8a1f', roughness: 0.6, side: THREE.DoubleSide }));
    this.wingMesh.castShadow = true;
    this.wingMesh.frustumCulled = false;
    this.wingMesh.visible = false;
    scene.add(this.wingMesh);
    this.wingAmt = 0;
    this.curlAmt = 0;

    // parachute: a bent ram-air canopy with orange/white cells + 4 line groups
    const cg = new THREE.BoxGeometry(8, 0.45, 2.8, 16, 1, 1).toNonIndexed();
    const cp = cg.attributes.position, cc = new Float32Array(cp.count * 3);
    const orange = new THREE.Color('#ff8a1f'), white = new THREE.Color('#f4f1ea');
    for (let k = 0; k < cp.count; k += 3) { // colour per triangle by span cell
      const cx = (cp.getX(k) + cp.getX(k + 1) + cp.getX(k + 2)) / 3;
      const col = Math.floor((cx + 4) / 1) % 2 ? white : orange;
      for (let j = 0; j < 3; j++) col.toArray(cc, (k + j) * 3);
    }
    for (let k = 0; k < cp.count; k++) cp.setY(k, cp.getY(k) - 0.06 * cp.getX(k) ** 2); // arc
    cg.setAttribute('color', new THREE.BufferAttribute(cc, 3));
    cg.computeVertexNormals();
    this.canopy = new THREE.Mesh(cg, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.7, side: THREE.DoubleSide }));
    this.canopy.matrixAutoUpdate = false;
    this.canopy.castShadow = true;
    this.canopy.frustumCulled = false;
    this.canopy.visible = false;
    const lg2 = new THREE.BufferGeometry();
    lg2.setAttribute('position', new THREE.BufferAttribute(new Float32Array(8 * 3), 3));
    this.chuteLines = new THREE.LineSegments(lg2, new THREE.LineBasicMaterial({ color: '#e8e6e1', transparent: true, opacity: 0.7 }));
    this.chuteLines.frustumCulled = false;
    this.chuteLines.visible = false;
    scene.add(this.canopy, this.chuteLines);
    this._cm = new THREE.Matrix4(); this._cu = V(); this._cfw = V(); this._crt = V(); this._cc = V(); this._ck = V();
    this.knees = [V(), V()]; this.feet = [V(), V()]; this.hips = [V(), V()];

    // Ropes. Each is drawn as a polyline anchor → wraps → (sagging free part) → hand:
    // thin cylinders for shading + a line (always ≥ 1 px at distance).
    // Slack: when the free rope is longer than the gap, it's drawn hanging as a
    // catenary of that length (the physics rope has no weight, so this is visual).
    // Length marks are fixed to the rope, counted from the anchor: a band every
    // metre, a bigger orange one every 5 m. Climbing pulls you up past them, so
    // they stream through your hands at your climbing speed. Far away the
    // line carries the same scale as alternating 1 m dashes.
    const MAXPTS = 48, MAXMARK = 160;
    this.MAXPTS = MAXPTS; this.MAXMARK = MAXMARK;
    const ropeMat = new THREE.MeshStandardMaterial({ color: '#f4f1ea', roughness: 0.6, emissive: '#333' });
    const cylGeo = new THREE.CylinderGeometry(0.025, 0.025, 1, 6);
    const markGeo = new THREE.CylinderGeometry(0.04, 0.04, 0.07, 8);
    const markMat = new THREE.MeshStandardMaterial({ roughness: 0.5 });
    const markDark = new THREE.Color('#2a3140'), markHot = new THREE.Color('#ff8a1f');
    const dashMat = new THREE.LineDashedMaterial({ color: '#ff8a1f', dashSize: 1, gapSize: 1, transparent: true, opacity: 0.95 });
    this.ropes = [0, 1].map(() => {
      const segs = new THREE.InstancedMesh(cylGeo, ropeMat, MAXPTS);
      segs.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
      segs.castShadow = true; segs.frustumCulled = false; segs.count = 0;
      const lg = new THREE.BufferGeometry();
      lg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAXPTS * 3), 3));
      const line = new THREE.Line(lg, new THREE.LineBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.8 }));
      line.frustumCulled = false;
      const knot = new THREE.Mesh(new THREE.SphereGeometry(0.12, 10, 8), accent);
      const marks = new THREE.InstancedMesh(markGeo, markMat, MAXMARK);
      marks.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
      for (let k = 0; k < MAXMARK; k++) marks.setColorAt(k, (k + 1) % 5 === 0 ? markHot : markDark); // mark k sits k+1 m from the anchor
      marks.count = 0;
      marks.frustumCulled = false;
      const dg = new THREE.BufferGeometry();
      dg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAXPTS * 3), 3));
      dg.setAttribute('lineDistance', new THREE.BufferAttribute(new Float32Array(MAXPTS), 1));
      const dash = new THREE.Line(dg, dashMat);
      dash.frustumCulled = false;
      dash.renderOrder = 1;
      scene.add(segs, line, knot, marks, dash);
      return { segs, line, knot, marks, dash };
    });
    this._pts = Array.from({ length: MAXPTS }, V);
    this._q = new THREE.Quaternion();
    this._mm = new THREE.Matrix4();
    this._ms = [new THREE.Vector3(1, 1, 1), new THREE.Vector3(1.3, 2.2, 1.3)];
    this._sc = V();
    this._mp = V(); this._md = V();

    this._up = V(); this._fwd = V(); this._right = V();
    this._a = V(); this._b = V(); this._m = new THREE.Matrix4();
    this._mid = V(); this._d = V(); this._arm = V();
    this._hip = V(); this._foot = V(); this._knee = V(); this._n = V(); this._elbow = V();
    this._t1 = V(); this._t2 = V(); this._t3 = V(); this._hf = V(); this._hu = V();
    this._qa = new THREE.Quaternion(); this._qb = new THREE.Quaternion();
    this._down = new THREE.Vector3(0, -1, 0);
    this._sh = [V(), V()];
    this.hands = [V(), V()];
    this.p = Array.from({ length: 6 }, V); // displayed particle positions (crouch, lean, roll …)

    // locomotion state
    this.loco = {
      vel: V(), acc: V(), speed: 0,
      dir: new THREE.Vector3(0, 0, -1),     // horizontal direction of travel
      facing: new THREE.Vector3(0, 0, -1),  // horizontal torso heading
      mode: '', groundW: 1,
      moving: false, gaitW: 0, phase: 0, f: 1, beta: 0.6, stride: 0.5,
      runK: 0, sprintK: 0,
      ground: 0, groundOk: false,           // floor height under the body
      fallTTI: Infinity,                    // s until the feet reach the floor (falling)
      lead: 0,                              // leg that drives up on a jump
      reachDrop: 0, settleCd: 0,
      lastRolls: -1,
    };
    this.legs = [0, 1].map((i) => ({
      side: i ? 1 : -1,
      pos: V(), plant: V(), from: V(), fromRel: V(), target: V(),
      planted: true, swing: false, kind: 'stride', t: 0, dur: 0.3, lift: 0.1,
      yaw: new THREE.Vector3(0, 0, -1), fromYaw: new THREE.Vector3(0, 0, -1),
      heel: 0, pitch: 0, tuck: 0.2,
      off: V(), out: V(), mode: '', q: new THREE.Quaternion(), qFresh: 0,
      init: false,
    }));
    this.arms = [0, 1].map(() => ({ off: V(), out: V(), mode: '' }));
    this.land = { squat: 0, heavy: 0 }; // knee flex the physics legs are taking (m), heavy-landing weight
    this.roll = { t: 9, dur: 0.7, dir: new THREE.Vector3(0, 0, -1), tuck: 0 };
    this._pivot = V(); this._ax = V(); this._rq = new THREE.Quaternion();
  }

  _segment(mesh, a, b, geoLen) {
    const d = this._d.subVectors(b, a);
    const len = d.length();
    mesh.position.addVectors(a, b).multiplyScalar(0.5);
    if (len > 1e-6) mesh.quaternion.setFromUnitVectors(Y, d.divideScalar(len));
    mesh.scale.set(1, Math.max(0.01, len / geoLen), 1);
  }

  // Two-bone IK: joint position for root→end, bending toward `hint`.
  _ik(root, end, a, b, hint, out) {
    const u = this._d.subVectors(end, root);
    const d = Math.min(Math.max(u.length(), 1e-4), (a + b) * 0.999);
    u.normalize();
    const x = (a * a - b * b + d * d) / (2 * d);
    const y = Math.sqrt(Math.max(0, a * a - x * x));
    const n = this._n.copy(hint).addScaledVector(u, -hint.dot(u));
    if (n.lengthSq() < 1e-8) n.set(0, 0, 1).addScaledVector(u, -u.z);
    n.normalize();
    return out.copy(root).addScaledVector(u, x).addScaledVector(n, y);
  }

  // Floor height near (x, z), trusting a probe only within a step of `ref`.
  _floorAt(x, z, ref) {
    if (!this.world) return ref;
    const o = this._t3.set(x, ref + 0.6, z);
    const hit = this.world.raycast(o, this._down, 1.4, 0, true);
    if (hit && hit.normal.y > 0.6 && Math.abs(hit.point.y - ref) < 0.45) return hit.point.y;
    return ref;
  }

  // ------------------------------------------------------------------ state
  // Velocity, heading, mode and the landing / roll events from the physics.
  _locoState(x, grounded, dt, b) {
    const L = this.loco;
    // body velocity (mass-weighted), smoothed; acceleration from its change
    let vx = 0, vy = 0, vz = 0;
    if (b) {
      for (let i = 0; i < 6; i++) { vx += b.v[i].x * b.m[i]; vy += b.v[i].y * b.m[i]; vz += b.v[i].z * b.m[i]; }
      vx /= b.totalMass; vy /= b.totalMass; vz /= b.totalMass;
    } else if (this._lastH && dt > 0) {
      vx = (x[H].x - this._lastH.x) / dt; vy = (x[H].y - this._lastH.y) / dt; vz = (x[H].z - this._lastH.z) / dt;
    }
    (this._lastH || (this._lastH = V())).copy(x[H]);
    const k = damp(dt, 16);
    const nx = L.vel.x + (vx - L.vel.x) * k, nz = L.vel.z + (vz - L.vel.z) * k;
    const ka = damp(dt, 8);
    L.acc.x += ((nx - L.vel.x) / dt - L.acc.x) * ka;
    L.acc.z += ((nz - L.vel.z) / dt - L.acc.z) * ka;
    L.vel.set(nx, vy, nz);
    L.speed = Math.hypot(nx, nz);
    if (L.speed > 0.25) {
      const kd = damp(dt, 14);
      L.dir.x += (nx / L.speed - L.dir.x) * kd; L.dir.z += (nz / L.speed - L.dir.z) * kd;
      L.dir.y = 0; L.dir.normalize();
    }
    const fx = x[C].x - x[B].x, fz = x[C].z - x[B].z, fl = Math.hypot(fx, fz);
    if (fl > 1e-3) {
      const kf = damp(dt, 20);
      L.facing.x += (fx / fl - L.facing.x) * kf; L.facing.z += (fz / fl - L.facing.z) * kf;
      L.facing.y = 0; L.facing.normalize();
    }

    // mode: standing on the ground / in the air (or hanging, lying, sliding) /
    // crashed into a ball / landing roll. A stride's short flight still counts as ground.
    const stand = b ? b.standFactor : grounded ? 1 : 0;
    const air = b ? b.airTime : grounded ? 0 : 1;
    const onGround = (grounded || (air < 0.12 && vy < 2)) && stand > 0.4;
    if (onGround) L.ground = x[F].y - FOOT_R;

    // landing roll (started by the physics on a hard landing on the move)
    if (b) {
      if (L.lastRolls < 0) L.lastRolls = b.rolls;
      if (b.rolls !== L.lastRolls) {
        L.lastRolls = b.rolls;
        this.roll.t = 0; this.roll.dur = b.p.rollTime; this.roll.dir.copy(b.rollDir);
      }
    }

    const rolling = this.roll.t < this.roll.dur;
    if (rolling) this.roll.t += dt;
    const mode = b && b.curl ? 'curl' : rolling ? 'roll' : onGround ? 'ground' : 'air';
    if (mode !== L.mode) this._enterMode(mode, x);
    L.mode = mode;
    L.groundW += ((mode === 'ground' ? 1 : 0) - L.groundW) * damp(dt, mode === 'ground' ? 10 : 16);

    // falling toward the floor: when will the feet get there?
    L.fallTTI = Infinity;
    if (mode === 'air' && this.world && vy < -0.5) {
      const hit = this.world.raycast(x[F], this._down, 40, 0, true);
      if (hit) {
        const hgt = Math.max(0, hit.distance - FOOT_R);
        L.fallTTI = hgt / -vy;
        L.ground = hit.point.y; L.groundOk = true;
      }
    }
  }

  // Mode switch: feet planted where they are when landing; the drawn feet and
  // hands then blend over from their last positions.
  _enterMode(mode, x) {
    const L = this.loco;
    for (const leg of this.legs) {
      if (mode === 'ground') {
        const gy = this._floorAt(leg.out.x, leg.out.z, L.ground);
        leg.plant.set(leg.out.x, gy + ANKLE, leg.out.z);
        if (!leg.init) leg.plant.set(x[F].x + L.facing.z * leg.side * 0.12, L.ground + ANKLE, x[F].z - L.facing.x * leg.side * 0.12);
        leg.pos.copy(leg.plant);
        leg.planted = true; leg.swing = false; leg.heel = 0;
        leg.yaw.copy(L.facing);
      }
    }
    if (L.mode === 'ground' && mode === 'air') {
      // the leg that was behind pushed off; the other drives up
      const d0 = this.legs[0].pos.x * L.dir.x + this.legs[0].pos.z * L.dir.z;
      const d1 = this.legs[1].pos.x * L.dir.x + this.legs[1].pos.z * L.dir.z;
      L.lead = d0 > d1 ? 0 : 1;
    }
    if (mode !== 'ground') { L.moving = false; L.gaitW = Math.min(L.gaitW, 1); }
  }

  // ------------------------------------------------------------------ gait
  // A swing is drawn relative to the hips (they keep moving while the foot is
  // up), from where the foot left the floor to where it will land.
  _startSwing(leg, dur, lift, kind, hip) {
    leg.swing = true; leg.planted = false; leg.kind = kind;
    leg.from.copy(leg.pos); leg.fromYaw.copy(leg.yaw);
    leg.fromRel.set(leg.pos.x - hip.x, 0, leg.pos.z - hip.z);
    leg.t = 0; leg.dur = Math.max(0.08, dur); leg.lift = lift;
  }

  // Feet in world space while standing / walking / running.
  _gait(x, dt, b) {
    const L = this.loco, legs = this.legs;
    const v = L.speed;
    const stick = b ? b.ctrl.move.lengthSq() > 0.01 : v > 0.3;
    if (!L.moving && (v > 0.45 || (stick && v > 0.15))) {
      L.moving = true;
      // the foot further behind lifts first
      const back = (leg) => (leg.plant.x - x[H].x) * L.dir.x + (leg.plant.z - x[H].z) * L.dir.z;
      const first = back(legs[0]) <= back(legs[1]) ? 0 : 1;
      L.beta = table(DUTY, v);
      L.phase = frac(L.beta - 0.5 * first - 1e-4);
    } else if (L.moving && v < 0.25 && !stick) L.moving = false;

    L.runK += (smooth(v, 1.8, 3.2) - L.runK) * damp(dt, 6);
    L.sprintK += (smooth(v, 7.3, 9.5) - L.sprintK) * damp(dt, 6);
    L.gaitW += ((L.moving ? 1 : 0) - L.gaitW) * damp(dt, L.moving ? 8 : 5);
    L.beta = table(DUTY, v);
    L.stride = table(STANCE_LEN, v);
    L.f = clamp(v * L.beta / L.stride, 0.8, 2.1);
    const runK = L.runK;

    const hip = x[H];
    // stride clock: each foot lifts when its phase passes the end of its stance
    if (L.moving) {
      const adv = L.f * dt;
      for (let i = 0; i < 2; i++) {
        const psi = frac(L.phase + 0.5 * i);
        const leg = legs[i];
        if (frac(L.beta - psi) < adv && leg.planted) {
          this._startSwing(leg, (1 - L.beta) / L.f, lerp(0.1, 0.3, runK) + 0.1 * L.sprintK, 'stride', hip);
        }
      }
      L.phase = frac(L.phase + adv);
    }

    const fz = L.facing.z, fx = L.facing.x;                       // right (body convention) = (fz, 0, -fx)
    const width = lerp(0.12, 0.075, runK);
    const lead = 0.5 * v * L.beta / L.f - 0.05 * runK;            // half the stance travel ahead (runners a bit less)
    const hx = hip.x, hz = hip.z;

    // idle: step back under the hips when you've turned or stopped off-balance
    L.settleCd -= dt;
    if (!L.moving && L.settleCd <= 0 && legs[0].planted && legs[1].planted) {
      let worst = -1, err = 0.17;
      for (let i = 0; i < 2; i++) {
        const leg = legs[i];
        const rx = hx + fz * leg.side * 0.12, rz = hz - fx * leg.side * 0.12;
        let e = Math.hypot(leg.plant.x - rx, leg.plant.z - rz);
        if (leg.yaw.x * fx + leg.yaw.z * fz < 0.8) e += 0.2; // turned more than ~37°
        if (e > err) { err = e; worst = i; }
      }
      if (worst >= 0) { this._startSwing(legs[worst], 0.24, 0.07, 'settle', hip); L.settleCd = 0.1; }
    }

    for (let i = 0; i < 2; i++) {
      const leg = legs[i], s = leg.side;
      const psi = frac(L.phase + 0.5 * i);
      const g = L.gaitW;
      // where this foot lands relative to the hips: half a stance ahead, out to its side
      const rx = L.dir.x * lead * g + fz * s * width;
      const rz = L.dir.z * lead * g - fx * s * width;
      const yawT = this._t1.set(fx + fz * s * 0.12, 0, fz - fx * s * 0.12).normalize(); // toes out a little

      if (leg.planted) {
        // safety: a planted foot that's out of reach (pushed, turned hard, slid) steps
        const ox = leg.plant.x - (hx + fz * s * HIP_W), oz = leg.plant.z - (hz - fx * s * HIP_W);
        if (Math.hypot(ox, oz) > 0.78 || Math.abs(leg.plant.y - (L.ground + ANKLE)) > 0.35) {
          this._startSwing(leg, clamp((1 - L.beta) / L.f, 0.14, 0.28), lerp(0.1, 0.25, runK), 'stride', hip);
        }
      }

      if (leg.swing) {
        leg.t += dt;
        const sw = Math.min(1, leg.t / leg.dur);
        const tRem = Math.max(0, leg.dur - leg.t);
        const wx = hx + L.vel.x * tRem + rx, wz = hz + L.vel.z * tRem + rz; // landing spot in the world
        const ty = this._floorAt(wx, wz, L.ground) + ANKLE;
        // running: the heel comes up behind first, then the foot swings through
        const lag = leg.kind === 'stride' ? 0.18 * runK : 0;
        const u = smooth(clamp((sw - lag) / (1 - lag), 0, 1), 0, 1);
        let back = 0;
        if (leg.kind === 'stride') back = 0.1 * runK * g * Math.sin(Math.PI * Math.min(1, sw * 1.6));
        leg.pos.set(
          hx + lerp(leg.fromRel.x, rx, u) - L.dir.x * back,
          lerp(leg.from.y, ty, u) + leg.lift * Math.sin(Math.PI * Math.pow(sw, lerp(1, 0.7, runK))),
          hz + lerp(leg.fromRel.z, rz, u) - L.dir.z * back);
        if (leg.kind === 'stride') leg.pitch = lerp(-0.6, lerp(0.22, 0.04, runK), smooth(sw, 0.15, 0.9));
        else leg.pitch = -0.25 * Math.sin(Math.PI * sw);
        leg.yaw.copy(leg.fromYaw).lerp(yawT, u).normalize();
        leg.heel = 0;
        if (sw >= 1) {
          leg.swing = false; leg.planted = true;
          leg.plant.set(hx + rx, ty, hz + rz);
          leg.pos.copy(leg.plant);
        }
      } else {
        // planted: locked to the floor; late in the stance the heel peels up (toes stay)
        const prog = L.moving ? clamp(psi / L.beta, 0, 1) : 0;
        const heelT = 0.11 * smooth(prog, 0.45, 1) * L.gaitW;
        leg.heel += (heelT - leg.heel) * damp(dt, 30);
        leg.pos.copy(leg.plant);
        leg.pos.y += leg.heel;
        leg.pitch = -Math.atan2(leg.heel, 0.16);
      }
    }
  }

  // ------------------------------------------------------------------ posture
  // Displayed particle positions: knees soft, run bob, landing squat, lean, roll.
  _posture(x, dt, b) {
    const L = this.loco, p = this.p, gw = L.groundW;
    for (let i = 0; i < 6; i++) p[i].copy(x[i]);
    if (L.mode === 'curl') { L.reachDrop = 0; return; }

    // the squat is physical (the legs flex on landing); read it back for the hinge and arms
    const legRest = b ? b.legRest : 0.9;
    const squat = L.mode === 'ground' || L.mode === 'roll' ? Math.max(0, legRest - x[H].distanceTo(x[F]) - 0.035) : 0;
    this.land.squat = squat;
    this.land.heavy += ((b && b.stunT > 0 ? 1 : 0) - this.land.heavy) * damp(dt, 10);
    let bob = 0;
    if (L.mode === 'ground' && L.moving) { // running: lowest mid-stance, highest in flight
      for (let i = 0; i < 2; i++) {
        const leg = this.legs[i];
        if (leg.planted) bob = Math.max(bob, Math.sin(Math.PI * clamp(frac(L.phase + 0.5 * i) / L.beta, 0, 1)));
      }
      bob = -0.055 * L.runK * bob * L.gaitW;
    }
    let dy = (-(0.01 + 0.045 * L.runK * L.gaitW) + bob) * gw;

    // the hips sink as far as the planted legs need to reach the feet
    const fz = L.facing.z, fx = L.facing.x;
    let need = 0;
    if (L.mode === 'ground') {
      for (const leg of this.legs) {
        if (!leg.planted) continue; // a swinging leg bends instead
        const jx = p[H].x + fz * leg.side * HIP_W, jz = p[H].z - fx * leg.side * HIP_W;
        const dh = Math.hypot(leg.pos.x - jx, leg.pos.z - jz);
        const reach = Math.sqrt(Math.max(0, (0.985 * LEG) ** 2 - dh * dh));
        need = Math.max(need, p[H].y + dy - leg.pos.y - reach);
      }
    }
    L.reachDrop += (need - L.reachDrop) * damp(dt, need > L.reachDrop ? 45 : 14);
    dy -= Math.max(0, L.reachDrop) * gw;

    // squatting the hips go back and the chest comes forward over the knees
    const sq = squat;
    for (const i of [S, C, B, H, A]) {
      p[i].y += dy;
      p[i].x -= fx * 0.22 * sq; p[i].z -= fz * 0.22 * sq;
    }

    // lean: forward with speed and acceleration, back when braking, into turns
    const aF = L.acc.x * L.dir.x + L.acc.z * L.dir.z;
    const aR = L.acc.x * fz - L.acc.z * fx;
    const g = L.gaitW * gw;
    const pitch = g * (0.05 + 0.011 * L.speed + 0.03 * clamp(aF, -6, 8)) + 0.9 * sq;
    const bank = g * clamp(aR * 0.03, -0.3, 0.3);
    const q = this._rq.setFromAxisAngle(this._ax.set(fz, 0, -fx), pitch);            // up → facing
    q.multiply(this._qa.setFromAxisAngle(this._ax.set(L.facing.x, 0, L.facing.z), -bank)); // up → right
    for (const i of [S, C, B, A]) p[i].sub(p[H]).applyQuaternion(q).add(p[H]);
    this.pitch = pitch;

    // landing roll: tuck into a ball and turn once forward over it
    this.roll.tuck = 0;
    if (L.mode === 'roll') {
      const r = this.roll, u = clamp(r.t / r.dur, 0, 1);
      const env = smooth(u, 0, 0.16) * (1 - smooth(u, 0.72, 1));
      r.tuck = env;
      const th = 2 * Math.PI * smooth(u, 0.06, 0.88);
      const M = this._mid.addVectors(p[S], p[H]).multiplyScalar(0.5);
      const P = this._pivot.copy(M);
      P.y = lerp(M.y, L.ground + 0.46, env);
      const rq = this._qb.setFromAxisAngle(this._ax.crossVectors(Y, r.dir).normalize(), th); // up × dir: head goes forward
      const Mc = this._t2.copy(M);
      for (let i = 0; i < 6; i++) p[i].sub(Mc).applyQuaternion(rq).add(P);
    }
  }

  // b: the physics body (reads velocity, landing events, wing / chute / curl state)
  update(x, ropes, grounded = false, dt = 0, b = null) {
    dt = clamp(dt || 0, 0, 0.05);
    if (!(dt > 0)) dt = 1e-4;
    const L = this.loco;
    this._locoState(x, grounded, dt, b);
    if (L.mode === 'ground') this._gait(x, dt, b);
    else {
      L.gaitW += (0 - L.gaitW) * damp(dt, 6);
      L.runK += (0 - L.runK) * damp(dt, 3);
    }
    const ease = damp(dt, 10);
    this.wingAmt += ((b && b.wing ? 1 : 0) - this.wingAmt) * ease; // spread over ~0.2 s
    this.curlAmt += ((b && b.curl ? 1 : 0) - this.curlAmt) * ease;
    this._posture(x, dt, b);
    const p = this.p;

    const up = this._up.subVectors(p[S], p[H]).normalize();
    const fwd = this._fwd.subVectors(p[C], p[B]);
    fwd.addScaledVector(up, -fwd.dot(up)).normalize();
    const right = this._right.crossVectors(up, fwd);

    // torso
    const mid = this._mid.addVectors(p[S], p[H]).multiplyScalar(0.5);
    const tl = p[S].distanceTo(p[H]);
    const sy = (tl + 0.12) / 0.6;
    this._m.makeBasis(
      this._a.copy(right).multiplyScalar(1.3),
      this._b.copy(up).multiplyScalar(sy),
      this._d.copy(fwd).multiplyScalar(0.78)
    ).setPosition(mid.x + up.x * 0.04, mid.y + up.y * 0.04, mid.z + up.z * 0.04);
    this.torso.matrix.copy(this._m);
    this._m.makeBasis(this._a.copy(right).multiplyScalar(1.25), up, this._d.copy(fwd).multiplyScalar(0.8))
      .setPosition(p[H].x + up.x * 0.08, p[H].y + up.y * 0.08, p[H].z + up.z * 0.08);
    this.belt.matrix.copy(this._m);

    // head: tucks toward the chest when curled / rolling; on the ground it holds
    // up against the lean so the eyes stay on the horizon
    const tuck = Math.max(this.curlAmt, this.roll.tuck);
    const hp = (this.pitch || 0) * 0.65 * L.groundW * (1 - tuck);
    const hf = this._hf.copy(fwd).multiplyScalar(Math.cos(hp)).addScaledVector(up, Math.sin(hp));
    const hu = this._hu.copy(up).multiplyScalar(Math.cos(hp)).addScaledVector(fwd, -Math.sin(hp));
    this.head.position.copy(p[S]).addScaledVector(up, 0.24 - 0.1 * tuck).addScaledVector(fwd, 0.1 * tuck);
    const hr = this._t1.crossVectors(hu, hf);
    this._m.makeBasis(hr, hu, hf).setPosition(
      this.head.position.x + hf.x * 0.1 + hu.x * 0.01,
      this.head.position.y + hf.y * 0.1 + hu.y * 0.01,
      this.head.position.z + hf.z * 0.1 + hu.z * 0.01);
    this.visor.matrix.copy(this._m);

    this._drawLegs(p, up, fwd, right, dt, b, tuck);
    this._drawArms(p, up, fwd, right, ropes, dt, b, tuck);

    // wingsuit membranes
    this.wingMesh.visible = this.wingAmt > 0.02;
    if (this.wingMesh.visible) {
      const a = this.wingMesh.geometry.attributes.position;
      let k = 0;
      const tri = (p1, p2, p3) => { for (const q of [p1, p2, p3]) a.setXYZ(k++, q.x, q.y, q.z); };
      for (let i = 0; i < 2; i++) {
        tri(this._sh[i], this.hands[i], this.hips[i]);
        tri(this.hands[i], this.knees[i], this.hips[i]);
      }
      tri(p[H], this.feet[0], this.feet[1]);
      a.needsUpdate = true;
      this.wingMesh.geometry.computeVertexNormals();
    }

    // parachute canopy: above the harness, along the line tension
    const chute = !!(b && b.chute);
    this.canopy.visible = this.chuteLines.visible = chute;
    if (chute) {
      const open = THREE.MathUtils.smoothstep(b.chuteT, 0, b.p.chuteOpenTime);
      const cu = this._cu;
      if (b.chuteForce.lengthSq() > 900) cu.copy(b.chuteForce).normalize(); else cu.set(0, 1, 0);
      const cfw = this._cfw.copy(b.chuteHeading).addScaledVector(cu, -b.chuteHeading.dot(cu)).normalize();
      const crt = this._crt.crossVectors(cfw, cu);
      const center = this._cc.copy(p[S]).addScaledVector(cu, 1.2 + 4.3 * open);
      const sx = 0.2 + 0.8 * open, sz = 0.35 + 0.65 * open;
      this._cm.makeBasis(crt, cu, this._d.copy(cfw).negate()).scale(this._b.set(sx, 1, sz)).setPosition(center);
      this.canopy.matrix.copy(this._cm);
      const la = this.chuteLines.geometry.attributes.position;
      let k = 0;
      for (const sgn of [-1, 1]) {
        const sh = this._sh[sgn < 0 ? 0 : 1];
        for (const zc of [-1.1, 1.1]) {
          const corner = this._ck.set(3.6 * sgn, -0.2 - 0.06 * 3.6 * 3.6, zc).applyMatrix4(this._cm);
          la.setXYZ(k++, sh.x, sh.y, sh.z);
          la.setXYZ(k++, corner.x, corner.y, corner.z);
        }
      }
      la.needsUpdate = true;
    }

    // ropes (a shot still flying is { anchor: tip, wraps: [], flying: true })
    for (let i = 0; i < 2; i++) {
      const r = ropes[i], rv = this.ropes[i];
      const vis = !!r;
      rv.segs.visible = rv.line.visible = rv.knot.visible = rv.marks.visible = rv.dash.visible = vis;
      if (vis) this._drawRope(rv, r, this.hands[i]);
    }
  }

  // Blend a drawn point over from where it was when its mode changes.
  static _blend(st, mode, pos, dt, tau = 0.09) {
    if (st.mode && st.mode !== mode) st.off.subVectors(st.out, pos);
    if (!st.mode) st.off.set(0, 0, 0);
    st.mode = mode;
    st.off.multiplyScalar(Math.exp(-dt / tau));
    pos.add(st.off);
    st.out.copy(pos);
  }

  // ------------------------------------------------------------------ legs
  _drawLegs(p, up, fwd, right, dt, b, tuck) {
    const L = this.loco;
    const legDir = this._t2.subVectors(p[F], p[H]).normalize();
    const footFwd = this._mid.copy(fwd).addScaledVector(legDir, -fwd.dot(legDir)).normalize();
    const ground = L.mode === 'ground';
    const vy = L.vel.y;

    // air: how bent each leg is (fraction of hip→foot taken in) and how far forward
    let tLead, tTrail, oLead, oTrail;
    if (b && b.wing) { tLead = tTrail = 0; oLead = oTrail = 0; }
    else if (b && b.chute) { tLead = 0.12; tTrail = 0.08; oLead = 0.05; oTrail = -0.03; }
    else if (b && b.anyRope) { tLead = 0.14; tTrail = 0.06; oLead = 0.08; oTrail = -0.06; }
    else {
      const rising = smooth(vy, 0.5, 5);                         // just jumped: stride jump
      const brace = smooth(-L.fallTTI, -0.5, -0.12);             // floor coming: reach for it
      tLead = lerp(lerp(0.24, 0.42, rising), 0.07, brace);
      tTrail = lerp(lerp(0.2, 0.08, rising), 0.04, brace);
      oLead = lerp(lerp(0.06, 0.16, rising), 0.08, brace);
      oTrail = lerp(lerp(-0.06, -0.28, rising), -0.06, brace);
    }

    for (let i = 0; i < 2; i++) {
      const leg = this.legs[i], s = leg.side;
      const hip = this._hip.copy(p[H]).addScaledVector(right, HIP_W * s);
      const foot = this._foot;
      let mode;
      if (ground) { foot.copy(leg.pos); mode = 'ground'; }
      else {
        const isLead = i === L.lead;
        leg.tuck += ((isLead ? tLead : tTrail) - leg.tuck) * damp(dt, 10);
        foot.copy(p[F]).sub(p[H]).multiplyScalar(1 - leg.tuck).add(p[H])
          .addScaledVector(footFwd, isLead ? oLead : oTrail)
          .addScaledVector(right, (0.12 + 0.2 * this.wingAmt) * s);
        if (tuck > 0.01) foot.lerp(this._ck.copy(hip).lerp(p[F], 0.35), tuck); // ball: feet pulled in
        mode = L.mode;
      }
      CharacterView._blend(leg, mode, foot, dt);
      leg.init = true;
      // never longer than the leg
      const dl = foot.distanceTo(hip);
      if (dl > 0.995 * LEG) foot.sub(hip).multiplyScalar(0.995 * LEG / dl).add(hip);

      const hint = tuck > 0.5 ? up : ground ? this._t1.set(L.facing.x, 0, L.facing.z).addScaledVector(right, 0.15 * s) : footFwd;
      const knee = this._ik(hip, foot, THIGH, SHIN, hint, this._knee);
      this.knees[i].copy(knee); this.feet[i].copy(foot); this.hips[i].copy(hip);
      this._segment(this.thighs[i], hip, knee, 1);
      this._segment(this.shins[i], knee, foot, 1);

      // shoe: flat on the floor with heel / toe roll on the ground, along the shin in the air
      const qt = this._qa;
      let fF, uF;
      if (ground) {
        const cp = Math.cos(leg.pitch), sp = Math.sin(leg.pitch);
        fF = this._t1.set(leg.yaw.x * cp, sp, leg.yaw.z * cp);
        uF = this._t3.set(-leg.yaw.x * sp, cp, -leg.yaw.z * sp);
      } else {
        const sole = this._t3.subVectors(knee, foot).normalize();
        const ff = this._t1.copy(fwd).addScaledVector(sole, -fwd.dot(sole)).normalize();
        const a = 0.35;
        fF = this._b.copy(ff).multiplyScalar(Math.cos(a)).addScaledVector(sole, -Math.sin(a));
        uF = sole.multiplyScalar(Math.cos(a)).addScaledVector(ff, Math.sin(a));
        fF = this._t1.copy(fF);
      }
      const rF = this._a.crossVectors(uF, fF);
      this._m.makeBasis(rF, uF, fF);
      qt.setFromRotationMatrix(this._m);
      if (leg.mode !== leg.qMode) { leg.qMode = leg.mode; leg.qFresh = 0.15; }
      if (leg.qFresh > 0) { leg.qFresh -= dt; leg.q.slerp(qt, damp(dt, 25)); } else leg.q.copy(qt);
      this._m.makeRotationFromQuaternion(leg.q);
      const e = this._m.elements; // columns: right, up, fwd
      this._m.setPosition(
        foot.x + e[8] * 0.06 - e[4] * 0.04,
        foot.y + e[9] * 0.06 - e[5] * 0.04,
        foot.z + e[10] * 0.06 - e[6] * 0.04);
      this.shoes[i].matrix.copy(this._m);
    }
  }

  // ------------------------------------------------------------------ arms
  _drawArms(p, up, fwd, right, ropes, dt, b, tuck) {
    const L = this.loco;
    const ground = L.mode === 'ground';
    const armDir = this._arm.subVectors(p[A], p[S]).normalize();
    const crouchK = clamp(this.land.squat / 0.4, 0, 1) * L.groundW;
    const heavy = this.land.heavy * crouchK;
    for (let i = 0; i < 2; i++) {
      const s = i === 0 ? -1 : 1;
      const psi = frac(L.phase + 0.5 * i);
      // arm swings forward as the leg on the same side goes back (phase of the
      // leg's fore-aft motion: forward-most at touchdown, back-most at lift-off)
      const swing = ground ? -Math.cos(2 * Math.PI * (psi - (L.beta - 0.5) / 2)) * L.gaitW : 0;
      const twist = 0.045 * swing * L.runK * L.groundW;           // shoulders counter-rotate
      const sh = this._sh[i].copy(p[S]).addScaledVector(right, 0.2 * s).addScaledVector(up, -0.02).addScaledVector(fwd, twist);
      const hand = this.hands[i];
      const r = ropes[i] || ropes[1 - i];
      const hint = this._t1;
      let mode;
      if (r) { // gripping the rope at the physical hand point
        hand.copy(p[A]).addScaledVector(right, 0.05 * s);
        hint.copy(fwd).multiplyScalar(-0.4).addScaledVector(right, 0.8 * s);
        mode = 'rope';
      } else if (this.wingAmt > 0.01) { // arms spread out to the sides, a little toward the head
        const w = this.wingAmt;
        hand.copy(armDir).multiplyScalar(1 - w).addScaledVector(right, (0.12 + 0.9 * w) * s).addScaledVector(up, 0.25 * w);
        hand.normalize().multiplyScalar(ARM * 0.99).add(sh);
        hint.copy(up).multiplyScalar(-0.3).addScaledVector(fwd, -0.3);
        mode = 'wing';
      } else if (ground && L.mode !== 'roll') {
        const rk = L.runK, sp = Math.max(0, swing);
        // walking: nearly straight arms swinging from the shoulder; running: elbows at ~90°
        const walk = this._t2.copy(sh).addScaledVector(up, -0.57).addScaledVector(fwd, 0.04 + 0.2 * swing).addScaledVector(right, 0.07 * s);
        hand.copy(sh).addScaledVector(up, -0.3 + 0.1 * sp * (0.4 + L.sprintK))
          .addScaledVector(fwd, 0.1 + 0.27 * swing)
          .addScaledVector(right, (0.07 - 0.07 * sp) * s);
        hand.lerpVectors(walk, hand, rk);
        // landing: arms forward for balance; a heavy landing plants one hand on the floor
        hand.addScaledVector(fwd, 0.3 * crouchK).addScaledVector(up, 0.12 * crouchK).addScaledVector(right, 0.08 * crouchK * s);
        if (heavy > 0.01) {
          const tgt = this._t3;
          if (i === 1) tgt.set(p[H].x + L.facing.x * 0.38 + L.facing.z * 0.16, L.ground + 0.05, p[H].z + L.facing.z * 0.38 - L.facing.x * 0.16);
          else tgt.copy(sh).addScaledVector(right, 0.4 * s).addScaledVector(fwd, -0.2).addScaledVector(up, 0.1);
          hand.lerp(tgt, heavy);
        }
        hint.copy(fwd).multiplyScalar(-1).addScaledVector(right, 0.3 * s).addScaledVector(up, -0.2);
        mode = 'ground';
      } else { // air: follow the physical arm (up and forward, ready to shoot), out to the sides falling
        const fall = smooth(-L.vel.y, 2, 12);
        hand.copy(armDir).addScaledVector(right, (0.12 + 0.35 * fall) * s).addScaledVector(up, 0.15 * fall);
        hand.normalize().multiplyScalar(ARM * 0.93).add(sh);
        hint.copy(up).multiplyScalar(-0.5).addScaledVector(right, 0.5 * s).addScaledVector(fwd, -0.4);
        mode = 'air';
      }
      if (tuck > 0.01 && !r) { // hug the knees
        hand.lerp(this.knees[i], tuck);
        const d = hand.distanceTo(sh);
        if (d > ARM) hand.sub(sh).multiplyScalar(ARM / d).add(sh);
        hint.lerp(this._t2.copy(right).multiplyScalar(s), tuck);
        mode = tuck > 0.5 ? 'tuck' : mode;
      }
      if (!r) CharacterView._blend(this.arms[i], mode, hand, dt, 0.08);
      else { this.arms[i].mode = mode; this.arms[i].out.copy(hand); this.arms[i].off.set(0, 0, 0); }
      const d = hand.distanceTo(sh);
      if (d > ARM * 0.999 && !r) hand.sub(sh).multiplyScalar(ARM * 0.999 / d).add(sh);
      const elbow = this._ik(sh, hand, UARM, FARM, hint, this._elbow);
      this._segment(this.uarms[i], sh, elbow, 1);
      this._segment(this.farms[i], elbow, hand, 1);
      this.gloves[i].position.copy(hand);
    }
  }

  // Sag of a hanging rope of length L between points d apart (level catenary:
  // L = 2a·sinh(d/2a), sag = a(cosh(d/2a) − 1)).
  static sag(d, L) {
    if (L <= d + 1e-3) return 0;
    if (d < 1e-3) return L / 2;
    const ratio = L / d;
    let lo = 1e-6, hi = 30;
    for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (Math.sinh(m) / m < ratio) lo = m; else hi = m; }
    const xx = (lo + hi) / 2, a = d / (2 * xx);
    return Math.min(L / 2, a * (Math.cosh(xx) - 1));
  }

  // One rope: build anchor → wraps → free part (sagging if slack) → hand,
  // then cylinders, line, dashes and length marks along it.
  _drawRope(rv, r, hand) {
    const pts = this._pts, MAX = this.MAXPTS;
    let n = 0;
    pts[n++].copy(r.anchor);
    for (let k = 0; k < r.wraps.length && n < MAX - 20; k++) pts[n++].copy(r.wraps[k].p);
    const P = pts[n - 1];
    const chord = P.distanceTo(hand);
    const free = r.flying ? chord : r.length - r.fixed;
    const sag = CharacterView.sag(chord, free);
    if (sag > 0.02) {
      const S = 18;
      for (let k = 1; k < S && n < MAX - 1; k++) {
        const t = k / S;
        pts[n++].lerpVectors(P, hand, t).y -= 4 * sag * t * (1 - t);
      }
    }
    pts[n++].copy(hand);

    const lpos = rv.line.geometry.attributes.position;
    const dpos = rv.dash.geometry.attributes.position, ld = rv.dash.geometry.attributes.lineDistance;
    let s = 0, next = 1, nm = 0, nseg = 0;
    lpos.setXYZ(0, pts[0].x, pts[0].y, pts[0].z);
    dpos.setXYZ(0, pts[0].x, pts[0].y, pts[0].z); ld.setX(0, 0);
    for (let i = 0; i + 1 < n; i++) {
      const a = pts[i], b = pts[i + 1];
      const dir = this._md.subVectors(b, a);
      const len = dir.length();
      if (len > 1e-6) {
        dir.divideScalar(len);
        this._q.setFromUnitVectors(Y, dir);
        this._mp.addVectors(a, b).multiplyScalar(0.5);
        rv.segs.setMatrixAt(nseg++, this._mm.compose(this._mp, this._q, this._sc.set(1, len, 1)));
        while (!r.flying && next <= s + len && nm < this.MAXMARK) {
          this._mp.copy(a).addScaledVector(dir, next - s);
          rv.marks.setMatrixAt(nm, this._mm.compose(this._mp, this._q, this._ms[next % 5 === 0 ? 1 : 0]));
          nm++; next++;
        }
      }
      s += len;
      lpos.setXYZ(i + 1, b.x, b.y, b.z);
      dpos.setXYZ(i + 1, b.x, b.y, b.z); ld.setX(i + 1, s);
    }
    rv.segs.count = nseg; rv.segs.instanceMatrix.needsUpdate = true;
    rv.marks.count = nm; rv.marks.instanceMatrix.needsUpdate = true;
    lpos.needsUpdate = dpos.needsUpdate = ld.needsUpdate = true;
    rv.line.geometry.setDrawRange(0, n);
    rv.dash.geometry.setDrawRange(0, n);
    rv.knot.position.copy(r.anchor);
  }
}

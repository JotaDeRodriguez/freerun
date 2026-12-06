// Visual skin over the 6-particle body. Purely cosmetic: nothing here feeds back into physics.
// On top of the particles it draws a procedural gait (the physics has one foot
// point sliding at run speed; the stride, knee bend, arm swing and landing
// crouch are drawn here from the ground speed and the landing impact).
import * as THREE from 'three';
import { S, C, B, H, F, A } from './physics.js';

const Y = new THREE.Vector3(0, 1, 0);
const THIGH = 0.48, SHIN = 0.48, ARM = 0.62;
const V = () => new THREE.Vector3();

export class CharacterView {
  constructor(scene) {
    this.scene = scene;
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
    const armGeo = new THREE.CapsuleGeometry(0.055, 1, 4, 10);
    this.thighs = [mk(thighGeo, suit), mk(thighGeo, suit)];
    this.shins = [mk(shinGeo, suit), mk(shinGeo, suit)];
    this.arms = [mk(armGeo, suit), mk(armGeo, suit)];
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
    this._mid = V(); this._d = V(); this._ld = V(); this._arm = V();
    this._hip = V(); this._foot = V(); this._knee = V(); this._n = V();
    this._sh = [V(), V()];
    this.hands = [V(), V()];
    this.p = Array.from({ length: 6 }, V); // displayed particle positions (upper body may crouch)

    // gait state
    this.phase = 0;
    this.run = 0;            // 0..1 how much of the run cycle is shown
    this.moveDir = V();      // horizontal direction of travel
    this.crouch = 0;         // m the hips are dropped (landing)
    this.crouchVel = 0;
    this._lastF = null;
    this._wasGrounded = true;
    this._fallSpeed = 0;
  }

  _segment(mesh, a, b, geoLen) {
    const d = this._d.subVectors(b, a);
    const len = d.length();
    mesh.position.addVectors(a, b).multiplyScalar(0.5);
    if (len > 1e-6) mesh.quaternion.setFromUnitVectors(Y, d.divideScalar(len));
    mesh.scale.set(1, Math.max(0.01, len / geoLen), 1);
  }

  // Two-bone IK: knee position for hip→foot, bending toward `hint`.
  _ik(hip, foot, a, b, hint, out) {
    const u = this._d.subVectors(foot, hip);
    const d = Math.min(Math.max(u.length(), 1e-4), (a + b) * 0.999);
    u.normalize();
    const x = (a * a - b * b + d * d) / (2 * d);
    const y = Math.sqrt(Math.max(0, a * a - x * x));
    const n = this._n.copy(hint).addScaledVector(u, -hint.dot(u));
    if (n.lengthSq() < 1e-8) n.set(0, 0, 1).addScaledVector(u, -u.z);
    n.normalize();
    return out.copy(hip).addScaledVector(u, x).addScaledVector(n, y);
  }

  // Gait + landing state from the (interpolated) feet motion. dt is real time.
  _gait(x, grounded, dt) {
    if (!(dt > 0)) return;
    const f = x[F];
    let vx = 0, vy = 0, vz = 0;
    if (this._lastF) { vx = (f.x - this._lastF.x) / dt; vy = (f.y - this._lastF.y) / dt; vz = (f.z - this._lastF.z) / dt; }
    else this._lastF = V();
    this._lastF.copy(f);
    const speed = Math.hypot(vx, vz);

    // run cycle: cadence rises with speed (≈3 steps/s at 7 m/s)
    const want = grounded ? THREE.MathUtils.smoothstep(speed, 0.4, 2.5) : 0;
    this.run += (want - this.run) * (1 - Math.exp(-dt * 10));
    if (speed > 0.3) {
      const k = 1 - Math.exp(-dt * 12);
      this.moveDir.x += (vx / speed - this.moveDir.x) * k;
      this.moveDir.z += (vz / speed - this.moveDir.z) * k;
    }
    this.phase += dt * Math.PI * 2 * Math.min(2.1, 0.55 + speed * 0.16) * (grounded ? 1 : 0.15);
    this.speed = speed;

    // landing: remember the fall speed, dip the hips on touchdown, spring back
    if (!grounded) this._fallSpeed = Math.max(0, -vy);
    if (grounded && !this._wasGrounded) this.crouchVel -= Math.min(4.5, this._fallSpeed * 0.32);
    this._wasGrounded = grounded;
    // critically-damped-ish spring back to the run bob
    const bob = this.run * 0.05 * (1 - Math.abs(Math.cos(this.phase)));
    const target = -bob;
    this.crouchVel += ((target - this.crouch) * 140 - this.crouchVel * 19) * dt;
    this.crouch = Math.max(-0.42, Math.min(0.05, this.crouch + this.crouchVel * dt));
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

  // b: the physics body (reads wing / chute / curl state only)
  update(x, ropes, grounded = false, dt = 0, b = null) {
    this._gait(x, grounded, dt);
    const ease = 1 - Math.exp(-(dt || 0) * 10);
    this.wingAmt += ((b && b.wing ? 1 : 0) - this.wingAmt) * ease; // spread over ~0.2 s
    this.curlAmt += ((b && b.curl ? 1 : 0) - this.curlAmt) * ease;
    // displayed positions: the upper body sinks by the crouch; feet stay planted
    const p = this.p;
    for (let i = 0; i < 6; i++) p[i].copy(x[i]);
    if (this.crouch < 0) for (const i of [S, C, B, H, A]) p[i].y += this.crouch;
    if (this.run > 0.01) { // lean into the run
      const lean = (0.13 + 0.07 * THREE.MathUtils.smoothstep(this.speed || 0, 7, 10)) * this.run, md = this.moveDir;
      for (const i of [S, A]) { p[i].x += md.x * lean; p[i].z += md.z * lean; }
      for (const i of [C, B]) { p[i].x += md.x * lean * 0.5; p[i].z += md.z * lean * 0.5; }
    }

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

    // head (tucks toward the chest when curled)
    this.head.position.copy(p[S]).addScaledVector(up, 0.24 - 0.1 * this.curlAmt).addScaledVector(fwd, 0.1 * this.curlAmt);
    this._m.makeBasis(right, up, fwd).setPosition(
      this.head.position.x + fwd.x * 0.1 + up.x * 0.01,
      this.head.position.y + fwd.y * 0.1 + up.y * 0.01,
      this.head.position.z + fwd.z * 0.1 + up.z * 0.01);
    this.visor.matrix.copy(this._m);

    // legs: hip → knee (IK) → foot. Running moves each foot along the
    // direction of travel and lifts it on the forward swing.
    const legDir = this._ld.subVectors(p[F], p[H]).normalize();
    const footFwd = this._mid.copy(fwd).addScaledVector(legDir, -fwd.dot(legDir)).normalize();
    const footRight = this._a.crossVectors(legDir, footFwd).negate();
    const run = this.run, md = this.moveDir;
    const fast = THREE.MathUtils.smoothstep(this.speed || 0, 7, 10); // sprinting: longer, higher stride
    const stride = run * (0.42 + 0.14 * fast), lift = run * (0.3 + 0.1 * fast);
    for (let i = 0; i < 2; i++) {
      const s = i === 0 ? -1 : 1;
      const ph = this.phase + (i ? Math.PI : 0);
      const hip = this._hip.copy(p[H]).addScaledVector(right, 0.1 * s);
      const foot = this._foot.copy(p[F]).addScaledVector(footRight, (0.12 + 0.2 * this.wingAmt) * s);
      if (run > 0.01) {
        foot.x += md.x * stride * Math.sin(ph);
        foot.z += md.z * stride * Math.sin(ph);
        foot.y += lift * Math.max(0, Math.cos(ph));
      }
      if (this.curlAmt > 0.01) { // ball: feet pulled in to the hips, knees to the chest
        const c = this.curlAmt;
        foot.lerp(this._ck.copy(hip).lerp(p[F], 0.35), c);
      }
      const hint = this.curlAmt > 0.5 ? up : footFwd;
      const knee = this._ik(hip, foot, THIGH, SHIN, hint, this._knee);
      this.knees[i].copy(knee); this.feet[i].copy(foot); this.hips[i].copy(hip);
      this._segment(this.thighs[i], hip, knee, 1);
      this._segment(this.shins[i], knee, foot, 1);
      const sole = this._b.copy(legDir).negate();
      this._m.makeBasis(footRight, sole, footFwd).setPosition(
        foot.x + footFwd.x * 0.06, foot.y + footFwd.y * 0.06, foot.z + footFwd.z * 0.06);
      this.shoes[i].matrix.copy(this._m);
    }

    // arms: shoulder → physical hand. Holding a rope both hands grip at the hand
    // point; otherwise each arm follows the physical arm direction, plus the
    // counter-swing of the run cycle.
    const armDir = this._arm.subVectors(p[A], p[S]).normalize();
    for (let i = 0; i < 2; i++) {
      const s = i === 0 ? -1 : 1;
      const sh = this._sh[i].copy(p[S]).addScaledVector(right, 0.21 * s).addScaledVector(up, -0.02);
      const hand = this.hands[i];
      const r = ropes[i] || ropes[1 - i];
      if (r) hand.copy(p[A]).addScaledVector(right, 0.05 * s);
      else if (this.wingAmt > 0.01) { // arms spread out to the sides, a little toward the head
        const w = this.wingAmt;
        hand.copy(armDir).multiplyScalar(1 - w).addScaledVector(right, (0.12 + 0.9 * w) * s).addScaledVector(up, 0.25 * w);
        hand.normalize().multiplyScalar(ARM).add(sh);
      } else {
        hand.copy(armDir).addScaledVector(right, 0.12 * s);
        if (run > 0.01) hand.addScaledVector(md, -0.7 * run * Math.sin(this.phase + (i ? Math.PI : 0)));
        hand.normalize().multiplyScalar(ARM).add(sh);
      }
      if (this.curlAmt > 0.01 && !r) { // hug the knees
        hand.lerp(this.knees[i], this.curlAmt);
        const d = hand.distanceTo(sh);
        if (d > ARM) hand.sub(sh).multiplyScalar(ARM / d).add(sh);
      }
      this._segment(this.arms[i], sh, hand, 1);
      this.gloves[i].position.copy(hand);
    }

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
}

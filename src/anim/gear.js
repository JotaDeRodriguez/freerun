// Gear: everything attached to the body, drawn from the posed RIG (not the physics
// particles): ropes (each out of its own fist), wingsuit membranes, parachute canopy + lines.
// Call update() after rig.apply(pose) and rig.grip(...) for the frame.
import * as THREE from 'three';

const Yax = new THREE.Vector3(0, 1, 0);
const V = () => new THREE.Vector3();
const clamp = THREE.MathUtils.clamp;
const damp = (dt, rate) => 1 - Math.exp(-dt * rate);
const SIDES = ['l', 'r'];
const NM = {};
for (const sd of SIDES) {
  NM[sd] = {};
  for (const b of ['upperarm', 'clavicle', 'thigh', 'calf', 'hand', 'index_01', 'middle_01', 'middle_03']) NM[sd][b] = `${b}_${sd}`;
}

export const GEAR_TUNING = {
  ROPE_R: 0.025,       // m rope radius (thin cylinders)
  MAXPTS: 48,          // rope polyline points
  MAXMARK: 160,        // metre marks per rope
  SAG_SEGS: 18,        // points of a sagging free part
  WING_RATE: 10,       // 1/s membrane spread (≈ 0.2 s)
  TAIL: 0.1,           // m of rope sticking out below the (lowest) fist
  TAIL_SEGS: 3,
  FIST_IN: 0.022,      // m, rope end: knuckle line moved this far into the palm
};
const G = GEAR_TUNING;

export class Gear {
  constructor(scene) {
    this.scene = scene;
    const accent = new THREE.MeshStandardMaterial({ color: '#ff8a1f', roughness: 0.4 });

    // ---- ropes (ported from the old CharacterView): anchor → wraps → (sagging) free part → fist
    const MAXPTS = G.MAXPTS, MAXMARK = G.MAXMARK;
    const ropeMat = new THREE.MeshStandardMaterial({ color: '#f4f1ea', roughness: 0.6, emissive: '#333' });
    const cylGeo = new THREE.CylinderGeometry(G.ROPE_R, G.ROPE_R, 1, 6);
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
      for (let k = 0; k < MAXMARK; k++) marks.setColorAt(k, (k + 1) % 5 === 0 ? markHot : markDark); // mark k: k+1 m from the anchor
      marks.count = 0;
      marks.frustumCulled = false;
      const dg = new THREE.BufferGeometry();
      dg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAXPTS * 3), 3));
      dg.setAttribute('lineDistance', new THREE.BufferAttribute(new Float32Array(MAXPTS), 1));
      const dash = new THREE.Line(dg, dashMat);
      dash.frustumCulled = false;
      dash.renderOrder = 1;
      segs.visible = line.visible = knot.visible = marks.visible = dash.visible = false;
      scene.add(segs, line, knot, marks, dash);
      return { segs, line, knot, marks, dash };
    });
    this._pts = Array.from({ length: MAXPTS }, V);
    this._q = new THREE.Quaternion();
    this._mm = new THREE.Matrix4();
    this._ms = [new THREE.Vector3(1, 1, 1), new THREE.Vector3(1.3, 2.2, 1.3)];
    this._sc = V(); this._mp = V(); this._md = V();

    // ---- wingsuit membranes: per side (shoulder, wrist, hip, knee) = 2 tris, leg wing 3 tris
    const NT = 7;
    const wg = new THREE.BufferGeometry();
    wg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(NT * 9), 3));
    wg.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(NT * 9), 3));
    this.wingMesh = new THREE.Mesh(wg, new THREE.MeshStandardMaterial({ color: '#ff8a1f', roughness: 0.6, side: THREE.DoubleSide }));
    this.wingMesh.castShadow = true;
    this.wingMesh.frustumCulled = false;
    this.wingMesh.visible = false;
    scene.add(this.wingMesh);
    this.wingAmt = 0;

    // ---- parachute: bent ram-air canopy with orange/white cells; 4 riser line groups to
    // the shoulders, 2 brake lines to the hands
    const cg = new THREE.BoxGeometry(8, 0.45, 2.8, 16, 1, 1).toNonIndexed();
    const cp = cg.attributes.position, cc = new Float32Array(cp.count * 3);
    const orange = new THREE.Color('#ff8a1f'), white = new THREE.Color('#f4f1ea');
    for (let k = 0; k < cp.count; k += 3) {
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
    const NL = 4 * 3 + 2; // per side: 2 risers × (riser + 2 lines fanning) … see update
    const lg2 = new THREE.BufferGeometry();
    lg2.setAttribute('position', new THREE.BufferAttribute(new Float32Array(NL * 2 * 3), 3));
    this.chuteLines = new THREE.LineSegments(lg2, new THREE.LineBasicMaterial({ color: '#e8e6e1', transparent: true, opacity: 0.75 }));
    this.chuteLines.frustumCulled = false;
    this.chuteLines.visible = false;
    scene.add(this.canopy, this.chuteLines);

    // scratch
    this._cm = new THREE.Matrix4(); this._cu = V(); this._cfw = V(); this._crt = V(); this._cc = V(); this._ck = V();
    this._a = V(); this._b = V(); this._d = V(); this._t = V(); this._t2 = V(); this._n = V();
    this._J = {}; // joint world positions this frame
    for (const n of ['upperarm_l', 'upperarm_r', 'hand_l', 'hand_r', 'thigh_l', 'thigh_r', 'calf_l', 'calf_r',
      'foot_l', 'foot_r', 'pelvis', 'head', 'neck_01', 'spine_03', 'lowerarm_l', 'lowerarm_r', 'clavicle_l', 'clavicle_r']) this._J[n] = V();
    this._tips = [V(), V()];
    this._head = V();
    this.rig = null;
  }

  // World point where a rope leaves the fist of `side` ('l' / 'r' or 0 / 1): on the
  // knuckle line between the index and middle finger bases, pushed into the palm.
  // Valid after update() (or any time after rig.apply + rig.grip if a rig was seen).
  handTip(side, out = new THREE.Vector3()) {
    const sd = side === 1 || side === 'r' ? 'r' : 'l';
    const rig = this.rig;
    if (!rig) return out.set(0, 0, 0);
    const B = rig.B;
    const hand = B[NM[sd].hand], idx = B[NM[sd].index_01], mid = B[NM[sd].middle_01];
    hand.getWorldPosition(this._a);
    idx.getWorldPosition(out);
    mid.getWorldPosition(this._b);
    out.lerp(this._b, 0.5);
    // palm normal: from the knuckles toward the curled middle fingertip (whatever the grip)
    const tipB = B[NM[sd].middle_03];
    if (tipB) {
      tipB.getWorldPosition(this._t);
      const n = this._t.sub(this._b);
      const ax = this._t2.subVectors(this._b, this._a).normalize();
      n.addScaledVector(ax, -n.dot(ax));
      const l = n.length();
      if (l > 1e-5) out.addScaledVector(n, G.FIST_IN / l);
    }
    return out;
  }

  // rig: posed Rig, ropes: [left, right] (rope objects or null), body: physics Body, dt (s)
  update(rig, ropes, body, dt) {
    this.rig = rig;
    dt = clamp(dt || 0, 0, 1 / 30);
    const J = this._J;
    for (const n in J) rig.B[n].getWorldPosition(J[n]);
    // head centre (for keeping rope tails out of the face)
    rig.B.head.getWorldQuaternion(this._q);
    this._head.copy(rig.tipOff.head).multiplyScalar(0.6).applyQuaternion(this._q).add(J.head);

    // ---- ropes
    for (let i = 0; i < 2; i++) {
      const r = ropes && ropes[i], rv = this.ropes[i];
      const vis = !!(r && r.anchor);
      rv.segs.visible = rv.line.visible = rv.knot.visible = rv.marks.visible = rv.dash.visible = vis;
      if (vis) {
        // the other hand helps on this rope if its fist sits on the rope's extension
        let other = null;
        const o = ropes[1 - i];
        if (!r.flying && !(o && o.anchor)) other = this.handTip(1 - i, this._tips[1 - i]);
        this._drawRope(rv, r, this.handTip(i, this._tips[i]), other);
      }
    }

    // ---- wingsuit
    const wingOn = !!(body && body.wing);
    this.wingAmt += ((wingOn ? 1 : 0) - this.wingAmt) * damp(dt, G.WING_RATE);
    if (!wingOn && this.wingAmt < 0.02) this.wingAmt = 0;
    this.wingMesh.visible = this.wingAmt > 0.02;
    if (this.wingMesh.visible) this._wing();

    // ---- parachute
    const chute = !!(body && body.chute);
    this.canopy.visible = this.chuteLines.visible = chute;
    if (chute) this._chute(body);
  }

  _wing() {
    const J = this._J, w = this.wingAmt;
    const pa = this.wingMesh.geometry.attributes.position, na = this.wingMesh.geometry.attributes.normal;
    let k = 0;
    const n = this._n, e1 = this._t, e2 = this._t2;
    const tri = (p1, p2, p3) => {
      e1.subVectors(p2, p1); e2.subVectors(p3, p1);
      n.crossVectors(e1, e2);
      const l = n.length(); if (l > 1e-9) n.divideScalar(l); else n.set(0, 1, 0);
      pa.setXYZ(k, p1.x, p1.y, p1.z); na.setXYZ(k++, n.x, n.y, n.z);
      pa.setXYZ(k, p2.x, p2.y, p2.z); na.setXYZ(k++, n.x, n.y, n.z);
      pa.setXYZ(k, p3.x, p3.y, p3.z); na.setXYZ(k++, n.x, n.y, n.z);
    };
    // folded: the outer points collapse onto the body (spread over ~0.2 s)
    const wrist = this._a, ank = this._b, mid = this._d, ankR = this._ck, sh = this._cc;
    for (const sd of SIDES) {
      sh.lerpVectors(J[NM[sd].upperarm], J[NM[sd].clavicle], 0.15);
      mid.lerpVectors(J[NM[sd].upperarm], J[NM[sd].thigh], 0.45);
      wrist.lerpVectors(mid, J[NM[sd].hand], w);
      tri(sh, wrist, J[NM[sd].thigh]);
      tri(wrist, J[NM[sd].calf], J[NM[sd].thigh]);
    }
    // leg wing: crotch – knees – ankles
    mid.addVectors(J.foot_l, J.foot_r).multiplyScalar(0.5);
    ank.lerpVectors(mid, J.foot_l, w);
    ankR.lerpVectors(mid, J.foot_r, w);
    const crotch = this._cu.copy(J.pelvis).lerp(mid, 0.12);
    tri(crotch, J.calf_l, J.calf_r);
    tri(J.calf_l, ank, ankR);
    tri(J.calf_l, ankR, J.calf_r);
    pa.needsUpdate = na.needsUpdate = true;
  }

  _chute(body) {
    const J = this._J;
    const open = THREE.MathUtils.smoothstep(body.chuteT || 0, 0, body.p ? body.p.chuteOpenTime : 1);
    const cu = this._cu;
    if (body.chuteForce && body.chuteForce.lengthSq() > 900) cu.copy(body.chuteForce).normalize(); else cu.set(0, 1, 0);
    const hd = body.chuteHeading || this._d.set(0, 0, 1);
    const cfw = this._cfw.copy(hd).addScaledVector(cu, -hd.dot(cu));
    if (cfw.lengthSq() < 1e-8) cfw.set(1, 0, 0).addScaledVector(cu, -cu.x);
    cfw.normalize();
    const crt = this._crt.crossVectors(cfw, cu);
    // riser points: just above each shoulder joint
    const shM = this._a.addVectors(J.upperarm_l, J.upperarm_r).multiplyScalar(0.5);
    const center = this._cc.copy(shM).addScaledVector(cu, 1.3 + 4.3 * open);
    const sx = 0.2 + 0.8 * open, sz = 0.35 + 0.65 * open;
    this._cm.makeBasis(crt, cu, this._d.copy(cfw).negate()).scale(this._b.set(sx, 1, sz)).setPosition(center);
    this.canopy.matrix.copy(this._cm);
    const la = this.chuteLines.geometry.attributes.position;
    let k = 0;
    const seg = (p, q) => { la.setXYZ(k++, p.x, p.y, p.z); la.setXYZ(k++, q.x, q.y, q.z); };
    const riser = this._t, conf = this._t2, corner = this._ck;
    for (const sd of SIDES) {
      const sgn = sd === 'l' ? -1 : 1; // crt = fwd × up = the pilot's right
      riser.copy(J[NM[sd].upperarm]).lerp(J[NM[sd].clavicle], 0.3).addScaledVector(cu, 0.1);
      conf.copy(riser).addScaledVector(cu, 0.45); // where the lines join the riser
      seg(riser, conf);
      for (const zc of [-1.1, 1.1]) for (const xs of [3.6, 1.6]) {
        corner.set(xs * sgn, -0.2 - 0.06 * xs * xs, zc).applyMatrix4(this._cm);
        seg(conf, corner);
      }
      // brake line: trailing edge outer corner → the hand (toggle)
      corner.set(3.6 * sgn, -0.2 - 0.06 * 3.6 * 3.6, 1.35).applyMatrix4(this._cm);
      this.handTip(sd, this._n);
      seg(this._n, corner);
    }
    la.needsUpdate = true;
    this.chuteLines.geometry.setDrawRange(0, k);
  }

  // Sag of a hanging rope of length L between points d apart (level catenary).
  static sag(d, L) {
    if (L <= d + 1e-3) return 0;
    if (d < 1e-3) return L / 2;
    const ratio = L / d;
    let lo = 1e-6, hi = 30;
    for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (Math.sinh(m) / m < ratio) lo = m; else hi = m; }
    const xx = (lo + hi) / 2, a = d / (2 * xx);
    return Math.min(L / 2, a * (Math.cosh(xx) - 1));
  }

  // One rope: anchor → wraps → free part (sagging if slack) → hand; cylinders, line,
  // dashes and length marks along it.
  _drawRope(rv, r, hand, other = null) {
    const pts = this._pts, MAX = G.MAXPTS;
    let n = 0;
    pts[n++].copy(r.anchor);
    const wraps = r.wraps || [];
    for (let k = 0; k < wraps.length && n < MAX - 20; k++) pts[n++].copy(wraps[k].p);
    const P = pts[n - 1];
    const chord = P.distanceTo(hand);
    const free = r.flying ? chord : (r.length || chord) - (r.fixed || 0);
    const sag = Gear.sag(chord, free);
    if (sag > 0.02) {
      const SS = G.SAG_SEGS;
      for (let k = 1; k < SS && n < MAX - 1; k++) {
        const t = k / SS;
        pts[n++].lerpVectors(P, hand, t).y -= 4 * sag * t * (1 - t);
      }
    }
    pts[n++].copy(hand);
    // tail: the rope runs on through the fist (and through the second hand if it holds the
    // same rope just below), then hangs a little
    if (!r.flying && n >= 2 && n < MAX - 5) {
      const d = this._t.subVectors(pts[n - 1], pts[n - 2]).normalize();
      if (other) {
        const w = this._t2.subVectors(other, hand);
        const along = w.dot(d), off = w.addScaledVector(d, -along).length();
        if (along > 0.03 && along < 0.3 && off < 0.08) { pts[n++].copy(other); }
      }
      const last = pts[n - 1];
      for (let k = 1; k <= G.TAIL_SEGS; k++) {
        const t = k / G.TAIL_SEGS;
        const bend = t * t;
        pts[n].copy(last).addScaledVector(d, G.TAIL * t * (1 - 0.5 * bend));
        pts[n].y -= G.TAIL * 0.5 * bend;
        // keep it out of the head
        const hc = this._head, dh = this._md.subVectors(pts[n], hc), dl = dh.length();
        if (dl < 0.17 && dl > 1e-6) pts[n].copy(hc).addScaledVector(dh, 0.17 / dl);
        n++;
      }
    }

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
        this._q.setFromUnitVectors(Yax, dir);
        this._mp.addVectors(a, b).multiplyScalar(0.5);
        rv.segs.setMatrixAt(nseg++, this._mm.compose(this._mp, this._q, this._sc.set(1, len, 1)));
        while (!r.flying && next <= s + len && nm < G.MAXMARK) {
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

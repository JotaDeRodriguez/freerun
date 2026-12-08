// The character as the player sees it: the rigged human, animated over the physics body.
//
//   ground  → Locomotion (planted feet, gait, landings, rolls, heavy landings)
//   air     → AirPoser gives a target pose + rope grips + foot targets + muscle tone,
//             the Ragdoll simulates the body toward it, pinned to the physics torso
//   switch  → the outgoing pose is held and crossfaded into the incoming one
//   gear    → ropes (each from its own hand), wingsuit membranes, parachute
//
// Purely cosmetic: nothing here feeds back into physics. Nothing is drawn until the
// model has loaded (there is no fallback body).
import * as THREE from 'three';
import { S, C, B, H, N } from '../physics.js';
import { Rig, frameFromUpFwd } from './rig.js';
import { Locomotion } from './locomotion.js';
import { Ragdoll } from './ragdoll.js';
import { AirPoser } from './airposes.js';
import { Gear } from './gear.js';
import { Exosuit } from './exosuit.js';

const FADE_TO_GROUND = 0.12, FADE_TO_AIR = 0.08; // s
const TELEPORT = 4;                               // m of hip travel in one frame = a respawn

export class CharacterView {
  constructor(scene, world, legLen = 0.9) {
    this.scene = scene;
    this.world = world;
    this.p = Array.from({ length: N }, () => new THREE.Vector3()); // displayed particles (POV camera)
    this.ready = false;
    this.gear = new Gear(scene);
    Rig.load(import.meta.env.BASE_URL + 'models/freerun-exo.glb', scene, legLen).then((rig) => {
      this.rig = rig;
      rig.exo = Exosuit.attach(rig, scene);
      this.loco = new Locomotion(rig, world);
      this.ragdoll = new Ragdoll(rig, world);
      this.air = new AirPoser(rig);
      this.pose = rig.newPose();      // displayed
      this.prev = rig.newPose();      // displayed last frame
      this.from = rig.newPose();      // held pose a crossfade starts from
      this.mode = '';
      this.fade = 0; this.fadeDur = 1;
      this.lastHip = new THREE.Vector3();
      this.rig.root.visible = false;  // until the first posed frame
      this.ready = true;
    }).catch((e) => console.error('[character] model failed to load', e));
    this._up = new THREE.Vector3(); this._fwd = new THREE.Vector3(); this._q = new THREE.Quaternion();
    this._torso = { pos: new THREE.Vector3(), q: new THREE.Quaternion() };
    this._d = new THREE.Vector3(); this.fromHip = new THREE.Vector3();
    this._limp = { legs: 0.12, arms: 0.1, spine: 0.25, head: 0.3 }; this._noFeet = [null, null];
    this.down = false;
  }

  // x: displayed particle positions, ropes: [left, right] (rope or flying shot or null),
  // grounded: physics ground contact, dt: s, b: the physics Body
  update(x, ropes, grounded = false, dt = 0, b = null) {
    for (let i = 0; i < N; i++) this.p[i].copy(x[i]);
    if (!this.ready || !b) return;
    dt = Math.min(Math.max(dt || 0, 0), 1 / 20);
    const rig = this.rig;

    // respawn / teleport: start everything over where the body is now
    const teleport = this.mode && this.lastHip.distanceTo(x[H]) > TELEPORT;
    this.lastHip.copy(x[H]);
    if (teleport) { this.mode = ''; this.loco.reset(); this.air.reset(); }

    // lying on the floor (knocked over, after a crash): the body is down, not standing —
    // the ragdoll lies limp until the physics gets back on its feet
    const upY = this._up.subVectors(x[S], x[H]).normalize().y;
    this.down = this.down ? upY < 0.75 : upY < 0.5;
    const onGround = !b.curl && !this.down && (grounded || b.rollT > 0 || b.stunT > 0);
    const mode = onGround ? 'ground' : 'air';
    if (mode !== this.mode) {
      if (this.mode) { // crossfade from what is on screen now
        this.from.copy(this.pose);
        this.fromHip.copy(x[H]);
        this.fade = 0; this.fadeDur = mode === 'ground' ? FADE_TO_GROUND : FADE_TO_AIR;
      } else this.fade = this.fadeDur = 1;
      if (mode === 'ground') this.loco.reset();
      else this.air.resetFilters(); // de-jitter history is stale after time on the ground
    }

    let out;
    if (mode === 'ground') {
      out = this.loco.update(x, b, dt);
    } else {
      const t = this.airT = this.air.update(x, b, ropes, dt);
      const torso = this._torso;
      torso.pos.copy(x[H]);
      if (t.torsoQ) torso.q.copy(t.torsoQ); // de-jittered physics torso frame
      else frameFromUpFwd(this._up.subVectors(x[S], x[H]), this._fwd.subVectors(x[C], x[B]), torso.q);
      if (mode !== this.mode) {
        // the ragdoll takes over from the pose on screen, carrying its motion
        if (this.mode) this.ragdoll.reset(this.pose, this.prev, dt);
        else this.ragdoll.reset(t.pose, t.pose, dt);
      }
      let tone = t.tone, feet = t.feet;
      if (this.down && grounded && !b.curl) { tone = this._limp; feet = this._noFeet; } // lying: let it go
      out = this.ragdoll.step(dt, t.pose, { torso, hands: t.hands, feet, tone });
    }
    this.mode = mode;

    this.prev.copy(this.pose);
    if (this.fade < this.fadeDur) {
      this.fade += dt;
      // the held pose travels with the hips
      const d = this._d.subVectors(x[H], this.fromHip);
      this.fromHip.copy(x[H]);
      this.from.pos.add(d);
      for (const n in this.from.p) this.from.p[n].add(d);
      const k = THREE.MathUtils.smoothstep(this.fade / this.fadeDur, 0, 1);
      this.pose.blend(this.from, out, k);
      rig.fk(this.pose);
    } else this.pose.copy(out);

    rig.apply(this.pose);
    const g = mode === 'ground' ? this.loco.grip : this.airT.grip;
    rig.grip('l', g[0]); rig.grip('r', g[1]);
    rig.root.visible = true;
    rig.exo?.update();
    this.gear.update(rig, ropes, b, dt);
  }
}

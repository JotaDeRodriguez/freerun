// Actual game-asset skinning, animation, harness, and winch endpoint regression checks.
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { Rig, SEGMENTS } from '../src/anim/rig.js';
import { Exosuit } from '../src/anim/exosuit.js';
import { Gear } from '../src/anim/gear.js';
import { AirPoser } from '../src/anim/airposes.js';
import { Ragdoll } from '../src/anim/ragdoll.js';
import { Locomotion } from '../src/anim/locomotion.js';
import { Body, DEFAULTS, N, H, S, C, B } from '../src/physics.js';

const bytes = await readFile(new URL('../public/models/freerun-exo.glb', import.meta.url));
const gltf = await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), '');
const scene = new THREE.Scene();
const rig = new Rig(gltf, scene, DEFAULTS.legLen);
rig.exo = Exosuit.attach(rig, scene);
assert(rig.exo, 'game asset must contain winch and harness sockets');
const meshes = [];
rig.model.traverse(o => { if (o.isMesh) meshes.push(o); });
assert(meshes.length <= 12, 'armor details must be merged for gameplay');
assert(meshes.every(o => o.isSkinnedMesh), 'all exported body/armor must be animated');
const cobalt = meshes.find(o => o.material.color.getHexString() === '315cff');
assert(cobalt, 'the cobalt frame palette is retained');
assert.equal(cobalt.material.anisotropy || 0, 0, 'UV-less game geometry must not enable an undefined anisotropy tangent');
// Existing animator joint frames must survive the Blender round trip.
const originalBytes = await readFile(new URL('../public/models/malebase.glb', import.meta.url));
const originalDoc = JSON.parse(originalBytes.subarray(20, 20 + originalBytes.readUInt32LE(12)));
const parents = new Map(), world = new Map();
originalDoc.nodes.forEach((n, i) => n.children?.forEach(c => parents.set(c, i)));
function originalMatrix(i) {
  if (world.has(i)) return world.get(i);
  const n = originalDoc.nodes[i], m = n.matrix ? new THREE.Matrix4().fromArray(n.matrix) : new THREE.Matrix4().compose(
    new THREE.Vector3().fromArray(n.translation || [0, 0, 0]), new THREE.Quaternion().fromArray(n.rotation || [0, 0, 0, 1]),
    new THREE.Vector3().fromArray(n.scale || [1, 1, 1]));
  if (parents.has(i)) m.premultiply(originalMatrix(parents.get(i)));
  world.set(i, m);return m;
}
for (const name of SEGMENTS) {
  const i = originalDoc.nodes.findIndex(n => n.name === name);
  assert(i >= 0);
  const expected = new THREE.Vector3().setFromMatrixPosition(originalMatrix(i)).add(new THREE.Vector3(0, .027, 0));
  assert(expected.distanceTo(rig.restP[name].clone().divideScalar(rig.k)) < 1e-4, `existing ${name} joint position survives export`);
}
const gear = new Gear(scene);
const flat = { query: () => [], raycast: (o, d, max) => d.y < 0 && o.y >= 0 && o.y / -d.y < max
  ? { distance: o.y / -d.y, point: new THREE.Vector3(o.x, 0, o.z), normal: new THREE.Vector3(0, 1, 0) } : null };
const body = new Body({ ...DEFAULTS }, flat);
body.reset(new THREE.Vector3(0, 0, 0), 0);
const loco = new Locomotion(rig, flat), air = new AirPoser(rig), ragdoll = new Ragdoll(rig, flat);
assert.equal(ragdoll.ropeBodies[0].name, 'lowerarm_l');
assert.equal(ragdoll.ropeBodies[1].name, 'lowerarm_r');

let frames = 0;
function inspect(pose, ropes = [null, null], grip = [0.2, 0.2]) {
  rig.apply(pose); rig.grip('l', grip[0]); rig.grip('r', grip[1]);
  rig.exo.update(); gear.update(rig, ropes, body, 1 / 60);
  for (const band of rig.exo.bands) {
    const pos = band.mesh.geometry.attributes.position;
    assert([...pos.array].every(Number.isFinite), 'webbing must never produce NaN');
    const a = new THREE.Vector3().fromBufferAttribute(pos, 0), b = new THREE.Vector3().fromBufferAttribute(pos, 1);
    assert(Math.abs(a.distanceTo(b) - 0.036 * rig.k) < 1e-6, 'webbing keeps its width as the body moves');
    for (let i = 0; i < band.nodes.length; i++) {
      const center = new THREE.Vector3();
      for (let k = 0; k < 4; k++) center.add(new THREE.Vector3().fromBufferAttribute(pos, i * 4 + k));
      center.multiplyScalar(0.25);
      assert(center.distanceTo(band.nodes[i].getWorldPosition(new THREE.Vector3())) < 1e-5, 'webbing must remain on its animated attachment');
    }
  }
  for (let i = 0; i < 2; i++) if (ropes[i]) {
    const socket = rig.exo.winchPoint(i), line = gear.ropes[i].line.geometry;
    const end = new THREE.Vector3().fromBufferAttribute(line.attributes.position, line.drawRange.count - 1);
    assert(socket.distanceTo(end) < 1e-4, 'rope terminates at the winch, without a fist tail');
  }
  for (const mesh of meshes) {
    mesh.skeleton.update();
    const p = new THREE.Vector3();
    for (const vi of [0, Math.floor(mesh.geometry.attributes.position.count / 2), mesh.geometry.attributes.position.count - 1]) {
      mesh.getVertexPosition(vi, p).applyMatrix4(mesh.matrixWorld);
      assert([p.x, p.y, p.z].every(Number.isFinite), 'skin deformation must remain finite');
      assert(p.distanceTo(pose.pos) < 3, 'armor must stay with the moving character');
    }
  }
  frames++;
}
inspect(rig.rest);
const original = rig.exo.winchPoint('l');
const turned = rig.newPose();
rig.fromRel(turned, rig.rest.pos.clone().add(new THREE.Vector3(5, 2, -3)), new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), 0.6), {
  upperarm_l: rig.rel(-1.1), lowerarm_l: rig.rel(-0.4), thigh_l: rig.rel(-0.8), calf_l: rig.rel(1.3),
});
inspect(turned);
assert(original.distanceTo(rig.exo.winchPoint('l')) > 2, 'winch follows animated lowerarm, not the baked swing pose');

for (let i = 0; i < 180; i++) {
  body.ctrl.move.set(0, 0, 0.6);body.step(1 / 120);body.step(1 / 120);
  inspect(loco.update(body.x, body, 1 / 60));
}
body.reset(new THREE.Vector3(0, 12, 0), 0);body.groundContact = false;body.airTime = 1;
body.attachRope(0, new THREE.Vector3(-3, 25, 4));
for (let i = 0; i < 90; i++) {
  body.step(1 / 120);body.step(1 / 120);
  const target = air.update(body.x, body, body.ropes, 1 / 60);
  if (!i) ragdoll.reset(target.pose, target.pose, 1 / 60);
  const torso = { pos: body.x[H], q: target.torsoQ || new THREE.Quaternion() };
  const pose = ragdoll.step(1 / 60, target.pose, { torso, hands: target.hands, feet: target.feet, tone: target.tone });
  inspect(pose, body.ropes, target.grip);
  assert(target.grip[0] <= 0.15, 'attached winch leaves the glove open');
}
body.attachRope(1, new THREE.Vector3(4, 27, -2));
for (let i = 0; i < 30; i++) {
  body.step(1 / 120);body.step(1 / 120);
  const target = air.update(body.x, body, body.ropes, 1 / 60);
  inspect(target.pose, body.ropes, target.grip);
  assert(target.grip.every(g => g <= .15), 'both winches work with open gloves');
}
console.log(JSON.stringify({ ok: true, frames, skinnedMeshes: meshes.length, harnessBands: rig.exo.bands.length,
  sockets: 28, assetBytes: bytes.length, checked: ['idle', 'moving/turned pose', 'running', 'rope swing/ragdoll', 'dual winches', 'fixed-width animated harness', 'winch cable endpoints'] }, null, 2));

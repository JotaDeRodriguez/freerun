// Animated load-bearing webbing for the Blender-authored FreeRun suit.
// Hard parts are skinned in the GLB; these bands follow named bone-local sockets.
import * as THREE from 'three';

const SIDES = ['l', 'r'];
const PATH = ['anchor', 'armguide', 'shoulder', 'backtop', 'backmid', 'hip', 'thigh', 'knee', 'shin', 'ankle', 'bootouter', 'bootsole', 'bootinner'];
const Z = new THREE.Vector3(0, 0, 1);

class LoadBand {
  constructor(nodes, material, width, thickness, scene) {
    this.nodes = nodes;
    this.width = width;
    this.thickness = thickness;
    this.points = nodes.map(() => new THREE.Vector3());
    this.out = nodes.map(() => new THREE.Vector3());
    this._q = new THREE.Quaternion();
    this._t = new THREE.Vector3(); this._w = new THREE.Vector3();
    this._n = new THREE.Vector3(); this._prev = new THREE.Vector3();
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(nodes.length * 12), 3).setUsage(THREE.DynamicDrawUsage));
    const index = [];
    for (let i = 0; i + 1 < nodes.length; i++) for (let j = 0; j < 4; j++) {
      const a = i * 4 + j, b = i * 4 + (j + 1) % 4;
      index.push(a, b, b + 4, a, b + 4, a + 4);
    }
    const last = (nodes.length - 1) * 4;
    index.push(0, 2, 1, 0, 3, 2, last, last + 1, last + 2, last, last + 2, last + 3);
    geometry.setIndex(index);
    this.mesh = new THREE.Mesh(geometry, material);
    this.mesh.name = 'Exo animated load band';
    this.mesh.frustumCulled = false;
    this.mesh.castShadow = true;
    this.mesh.visible = false;
    scene.add(this.mesh);
  }

  update(visible) {
    this.mesh.visible = visible;
    for (let i = 0; i < this.nodes.length; i++) {
      this.nodes[i].getWorldPosition(this.points[i]);
      this.nodes[i].getWorldQuaternion(this._q);
      this.out[i].copy(Z).applyQuaternion(this._q);
    }
    const position = this.mesh.geometry.attributes.position;
    for (let i = 0; i < this.nodes.length; i++) {
      const p = this.points[i];
      this._t.subVectors(this.points[Math.min(i + 1, this.nodes.length - 1)], this.points[Math.max(0, i - 1)]);
      if (this._t.lengthSq() < 1e-10) this._t.set(0, 1, 0);
      this._t.normalize();
      this._w.crossVectors(this._t, this.out[i]);
      if (this._w.lengthSq() < 1e-8) {
        this._w.copy(i ? this._prev : Z).addScaledVector(this._t, -this._w.dot(this._t));
        if (this._w.lengthSq() < 1e-8) this._w.set(1, 0, 0);
      }
      this._w.normalize();
      if (i && this._w.dot(this._prev) < 0) this._w.negate();
      this._prev.copy(this._w);
      this._n.crossVectors(this._w, this._t).normalize();
      for (let j = 0; j < 4; j++) {
        const w = (j === 0 || j === 3 ? -1 : 1) * this.width / 2;
        const n = (j < 2 ? -1 : 1) * this.thickness / 2;
        position.setXYZ(i * 4 + j, p.x + this._w.x * w + this._n.x * n,
          p.y + this._w.y * w + this._n.y * n, p.z + this._w.z * w + this._n.z * n);
      }
    }
    position.needsUpdate = true;
    this.mesh.geometry.computeVertexNormals();
  }
}

export class Exosuit {
  static attach(rig, scene) {
    if (!rig.model.getObjectByName('exo_winch_l')) return null;
    return new Exosuit(rig, scene);
  }

  constructor(rig, scene) {
    this.rig = rig;
    this.outlets = {};
    this.restOutlet = {};
    this.wristOffset = {};
    this.bands = [];
    this._offset = new THREE.Vector3();
    const material = new THREE.MeshStandardMaterial({ color: '#ffe500', roughness: 0.8, metalness: 0,
      emissive: '#3d3600', emissiveIntensity: 0.05, side: THREE.DoubleSide });
    rig.root.updateMatrixWorld(true);
    for (const side of SIDES) {
      const get = (name) => {
        const node = rig.model.getObjectByName(`exo_${name}_${side}`);
        if (!node) throw new Error(`exosuit: missing ${name}_${side} socket`);
        return node;
      };
      this.outlets[side] = get('winch');
      this.restOutlet[side] = this.outlets[side].getWorldPosition(new THREE.Vector3());
      this.wristOffset[side] = this.restOutlet[side].clone().sub(rig.restP[`hand_${side}`])
        .applyQuaternion(rig.restQ[`lowerarm_${side}`].clone().invert());
      this.bands.push(new LoadBand(PATH.map(get), material, 0.036 * rig.k, 0.003 * rig.k, scene));
    }
    this.update();
  }

  winchPoint(side, out = new THREE.Vector3()) {
    return this.outlets[side === 1 || side === 'r' ? 'r' : 'l'].getWorldPosition(out);
  }

  wristTarget(side, forearmRotation, outletTarget, out) {
    this._offset.copy(this.wristOffset[side]).applyQuaternion(forearmRotation);
    return out.copy(outletTarget).sub(this._offset);
  }

  update() {
    this.rig.root.updateMatrixWorld(true);
    for (const band of this.bands) band.update(this.rig.root.visible);
  }
}

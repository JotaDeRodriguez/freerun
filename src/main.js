import * as THREE from 'three';
import { GUI } from 'three/addons/libs/lil-gui.module.min.js';
import { World } from './world.js';
import { Body, DEFAULTS, HANDS, N } from './physics.js';
import { Input } from './input.js';
import { CharacterView } from './anim/view.js';
import { STAGES } from './stages.js';
import { Game } from './game.js';

// ---------------------------------------------------------------- params
const STORE = 'freerun.params.v1';
const params = { ...DEFAULTS };
try {
  const saved = JSON.parse(localStorage.getItem(STORE) || 'null');
  const OLD_DEFAULTS = { jumpSpeed: 4.5, climbPower: 600, climbMaxSpeed: 1.5, ropeRange: 45, mShoulders: 30 }; // stale saved values get the new defaults
  if (saved) for (const k of Object.keys(DEFAULTS)) if (k in saved && saved[k] !== OLD_DEFAULTS[k]) params[k] = saved[k];
} catch { /* ignore */ }
const saveParams = () => { try { localStorage.setItem(STORE, JSON.stringify(params)); } catch { /* ignore */ } };

// ---------------------------------------------------------------- renderer / scene
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.0;
renderer.shadowMap.autoUpdate = false; // drawn once per frame, shared by the main and POV views
document.body.appendChild(renderer.domElement);

const SKY = new THREE.Color('#a9cbe9');
const scene = new THREE.Scene();
scene.background = SKY;
// ---------------------------------------------------------------- stage
// ?stage=<id> (or the last one picked) — see stages.js. Switching stage reloads the page.
const STAGE_KEY = 'freerun.stage';
const query = new URLSearchParams(location.search);
const wantStage = query.get('stage') || (query.get('city') === 'proc' ? 'proc' : null) ||
  (() => { try { return localStorage.getItem(STAGE_KEY); } catch { return null; } })();
let stageDef = STAGES.find((st) => st.id === wantStage) || STAGES[0];
let stage;
try { stage = await stageDef.load(); }
catch (e) {
  console.warn(`stage ${stageDef.id} failed to load, using the test city`, e);
  stageDef = STAGES.find((st) => st.id === 'proc');
  stage = await stageDef.load();
}
const city = stage.city || null;
scene.fog = new THREE.Fog(SKY, stage.fog[0], stage.fog[1]);

const camera = new THREE.PerspectiveCamera(70, innerWidth / innerHeight, 0.1, stage.far);
// character's-eye picture-in-picture (bottom right)
const povCam = new THREE.PerspectiveCamera(85, 16 / 9, 0.05, stage.far);
const POV_KEY = 'freerun.pov';
const povOpts = { on: (() => { try { return localStorage.getItem(POV_KEY) !== '0'; } catch { return true; } })() };
const setPov = (on) => { povOpts.on = on; try { localStorage.setItem(POV_KEY, on ? '1' : '0'); } catch { /* ignore */ } };

scene.add(new THREE.HemisphereLight('#dceaff', '#6d625a', 1.3));
const sun = new THREE.DirectionalLight('#fff1dc', 2.4);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
const sc = sun.shadow.camera;
sc.left = sc.bottom = -70; sc.right = sc.top = 70; sc.near = 1; sc.far = 1500; // sun sits 700 m out: above the tallest towers
const SUN_DIR = new THREE.Vector3(45, 90, 30).normalize();
sun.shadow.bias = -0.0004;
sun.shadow.normalBias = 0.04;
scene.add(sun, sun.target);

const world = new World(scene, renderer, city, stage.build);
const body = new Body(params, world);
const PLACE_KEY = stageDef.id === 'midtown' ? 'freerun.place' : `freerun.place.${stageDef.id}`;
// a spot picked from the aerial map (P / D-pad left), kept per stage
const PICKED = 'Picked spot (map)';
const PICK_KEY = `freerun.picked.${stageDef.id}`;
try {
  const p = JSON.parse(localStorage.getItem(PICK_KEY) || 'null');
  if (Array.isArray(p) && p.length === 3) stage.places = { [PICKED]: p, ...stage.places };
} catch { /* ignore */ }
const places = Object.keys(stage.places);
let place = (() => { try { return localStorage.getItem(PLACE_KEY); } catch { return null; } })();
if (!places.includes(place)) place = places[0] || null;
const ROOF_KEY = 'freerun.roofSpawn';
const spawnOpts = { roof: (() => { try { return localStorage.getItem(ROOF_KEY) !== '0'; } catch { return true; } })() };
const spawnAt = (name) => {
  const p = stage.places[name] || [0, 22];
  if (p.length === 3) return new THREE.Vector3(p[0], p[1], p[2]); // exact spot (training courses)
  const [x, z] = p;
  if (stage.roofSpawn && spawnOpts.roof) {
    const r = world.findRoof(x, z);
    if (r) return r;
  }
  return world.findOpen(x, z);
};
const SPAWN = spawnAt(place);
const SPAWN_YAW = Math.PI; // facing -z (Manhattan: uptown; training: down the courses)
body.reset(SPAWN, SPAWN_YAW);
const view = new CharacterView(scene, world, params.legLen);
const input = new Input(renderer.domElement);

// aim marker
const aimMarker = new THREE.Mesh(
  new THREE.RingGeometry(0.18, 0.3, 24),
  new THREE.MeshBasicMaterial({ color: '#7dff9a', transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthTest: false })
);
aimMarker.renderOrder = 10;
scene.add(aimMarker);
// free-aim markers, one per hand (L1)
const handMarkers = [0, 1].map(() => {
  const m = new THREE.Mesh(
    new THREE.RingGeometry(0.18, 0.3, 24),
    new THREE.MeshBasicMaterial({ color: '#7dff9a', transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthTest: false })
  );
  m.renderOrder = 10; m.visible = false;
  scene.add(m);
  return m;
});
// lock-on rings: where a web in flight will grab (fixed when the trigger was pulled)
const lockMarkers = [0, 1].map(() => {
  const m = new THREE.Mesh(
    new THREE.RingGeometry(0.22, 0.36, 24),
    new THREE.MeshBasicMaterial({ color: '#ff8a1f', transparent: true, opacity: 0.95, side: THREE.DoubleSide, depthTest: false })
  );
  m.renderOrder = 11;
  m.visible = false;
  scene.add(m);
  return m;
});

// trajectory trail (COM, last ~4 s)
const TRAIL = 240;
const trailGeo = new THREE.BufferGeometry();
const trailPos = new Float32Array(TRAIL * 3);
trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3));
const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: '#ff8a1f', transparent: true, opacity: 0.55 }));
trail.frustumCulled = false;
scene.add(trail);
let trailCount = 0;
const resetTrail = () => { trailCount = 0; trailGeo.setDrawRange(0, 0); };

// ---------------------------------------------------------------- GUI
const gui = new GUI({ title: 'Physics tuning' });
const onMass = () => { body.updateMasses(); saveParams(); };
const respawnSoon = () => { saveParams(); respawn(); };
{
  const f = gui.addFolder('Body (kg / m)');
  f.add(params, 'mShoulders', 5, 60, 0.5).name('head+shoulders').onChange(onMass);
  f.add(params, 'mHands', 0.5, 20, 0.5).name('arms+hands').onChange(onMass);
  f.add(params, 'mChest', 1, 20, 0.5).name('chest').onChange(onMass);
  f.add(params, 'mBack', 1, 20, 0.5).name('back').onChange(onMass);
  f.add(params, 'mHips', 5, 50, 0.5).name('hips+thighs').onChange(onMass);
  f.add(params, 'mFeet', 1, 30, 0.5).name('shins+feet').onChange(onMass);
  f.add(params, 'torsoLen', 0.3, 0.9, 0.01).name('torso len (respawns)').onFinishChange(respawnSoon);
  f.add(params, 'legLen', 0.5, 1.3, 0.01).name('leg len (respawns)').onFinishChange(respawnSoon);
  f.add(params, 'chestDepth', 0.05, 0.5, 0.01).name('roll inertia (respawns)').onFinishChange(respawnSoon);
  f.add(params, 'armLen', 0.3, 1, 0.01).name('arm len (respawns)').onFinishChange(respawnSoon);
  f.add(params, 'shoulderHalfWidth', 0.1, 0.35, 0.01).name('shoulder half-width (respawns)').onFinishChange(respawnSoon);
  f.close();
}
{
  const f = gui.addFolder('Hip muscle (internal torque)');
  f.add(params, 'hipMaxTorque', 0, 600, 5).name('max torque N·m');
  f.add(params, 'hipStiffness', 0, 4000, 10).name('stiffness');
  f.add(params, 'hipDamping', 0, 400, 1).name('damping');
  f.add(params, 'hipFlex', 0, 140, 1).name('legs fwd °');
  f.add(params, 'hipExt', 0, 90, 1).name('legs back °');
  f.add(params, 'hipSide', 0, 60, 1).name('legs side °');
}
{
  const f = gui.addFolder('Shoulder muscle (internal torque)');
  f.add(params, 'shoulderMaxTorque', 0, 600, 5).name('max torque N·m');
  f.add(params, 'shoulderStiffness', 0, 4000, 10).name('stiffness');
  f.add(params, 'shoulderDamping', 0, 400, 1).name('damping');
  f.close();
}
{
  const f = gui.addFolder('Rope');
  f.add(params, 'autoClimb').name('auto-climb while held');
  f.add(params, 'ropeRange', 5, 200, 1).name('range m');
  f.add(params, 'ropeSpeed', 0, 600, 5).name('web speed m/s (0 = instant)');
  f.add(params, 'climbPower', 0, 12000, 50).name('arm power W (per rope)');
  f.add(params, 'climbMaxSpeed', 0, 20, 0.1).name('max climb m/s (×2 both ropes)');
  f.add(params, 'climbBoost', 1, 8, 0.5).name('R1 climb boost ×');
  f.add(params, 'descendSpeed', 0, 20, 0.1).name('slide m/s');
  f.add(params, 'ropeCompliance', 0, 0.0005, 0.000001).name('stretch m/N');
  f.add(params, 'ropeWraps').name('wrap around buildings');
  f.add(params, 'freeAimCone', 5, 80, 1).name('L1 free-aim cone °');
  f.add(params, 'freeAimSpread', 0, 40, 1).name('L1 cone spread °');
  f.add(params, 'freeAimCurve', 1, 3, 0.1).name('L1 aim response curve');
  f.add(params, 'freeAimBulletTime').name('L1 bullet time');
}
{
  const f = gui.addFolder('Ground');
  f.add(params, 'friction', 0, 2, 0.01).name('friction μ');
  f.add(params, 'runSpeed', 0, 15, 0.1).name('run speed');
  f.add(params, 'sprintSpeed', 0, 15, 0.1).name('sprint speed (L3)');
  f.add(params, 'jumpSpeed', 0, 25, 0.1).name('jump m/s');
  f.close();
}
{
  const f = gui.addFolder('World / sim');
  f.add(params, 'gravity', 0, 25, 0.01);
  f.add(params, 'dragCoef', 0, 1.5, 0.01).name('air drag');
  f.add(params, 'timeScale', 0.05, 2, 0.01).name('time scale');
  f.add(params, 'substeps', 1, 20, 1);
  f.add(params, 'iterations', 1, 6, 1);
  f.close();
}
const goStage = (id) => {
  if (id === stageDef.id) return;
  try { localStorage.setItem(STAGE_KEY, id); } catch { /* ignore */ }
  location.search = `?stage=${id}`;
};
gui.add({ stage: stageDef.id }, 'stage', Object.fromEntries(STAGES.map((st) => [st.name, st.id])))
  .name('stage (touchpad / M)').onChange(goStage);
const placeObj = { place };
const onPlace = (name) => {
  place = name;
  try { localStorage.setItem(PLACE_KEY, name); } catch { /* ignore */ }
  SPAWN.copy(spawnAt(name));
  respawn();
};
let placeCtl = gui.add(placeObj, 'place', places).name('location').onChange(onPlace);
gui.add({ map: () => aerial.toggle(true) }, 'map').name('pick spawn on map (P)');
if (stage.roofSpawn) gui.add(spawnOpts, 'roof').name('spawn on a roof').onChange((v) => {
  try { localStorage.setItem(ROOF_KEY, v ? '1' : '0'); } catch { /* ignore */ }
  SPAWN.copy(spawnAt(place));
  respawn();
});
gui.add(povOpts, 'on').name('POV view (R3 / V)').onChange(setPov).listen();
gui.add({ r: () => { game.resetObjectives(); flash('objectives reset'); } }, 'r').name('reset objectives');
gui.add({ respawn: () => respawn() }, 'respawn').name('respawn (Options / R)');
gui.add({ copy: () => {
  navigator.clipboard?.writeText(JSON.stringify(params, null, 2)).then(() => flash('params copied'), () => flash('clipboard blocked'));
} }, 'copy').name('copy params JSON');
gui.add({ reset: () => {
  Object.assign(params, DEFAULTS);
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
  saveParams(); respawn();
} }, 'reset').name('reset to defaults');
gui.onFinishChange(saveParams);
gui.close();

// ---------------------------------------------------------------- HUD
const $ = (id) => document.getElementById(id);
const hudStats = $('stats'), reticle = $('reticle'), aimDist = $('aimdist'), flashEl = $('flash'), padEl = $('pad'), helpEl = $('help');
let flashTimer = 0;
function flash(msg, color = '#f3f1ec') {
  flashEl.textContent = msg;
  flashEl.style.color = color;
  flashEl.classList.add('show');
  flashTimer = 1.1;
}

// ---------------------------------------------------------------- stage menu
const stageMenu = (() => {
  const root = $('stages'), list = $('stage-list');
  let sel = Math.max(0, STAGES.indexOf(stageDef));
  const items = STAGES.map((st, i) => {
    const li = document.createElement('li');
    li.innerHTML = `<span class="n"></span><span class="cur"></span><div class="d"></div>`;
    li.querySelector('.n').textContent = st.name;
    li.querySelector('.d').textContent = st.desc;
    if (st === stageDef) li.querySelector('.cur').textContent = 'current';
    li.addEventListener('mouseenter', () => { sel = i; paint(); });
    li.addEventListener('click', () => { sel = i; menu.choose(); });
    list.appendChild(li);
    return li;
  });
  const paint = () => items.forEach((li, i) => li.classList.toggle('sel', i === sel));
  root.addEventListener('click', (e) => { if (e.target === root) menu.toggle(false); });
  const menu = {
    isOpen: false,
    toggle(open = !this.isOpen) {
      this.isOpen = open;
      root.classList.toggle('hidden', !open);
      if (open) { sel = Math.max(0, STAGES.indexOf(stageDef)); paint(); document.exitPointerLock?.(); }
    },
    move(d) { sel = (sel + d + STAGES.length) % STAGES.length; paint(); },
    choose() {
      const st = STAGES[sel];
      if (st === stageDef) { this.toggle(false); return; }
      list.querySelectorAll('.cur')[sel].textContent = 'loading…';
      goStage(st.id);
    },
  };
  paint();
  return menu;
})();

const game = new Game(stageDef.id, flash);
const gameEl = $('game');
const hits = { crash: -1 };
const xTap = { t: 0 };
const shots = [null, null]; // webs in flight
const viewRopes = [null, null];

// ---------------------------------------------------------------- camera state
let camYaw = 0, camPitch = 0.22;
const CAM_DIST = 6.5, SHOULDER = 0.7;
const camPivot = new THREE.Vector3().copy(SPAWN).setY(SPAWN.y + 1.6);
const camFwd = new THREE.Vector3(), camRight = new THREE.Vector3();
const aimC = { valid: false, hit: null, dist: 0 }, aim = aimC;
const handAim = [0, 1].map(() => ({ valid: false, hit: null, dist: 0 }));
let freeAim = false;
const aimSm = [{ x: 0, y: 0 }, { x: 0, y: 0 }]; // smoothed, curved free-aim sticks
const conesEl = $('cones'), conePolys = [...conesEl.querySelectorAll('polygon')], hrets = [$('hret0'), $('hret1')];
const faC = new THREE.Vector3(), faR = new THREE.Vector3(), faD = new THREE.Vector3(), faP = new THREE.Vector3();
// L1 free aim: a stick deflection picks a direction in its hand's cone (camera space,
// cone centred `spread` to that side of the view; full tilt = the cone's edge)
function freeAimDir(h, sx, sy, out) {
  const off = THREE.MathUtils.degToRad(params.freeAimSpread) * (h ? 1 : -1);
  faC.set(Math.sin(off), 0, -Math.cos(off));
  faR.set(Math.cos(off), 0, Math.sin(off));
  const m = Math.min(1, Math.hypot(sx, sy));
  const th = m * THREE.MathUtils.degToRad(params.freeAimCone);
  out.copy(faC).multiplyScalar(Math.cos(th));
  if (m > 1e-4) out.addScaledVector(faR, Math.sin(th) * sx / m).add(faD.set(0, -Math.sin(th) * sy / m, 0));
  return out.applyQuaternion(camera.quaternion);
}
function toScreen(dir) { // world direction → CSS px (null if behind the camera)
  faP.copy(camera.position).addScaledVector(dir, 10).project(camera);
  if (faP.z > 1) return null;
  return [(faP.x + 1) / 2 * innerWidth, (1 - faP.y) / 2 * innerHeight];
}

function respawn() {
  body.reset(SPAWN, SPAWN_YAW);
  camPivot.copy(SPAWN).setY(SPAWN.y + 1.6);
  camYaw = 0; camPitch = 0.22;
  resetTrail();
  game.reset();
  flash('respawned');
}

// ---------------------------------------------------------------- aerial spawn picker
// P / D-pad left: fly up over the stage, pan / zoom / rotate, click (or ✕ on the
// centre cross) to put the spawn there. Roof tops are used as they are; a click
// on a wall drops you on the nearest open street instead.
const aerial = (() => {
  const target = new THREE.Vector3(), ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
  const hintEl = $('maphint'), crossEl = $('mapcross');
  let yaw = 0, tilt = 0.25, height = 300, savedFog = null;
  const cursor = { x: 0, y: 0, inside: false, drag: 0, moved: 0, lx: 0, ly: 0 };
  const hover = { pt: null, spawn: null };
  const el = renderer.domElement;

  // markers: a tall beam + ring on the spot under the cursor (green) and at the current spawn (orange)
  const mk = (color, opacity) => {
    const g = new THREE.Group();
    const beam = new THREE.Mesh(new THREE.CylinderGeometry(0.5, 0.5, 1, 10, 1, true).translate(0, 0.5, 0),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: opacity * 0.6, depthWrite: false }));
    const ring = new THREE.Mesh(new THREE.RingGeometry(1.2, 2, 32).rotateX(-Math.PI / 2),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide, depthTest: false }));
    ring.renderOrder = 12;
    g.add(beam, ring); g.visible = false; g.beam = beam;
    scene.add(g);
    return g;
  };
  const hoverMk = mk('#7dff9a', 0.95), spawnMk = mk('#ff8a1f', 0.8);
  const placeMk = (m, p) => {
    m.position.copy(p);
    const s = Math.max(0.6, height / 120);
    m.scale.set(s, 1, s);
    m.beam.scale.y = Math.max(30, height * 0.4);
  };

  // where a pick would put the character
  const spawnFor = (hit) => {
    if (hit.normal.y > 0.5 && hit.point.y > 0.05) return hit.point.clone();       // a roof
    if (hit.normal.y > 0.5) return world.findOpen(hit.point.x, hit.point.z, 1.5); // the street
    return world.findOpen(hit.point.x, hit.point.z);                             // a wall: nearest open ground
  };
  const pickAt = (sx, sy) => {
    ndc.set((sx / innerWidth) * 2 - 1, -(sy / innerHeight) * 2 + 1);
    ray.setFromCamera(ndc, camera);
    return world.raycast(ray.ray.origin, ray.ray.direction, stage.far * 1.5, 0, true);
  };
  const commit = () => {
    if (!hover.spawn) { flash('nothing there', '#ff8a6b'); return; }
    const p = hover.spawn;
    const arr = [+p.x.toFixed(2), +p.y.toFixed(2), +p.z.toFixed(2)];
    try { localStorage.setItem(PICK_KEY, JSON.stringify(arr)); } catch { /* ignore */ }
    if (!(PICKED in stage.places)) {
      stage.places = { [PICKED]: arr, ...stage.places };
      places.unshift(PICKED);
      placeCtl = placeCtl.options(places).onChange(onPlace);
    } else stage.places[PICKED] = arr;
    placeObj.place = PICKED; placeCtl.updateDisplay();
    api.toggle(false);
    onPlace(PICKED);
    flash(p.y > 0.05 ? `spawn set on a roof, ${p.y.toFixed(0)} m up` : 'spawn set on the street', '#7dff9a');
  };

  el.addEventListener('mousemove', (e) => {
    if (!api.on) return;
    cursor.x = e.clientX; cursor.y = e.clientY; cursor.inside = true;
    if (!cursor.drag) return;
    const dx = e.clientX - cursor.lx, dy = e.clientY - cursor.ly;
    cursor.lx = e.clientX; cursor.ly = e.clientY;
    cursor.moved += Math.abs(dx) + Math.abs(dy);
    if (cursor.drag === 1) { // drag the ground along
      const mpp = 2 * height * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) / innerHeight;
      const c = Math.cos(yaw), s = Math.sin(yaw);
      target.x += (-dx * c - dy * s) * mpp;
      target.z += (dx * s - dy * c) * mpp;
    } else { // rotate / tilt
      yaw -= dx * 0.005;
      tilt = THREE.MathUtils.clamp(tilt + dy * 0.004, 0, 1.2);
    }
  });
  el.addEventListener('mouseleave', () => { cursor.inside = false; });
  el.addEventListener('mousedown', (e) => {
    if (!api.on) return;
    cursor.drag = e.button === 0 ? 1 : 2; cursor.moved = 0; cursor.lx = e.clientX; cursor.ly = e.clientY;
  });
  addEventListener('mouseup', (e) => {
    if (!api.on || !cursor.drag) return;
    const click = cursor.drag === 1 && e.button === 0 && cursor.moved < 5;
    cursor.drag = 0;
    if (click) { hover.pt = pickAt(e.clientX, e.clientY); hover.spawn = hover.pt && spawnFor(hover.pt); commit(); }
  });

  const api = {
    on: false,
    toggle(on = !this.on) {
      if (on === this.on) return;
      this.on = on;
      input.noLock = on;
      hintEl.hidden = crossEl.hidden = !on;
      for (const id of ['reticle', 'aimdist', 'stats', 'game', 'pov', 'help']) $(id).style.visibility = on ? 'hidden' : '';
      hoverMk.visible = spawnMk.visible = false;
      if (on) {
        document.exitPointerLock?.();
        target.set(SPAWN.x, 0, SPAWN.z);
        yaw = camYaw; tilt = 0.25; height = 300;
        savedFog = scene.fog; scene.fog = null;
        aimMarker.visible = false; lockMarkers.forEach((m) => { m.visible = false; });
        handMarkers.forEach((m) => { m.visible = false; }); conesEl.style.display = "none"; hrets.forEach((e) => { e.hidden = true; });
        flash('map: click a spot to spawn there');
      } else {
        scene.fog = savedFog;
        cursor.drag = 0;
      }
    },
    update(inp, dt) {
      if (inp.backPressed) { this.toggle(false); return; }
      // pan: WASD / left stick, in screen directions, faster when high up
      const sp = height * 1.2 * dt * (inp.sprint ? 3 : 1);
      const c = Math.cos(yaw), s = Math.sin(yaw);
      const mx = inp.move.x, my = inp.move.y;
      target.x += (mx * c + my * s) * sp;
      target.z += (-mx * s + my * c) * sp;
      // zoom: wheel, Q / E, L2 / R2
      let z = inp.wheel * 0.15;
      if (inp.pad) z += (inp.trigVal[0] - inp.trigVal[1]) * dt * 1.5;
      if (input.keys.has('KeyQ')) z += dt * 1.5;
      if (input.keys.has('KeyE')) z -= dt * 1.5;
      height = THREE.MathUtils.clamp(height * Math.exp(z), 25, stage.far * 0.5);
      // rotate / tilt: right stick
      yaw -= inp.look.x * 2.0 * dt;
      tilt = THREE.MathUtils.clamp(tilt + inp.look.y * 1.2 * dt, 0, 1.2);
      if (world.bounds) {
        const [x0, z0, x1, z1] = world.bounds;
        target.x = THREE.MathUtils.clamp(target.x, x0, x1);
        target.z = THREE.MathUtils.clamp(target.z, z0, z1);
      }

      camera.position.set(target.x + Math.sin(yaw) * Math.sin(tilt) * height, height * Math.cos(tilt),
        target.z + Math.cos(yaw) * Math.sin(tilt) * height);
      camera.up.set(-Math.sin(yaw), 0, -Math.cos(yaw)); // screen-up = forward when looking straight down
      camera.lookAt(target);
      camera.up.set(0, 1, 0);
      camera.fov += (60 - camera.fov) * (1 - Math.exp(-dt * 6));
      camera.updateProjectionMatrix();
      sun.position.copy(target).addScaledVector(SUN_DIR, 700);
      sun.target.position.copy(target);

      // hover: under the mouse when it's over the canvas, else the centre cross (gamepad)
      const useMouse = cursor.inside && !inp.pad;
      crossEl.hidden = useMouse;
      hover.pt = useMouse ? pickAt(cursor.x, cursor.y) : pickAt(innerWidth / 2, innerHeight / 2);
      hover.spawn = hover.pt && spawnFor(hover.pt);
      hoverMk.visible = !!hover.spawn;
      if (hover.spawn) placeMk(hoverMk, hover.spawn);
      spawnMk.visible = true; placeMk(spawnMk, SPAWN);
      if (inp.okPressed) commit();

      const where = hover.spawn ? (hover.spawn.y > 0.05 ? `roof · ${hover.spawn.y.toFixed(0)} m` : 'street') : '—';
      hintEl.innerHTML = `<b>SPAWN PICKER</b>   <span class="a">${where}</span>\n` +
        `<span class="lbl">click / ✕ / Enter  set spawn here\n` +
        `drag / WASD        pan   (Ctrl / L3 faster)\n` +
        `wheel · Q/E        zoom  (L2 / R2)\n` +
        `right-drag         rotate · tilt (R-stick)\n` +
        `P / Esc / ○        back to the game</span>`;
    },
  };
  return api;
})();

// ---------------------------------------------------------------- loop
const STEP = 1 / 120;
let acc = 0, last = performance.now();
const rp = Array.from({ length: N }, () => new THREE.Vector3());
const st = {};
const tmpA = new THREE.Vector3(), tmpB = new THREE.Vector3(), tmpDir = new THREE.Vector3();
const handMid = new THREE.Vector3(); // midpoint of the two physics hands (aim distance)
let fpsAvg = 60, peakSpeed = 0, peakTimer = 0, sprinting = false;

function frame(now) {
  requestAnimationFrame(frame);
  const rawDt = Math.min(0.05, Math.max(0, (now - last) / 1000));
  last = now;
  fpsAvg += (1 / Math.max(rawDt, 1e-3) - fpsAvg) * 0.05;

  const inp = input.poll();
  padEl.textContent = inp.pad
    ? `🎮 ${input.padName.replace(/\(.*?\)/g, '').trim().slice(0, 40) || 'gamepad'}`
    : 'no gamepad detected — press any button on it · keyboard/mouse active';
  if (inp.helpPressed) helpEl.classList.toggle('hidden');
  if (inp.povPressed) setPov(!povOpts.on);

  // stage menu: pauses the game while open
  if (inp.menuPressed) stageMenu.toggle();
  if (stageMenu.isOpen) {
    if (inp.upPressed) stageMenu.move(-1);
    if (inp.downPressed) stageMenu.move(1);
    if (inp.okPressed) stageMenu.choose();
    if (inp.backPressed) stageMenu.toggle(false);
    renderer.shadowMap.needsUpdate = true;
    renderer.render(scene, camera);
    return;
  }

  // aerial spawn picker: pauses the game while open
  if (inp.mapPressed) aerial.toggle();
  if (aerial.on) {
    aerial.update(inp, rawDt);
    if (flashTimer > 0 && (flashTimer -= rawDt) <= 0) flashEl.classList.remove('show');
    renderer.shadowMap.needsUpdate = true;
    renderer.render(scene, camera);
    return;
  }

  // camera orbit (real time, unaffected by slow-mo)
  // L1 free aim: both sticks aim the webs instead (camera and legs hold still)
  freeAim = inp.pad && inp.freeAim;
  const lookX = freeAim ? 0 : inp.look.x, lookY = freeAim ? 0 : inp.look.y;
  camYaw -= lookX * 2.9 * rawDt + inp.mouse.dx * 0.0022;
  camPitch += lookY * 2.0 * rawDt + inp.mouse.dy * 0.0022;
  camPitch = THREE.MathUtils.clamp(camPitch, -0.9, 1.35);
  camFwd.set(-Math.sin(camYaw), 0, -Math.cos(camYaw));
  camRight.set(Math.cos(camYaw), 0, -Math.sin(camYaw));

  // controls → body
  const mv = body.ctrl.move.set(0, 0, 0)
    .addScaledVector(camRight, freeAim ? 0 : inp.move.x)
    .addScaledVector(camFwd, freeAim ? 0 : -inp.move.y);
  if (mv.lengthSq() > 1) mv.normalize();
  // L3 / Ctrl: sprint until the stick is let go
  if (inp.sprintPressed && mv.lengthSq() > 0.09) sprinting = true;
  if (mv.lengthSq() < 0.09) sprinting = false;
  body.ctrl.sprint = sprinting;

  if (inp.jumpPressed && body.coyote > 0) body.jumpRequest = true;
  // ✕ in the air with no rope (and no trigger held): tap = wingsuit on/off,
  // double-tap = parachute (double-tap again to cut it away)
  else if (inp.jumpPressed && body.chute) { body.chute = false; xTap.t = 0; flash('parachute stowed'); } // ✕ stows it
  else if (inp.jumpPressed && !body.anyRope && !inp.rope[0] && !inp.rope[1] && !body.curl) {
    const now = performance.now();
    if (now - xTap.t < 350) { xTap.t = 0; body.openChute(); flash('parachute — L2/R2 steer, ✕ stows'); }
    else { xTap.t = now; body.wing = !body.wing; flash(body.wing ? 'wingsuit' : 'wingsuit stowed'); }
  }
  // parachute: L2 / R2 pull the left / right lines (analog), both = brakes
  body.ctrl.toggleL = body.chute ? inp.trigVal[0] : 0;
  body.ctrl.toggleR = body.chute ? inp.trigVal[1] : 0;
  // raw stick for wingsuit steering: x = bank right, y = push forward (dive)
  body.ctrl.stickX = freeAim ? 0 : inp.move.x; body.ctrl.stickY = freeAim ? 0 : -inp.move.y;
  // Auto-climb: holding a rope reels you in (still power-limited by the arms).
  // Triangle holds the current length, Cross rappels down.
  const rappel = inp.jumpHeld && body.anyRope && !body.groundContact && !inp.jumpPressed;
  let climb;
  if (params.autoClimb) climb = rappel ? -1 : inp.climbUp ? 0 : 1;
  else climb = (inp.climbUp || inp.boost ? 1 : 0) - (rappel ? 1 : 0); // R1 alone zips up (boosted)
  body.ctrl.climb = climb;
  body.ctrl.boost = inp.boost; // R1: climb ×4

  for (let h = 0; h < 2; h++) {
    if (inp.ropePressed[h] && !body.chute) { // with the parachute out the triggers are its lines
      const aim = freeAim ? handAim[h] : aimC;
      if (!aim.valid) flash(aim.hit ? `out of range (${aim.dist.toFixed(0)} m)` : 'nothing to hit', '#ff8a6b');
      else if (world.segmentBlocked(body.x[HANDS[h]], aim.hit.point)) flash('no line of sight from hand', '#ff8a6b'); // can't shoot through a wall
      else if (params.ropeSpeed > 0) { // the web flies out; it grabs when it gets there
        const s = shots[h] || (shots[h] = { from: new THREE.Vector3(), target: new THREE.Vector3(), anchor: new THREE.Vector3(), wraps: [], flying: true });
        s.from.copy(body.x[HANDS[h]]); s.target.copy(aim.hit.point); s.anchor.copy(s.from); s.travelled = 0; s.live = true;
        (s.normal || (s.normal = new THREE.Vector3())).copy(aim.hit.normal);
        if (body.ropes[h]) body.releaseRope(h);
      } else body.attachRope(h, aim.hit.point);
    }
    if (!inp.rope[h]) { // trigger let go: drop the rope (or the web still in flight)
      if (shots[h]) shots[h].live = false;
      if (body.ropes[h]) body.releaseRope(h);
    }
  }
  if (inp.respawnPressed) respawn();

  // physics, fixed step
  const ts = params.timeScale * (inp.slowmo || (freeAim && params.freeAimBulletTime) ? 0.25 : 1);
  acc += rawDt * ts;
  let steps = 0;
  hits.crash = -1;
  while (acc >= STEP && steps < 12) {
    body.step(STEP); acc -= STEP; steps++;
    hits.crash = Math.max(hits.crash, body.crash);
  }
  if (steps >= 12) acc = 0;
  // webs in flight: advance the tip; grab when it arrives (if still in sight)
  for (let h = 0; h < 2; h++) {
    const s = shots[h];
    if (!s || !s.live) continue;
    s.travelled += params.ropeSpeed * steps * STEP;
    const dist = s.from.distanceTo(s.target);
    if (s.travelled >= dist) {
      s.live = false;
      if (world.segmentBlocked(body.x[HANDS[h]], s.target)) flash('web blocked', '#ff8a6b');
      else body.attachRope(h, s.target);
    } else s.anchor.lerpVectors(s.from, s.target, s.travelled / dist);
  }
  const alpha = acc / STEP;
  for (let i = 0; i < N; i++) rp[i].lerpVectors(body.xr[i], body.x[i], alpha);

  body.stats(st);
  const com = tmpA.set(0, 0, 0);
  {
    let M = 0;
    for (let i = 0; i < N; i++) { com.addScaledVector(rp[i], body.m[i]); M += body.m[i]; }
    com.divideScalar(M);
  }

  // camera follow
  const pivotTarget = tmpB.copy(com).add(new THREE.Vector3(0, 1.0, 0));
  camPivot.lerp(pivotTarget, 1 - Math.exp(-rawDt * 18));
  const off = tmpDir.set(Math.sin(camYaw) * Math.cos(camPitch), Math.sin(camPitch), Math.cos(camYaw) * Math.cos(camPitch));
  const look = new THREE.Vector3().copy(camPivot).addScaledVector(camRight, SHOULDER);
  let dist = CAM_DIST;
  const block = world.raycast(look, off, CAM_DIST + 0.3, 0, true);
  if (block) dist = Math.max(0.6, block.distance - 0.3);
  camera.position.copy(look).addScaledVector(off, dist);
  if (camera.position.y < 0.3) camera.position.y = 0.3;
  camera.lookAt(look);
  const targetFov = 68 + Math.min(22, Math.max(0, st.speed - 6) * 0.7);
  camera.fov += (targetFov - camera.fov) * (1 - Math.exp(-rawDt * 4));
  camera.updateProjectionMatrix();

  // aim (center reticle)
  camera.getWorldDirection(tmpDir);
  const hit = world.raycast(camera.position, tmpDir, 600, dist + 0.5, true);
  aim.hit = hit;
  aim.valid = false;
  if (hit) {
    aim.dist = body.handMid(handMid).distanceTo(hit.point);
    aim.valid = aim.dist <= params.ropeRange;
  }
  reticle.className = 'hud ' + (aim.valid ? 'ok' : hit ? 'far' : '');
  aimDist.textContent = hit && !freeAim ? `${aim.dist.toFixed(1)} m` : '';
  reticle.style.visibility = freeAim ? 'hidden' : '';
  aimMarker.visible = aim.valid && !freeAim;
  if (aim.valid) {
    aimMarker.position.copy(hit.point).addScaledVector(hit.normal, 0.03);
    aimMarker.lookAt(tmpB.copy(aimMarker.position).add(hit.normal));
    const s = Math.max(1, camera.position.distanceTo(hit.point) / 15);
    aimMarker.scale.setScalar(s);
  }
  // L1 free aim: a reticle and a cone per hand
  conesEl.style.display = freeAim ? "" : "none";
  for (let h = 0; h < 2; h++) {
    const ha = handAim[h], el = hrets[h], mk = handMarkers[h];
    el.hidden = !freeAim; mk.visible = false; ha.valid = false; ha.hit = null;
    if (!freeAim) { aimSm[h].x = aimSm[h].y = 0; continue; }
    const pts = [];
    for (let i = 0; i < 40; i++) {
      const a = i / 40 * Math.PI * 2;
      const p = toScreen(freeAimDir(h, Math.cos(a), Math.sin(a), tmpA));
      if (p) pts.push(p.map((v) => v.toFixed(1)).join(','));
    }
    conePolys[h].setAttribute('points', pts.join(' '));
    const sk = inp.aimStick[h], sm = aimSm[h];
    const m = Math.hypot(sk.x, sk.y), g = m > 1e-4 ? Math.pow(Math.min(1, m), params.freeAimCurve) / m : 0;
    const k = 1 - Math.exp(-rawDt * 14);           // light smoothing takes the jitter out
    sm.x += (sk.x * g - sm.x) * k; sm.y += (sk.y * g - sm.y) * k;
    const d = freeAimDir(h, sm.x, sm.y, tmpA.clone());
    const hh = world.raycast(camera.position, d, 600, dist + 0.5, true);
    ha.hit = hh;
    if (hh) { ha.dist = body.x[HANDS[h]].distanceTo(hh.point); ha.valid = ha.dist <= params.ropeRange; }
    const sp = toScreen(d);
    if (sp) { el.style.left = `${sp[0]}px`; el.style.top = `${sp[1]}px`; } else el.hidden = true;
    el.className = 'hud hret ' + (ha.valid ? 'ok' : hh ? 'far' : '');
    el.firstChild.textContent = hh ? `${ha.dist.toFixed(0)} m` : '';
    if (ha.valid) {
      mk.visible = true;
      mk.position.copy(hh.point).addScaledVector(hh.normal, 0.03);
      mk.lookAt(tmpB.copy(mk.position).add(hh.normal));
      mk.scale.setScalar(Math.max(1, camera.position.distanceTo(hh.point) / 15));
    }
  }
  for (let h = 0; h < 2; h++) { // locked targets of webs still flying
    const sh = shots[h], lm = lockMarkers[h];
    lm.visible = !!(sh && sh.live);
    if (!lm.visible) continue;
    lm.position.copy(sh.target).addScaledVector(sh.normal, 0.04);
    lm.lookAt(tmpB.copy(lm.position).add(sh.normal));
    lm.scale.setScalar(Math.max(1, camera.position.distanceTo(sh.target) / 15));
  }

  // sun + shadows follow the player
  sun.position.copy(com).addScaledVector(SUN_DIR, 700);
  sun.target.position.copy(com);

  for (let h = 0; h < 2; h++) viewRopes[h] = body.ropes[h] || (shots[h] && shots[h].live ? shots[h] : null);
  view.update(rp, viewRopes, body.groundContact, rawDt * ts, body);

  game.update({ dt: steps * STEP, com: st.com, vel: st.vel, speed: st.speed, grounded: body.groundContact,
    ropes: body.ropes, wing: body.wing, crash: hits.crash });
  gameEl.innerHTML = game.html();

  // trail
  if (trailCount < TRAIL) trailCount++;
  trailPos.copyWithin(3, 0, (TRAIL - 1) * 3);
  trailPos[0] = com.x; trailPos[1] = com.y; trailPos[2] = com.z;
  trailGeo.attributes.position.needsUpdate = true;
  trailGeo.setDrawRange(0, trailCount);

  // HUD
  if (st.speed > peakSpeed || peakTimer <= 0) { peakSpeed = st.speed; peakTimer = 3; }
  peakTimer -= rawDt;
  const rope = (h) => {
    const r = body.ropes[h];
    if (!r) return `<span class="lbl">—</span>`;
    const wr = r.wraps.length ? `  <span class="a">↻${r.wraps.length}</span> <span class="lbl">free ${(r.length - r.fixed).toFixed(1)}</span>` : '';
    return `${r.length.toFixed(1).padStart(5)} m  ${(r.tension / (body.totalMass * params.gravity || 1)).toFixed(2)} g${wr}`;
  };
  const planHud = (p) => {
    if (!p) return `<span class="lbl">—</span>`;
    const pr = p.pred || {};
    const tl = Number.isFinite(pr.tLand) ? `${pr.tLand.toFixed(2)} s` : '∞';
    const pu = pr.pump || 0;
    return `<span class="a">${p.shape || '?'}</span> ${(p.k || 0).toFixed(2)}  <span class="lbl">pump</span> ${pu >= 0 ? '+' : ''}${pu.toFixed(2)}  <span class="lbl">land</span> ${tl}`;
  };
  hudStats.innerHTML =
    `<span class="big">${st.speed.toFixed(1)}</span> m/s  <span class="lbl">(${(st.speed * 3.6).toFixed(0)} km/h · peak ${peakSpeed.toFixed(1)})</span>\n` +
    `<span class="lbl">altitude</span>   ${com.y.toFixed(1)} m${body.groundContact ? '  <span class="a">grounded</span>' : ''}${sprinting ? '  <span class="a">sprint</span>' : ''}${body.wing ? '  <span class="a">wingsuit</span>' : ''}${body.chute ? '  <span class="a">parachute</span>' : ''}${body.curl ? '  <span class="a">curled</span>' : ''}${body.rollT > 0 ? '  <span class="a">roll</span>' : ''}${body.stunT > 0 ? '  <span class="a">heavy landing</span>' : ''}\n` +
    `<span class="lbl">energy</span>     ${(st.energy / 1000).toFixed(2)} kJ  <span class="lbl">KE ${(st.ke / 1000).toFixed(1)} · PE ${(st.pe / 1000).toFixed(1)}</span>\n` +
    `<span class="lbl">muscle work</span> ${(body.muscleWork / 1000).toFixed(2)} kJ\n` +
    `<span class="lbl">hip power</span>  ${body.hipPower.toFixed(0).padStart(5)} W   <span class="lbl">arms</span> ${body.armPower.toFixed(0).padStart(4)} W\n` +
    `<span class="lbl">rope L</span>    ${rope(0)}\n` +
    `<span class="lbl">rope R</span>    ${rope(1)}\n` +
    `<span class="lbl">plan</span>       ${planHud(body.plan)}\n` +
    `<span class="lbl">|P| ${st.P.length().toFixed(1)}  |L| ${st.L.length().toFixed(2)}  ${fpsAvg.toFixed(0)} fps${ts < 1 ? `  ×${ts.toFixed(2)}` : ''}</span>`;

  if (flashTimer > 0) {
    flashTimer -= rawDt;
    if (flashTimer <= 0) flashEl.classList.remove('show');
  }

  renderer.shadowMap.needsUpdate = true;
  renderer.render(scene, camera);
  renderPov();
}
requestAnimationFrame(frame);

// Eyes in the head, looking where the torso faces (slightly down), rolling
// with the body: swings, tumbles and flips come through as they are.
const povEl = $('pov');
const povUp = new THREE.Vector3(), povFwd = new THREE.Vector3(), povTgt = new THREE.Vector3();
function renderPov() {
  povEl.hidden = !povOpts.on;
  if (!povOpts.on) return;
  const p = view.p; // displayed body (includes the run lean / landing crouch)
  povUp.subVectors(p[0], p[3]).normalize();          // hips → shoulders
  povFwd.subVectors(p[1], p[2]);                      // back → chest
  povFwd.addScaledVector(povUp, -povFwd.dot(povUp)).normalize();
  povCam.position.copy(p[0]).addScaledVector(povUp, 0.26).addScaledVector(povFwd, 0.15);
  povCam.up.copy(povUp);
  povCam.lookAt(povTgt.copy(povCam.position).add(povFwd).addScaledVector(povUp, -0.18));
  const w = Math.round(Math.min(420, Math.max(200, innerWidth * 0.26))), h = Math.round(w * 9 / 16);
  const x = innerWidth - w - 12, y = 26;               // above the credit line
  povEl.style.cssText = `right:12px;bottom:${y}px;width:${w}px;height:${h}px`;
  aimMarker.visible = false;                          // the reticle marker is a 3rd-person aid
  handMarkers.forEach((m) => { m.visible = false; });
  renderer.setScissorTest(true);
  renderer.setViewport(x, y, w, h);
  renderer.setScissor(x, y, w, h);
  renderer.render(scene, povCam);
  renderer.setScissorTest(false);
  renderer.setViewport(0, 0, innerWidth, innerHeight);
}

addEventListener('resize', () => {
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
});

// debug handle for the console
window.freerun = { body, world, params, city, stage: stageDef.id };
{
  const el = document.getElementById('credit');
  el.textContent = stage.attribution ? `${stage.name} · ${stage.attribution}` : stage.name;
  el.hidden = false;
}
flash(stage.name);
Object.defineProperties(window.freerun, {
  yaw: { get: () => camYaw, set: (v) => { camYaw = v; } },
  pitch: { get: () => camPitch, set: (v) => { camPitch = v; } },
  aim: { get: () => aim },
});

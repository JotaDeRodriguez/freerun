// Stages. Each one resolves to a description the game builds its world from:
//   name, places {label: [x, z] (spawn on the street / a roof) or [x, y, z] (exact)},
//   fog [near, far], far (camera), roofSpawn (offer the "spawn on a roof" option),
//   and either city (OSM box data for World) or build(world) (adds boxes itself).

// Real cities: box data from tools/build-*.mjs (see tools/lib/citybuild.mjs).
const realCity = (file, fog = [350, 2800], far = 6000) => async () => {
  const city = await (await fetch(import.meta.env.BASE_URL + file)).json();
  return { name: city.name, attribution: city.attribution, city, places: city.places, fog, far, roofSpawn: true };
};

export const STAGES = [
  {
    id: 'midtown',
    name: 'Midtown Manhattan',
    desc: 'NYC footprints, 3D model and 2017 LiDAR over OpenStreetMap, 1:1',
    load: realCity('nyc-midtown.json'),
  },
  {
    id: 'shinjuku',
    name: 'Shinjuku, Tokyo',
    desc: 'Project PLATEAU 3D city model: Nishi-Shinjuku towers to Shinjuku Gyoen',
    load: realCity('tokyo-shinjuku.json', [350, 2600], 5000),
  },
  {
    id: 'berlin',
    name: 'Berlin Mitte',
    desc: 'Official LoD2 model: Alexanderplatz, Fernsehturm, Unter den Linden, Potsdamer Platz',
    load: realCity('berlin-mitte.json', [350, 2600], 5000),
  },
  {
    id: 'rotterdam',
    name: 'Rotterdam Centrum',
    desc: '3DBAG LoD2.2: Wilhelminapier towers, Markthal, cube houses, Centraal',
    load: realCity('rotterdam-centrum.json', [350, 2600], 5000),
  },
  {
    id: 'training',
    name: 'Training Ground',
    desc: 'Practice courses: gantry, slalom, tower, wrap poles, steps, big swing',
    async load() {
      return { name: 'Training Ground', build: buildTraining, places: TRAINING_PLACES, fog: [400, 2200], far: 3500, roofSpawn: false };
    },
  },
  {
    id: 'proc',
    name: 'Test City',
    desc: 'The original procedural block city',
    async load() {
      return { name: 'Test City', build: null, places: { 'Skybridge plaza': [0, 22] }, fog: [160, 820], far: 2000, roofSpawn: true };
    },
  },
];

// ---------------------------------------------------------------- training ground
// Everything faces -Z (the spawn direction). Courses sit side by side so you
// can see them all from the start.
const C = {
  concrete: '#a9adb3', steel: '#6f7680', orange: '#ff8a1f', yellow: '#f2c14e',
  teal: '#3fb7a8', blue: '#4a7bd1', red: '#d9534f', white: '#e4e2dc',
};

const TRAINING_PLACES = {
  'Gantry run': [0, 0, 14],
  'Pillar slalom': [70, 0, 14],
  'Climbing tower': [-70, 0, -30],
  'Tower top (120 m)': [-70, 120, -60],
  'Wrap poles': [-70, 0, -118],
  'Steps': [140, 0, 8],
  'Big swing (160 m)': [-160, 160, -40],
};

function buildTraining(world) {
  const box = (x0, y0, z0, x1, y1, z1, col) =>
    world.addBox(Math.min(x0, x1), Math.min(y0, y1), Math.min(z0, z1), Math.max(x0, x1), Math.max(y0, y1), Math.max(z0, z1), col, 'training');

  // 1. Gantry run: goalpost frames every 40 m with a long beam on top, 30 m up.
  //    There is always something overhead to shoot at.
  for (let k = 0; k <= 6; k++) {
    const z = -10 - 40 * k;
    box(-15, 0, z - 1, -13, 28, z + 1, C.concrete);
    box(13, 0, z - 1, 15, 28, z + 1, C.concrete);
    box(-15, 28, z - 1, 15, 30, z + 1, C.yellow);
  }
  box(-1, 30, -251, 1, 31.5, -9, C.orange);

  // 2. Pillar slalom: thin pillars alternating left/right every 30 m.
  for (let k = 0; k < 9; k++) {
    const x = 70 + (k % 2 ? 12 : -12), z = -20 - 30 * k, h = 45 + 5 * (k % 3);
    box(x - 1.5, 0, z - 1.5, x + 1.5, h, z + 1.5, k % 2 ? C.teal : C.blue);
  }

  // 3. Climbing tower, 120 m, with landing ledges every 30 m on the near face
  //    and a red marker mast in one corner of the roof.
  box(-76, 0, -66, -64, 120, -54, C.concrete);
  for (const y of [30, 60, 90]) box(-76, y - 1, -54, -64, y, -48, C.yellow);
  box(-76, 120, -66, -74, 128, -64, C.red);

  // 4. Wrap poles: three thin poles and a big cube with sharp corners.
  box(-70.75, 0, -140.75, -69.25, 40, -139.25, C.red);
  box(-82.75, 0, -160.75, -81.25, 40, -159.25, C.red);
  box(-58.75, 0, -160.75, -57.25, 40, -159.25, C.red);
  box(-80, 0, -215, -60, 25, -195, C.blue);

  // 5. Steps: 8 × 8 m blocks rising 4 m at a time (a jump clears ~5 m).
  for (let k = 0; k < 10; k++) {
    const z = -6 - 12 * k;
    box(136, 0, z - 8, 144, 4 * (k + 1), z, k % 2 ? C.white : C.yellow);
  }

  // 6. Big swing: two 160 m towers 300 m apart joined by a beam at 150 m,
  //    so a full 90 m rope swings freely underneath.
  box(-165, 0, -45, -155, 160, -35, C.concrete);
  box(-165, 0, -345, -155, 160, -335, C.concrete);
  box(-161, 150, -335, -159, 152, -45, C.orange);

  world.bounds = [-300, -500, 300, 150];
}

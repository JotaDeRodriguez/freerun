// OSM-only Midtown (the original stage data). The richer NYC build that layers
// city footprints, the 3D building model and LiDAR on top is tools/build-nyc.mjs.
//   node tools/build-city.mjs [in.json] [out.json] [res]
import { readFileSync } from 'node:fs';
import { CityBuilder } from './lib/citybuild.mjs';
import { addOsmBuildings } from './lib/osm.mjs';

const IN = process.argv[2] || 'data/osm-midtown.json';
const OUT = process.argv[3] || 'public/nyc-midtown.json';
const RES = Number(process.argv[4] || 1.5);

const b = new CityBuilder({
  name: 'Midtown Manhattan', attribution: '© OpenStreetMap contributors (ODbL)',
  origin: { lat: 40.7537, lon: -73.9839 }, res: RES, // Bryant Park lawn
});
addOsmBuildings(b, JSON.parse(readFileSync(IN, 'utf8')));
for (const [k, lat, lon] of [
  ['Bryant Park', 40.7537, -73.9839], ['Times Square', 40.7580, -73.9855], ['Empire State', 40.7480, -73.9862],
  ['Grand Central', 40.7527, -73.9772], ['Rockefeller', 40.7590, -73.9790], ['Hudson Yards', 40.7540, -74.0010],
  ['Central Park S', 40.7660, -73.9790],
]) b.place(k, lat, lon);
b.write(OUT);

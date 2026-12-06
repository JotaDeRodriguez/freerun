// Download OSM buildings (+ building:parts) for a bbox via Overpass. Usage:
//   node tools/fetch-osm.mjs [south west north east] [out.json]
import { writeFileSync } from 'node:fs';
const [s, w, n, e] = process.argv.length >= 6 ? process.argv.slice(2, 6).map(Number) : [40.742, -74.006, 40.768, -73.966];
const out = process.argv[6] || 'data/osm-midtown.json';
const bb = `${s},${w},${n},${e}`;
const q = `[out:json][timeout:300];
(
  way["building"](${bb});
  relation["building"](${bb});
  way["building:part"](${bb});
  relation["building:part"](${bb});
);
out geom;`;
const urls = ['https://overpass-api.de/api/interpreter', 'https://overpass.private.coffee/api/interpreter', 'https://maps.mail.ru/osm/tools/overpass/api/interpreter', 'https://overpass.kumi.systems/api/interpreter'];
for (let attempt = 0; attempt < 12; attempt++) {
  const url = urls[attempt % urls.length];
  if (attempt >= urls.length) await new Promise(r => setTimeout(r, 5000 * (attempt - urls.length + 1)));
  try {
    console.log('querying', url);
    const res = await fetch(url, { method: 'POST', body: 'data=' + encodeURIComponent(q),
      headers: { 'Content-Type': 'application/x-www-form-urlencoded', 'User-Agent': 'freerun-prototype/0.1' } });
    if (!res.ok) throw new Error(res.status + ' ' + (await res.text()).slice(0, 200));
    const txt = await res.text();
    const j = JSON.parse(txt);
    writeFileSync(out, txt);
    console.log(`saved ${out}: ${j.elements.length} elements, ${(txt.length / 1e6).toFixed(1)} MB`);
    process.exit(0);
  } catch (err) { console.log('failed:', err.message); }
}
process.exit(1);

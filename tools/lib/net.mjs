// Network helpers for the fetch-* tools: cached downloads with retries, and
// reading single entries out of a remote .zip with HTTP range requests (so a
// 1 GB city archive costs only the files inside it you actually need).
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname } from 'node:path';
import { inflateRawSync } from 'node:zlib';

export const UA = 'freerun-city-tools/0.1';

export async function fetchRetry(url, opts = {}, tries = 6) {
  let last;
  for (let a = 0; a < tries; a++) {
    if (a) await new Promise(r => setTimeout(r, 1500 * 2 ** (a - 1)));
    try {
      const res = await fetch(url, { ...opts, headers: { 'User-Agent': UA, ...(opts.headers || {}) } });
      if (res.ok || res.status === 206) return res;
      last = new Error(`${res.status} ${url} ${(await res.text()).slice(0, 200)}`);
      if (res.status === 404 || res.status === 403) break;
    } catch (e) { last = e; }
  }
  throw last;
}

// Download once into `file` (relative to the repo); later calls read the copy.
export async function cached(url, file, opts) {
  if (existsSync(file)) return readFileSync(file);
  const buf = Buffer.from(await (await fetchRetry(url, opts)).arrayBuffer());
  mkdirSync(dirname(file), { recursive: true });
  writeFileSync(file, buf);
  return buf;
}

async function range(url, start, end) { // inclusive
  const res = await fetchRetry(url, { headers: { Range: `bytes=${start}-${end}` } });
  const buf = Buffer.from(await res.arrayBuffer());
  if (res.status !== 206 && buf.length !== end - start + 1) throw new Error(`server ignored Range for ${url}`);
  return res.status === 206 ? buf : buf.subarray(start, end + 1);
}

// const z = await RemoteZip.open(url); z.entries → [{ name, size, ... }]; await z.read(entry) → Buffer
export class RemoteZip {
  static async open(url) {
    const head = await fetchRetry(url, { method: 'HEAD' });
    const size = Number(head.headers.get('content-length'));
    if (!size) throw new Error(`no content-length for ${url}`);
    const tailLen = Math.min(size, 65557 + 20 + 56);
    const tail = await range(url, size - tailLen, size - 1);
    let eocd = -1;
    for (let i = tail.length - 22; i >= 0; i--) if (tail.readUInt32LE(i) === 0x06054b50) { eocd = i; break; }
    if (eocd < 0) throw new Error('zip: no end-of-central-directory');
    let count = tail.readUInt16LE(eocd + 10), cdSize = tail.readUInt32LE(eocd + 12), cdOff = tail.readUInt32LE(eocd + 16);
    const loc = eocd - 20;
    if (loc >= 0 && tail.readUInt32LE(loc) === 0x07064b50) { // zip64
      const z64off = Number(tail.readBigUInt64LE(loc + 8));
      const z = z64off >= size - tailLen ? tail.subarray(z64off - (size - tailLen)) : await range(url, z64off, z64off + 55);
      count = Number(z.readBigUInt64LE(32)); cdSize = Number(z.readBigUInt64LE(40)); cdOff = Number(z.readBigUInt64LE(48));
    }
    const cd = await range(url, cdOff, cdOff + cdSize - 1);
    const entries = [];
    for (let p = 0, k = 0; k < count && p < cd.length; k++) {
      if (cd.readUInt32LE(p) !== 0x02014b50) throw new Error('zip: bad central directory');
      const method = cd.readUInt16LE(p + 10);
      let csize = cd.readUInt32LE(p + 20), usize = cd.readUInt32LE(p + 24);
      const nlen = cd.readUInt16LE(p + 28), xlen = cd.readUInt16LE(p + 30), clen = cd.readUInt16LE(p + 32);
      let off = cd.readUInt32LE(p + 42);
      const flags = cd.readUInt16LE(p + 8);
      const name = cd.subarray(p + 46, p + 46 + nlen).toString(flags & 0x800 ? 'utf8' : 'latin1');
      let x = p + 46 + nlen;
      const xe = x + xlen;
      while (x + 4 <= xe) {
        const id = cd.readUInt16LE(x), len = cd.readUInt16LE(x + 2);
        if (id === 1) {
          let q = x + 4;
          if (usize === 0xffffffff) { usize = Number(cd.readBigUInt64LE(q)); q += 8; }
          if (csize === 0xffffffff) { csize = Number(cd.readBigUInt64LE(q)); q += 8; }
          if (off === 0xffffffff) { off = Number(cd.readBigUInt64LE(q)); q += 8; }
        }
        x += 4 + len;
      }
      entries.push({ name, method, csize, size: usize, off });
      p = xe + clen;
    }
    const z = new RemoteZip();
    Object.assign(z, { url, size, entries });
    return z;
  }

  async read(entry) {
    const h = await range(this.url, entry.off, entry.off + 29);
    const start = entry.off + 30 + h.readUInt16LE(26) + h.readUInt16LE(28);
    const data = entry.csize ? await range(this.url, start, start + entry.csize - 1) : Buffer.alloc(0);
    if (entry.method === 0) return data;
    if (entry.method === 8) return inflateRawSync(data);
    throw new Error(`zip: unsupported method ${entry.method} for ${entry.name}`);
  }

  // read with an on-disk cache
  async readCached(entry, file) {
    if (existsSync(file)) return readFileSync(file);
    const buf = await this.read(entry);
    mkdirSync(dirname(file), { recursive: true });
    writeFileSync(file, buf);
    return buf;
  }
}

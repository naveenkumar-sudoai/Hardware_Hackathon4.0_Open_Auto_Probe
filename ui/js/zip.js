// Minimal zip reader (stored and deflate entries) using the browser's DecompressionStream.
(function (G) {
  async function inflateRaw(bytes) {
    const ds = new DecompressionStream('deflate-raw');
    const stream = new Blob([bytes]).stream().pipeThrough(ds);
    return new Uint8Array(await new Response(stream).arrayBuffer());
  }

  // Returns [{name, data: Uint8Array}] for every file in the archive.
  async function readZip(buffer) {
    const b = new Uint8Array(buffer), v = new DataView(buffer);
    let eocd = -1;
    for (let i = b.length - 22; i >= Math.max(0, b.length - 65557); i--) {
      if (v.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
    }
    if (eocd < 0) throw new Error('not a zip file');
    const count = v.getUint16(eocd + 10, true);
    let p = v.getUint32(eocd + 16, true);
    const files = [];
    const dec = new TextDecoder();
    for (let k = 0; k < count; k++) {
      if (v.getUint32(p, true) !== 0x02014b50) throw new Error('bad zip directory');
      const method = v.getUint16(p + 10, true);
      const csize = v.getUint32(p + 20, true);
      const nameLen = v.getUint16(p + 28, true), extraLen = v.getUint16(p + 30, true), commentLen = v.getUint16(p + 32, true);
      const local = v.getUint32(p + 42, true);
      const name = dec.decode(b.subarray(p + 46, p + 46 + nameLen));
      p += 46 + nameLen + extraLen + commentLen;
      if (name.endsWith('/')) continue;
      const lNameLen = v.getUint16(local + 26, true), lExtraLen = v.getUint16(local + 28, true);
      const start = local + 30 + lNameLen + lExtraLen;
      const raw = b.subarray(start, start + csize);
      if (method === 0) files.push({ name, data: raw });
      else if (method === 8) files.push({ name, data: await inflateRaw(raw) });
    }
    return files;
  }

  G.Zip = { readZip };
})(typeof window !== 'undefined' ? window : globalThis);

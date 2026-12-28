// WebSocket frame decoding: text JSON frames and binary frames
// [u32 jsonLen (LE)][JSON (4-byte padded)][blobs...].

export function parseBinaryFrame(buffer) {
  const dv = new DataView(buffer);
  const jsonLen = dv.getUint32(0, true);
  const json = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, jsonLen)));
  const blobBase = 4 + jsonLen;
  const blobs = (json.blobs || []).map((b) => {
    const off = blobBase + b.off;
    if (off % 4 === 0 && b.len % 4 === 0) {
      return new Uint8Array(buffer, off, b.len);
    }
    return new Uint8Array(buffer.slice(off, off + b.len));
  });
  return { json, blobs };
}

export function float32FromBlob(u8) {
  if (!u8) return new Float32Array(0);
  if (u8.byteOffset % 4 === 0) {
    return new Float32Array(u8.buffer, u8.byteOffset, Math.floor(u8.byteLength / 4));
  }
  const out = new Float32Array(Math.floor(u8.byteLength / 4));
  const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  for (let i = 0; i < out.length; ++i) out[i] = dv.getFloat32(i * 4, true);
  return out;
}

export function uint32FromBlob(u8) {
  if (!u8) return new Uint32Array(0);
  if (u8.byteOffset % 4 === 0) {
    return new Uint32Array(u8.buffer, u8.byteOffset, Math.floor(u8.byteLength / 4));
  }
  const out = new Uint32Array(Math.floor(u8.byteLength / 4));
  const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  for (let i = 0; i < out.length; ++i) out[i] = dv.getUint32(i * 4, true);
  return out;
}

// Decode meshes[meshIndex] from a binary message into CPU arrays.
export function decodeMesh(json, blobs, meshIndex) {
  if (meshIndex === null || meshIndex === undefined || meshIndex < 0) return null;
  const desc = (json.meshes || [])[meshIndex];
  if (!desc) return null;
  const positions = float32FromBlob(blobs[desc.v]);
  const groups = {};
  for (const g of desc.groups || []) {
    groups[g.name] = uint32FromBlob(blobs[g.i]);
  }
  return { positions, groups, bounds: desc.bounds || null };
}

export function decodeMat4(blobs, blobIndex) {
  const f = float32FromBlob(blobs[blobIndex]);
  const m = new Float32Array(16);
  for (let i = 0; i < 16; ++i) m[i] = f[i] || 0;
  return m;
}

export function decodeMat4List(blobs, blobIndex, count) {
  const f = float32FromBlob(blobs[blobIndex]);
  const out = [];
  for (let i = 0; i < count; ++i) {
    const m = new Float32Array(16);
    for (let j = 0; j < 16; ++j) m[j] = f[i * 16 + j] || 0;
    out.push(m);
  }
  return out;
}

// Per-corner smooth normals, mirroring src/Graphics/graphics_mesh_data_source.cpp:
// quantized position welding (tol = max(1e-5, diag*2e-6)), only neighbours whose face
// normal dot product >= 0.55 (crease angle ~56 deg) are averaged, area weighted,
// fallback to the face normal (or (0,0,1) for degenerate triangles).

export function computeCornerNormals(positions, tris) {
  const triCount = Math.floor(tris.length / 3);
  const out = new Float32Array(triCount * 9);
  if (triCount <= 0 || positions.length < 9) return out;

  // bbox diagonal
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let i = 0; i + 2 < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }
  const dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
  const diag = Math.sqrt(dx * dx + dy * dy + dz * dz);
  const tol = Math.max(1e-5, diag * 2e-6);
  const invTol = 1.0 / tol;
  const creaseDot = 0.55;

  const faceN = new Float32Array(triCount * 3);
  const faceW = new Float32Array(triCount * 3);
  const keys = new Array(triCount * 3);
  const adjacency = new Map();

  const quantKey = (p, x, y, z) => {
    const qx = Math.round(p[x] * invTol);
    const qy = Math.round(p[x + 1] * invTol);
    const qz = Math.round(p[x + 2] * invTol);
    return `${qx}|${qy}|${qz}`;
  };

  for (let t = 0; t < triCount; ++t) {
    const ia = tris[t * 3] * 3;
    const ib = tris[t * 3 + 1] * 3;
    const ic = tris[t * 3 + 2] * 3;
    const ax = positions[ia], ay = positions[ia + 1], az = positions[ia + 2];
    const bx = positions[ib], by = positions[ib + 1], bz = positions[ib + 2];
    const cx = positions[ic], cy = positions[ic + 1], cz = positions[ic + 2];

    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
    if (len > 1e-7) {
      nx /= len; ny /= len; nz /= len;
    } else {
      nx = 0; ny = 0; nz = 1;
    }
    faceN[t * 3] = nx; faceN[t * 3 + 1] = ny; faceN[t * 3 + 2] = nz;
    const w = Math.max(len, 1e-12);
    faceW[t * 3] = nx * w; faceW[t * 3 + 1] = ny * w; faceW[t * 3 + 2] = nz * w;

    const corners = [ia, ib, ic];
    for (let j = 0; j < 3; ++j) {
      const key = quantKey(positions, corners[j]);
      keys[t * 3 + j] = key;
      let list = adjacency.get(key);
      if (!list) {
        list = [];
        adjacency.set(key, list);
      }
      list.push(t);
    }
  }

  for (let t = 0; t < triCount; ++t) {
    const ownX = faceN[t * 3], ownY = faceN[t * 3 + 1], ownZ = faceN[t * 3 + 2];
    for (let j = 0; j < 3; ++j) {
      const list = adjacency.get(keys[t * 3 + j]);
      let sx = 0, sy = 0, sz = 0;
      if (list) {
        for (let k = 0; k < list.length; ++k) {
          const nb = list[k];
          const dot = faceN[nb * 3] * ownX + faceN[nb * 3 + 1] * ownY + faceN[nb * 3 + 2] * ownZ;
          if (dot >= creaseDot) {
            sx += faceW[nb * 3];
            sy += faceW[nb * 3 + 1];
            sz += faceW[nb * 3 + 2];
          }
        }
      }
      const mag = Math.sqrt(sx * sx + sy * sy + sz * sz);
      if (mag <= 1e-12) {
        sx = ownX; sy = ownY; sz = ownZ;
      } else {
        sx /= mag; sy /= mag; sz /= mag;
      }
      const o = t * 9 + j * 3;
      out[o] = sx; out[o + 1] = sy; out[o + 2] = sz;
    }
  }
  return out;
}

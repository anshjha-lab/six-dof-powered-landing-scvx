// Specialized FBX 7.4 / packed Blender PNG converter for the reference Saturn V asset.
// Material colors are approximate. Use the generic Blender exporter for other models.
const fs = require('fs');
const path = require('path');
const zlib = require('zlib');

const folder = process.cwd();
if (process.argv.length < 4) throw Error('Usage: node plotting/convert_saturn_asset.cjs model.fbx model.blend [output.mat]');
const fbx = fs.readFileSync(path.resolve(process.argv[2]));
const blend = fs.readFileSync(path.resolve(process.argv[3]));

// FBX 7.4 binary nodes contain typed properties and nested child nodes.
function readProperty(offset) {
  const type = String.fromCharCode(fbx[offset++]);
  let value;
  if (type === 'S' || type === 'R') {
    const length = fbx.readUInt32LE(offset); offset += 4;
    value = type === 'S' ? fbx.toString('utf8', offset, offset + length)
      : fbx.subarray(offset, offset + length);
    offset += length;
  } else if ('fdlibc'.includes(type)) {
    const count = fbx.readUInt32LE(offset);
    const encoding = fbx.readUInt32LE(offset + 4);
    const length = fbx.readUInt32LE(offset + 8);
    offset += 12;
    let raw = fbx.subarray(offset, offset + length); offset += length;
    if (encoding === 1) raw = zlib.inflateSync(raw);
    if (encoding !== 0 && encoding !== 1) throw Error('Unsupported FBX array encoding');
    const step = {f: 4, d: 8, l: 8, i: 4, b: 1, c: 1}[type];
    if (raw.length < count * step) throw Error('Truncated FBX array');
    value = Array.from({length: count}, (_, j) => {
      const i = j * step;
      if (type === 'f') return raw.readFloatLE(i);
      if (type === 'd') return raw.readDoubleLE(i);
      if (type === 'l') return Number(raw.readBigInt64LE(i));
      if (type === 'i') return raw.readInt32LE(i);
      return raw[i];
    });
  } else {
    const step = {C: 1, Y: 2, I: 4, L: 8, F: 4, D: 8}[type];
    if (!step) throw Error(`Unsupported FBX property type: ${type}`);
    value = type === 'C' ? fbx[offset] : type === 'Y' ? fbx.readInt16LE(offset)
      : type === 'I' ? fbx.readInt32LE(offset)
      : type === 'L' ? Number(fbx.readBigInt64LE(offset))
      : type === 'F' ? fbx.readFloatLE(offset) : fbx.readDoubleLE(offset);
    offset += step;
  }
  return [value, offset];
}

function readNode(offset) {
  const end = fbx.readUInt32LE(offset);
  if (!end) return [null, offset + 13];
  const count = fbx.readUInt32LE(offset + 4);
  const nameLength = fbx[offset + 12];
  const name = fbx.toString('utf8', offset + 13, offset + 13 + nameLength);
  let cursor = offset + 13 + nameLength;
  const properties = [];
  for (let j = 0; j < count; j++) {
    const [value, next] = readProperty(cursor);
    properties.push(value); cursor = next;
  }
  const children = [];
  while (cursor < end - 13) {
    const [child, next] = readNode(cursor);
    if (!child) break;
    children.push(child); cursor = next;
  }
  return [{name, properties, children}, end];
}

const roots = [];
for (let cursor = 27; cursor < fbx.length - 13;) {
  const [node, next] = readNode(cursor);
  if (!node) break;
  roots.push(node); cursor = next;
}
const child = (node, name) => {
  const found = node.children.find(item => item.name === name);
  if (!found) throw Error(`Missing FBX node: ${name}`);
  return found;
};
const geometry = child(child(roots.find(node => node.name === 'Objects'), 'Geometry'), 'Vertices');
const meshNode = roots.find(node => node.name === 'Objects').children.find(node => node.name === 'Geometry');
const coordinates = geometry.properties[0];
const polygonIndices = child(meshNode, 'PolygonVertexIndex').properties[0];
const materialIndices = child(child(meshNode, 'LayerElementMaterial'), 'Materials').properties[0];
const uvLayer = child(meshNode, 'LayerElementUV');
const uvCoordinates = child(uvLayer, 'UV').properties[0];
const uvIndices = child(uvLayer, 'UVIndex').properties[0];

const originalVertices = Array.from({length: coordinates.length / 3},
  (_, i) => coordinates.slice(3 * i, 3 * i + 3));
const sourceFaces = [], sourceUV = [], sourceMaterials = [];
let polygon = [], polygonUV = [], polygonNumber = 0;
for (let j = 0; j < polygonIndices.length; j++) {
  const v = polygonIndices[j];
  polygon.push(v < 0 ? -v - 1 : v); // FBX marks a polygon's last index negative.
  polygonUV.push(uvCoordinates.slice(2 * uvIndices[j], 2 * uvIndices[j] + 2));
  if (v < 0) {
    for (let k = 1; k < polygon.length - 1; k++) {
      sourceFaces.push([polygon[0] + 1, polygon[k] + 1, polygon[k + 1] + 1]);
      sourceUV.push([polygonUV[0], polygonUV[k], polygonUV[k + 1]]);
      sourceMaterials.push(materialIndices[polygonNumber]);
    }
    polygon = []; polygonUV = []; polygonNumber++;
  }
}

// Find the packed 4096x4096 RGBA body-paint image in this supplied .blend.
// This is PNG carving, not a general Blender-file reader.
const signature = Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]);
const packedPngs = [];
for (let start = 0; (start = blend.indexOf(signature, start)) >= 0;) {
  let cursor = start + 8, valid = false;
  while (cursor + 12 <= blend.length) {
    const length = blend.readUInt32BE(cursor);
    const kind = blend.toString('ascii', cursor + 4, cursor + 8);
    if (length > 100000000 || cursor + length + 12 > blend.length) break;
    cursor += length + 12;
    if (kind === 'IEND') { valid = true; break; }
  }
  if (valid) packedPngs.push(blend.subarray(start, cursor));
  start = cursor;
}
const candidates = packedPngs.filter(image => image.readUInt32BE(16) === 4096
  && image.readUInt32BE(20) === 4096 && image[24] === 8 && image[25] === 6);
if (!candidates.length) throw Error('Packed 4096x4096 RGBA body texture was not found');
const png = candidates.reduce((a, b) => a.length > b.length ? a : b);
const width = png.readUInt32BE(16), height = png.readUInt32BE(20), stride = width * 4;
const idat = [];
for (let cursor = 8; cursor < png.length;) {
  const length = png.readUInt32BE(cursor);
  const kind = png.toString('ascii', cursor + 4, cursor + 8);
  if (kind === 'IDAT') idat.push(png.subarray(cursor + 8, cursor + 8 + length));
  cursor += length + 12;
  if (kind === 'IEND') break;
}
const scanlines = zlib.inflateSync(Buffer.concat(idat));
const pixels = Buffer.alloc(stride * height);
for (let row = 0, source = 0; row < height; row++) {
  const filter = scanlines[source++], destination = row * stride;
  for (let x = 0; x < stride; x++) {
    const left = x >= 4 ? pixels[destination + x - 4] : 0;
    const above = row ? pixels[destination + x - stride] : 0;
    const diagonal = row && x >= 4 ? pixels[destination + x - stride - 4] : 0;
    let predictor = 0;
    if (filter === 1) predictor = left;
    else if (filter === 2) predictor = above;
    else if (filter === 3) predictor = (left + above) >> 1;
    else if (filter === 4) {
      const p = left + above - diagonal;
      const a = Math.abs(p - left), b = Math.abs(p - above), c = Math.abs(p - diagonal);
      predictor = a <= b && a <= c ? left : b <= c ? above : diagonal;
    } else if (filter !== 0) throw Error(`Unsupported PNG filter: ${filter}`);
    pixels[destination + x] = (scanlines[source++] + predictor) & 255;
  }
}
function samplePaint(u, v) {
  const x = Math.max(0, Math.min(width - 1, Math.round(u * (width - 1))));
  const y = Math.max(0, Math.min(height - 1, Math.round((1 - v) * (height - 1))));
  const i = (y * width + x) * 4;
  return [pixels[i] / 255, pixels[i + 1] / 255, pixels[i + 2] / 255];
}

// Scale the visual mesh to a 42 m booster while retaining its 10:111
// cylindrical diameter-to-height ratio. The engine end remains x = -14 m.
const visualHeight = 42;
const visualBodyRadius = 5 * visualHeight / 111;
const zMin = Math.min(...originalVertices.map(v => v[2]));
const zMax = Math.max(...originalVertices.map(v => v[2]));
const midBody = originalVertices.filter(v => Math.abs(v[0]) < 5 && v[2] > 3.5 && v[2] < 5.5);
const radius = Math.max(...midBody.map(v => Math.hypot(v[0], v[1])));
const vertices = originalVertices.map(v => [visualHeight * (v[2] - zMin) / (zMax - zMin) - 14,
  visualBodyRadius * v[0] / radius, visualBodyRadius * v[1] / radius]);

// These numeric colors are approximations of FBX material names. Index 0
// (the body) uses the actual packed texture instead of this palette.
const palette = Array.from({length: 20}, () => [.65, .67, .69]);
Object.assign(palette, {2: [.72, .74, .75], 3: [.85, .83, .76],
  5: [.45, .46, .48], 6: [.75, .14, .12], 9: [.69, .71, .72],
  10: [.93, .92, .87], 12: [.56, .58, .60], 13: [.55, .42, .39],
  16: [.69, .71, .73], 17: [.74, .75, .77], 19: [.24, .25, .28]});
const faces = [], faceColors = [];
const subdivisions = 6;
for (let i = 0; i < sourceFaces.length; i++) {
  const face = sourceFaces[i];
  if (face.some(index => Math.abs(originalVertices[index - 1][0]) >= 5)) continue;
  if (sourceMaterials[i] !== 0) {
    faces.push(face); faceColors.push(palette[sourceMaterials[i]]); continue;
  }
  const xyz = face.map(index => vertices[index - 1]);
  const uv = sourceUV[i];
  function addSmallTriangle(points) {
    const bary = points.map(([a, b]) => [1 - a - b, a, b]);
    const newFace = [];
    for (const q of bary) {
      vertices.push([0, 1, 2].map(d => q[0] * xyz[0][d] + q[1] * xyz[1][d] + q[2] * xyz[2][d]));
      newFace.push(vertices.length); // MATLAB uses one-based vertex indices.
    }
    faces.push(newFace);
    const q = [0, 1, 2].map(d => (bary[0][d] + bary[1][d] + bary[2][d]) / 3);
    faceColors.push(samplePaint(q[0] * uv[0][0] + q[1] * uv[1][0] + q[2] * uv[2][0],
      q[0] * uv[0][1] + q[1] * uv[1][1] + q[2] * uv[2][1]));
  }
  for (let a = 0; a < subdivisions; a++) {
    for (let b = 0; b < subdivisions - a; b++) {
      const p1 = [a / subdivisions, b / subdivisions];
      const p2 = [(a + 1) / subdivisions, b / subdivisions];
      const p3 = [a / subdivisions, (b + 1) / subdivisions];
      addSmallTriangle([p1, p2, p3]);
      if (a + b < subdivisions - 1)
        addSmallTriangle([p2, [(a + 1) / subdivisions, (b + 1) / subdivisions], p3]);
    }
  }
}

// MAT v4 stores each double matrix by columns. MATLAB can load it directly.
function matMatrix(name, rows) {
  const m = rows.length, n = rows[0].length, label = Buffer.from(name + '\0');
  const result = Buffer.alloc(20 + label.length + m * n * 8);
  result.writeInt32LE(0, 0); // little-endian, double, full matrix
  result.writeInt32LE(m, 4); result.writeInt32LE(n, 8);
  result.writeInt32LE(0, 12); result.writeInt32LE(label.length, 16);
  label.copy(result, 20);
  let cursor = 20 + label.length;
  for (let j = 0; j < n; j++) for (let i = 0; i < m; i++) {
    result.writeDoubleLE(rows[i][j], cursor); cursor += 8;
  }
  return result;
}
const output = path.resolve(process.argv[4] || 'plotting/rocket_model.mat');
fs.writeFileSync(output, Buffer.concat([
  matMatrix('vertices', vertices), matMatrix('faces', faces),
  matMatrix('faceColors', faceColors)]));
console.log(`Wrote ${output}: ${vertices.length} vertices, ${faces.length} triangles.`);

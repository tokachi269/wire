import * as THREE from "three";

export const WIRE_RADIAL_SEGMENTS = 3;

interface SampledTubeBuffers {
  positions: Float32Array;
  normals: Float32Array;
  indices: Uint16Array | Uint32Array;
}

export function makeSampledTubeGeometry(
  samples: Float64Array,
  radius: number,
  sides: number = WIRE_RADIAL_SEGMENTS
): THREE.BufferGeometry {
  const pointCount = Math.floor(samples.length / 3);
  const geometry = new THREE.BufferGeometry();
  if (pointCount < 2) return geometry;

  const buffers = makeSampledTubeBuffers(pointCount, sides);
  writeTubeRings(samples, radius, buffers.positions, buffers.normals, sides);
  writeTubeFaces(Array.from({ length: pointCount }, (_, index) => index), sides, buffers.indices);
  geometry.setAttribute("position", new THREE.BufferAttribute(buffers.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(buffers.normals, 3));
  geometry.setIndex(new THREE.BufferAttribute(buffers.indices, 1));
  return geometry;
}

function makeSampledTubeBuffers(pointCount: number, radialSegments: number): SampledTubeBuffers {
  const vertexCount = pointCount * radialSegments;
  const IndexArray = vertexCount <= 0xffff ? Uint16Array : Uint32Array;
  return {
    positions: new Float32Array(vertexCount * 3),
    normals: new Float32Array(vertexCount * 3),
    indices: new IndexArray((pointCount - 1) * radialSegments * 6)
  };
}

// The ring is built from the tangent alone, with no running frame. Curve parts
// are meshed one at a time, so a frame carried along a part would reach a
// shared endpoint rotated differently from its neighbour's and leave a visible
// step there. Projecting a fixed world axis onto the ring plane also survives
// the two parts meeting nose to nose with opposite tangents: the projection is
// unchanged by the flip, and a three-fold ring lands on the same three points
// whichever way its binormal then points.

/** The way each segment runs; one without length runs as the one before it. */
function segmentDirections(samples: Float64Array, pointCount: number): Float64Array {
  const directions = new Float64Array((pointCount - 1) * 3);
  let x = 0;
  let y = 0;
  let z = 0;
  let unknown = 0;
  for (let at = 0; at < directions.length; at += 3) {
    const stepX = samples[at + 3] - samples[at];
    const stepY = samples[at + 4] - samples[at + 1];
    const stepZ = samples[at + 5] - samples[at + 2];
    const long = Math.sqrt(stepX * stepX + stepY * stepY + stepZ * stepZ);
    if (long > 1e-9) {
      x = stepX / long;
      y = stepY / long;
      z = stepZ / long;
    } else if (x === 0 && y === 0 && z === 0) unknown = at + 3;
    directions[at] = x;
    directions[at + 1] = y;
    directions[at + 2] = z;
  }
  const none = unknown >= directions.length;
  for (let at = 0; at < unknown; at += 3) {
    directions[at] = none ? 1 : directions[unknown];
    directions[at + 1] = none ? 0 : directions[unknown + 1];
    directions[at + 2] = none ? 0 : directions[unknown + 2];
  }
  return directions;
}

/** The corners around every point of the line, in turn. */
export function writeTubeRings(
  samples: Float64Array,
  radius: number,
  positions: Float32Array,
  normals: Float32Array,
  radialSegments: number = WIRE_RADIAL_SEGMENTS
): void {
  const pointCount = Math.floor(samples.length / 3);
  const directions = segmentDirections(samples, pointCount);
  const turns = Array.from({ length: radialSegments }, (_, side) => {
    const angle = side / radialSegments * Math.PI * 2;
    return [Math.cos(angle), Math.sin(angle)] as const;
  });
  let out = 0;
  for (let point = 0; point < pointCount; point += 1) {
    const before = Math.max(0, point - 1) * 3;
    const after = Math.min(pointCount - 2, point) * 3;
    // Averaging the two neighbouring segment directions keeps the tangent facing
    // the way the curve travels. A difference across the point would face
    // backwards where the curve doubles back, and turn that ring inside out.
    let x = directions[before] + directions[after];
    let y = directions[before + 1] + directions[after + 1];
    let z = directions[before + 2] + directions[after + 2];
    let long = Math.sqrt(x * x + y * y + z * z);
    if (long <= 1e-6) {
      x = directions[after];
      y = directions[after + 1];
      z = directions[after + 2];
      long = 1;
    }
    x /= long;
    y /= long;
    z /= long;
    // The world axis that spans the ring: up, or along x where the curve runs upright.
    const upright = 1 - z * z <= 1e-12;
    const along = upright ? x : z;
    let normalX = (upright ? 1 : 0) - along * x;
    let normalY = -along * y;
    let normalZ = (upright ? 0 : 1) - along * z;
    const reach = Math.sqrt(normalX * normalX + normalY * normalY + normalZ * normalZ);
    normalX /= reach;
    normalY /= reach;
    normalZ /= reach;
    const sideX = y * normalZ - z * normalY;
    const sideY = z * normalX - x * normalZ;
    const sideZ = x * normalY - y * normalX;
    const from = point * 3;
    for (const [cos, sin] of turns) {
      const radialX = normalX * cos + sideX * sin;
      const radialY = normalY * cos + sideY * sin;
      const radialZ = normalZ * cos + sideZ * sin;
      positions[out] = samples[from] + radialX * radius;
      normals[out++] = radialX;
      positions[out] = samples[from + 1] + radialY * radius;
      normals[out++] = radialY;
      positions[out] = samples[from + 2] + radialZ * radius;
      normals[out++] = radialZ;
    }
  }
}

function writeTubeFaces(rings: readonly number[], sides: number, indices: Uint16Array | Uint32Array): void {
  let at = 0;
  for (let ring = 0; ring + 1 < rings.length; ring += 1) {
    const row = rings[ring] * sides;
    const nextRow = rings[ring + 1] * sides;
    for (let side = 0; side < sides; side += 1) {
      const nextSide = (side + 1) % sides;
      indices[at++] = row + side;
      indices[at++] = row + nextSide;
      indices[at++] = nextRow + nextSide;
      indices[at++] = row + side;
      indices[at++] = nextRow + nextSide;
      indices[at++] = nextRow + side;
    }
  }
}

/** The faces of a tube through some of its rings. */
export function tubeFaces(rings: readonly number[], sides: number): Uint32Array {
  const indices = new Uint32Array((rings.length - 1) * sides * 6);
  writeTubeFaces(rings, sides, indices);
  return indices;
}

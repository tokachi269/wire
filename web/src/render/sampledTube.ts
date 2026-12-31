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
  writeSampledTubeBuffers(samples, radius, buffers, sides);
  geometry.setAttribute("position", new THREE.BufferAttribute(buffers.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(buffers.normals, 3));
  geometry.setIndex(new THREE.BufferAttribute(buffers.indices, 1));
  geometry.computeBoundingSphere();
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
const RING_REFERENCE = new THREE.Vector3(0, 0, 1);
const RING_REFERENCE_FALLBACK = new THREE.Vector3(1, 0, 0);

function ringNormal(tangent: THREE.Vector3, out: THREE.Vector3): THREE.Vector3 {
  out.copy(RING_REFERENCE).addScaledVector(tangent, -RING_REFERENCE.dot(tangent));
  if (out.lengthSq() <= 1e-12) {
    out.copy(RING_REFERENCE_FALLBACK)
      .addScaledVector(tangent, -RING_REFERENCE_FALLBACK.dot(tangent));
  }
  return out.normalize();
}

function segmentDirections(centers: THREE.Vector3[]): THREE.Vector3[] {
  const directions: THREE.Vector3[] = [];
  let last: THREE.Vector3 | null = null;
  for (let index = 0; index + 1 < centers.length; index += 1) {
    const step = centers[index + 1].clone().sub(centers[index]);
    if (step.lengthSq() > 1e-18) last = step.normalize();
    directions.push(last ?? new THREE.Vector3(1, 0, 0));
  }
  for (let index = directions.length - 1; index >= 0; index -= 1) {
    if (directions[index].lengthSq() > 1e-18) continue;
    directions[index].copy(directions[index + 1] ?? new THREE.Vector3(1, 0, 0));
  }
  return directions;
}

export function writeSampledTubeBuffers(
  samples: Float64Array,
  radius: number,
  buffers: SampledTubeBuffers,
  radialSegments: number = WIRE_RADIAL_SEGMENTS
): void {
  const pointCount = Math.floor(samples.length / 3);
  const centers: THREE.Vector3[] = [];
  for (let index = 0; index < pointCount; index += 1) {
    centers.push(new THREE.Vector3(
      samples[index * 3],
      samples[index * 3 + 1],
      samples[index * 3 + 2]
    ));
  }

  const directions = segmentDirections(centers);
  // Averaging the two neighbouring segment directions keeps the tangent facing
  // the way the curve travels. A difference across the point would face
  // backwards where the curve doubles back, and turn that ring inside out.
  const tangentAt = (index: number): THREE.Vector3 => {
    if (directions.length === 0) return new THREE.Vector3(1, 0, 0);
    if (index === 0) return directions[0].clone();
    if (index >= directions.length) return directions[directions.length - 1].clone();
    const blended = directions[index - 1].clone().add(directions[index]);
    return blended.lengthSq() <= 1e-12 ? directions[index].clone() : blended.normalize();
  };

  const normal = new THREE.Vector3();
  const binormal = new THREE.Vector3();
  const radial = new THREE.Vector3();
  for (let pointIndex = 0; pointIndex < pointCount; pointIndex += 1) {
    const tangent = tangentAt(pointIndex);
    ringNormal(tangent, normal);
    binormal.copy(tangent).cross(normal).normalize();
    const center = centers[pointIndex];
    for (let radialIndex = 0; radialIndex < radialSegments; radialIndex += 1) {
      const angle = (radialIndex / radialSegments) * Math.PI * 2;
      radial.copy(normal).multiplyScalar(Math.cos(angle))
        .addScaledVector(binormal, Math.sin(angle))
        .normalize();
      const vertexOffset = (pointIndex * radialSegments + radialIndex) * 3;
      buffers.positions[vertexOffset] = center.x + radial.x * radius;
      buffers.positions[vertexOffset + 1] = center.y + radial.y * radius;
      buffers.positions[vertexOffset + 2] = center.z + radial.z * radius;
      buffers.normals[vertexOffset] = radial.x;
      buffers.normals[vertexOffset + 1] = radial.y;
      buffers.normals[vertexOffset + 2] = radial.z;
    }
  }

  writeTubeFaces(Array.from({ length: pointCount }, (_, index) => index), radialSegments, buffers.indices);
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

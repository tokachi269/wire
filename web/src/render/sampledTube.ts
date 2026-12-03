import * as THREE from "three";

export const WIRE_RADIAL_SEGMENTS = 3;

interface SampledTubeBuffers {
  positions: Float32Array;
  normals: Float32Array;
  indices: Uint16Array | Uint32Array;
}

export function makeSampledTubeGeometry(samples: Float64Array, radius: number): THREE.BufferGeometry {
  const pointCount = Math.floor(samples.length / 3);
  const geometry = new THREE.BufferGeometry();
  if (pointCount < 2) return geometry;

  const buffers = makeSampledTubeBuffers(pointCount);
  writeSampledTubeBuffers(samples, radius, buffers);
  geometry.setAttribute("position", new THREE.BufferAttribute(buffers.positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(buffers.normals, 3));
  geometry.setIndex(new THREE.BufferAttribute(buffers.indices, 1));
  geometry.computeBoundingSphere();
  return geometry;
}

function makeSampledTubeBuffers(pointCount: number): SampledTubeBuffers {
  const radialSegments = WIRE_RADIAL_SEGMENTS;
  const vertexCount = pointCount * radialSegments;
  const IndexArray = vertexCount <= 0xffff ? Uint16Array : Uint32Array;
  return {
    positions: new Float32Array(vertexCount * 3),
    normals: new Float32Array(vertexCount * 3),
    indices: new IndexArray((pointCount - 1) * radialSegments * 6)
  };
}

export function writeSampledTubeBuffers(samples: Float64Array, radius: number, buffers: SampledTubeBuffers): void {
  const pointCount = Math.floor(samples.length / 3);
  const radialSegments = WIRE_RADIAL_SEGMENTS;
  const centers: THREE.Vector3[] = [];
  for (let index = 0; index < pointCount; index += 1) {
    centers.push(new THREE.Vector3(
      samples[index * 3],
      samples[index * 3 + 1],
      samples[index * 3 + 2]
    ));
  }

  const tangentAt = (index: number): THREE.Vector3 => {
    const prev = centers[Math.max(0, index - 1)];
    const next = centers[Math.min(pointCount - 1, index + 1)];
    const tangent = next.clone().sub(prev);
    if (tangent.lengthSq() <= 1e-18 && index + 1 < pointCount) {
      tangent.copy(centers[index + 1]).sub(centers[index]);
    }
    if (tangent.lengthSq() <= 1e-18 && index > 0) {
      tangent.copy(centers[index]).sub(centers[index - 1]);
    }
    return tangent.lengthSq() <= 1e-18
      ? new THREE.Vector3(1, 0, 0)
      : tangent.normalize();
  };

  let tangent = tangentAt(0);
  const reference = Math.abs(tangent.z) < 0.9
    ? new THREE.Vector3(0, 0, 1)
    : new THREE.Vector3(0, 1, 0);
  let normal = reference.clone().cross(tangent).normalize();
  let binormal = tangent.clone().cross(normal).normalize();
  const nextTangent = new THREE.Vector3();
  const rotation = new THREE.Quaternion();
  const radial = new THREE.Vector3();
  for (let pointIndex = 0; pointIndex < pointCount; pointIndex += 1) {
    if (pointIndex > 0) {
      nextTangent.copy(tangentAt(pointIndex));
      rotation.setFromUnitVectors(tangent, nextTangent);
      normal.applyQuaternion(rotation).normalize();
      binormal.copy(nextTangent).cross(normal).normalize();
      tangent = nextTangent.clone();
    }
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

  let indexOffset = 0;
  for (let pointIndex = 0; pointIndex + 1 < pointCount; pointIndex += 1) {
    const row = pointIndex * radialSegments;
    const nextRow = (pointIndex + 1) * radialSegments;
    for (let radialIndex = 0; radialIndex < radialSegments; radialIndex += 1) {
      const nextRadial = (radialIndex + 1) % radialSegments;
      buffers.indices[indexOffset++] = row + radialIndex;
      buffers.indices[indexOffset++] = nextRow + radialIndex;
      buffers.indices[indexOffset++] = row + nextRadial;
      buffers.indices[indexOffset++] = row + nextRadial;
      buffers.indices[indexOffset++] = nextRow + radialIndex;
      buffers.indices[indexOffset++] = nextRow + nextRadial;
    }
  }
}

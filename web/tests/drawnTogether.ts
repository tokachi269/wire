import * as THREE from "three";

/** What a batch has for the card. */
export interface Drawn extends THREE.Mesh {
  _multiDrawStarts: Int32Array;
  _multiDrawCounts: Int32Array;
  _multiDrawInstances: Int32Array;
  _multiDrawCount: number;
  _matricesTexture: THREE.DataTexture;
  _indirectTexture: THREE.DataTexture;
}

/** The bounds of everything a batch draws, as the card would place it. */
export function placed(batch: Drawn): THREE.Box3[] {
  const index = batch.geometry.index!.array;
  const position = batch.geometry.getAttribute("position");
  const matrices = batch._matricesTexture.image.data as unknown as Float32Array;
  const firsts = batch._indirectTexture.image.data as unknown as Uint32Array;
  return Array.from({ length: batch._multiDrawCount }, (_, draw) =>
    Array.from({ length: batch._multiDrawInstances[draw] }, (_, copy) => {
      const matrix = new THREE.Matrix4().fromArray(matrices, (firsts[draw] + copy) * 16);
      const bounds = new THREE.Box3();
      for (let at = 0; at < batch._multiDrawCounts[draw]; at += 1) {
        bounds.expandByPoint(new THREE.Vector3().fromBufferAttribute(position, index[batch._multiDrawStarts[draw] / 4 + at]).applyMatrix4(matrix));
      }
      return bounds;
    })).flat();
}

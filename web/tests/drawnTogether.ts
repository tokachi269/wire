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

/** Which matrix a copy of this draw stands at. */
export function copyOf(batch: Drawn, draw: number, copy: number): number {
  const list = batch._indirectTexture.image.data as unknown as Uint32Array;
  return list[list[draw] + copy];
}

/** The bounds of everything a batch draws, as the card would place it. */
export function placed(batch: Drawn): THREE.Box3[] {
  const index = batch.geometry.index!.array;
  const position = batch.geometry.getAttribute("position");
  const matrices = batch._matricesTexture.image.data as unknown as Float32Array;
  const part = batch.geometry.getAttribute("partIndex");
  const found: THREE.Box3[] = [];
  for (let draw = 0; draw < batch._multiDrawCount; draw += 1) {
    const corners = index.slice(batch._multiDrawStarts[draw] / 4).slice(0, batch._multiDrawCounts[draw]);
    const numbers = part === undefined ? [draw] : [...new Set([...corners].map((corner) => part.getX(corner)))];
    for (const number of numbers) {
      const own = part === undefined ? corners : corners.filter((corner) => part.getX(corner) === number);
      for (let copy = 0; copy < batch._multiDrawInstances[draw]; copy += 1) {
        const matrix = new THREE.Matrix4().fromArray(matrices, copyOf(batch, number, copy) * 16);
        const bounds = new THREE.Box3();
        for (const corner of own) bounds.expandByPoint(new THREE.Vector3().fromBufferAttribute(position, corner).applyMatrix4(matrix));
        found.push(bounds);
      }
    }
  }
  return part === undefined ? found : found.sort((a, b) => a.min.x - b.min.x);
}

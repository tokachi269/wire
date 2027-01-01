import * as THREE from "three";

export const NOISE_PX = 1024;
/** So many of the widest cells of the layered noise lie across the picture, and each layer has twice as many as the one before. */
export const LAYERED_CELLS = 64;
const LAYERS = Math.log2(NOISE_PX / LAYERED_CELLS) + 1;

const smooth = (t: number) => t * t * (3 - 2 * t);

/** Even noise in red, and five layers of it, each half as strong and half as wide as the one before, in green. */
export async function makeSurfaceNoise(): Promise<THREE.DataTexture> {
  const texels = NOISE_PX * NOISE_PX;
  const even = new Uint8Array(texels);
  let drawn = 2463534242;
  for (let at = 0; at < texels; at += 1) {
    drawn ^= drawn << 13;
    drawn ^= drawn >>> 17;
    drawn ^= drawn << 5;
    even[at] = drawn >>> 24;
  }
  const layered = new Float32Array(texels);
  for (let layer = 0; layer < LAYERS; layer += 1) {
    // All at once it would stop the view.
    await new Promise((resolve) => setTimeout(resolve));
    const cells = LAYERED_CELLS << layer;
    const wide = NOISE_PX / cells;
    const weight = 0.5 ** (layer + 1) / (1 - 0.5 ** LAYERS);
    const share = Float32Array.from({ length: wide }, (_, at) => smooth(at / wide));
    const row = new Float32Array(cells + 1);
    for (let y = 0; y < NOISE_PX; y += 1) {
      const above = Math.floor(y / wide);
      const below = (above + 1) % cells;
      const down = share[y % wide];
      // Each layer from another part of the even noise.
      for (let x = 0; x <= cells; x += 1) {
        const from = (x % cells) + layer * 131;
        row[x] = weight * (even[((above + layer * 57) % NOISE_PX) * NOISE_PX + from % NOISE_PX] * (1 - down)
          + even[((below + layer * 57) % NOISE_PX) * NOISE_PX + from % NOISE_PX] * down);
      }
      const line = y * NOISE_PX;
      for (let cell = 0, x = 0; cell < cells; cell += 1) {
        for (let part = 0; part < wide; part += 1, x += 1) layered[line + x] += row[cell] + (row[cell + 1] - row[cell]) * share[part];
      }
    }
  }
  const data = new Uint8Array(texels * 2);
  for (let at = 0; at < texels; at += 1) {
    data[at * 2] = even[at];
    data[at * 2 + 1] = layered[at] + 0.5;
  }
  const noise = new THREE.DataTexture(data, NOISE_PX, NOISE_PX, THREE.RGFormat);
  noise.wrapS = noise.wrapT = THREE.RepeatWrapping;
  noise.minFilter = noise.magFilter = THREE.LinearFilter;
  noise.needsUpdate = true;
  return noise;
}

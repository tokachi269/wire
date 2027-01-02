import * as THREE from "three";
import { simplifiedEach, type Surface } from "./simplify";
import type { Simplifying } from "./simplifyWorker";
import { metresPerPagePixelAtOneMetre } from "./thinWire";

/** How far each coarser shape is off. */
const OFFS_M = [0.005, 0.02, 0.08] as const;
// What is off by this many points of the page is not seen to change.
const OFF_PX = 1;
/** Shadows are blurred, and far more stands in their light than in view. */
export const CASTS = 2;
// Less than this is not worth a draw of its own.
const WORTH = 0.8;

export interface Coarse {
  geometry: THREE.BufferGeometry;
  offM: number;
}

type Simplify = (surfaces: Surface[], offsM: readonly number[]) => Promise<Uint32Array[][]>;

export const simplifyHere: Simplify = async (surfaces, offsM) => simplifiedEach(surfaces, offsM);

const aside: Simplify = (surfaces, offsM) => new Promise((resolve, reject) => {
  const worker = new Worker(new URL("./simplifyWorker.ts", import.meta.url), { type: "module" });
  worker.onmessage = ({ data }: MessageEvent<Uint32Array[][]>) => {
    resolve(data);
    worker.terminate();
  };
  worker.onerror = ({ message }) => reject(new Error(message));
  worker.postMessage({ surfaces, offsM } satisfies Simplifying);
});

/** From how far on a shape that is off by so much can stand for the right one. */
export const fromM = (offM: number) => offM / (OFF_PX * metresPerPagePixelAtOneMetre.value);

/** Shapes of things that stand in many places, with fewer faces for further away. Nothing is left out of them. */
export class Coarser {
  private readonly made = new WeakMap<THREE.BufferGeometry, readonly Coarse[]>();

  constructor(private readonly simplify: Simplify = typeof Worker === "undefined" ? simplifyHere : aside) {}

  /** From the finest on; none until they are made. */
  of(geometry: THREE.BufferGeometry): readonly Coarse[] {
    return this.made.get(geometry) ?? [];
  }

  /** Says whether there was anything to make. */
  async make(geometries: Iterable<THREE.BufferGeometry>): Promise<boolean> {
    const wanted = [...new Set(geometries)].filter((geometry) => !this.made.has(geometry) && geometry.hasAttribute("normal"));
    if (wanted.length === 0) return false;
    for (const geometry of wanted) this.made.set(geometry, []);
    for (const geometry of wanted) if (geometry.boundingSphere === null) geometry.computeBoundingSphere();
    const all = await this.simplify(wanted.map(surfaceOf), OFFS_M);
    wanted.forEach((geometry, which) => {
      let faces = trianglesOf(geometry);
      const levels: Coarse[] = [];
      all[which].forEach((indices, level) => {
        const last = levels.at(-1)?.geometry ?? geometry;
        const fewer = indices.length / 3 < WORTH * faces;
        if (fewer) faces = indices.length / 3;
        levels.push({ geometry: fewer ? only(geometry, indices) : last, offM: OFFS_M[level] });
      });
      this.made.set(geometry, levels);
    });
    return true;
  }
}

const trianglesOf = ({ index, attributes }: THREE.BufferGeometry) => (index?.count ?? attributes.position.count) / 3;

function surfaceOf(geometry: THREE.BufferGeometry): Surface {
  const { position, normal } = geometry.attributes;
  const values = (attribute: THREE.BufferAttribute | THREE.InterleavedBufferAttribute) => {
    const array = new Float32Array(attribute.count * 3);
    for (let at = 0; at < attribute.count; at += 1) array.set([attribute.getX(at), attribute.getY(at), attribute.getZ(at)], at * 3);
    return array;
  };
  return {
    positions: values(position), normals: values(normal),
    indices: Uint32Array.from({ length: geometry.index?.count ?? position.count }, (_, at) => geometry.index?.getX(at) ?? at)
  };
}

/** These triangles of a shape, with the vertices they have. */
function only(geometry: THREE.BufferGeometry, indices: Uint32Array): THREE.BufferGeometry {
  const placeOf = new Map<number, number>();
  const index = indices.map((vertex) => {
    if (!placeOf.has(vertex)) placeOf.set(vertex, placeOf.size);
    return placeOf.get(vertex)!;
  });
  const kept = new THREE.BufferGeometry();
  for (const [name, attribute] of Object.entries(geometry.attributes)) {
    const { itemSize, normalized } = attribute;
    const from = attribute instanceof THREE.InterleavedBufferAttribute
      ? { array: attribute.data.array, stride: attribute.data.stride, offset: attribute.offset } : { array: attribute.array, stride: itemSize, offset: 0 };
    const array = new (from.array.constructor as Float32ArrayConstructor)(placeOf.size * itemSize);
    for (const [vertex, to] of placeOf) for (let part = 0; part < itemSize; part += 1) array[to * itemSize + part] = from.array[vertex * from.stride + from.offset + part];
    kept.setAttribute(name, new THREE.BufferAttribute(array, itemSize, normalized));
  }
  // Where one shape ends the next has to begin, so they are measured from the same place.
  kept.boundingSphere = geometry.boundingSphere;
  kept.setIndex(new THREE.BufferAttribute(index, 1));
  return kept;
}

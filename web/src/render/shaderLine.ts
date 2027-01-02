import * as THREE from "three";

/** A view that has come to rest shows no stop, so a shader waits this long for that and then no longer. */
const AT_MOST_MS = 4000;
const AT_REST_MS = 250;

/**
 * Firefox makes shaders in the one line in which it also draws, so many asked for at once stop
 * the view for all of their time together. Here each is made by itself, with the view drawn between.
 */
export class ShaderLine {
  private last: Promise<unknown> = Promise.resolve();
  private movedMs = -Infinity;

  constructor(private readonly frame: () => Promise<unknown>, private readonly made: () => Promise<unknown>) {}

  moved(): void {
    this.movedMs = performance.now();
  }

  /** Holds back what is added from now on. */
  after(other: Promise<unknown>): void {
    this.last = Promise.allSettled([this.last, other]);
  }

  add(make: () => void): Promise<void> {
    const own = this.last.then(async () => {
      await this.frame();
      for (const since = performance.now(); performance.now() - this.movedMs < AT_REST_MS && performance.now() - since < AT_MOST_MS;) await this.frame();
      make();
      await this.made();
    });
    this.last = own.catch(() => undefined);
    return own;
  }
}

/** One thing for every shader that these would need, by the material it belongs to. */
export function oneForEachShader(things: THREE.Object3D): Map<THREE.Material, THREE.Object3D[]> {
  const found = new Map<THREE.Material, Map<string, THREE.Object3D>>();
  things.traverse((thing) => {
    const { material, geometry } = thing as THREE.Mesh;
    if (material === undefined) return;
    const { isInstancedMesh, instanceColor, isBatchedMesh } = thing as THREE.InstancedMesh & { isBatchedMesh?: boolean };
    const way = [
      thing.type, isInstancedMesh, Boolean(instanceColor), isBatchedMesh, thing.receiveShadow, ...Object.keys(geometry?.attributes ?? {}).sort()
    ].join();
    for (const one of [material].flat()) {
      const ways = found.get(one) ?? new Map<string, THREE.Object3D>();
      if (!ways.has(way)) ways.set(way, thing);
      found.set(one, ways);
    }
  });
  return new Map([...found].map(([material, ways]) => [material, [...ways.values()]]));
}

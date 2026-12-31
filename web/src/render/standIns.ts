import * as THREE from "three";

const plainOnes = new WeakMap<THREE.Material, THREE.Material>();
const skylight = { value: new THREE.Color() };

export function setPlainSkylight(irradiance: THREE.Color): void {
  skylight.value.copy(irradiance);
}

/** For a material whose colour is made in its shader, or whose shape is. */
export function drawnFirstAs<T extends THREE.Material>(material: T, plain: THREE.MeshLambertMaterial): T {
  plainOnes.set(material, litBySky(plain));
  return material;
}

/** Only the standard materials are lit by the picture of the sky. */
function litBySky(plain: THREE.MeshLambertMaterial): THREE.MeshLambertMaterial {
  const own = plain.onBeforeCompile;
  const key = plain.customProgramCacheKey();
  plain.onBeforeCompile = (shader, renderer) => {
    own.call(plain, shader, renderer);
    shader.uniforms.uSkylight = skylight;
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nuniform vec3 uSkylight;")
      .replace("#include <lights_fragment_end>", "irradiance += uSkylight;\n#include <lights_fragment_end>");
  };
  plain.customProgramCacheKey = () => `plain ${key}`;
  return plain;
}

function plainOf(material: THREE.MeshStandardMaterial): THREE.Material {
  let plain = plainOnes.get(material);
  if (plain === undefined) {
    const { map, side, vertexColors, transparent, opacity, depthWrite, wireframe } = material;
    // Metal shows its surroundings more than its own colour.
    const color = material.color.clone().multiplyScalar(1 - 0.6 * material.metalness);
    drawnFirstAs(material, new THREE.MeshLambertMaterial({
      color, map, side, vertexColors, transparent, opacity, depthWrite, wireframe, shadowSide: material.shadowSide
    }));
    plain = plainOnes.get(material)!;
  }
  return plain;
}

function materialsOf(things: THREE.Object3D): THREE.Material[] {
  const materials: THREE.Material[] = [];
  things.traverse((thing) => {
    const { material } = thing as THREE.Mesh;
    if (material !== undefined) materials.push(...[material].flat());
  });
  return materials;
}

/**
 * Draws things plainly while the shaders of their own materials are made, which takes
 * seconds on a first visit and would stop the view.
 */
export class StandIns {
  private readonly ready = new WeakSet<THREE.Material>();
  private readonly late = new Set<THREE.Material>();
  private readonly swapped: Array<[THREE.Mesh, THREE.Material | THREE.Material[]]> = [];
  private needed = true;

  allReady(): void {
    this.needed = false;
  }

  /** What has joined these things by the time their shaders are ready still waits for its own. */
  async readyAfter(made: Promise<unknown>, things: THREE.Object3D): Promise<void> {
    const materials = materialsOf(things);
    try {
      await made;
    } finally {
      for (const material of materials) {
        this.ready.add(material);
        this.late.delete(material);
      }
    }
  }

  /** For things that may come long after all others are ready. */
  setLate(things: THREE.Object3D): void {
    for (const material of materialsOf(things)) this.late.add(material);
  }

  during<T>(things: THREE.Object3D, act: () => T): T {
    if (!this.needed && this.late.size === 0) return act();
    const own = (material: THREE.Material) =>
      material instanceof THREE.MeshStandardMaterial && (this.late.has(material) || (this.needed && !this.ready.has(material)))
        ? plainOf(material) : material;
    things.traverse((thing) => {
      const mesh = thing as THREE.Mesh;
      if (!mesh.isMesh) return;
      const { material } = mesh;
      const shown = Array.isArray(material) ? material.map(own) : own(material);
      if (shown === material) return;
      this.swapped.push([mesh, material]);
      mesh.material = shown;
    });
    try {
      return act();
    } finally {
      for (const [mesh, material] of this.swapped.splice(0)) mesh.material = material;
    }
  }
}

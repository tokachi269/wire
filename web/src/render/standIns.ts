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

/**
 * Draws things plainly while the shaders of their own materials are made, which takes
 * seconds on a first visit and would stop the view.
 */
export class StandIns {
  private readonly ready = new WeakSet<THREE.Material>();
  private readonly swapped: Array<[THREE.Mesh, THREE.Material | THREE.Material[]]> = [];
  private needed = true;

  allReady(): void {
    this.needed = false;
  }

  setReady(things: THREE.Object3D): void {
    things.traverse((thing) => {
      const { material } = thing as THREE.Mesh;
      if (material !== undefined) for (const each of [material].flat()) this.ready.add(each);
    });
  }

  during<T>(things: THREE.Object3D, act: () => T): T {
    if (!this.needed) return act();
    const own = (material: THREE.Material) =>
      this.ready.has(material) || !(material instanceof THREE.MeshStandardMaterial) ? material : plainOf(material);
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

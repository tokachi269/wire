import * as THREE from "three";

/** Drawn, but left out of the corner darkening, which turns lines this thin into dots. */
export const THIN_LAYER = 1;

const metresPerPixelAtOneMetre = { value: 0.001 };

export function setViewScale(camera: THREE.PerspectiveCamera, heightPx: number): void {
  metresPerPixelAtOneMetre.value =
    2 * Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2) / Math.max(1, heightPx);
}

/** Keeps a wire one pixel wide far away and makes it fainter instead, so that it does not break up. */
export function thinWire<T extends THREE.MeshStandardMaterial>(material: T, radiusM: number): T {
  const radius = { value: radiusM };
  material.userData.wireRadius = radius;
  material.transparent = true;
  material.onBeforeCompile = (shader) => {
    shader.uniforms.uWireRadius = radius;
    shader.uniforms.uPixelM = metresPerPixelAtOneMetre;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", `#include <common>
        uniform float uWireRadius;
        uniform float uPixelM;
        varying float vWireCover;`)
      .replace("#include <begin_vertex>", `#include <begin_vertex>
        float halfPixel = 0.6 * uPixelM * max(0.0, -(modelViewMatrix * vec4(position, 1.0)).z);
        transformed += normalize(normal) * max(0.0, halfPixel - uWireRadius);
        vWireCover = min(1.0, uWireRadius / max(halfPixel, 1e-6));`);
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying float vWireCover;")
      .replace("#include <color_fragment>", "#include <color_fragment>\ndiffuseColor.a *= vWireCover;");
  };
  material.customProgramCacheKey = () => "thin-wire";
  return material;
}

export function setWireRadius(material: THREE.Material | THREE.Material[], radiusM: number): void {
  if (Array.isArray(material)) return;
  const radius = material.userData.wireRadius as { value: number } | undefined;
  if (radius !== undefined) radius.value = radiusM;
}

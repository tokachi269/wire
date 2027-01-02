import * as THREE from "three";
import { SHADOW_MAP_PX } from "./shadowMap";

/** Drawn, but left out of the corner darkening, which turns lines this thin into dots. */
export const THIN_LAYER = 1;

export const metresPerPixelAtOneMetre = { value: 0.001 };

/** The same for a pixel of the page, of which a fine screen shows each with several of its own. What only has to look fine enough goes by this. */
export const metresPerPagePixelAtOneMetre = { value: 0.001 };

/** How large the page is, in its own pixels. */
export const pageArea = { value: 1e6 };

export function setViewScale(camera: THREE.PerspectiveCamera, pageHeightPx: number, pixelRatio: number): void {
  pageArea.value = camera.aspect * pageHeightPx ** 2;
  metresPerPagePixelAtOneMetre.value =
    2 * Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2) / Math.max(1, pageHeightPx);
  metresPerPixelAtOneMetre.value = metresPerPagePixelAtOneMetre.value / pixelRatio;
}

/** Casts a shadow as wide as the shadow map can hold, as one thinner breaks up. A coarse map gets none. */
export function thinWireShadow(): THREE.MeshDepthMaterial {
  const material = new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking });
  material.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nattribute float wireRadiusM;")
      .replace("#include <begin_vertex>", `#include <begin_vertex>
        float halfTexel = 1.0 / (projectionMatrix[0][0] * ${SHADOW_MAP_PX.toFixed(1)});
        transformed = halfTexel > 0.05 ? vec3(0.0) : transformed + normalize(normal) * max(0.0, halfTexel - wireRadiusM);`);
  };
  material.customProgramCacheKey = () => "thin-wire-shadow";
  return material;
}

/** Keeps a wire one pixel wide far away and makes it fainter instead, so that it does not break up. */
export function thinWire<T extends THREE.Material>(material: T): T {
  material.transparent = true;
  material.onBeforeCompile = (shader) => {
    shader.uniforms.uPixelM = metresPerPixelAtOneMetre;
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", `#include <common>
        attribute float wireRadiusM;
        uniform float uPixelM;
        varying float vWireCover;`)
      .replace("#include <begin_vertex>", `#include <begin_vertex>
        float halfPixel = 0.6 * uPixelM * max(0.0, -(modelViewMatrix * vec4(position, 1.0)).z);
        transformed += normalize(normal) * max(0.0, halfPixel - wireRadiusM);
        vWireCover = min(1.0, wireRadiusM / max(halfPixel, 1e-6));`);
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying float vWireCover;")
      .replace("#include <color_fragment>", `#include <color_fragment>
        if (!gl_FrontFacing && vWireCover < 1.0) discard;
        diffuseColor.a *= vWireCover;`);
  };
  material.customProgramCacheKey = () => "thin-wire";
  return material;
}

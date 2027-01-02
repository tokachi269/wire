import * as THREE from "three";

export const SHADOW_MAP_PX = 2048;
const LEAST_HALF_M = 48;
const STEP_TEXELS = 160;
// How much further the coarse map reaches than the fine one.
const FURTHER = 4;

/** A square of ground, seen along the light, that one shadow map covers. */
export interface ShadowSquare {
  centre: THREE.Vector3;
  halfM: number;
}

/**
 * The squares for the fine and the coarse shadow map. Both begin at the nearest
 * ground in view, wherever the middle of the view is, and grow with its
 * distance: a texel stays as large on the screen.
 */
export function shadowSquares(camera: THREE.PerspectiveCamera, groundZ: number): [ShadowSquare, ShadowSquare] {
  const eye = camera.getWorldPosition(new THREE.Vector3());
  const ahead = camera.getWorldDirection(new THREE.Vector3());
  const up = new THREE.Vector3(0, 1, 0).transformDirection(camera.matrixWorld);
  const heading = new THREE.Vector3(ahead.x + up.x * Math.max(-ahead.z, 0), ahead.y + up.y * Math.max(-ahead.z, 0), 0);
  if (heading.lengthSq() > 0) heading.normalize();
  const heightM = Math.max(eye.z - groundZ, 1);
  const lowest = Math.asin(THREE.MathUtils.clamp(-ahead.z, -1, 1)) + THREE.MathUtils.degToRad(camera.fov) / 2;
  const nearestM = lowest > 0.05 ? heightM / Math.tan(Math.min(lowest, Math.PI - 0.05)) : 0;
  // In steps, or every shadow would shimmer while the view zooms.
  const times = Math.max(1, 1.2 * Math.hypot(nearestM, heightM) / LEAST_HALF_M);
  const halfM = LEAST_HALF_M * 2 ** (Math.ceil(2 * Math.log2(times)) / 2);
  const square = (size: number): ShadowSquare => {
    const step = 2 * size / SHADOW_MAP_PX * STEP_TEXELS;
    const at = eye.clone().setZ(groundZ).addScaledVector(heading, nearestM + 0.7 * size);
    // Whole texels only, or the edges of shadows crawl while the view moves. Many at once: for each step the town is drawn again.
    return { centre: at.divideScalar(step).round().multiplyScalar(step), halfM: size };
  };
  return [square(halfM), square(FURTHER * halfM)];
}

// Three.js reads the map seventeen times one after the other, and for that alone Direct3D takes as long as for
// all the rest of a common shader. As a loop whose end it cannot know it is translated once.
THREE.ShaderChunk.shadowmap_pars_fragment = THREE.ShaderChunk.shadowmap_pars_fragment
  .replace(/shadow = \(\s*texture2DCompare[^;]*?\) \* \( 1\.0 \/ 17\.0 \);/, `
    int reads = shadowRadius < 0.0 ? 0 : 17;
    shadow = 0.0;
    for (int read = 0; read < reads; read++) {
      // Nine over the whole width, and eight round the middle over half of it.
      int at = read < 9 ? read : read < 13 ? read - 9 : read - 8;
      vec2 off = vec2(at % 3 - 1, at / 3 - 1) * (read < 9 ? 1.0 : 0.5);
      float lies = unpackRGBAToDepth(textureLod(shadowMap, shadowCoord.xy + off * shadowRadius * texelSize, 0.0));
      shadow += step(shadowCoord.z, lies);
      // Most places lie wholly in the sun or wholly out of it, and the other eight would only say so again.
      if (read == 8 && (shadow < 0.5 || shadow > 8.5)) {
        shadow = shadow > 8.5 ? 17.0 : 0.0;
        break;
      }
    }
    shadow /= 17.0;`);

// The second light only carries the coarse map of the first.
THREE.ShaderChunk.lights_fragment_begin = THREE.ShaderChunk.lights_fragment_begin
  .replace("directionalLight = directionalLights[ i ];", `
    #if UNROLLED_LOOP_INDEX == 0
    directionalLight = directionalLights[ i ];`)
  .replace(/directLight\.color \*= \( directLight\.visible && receiveShadow \) \? getShadow\( directionalShadowMap[^;]*;/, `
    #if NUM_DIR_LIGHT_SHADOWS > 1
    if (directLight.visible && receiveShadow && dot(geometryNormal, directLight.direction) > 0.0) {
      vec2 fineAt = abs(vDirectionalShadowCoord[0].xy - 0.5) * 2.0;
      vec2 coarseAt = abs(vDirectionalShadowCoord[1].xy - 0.5) * 2.0;
      float further = smoothstep(0.86, 0.98, max(fineAt.x, fineAt.y));
      float beyond = smoothstep(0.80, 0.98, max(coarseAt.x, coarseAt.y));
      float lit = 1.0;
      if (further < 1.0) lit = getShadow(directionalShadowMap[0], directionalLightShadow.shadowMapSize, directionalLightShadow.shadowIntensity, directionalLightShadow.shadowBias, directionalLightShadow.shadowRadius, vDirectionalShadowCoord[0]);
      if (further > 0.0) {
        DirectionalLightShadow coarse = directionalLightShadows[1];
        float lies = getShadow(directionalShadowMap[1], coarse.shadowMapSize, coarse.shadowIntensity, coarse.shadowBias, coarse.shadowRadius, vDirectionalShadowCoord[1]);
        lit = mix(lit, mix(lies, 1.0, beyond), further);
      }
      directLight.color *= lit;
    }
    #endif`)
  .replace(/\}\s*#pragma unroll_loop_end\s*#endif\s*#if \( NUM_RECT/, "#endif\n$&");

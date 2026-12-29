import * as THREE from "three";
import { SUBURB, type StreetConditions } from "../street_conditions";

// Shared by every material, so that one change shows everywhere.
const conditions = {
  uDeveloped: { value: SUBURB.developed },
  uNow: { value: SUBURB.now },
  uUpkeep: { value: SUBURB.upkeep },
  uGreen: { value: SUBURB.green }
};

export function setWeatheringConditions(next: StreetConditions): void {
  conditions.uDeveloped.value = next.developed;
  conditions.uNow.value = next.now;
  conditions.uUpkeep.value = next.upkeep;
  conditions.uGreen.value = next.green;
}

export const NOISE_GLSL = /* glsl */ `
float hash21(vec2 p) {
  vec3 q = fract(vec3(p.xyx) * 0.1031);
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}
float valueNoise(vec2 p) {
  vec2 cell = floor(p);
  vec2 t = fract(p);
  t = t * t * (3.0 - 2.0 * t);
  return mix(mix(hash21(cell), hash21(cell + vec2(1.0, 0.0)), t.x),
             mix(hash21(cell + vec2(0.0, 1.0)), hash21(cell + 1.0), t.x), t.y);
}
float layeredNoise(vec2 p) {
  float sum = 0.0;
  float size = 0.5;
  for (int layer = 0; layer < 5; layer++) {
    sum += size * valueNoise(p);
    p = mat2(1.6, 1.2, -1.2, 1.6) * p + 7.3;
    size *= 0.5;
  }
  return sum / 0.97;
}
`;

const SURFACE_GLSL = /* glsl */ `
${NOISE_GLSL}
// Detail finer than a pixel settles to its average instead of shimmering.
float fineNoise(vec2 p) {
  float width = max(length(dFdx(p)), length(dFdy(p)));
  return mix(valueNoise(p), 0.5, smoothstep(0.35, 1.0, width));
}
float jointLine(float at, float every, float halfWidth) {
  float width = max(fwidth(at), 1e-5);
  float off = abs(fract(at / every + 0.5) - 0.5) * every;
  float line = 1.0 - smoothstep(halfWidth - 0.5 * width, halfWidth + 0.5 * width, off);
  return line * min(1.0, 2.0 * halfWidth / width);
}
// Dirt lies on the street, not on what the street is made of, so it runs
// unbroken from one material into the next.
float streetDirt() {
  return mix(0.78, 1.14, layeredNoise(vSurfaceAt.xy * 0.45 + 53.0));
}
// Around a pole: at.x goes from 0 to 1 and meets itself, in this many cells.
float roundNoise(vec2 at, float cells, float topic) {
  float x = at.x * cells;
  vec2 cell = vec2(floor(x), floor(at.y));
  vec2 t = vec2(fract(x), fract(at.y));
  t = t * t * (3.0 - 2.0 * t);
  float next = mod(cell.x + 1.0, cells);
  float here = mod(cell.x, cells);
  return mix(mix(hash21(vec2(here, cell.y) + topic), hash21(vec2(next, cell.y) + topic), t.x),
             mix(hash21(vec2(here, cell.y + 1.0) + topic), hash21(vec2(next, cell.y + 1.0) + topic), t.x), t.y);
}
// Even from 0 to 1 over a street, and nearly the same after a small move.
float byPlace(vec2 where, float topic) {
  return smoothstep(0.12, 0.88, valueNoise(where * 0.31 + topic * 17.3));
}
// Years since a thing was put up. Half of them have been replaced since.
float yearsStanding(vec2 where, float topic) {
  float years = max(uNow - uDeveloped, 0.0);
  float kept = smoothstep(0.48, 0.52, byPlace(where, topic));
  return years * mix(byPlace(where, topic + 0.5), 1.0, kept);
}
vec2 wallPlane(vec3 at, vec3 normal) {
  vec2 along = normalize(vec2(-normal.y, normal.x) + 1e-5);
  return vec2(dot(at.xy, along), at.z);
}
`;

const SURFACES = {
  asphalt: /* glsl */ `
    float worn = layeredNoise(vSurfaceAt.xy * 0.16);
    float blotch = layeredNoise(vSurfaceAt.xy * 0.9 + 31.0);
    float grain = fineNoise(vSurfaceAt.xy * 90.0);
    diffuseColor.rgb = mix(vec3(dot(diffuseColor.rgb, vec3(0.333))), diffuseColor.rgb, 0.35);
    float speck = fineNoise(vSurfaceAt.xy * 23.0);
    diffuseColor.rgb *= mix(0.74, 1.22, worn) * mix(0.9, 1.1, blotch) * mix(0.72, 1.28, grain)
      * mix(0.9, 1.1, speck) * streetDirt();
  `,
  concrete: /* glsl */ `
    bool upright = abs(vSurfaceNormal.z) < 0.6;
    vec2 face = upright ? wallPlane(vSurfaceAt, vSurfaceNormal) : vSurfaceAt.xy;
    float blotch = layeredNoise(face * 0.7);
    float grain = fineNoise(face * 70.0);
    float tone = mix(0.8, 1.14, blotch) * mix(0.93, 1.07, grain);
    if (upright) {
      float streak = layeredNoise(vec2(face.x * 3.2, face.y * 0.22 + 5.0));
      tone *= mix(1.0, 0.66, smoothstep(0.48, 0.78, streak));
    }
    diffuseColor.rgb *= tone * mix(vec3(0.97, 1.0, 0.98), vec3(1.02, 1.0, 0.97), blotch);
  `,
  // A spun concrete pole: smooth and pale when new, brown and streaked when old.
  pole: /* glsl */ `
    float old = smoothstep(6.0, 45.0, yearsStanding(vOrigin.xy, 1.0));
    float seed = dot(vOrigin.xy, vec2(0.71, 0.53));
    vec3 from = vSurfaceAt - vOrigin;
    float round = atan(from.y, from.x) / 6.2832;
    round = fract(round + 1.0);
    vec3 tone = mix(vec3(0.375, 0.375, 0.362), vec3(0.290, 0.270, 0.234), old * mix(0.7, 1.0, byPlace(vOrigin.xy, 3.0)));
    float up = from.z + seed;
    float cloud = roundNoise(vec2(round, up * 0.55), 3.0, 1.0) * 0.6 + roundNoise(vec2(round, up * 1.7), 6.0, 2.0) * 0.4;
    // A run fades out below where it began, so none goes the whole way down.
    float streak = roundNoise(vec2(round, up * 0.45), 11.0, 3.0) * 0.6 + roundNoise(vec2(round, up * 0.9), 23.0, 4.0) * 0.4;
    float level = layeredNoise(vec2(up * 2.6, round));
    float mottle = roundNoise(vec2(round, up * 9.0), 14.0, 5.0) * 0.5 + roundNoise(vec2(round, up * 24.0), 37.0, 6.0) * 0.5;
    tone *= mix(0.88, 1.10, cloud);
    tone *= 1.0 - mix(0.05, 0.30, old) * smoothstep(0.52, 0.92, streak);
    tone *= 1.0 - mix(0.02, 0.10, old) * smoothstep(0.58, 0.72, level);
    tone *= 1.0 + mix(0.03, 0.10, old) * (mottle - 0.5);
    // Splashed mud and shoes at the foot, torn notices at eye level.
    float foot = exp(-max(from.z, 0.0) * 1.9);
    tone *= 1.0 - mix(0.18, 0.5, old) * foot * mix(0.5, 1.0, mottle);
    vec2 notice = vec2(round * 4.0, from.z / 0.34);
    float stuck = step(0.80, hash21(floor(notice) + floor(vOrigin.xy))) * step(1.1, from.z) * step(from.z, 2.3);
    vec2 inside = fract(notice);
    float torn = stuck * smoothstep(0.35, 0.6, layeredNoise(notice * vec2(4.0, 5.0) + seed))
      * step(0.12, inside.x) * step(inside.x, 0.86) * step(0.1, inside.y) * step(inside.y, 0.9);
    tone = mix(tone, tone * 0.62 + vec3(0.012, 0.010, 0.006), torn * mix(0.35, 0.8, old));
    // Not by the angle: where it starts over, its slope would draw a line.
    tone *= mix(0.955, 1.045, fineNoise(wallPlane(vSurfaceAt, vSurfaceNormal) * 60.0));
    diffuseColor.rgb = tone;
  `,
  // Zinc dulls unevenly, and rust starts from the old cut edges.
  galvanized: /* glsl */ `
    float old = smoothstep(10.0, 45.0, yearsStanding(vOrigin.xy, 7.0));
    vec3 at = vSurfaceAt * vec3(1.0, 1.0, 0.6);
    float cloud = layeredNoise(at.xy * 5.0 + at.z * 4.0);
    float spot = layeredNoise(at.xy * 19.0 + at.z * 17.0 + 40.0);
    diffuseColor.rgb = mix(vec3(0.40, 0.415, 0.42), vec3(0.235, 0.24, 0.235), old) * mix(0.82, 1.12, cloud);
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.17, 0.085, 0.042),
      old * 0.75 * smoothstep(0.60, 0.78, spot * 0.65 + cloud * 0.35));
  `,
  // Painted steel boxes and tanks: streaks from the lid, rust where paint fails.
  painted: /* glsl */ `
    float old = smoothstep(8.0, 45.0, yearsStanding(vOrigin.xy, 5.0));
    vec2 face = wallPlane(vSurfaceAt, vSurfaceNormal);
    float streak = layeredNoise(vec2(face.x * 14.0, face.y * 0.9) + vOrigin.xy);
    float spot = layeredNoise(face * 23.0 + vOrigin.yx);
    diffuseColor.rgb *= mix(1.0, mix(0.98, 0.62, smoothstep(0.42, 0.72, streak)), 0.35 + 0.65 * old)
      * mix(1.0, 0.86, old);
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.16, 0.075, 0.035),
      old * 0.7 * smoothstep(0.66, 0.80, spot * 0.6 + streak * 0.4));
  `,
  // Printed boards: sun takes the red first, rain leaves runs from the top edge.
  sign: /* glsl */ `
    float old = smoothstep(2.0, 40.0, yearsStanding(vOrigin.xy, 9.0));
    vec2 face = wallPlane(vSurfaceAt, vSurfaceNormal);
    float streak = layeredNoise(vec2(face.x * 17.0, face.y * 0.8) + vOrigin.xy);
    float cloud = layeredNoise(face * 3.0 + vOrigin.yx);
    vec3 pale = mix(vec3(dot(diffuseColor.rgb, vec3(0.333))), vec3(0.55, 0.55, 0.52), 0.35);
    diffuseColor.rgb = mix(diffuseColor.rgb, pale, old * vec3(0.55, 0.38, 0.30));
    diffuseColor.rgb *= mix(vec3(0.86, 0.86, 0.845), vec3(0.80, 0.785, 0.74), old) * mix(0.90, 1.05, cloud)
      * mix(1.0, 0.72, smoothstep(0.50, 0.78, streak) * (0.25 + 0.75 * old));
  `,
  paving: /* glsl */ `
    float stain = layeredNoise(vSurfaceAt.xy * 2.3 + 11.0);
    float grain = fineNoise(vSurfaceAt.xy * 70.0);
    diffuseColor.rgb *= streetDirt() * mix(0.86, 1.14, stain) * mix(0.86, 1.14, grain);
  `,
  // Precast blocks laid end to end, 0.6 m each. uv0 runs along the road and
  // down the profile in metres, so a joint crosses every face in line.
  precast: /* glsl */ `
    float stain = layeredNoise(vSurfaceUv * vec2(1.7, 3.0) + 11.0);
    float grain = fineNoise(vSurfaceUv * 80.0);
    float tone = mix(0.9, 1.08, hash21(vec2(floor(vSurfaceUv.x / 0.6), 3.0)));
    float joint = jointLine(vSurfaceUv.x, 0.6, 0.004);
    if (abs(vSurfaceNormal.z) < 0.6) tone *= mix(1.02, 0.8, stain);
    diffuseColor.rgb *= streetDirt() * tone * mix(0.86, 1.12, stain) * mix(0.88, 1.12, grain)
      * mix(1.0, 0.42, joint);
  `,
  marking: /* glsl */ `
    float worn = layeredNoise(vSurfaceAt.xy * 5.0);
    float grain = fineNoise(vSurfaceAt.xy * 60.0);
    diffuseColor.rgb *= mix(0.74, 1.0, smoothstep(0.25, 0.6, worn * 0.7 + grain * 0.3));
  `,
  grass: /* glsl */ `
    // Steep ground is read from the side, or the pattern smears down the slope.
    vec2 at = abs(vSurfaceNormal.z) > 0.7 ? vSurfaceAt.xy
      : abs(vSurfaceNormal.x) > abs(vSurfaceNormal.y) ? vSurfaceAt.yz : vSurfaceAt.xz;
    float field = layeredNoise(at * 0.045);
    float patchy = layeredNoise(at * 0.38 + 13.0);
    float tuft = layeredNoise(at * 3.1 + 71.0);
    float blade = fineNoise(at * vec2(13.0, 11.0)) * 0.35 + fineNoise(at * vec2(38.0, 31.0)) * 0.35
      + fineNoise(at * 97.0) * 0.3;
    vec3 green = mix(vec3(0.115, 0.118, 0.058), vec3(0.165, 0.158, 0.080), patchy);
    vec3 straw = vec3(0.270, 0.210, 0.105);
    vec3 soil = vec3(0.115, 0.090, 0.062);
    vec3 cover = mix(green, straw, 0.85 * smoothstep(0.30, 0.72, field * 0.7 + tuft * 0.3));
    cover = mix(cover, soil, 0.6 * smoothstep(0.60, 0.80, patchy * 0.55 + tuft * 0.45));
    diffuseColor.rgb = cover * mix(0.25, 1.75, blade) * mix(0.86, 1.14, tuft);
  `,
  block: /* glsl */ `
    vec2 block = vec2(floor(vSurfaceUv.x / 0.4), floor(vSurfaceUv.y / 0.2));
    bool upright = abs(vSurfaceNormal.z) < 0.6;
    float grain = fineNoise(vSurfaceUv * 95.0);
    float blotch = layeredNoise(vSurfaceAt.xy * 0.8 + vSurfaceAt.z);
    float tone = mix(0.9, 1.08, hash21(block)) * mix(0.84, 1.16, grain) * mix(0.82, 1.14, blotch);
    float joint = jointLine(vSurfaceUv.x, 0.4, 0.005);
    if (upright) {
      joint = max(joint, jointLine(vSurfaceUv.y, 0.2, 0.005));
      float below = max(-vSurfaceUv.y, 0.0);
      float streak = layeredNoise(vec2(vSurfaceUv.x * 5.0, vSurfaceUv.y * 0.35));
      tone *= mix(1.0, 0.5, smoothstep(0.42, 0.72, streak) * exp(-below * 1.5));
    } else {
      tone *= 0.8;
    }
    diffuseColor.rgb *= tone * mix(1.0, 0.6, joint);
  `,
  wire_mesh: /* glsl */ `
    float wires = max(jointLine(vSurfaceUv.x, 0.05, 0.002), jointLine(vSurfaceUv.y, 0.15, 0.003));
    wires = max(wires, jointLine(vSurfaceUv.y, 0.8, 0.012));
    diffuseColor.a *= wires;
  `
} as const;

export type Surface = keyof typeof SURFACES;

/** Gives a flat colour the unevenness of the real thing, placed by where it stands in the world. */
export function weathered<T extends THREE.MeshStandardMaterial>(material: T, surface: Surface): T {
  const hasUv = surface === "block" || surface === "precast" || surface === "wire_mesh";
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, conditions);
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", `#include <common>
        varying vec3 vSurfaceAt;
        varying vec3 vSurfaceNormal;
        varying vec2 vSurfaceUv;
        varying vec3 vOrigin;
        ${hasUv ? "attribute vec2 uv0;" : ""}`)
      .replace("#include <begin_vertex>", `#include <begin_vertex>
        mat4 surfaceFrame = modelMatrix;
        #ifdef USE_INSTANCING
          surfaceFrame = modelMatrix * instanceMatrix;
        #endif
        vSurfaceAt = (surfaceFrame * vec4(position, 1.0)).xyz;
        vSurfaceNormal = normalize(mat3(surfaceFrame) * normal);
        vOrigin = surfaceFrame[3].xyz;
        vSurfaceUv = ${hasUv ? "uv0" : "vec2(0.0)"};`);
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>
        varying vec3 vSurfaceAt;
        varying vec3 vSurfaceNormal;
        varying vec2 vSurfaceUv;
        varying vec3 vOrigin;
        uniform float uDeveloped;
        uniform float uNow;
        uniform float uUpkeep;
        uniform float uGreen;
        ${SURFACE_GLSL}`)
      .replace("#include <color_fragment>", `#include <color_fragment>
        { ${SURFACES[surface]} }`);
  };
  material.customProgramCacheKey = () => `weathered:${surface}`;
  return material;
}

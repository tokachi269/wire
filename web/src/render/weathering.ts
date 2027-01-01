import * as THREE from "three";
import { SUBURB, type StreetConditions } from "../street_conditions";
import { HOUSE_PARS, HOUSE_RELIEF, HOUSE_SURFACE, houseUniforms } from "./houseSurface";
import { LAYERED_CELLS, NOISE_PX } from "./surfaceNoise";
import { metresPerPixelAtOneMetre } from "./thinWire";

// Direct3D unrolls a loop whose length it knows, and then takes seconds to
// translate each shader when a page first opens. This one it cannot know.
export const NOISE_LAYERS = 5;

// Shared by every material, so that one change shows everywhere.
const conditions = {
  uDeveloped: { value: SUBURB.developed },
  uNow: { value: SUBURB.now },
  uUpkeep: { value: SUBURB.upkeep },
  uGreen: { value: SUBURB.green },
  uNoise: { value: null as THREE.Texture | null },
  uAsphalt: { value: null as THREE.Texture | null },
  uLids: { value: null as THREE.Texture | null },
  uLidReliefs: { value: null as THREE.Texture | null },
  uPixelM: metresPerPixelAtOneMetre
};

/** What patches and pavements show of the stones the road is laid with. */
export function setAsphaltScan(scan: THREE.Texture): void {
  conditions.uAsphalt.value = scan;
}

/** What is let into the road or stuck on it: colours with how solid they are, and their relief. */
export function setLids(colours: THREE.Texture, reliefs: THREE.Texture): void {
  conditions.uLids.value = colours;
  conditions.uLidReliefs.value = reliefs;
}

/** Until it is here every surface is as even as the middle of the noise. */
export function setSurfaceNoise(noise: THREE.Texture): void {
  conditions.uNoise.value = noise;
}

export function setWeatheringConditions(next: StreetConditions): void {
  conditions.uDeveloped.value = next.developed;
  conditions.uNow.value = next.now;
  conditions.uUpkeep.value = next.upkeep;
  conditions.uGreen.value = next.green;
}

const HASH_GLSL = /* glsl */ `
float hash21(vec2 p) {
  vec3 q = fract(vec3(p.xyx) * 0.1031);
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}
`;

/** Worked out anew at each pixel, for what is seen so large that a picture would show its steps. */
export const NOISE_GLSL = /* glsl */ `
uniform int uNoiseLayers;
${HASH_GLSL}float valueNoise(vec2 p) {
  vec2 cell = floor(p);
  vec2 t = fract(p);
  t = t * t * (3.0 - 2.0 * t);
  return mix(mix(hash21(cell), hash21(cell + vec2(1.0, 0.0)), t.x),
             mix(hash21(cell + vec2(0.0, 1.0)), hash21(cell + 1.0), t.x), t.y);
}
float layeredNoise(vec2 p) {
  float sum = 0.0;
  float size = 0.5;
  for (int layer = 0; layer < uNoiseLayers; layer++) {
    sum += size * valueNoise(p);
    p = mat2(1.6, 1.2, -1.2, 1.6) * p + 7.3;
    size *= 0.5;
  }
  return sum / 0.97;
}
`;

// The same out of a picture: a fraction of the work, and above all of the time to translate it.
const PICTURED_NOISE_GLSL = /* glsl */ `
${HASH_GLSL}
uniform sampler2D uNoise;
float valueNoise(vec2 p) {
  vec2 t = fract(p);
  return textureLod(uNoise, (floor(p) + t * t * (3.0 - 2.0 * t) + 0.5) / ${NOISE_PX}.0, 0.0).r;
}
// Askew, so that it comes back to the same place only far along a road.
float layeredNoise(vec2 p) {
  return textureLod(uNoise, mat2(0.829, 0.559, -0.559, 0.829) * p / ${LAYERED_CELLS}.0, 0.0).g;
}
`;

const SURFACE_GLSL = /* glsl */ `
${PICTURED_NOISE_GLSL}
// Kerbs were laid and laid again in lengths: squares of the world, cut askew so
// that hardly any street runs along them.
vec2 stretchOf(vec2 at, float size) { return floor(mat2(0.83, 0.56, -0.56, 0.83) * at / size); }
// What tells one length from another, how much of its age it has, and whether
// its gutter was poured in place.
vec3 kerbPiece(vec2 at) {
  float lot = hash21(stretchOf(at, 38.0) + 5.0);
  float again = hash21(stretchOf(at, 9.0) + 17.0);
  return vec3(lot, again < 0.30 ? again * 1.8 : mix(0.7, 1.0, lot), step(0.45, hash21(stretchOf(at, 70.0) + 29.0)));
}

// Detail finer than a pixel settles to its average instead of shimmering.
float fineNoise(vec2 p) {
  float width = max(length(dFdx(p)), length(dFdy(p)));
  // Turned, or its rows and columns would line up with the road.
  return mix(valueNoise(mat2(0.8, 0.6, -0.6, 0.8) * p), 0.5, smoothstep(0.25, 0.8, width));
}
// Kept for as long as it is wider than a pixel one way: seen along a road, the other way goes at once.
float speck(vec2 p) {
  float width = sqrt(length(dFdx(p)) * length(dFdy(p)));
  return mix(valueNoise(mat2(0.8, 0.6, -0.6, 0.8) * p), 0.5, smoothstep(0.5, 1.5, width));
}
// The scan is a metre across; laid side by side it would show as a grid.
vec4 untiled(sampler2D scan, vec2 at) {
  float place = valueNoise(at * 0.7 + 31.0) * 8.0;
  vec2 here = sin(vec2(3.0, 7.0) * floor(place));
  vec2 next = sin(vec2(3.0, 7.0) * (floor(place) + 1.0));
  vec2 dx = dFdx(at);
  vec2 dy = dFdy(at);
  vec4 a = textureGrad(scan, at + here, dx, dy);
  vec4 b = textureGrad(scan, at + next, dx, dy);
  return mix(a, b, smoothstep(0.2, 0.8, fract(place) - 0.1 * dot(a.rgb - b.rgb, vec3(1.0))));
}
float stoneAt(vec2 at) { return dot(untiled(uAsphalt, at).rgb, vec3(0.333)) / ASPHALT_MEAN; }
// How far the line of sight moves across the surface for each metre it goes in.
vec2 sightAcross(vec2 at) {
  vec3 up = normalize(vSurfaceNormal);
  vec3 sight = normalize(vSurfaceAt - cameraPosition);
  vec3 px = dFdx(vSurfaceAt);
  vec3 py = dFdy(vSurfaceAt);
  vec3 a = cross(py, up);
  vec3 b = cross(up, px);
  float size = dot(px, a);
  if (abs(size) < 1e-12) return vec2(0.0);
  sight /= size * max(-dot(sight, up), 0.06);
  return dFdx(at) * dot(a, sight) + dFdy(at) * dot(b, sight);
}
// How dark a groove is, seen into: its far wall while the sight is slanting,
// its floor from above. from is measured from the middle of the groove.
float groove(float from, float halfWidth, float depth, float across, float pixel) {
  float open = (1.0 - smoothstep(halfWidth - 0.5 * pixel, halfWidth + 0.5 * pixel, abs(from)))
    * min(1.0, 2.0 * halfWidth / pixel);
  float wall = (halfWidth - sign(across) * clamp(from, -halfWidth, halfWidth)) / max(abs(across), 1e-4);
  return open * (0.30 + 0.70 * min(1.0, wall / depth));
}
float jointLine(float at, float every, float halfWidth) {
  float width = max(fwidth(at), 1e-5);
  float off = abs(fract(at / every + 0.5) - 0.5) * every;
  float line = 1.0 - smoothstep(halfWidth - 0.5 * width, halfWidth + 0.5 * width, off);
  // Lines closer than the pixels are wide would beat against them, so only their share is left.
  return mix(line * min(1.0, 2.0 * halfWidth / width), 2.0 * halfWidth / every, smoothstep(0.35, 0.8, width / every));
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
// Whole stretches of road are laid at once, so this changes slowly.
// A road may have its own years and dirt, each with one added; 0 is for one that has none.
float tended(vec2 at) {
  return vKept.y > 0.0 ? 2.0 - vKept.y : clamp(uUpkeep + 0.7 * (valueNoise(at * 0.011 + 31.0) - 0.5), 0.0, 1.0);
}
float yearsPaved(vec2 at) {
  if (vKept.x > 0.0) return vKept.x - 1.0;
  float every = mix(45.0, 18.0, uUpkeep);
  return min(max(uNow - uDeveloped, 0.0), every) * mix(0.3, 1.0, smoothstep(0.2, 0.8, valueNoise(at * 0.006 + 5.0)));
}
float roadAge(vec2 at) { return clamp(yearsPaved(at) / 30.0, 0.0, 1.0); }
// Binder is black when laid; sun and tyres bare the paler stone.
vec3 asphaltTone(float old) { return mix(vec3(0.060, 0.059, 0.058), vec3(0.146, 0.140, 0.129), sqrt(old)); }
// The binder goes first over the stones, so an old surface is the more speckled.
vec3 laidStones(vec3 tone, vec2 at, float old) {
  // Stones lie closer in some hands' breadths than in others, which is what still shows from metres away.
  tone *= 1.0 + mix(0.20, 0.32, old) * (speck(at * 47.0) - 0.5) + mix(0.06, 0.14, old) * (speck(at * 19.0 + 8.0) - 0.5);
  tone *= mix(0.78, 1.22, speck(at * 95.0));
  tone = mix(tone, vec3(0.40, 0.375, 0.33), 0.55 * old * smoothstep(0.76, 0.90, fineNoise(at * 210.0)));
  return tone * (1.0 - 0.35 * smoothstep(0.76, 0.92, fineNoise(at * 180.0 + 40.0)));
}
// How far inside the cut round a dug place. The mark reaches CUT_ROOM_M beyond it, but not over an edge of the road.
const float CUT_ROOM_M = 0.07;
float cutInside(vec2 along, vec2 size, bool toRight, bool toLeft, float number) {
  // Nobody cuts quite square across a road.
  vec2 lean = (vec2(hash21(vec2(number, 2.0)), hash21(vec2(number, 3.0))) - 0.5) * 0.16;
  float begin = along.x - CUT_ROOM_M - (lean.x > 0.0 ? lean.x * along.y : -lean.x * (size.y - along.y));
  float end = size.x - along.x - CUT_ROOM_M - (lean.y > 0.0 ? lean.y * along.y : -lean.y * (size.y - along.y));
  float across = min(toRight ? 9.0 : along.y - CUT_ROOM_M, toLeft ? 9.0 : size.y - along.y - CUT_ROOM_M);
  float ends = min(begin, end);
  // The corners go first.
  const float ROUND_M = 0.10;
  float near = max(ROUND_M - abs(ends - across), 0.0);
  return min(ends, across) - near * near / (4.0 * ROUND_M);
}
// Where two cells of a broken surface meet.
float crackLine(vec2 p, float halfWidth) {
  float width = max(length(fwidth(p)), 1e-5);
  p += (vec2(valueNoise(p * 2.3), valueNoise(p * 2.3 + 19.0)) - 0.5) * 0.45
    + (vec2(valueNoise(p * 9.0 + 7.0), valueNoise(p * 9.0 + 31.0)) - 0.5) * 0.16
    + (vec2(valueNoise(p * 31.0 + 3.0), valueNoise(p * 31.0 + 47.0)) - 0.5) * 0.05;
  // Opens and closes along its length.
  halfWidth *= mix(0.25, 1.5, valueNoise(p * 5.0 + 90.0));
  vec2 cell = floor(p);
  float first = 9.0;
  float second = 9.0;
  for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
    vec2 c = cell + vec2(float(x), float(y));
    float far = length(c + 0.15 + 0.7 * vec2(texelFetch(uNoise, ivec2(c) & ${NOISE_PX - 1}, 0).r, texelFetch(uNoise, ivec2(c + 57.0) & ${NOISE_PX - 1}, 0).r) - p);
    if (far < first) { second = first; first = far; } else if (far < second) second = far;
  }
  float line = 1.0 - smoothstep(halfWidth - 0.5 * width, halfWidth + 0.5 * width, 0.5 * (second - first));
  return line * min(1.0, 2.0 * halfWidth / width);
}
// Growths and flakes covering about share of the ground: clear, ragged edges,
// from a hand's breadth down to a few millimetres.
float scattered(vec2 at, float perMetre, float share) {
  vec2 p = at * perMetre * 0.22;
  float width = max(length(fwidth(p)), 1e-4);
  share = clamp(share, 0.0, 0.98);
  // Layered noise lies close around a half; this is where that much lies above.
  float level = 0.5 + 0.075 * log((1.0 - share) / max(share, 1e-3));
  float edge = 0.018 + 0.10 * min(width, 1.0);
  return mix(smoothstep(level - edge, level + edge, layeredNoise(p)), share, smoothstep(0.5, 2.0, width));
}
// Round things must be measured from their own middle: from far away, the
// slightest turn of the normal carries the pattern across metres.
vec2 wallPlane(vec3 at, vec3 normal) {
  vec2 along = normalize(vec2(-normal.y, normal.x) + 1e-5);
  return vec2(dot(at.xy, along), at.z);
}
`;

// A new pole keeps the cement skin of its mould. Rain takes that skin off over
// decades and leaves the brown sand under it, so an old one is another material.
const POLE_GLSL = /* glsl */ `
float bareSand() { return smoothstep(10.0, 38.0, yearsStanding(vOrigin.xy, 1.0)); }
vec2 onPole(vec3 from) { return vec2(atan(from.y, from.x) * length(from.xy), from.z); }
// The model's picture is of such an old pole, with its metal parts drawn below.
#define SAND_MEAN vec3(0.1696, 0.1574, 0.1505)
bool isShaft() { return vMapUv.x < 0.662 && vMapUv.y < 0.835; }
float sandAt(vec2 off) {
  // Metres to the picture: once round is 0.64 of its width, two metres 0.59 of its height.
  return dot(texture2D(map, vMapUv + off * vec2(0.64, -0.294)).rgb / SAND_MEAN, vec3(1.0 / 3.0));
}
float poleRelief(vec2 at, vec2 off, float bare) {
  at += off;
  float skin = 0.0007 * fineNoise(at * 38.0) + 0.00022 * fineNoise(at * 170.0);
  float sand = 0.0008 * min(sandAt(off), 2.0) + 0.0003 * fineNoise(at * 290.0);
  return mix(skin, sand, bare);
}
`;

/** Runs once the normal is known, for surfaces whose unevenness catches the light. */
const RELIEFS: Partial<Record<keyof typeof SURFACES, string>> = {
  lids: /* glsl */ `
    if (lidShare > 0.0) {
      vec3 ax = dFdx(vSurfaceAt), ay = dFdy(vSurfaceAt);
      vec2 ux = dFdx(vSurfaceUv), uy = dFdy(vSurfaceUv);
      float turns = ux.x * uy.y - ux.y * uy.x;
      vec3 lengthwise = (ax * uy.y - ay * ux.y) * sign(turns);
      vec3 across = (ay * ux.x - ax * uy.x) * sign(turns);
      vec3 sloped = normalize(lengthwise + vec3(1e-9)) * lidRelief.x + normalize(across + vec3(1e-9)) * lidRelief.y;
      normal = normalize(normal * max(lidRelief.z, 0.2) + mat3(viewMatrix) * sloped * 1.3 * min(1.0, lidShare * 2.0));
      roughnessFactor = mix(roughnessFactor, 0.58, lidShare);
      metalnessFactor = mix(metalnessFactor, 0.25, lidShare);
    }
  `,
  house: HOUSE_RELIEF,
  pole: /* glsl */ `
    float bare = bareSand();
    vec3 from = vSurfaceAt - vOrigin;
    vec2 at = onPole(from);
    if (isShaft()) {
      const float STEP_M = 0.0015;
      float here = poleRelief(at, vec2(0.0), bare);
      vec2 slope = vec2(poleRelief(at, vec2(STEP_M, 0.0), bare), poleRelief(at, vec2(0.0, STEP_M), bare)) - here;
      vec3 around = normalize(vec3(-from.y, from.x, 0.0));
      normal = normalize(normal - mat3(viewMatrix) * (around * slope.x + vec3(0.0, 0.0, slope.y)) / STEP_M);
      roughnessFactor = mix(0.78, 1.0, bare);
    } else roughnessFactor = 0.5;
  `
};

// Written by the colour of what lies on the road, and read by its relief.
const LIDS_GLSL = /* glsl */ `
  uniform sampler2D uLids;
  uniform sampler2D uLidReliefs;
  vec3 lidRelief = vec3(0.0, 0.0, 1.0);
  float lidShare = 0.0;
  // One cell of the sheet that tools/road_lids.py makes, laid about a point.
  vec4 sheetAt(float cell, vec2 from, float side, float turn, vec2 dx, vec2 dy) {
    mat2 spin = mat2(cos(turn), -sin(turn), sin(turn), cos(turn));
    vec2 on = spin * from / side + 0.5;
    if (on.x <= 0.0 || on.y <= 0.0 || on.x >= 1.0 || on.y >= 1.0) return vec4(0.0);
    vec2 at = (vec2(mod(cell, 4.0), 3.0 - floor(cell / 4.0)) + on) * 0.25;
    vec2 gx = spin * dx / side * 0.25, gy = spin * dy / side * 0.25;
    vec3 relief = textureGrad(uLidReliefs, at, gx, gy).xyz * 2.0 - 1.0;
    lidRelief = vec3(relief.xy * spin, relief.z);
    return textureGrad(uLids, at, gx, gy);
  }
`;

const GLAZE = /* glsl */ `
    float old = smoothstep(8.0, 45.0, yearsStanding(vOrigin.xy, 7.0));
    float grime = layeredNoise((vSurfaceAt.xy + vSurfaceAt.z) * 9.0);
    // Rain never washes the undersides.
    grime = clamp(grime * 0.7 + 0.25 * max(-vSurfaceNormal.z, 0.0), 0.0, 1.0);
    vec3 glaze = mix(vec3(0.66, 0.65, 0.60), vec3(0.34, 0.325, 0.29), mix(0.15, 0.65, old) * grime);
`;

// Zinc dulls unevenly, and rust starts from the old cut edges.
const ZINC = /* glsl */ `
    float old = smoothstep(10.0, 45.0, yearsStanding(vOrigin.xy, 7.0));
    vec3 at = vSurfaceAt * vec3(1.0, 1.0, 0.6);
    float cloud = layeredNoise(at.xy * 5.0 + at.z * 4.0);
    float spot = layeredNoise(at.xy * 19.0 + at.z * 17.0 + 40.0);
    diffuseColor.rgb = mix(vec3(0.40, 0.415, 0.42), vec3(0.235, 0.24, 0.235), old) * mix(0.82, 1.12, cloud);
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.17, 0.085, 0.042),
      old * 0.75 * smoothstep(0.60, 0.78, spot * 0.65 + cloud * 0.35));
  `;

// What lies on the asphalt. vMark is length, width, kind and share, strength.
const TRACE = /* glsl */ `
    vec2 at = vSurfaceAt.xy;
    vec2 size = vMark.xy;
    // Seen edge on, a pixel can be read from just outside the mark.
    vec2 along = clamp(vSurfaceUv, vec2(0.0), size);
    vec2 alongX = dFdx(vSurfaceUv), alongY = dFdy(vSurfaceUv);
    float kind = floor(vMark.z + 0.001);
    float share = fract(vMark.z + 0.001);
    float strength = vMark.w;
    float old = roadAge(at);
    float grain = fineNoise(at * 90.0);
    vec3 tone = asphaltTone(old);
    float cover = 0.0;
    vec2 inside = min(along, size - along);
`;

const SURFACES = {
  // Each has lain there for its own time, in the sun and under the dust of the road.
  slope: /* glsl */ `
    vec2 own = floor(vOrigin.xy * 40.0);
    float lain = clamp(0.15 + 0.75 * hash21(floor(vOrigin.xy / 5.0) + 7.0) + 0.5 * (hash21(own) - 0.5), 0.0, 1.0);
    vec3 tone = diffuseColor.rgb;
    float light = dot(tone, vec3(0.30, 0.59, 0.11));
    tone = mix(tone, vec3(light) * 1.15 + 0.035, 0.45 * lain) * mix(0.82, 1.18, hash21(own + 3.0));
    float dust = smoothstep(0.35, 0.75, layeredNoise(vSurfaceAt.xy * 4.0) + 0.25 * lain) * (0.75 + 0.25 * fineNoise(vSurfaceAt.xy * 120.0));
    tone = mix(tone, vec3(0.205, 0.180, 0.145), 0.24 * lain * dust);
    tone *= mix(0.80, 1.12, layeredNoise(vSurfaceAt.xy * 1.7 + 30.0));
    diffuseColor.rgb = tone;
  `,
  house: HOUSE_SURFACE,
  asphalt: /* glsl */ `
    vec2 at = vSurfaceAt.xy;
    float old = roadAge(at);
    float stone = dot(diffuseColor.rgb, vec3(0.333)) / ASPHALT_MEAN;
    // One mix was laid in one day: even from afar, all its contrast in the stones.
    vec3 tone = asphaltTone(old) * mix(1.0, stone, mix(0.7, 1.1, old));
    tone = laidStones(tone * mix(0.965, 1.035, layeredNoise(at * 0.16)), at, old);
    float cracked = smoothstep(0.35, 1.0, old);
    float split = crackLine(at * 0.42 + 3.0, 0.0009) * smoothstep(0.50, 0.62, layeredNoise(at * 0.21 + 90.0));
    float broken = crackLine(at * 5.5, 0.014) * smoothstep(0.62, 0.74, layeredNoise(at * 0.33 + 140.0));
    diffuseColor.rgb = tone * (1.0 - cracked * min(1.0, 0.6 * split + 0.42 * broken));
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
    float bare = bareSand();
    float seed = dot(vOrigin.xy, vec2(0.71, 0.53));
    vec3 from = vSurfaceAt - vOrigin;
    float round = atan(from.y, from.x) / 6.2832;
    round = fract(round + 1.0);
    vec3 tone = mix(vec3(0.352, 0.345, 0.325), mix(vec3(0.290, 0.274, 0.252), vec3(0.286, 0.243, 0.182), byPlace(vOrigin.xy, 3.0)), bare);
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
    // Splashed mud and shoes at the foot.
    float foot = exp(-max(from.z, 0.0) * 1.9);
    tone *= 1.0 - mix(0.18, 0.5, old) * foot * mix(0.5, 1.0, mottle);
    vec2 at = onPole(from);
    tone *= 1.0 + mix(0.14, 0.24, bare) * (layeredNoise(at * 13.0) - 0.5);
    tone *= mix(vec3(mix(0.93, 1.07, fineNoise(at * 290.0))), mix(vec3(1.0), diffuseColor.rgb / SAND_MEAN, 0.6), bare);
    if (isShaft()) diffuseColor.rgb = tone;
  `,
  galvanized: ZINC,
  // Square steel tube: open at the ends, with a row of holes for whatever is bolted to it.
  arm: /* glsl */ `
    ${ZINC}
    vec3 cut = abs(vLocal);
    float grain = max(length(fwidth(vLocal)), 1e-4);
    if (cut.x > 0.8495 && max(cut.y, cut.z) < 0.0399) {
      diffuseColor.rgb *= mix(1.0, 0.10, smoothstep(0.0, grain, 0.0365 - max(cut.y, cut.z)));
    } else {
      bool beside = cut.z > cut.y;
      vec2 from = vec2(mod(vLocal.x + 0.05, 0.1) - 0.05, beside ? vLocal.y : vLocal.z);
      bool drilled = beside ? cut.x < 0.82 : mod(floor((vLocal.x + 0.05) / 0.1), 3.0) == 0.0;
      float apart = length(from);
      float hole = drilled ? 1.0 - smoothstep(0.009 - grain * 0.5, 0.009 + grain * 0.5, apart) : 0.0;
      // What washes out of a hole stains the face below it.
      float run = drilled && beside && from.y < 0.0 ? old * exp(-pow(from.x / 0.007, 2.0)) * exp(from.y * 40.0) : 0.0;
      diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.17, 0.095, 0.05), 0.5 * run);
      // Too far off to tell, a hole only darkens the row.
      diffuseColor.rgb *= 1.0 - 0.88 * hole * min(1.0, 0.018 / grain);
    }
  `,
  porcelain: /* glsl */ `
    ${GLAZE}
    diffuseColor.rgb = glaze;
  `,
  // A line insulator wears a black cover down to where the wire is tied.
  capped_porcelain: /* glsl */ `
    ${GLAZE}
    diffuseColor.rgb = mix(glaze, vec3(0.030, 0.031, 0.033), step(-0.045, vLocal.y));
  `,
  // Painted steel boxes and tanks: streaks from the lid, rust where paint fails.
  painted: /* glsl */ `
    float old = smoothstep(8.0, 45.0, yearsStanding(vOrigin.xy, 5.0));
    vec2 face = wallPlane(vSurfaceAt - vOrigin, vSurfaceNormal);
    float streak = layeredNoise(vec2(face.x * 14.0, face.y * 0.9) + vOrigin.xy);
    float spot = layeredNoise(face * 23.0 + vOrigin.yx);
    diffuseColor.rgb *= mix(1.0, mix(0.99, 0.74, smoothstep(0.42, 0.72, streak)), 0.35 + 0.65 * old)
      * mix(1.0, 0.86, old);
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.16, 0.075, 0.035),
      old * 0.7 * smoothstep(0.66, 0.80, spot * 0.6 + streak * 0.4));
  `,
  // Printed boards: sun takes the red first, rain leaves runs from the top edge.
  sign: /* glsl */ `
    float old = smoothstep(2.0, 40.0, yearsStanding(vOrigin.xy, 9.0));
    vec2 face = wallPlane(vSurfaceAt - vOrigin, vSurfaceNormal);
    float streak = layeredNoise(vec2(face.x * 17.0, face.y * 0.8) + vOrigin.xy);
    float cloud = layeredNoise(face * 3.0 + vOrigin.yx);
    vec3 pale = mix(vec3(dot(diffuseColor.rgb, vec3(0.333))), vec3(0.55, 0.55, 0.52), 0.35);
    diffuseColor.rgb = mix(diffuseColor.rgb, pale, old * vec3(0.55, 0.38, 0.30));
    diffuseColor.rgb *= mix(vec3(0.86, 0.86, 0.845), vec3(0.80, 0.785, 0.74), old) * mix(0.90, 1.05, cloud)
      * mix(1.0, 0.72, smoothstep(0.50, 0.78, streak) * (0.25 + 0.75 * old));
  `,
  paving: /* glsl */ `
    // Walkways are paved with a coarser, more open mix than the road.
    float old = roadAge(vSurfaceAt.xy + 900.0);
    vec3 tone = mix(vec3(0.095, 0.092, 0.086), vec3(0.235, 0.218, 0.186), sqrt(old));
    tone = laidStones(tone * mix(1.0, stoneAt(vSurfaceAt.xy * 0.8 + 13.0), 0.9), vSurfaceAt.xy + 7.0, old);
    tone *= mix(0.965, 1.035, layeredNoise(vSurfaceAt.xy * 0.4 + 53.0));
    tone *= 1.0 - 0.5 * smoothstep(0.45, 1.0, old) * crackLine(vSurfaceAt.xy * 0.5 + 60.0, 0.0009) * smoothstep(0.50, 0.62, layeredNoise(vSurfaceAt.xy * 0.24 + 20.0));
    diffuseColor.rgb = tone;
  `,
  // Where the road was opened and closed again.
  dug: /* glsl */ `
    ${TRACE}
    if (kind >= KIND_REFILLED) {
      float pixel = max(length(fwidth(along)), 1e-4);
      float number = floor(share * 997.0);
      // Trowelled by hand up to a cut, or a little over it.
      float in_m = min(inside.x, inside.y) - 0.012 - 0.030 * layeredNoise(at * 9.0 + number) - 0.006 * fineNoise(at * 70.0);
      float laid = smoothstep(-0.5 * pixel, 0.5 * pixel, in_m);
      float joint = 1.0 - smoothstep(0.002, 0.004 + pixel, abs(in_m));
      if (kind == KIND_MORTARED || share > 0.6) {
        vec3 dry = mix(vec3(0.215, 0.208, 0.192), vec3(0.330, 0.322, 0.300), strength);
        tone = dry * (1.0 + 0.40 * (layeredNoise(at * 5.0 + number) - 0.5) + 0.16 * (grain - 0.5));
        tone *= 1.0 - 0.25 * smoothstep(0.55, 0.75, layeredNoise(at * 2.3 + number + 20.0));
        tone *= 1.0 - 0.5 * crackLine(at * 2.4 + number, 0.004) * step(0.4, 1.0 - strength);
      } else {
        float own = old * (1.0 - 0.8 * strength);
        tone = laidStones(asphaltTone(own), at, own) * (1.0 + 0.4 * (layeredNoise(at * 3.0 + number) - 0.5));
      }
      tone = mix(tone, vec3(0.055, 0.050, 0.043), 0.6 * joint);
      cover = max(laid, 0.6 * joint);
    } else {
      if (share > old * mix(1.1, 0.7, tended(at))) discard;
      float pixel = max(length(fwidth(along)), 1e-4);
      float number = floor(share * 997.0);
      bool toRight = kind == KIND_DUG_TO_RIGHT || kind == KIND_DUG_ACROSS;
      bool toLeft = kind == KIND_DUG_TO_LEFT || kind == KIND_DUG_ACROSS;
      float in_m = cutInside(along, size, toRight, toLeft, number);
      // A saw keeps to its line; a spade does not, and the edge crumbles for years after either.
      float loose = mix(0.35, 1.0, smoothstep(0.35, 0.75, hash21(vec2(number, 1.0))));
      in_m += loose * (0.24 * (layeredNoise(at * 1.4 + number) - 0.5) + 0.12 * (layeredNoise(at * 6.0) - 0.5))
        + 0.010 * (fineNoise(at * 60.0) - 0.5);
      float laid = smoothstep(-0.5 * pixel, 0.5 * pixel, in_m);
      float own = old * (1.0 - 0.65 * strength * strength);
      float fresh = 1.0 - own;
      tone = laidStones(asphaltTone(own) * mix(1.0, stoneAt(at + 5.0), mix(0.7, 1.1, own)), at, own);
      // The roller and the rake leave lengthwise bands, and more binder lies along the edge.
      tone *= 1.0 + 0.55 * (layeredNoise(along * vec2(0.22, 1.5) + number) - 0.5) + 0.35 * (layeredNoise(at * 0.9 + number) - 0.5);
      tone *= 1.0 - 0.30 * fresh * exp(-max(in_m, 0.0) * 11.0) * smoothstep(0.35, 0.65, layeredNoise(at * 2.2 + 30.0));
      tone *= 1.0 - 0.45 * old * crackLine(at * 0.6 + share * 40.0, 0.0016) * step(0.5, 1.0 - strength);
      // Binder bled a little over the old surface.
      float bled = 0.55 * fresh * exp(min(in_m, 0.0) * 38.0) * smoothstep(0.42, 0.62, layeredNoise(at * 3.1 + 70.0));
      tone = mix(vec3(0.050, 0.048, 0.045), tone, laid);
      cover = max(laid, bled);
      // The joint opens in some lengths, is full of grit in others, and has lost pieces here and there.
      float open = smoothstep(0.40, 0.58, layeredNoise(at * 1.7 + 60.0));
      float half_m = 0.0012 + 0.0045 * open + 0.016 * smoothstep(0.62, 0.72, layeredNoise(at * 8.0 + number));
      float joint = (1.0 - smoothstep(half_m - 0.5 * pixel, half_m + 0.5 * pixel, abs(in_m))) * min(1.0, 2.0 * half_m / pixel);
      vec3 filling = mix(vec3(0.120, 0.106, 0.084), vec3(0.028, 0.026, 0.024), open);
      // Some joints were sealed with a band of tar.
      float sealed = step(0.975, hash21(vec2(number, 4.0))) * (1.0 - smoothstep(0.022, 0.028 + pixel, abs(in_m) + 0.02 * layeredNoise(at * 9.0)));
      joint *= mix(0.45, 0.85, open);
      tone = mix(tone, filling, joint);
      tone = mix(tone, vec3(0.035, 0.034, 0.033), 0.70 * sealed);
      // Who filled it for the time being sprayed on whose it is.
      if (strength > 0.4 && min(size.x, size.y) > 0.6 && (size.x < 6.0 || size.y < 1.4) && hash21(vec2(number, 9.0)) < 0.09) {
        float pick = hash21(vec2(number, 10.0));
        float letter = pick < 0.56 ? 10.0 : pick < 0.84 ? 11.0 : pick < 0.95 ? 12.0 : 13.0;
        vec2 from = along - vec2(mix(0.45, max(0.45, min(size.x, 6.0) - 0.45), hash21(vec2(number, 11.0))), 0.5 * size.y);
        if (hash21(vec2(number, 12.0)) < 0.25 && size.x > 1.3 && from.x > 0.17) from.x -= 0.34;
        float turn = 3.1416 * floor(2.0 * hash21(vec2(number, 13.0))) + 0.5 * (hash21(vec2(number, 14.0)) - 0.5);
        float sprayed = sheetAt(letter, from, 0.34, turn, alongX, alongY).a;
        sprayed *= smoothstep(0.20, 0.55, fineNoise(at * 75.0) + 0.5 * strength) * mix(0.30, 0.90, hash21(vec2(number, 15.0))) * smoothstep(0.15, 0.45, layeredNoise(at * 6.0 + 4.0) + 0.3 * strength);
        tone = mix(tone, vec3(0.56, 0.56, 0.53), sprayed * laid);
      }
      cover = max(cover, max(joint, 0.85 * sealed));
    }
    diffuseColor = vec4(tone, cover);
  `,
  // What wheels, water and brooms leave along it.
  along: /* glsl */ `
    ${TRACE}
    if (kind == KIND_DRIVEN || kind == KIND_DRIVEN_ACROSS) {
      bool goesOn = kind == KIND_DRIVEN;
      float side = abs(along.y - 0.5 * size.y);
      float wheel = 1.0 - smoothstep(0.13, 0.36, abs(side - 0.74));
      float oil = 1.0 - smoothstep(0.05, 0.30, side);
      float broken = crackLine(vec2(along.x * 6.5, along.y * 7.5), 0.015)
        * smoothstep(0.62, 0.74, layeredNoise(at * 0.27 + 300.0)) * smoothstep(0.5, 1.0, old);
      tone = vec3(0.045, 0.043, 0.041);
      // Roads crack along their wheels; a junction would show the cracks of every way through it.
      float used = goesOn ? mix(0.5, 1.0, strength) : strength;
      cover = used * (0.24 * wheel + 0.07 * oil) * mix(0.45, 1.25, layeredNoise(at * 0.35 + 210.0)) + (goesOn ? 0.45 * broken * max(wheel, 0.15) : 0.0);
    } else if (kind == KIND_RIGHT_EDGE || kind == KIND_LEFT_EDGE) {
      float out_m = kind == KIND_RIGHT_EDGE ? along.y : size.y - along.y;
      float unswept = mix(1.0, 0.4, tended(at));
      tone = vec3(0.185, 0.165, 0.130);
      cover = 0.22 * unswept * exp(-out_m * 9.0) * mix(0.5, 1.0, grain);
    } else if (kind == KIND_RIGHT_GUTTER || kind == KIND_LEFT_GUTTER) {
      float foot_m = kind == KIND_RIGHT_GUTTER ? along.y : size.y - along.y;
      float unswept = mix(1.0, 0.35, tended(at));
      float pixel = max(fwidth(foot_m), 1e-5);
      float lip_m = size.y - OVER_GUTTER_M;
      // Soil comes to rest along the foot, more in some lengths than in others.
      float reach_m = unswept * mix(0.045, 0.15, smoothstep(0.35, 0.72, layeredNoise(at * 0.8 + 40.0)));
      float bank = 1.0 - smoothstep(-0.030, 0.030, foot_m - reach_m + 0.030 * (fineNoise(at * 260.0) - 0.5) + 0.09 * (layeredNoise(at * 5.0) - 0.5));
      tone = mix(vec3(0.150, 0.128, 0.093), vec3(0.262, 0.226, 0.168), fineNoise(at * 170.0)) * mix(0.8, 1.15, grain);
      tone *= 1.0 - 0.45 * exp(-foot_m * 160.0);
      cover = max(0.85 * bank, 0.34 * unswept * exp(-foot_m * 6.0));
      // The paving was rolled up to the gutter and a little over it.
      float edge_m = lip_m - 0.004 - 0.020 * layeredNoise(at * 2.1 + 70.0) * layeredNoise(at * 0.5 + 9.0) - 0.008 * fineNoise(at * 45.0);
      float over = smoothstep(edge_m - 0.5 * pixel, edge_m + 0.5 * pixel, foot_m) * (1.0 - step(lip_m, foot_m));
      tone = mix(tone, laidStones(asphaltTone(old) * mix(1.0, stoneAt(at), mix(0.7, 1.1, old)), at, old), over);
      cover = max(cover, over);
      float towards = sightAcross(along).y * (kind == KIND_RIGHT_GUTTER ? 1.0 : -1.0);
      float seam = groove(foot_m - edge_m, mix(0.0025, 0.0065, smoothstep(0.25, 0.75, layeredNoise(at * 3.3 + 20.0))), 0.012, towards, pixel);
      // Grit has filled it here and there.
      seam *= mix(0.60, 0.96, smoothstep(0.32, 0.46, layeredNoise(at * 1.6 + 120.0)));
      tone = mix(tone, vec3(0.030, 0.025, 0.020), seam);
      cover = max(cover, seam);
    } else {
      float out_m = kind == KIND_RIGHT_VERGE ? along.y : size.y - along.y;
      float soil = exp(-out_m * 40.0) * mix(0.6, 1.0, fineNoise(at * 45.0));
      tone = mix(vec3(0.075, 0.060, 0.038), vec3(0.150, 0.125, 0.085), fineNoise(at * 110.0));
      cover = 0.6 * soil;
    }
    diffuseColor = vec4(tone, cover);
  `,
  lids: /* glsl */ `
    ${TRACE}
    if (kind == KIND_DRAIN) {
      // The mark reaches as far as the silt; the lid is in its middle.
      float beside_m = abs(along.x - 0.5 * size.x);
      float silt = exp(-max(beside_m - 0.25, 0.0) * 6.0) * step(0.5, strength) * mix(0.6, 1.0, fineNoise(at * 60.0));
      if (beside_m > 0.25) {
        tone = mix(vec3(0.060, 0.047, 0.031), vec3(0.150, 0.122, 0.085), fineNoise(at * 100.0));
        cover = 0.30 * silt;
      } else {
      along.x -= 0.5 * size.x - 0.25;
      size.x = 0.5;
      inside = min(along, size - along);
      float edge = max(length(fwidth(along)), 1e-4);
      float in_m = min(inside.x, inside.y);
      vec3 concrete = mix(vec3(0.262, 0.243, 0.204), vec3(0.36, 0.35, 0.32), 0.6 * hash21(vec2(floor(strength * 997.0), 2.0)))
        * mix(0.80, 1.08, layeredNoise(at * 5.0)) * mix(0.90, 1.10, grain);
      bool grating = strength > 0.45;
      float frame = 1.0 - smoothstep(0.004, 0.004 + edge, abs(in_m - 0.012));
      vec2 held = along - vec2(0.045, 0.045);
      vec2 room = size - 0.09;
      float within = step(0.0, held.x) * step(0.0, held.y) * step(held.x, room.x) * step(held.y, room.y);
      // Bars run along the gutter; a concrete lid has a few wide slots instead.
      float open = grating
        ? step(0.26, fract(held.x / 0.033)) * step(0.06, fract(held.y / 0.105))
        : step(0.62, fract(held.x / 0.072)) * step(0.055, held.y) * step(held.y, room.y - 0.055);
      open = mix(open, grating ? 0.68 : 0.30, smoothstep(0.010, 0.030, edge)) * within;
      vec3 bar = grating ? mix(vec3(0.27, 0.26, 0.245), vec3(0.16, 0.085, 0.045), 0.75 * smoothstep(0.42, 0.70, layeredNoise(at * 8.0))) : concrete;
      tone = mix(concrete, mix(bar, vec3(0.014, 0.013, 0.011), open), within);
      tone = mix(tone, vec3(0.03), 0.8 * frame * min(1.0, 0.008 / edge));
      cover = 1.0;
      }
    } else {
      vec2 from = along - 0.5 * size;
      float pick = hash21(vec2(floor(strength * 4093.0), 5.0));
      float turned = hash21(vec2(floor(strength * 4093.0), 6.0));
      bool hole = kind == KIND_MANHOLE;
      float cell, side;
      float turn = 6.2832 * turned;
      float square = 3.1416 * step(0.5, turned) + 0.10 * (turned - 0.5);
      if (hole) {
        if (pick < 0.50) { cell = 0.0; side = 0.80; }
        else if (pick < 0.79) { cell = 1.0; side = 0.70; }
        else if (pick < 0.86) { cell = 2.0; side = 1.11; }
        else if (pick < 0.94) { cell = 3.0; side = 0.67; }
        else { cell = 4.0; side = 0.69; turn = square; }
      } else if (share > 0.75) {
        if (pick < 0.24) { cell = 8.0; side = 0.10; turn = 1.5708 * floor(4.0 * turned) + 0.2 * fract(turned * 40.0) - 0.1; }
        else if (pick < 0.27) { cell = 9.0; side = 0.10; turn = square - 1.5708; }
        else if (pick < 0.45) { cell = 14.0; side = 0.062; }
        else discard;
      } else if (pick < 0.34) { cell = 5.0; side = 0.33; }
      else if (pick < 0.58) { cell = 6.0; side = 0.34; turn = square; }
      else { cell = 7.0; side = 0.13; }
      vec4 lid = sheetAt(cell, from, side, turn, alongX, alongY);
      vec3 worn = lid.rgb * (cell < 8.0 ? 1.20 : 0.92);
      // The pictures were taken of lids that had lost their paint to the same light.
      if (cell == 3.0 || cell == 4.0) worn *= mix(vec3(1.0), vec3(1.55, 1.20, 0.55), smoothstep(0.02, 0.12, lid.r - lid.b));
      if (cell == 6.0 || cell == 7.0) worn = mix(worn, vec3(dot(worn, vec3(0.33)) * 1.9 + 0.02), 0.25 + 0.55 * turned);
      worn *= mix(0.78, 1.18, hash21(vec2(floor(strength * 4093.0), 8.0))) * mix(0.84, 1.12, layeredNoise(at * 7.0));
      float dust = smoothstep(0.38, 0.72, layeredNoise(at * 5.0 + 11.0)) * mix(0.5, 1.0, grain);
      worn = mix(worn, vec3(0.135, 0.118, 0.094), (cell < 8.0 ? 0.34 : 0.45) * dust);
      if (cell == 8.0 || cell == 9.0) worn = mix(worn, vec3(dot(worn, vec3(0.33))) * vec3(1.0, 0.97, 0.88), 0.15 + 0.45 * turned);
      if (cell == 8.0 || cell == 9.0) lid.a *= smoothstep(0.24, 0.32, fineNoise(at * 55.0) + 0.35 * layeredNoise(at * 20.0));
      lidShare = lid.a * (cell < 8.0 || cell == 14.0 ? 1.0 : 0.4);
      // Round a few the asphalt was cut when the frame was last lifted.
      float r = length(from) + 0.030 * (layeredNoise(at * 5.0 + 21.0) - 0.5) + 0.008 * (fineNoise(at * 60.0) - 0.5);
      float edge = max(length(alongX), 1e-4);
      float relaid = hole && cell < 2.0 ? step(0.86, hash21(vec2(floor(strength * 4093.0), 9.0))) * (1.0 - smoothstep(0.52, 0.52 + edge, r)) : 0.0;
      vec3 collar = asphaltTone(old * (1.0 - strength)) * mix(0.84, 1.16, grain);
      collar = mix(collar, vec3(0.04), 0.6 * (1.0 - smoothstep(0.008, 0.008 + edge, abs(r - 0.512))));
      tone = mix(collar, worn, lid.a);
      cover = max(lid.a, relaid);
    }
    diffuseColor = vec4(tone, cover);
  `,
  // Kerb blocks laid end to end. uv0 runs along the road and down the profile in
  // metres, so a joint crosses every face in line. The gutter beside them is one
  // with the block, or was poured in place and has hardly a joint.
  precast: /* glsl */ `
    vec2 at = vSurfaceUv;
    bool fitted = vLaidTo.z > 0.0;
    float from_m = fitted ? vLaidFrom.x : floor(at.x / 0.6) * 0.6;
    float to_m = fitted ? vLaidFrom.y : from_m + 0.6;
    float count = max(1.0, floor((to_m - from_m) / 0.6 + 0.5));
    float long_m = max(to_m - from_m, 1e-4) / count;
    // The piece round a corner comes before the first block or after the last.
    float one = at.x < from_m ? -1.0 : at.x > to_m ? count : min(floor((at.x - from_m) / long_m), count - 1.0);
    vec2 begins = fitted ? vLaidFrom.zw : vSurfaceAt.xy;
    vec2 ends = fitted ? vLaidTo.xy : begins;
    // Asked of the middle of the block, or half a block would be of another age.
    vec2 middle = mix(begins, ends, clamp((one + 0.5) / count, 0.0, 1.0));
    float before_m = at.x - (one < 0.0 ? from_m : from_m + one * long_m);
    float after_m = one >= count ? before_m : one < 0.0 ? before_m : before_m - long_m;
    bool nearsNext = abs(after_m) < abs(before_m);
    float from = nearsNext ? after_m : before_m;
    vec2 beyond = mix(begins, ends, clamp((one + (nearsNext || one < 0.0 ? 1.5 : -0.5)) / count, 0.0, 1.0));
    vec3 piece = kerbPiece(middle);
    float lot = piece.x;
    bool apron = fitted && at.y > vFoot;
    bool poured = apron && piece.z > 0.5;
    if (poured && kerbPiece(beyond) == piece && mod(one + (nearsNext ? 1.0 : 0.0), 17.0) != 9.0) from = 1.0;

    float stood = clamp((vKept.x > 0.0 ? vKept.x - 1.0 : max(uNow - uDeveloped, 0.0)) / 40.0, 0.0, 1.0) * piece.y;
    float self = poured ? 0.5 : hash21(floor(middle * 8.0) + 3.0);
    if (!poured && hash21(floor(middle * 8.0) + 8.0) > 0.985) stood *= 0.2;
    float dirty = stood * mix(1.0, 0.45, tended(vSurfaceAt.xy)) * mix(0.75, 1.1, self) * mix(0.8, 1.2, lot);
    float joint_m = abs(from);
    float joint = groove(from, mix(0.0025, 0.0065, layeredNoise(at * vec2(3.0, 9.0) + 15.0)), 0.02, sightAcross(at).x, max(fwidth(at.x), 1e-5));
    if (fitted && piece.z > 0.5)
      joint = max(joint, 0.8 * groove(at.y - vFoot, mix(0.001, 0.005, layeredNoise(at * 7.0 + 40.0)), 0.01, sightAcross(at).y, max(fwidth(at.y), 1e-5)));
    bool upright = abs(vSurfaceNormal.z) < 0.6;
    // Some mixes go brown with age and others grey.
    vec3 aged = mix(vec3(0.285, 0.252, 0.198), vec3(0.232, 0.227, 0.210), step(0.55, fract(lot * 7.3))) * mix(0.88, 1.16, fract(lot * 3.7));
    vec3 tone = mix(vec3(0.455, 0.450, 0.430), aged, smoothstep(0.0, 0.85, stood));
    if (poured) tone *= mix(1.0, 1.18, fract(lot * 11.0));
    tone *= mix(0.90, 1.08, self) * mix(0.78, 1.16, layeredNoise(at * 3.2 + self * 50.0)) * mix(0.88, 1.10, layeredNoise(at * 19.0)) * (1.0 - 0.14 * exp(-joint_m * 28.0)) * mix(0.95, 1.05, fineNoise(at * 85.0)) * mix(0.88, 1.12, fineNoise(at * 420.0));
    tone *= 1.0 - 0.35 * stood * smoothstep(0.80, 0.92, fineNoise(at * 240.0 + 9.0));
    float stones = smoothstep(0.55, 1.45, stoneAt(at * 0.8));
    // Rain and tyres take the skin of the mortar, and the gravel is left standing.
    float bare = smoothstep(0.30, 0.85, stood) * (poured ? smoothstep(0.25, 0.65, fract(lot * 5.1)) : apron ? 0.35 : 0.2);
    tone *= mix(vec3(1.0), mix(vec3(0.50, 0.49, 0.47), vec3(1.42, 1.38, 1.30), stones), bare);
    if (fitted && !apron) {
      // Wheels break the edge off some of them, a hand's breadth at a time.
      float worn = smoothstep(0.35, 0.9, stood) * smoothstep(0.35, 0.8, fract(lot * 13.0));
      worn *= smoothstep(0.55, 0.9, hash21(floor(middle * 8.0) + 23.0));
      float reach = worn * 0.075 * smoothstep(0.50, 0.75, layeredNoise(vec2(at.x * 3.4, 3.0 + self * 40.0)));
      float off = abs(at.y - vLaidTo.z) + 0.030 * (layeredNoise(at * 22.0) - 0.5);
      float edge = max(fwidth(at.y), 0.003);
      float broken = step(0.002, reach) * (1.0 - smoothstep(reach - edge, reach + edge, off));
      tone = mix(tone, vec3(0.37, 0.355, 0.32) * mix(0.55, 1.25, stones), 0.85 * broken);
      tone *= 1.0 - 0.35 * step(0.002, reach) * exp(-abs(off - reach) * 260.0);
    }
    // Moss lives in the pores: a brown cast near the damp joints, never a patch.
    float moss = dirty * mix(0.10, 0.45, exp(-joint_m * 14.0)) * mix(0.5, 1.2, fineNoise(at * 60.0));
    tone = mix(tone, vec3(0.150, 0.118, 0.066), 0.55 * moss);
    if (upright) tone *= 1.0 - 0.18 * dirty;
    diffuseColor.rgb = mix(tone, vec3(0.016, 0.014, 0.012), joint);
  `,
  // Paint goes first where the stone below stands proud, and breaks off in flakes.
  marking: /* glsl */ `
    vec2 at = vSurfaceAt.xy;
    float painted = clamp((vKept.x > 0.0 ? vKept.x - 1.0 : max(uNow - uDeveloped, 0.0)) / 6.0, 0.0, 1.0) * mix(1.0, 0.35, tended(at));
    // Mostly whole; a few lengths are worn down to the tops of the stones.
    float gone = painted * (0.03 + 0.42 * smoothstep(0.55, 0.75, layeredNoise(at * 0.16 + 200.0)));
    // Wheels take it off first. Each junction was last painted in its own year.
    float since = smoothstep(0.22, 0.78, valueNoise(at * 0.021 + 400.0)) * smoothstep(0.0, 0.5, painted);
    float wheel = vDriven < 0.5 ? 0.0 : 1.0 - smoothstep(0.12, 0.46, abs(vDriven - 1.0 - 0.74));
    gone = max(gone, since * (0.22 * step(0.5, vDriven) + 0.62 * wheel) * mix(0.55, 1.35, layeredNoise(at * 2.5)));
    float off = mix(scattered(at, 330.0, gone), gone, 0.25);
    vec3 paint = diffuseColor.rgb * mix(vec3(0.66), vec3(0.58, 0.57, 0.54), painted) * mix(0.96, 1.03, fineNoise(at * 60.0));
    diffuseColor.rgb = mix(paint, asphaltTone(roadAge(at)) * mix(0.8, 1.2, fineNoise(at * 90.0)), 0.92 * off);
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
    vec3 green = mix(vec3(0.075, 0.102, 0.040), vec3(0.128, 0.148, 0.062), patchy);
    vec3 straw = vec3(0.270, 0.210, 0.105);
    vec3 soil = vec3(0.115, 0.090, 0.062);
    vec3 cover = mix(green, straw, 0.50 * smoothstep(0.36, 0.78, field * 0.7 + tuft * 0.3));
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

/** Each is drawn with a shader of its own: in one for all, the translation takes as long as they all multiplied. */
export const TRACES = ["dug", "along", "lids"] as const;
export type Trace = (typeof TRACES)[number];

// In the order of the road's WearKind.
const WEAR_KINDS: ReadonlyArray<readonly [name: string, trace: Trace]> = [
  ["DUG", "dug"], ["DRIVEN", "along"], ["DRIVEN_ACROSS", "along"], ["RIGHT_EDGE", "along"], ["LEFT_EDGE", "along"],
  ["RIGHT_GUTTER", "along"], ["LEFT_GUTTER", "along"], ["RIGHT_VERGE", "along"], ["LEFT_VERGE", "along"],
  ["DRAIN", "lids"], ["MANHOLE", "lids"], ["LID", "lids"],
  ["DUG_TO_RIGHT", "dug"], ["DUG_TO_LEFT", "dug"], ["DUG_ACROSS", "dug"], ["REFILLED", "dug"], ["MORTARED", "dug"]
];
const WEAR_KINDS_GLSL = WEAR_KINDS.map(([name], index) => `#define KIND_${name} ${index}.0`).join("\n");

export const traceOf = (kind: number): Trace => WEAR_KINDS[Math.floor(kind + 0.001)][1];
// Average of the asphalt picture, so that the colour is decided here and the
// picture only gives the stones.
const ASPHALT_MEAN = "0.0615";

export type Surface = keyof typeof SURFACES;

const ROAD_SURFACES: ReadonlySet<Surface> = new Set<Surface>(["asphalt", "marking", "precast", "paving", "concrete", ...TRACES]);

/** Gives a flat colour the unevenness of the real thing, placed by where it stands in the world. */
export function weathered<T extends THREE.MeshStandardMaterial>(material: T, surface: Surface): T {
  const marks = (TRACES as readonly string[]).includes(surface);
  const paint = surface === "marking";
  const house = surface === "house";
  const kerb = surface === "precast";
  const road = ROAD_SURFACES.has(surface);
  const hasUv = marks || surface === "block" || surface === "precast" || surface === "wire_mesh";
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, conditions, house ? houseUniforms : {});
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", `#include <common>
        varying vec3 vSurfaceAt;
        varying vec3 vSurfaceNormal;
        varying vec2 vSurfaceUv;
        varying vec3 vOrigin;
        varying vec3 vLocal;
        varying vec2 vKept;
        ${road ? "attribute vec2 kept;" : ""}
        ${hasUv ? "attribute vec2 uv0;" : ""}
        ${kerb ? "attribute vec4 laidFrom; attribute vec4 laidTo; flat varying vec4 vLaidFrom; flat varying vec4 vLaidTo; varying float vFoot;" : ""}
        ${marks ? "attribute vec4 mark; varying vec4 vMark;" : ""}
        ${paint ? "attribute float driven; varying float vDriven;" : ""}
        ${house ? "attribute vec4 paint; attribute vec4 made; attribute vec4 laid; varying vec4 vPaint; varying vec4 vMade; varying vec3 vLaid;" : ""}`)
      .replace("#include <begin_vertex>", `#include <begin_vertex>
        mat4 surfaceFrame = modelMatrix;
        #ifdef USE_INSTANCING
          surfaceFrame = modelMatrix * instanceMatrix;
        #endif
        #ifdef USE_BATCHING
          surfaceFrame = modelMatrix * batchingMatrix;
        #endif
        vSurfaceAt = (surfaceFrame * vec4(position, 1.0)).xyz;
        vSurfaceNormal = normalize(mat3(surfaceFrame) * normal);
        vOrigin = surfaceFrame[3].xyz;
        vLocal = position;
        vKept = ${road ? "kept" : "vec2(0.0)"};
        ${paint ? "vDriven = driven;" : ""}
        ${marks ? "vMark = mark;" : ""}
        ${kerb ? "vLaidFrom = laidFrom; vLaidTo = laidTo; vFoot = laidTo.w;" : ""}
        ${house ? "vPaint = paint; vMade = made * 255.0; vLaid = vec3(laid.xy * 32.767, laid.z * 327.67);" : ""}
        vSurfaceUv = ${hasUv ? "uv0" : "vec2(0.0)"};`)
      // Seen from behind, a sheet would be offset into its own shadow and show stripes.
      .replace("#include <shadowmap_vertex>", `${house ? "if (dot(transformedNormal, mvPosition.xyz) > 0.0) transformedNormal = -transformedNormal;" : ""}
        #include <shadowmap_vertex>`);
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>
        varying vec3 vSurfaceAt;
        varying vec3 vSurfaceNormal;
        varying vec2 vSurfaceUv;
        varying vec3 vOrigin;
        varying vec3 vLocal;
        varying vec2 vKept;
        uniform float uDeveloped;
        uniform float uNow;
        uniform float uUpkeep;
        uniform float uGreen;
        ${marks ? "varying vec4 vMark;" : ""}
        ${paint ? "varying float vDriven;" : ""}
        ${kerb ? "flat varying vec4 vLaidFrom; flat varying vec4 vLaidTo; varying float vFoot;" : ""}
        ${WEAR_KINDS_GLSL}
        #define ASPHALT_MEAN ${ASPHALT_MEAN}
        #define OVER_GUTTER_M 0.02
        uniform sampler2D uAsphalt;
        ${SURFACE_GLSL}
        ${surface === "dug" || surface === "lids" ? LIDS_GLSL : ""}`)
      .replace("#include <map_pars_fragment>", `#include <map_pars_fragment>
        ${surface === "pole" ? POLE_GLSL : ""}
        ${house ? HOUSE_PARS : ""}`)
      .replace("#include <color_fragment>", `#include <color_fragment>
        { ${SURFACES[surface]} }`);
    const relief = RELIEFS[surface];
    if (relief !== undefined) {
      shader.fragmentShader = shader.fragmentShader.replace("#include <normal_fragment_maps>",
        `#include <normal_fragment_maps>\n{ ${relief} }`);
    }
    if (surface === "asphalt") {
      for (const chunk of ["map_fragment", "normal_fragment_maps", "roughnessmap_fragment", "lights_physical_fragment"] as const) {
        shader.fragmentShader = shader.fragmentShader.replace(`#include <${chunk}>`,
          THREE.ShaderChunk[chunk].replace(/texture2D\(/g, "untiled("));
      }
    }
  };
  material.customProgramCacheKey = () => `weathered:${surface}`;
  return material;
}

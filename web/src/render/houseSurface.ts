import * as THREE from "three";
import { GRAINS, MOST_LEAN, MOST_SHADE, PATTERNS, grainLayer, housePictures, patternLayer, type GrainName, type PatternName } from "./housePatterns";

/** Surfaces the shader tells apart, by the names of the house generator's materials. */
export const HOUSE_KINDS = [
  "plain", "mortar", "siding plain", "siding lines", "siding tile", "siding brick", "siding stone", "siding wood",
  "siding panel", "facing brick", "facing square", "boards", "tin", "ribs", "seam", "deck", "slate", "tile", "metal",
  "concrete", "block", "asphalt", "soil earth", "soil gravel", "tiles", "panel", "door", "car", "car glass", "tyre",
  "iron", "mirror", "headlamp", "paintline", "lamp", "glass dark", "glass clear", "glass frosted", "screen", "lace",
  "sheet", "plastic", "ceramic", "tarp", "stucco", "slabs", "kawara", "stone", "net", "bag", "cloth", "soil tilled"
] as const;

/** What has no colour of its own in the generator, or a paint it does not name. */
export function houseKind(name: string): number {
  const exact = (HOUSE_KINDS as readonly string[]).indexOf(name);
  if (exact >= 0) return exact;
  const family = name.split(" ")[0];
  return Math.max(0, HOUSE_KINDS.findIndex((kind) => kind === family || kind.startsWith(`${family} `)));
}

type Colour = [r: number, g: number, b: number];

/** What a surface is made of. Colours are linear, sizes in metres. */
interface Made {
  pattern?: PatternName;
  grain?: GrainName;
  /** Where the size of the picture is not that of the thing. */
  grainM?: [width: number, height: number];
  /** The grain runs up instead of along. */
  upright?: boolean;
  /** How much of the shade and of the relief of each picture comes through. */
  patternShade?: number;
  grainShade?: number;
  grainLean?: number;
  /** The first course begins this far up. */
  fromM?: number;
  /** The darkest and the lightest piece. */
  spread?: [number, number];
  /** Instead of the paint. */
  own?: Colour;
  /** Under the mask of the pictures: a colour, or a share of the paint. */
  second?: Colour | number;
  /** How much of it shows, and how much more when all is grimy. */
  secondBy?: [number, number];
  /** Boards meet at a sealed joint as often as this. */
  sealedM?: number;
  rough?: number;
  roughSecond?: number;
  roughGrimy?: number;
  metal?: number;
  wash?: "wall" | "roof" | "none";
  /** The black film on what is never painted: upright, and level. */
  film?: [number, number];
  grime?: [times: number, plus: number];
  /** Nails this far apart rust as well as the edge; 0 is for a sheet without. */
  rustM?: number;
  /** Seen square on, and at a slant. */
  cover?: [number, number];
  /** Only the second colour is there. */
  open?: boolean;
  growth?: { colour: Colour; share: number };
  /** Laid by the ground it is part of. */
  ground?: boolean;
}

const JOINT = 0.45;
const SIDING = { second: JOINT, sealedM: 3.03, rough: 0.62, grain: "cast" } satisfies Made;
const GLASS = { own: [0.010, 0.012, 0.013], rough: 0.06 } satisfies Made;
const BRIGHT = { own: [0.60, 0.63, 0.65], rough: 0.08, metal: 0.7 } satisfies Made;
const ASPHALT: Colour = [0.140, 0.135, 0.126];
// Thin sheets are never quite flat, which shows when they shine.
const SHEET = { grain: "soft", grainM: [4.5, 4.5], grainShade: 0, grainLean: 0.06 } satisfies Made;

const MADE: Partial<Record<(typeof HOUSE_KINDS)[number], Made>> = {
  "mortar": { grain: "mortar", rough: 0.93 },
  "stucco": { grain: "lumps", second: JOINT, secondBy: [0.3, 0.35], rough: 0.93 },
  "stone": { grain: "hewn", rough: 0.88 },
  "siding plain": { ...SIDING, pattern: "lap", spread: [1, 1] },
  "siding lines": { ...SIDING, pattern: "lines" },
  "siding tile": { ...SIDING, pattern: "small tiles", spread: [0.88, 1.08] },
  "siding brick": { ...SIDING, pattern: "bricks", spread: [0.74, 1.15] },
  "siding stone": { ...SIDING, pattern: "stacked stone", spread: [0.5, 1.5] },
  "siding wood": { ...SIDING, pattern: "planks", spread: [0.78, 1.18], grain: "wood", grainShade: 0.62 },
  "siding panel": { ...SIDING, pattern: "panels", spread: [0.98, 1.02] },
  "facing brick": { pattern: "facing bricks", grain: "fine", spread: [0.7, 1.25], second: [0.366, 0.337, 0.287], rough: 0.4, roughSecond: 0.85 },
  "facing square": { pattern: "facing squares", grain: "fine", spread: [0.86, 1.1], second: [0.366, 0.337, 0.287], rough: 0.4, roughSecond: 0.85 },
  "boards": { pattern: "boards", grain: "wood", spread: [0.7, 1.25], second: 0.25, rough: 0.9 },
  "tin": { ...SHEET, rough: 0.45, roughGrimy: 0.3, metal: 0.2, rustM: 0 },
  "ribs": { pattern: "ribs", rough: 0.45, roughGrimy: 0.3, metal: 0.2, rustM: 0.12 },
  "seam": { ...SHEET, rough: 0.45, roughGrimy: 0.3, metal: 0.2, wash: "roof", grime: [0.7, 0], rustM: 0 },
  "metal": { ...SHEET, rough: 0.38, roughGrimy: 0.25, metal: 0.35, grime: [0.8, 0] },
  "deck": { rough: 0.8, wash: "none" },
  "slate": { pattern: "slates", grain: "fine", spread: [0.82, 1.15], second: 0.15, rough: 0.8, wash: "roof" },
  "tile": { pattern: "roof tiles", grain: "fine", spread: [0.82, 1.15], second: 0.15, rough: 0.65, wash: "roof" },
  // Each piece has its shape, so only its skin is drawn.
  "slabs": { grain: "fine", rough: 0.8, wash: "roof" },
  "kawara": { grain: "fine", rough: 0.6, wash: "roof" },
  "concrete": { grain: "concrete", rough: 0.9, film: [0.7, 0.35], grime: [1, 0.15] },
  "block": { pattern: "blocks", fromM: 0.07, grain: "porous", spread: [0.72, 0.98], second: JOINT, secondBy: [0.76, 0], rough: 0.95, film: [1, 1], grime: [1, 0.25] },
  "asphalt": { grain: "stones", own: ASPHALT, second: [0.40, 0.375, 0.33], rough: 0.92, ground: true },
  "paintline": { grain: "flakes", own: [0.60, 0.59, 0.54], second: ASPHALT, rough: 0.8, ground: true },
  "soil earth": { grain: "earth", own: [0.202, 0.173, 0.126], second: [0.30, 0.29, 0.26], rough: 0.97, growth: { colour: [0.146, 0.149, 0.080], share: 0.75 }, ground: true },
  "soil gravel": { grain: "gravel", own: [0.285, 0.278, 0.262], rough: 0.95, growth: { colour: [0.085, 0.098, 0.044], share: 0.6 }, ground: true },
  "soil tilled": { grain: "tilled", own: [0.102, 0.070, 0.042], rough: 0.97, ground: true },
  // What is swept into the joints stays there.
  "tiles": { pattern: "floor tiles", grain: "fine", spread: [0.88, 1.05], second: JOINT },
  "panel": { pattern: "cells", second: [0.093, 0.104, 0.124], rough: 0.12 },
  "door": { grain: "wood", upright: true, rough: 0.45 },
  "car": { rough: 0.28, metal: 0.25 },
  "car glass": GLASS,
  "glass dark": GLASS,
  "tyre": { rough: 0.85 },
  "iron": { pattern: "bars", own: [0.16, 0.144, 0.125], second: [0.042, 0.038, 0.036], metal: 0.4 },
  "mirror": BRIGHT,
  "headlamp": BRIGHT,
  "glass clear": { own: [0.020, 0.026, 0.026], cover: [0.50, 0.95], rough: 0.04 },
  "glass frosted": { own: [0.34, 0.39, 0.37], cover: [0.82, 0.82], rough: 0.35 },
  "screen": { own: [0.020, 0.021, 0.022], cover: [0.52, 0.52], rough: 0.8 },
  "lace": { pattern: "folds", rough: 0.9, wash: "none" },
  "sheet": { cover: [0.62, 0.62], rough: 0.25 },
  "net": { pattern: "net", second: 1, open: true, rough: 0.7 },
  // Folded film, with what is inside as a darker cloud.
  "bag": { grain: "soft", cover: [0.88, 0.88], rough: 0.28 },
  "cloth": { grain: "soft", grainM: [1, 4.5], grainShade: 0, grainLean: 0.5, rough: 0.95 },
  "plastic": { rough: 0.45 },
  "ceramic": { rough: 0.2 },
  "tarp": { grain: "soft", grainM: [2.25, 6], grainShade: 0, grainLean: 0.35, rough: 0.42 }
};

/** As on a screen, for the kinds that are not painted. */
export const OWN_TONES: ReadonlyArray<Colour | null> = HOUSE_KINDS.map((kind) => {
  const own = (MADE[kind] as Made | undefined)?.own;
  if (own === undefined) return null;
  const hex = new THREE.Color(...own).getHex();
  return [hex >> 16, (hex >> 8) & 255, hex & 255];
});

const ROWS = 11;

/** The table as the shader reads it, a line for every kind. */
export function houseKindTable(): Float32Array<ArrayBuffer> {
  const WASHES = { none: 0, wall: 1, roof: 2 };
  return new Float32Array(HOUSE_KINDS.flatMap((kind): number[] => {
    const made: Made = MADE[kind] ?? {};
    const piece = made.pattern === undefined ? { width: 1, height: 1, rows: 1, shift: 0 } : PATTERNS[made.pattern];
    const skin = GRAINS[made.grain ?? "flat"];
    const [grainWide, grainHigh] = made.grainM ?? [skin.width, skin.height];
    const { second = 0, secondBy = [1, 0], spread = [1, 1], rough = 0.6, film = [0, 0], grime = [1, 0], cover = [1, 1] } = made;
    return [
      made.pattern === undefined ? -1 : patternLayer(made.pattern), grainLayer(made.grain ?? "flat"), piece.rows, made.fromM ?? 0,
      piece.width, piece.height / piece.rows, piece.shift, made.sealedM ?? 0,
      grainWide, grainHigh, made.upright ? 1 : 0, made.ground ? 1 : 0,
      ...(made.own ?? [0, 0, 0]), made.own === undefined ? 0 : 1,
      ...(typeof second === "number" ? [0, 0, 0, second] : [...second, 0]),
      ...secondBy, ...spread,
      rough, made.roughSecond ?? rough, made.roughGrimy ?? 0, made.metal ?? 0,
      made.patternShade ?? 1, made.grainShade ?? 1, made.grainLean ?? 1, made.rustM ?? -1,
      ...film, WASHES[made.wash ?? (cover[0] < 1 || made.open ? "none" : "wall")], made.open ? 1 : 0,
      ...grime, ...cover,
      ...(made.growth?.colour ?? [0, 0, 0]), made.growth?.share ?? 0

    ];
  }));
}

const table = new THREE.DataTexture(houseKindTable(), ROWS, HOUSE_KINDS.length, THREE.RGBAFormat, THREE.FloatType);
table.needsUpdate = true;

export const houseUniforms = { ...housePictures, uHouseKinds: { value: table } };

/** Every branch and every sum here is one more thing the browser makes ready before it shows a house for the first time. */
export const HOUSE_PARS = /* glsl */ `
varying vec4 vPaint;
varying vec4 vMade;
varying vec3 vLaid;
uniform float uPixelM;
uniform highp sampler2D uHouseKinds;
uniform mediump sampler2DArray uPatterns;
uniform mediump sampler2DArray uGrains;
// How the skin of a surface leans in the world.
vec3 houseSlope = vec3(0.0);
float houseRough = 0.6;
float houseMetal = 0.0;
float houseDirt = 0.0;
vec3 fromScreen(vec3 c) { return c * (c * (c * 0.305306011 + 0.682171111) + 0.012522878); }
vec2 leanOf(vec4 picture) { return (picture.zw * 2.0 - 1.0) * ${MOST_LEAN.toFixed(1)}; }
// Water from the upper edge: every trail has its own length and thins out below.
float trails(float along, float fall, float width, float reach) {
  float x = along / width;
  x += valueNoise(vec2(x, fall) * 0.4) * 0.8;
  float far = max(pow(smoothstep(0.3, 0.75, layeredNoise(vec2(x, fall * 0.35))), 1.6) * reach, 1e-3);
  return (1.0 - smoothstep(0.05 * far, far, fall)) * mix(0.3, 1.0, smoothstep(0.25, 0.65, valueNoise(vec2(x * 0.6, 7.0))));
}
vec3 housed(vec3 tone, vec2 at, vec3 p, float grime, float film) {
  float fall = vMade.y > 254.5 ? 9.0 : vMade.y * 0.01;
  float above = vMade.z * 0.02;
  float rough = layeredNoise(at * 3.5);
  float pores = mix(0.75, 1.12, fineNoise(at * 75.0));
  // Where no rain runs down, dust stays, evenly.
  float soot = 0.55 * (0.5 * trails(at.x, fall, 0.03, 2.2) + 0.5 * trails(at.x, fall, 0.13, 1.5)) + (vMade.y > 254.5 ? 0.06 : 0.0);
  float splash = 0.55 * (1.0 - smoothstep(0.2, 0.62, above + 0.35 * rough));
  float north = mix(0.12, 1.0, smoothstep(-0.1, 0.8, vSurfaceNormal.y));
  // Algae climb from the damp foot, and hang on where water runs down from a top.
  float damp = max(1.0 - smoothstep(0.15, 1.3, above + 0.7 * rough), 0.45 * (1.0 - smoothstep(0.0, 0.5, fall + 0.4 * rough)));
  float algae = north * damp * smoothstep(0.30, 0.62, layeredNoise(at * 9.0 + 11.0));
  houseDirt = min((soot + splash + algae) * pores * grime, 1.0);
  tone *= mix(vec3(1.0), vec3(0.159, 0.144, 0.117), min(soot * pores * grime, 0.95));
  tone *= mix(vec3(1.0), vec3(0.254, 0.188, 0.122), min(splash * pores * grime, 0.95));
  tone *= mix(vec3(1.0), vec3(0.212, 0.254, 0.133), min(algae * pores * grime, 0.95));
  float crust = 0.6 * trails(at.x, fall, 0.25, 1.6) + 0.3 * trails(at.x, fall, 0.05, 1.3) + 0.22 * (1.0 - smoothstep(0.0, 0.28, fall))
    + 0.6 * (1.0 - smoothstep(0.12, 0.5, above + 0.3 * rough)) + 0.12;
  return tone * mix(vec3(1.0), vec3(0.100, 0.089, 0.072), min(crust * film * pores * grime, 0.9));
}
// Rust starts from the lower edge of a sheet and from the nails, never in the middle of it.
vec3 rusted(vec3 tone, vec2 at, float grime, float nails) {
  float old = clamp(1.4 * grime - 0.25, 0.0, 1.0);
  float pixel = max(fwidth(at.x), 0.4 * fwidth(vLaid.z));
  if (old <= 0.0 || vLaid.z > 2.5) return tone;
  float fall = vMade.y > 254.5 ? 9.0 : vMade.y * 0.01;
  float reach = 0.012 + 0.2 * old * smoothstep(0.35, 0.75, layeredNoise(vec2(at.x * 1.3, 0.0)));
  float dense = 1.0 - smoothstep(0.0, reach, vLaid.z);
  dense *= dense;
  float pits = smoothstep(0.3, 0.7, layeredNoise(vec2(at.x * 95.0, vLaid.z * 38.0)));
  // Pits smaller than a pixel would flicker.
  float rust = mix(smoothstep(-0.04, 0.16, dense - pits), dense, smoothstep(0.003, 0.009, pixel));
  if (nails > 0.0) {
    float row = at.x / nails;
    float own = hash21(vec2(floor(row), 5.0));
    float far = own * own * 0.9 * old + 0.05;
    float half_ = mix(0.07, 0.16, clamp(fall / (far + 0.02), 0.0, 1.0));
    float trail = (1.0 - smoothstep(0.0, half_, abs(fract(row) - 0.5))) * (1.0 - smoothstep(0.0, far, fall));
    rust = max(rust, trail * mix(0.3, 0.95, smoothstep(0.25, 0.6, layeredNoise(vec2(at.x * 60.0, fall * 6.0)))));
  }
  tone *= mix(vec3(1.0), vec3(0.376, 0.262, 0.174), 0.45 * old * dense);
  houseDirt = max(houseDirt, rust);
  return mix(tone, mix(vec3(0.087, 0.042, 0.025), vec3(0.028, 0.018, 0.012), layeredNoise(at * 45.0)), 0.9 * rust);
}
vec3 roofed(vec3 tone, vec2 at, float grime) {
  float strong = max(tone.r, max(tone.g, tone.b));
  // Coloured paint stays coloured, where black coating goes grey.
  float kept = smoothstep(0.35, 0.75, (strong - min(tone.r, min(tone.g, tone.b))) / max(strong, 1e-4));
  float bleached = min(1.0, grime + 0.12) * 0.62 * mix(1.0, 0.45, kept);
  tone = mix(tone, mix(vec3(dot(tone, vec3(0.333))), vec3(0.254, 0.262, 0.274), 0.6), bleached);
  float north = mix(0.15, 1.0, smoothstep(-0.35, 0.2, vSurfaceNormal.y));
  houseDirt = bleached;
  // Further down more water has passed, and it dries last.
  float fall = vMade.y > 254.5 ? 0.0 : vMade.y * 0.01;
  float grown = north * smoothstep(0.48, 0.74, layeredNoise(at * 6.0 + 5.0) + 0.22 * smoothstep(0.3, 2.5, fall)) * mix(0.25, 1.0, fineNoise(at * 38.0));
  return mix(tone, vec3(0.078, 0.084, 0.045), min(0.6 * grown * grime, 0.6));
}
`;

export const HOUSE_SURFACE = /* glsl */ `
  int kind = int(vMade.x + 0.5);
  #define MADE(part) texelFetch(uHouseKinds, ivec2(part, kind), 0)
  vec4 parts = MADE(0);
  vec4 piece = MADE(1);
  vec4 skin = MADE(2);
  vec4 own = MADE(3);
  vec4 second = MADE(4);
  vec4 shares = MADE(5);
  vec4 shine = MADE(6);
  vec4 through = MADE(7);
  vec4 washing = MADE(8);
  vec4 amounts = MADE(9);
  vec4 growth = MADE(10);
  vec3 p = vSurfaceAt;
  vec3 n = normalize(vSurfaceNormal);
  bool level = abs(n.z) > 0.985;
  vec3 across = level ? vec3(1.0, 0.0, 0.0) : normalize(vec3(-n.y, n.x, 0.0));
  vec2 at = vLaid.x > -32.7 ? vLaid.xy : vec2(dot(p, across), dot(p, cross(n, across)));
  // Round a curve the way across turns, and what is counted along it from afar would jump.
  if (kind == ${houseKind("car")}) at = p.xy + 0.7 * p.z;
  if (skin.w > 0.5) at = p.xy;
  #ifdef HOUSE_FINE
    // Pieces of a roof, which alone are large here, go grain by grain: a pattern lies below them.
    float left = vMade.w < 150.0 ? 1.0 : 1.0 - smoothstep(30.0, PIECES_M, length(cameraPosition - p));
    if (left < 1.0 && left <= fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))))) discard;
  #endif
  vec3 paint = fromScreen(vPaint.rgb);
  float grime = clamp(vPaint.a * amounts.x + amounts.y, 0.0, 1.0);
  vec2 dx = dFdx(at);
  vec2 dy = dFdy(at);
  vec2 lean = vec2(0.0);
  float under = 0.0;
  vec3 tone = own.a > 0.5 ? own.rgb : paint;
  if (parts.x >= 0.0) {
    vec2 on = at - vec2(0.0, parts.w);
    float course = floor(on.y / piece.y);
    on.x += piece.z * piece.x * mod(course, 2.0);
    vec2 size = vec2(piece.x, piece.y * parts.z);
    // From one course to the next the place jumps, but not the size of a pixel.
    vec4 form = textureGrad(uPatterns, vec3(on / size, parts.x), dx / size, dy / size);
    vec2 wide = (abs(dx) + abs(dy)) / piece.xy;
    float lot = mix(hash21(vec2(floor(on.x / piece.x), course)), 0.5, smoothstep(0.4, 1.2, max(wide.x, wide.y)));
    tone *= mix(shares.z, shares.w, lot) * mix(1.0, form.r * ${MOST_SHADE.toFixed(1)}, through.x);
    under = form.g;
    lean = leanOf(form);
  }
  bool upright = skin.z > 0.5;
  vec4 grain = textureGrad(uGrains, vec3((upright ? at.yx : at) / skin.xy, parts.y),
    (upright ? dx.yx : dx) / skin.xy, (upright ? dy.yx : dy) / skin.xy);
  tone *= mix(1.0, grain.r * ${MOST_SHADE.toFixed(1)}, through.y);
  lean += through.z * (upright ? leanOf(grain).yx : leanOf(grain));
  under = max(under, grain.g);
  tone = mix(tone, second.rgb + paint * second.a, under * (shares.x + shares.y * grime));
  if (piece.w > 0.0) tone = mix(tone, paint * 0.72, jointLine(at.x + 1.1, piece.w, 0.005));
  if (growth.a > 0.0) {
    // Weeds and moss come through wherever nobody walks, in the hollows first.
    float grown = smoothstep(0.38, 0.72, layeredNoise(p.xy * 0.7 + 60.0)) * (1.0 - smoothstep(0.42, 0.58, grain.r));
    tone = mix(tone, growth.rgb, growth.a * grown);
  }
  houseRough = mix(shine.x, shine.y, under) + shine.z * grime;
  houseMetal = shine.w * (1.0 - 3.3 * shine.z * grime);
  if (kind == ${houseKind("deck")}) {
    // Sheets a metre wide, sealed over each other. Dust is washed against the seams, and each
    // time a hollow dries the edge of the water leaves its own.
    float seam = fract(at.y);
    float hollow = valueNoise(at * 0.33) * 0.7 + valueNoise(at * 0.9 + 4.0) * 0.3;
    vec3 rings = 1.0 - smoothstep(0.0, 0.008, abs(hollow - vec3(0.62, 0.655, 0.69)));
    float beside = (1.0 - smoothstep(0.0, 0.16, seam)) * smoothstep(0.3, 0.7, layeredNoise(at * 5.0));
    houseDirt = min(0.35 * beside + 0.25 * smoothstep(0.62, 0.66, hollow) + 0.3 * (rings.x + rings.y + rings.z), 0.85) * (0.35 + 0.5 * grime);
    tone = mix(tone * mix(0.96, 1.03, hash21(vec2(floor(at.y), 3.0))), vec3(0.114, 0.100, 0.076), houseDirt);
    tone *= 1.0 - 0.5 * jointLine(at.y, 1.0, 0.006);
  }
  if (washing.z > 1.5) tone = roofed(tone, at, grime);
  else if (washing.z > 0.5 && grime > 0.0) tone = housed(tone, at, p, grime, level ? washing.y : washing.x);
  if (through.w >= 0.0) tone = rusted(tone, at, grime, through.w);
  float slant = pow(1.0 - abs(dot(n, normalize(cameraPosition - p))), 4.0);
  float cover = washing.w > 0.5 ? under : mix(amounts.z, amounts.w, slant);
  if (cover == 1.0) {
    houseRough *= mix(0.9, 1.1, fineNoise(at * 85.0));
    houseRough = clamp(houseRough + houseDirt * (0.95 - houseRough), 0.04, 1.0);
  }
  houseSlope = lean.x * across + lean.y * cross(n, across);
  diffuseColor = vec4(tone, cover);
`;

export const HOUSE_RELIEF = /* glsl */ `
  roughnessFactor = houseRough;
  metalnessFactor = houseMetal;
  // Unevenness finer than a pixel would only sparkle.
  float near = 1.0 - smoothstep(6.0, 22.0, length(vViewPosition));
  if (near > 0.0) normal = normalize(normal - near * (viewMatrix * vec4(houseSlope, 0.0)).xyz);
`;

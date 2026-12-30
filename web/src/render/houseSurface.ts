/** Surfaces the shader tells apart, by the names of the house generator's materials. */
export const HOUSE_KINDS = [
  "plain", "mortar", "siding plain", "siding lines", "siding tile", "siding brick", "siding stone", "siding wood",
  "siding panel", "facing brick", "facing square", "boards", "tin", "ribs", "seam", "deck", "slate", "tile", "metal",
  "concrete", "block", "asphalt", "soil earth", "soil gravel", "tiles", "panel", "door", "car", "car glass", "tyre",
  "iron", "mirror", "headlamp", "paintline", "lamp", "glass dark", "glass clear", "glass frosted", "screen", "lace",
  "sheet", "plastic", "ceramic", "tarp", "stucco", "slabs", "kawara", "stone"
] as const;

/** What has no colour of its own in the generator, or a paint it does not name. */
export function houseKind(name: string): number {
  const exact = (HOUSE_KINDS as readonly string[]).indexOf(name);
  if (exact >= 0) return exact;
  const family = name.split(" ")[0];
  return Math.max(0, HOUSE_KINDS.findIndex((kind) => kind === family || kind.startsWith(`${family} `)));
}

const DEFINES = HOUSE_KINDS.map((name, index) => `#define ${defined(name)} ${index}`).join("\n");

function defined(name: string): string {
  return `HOUSE_${name.toUpperCase().replace(/ /g, "_")}`;
}

/** Patterns are laid out in metres as in the generator's street/materials.py. */
export const HOUSE_PARS = /* glsl */ `
${DEFINES}
varying vec4 vPaint;
varying vec3 vMade;
float houseRelief = 0.0;
float houseRough = 0.6;
float houseMetal = 0.0;
float houseDirt = 0.0;
vec3 fromScreen(vec3 c) { return c * (c * (c * 0.305306011 + 0.682171111) + 0.012522878); }
// Between 0 and 1 for each piece of a bond, and where the joints run.
vec2 bond(vec2 at, vec2 piece, float gap, float shift) {
  at.x += shift * piece.x * mod(floor(at.y / piece.y), 2.0);
  vec2 cell = floor(at / piece);
  vec2 wide = fwidth(at) / piece;
  float own = mix(hash21(cell), 0.5, smoothstep(0.4, 1.2, max(wide.x, wide.y)));
  return vec2(own, max(jointLine(at.x, piece.x, gap * 0.5), jointLine(at.y, piece.y, gap * 0.5)));
}
// Crushed stones side by side, none lying level: how light each is, how far it
// is to the gap, and how high here.
vec3 crushed(vec2 p) {
  float width = max(length(dFdx(p)), length(dFdy(p)));
  vec2 cell = floor(p);
  float nearest = 9.0;
  float second = 9.0;
  float own = 0.5;
  float rise = 0.0;
  for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
    vec2 other = cell + vec2(x, y);
    float light = hash21(other + 3.0);
    vec2 to = other + vec2(hash21(other + 17.0), hash21(other + 41.0)) - p;
    float far = max(abs(to.x * 0.8 + to.y * (light - 0.5)), abs(to.y)) + 0.35 * length(to);
    if (far < nearest) { second = nearest; nearest = far; own = light; rise = dot(to, vec2(hash21(other + 71.0), hash21(other + 97.0)) - 0.5); }
    else second = min(second, far);
  }
  return mix(vec3(own, smoothstep(0.0, 0.6, second - nearest), rise), vec3(0.5, 0.55, 0.0), smoothstep(0.25, 0.9, width));
}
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
  float soot = 0.55 * (0.5 * trails(at.x, fall, 0.03, 2.2) + 0.5 * trails(at.x, fall, 0.13, 1.5))
    + 0.16 * smoothstep(0.35, 0.7, layeredNoise(at * vec2(0.8, 0.4)));
  float splash = 0.55 * (1.0 - smoothstep(0.2, 0.62, above + 0.35 * rough));
  float north = mix(0.12, 1.0, smoothstep(-0.1, 0.8, vSurfaceNormal.y));
  float algae = north * mix(1.0, 0.25, smoothstep(0.6, 3.2, above + 1.6 * rough)) * smoothstep(0.42, 0.72, layeredNoise(at * 0.9 + 11.0));
  houseDirt = min((soot + splash + algae) * pores * grime, 1.0);
  tone *= mix(vec3(1.0), vec3(0.159, 0.144, 0.117), min(soot * pores * grime, 0.95));
  tone *= mix(vec3(1.0), vec3(0.254, 0.188, 0.122), min(splash * pores * grime, 0.95));
  tone *= mix(vec3(1.0), vec3(0.212, 0.254, 0.133), min(algae * pores * grime, 0.95));
  float crust = 0.6 * trails(at.x, fall, 0.25, 1.6) + 0.3 * trails(at.x, fall, 0.05, 1.3) + 0.22 * (1.0 - smoothstep(0.0, 0.28, fall))
    + 0.6 * (1.0 - smoothstep(0.12, 0.5, above + 0.3 * rough)) + 0.42 * smoothstep(0.3, 0.72, layeredNoise(at * 1.3 + 3.0));
  return tone * mix(vec3(1.0), vec3(0.100, 0.089, 0.072), min(crust * film * pores * grime, 0.9));
}
vec3 roofed(vec3 tone, vec2 at, float grime) {
  float strong = max(tone.r, max(tone.g, tone.b));
  // Coloured paint stays coloured, where black coating goes grey.
  float kept = smoothstep(0.35, 0.75, (strong - min(tone.r, min(tone.g, tone.b))) / max(strong, 1e-4));
  float bleached = min(1.0, grime + 0.12) * (0.45 + 0.4 * layeredNoise(at * 0.5)) * mix(1.0, 0.45, kept);
  tone = mix(tone, mix(vec3(dot(tone, vec3(0.333))), vec3(0.254, 0.262, 0.274), 0.6), bleached);
  float north = mix(0.15, 1.0, smoothstep(-0.35, 0.2, vSurfaceNormal.y));
  houseDirt = bleached;
  float grown = north * smoothstep(0.35, 0.65, layeredNoise(at * 0.7 + 5.0)) * mix(0.25, 1.0, fineNoise(at * 38.0));
  return mix(tone, vec3(0.078, 0.084, 0.045), min(0.6 * grown * grime, 0.6));
}
`;

export const HOUSE_SURFACE = /* glsl */ `
  int kind = int(vMade.x + 0.5);
  vec3 p = vSurfaceAt;
  vec3 n = normalize(vSurfaceNormal);
  bool level = abs(n.z) > 0.985;
  vec3 across = level ? vec3(1.0, 0.0, 0.0) : normalize(vec3(-n.y, n.x, 0.0));
  vec2 at = vec2(dot(p, across), dot(p, cross(n, across)));
  vec3 paint = fromScreen(vPaint.rgb);
  float grime = vPaint.a;
  float cloud = layeredNoise(at * 1.3 + 17.0);
  float grain = fineNoise(at * 150.0);
  vec3 tone = paint * mix(0.92, 1.05, cloud);
  float film = 0.0;
  bool roof = false;
  float cover = 1.0;
  if (kind == HOUSE_MORTAR) {
    tone = paint * mix(0.90, 1.06, cloud) * mix(0.82, 1.08, grain);
    houseRelief = 0.0045 * fineNoise(at * 120.0) + 0.003 * fineNoise(at * 45.0);
    houseRough = 0.93;
  } else if (kind == HOUSE_STUCCO) {
    // Thrown on in lumps and pressed a little: dust stays between them.
    float lumps = smoothstep(0.36, 0.62, fineNoise(at * 62.0));
    tone = mix(paint * mix(0.92, 1.05, cloud), paint * 0.45, (1.0 - lumps) * (0.3 + 0.35 * grime));
    houseRelief = 0.005 * lumps + 0.0015 * grain;
    houseRough = 0.93;
  } else if (kind == HOUSE_STONE) {
    tone = paint * mix(0.80, 1.12, fineNoise(at * 24.0)) * mix(0.9, 1.06, grain);
    houseRelief = 0.003 * fineNoise(at * 60.0);
    houseRough = 0.88;
  } else if (kind >= HOUSE_SIDING_PLAIN && kind <= HOUSE_SIDING_PANEL) {
    vec2 piece = vec2(3.03, 0.455);
    vec2 spread = vec2(0.98, 1.02);
    float gap = 0.003;
    float shift = 0.0;
    if (kind == HOUSE_SIDING_TILE) { piece = vec2(0.2275, 0.0455); spread = vec2(0.88, 1.08); gap = 0.004; shift = 0.5; }
    if (kind == HOUSE_SIDING_BRICK) { piece = vec2(0.21, 0.065); spread = vec2(0.74, 1.15); gap = 0.007; shift = 0.5; }
    if (kind == HOUSE_SIDING_STONE) { piece = vec2(0.26, 0.035); spread = vec2(0.5, 1.5); shift = 0.5; }
    if (kind == HOUSE_SIDING_WOOD) { piece = vec2(1.82, 0.1517); spread = vec2(0.78, 1.18); gap = 0.004; shift = 0.5; }
    if (kind == HOUSE_SIDING_PANEL) { piece = vec2(0.606, 3.03); gap = 0.012; }
    vec2 laid = bond(at, piece, gap, shift);
    tone = paint * mix(spread.x, spread.y, laid.x);
    if (kind == HOUSE_SIDING_LINES) {
      float line = abs(fract(at.y / 0.0228) - 0.5);
      float seen = 1.0 - smoothstep(0.006, 0.02, fwidth(at.y));
      tone *= 1.0 - 0.35 * seen * smoothstep(0.36, 0.46, line);
      houseRelief = -0.003 * seen * smoothstep(0.36, 0.46, line);
    }
    if (kind == HOUSE_SIDING_WOOD) tone *= mix(0.72, 1.22, fineNoise(at * vec2(2.5, 60.0)));
    float lap = kind == HOUSE_SIDING_PANEL ? 0.0 : jointLine(at.y, 0.455, 0.0025);
    // Boards meet at a sealed joint every three metres.
    float seal = jointLine(at.x + 1.1, 3.03, 0.005);
    tone *= 1.0 - 0.5 * laid.y;
    tone = mix(tone, paint * 0.45, 0.8 * lap);
    tone = mix(tone, paint * 0.72, seal);
    houseRelief -= 0.0035 * max(laid.y, lap);
    houseRough = 0.62;
  } else if (kind == HOUSE_FACING_BRICK || kind == HOUSE_FACING_SQUARE) {
    bool brick = kind == HOUSE_FACING_BRICK;
    vec2 laid = brick ? bond(at, vec2(0.237, 0.07), 0.007, 0.5) : bond(at, vec2(0.0975, 0.0475), 0.004, 0.0);
    tone = paint * (brick ? mix(0.7, 1.25, laid.x) : mix(0.86, 1.1, laid.x)) * mix(0.94, 1.06, grain);
    tone = mix(tone, vec3(0.366, 0.337, 0.287), laid.y);
    houseRelief = -0.004 * laid.y + 0.0015 * laid.x;
    houseRough = mix(0.4, 0.85, laid.y);
  } else if (kind == HOUSE_BOARDS) {
    vec2 laid = bond(at, vec2(1.82, 0.18), 0.002, 0.37);
    float lap = fract(at.y / 0.18);
    tone = paint * mix(0.7, 1.25, laid.x) * mix(0.6, 1.4, fineNoise(at * vec2(2.0, 70.0)));
    tone = mix(tone, paint * 0.25, jointLine(at.y, 0.18, 0.006));
    houseRelief = 0.010 * (1.0 - lap);
    houseRough = 0.9;
  } else if (kind == HOUSE_TIN || kind == HOUSE_RIBS || kind == HOUSE_SEAM) {
    float every = kind == HOUSE_RIBS ? 0.06 : 0.333;
    float line = kind == HOUSE_TIN ? 0.0 : jointLine(at.x, every, kind == HOUSE_RIBS ? 0.008 : 0.006);
    tone = paint * mix(0.85, 1.12, cloud);
    if (kind == HOUSE_SEAM) { tone = roofed(tone, at, 0.7 * grime); roof = true; }
    float rust = smoothstep(0.60, 0.74, layeredNoise(at * (kind == HOUSE_TIN ? 7.0 : 2.6) + 31.0)) * clamp(grime - 0.15, 0.0, 1.0);
    tone = mix(tone, mix(vec3(0.147, 0.049, 0.019), vec3(0.050, 0.023, 0.014), grain), 0.85 * rust);
    tone *= 1.0 - 0.42 * line;
    houseRelief = 0.010 * line;
    houseRough = 0.45 + 0.3 * grime;
    houseMetal = 0.2 * (1.0 - grime);
  } else if (kind == HOUSE_DECK) {
    tone = paint * mix(0.7, 1.1, layeredNoise(at * 0.8));
    houseRough = 0.85;
  } else if (kind == HOUSE_SLATE || kind == HOUSE_TILE) {
    roof = true;
    vec2 piece = kind == HOUSE_SLATE ? vec2(0.455, 0.182) : vec2(0.3, 0.28);
    vec2 laid = bond(at, piece, 0.003, kind == HOUSE_SLATE ? 0.5 : 0.0);
    float seen = 1.0 - smoothstep(0.02, 0.10, fwidth(at.y));
    float up = fract(at.y / piece.y);
    tone = paint * mix(0.82, 1.15, laid.x) * mix(0.9, 1.08, grain);
    tone = roofed(tone, at, grime);
    tone *= 1.0 - 0.30 * laid.y - 0.55 * jointLine(at.y, piece.y, 0.006);
    if (kind == HOUSE_TILE) {
      float wave = sin(at.x * 20.94);
      tone *= mix(1.0, 0.80 + 0.20 * wave, seen);
      houseRelief = seen * 0.014 * wave;
    }
    houseRelief += seen * (kind == HOUSE_TILE ? 0.014 : 0.006) * (1.0 - up);
    houseRough = kind == HOUSE_SLATE ? 0.8 : 0.65;
  } else if (kind == HOUSE_SLABS || kind == HOUSE_KAWARA) {
    // Each piece has its shape, so only its skin is drawn.
    roof = true;
    tone = roofed(paint * mix(0.82, 1.15, valueNoise(at * 4.0)) * mix(0.9, 1.08, grain), at, grime);
    houseRough = kind == HOUSE_SLABS ? 0.8 : 0.6;
  } else if (kind == HOUSE_METAL) {
    houseRough = 0.38 + 0.25 * grime;
    houseMetal = 0.35 - 0.25 * grime;
    grime *= 0.8;
  } else if (kind == HOUSE_CONCRETE) {
    tone = paint * mix(0.86, 1.08, cloud) * mix(0.80, 1.05, grain) * (1.0 - 0.35 * smoothstep(0.80, 0.92, fineNoise(at * 60.0)));
    grime = min(1.0, grime + 0.15);
    film = level ? 0.35 : 0.7;
    houseRelief = 0.002 * grain;
    houseRough = 0.9;
  } else if (kind == HOUSE_BLOCK) {
    vec2 laid = bond(at - vec2(0.0, 0.07), vec2(0.4, 0.2), 0.008, 0.0);
    tone = paint * mix(0.72, 0.98, laid.x) * mix(0.72, 1.15, fineNoise(at * 170.0)) * mix(0.85, 1.1, fineNoise(at * 60.0));
    tone *= 1.0 - 0.42 * laid.y;
    grime = min(1.0, grime + 0.25);
    film = 1.0;
    houseRelief = 0.0035 * fineNoise(at * 110.0) - 0.006 * laid.y + 0.003 * laid.x;
    houseRough = 0.95;
  } else if (kind == HOUSE_ASPHALT) {
    tone = laidStones(asphaltTone(0.45), p.xy, 0.45) * mix(0.9, 1.1, cloud);
    houseRough = 0.92;
  } else if (kind == HOUSE_SOIL_GRAVEL) {
    vec3 stone = crushed(p.xy * 42.0);
    vec3 chips = crushed(p.xy * 95.0 + 9.0);
    bool big = stone.x > 0.4 && stone.y > 0.12;
    float laid = big ? stone.y : 0.8 * chips.y;
    float lit = big ? fract(stone.x * 7.0) : chips.x;
    tone = mix(vec3(0.15, 0.147, 0.142), vec3(0.33, 0.32, 0.30), lit) * mix(0.42, 1.15, sqrt(laid)) * mix(0.88, 1.08, cloud);
    tone = mix(tone, tone * vec3(0.86, 0.78, 0.66), smoothstep(0.35, 0.75, layeredNoise(p.xy * 0.6 + 20.0)));
    // Weeds come through wherever nobody walks.
    tone = mix(tone, vec3(0.085, 0.098, 0.044), 0.6 * smoothstep(0.42, 0.80, layeredNoise(p.xy * 0.4 + 60.0)) * smoothstep(0.40, 0.62, fineNoise(p.xy * 9.0)));
    houseRelief = big ? 0.006 * laid + 0.028 * stone.z : 0.003 * laid + 0.010 * chips.z;
    houseRough = 0.95;
  } else if (kind == HOUSE_SOIL_EARTH) {
    float clods = fineNoise(p.xy * 30.0);
    tone = mix(vec3(0.120, 0.094, 0.064), vec3(0.245, 0.200, 0.145), clods) * mix(0.8, 1.15, cloud);
    tone = mix(tone, vec3(0.078, 0.094, 0.038) * mix(0.7, 1.3, fineNoise(p.xy * 55.0)), 0.85 * smoothstep(0.24, 0.66, 0.6 * layeredNoise(p.xy * 0.35) + 0.4 * fineNoise(p.xy * 6.0)));
    houseRelief = 0.010 * clods;
    houseRough = 0.96;
  } else if (kind == HOUSE_TILES) {
    vec2 laid = bond(p.xy, vec2(0.3), 0.005, 0.0);
    tone = paint * mix(0.84, 1.06, laid.x) * mix(1.0, 0.55, laid.y) * mix(0.80, 1.05, layeredNoise(p.xy * 0.9));
    houseRelief = -0.003 * laid.y;
  } else if (kind == HOUSE_PANEL) {
    tone = mix(paint * 1.05, vec3(0.093, 0.104, 0.124), bond(at, vec2(0.16), 0.003, 0.0).y);
    houseRough = 0.12;
  } else if (kind == HOUSE_DOOR) {
    tone = paint * mix(0.65, 1.4, fineNoise(at * vec2(45.0, 2.5)));
    houseRough = 0.45;
  } else if (kind == HOUSE_CAR) {
    tone = paint;
    houseRough = 0.28;
    houseMetal = 0.25;
  } else if (kind == HOUSE_CAR_GLASS || kind == HOUSE_GLASS_DARK) {
    tone = vec3(0.010, 0.012, 0.013);
    houseRough = 0.06;
  } else if (kind == HOUSE_TYRE) {
    houseRough = 0.85;
  } else if (kind == HOUSE_IRON) {
    tone = mix(vec3(0.16, 0.144, 0.125), vec3(0.042, 0.038, 0.036), jointLine(at.x, 0.035, 0.007));
    houseMetal = 0.4;
  } else if (kind == HOUSE_MIRROR || kind == HOUSE_HEADLAMP) {
    tone = vec3(0.60, 0.63, 0.65);
    houseRough = 0.08;
    houseMetal = 0.7;
  } else if (kind == HOUSE_PAINTLINE) {
    float worn = scattered(p.xy, 60.0, 0.35);
    tone = mix(vec3(0.60, 0.59, 0.54), asphaltTone(0.45), 0.85 * worn);
    houseRough = 0.8;
  } else if (kind == HOUSE_GLASS_CLEAR || kind == HOUSE_GLASS_FROSTED) {
    float slant = pow(1.0 - abs(dot(n, normalize(cameraPosition - p))), 4.0);
    bool frosted = kind == HOUSE_GLASS_FROSTED;
    tone = frosted ? vec3(0.34, 0.39, 0.37) : vec3(0.020, 0.026, 0.026);
    cover = frosted ? 0.82 : mix(0.50, 0.95, slant);
    houseRough = frosted ? 0.35 : 0.04;
  } else if (kind == HOUSE_SCREEN) {
    tone = vec3(0.020, 0.021, 0.022);
    cover = 0.52;
    houseRough = 0.8;
  } else if (kind == HOUSE_LACE) {
    tone = paint * mix(0.82, 1.0, 0.5 + 0.5 * sin(at.x * 55.0 + 3.0 * valueNoise(at * 2.0)));
    cover = 0.85;
    houseRough = 0.9;
  } else if (kind == HOUSE_SHEET) {
    cover = 0.62;
    houseRough = 0.25;
  } else if (kind == HOUSE_PLASTIC) {
    houseRough = 0.45;
  } else if (kind == HOUSE_CERAMIC) {
    houseRough = 0.2;
  } else if (kind == HOUSE_TARP) {
    tone = paint * mix(0.8, 1.1, layeredNoise(at * 5.0));
    houseRelief = 0.012 * layeredNoise(at * vec2(4.0, 1.5));
    houseRough = 0.42;
  }
  if (!roof && cover == 1.0 && grime > 0.0) tone = housed(tone, at, p, grime, film);
  // Thin sheets are never quite flat, which shows when they shine.
  if (kind == HOUSE_METAL || kind == HOUSE_TIN || kind == HOUSE_SEAM || kind == HOUSE_CAR) houseRelief += 0.004 * valueNoise(at * 2.0);
  if (cover == 1.0) {
    houseRough *= mix(0.82, 1.2, valueNoise(at * 2.3)) * mix(0.9, 1.1, fineNoise(at * 85.0));
    houseRough = clamp(houseRough + houseDirt * (0.95 - houseRough), 0.04, 1.0);
  }
  diffuseColor = vec4(tone, cover);
`;

export const HOUSE_RELIEF = /* glsl */ `
  roughnessFactor = houseRough;
  metalnessFactor = houseMetal;
  // Unevenness finer than a pixel would only sparkle.
  float near = 1.0 - smoothstep(6.0, 22.0, length(vViewPosition));
  if (near > 0.0) {
    vec3 px = dFdx(vViewPosition);
    vec3 py = dFdy(vViewPosition);
    vec3 a = cross(py, normal);
    vec3 b = cross(normal, px);
    float size = dot(px, a);
    vec2 rise = clamp(vec2(dFdx(houseRelief), dFdy(houseRelief)) * near, -0.01, 0.01);
    normal = normalize(abs(size) * normal + sign(size) * (rise.x * a + rise.y * b));
  }
`;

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

const DEFINES = HOUSE_KINDS.map((name, index) => `#define ${defined(name)} ${index}`).join("\n");

function defined(name: string): string {
  return `HOUSE_${name.toUpperCase().replace(/ /g, "_")}`;
}

/** Patterns are laid out in metres as in the generator's street/materials.py. */
export const HOUSE_PARS = /* glsl */ `
${DEFINES}
varying vec4 vPaint;
varying vec4 vMade;
varying vec3 vLaid;
uniform float uPixelM;
float houseRelief = 0.0;
// How the fine skin of a surface leans along its pattern, and in the world. Differences between
// neighbouring pixels are the same for each square of four, which shows as a maze.
vec2 houseLean = vec2(0.0);
vec3 houseSlope = vec3(0.0);
void uneven(vec2 at, float scale, float high) {
  vec2 p = at * scale;
  float width = max(length(dFdx(p)), length(dFdy(p)));
  mat2 turned = mat2(0.8, 0.6, -0.6, 0.8);
  p = turned * p;
  vec2 cell = floor(p);
  vec2 t = fract(p);
  vec2 s = t * t * (3.0 - 2.0 * t);
  float a = hash21(cell);
  float b = hash21(cell + vec2(1.0, 0.0));
  float c = hash21(cell + vec2(0.0, 1.0));
  float d = hash21(cell + 1.0);
  vec2 grown = 6.0 * t * (1.0 - t) * vec2(mix(b - a, d - c, s.y), mix(c - a, d - b, s.x));
  houseLean += high * scale * (1.0 - smoothstep(0.25, 0.8, width)) * (grown * turned);
}
float ribAt(float at, float every, float halfWidth, float flank) {
  return clamp((halfWidth + flank - abs(fract(at / every + 0.5) - 0.5) * every) / flank, 0.0, 1.0);
}
// How ribs lean along the pattern, over the width of a pixel.
float ribbed(float at, float every, float halfWidth, float flank, float high) {
  float width = max(fwidth(at), 1e-5);
  float rise = ribAt(at + 0.5 * width, every, halfWidth, flank) - ribAt(at - 0.5 * width, every, halfWidth, flank);
  return high * rise / width * (1.0 - smoothstep(0.35, 0.8, width / every));
}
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
  vec3 p = vSurfaceAt;
  vec3 n = normalize(vSurfaceNormal);
  bool level = abs(n.z) > 0.985;
  vec3 across = level ? vec3(1.0, 0.0, 0.0) : normalize(vec3(-n.y, n.x, 0.0));
  vec2 at = vLaid.x > -32.7 ? vLaid.xy : vec2(dot(p, across), dot(p, cross(n, across)));
  // Round a curve the way across turns, and what is counted along it from afar would jump.
  if (kind == HOUSE_CAR) at = p.xy + 0.7 * p.z;
  #ifdef HOUSE_FINE
    // A small thing goes as a whole, grain by grain, before it is thinner than a pixel.
    float away = length(cameraPosition - p);
    float covers = 0.0005 * exp2(vMade.w / 20.0) / max(uPixelM * away, 1e-6);
    float left = min(smoothstep(0.35, 1.1, covers), 1.0 - smoothstep(30.0, FINE_M, away));
    if (left < 1.0 && left <= fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))))) discard;
  #endif
  vec3 paint = fromScreen(vPaint.rgb);
  float grime = vPaint.a;
  float grain = fineNoise(at * 150.0);
  // An edge narrower than a pixel only sparkles.
  float crisp = 1.0 - smoothstep(0.002, 0.006, max(length(dFdx(at)), length(dFdy(at))));
  vec3 tone = paint;
  float film = 0.0;
  bool roof = false;
  bool washed = false;
  float cover = 1.0;
  if (kind == HOUSE_MORTAR) {
    tone = paint * mix(0.80, 1.06, grain);
    uneven(at, 120.0, 0.0045);
    uneven(at, 45.0, 0.003);
    houseRough = 0.93;
  } else if (kind == HOUSE_STUCCO) {
    // Thrown on in lumps and pressed a little: dust stays between them.
    float thrown = clamp((fineNoise(at * 62.0) - 0.36) / 0.26, 0.0, 1.0);
    float lumps = thrown * thrown * (3.0 - 2.0 * thrown);
    tone = mix(paint, paint * 0.45, (1.0 - lumps) * (0.3 + 0.35 * grime));
    uneven(at, 62.0, 0.005 * 6.0 * thrown * (1.0 - thrown) / 0.26);
    uneven(at, 150.0, 0.0015);
    houseRough = 0.93;
  } else if (kind == HOUSE_STONE) {
    tone = paint * mix(0.80, 1.12, fineNoise(at * 24.0)) * mix(0.9, 1.06, grain);
    uneven(at, 60.0, 0.003);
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
    uneven(at, 55.0, 0.0016);
    houseRelief = crisp * (houseRelief - 0.0035 * max(laid.y, lap));
    houseRough = 0.62;
  } else if (kind == HOUSE_FACING_BRICK || kind == HOUSE_FACING_SQUARE) {
    bool brick = kind == HOUSE_FACING_BRICK;
    vec2 laid = brick ? bond(at, vec2(0.237, 0.07), 0.007, 0.5) : bond(at, vec2(0.0975, 0.0475), 0.004, 0.0);
    tone = paint * (brick ? mix(0.7, 1.25, laid.x) : mix(0.86, 1.1, laid.x)) * mix(0.94, 1.06, grain);
    tone = mix(tone, vec3(0.366, 0.337, 0.287), laid.y);
    houseRelief = crisp * (-0.004 * laid.y + 0.0015 * laid.x);
    houseRough = mix(0.4, 0.85, laid.y);
  } else if (kind == HOUSE_BOARDS) {
    vec2 laid = bond(at, vec2(1.82, 0.18), 0.002, 0.37);
    tone = paint * mix(0.7, 1.25, laid.x) * mix(0.6, 1.4, fineNoise(at * vec2(2.0, 70.0)));
    tone = mix(tone, paint * 0.25, jointLine(at.y, 0.18, 0.006));
    houseLean.y -= 0.010 / 0.18 * crisp;
    houseRough = 0.9;
  } else if (kind == HOUSE_TIN || kind == HOUSE_RIBS || kind == HOUSE_SEAM) {
    // The seams of a roof have their shape.
    float line = kind == HOUSE_RIBS ? jointLine(at.x, 0.06, 0.008) : 0.0;
    if (kind == HOUSE_SEAM) { tone = roofed(tone, at, 0.7 * grime); roof = true; }
    else tone = housed(tone, at, p, grime, 0.0);
    tone = rusted(tone, at, kind == HOUSE_SEAM ? grime - 0.1 : grime, kind == HOUSE_RIBS ? 0.12 : 0.0);
    washed = true;
    tone *= 1.0 - 0.42 * line;
    if (kind == HOUSE_RIBS) houseLean.x += ribbed(at.x, 0.06, 0.005, 0.006, 0.006);
    houseRough = 0.45 + 0.3 * grime;
    houseMetal = 0.2 * (1.0 - grime);
  } else if (kind == HOUSE_DECK) {
    // Sheets a metre wide, sealed over each other. Dust is washed against the seams, and each
    // time a hollow dries the edge of the water leaves its own.
    float seam = fract(at.y);
    float hollow = valueNoise(at * 0.33) * 0.7 + valueNoise(at * 0.9 + 4.0) * 0.3;
    float rings = 0.0;
    for (int ring = 0; ring < 3; ring++) rings += 1.0 - smoothstep(0.0, 0.008, abs(hollow - 0.62 - 0.035 * float(ring)));
    float beside = (1.0 - smoothstep(0.0, 0.16, seam)) * smoothstep(0.3, 0.7, layeredNoise(at * 5.0));
    float dust = min(0.35 * beside + 0.25 * smoothstep(0.62, 0.66, hollow) + 0.3 * rings, 0.85) * (0.35 + 0.5 * grime);
    tone = paint * mix(0.96, 1.03, hash21(vec2(floor(at.y), 3.0)));
    tone = mix(tone, vec3(0.114, 0.100, 0.076), dust);
    tone *= 1.0 - 0.5 * jointLine(at.y, 1.0, 0.006);
    houseDirt = dust;
    houseRelief = 0.003 * smoothstep(0.0, 0.02, seam);
    houseRough = 0.8;
    washed = true;
  } else if (kind == HOUSE_SLATE || kind == HOUSE_TILE) {
    roof = true;
    vec2 piece = kind == HOUSE_SLATE ? vec2(0.455, 0.182) : vec2(0.3, 0.28);
    vec2 laid = bond(at, piece, 0.003, kind == HOUSE_SLATE ? 0.5 : 0.0);
    float seen = 1.0 - smoothstep(0.02, 0.10, fwidth(at.y));
    tone = paint * mix(0.82, 1.15, laid.x) * mix(0.9, 1.08, grain);
    tone = roofed(tone, at, grime);
    tone *= 1.0 - 0.30 * laid.y - 0.55 * jointLine(at.y, piece.y, 0.006);
    if (kind == HOUSE_TILE) {
      float wave = sin(at.x * 20.94);
      tone *= mix(1.0, 0.80 + 0.20 * wave, seen);
      houseLean.x += seen * 0.014 * 20.94 * cos(at.x * 20.94);
    }
    houseLean.y -= seen * (kind == HOUSE_TILE ? 0.014 : 0.006) / piece.y;
    houseRough = kind == HOUSE_SLATE ? 0.8 : 0.65;
  } else if (kind == HOUSE_SLABS || kind == HOUSE_KAWARA) {
    // Each piece has its shape, so only its skin is drawn.
    roof = true;
    tone = roofed(paint * mix(0.9, 1.08, grain), at, grime);
    houseRough = kind == HOUSE_SLABS ? 0.8 : 0.6;
  } else if (kind == HOUSE_METAL) {
    houseRough = 0.38 + 0.25 * grime;
    houseMetal = 0.35 - 0.25 * grime;
    tone = housed(tone, at, p, 0.8 * grime, 0.0);
    washed = true;
  } else if (kind == HOUSE_CONCRETE) {
    tone = paint * mix(0.80, 1.05, grain) * (1.0 - 0.35 * smoothstep(0.80, 0.92, fineNoise(at * 60.0)));
    grime = min(1.0, grime + 0.15);
    film = level ? 0.35 : 0.7;
    uneven(at, 150.0, 0.002);
    houseRough = 0.9;
  } else if (kind == HOUSE_BLOCK) {
    vec2 laid = bond(at - vec2(0.0, 0.07), vec2(0.4, 0.2), 0.008, 0.0);
    tone = paint * mix(0.72, 0.98, laid.x) * mix(0.72, 1.15, fineNoise(at * 170.0)) * mix(0.85, 1.1, fineNoise(at * 60.0));
    tone *= 1.0 - 0.42 * laid.y;
    grime = min(1.0, grime + 0.25);
    film = 1.0;
    uneven(at, 110.0, 0.0035);
    houseRelief = crisp * (-0.006 * laid.y + 0.003 * laid.x);
    houseRough = 0.95;
  } else if (kind == HOUSE_ASPHALT) {
    tone = laidStones(asphaltTone(0.45), p.xy, 0.45);
    houseRough = 0.92;
  } else if (kind == HOUSE_SOIL_GRAVEL) {
    vec3 stone = crushed(p.xy * 42.0);
    vec3 chips = crushed(p.xy * 95.0 + 9.0);
    bool big = stone.x > 0.4 && stone.y > 0.12;
    float laid = big ? stone.y : 0.8 * chips.y;
    float lit = big ? fract(stone.x * 7.0) : chips.x;
    tone = mix(vec3(0.15, 0.147, 0.142), vec3(0.33, 0.32, 0.30), lit) * mix(0.42, 1.15, sqrt(laid));
    // Weeds come through wherever nobody walks.
    tone = mix(tone, vec3(0.085, 0.098, 0.044), 0.6 * smoothstep(0.42, 0.80, layeredNoise(p.xy * 0.4 + 60.0)) * smoothstep(0.40, 0.62, fineNoise(p.xy * 9.0)));
    houseRelief = big ? 0.006 * laid + 0.028 * stone.z : 0.003 * laid + 0.010 * chips.z;
    houseRough = 0.95;
  } else if (kind == HOUSE_SOIL_EARTH) {
    // Trodden earth with grit, dry on top; moss and seedlings hold on to its hollows.
    float clods = layeredNoise(p.xy * 11.0);
    tone = mix(vec3(0.150, 0.127, 0.091), vec3(0.254, 0.219, 0.162), fineNoise(p.xy * 30.0));
    tone = mix(tone, vec3(0.30, 0.29, 0.26), 0.5 * smoothstep(0.80, 0.90, fineNoise(p.xy * 90.0)));
    float moss = (1.0 - smoothstep(0.42, 0.56, clods)) * mix(0.15, 0.75, smoothstep(0.3, 0.62, valueNoise(p.xy * 0.7)));
    tone = mix(tone, mix(vec3(0.109, 0.114, 0.058), vec3(0.184, 0.184, 0.102), fineNoise(p.xy * 55.0)), moss);
    houseRelief = 0.012 * clods + 0.003 * fineNoise(p.xy * 60.0);
    houseRough = 0.97;
  } else if (kind == HOUSE_SOIL_TILLED) {
    float clods = layeredNoise(p.xy * 13.0);
    tone = mix(vec3(0.050, 0.035, 0.023), vec3(0.153, 0.104, 0.061), clods);
    houseRelief = 0.03 * clods;
    houseRough = 0.97;
  } else if (kind == HOUSE_TILES) {
    vec2 laid = bond(at, vec2(0.3), 0.005, 0.0);
    // What is swept into the joints stays there.
    tone = paint * mix(0.88, 1.05, laid.x) * mix(0.94, 1.04, grain) * mix(1.0, 0.45, laid.y);
    houseRelief = -0.003 * crisp * laid.y;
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
    houseRough = 0.9;
    washed = true;
  } else if (kind == HOUSE_SHEET) {
    cover = 0.62;
    houseRough = 0.25;
  } else if (kind == HOUSE_NET) {
    // Nearby one sees through between the threads.
    vec2 to = abs(fract(at / 0.018) - 0.5);
    float holes = step(to.x, 0.34) * step(to.y, 0.34);
    cover = mix(1.0 - holes, 0.54, smoothstep(0.3, 0.9, length(fwidth(at)) / 0.018));
    houseRough = 0.7;
  } else if (kind == HOUSE_BAG) {
    // Folded film, with what is inside as a darker cloud.
    tone = paint * mix(0.62, 1.0, smoothstep(0.42, 0.62, valueNoise(at * 9.0)));
    houseRelief = 0.012 * layeredNoise(at * 9.0);
    cover = 0.88;
    houseRough = 0.28;
  } else if (kind == HOUSE_CLOTH) {
    tone = paint * mix(0.9, 1.05, fineNoise(at * 220.0));
    houseRelief = 0.008 * valueNoise(at * vec2(9.0, 2.0));
    houseRough = 0.95;
  } else if (kind == HOUSE_PLASTIC) {
    houseRough = 0.45;
  } else if (kind == HOUSE_CERAMIC) {
    houseRough = 0.2;
  } else if (kind == HOUSE_TARP) {
    tone = paint;
    houseRelief = 0.012 * layeredNoise(at * vec2(4.0, 1.5));
    houseRough = 0.42;
  }
  if (!roof && !washed && cover == 1.0 && grime > 0.0) tone = housed(tone, at, p, grime, film);
  // Thin sheets are never quite flat, which shows when they shine.
  if (kind == HOUSE_METAL || kind == HOUSE_TIN || kind == HOUSE_SEAM) uneven(at, 2.0, 0.004);
  if (cover == 1.0) {
    houseRough *= mix(0.9, 1.1, fineNoise(at * 85.0));
    houseRough = clamp(houseRough + houseDirt * (0.95 - houseRough), 0.04, 1.0);
  }
  houseSlope = houseLean.x * across + houseLean.y * cross(n, across);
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
    normal = normalize(normal - near * (viewMatrix * vec4(houseSlope, 0.0)).xyz);
  }
`;

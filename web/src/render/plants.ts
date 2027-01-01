import * as THREE from "three";
import type { HouseProp } from "./houseMesh";
import { metresPerPixelAtOneMetre } from "./thinWire";
import { Together, type Shaded } from "./together";

// A leaf as long as this many points of the picture is worth drawing by itself.
const LEAF_PX = 9;
// Leaves go more slowly than they shrink from sight, and grow less than would keep their
// area: a crown has many more of them than it needs to hide what is behind it.
const FEWER = 2;
const LARGER = 0.35;
const LEAST = 0.008;
const SMALLEST_PX = 2;
const TRUNK_M = 0.028;
const OUTLINED_M = 7;
const SHADED_M = 0.3;
// A shadow is blurred anyway, so it takes fewer and larger leaves.
const SHADED_SHARE = 0.25;
const SHADED_AWAY_M = 60;
// The parts of the leaves that are given to the graphics card; the shader takes them away one by one.
const PARTS = [1, 0.4, 0.16, 0.064, 0.026, 0.01];
/** The leaves with their outlines, then each of the parts. */
export const PLANT_LEVELS = PARTS.length + 1;

type Point = [number, number, number];

interface Head {
  height: number;
  leaves: number;
  /** Of its leaves, where the file does not have them all. */
  long?: number;
  unit: number;
  blades: Array<Array<[side: number, along: number]>>;
  stems: Array<[color: string, line: Point[], radii: number[], sides: number]>;
  fruits: Array<[color: string, x: number, y: number, z: number, radius: number]>;
}

/** A plant that stands somewhere. */
export interface Standing {
  name: string;
  at: Point;
  size: number;
  matrix: THREE.Matrix4;
}

export interface PlantShape {
  height: number;
  leafM: number;
  /** The outlines take twice the room of all the rest, and few plants are ever that near. */
  level(at: number): THREE.BufferGeometry;
  /** Where its leaves begin in the index of any of these. */
  leavesFrom: number;
  dispose(): void;
}

export function standing([name, x, y, z, size, turn, lean]: HouseProp): Standing {
  const matrix = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(lean, 0, turn, "ZYX"));
  return { name, at: [x, y, z], size, matrix: matrix.scale(new THREE.Vector3(size, size, size)).setPosition(x, y, z) };
}

/** What part of its leaves a plant shows from so far away. */
export function shareAt(leafM: number, awayM: number, pixelM: number): number {
  return Math.min(1, Math.max(LEAST, (leafM / (LEAF_PX * pixelM * Math.max(awayM, 1e-3))) ** FEWER));
}

class Surface {
  readonly offsets: number[] = [];
  readonly places: number[] = [];
  readonly longs: number[] = [];
  readonly normals: number[] = [];
  readonly colors: number[] = [];
  readonly corners: number[] = [];

  add(offset: ArrayLike<number>, place: ArrayLike<number>, order: number, long: number, normal: ArrayLike<number>, color: ArrayLike<number>): number {
    this.offsets.push(offset[0], offset[1], offset[2], 0);
    this.longs.push(long, 0);
    this.places.push(place[0], place[1], place[2], order);
    this.normals.push(Math.round(normal[0]), Math.round(normal[1]), Math.round(normal[2]), 0);
    this.colors.push(color[0], color[1], color[2], 255);
    return this.offsets.length / 4 - 1;
  }

  geometry(first: number, count: number): THREE.BufferGeometry {
    const geometry = new THREE.BufferGeometry();
    // All normalized: Direct3D reads no other small numbers, and the browser would convert them for every frame.
    geometry.setAttribute("position", new THREE.BufferAttribute(new Int16Array(this.offsets), 4, true));
    geometry.setAttribute("leaf", new THREE.BufferAttribute(new Int16Array(this.places), 4, true));
    geometry.setAttribute("leafLong", new THREE.BufferAttribute(new Int16Array(this.longs), 2, true));
    geometry.setAttribute("normal", new THREE.BufferAttribute(new Int8Array(this.normals), 4, true));
    geometry.setAttribute("tone", new THREE.BufferAttribute(new Uint8Array(this.colors), 4, true));
    geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(this.corners), 1));
    geometry.setDrawRange(first, count);
    return geometry;
  }
}

function openPlant(data: ArrayBuffer) {
  const headLength = new DataView(data).getUint32(0, true);
  const head = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, headLength))) as Head;
  const count = head.leaves;
  const start = 4 + headLength;
  const rows = new Int16Array(data, start, count * 10);
  const towards = new Int8Array(data, start + count * 20, count * 3);
  const tones = new Uint8Array(data, start + count * 23, count * 3);
  const longs = Array.from({ length: count }, (_, at) => 2 * Math.hypot(rows[at * 10 + 3], rows[at * 10 + 4], rows[at * 10 + 5])).sort((a, b) => a - b);
  return { head, count, rows, towards, tones, long: head.long ?? longs[Math.floor(count * 0.9)] ?? 0 };
}

/** What a plant comes down to where it shows no more than this part of its leaves. */
const SPARSE = 0.25;

/** A plant with the first of its leaves alone, as large as shareAt and the shader would draw them. */
export function sparsePlant(data: ArrayBuffer): ArrayBuffer {
  const { head, count, rows, towards, tones, long } = openPlant(data);
  const kept = Math.ceil(count * SPARSE);
  let text = JSON.stringify({ ...head, leaves: kept, long: long * SPARSE ** (-1 / FEWER) });
  text += " ".repeat(-text.length & 3);
  const written = new TextEncoder().encode(text);
  const sparse = new ArrayBuffer(4 + written.length + kept * 26);
  new DataView(sparse).setUint32(0, written.length, true);
  new Uint8Array(sparse, 4).set(written);
  const start = 4 + written.length;
  const larger = SPARSE ** -LARGER;
  new Int16Array(sparse, start, kept * 10).set(
    rows.subarray(0, kept * 10).map((value, at) => at % 10 > 2 && at % 10 < 9 ? Math.round(value * larger) : value));
  new Int8Array(sparse, start + kept * 20, kept * 3).set(towards.subarray(0, kept * 3));
  new Uint8Array(sparse, start + kept * 23, kept * 3).set(tones.subarray(0, kept * 3));
  return sparse;
}

/** Reads a file of tools/houses/plants.py, or what sparsePlant made of it. */
export function readPlant(data: ArrayBuffer): PlantShape {
  const { head, count, rows, towards, tones, long: whole } = openPlant(data);
  const long = Math.min(32767, whole);

  const build = (outlined: boolean) => {
    const surface = new Surface();
    const thin = head.stems.filter(([, , radii]) => Math.max(...radii) < TRUNK_M);
    const thick = head.stems.filter((stem) => !thin.includes(stem));
    for (const stem of thin) tube(surface, stem, head.unit);
    for (const fruit of head.fruits) ball(surface, fruit, head.unit);
    const trunks = surface.corners.length;
    for (const stem of thick) tube(surface, stem, head.unit);
    const leaves = surface.corners.length;
    const rings = head.blades.map((blade) => outlined ? blade : diamond(blade))
      .map((outline) => [...outline, ...outline.slice(1, -1).reverse().map(([side, up]) => [-side, up])]);
    const ends: number[] = [];
    const normal = new THREE.Vector3();
    const along = new THREE.Vector3();
    const across = new THREE.Vector3();
    const out = new THREE.Vector3();
    for (let leaf = 0; leaf < count; leaf += 1) {
      const row = rows.subarray(leaf * 10, leaf * 10 + 10);
      along.fromArray(row, 3);
      across.fromArray(row, 6);
      out.fromArray(towards, leaf * 3).normalize();
      // The whole crown turns to the light more than the single leaf does.
      normal.crossVectors(across, along).normalize();
      if (normal.dot(out) < 0) normal.negate();
      normal.multiplyScalar(0.7).add(out).normalize().multiplyScalar(127);
      const facing = normal.toArray();
      const tone = tones.subarray(leaf * 3, leaf * 3 + 3);
      const corner = [0, 0, 0];
      const order = Math.floor((leaf / count) * 32767);
      const ring = rings[row[9]];
      let last = 0;
      for (const [side, up] of ring) {
        for (let axis = 0; axis < 3; axis += 1) corner[axis] = Math.round(side * row[6 + axis] + up * row[3 + axis]);
        last = surface.add(corner, row, order, long, facing, tone);
      }
      const first = last + 1 - ring.length;
      for (let at = 1; at + 1 < ring.length; at += 1) surface.corners.push(first, first + at, first + at + 1);
      ends.push(surface.corners.length);
    }
    return { surface, trunks, leaves, end: (part: number) => ends[Math.ceil(part * count) - 1] ?? leaves };
  };

  // What near() below can see stays in memory as long as the plant, so the lists behind these stay out of its sight.
  const inParts = ({ surface, trunks, leaves, end }: ReturnType<typeof build>) => {
    const whole = surface.geometry(0, end(1));
    const parts = PARTS.map((part, level) => {
      const first = level === 0 ? 0 : trunks;
      const geometry = new THREE.BufferGeometry();
      for (const [name, attribute] of Object.entries(whole.attributes)) geometry.setAttribute(name, attribute);
      geometry.setIndex(whole.index);
      geometry.setDrawRange(first, end(part) - first);
      return geometry;
    });
    return { parts, leavesFrom: leaves };
  };
  const { parts, leavesFrom } = inParts(build(false));
  let outlined: THREE.BufferGeometry | undefined;
  const near = () => {
    const made = build(true);
    return made.surface.geometry(0, made.end(1));
  };
  return {
    height: head.height,
    leafM: long * head.unit,
    leavesFrom,
    level: (at) => at === 0 ? outlined ??= near() : parts[at - 1],
    dispose: () => [outlined, ...parts].forEach((geometry) => geometry?.dispose())
  };
}

/** Four corners that cover as much as the outline does. */
function diamond(outline: Array<[number, number]>): Array<[number, number]> {
  let area = 0;
  for (let at = 1; at < outline.length; at += 1) {
    area += (outline[at][1] - outline[at - 1][1]) * (outline[at][0] + outline[at - 1][0]) / 2;
  }
  return [[0, -1], [area, 0], [0, 1]];
}

const screen = (color: string) => [1, 3, 5].map((at) => Number.parseInt(color.slice(at, at + 2), 16));

function tube(surface: Surface, [color, line, radii, sides]: Head["stems"][number], unit: number): void {
  const points = line.map((point) => new THREE.Vector3(...point));
  const whole = points[points.length - 1].clone().sub(points[0]).normalize();
  const tone = screen(color);
  const rings = points.map((point, at) => {
    const way = points[Math.min(at + 1, points.length - 1)].clone().sub(points[Math.max(at - 1, 0)]).normalize();
    if (way.dot(whole) < 0.5) way.copy(whole);
    const a = new THREE.Vector3(Math.abs(way.x) < 0.8 ? 1 : 0, Math.abs(way.x) < 0.8 ? 0 : 1, 0).cross(way).normalize();
    const b = way.clone().cross(a);
    return Array.from({ length: sides }, (_, side) => {
      const turn = (2 * Math.PI * side) / sides;
      const out = a.clone().multiplyScalar(Math.cos(turn)).addScaledVector(b, Math.sin(turn));
      const place = point.clone().addScaledVector(out, radii[at]).divideScalar(unit).round();
      return surface.add([0, 0, 0], place.toArray(), -1, 0, out.multiplyScalar(127).toArray(), tone);
    });
  });
  for (let at = 0; at + 1 < rings.length; at += 1) {
    for (let side = 0; side < sides; side += 1) {
      const next = (side + 1) % sides;
      surface.corners.push(rings[at][side], rings[at][next], rings[at + 1][next], rings[at][side], rings[at + 1][next], rings[at + 1][side]);
    }
  }
}

const BALL = new THREE.OctahedronGeometry(1, 1);

function ball(surface: Surface, [color, x, y, z, radius]: Head["fruits"][number], unit: number): void {
  const from = BALL.getAttribute("position");
  const tone = screen(color);
  for (let corner = 0; corner < from.count; corner += 1) {
    const out = new THREE.Vector3().fromBufferAttribute(from, corner);
    const place = [x, y, z].map((middle, axis) => Math.round((middle + radius * out.getComponent(axis)) / unit));
    surface.corners.push(surface.add([0, 0, 0], place, -1, 0, out.multiplyScalar(127).toArray(), tone));
  }
}

const eye = { value: new THREE.Vector3() };

const LEAF_PARS = /* glsl */ `
attribute vec4 leaf;
attribute vec4 tone;
uniform vec3 uEye;
uniform float uPixelM;
`;

// Drawn together, or apart where the browser cannot.
const PLANT_FRAME = /* glsl */ `
  #ifdef USE_BATCHING
    mat4 plantFrame = batchingMatrix;
  #else
    mat4 plantFrame = instanceMatrix;
  #endif
`;

const LEAF_VERTEX = /* glsl */ `
  ${PLANT_FRAME}
  float plantSize = length(plantFrame[0].xyz);
  float full = leafLong * 32767.0 * PLANT_UNIT * plantSize / (${LEAF_PX.toFixed(1)} * uPixelM);
  float share = clamp(PLANT_SHARE * pow(full / max(distance(uEye, plantFrame[3].xyz), 1e-3), ${FEWER.toFixed(2)}), ${LEAST.toFixed(4)}, PLANT_SHARE);
  // The last ones of those that are left are just going.
  float going = 0.25 * smoothstep(1.0, 0.7, share);
  float order = leaf.w;
  float grown = leaf.w < 0.0 ? 1.0 : clamp((share - order) / max(going * share, 1e-5), 0.0, 1.0) * pow(share, ${(-LARGER).toFixed(2)});
  vec3 transformed = (leaf.xyz + position * grown) * 32767.0 * PLANT_UNIT;
`;

function leafy<T extends THREE.Material>(material: T, unit: number, coloured: boolean): T {
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, { uEye: eye, uPixelM: metresPerPixelAtOneMetre });
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", `#include <common>\n${LEAF_PARS}\nattribute float leafLong;\n${coloured ? "varying vec3 vTone;" : ""}`)
      .replace("#include <begin_vertex>", `${LEAF_VERTEX.replaceAll("PLANT_UNIT", unit.toFixed(5)).replaceAll("PLANT_SHARE", (coloured ? 1 : SHADED_SHARE).toFixed(2))}
        ${coloured ? `// No two plants of a kind are quite the same green.
        vec3 own = fract(sin(dot(plantFrame[3].xy, vec2(12.9898, 78.233))) * vec3(43758.5453, 22578.1459, 19642.3490));
        vTone = tone.rgb * (tone.rgb * (tone.rgb * 0.305306011 + 0.682171111) + 0.012522878);
        vTone = mix(vec3(dot(vTone, vec3(0.2126, 0.7152, 0.0722))), vTone, mix(0.78, 1.05, own.x));
        vTone *= mix(0.86, 1.14, own.y) * mix(vec3(1.05, 1.0, 0.95), vec3(0.95, 1.0, 1.05), own.z);` : ""}`);
    if (!coloured) return;
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vTone;")
      .replace("#include <color_fragment>", "diffuseColor.rgb = vTone;")
      // A leaf is lit as part of its crown, whichever side of it is seen.
      .replace("#include <normal_fragment_begin>", THREE.ShaderChunk.normal_fragment_begin
        .replace("float faceDirection = gl_FrontFacing ? 1.0 : - 1.0;", "float faceDirection = 1.0;"));
  };
  material.customProgramCacheKey = () => `leafy ${coloured}`;
  return material;
}

const UNIT = 0.0002;

/** All that grows: from further away a plant has fewer and larger leaves, but it is always there. */
export class Plants {
  /** A mesh for each shape and each share of its leaves. */
  readonly meshes = new THREE.Group();
  private readonly together = new Together(this.meshes);
  readonly group = this.together.group;
  readonly material = leafy(new THREE.MeshStandardMaterial({ roughness: 0.75, side: THREE.DoubleSide }), UNIT, true);
  private readonly shadow = leafy(new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking, side: THREE.DoubleSide }), UNIT, false);
  private readonly shapes = new Map<string, PlantShape | "loading">();
  private readonly whole = new Set<string>();
  private readonly drawn = new Map<PlantShape, Array<THREE.InstancedMesh | undefined>>();
  private disposed = false;
  private lastRead: Promise<void> = Promise.resolve();

  constructor(private readonly load: (file: string, part: "plant" | "sparse") => Promise<ArrayBuffer>, private readonly grew: () => void) {}

  /** Many come at the same moment, and read in one go they would stop the view. */
  private myTurn(): Promise<void> {
    this.lastRead = this.lastRead.then(() => new Promise((resolve) => setTimeout(resolve)));
    return this.lastRead;
  }

  /** Asks for the shapes that are not here yet, with all of their leaves for those that are `near`. */
  want(files: Record<string, string>, near: boolean): void {
    for (const [name, file] of Object.entries(files)) {
      if (near ? this.whole.has(name) : this.shapes.has(name)) continue;
      if (near) this.whole.add(name);
      if (!this.shapes.has(name)) this.shapes.set(name, "loading");
      this.load(file, near ? "plant" : "sparse").then(async (data) => {
        await this.myTurn();
        const before = this.shapes.get(name);
        if (this.disposed || (!near && before !== "loading")) return;
        this.shapes.set(name, readPlant(data));
        if (before !== undefined && before !== "loading") this.forget(before);
        this.grew();
      }).catch((error: unknown) => {
        if (near) this.whole.delete(name);
        if (this.shapes.get(name) === "loading") this.shapes.delete(name);
        console.warn("[plants]", error);
      });
    }
  }

  clear(): void {
    for (const shape of this.shapes.values()) if (shape !== "loading") this.forget(shape);
    this.shapes.clear();
    this.whole.clear();
  }

  private forget(shape: PlantShape): void {
    for (const mesh of this.drawn.get(shape) ?? []) {
      mesh?.removeFromParent();
      mesh?.dispose();
    }
    this.drawn.delete(shape);
    shape.dispose();
  }

  /** The eye may go `stepM` further before this is called again. What it does not see still casts its shadow. */
  update(camera: THREE.Vector3, stepM: number, lots: Iterable<{ plants: readonly Standing[]; awayM: number; seen: boolean }>): void {
    const pixelM = metresPerPixelAtOneMetre.value;
    const found = new Map<PlantShape, Array<{ seen: Standing[]; shading: Standing[] } | undefined>>();
    for (const { plants, awayM, seen } of lots) {
      if (!seen && awayM > SHADED_AWAY_M) continue;
      for (const plant of plants) {
        const shape = this.shapes.get(plant.name);
        if (shape === undefined || shape === "loading") continue;
        const tall = shape.height * plant.size;
        if (tall < SMALLEST_PX * pixelM * awayM) continue;
        const [x, y, z] = plant.at;
        const away = Math.hypot(x - camera.x, y - camera.y, z - camera.z);
        if (tall < SMALLEST_PX * pixelM * away) continue;
        let levels = found.get(shape);
        if (levels === undefined) found.set(shape, levels = []);
        const same = levels[levelAt(shape, plant.size, Math.max(0, away - stepM), pixelM)] ??= { seen: [], shading: [] };
        (seen ? same.seen : same.shading).push(plant);
      }
    }
    for (const shape of new Set([...this.drawn.keys(), ...found.keys()])) {
      const levels = found.get(shape);
      for (let level = 0; level < PLANT_LEVELS; level += 1) {
        const same = levels?.[level];
        if (same !== undefined || this.drawn.get(shape)?.[level] !== undefined) this.draw(shape, level, same?.seen ?? [], same?.shading ?? []);
      }
    }
  }

  /** The leaves go on changing while the eye moves between two updates. */
  see(camera: THREE.Vector3): void {
    eye.value.copy(camera);
    this.together.update();
  }

  private draw(shape: PlantShape, level: number, seen: readonly Standing[], shading: readonly Standing[]): void {
    let meshes = this.drawn.get(shape);
    if (meshes === undefined) this.drawn.set(shape, meshes = []);
    const shades = shape.height > SHADED_M && level < PLANT_LEVELS - 1;
    const total = seen.length + (shades ? shading.length : 0);
    let mesh = meshes[level];
    if (mesh === undefined || mesh.instanceMatrix.count < total) {
      if (total === 0) return;
      mesh?.removeFromParent();
      mesh?.dispose();
      mesh = new THREE.InstancedMesh(shape.level(level), this.material, Math.max(8, Math.ceil(total * 1.5)));
      mesh.customDepthMaterial = this.shadow;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      meshes[level] = mesh;
      this.meshes.add(mesh);
    }
    seen.forEach(({ matrix }, index) => mesh.setMatrixAt(index, matrix));
    if (shades) shading.forEach(({ matrix }, index) => mesh.setMatrixAt(seen.length + index, matrix));
    mesh.count = seen.length;
    mesh.visible = total > 0;
    mesh.instanceMatrix.needsUpdate = true;
    const { start, count } = mesh.geometry.drawRange;
    const stems = shape.leavesFrom - start;
    const shaded = stems + Math.ceil(((count - stems) * SHADED_SHARE) / 3) * 3;
    mesh.userData.shaded = { copies: shades ? total : 0, indices: shaded } satisfies Shaded;
  }

  dispose(): void {
    this.disposed = true;
    for (const meshes of this.drawn.values()) for (const mesh of meshes) mesh?.dispose();
    for (const shape of this.shapes.values()) if (shape !== "loading") shape.dispose();
    this.together.dispose();
    this.material.dispose();
    this.shadow.dispose();
  }
}

function levelAt(shape: PlantShape, size: number, awayM: number, pixelM: number): number {
  if (awayM < OUTLINED_M) return 0;
  const share = shareAt(shape.leafM * size, awayM, pixelM);
  let level = PARTS.length - 1;
  while (PARTS[level] < share) level -= 1;
  return level + 1;
}

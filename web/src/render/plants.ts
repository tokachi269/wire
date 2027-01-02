import * as THREE from "three";
import type { HouseProp } from "./houseMesh";
import { buildPlant, FEWER, LARGER, PARTS, type BuiltPlant, type Point } from "./plantBuild";
import { metresPerPagePixelAtOneMetre, pageArea } from "./thinWire";
import type { Sight } from "./sight";
import { Together, type Drawing, type Drawings } from "./together";

// A leaf as long as this many points of the picture is worth drawing by itself.
const LEAF_PX = 12;
const LEAST = 0.008;
// Of what the whole town may take (docs/city_plan.md), at least and at most, and for each pixel of the page.
const LEAF_FACES = { least: 300_000, most: 900_000, perPixel: 0.3 };
// Where there are too many, leaves grow larger and fewer no faster than this, which is not seen to happen.
const COARSER_PER_S = 0.25;
const COARSEST = 2;
// A limit that is missed by less than this is left alone, or it would be chosen for ever.
const MISSED = 0.1;
const SMALLEST_PX = 2;
const OUTLINED_M = 5;
const SHADED_M = 0.3;
// A shadow is blurred anyway, so it takes fewer and larger leaves.
const SHADED_SHARE = 0.25;
// From where less than this is left of the leaves, twigs are too thin to be seen.
const TWIGS_SHARE = 0.4;
const CHOOSING_LASTS_MS = 2;
const LOOKED_AT_ONCE = 200;
// Further away only what is in sight casts a shadow.
const SHADED_AWAY_M = 60;

/** A plant that stands somewhere. */
export interface Standing {
  name: string;
  at: Point;
  size: number;
  matrix: THREE.Matrix4;
}

/** One set of vertices, and where its parts lie in the index. */
export interface PlantParts extends Pick<BuiltPlant, "ends" | "trunksFrom" | "leavesFrom"> {
  geometry: THREE.BufferGeometry;
}

export interface PlantShape {
  height: number;
  /** How far it goes from the middle of its height. */
  reachM: number;
  leafM: number;
  plain: PlantParts;
  /** The outlines take twice the room of all the rest, and few plants are ever that near. Undefined until they are made. */
  outlined(): PlantParts | undefined;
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

/** `outline` may take its time; until it is there the plant is drawn as from a little further away, and then `grown` is called. */
export function plantShape(plain: BuiltPlant, outline: () => BuiltPlant | Promise<BuiltPlant>, grown: () => void = () => undefined): PlantShape {
  const partsOf = ({ arrays: { index, ...attributes }, ends, trunksFrom, leavesFrom }: BuiltPlant): PlantParts => {
    const geometry = new THREE.BufferGeometry();
    // All normalized: Direct3D reads no other small numbers, and the browser would convert them for every frame.
    for (const [name, array] of Object.entries(attributes)) {
      geometry.setAttribute(name, new THREE.BufferAttribute(array, name === "leafLong" ? 2 : 4, true));
    }
    geometry.setIndex(new THREE.BufferAttribute(index, 1));
    return { geometry, ends, trunksFrom, leavesFrom };
  };
  const whole = partsOf(plain);
  let outlined: PlantParts | undefined;
  let asked = false;
  let disposed = false;
  return {
    height: plain.height,
    reachM: plain.reachM,
    leafM: plain.leafM,
    plain: whole,
    outlined: () => {
      if (!asked) {
        asked = true;
        const take = (made: BuiltPlant) => {
          if (!disposed) outlined = partsOf(made);
        };
        const made = outline();
        if (made instanceof Promise) void made.then(take).then(grown, () => undefined);
        else take(made);
      }
      return outlined;
    },
    dispose: () => {
      disposed = true;
      whole.geometry.dispose();
      outlined?.geometry.dispose();
    }
  };
}

export const readPlant = (data: ArrayBuffer): PlantShape => plantShape(buildPlant(data, false), () => buildPlant(data, true));

const eye = { value: new THREE.Vector3() };
/** What a leaf is measured with: a pixel of the page, or more where there are too many leaves. */
const leafPixelM = { value: 0.001 };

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
    Object.assign(shader.uniforms, { uEye: eye, uPixelM: leafPixelM });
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

/**
 * All of the plants have the fewest leaves in common, and each part more is drawn for those alone that are
 * near enough to have it. `counts` says how many plants show each part as their largest, `share` what of it.
 */
export function partsDrawn({ ends, trunksFrom, leavesFrom }: Omit<PlantParts, "geometry">, counts: readonly number[], share = 1): Drawing["parts"] {
  const parts: Array<[number, number, number]> = [];
  const endOf = (level: number) => leavesFrom + Math.ceil(((ends[level] - leavesFrom) * share) / 3) * 3;
  let copies = counts.reduce((sum, count) => sum + count, 0);
  let start = trunksFrom;
  for (let level = ends.length - 1; level >= 0 && copies > 0; level -= 1) {
    const end = endOf(level);
    const last = parts.at(-1);
    if (last?.[2] === copies) last[1] += end - start;
    else if (end > start) parts.push([start, end - start, copies]);
    start = end;
    copies -= counts[level];
  }
  const twigs = counts.reduce((sum, count, level) => sum + (PARTS[level] > TWIGS_SHARE ? count : 0), 0);
  if (twigs > 0 && trunksFrom > 0) parts.push([0, trunksFrom, twigs]);
  return parts;
}

export interface GrownLot {
  plants: readonly Standing[];
  awayM: number;
}

/** All there are of a shape around the eye, whether it sees them or not. */
interface Around {
  plants: Standing[];
  levels: number[];
  /** Middle and reach of each. */
  spheres: Float32Array;
  /** Whether each is near enough to cast a shadow from out of sight. */
  close: boolean[];
}

const NOWHERE = new Float32Array();

/** All that grows: from further away a plant has fewer and larger leaves, but it is always there. */
export class Plants {
  /** One for each shape, and another for those of it that show the outlines of their leaves. */
  readonly meshes = new THREE.Group();
  private readonly together = new Together(this.meshes);
  readonly group = this.together.group;
  readonly material = leafy(new THREE.MeshStandardMaterial({ roughness: 0.75, side: THREE.DoubleSide }), UNIT, true);
  private readonly shadow = leafy(new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking, side: THREE.DoubleSide }), UNIT, false);
  private readonly shapes = new Map<string, PlantShape | "loading">();
  private readonly whole = new Set<string>();
  private readonly drawn = new Map<PlantShape, { plain?: THREE.InstancedMesh; outlined?: THREE.InstancedMesh }>();
  private disposed = false;
  private readonly gone = new WeakSet<PlantShape>();
  private changed = false;
  private choosing: Generator<void> | null = null;
  private readonly around = new Map<PlantShape, Around>();
  private asked: Parameters<Plants["choose"]> | null = null;
  private looked = false;
  /** By how much leaves are coarser than they would be if there were fewer, and by how much they should be. */
  private coarse = 1;
  private wanted = 1;
  private chosenFor = 1;
  private lastMs = 0;
  private aways = new Float32Array(64);
  private readonly deaf: (() => void) | undefined;
  private lastRead: Promise<void> = Promise.resolve();

  constructor(
    private readonly load: (file: string, part: "plant" | "sparse") => Promise<ArrayBuffer>,
    private readonly grew: () => void,
    private readonly build: (data: ArrayBuffer, outlined: boolean) => BuiltPlant | Promise<BuiltPlant> = buildPlant,
    private readonly sight: Sight | null = null
  ) {
    this.deaf = sight?.hear(() => { this.looked = true; });
  }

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
        const plain = await this.build(data, false);
        await this.myTurn();
        const before = this.shapes.get(name);
        if (this.disposed || (!near && before !== "loading")) return;
        this.shapes.set(name, plantShape(plain, () => this.build(data, true), this.grew));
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
    this.gone.add(shape);
    this.changed = true;
    for (const mesh of Object.values(this.drawn.get(shape) ?? {})) {
      mesh.removeFromParent();
      mesh.dispose();
    }
    this.drawn.delete(shape);
    this.around.delete(shape);
    shape.dispose();
  }

  /** Something drawn as the plants are, to have their shaders made before there are any. */
  sample(shape: THREE.BufferGeometry): THREE.Mesh {
    const mesh = new THREE.Mesh(shape, this.material);
    mesh.customDepthMaterial = this.shadow;
    return mesh;
  }

  /**
   * The eye may go `stepM` further before this is called again.
   * All of it takes longer than a frame may, so `see` goes on with what is not done after `lastsMs`.
   */
  update(camera: THREE.Vector3, stepM: number, lots: Iterable<GrownLot>, lastsMs = Infinity): void {
    this.asked = [camera.clone(), stepM, lots];
    this.choosing = this.choose(...this.asked);
    this.goOn(lastsMs);
  }

  private goOn(lastsMs: number): void {
    const from = performance.now();
    while (this.choosing !== null && performance.now() - from < lastsMs) {
      if (!this.choosing.next().done) continue;
      this.choosing = null;
      this.looked = true;
    }
  }

  private *choose(camera: THREE.Vector3, stepM: number, lots: Iterable<GrownLot>): Generator<void> {
    const pixelM = metresPerPagePixelAtOneMetre.value;
    // While the leaves are still on their way to be coarser there have to be enough of them.
    this.chosenFor = Math.min(this.coarse, this.wanted);
    const leafM = pixelM * this.chosenFor;
    const found = new Map<PlantShape, Around>();
    let looked = 0;
    for (const { plants, awayM } of lots) {
      looked += plants.length;
      if (looked > LOOKED_AT_ONCE) {
        looked = 0;
        yield;
      }
      for (const plant of plants) {
        const shape = this.shapes.get(plant.name);
        if (shape === undefined || shape === "loading") continue;
        const tall = shape.height * plant.size;
        if (tall < SMALLEST_PX * pixelM * awayM) continue;
        const [x, y, z] = plant.at;
        const away = Math.hypot(x - camera.x, y - camera.y, z - camera.z);
        if (tall < SMALLEST_PX * pixelM * away) continue;
        let around = found.get(shape);
        if (around === undefined) found.set(shape, around = { plants: [], levels: [], close: [], spheres: NOWHERE });
        around.plants.push(plant);
        around.levels.push(levelAt(shape, plant.size, Math.max(0, away - stepM), leafM, OUTLINED_M / this.chosenFor ** 2));
        around.close.push(awayM <= SHADED_AWAY_M);
      }
    }
    for (const shape of new Set([...this.drawn.keys(), ...found.keys()])) {
      // One that is gone since then has no mesh to be drawn with.
      if (this.gone.has(shape)) continue;
      const around = found.get(shape) ?? { plants: [], levels: [], close: [], spheres: NOWHERE };
      this.place(shape, around);
      this.around.set(shape, around);
      this.drawSeen(shape);
      yield;
    }
  }

  /** Finds how coarse the leaves have to be for the whole of them to stay within what they may take. */
  private weigh(): void {
    let faces = 0;
    for (const mesh of this.meshes.children as THREE.InstancedMesh[]) {
      if (mesh.visible) for (const [, corners, copies] of (mesh.userData.drawings as Drawings).seen.parts) faces += corners * copies / 3;
    }
    const limit = THREE.MathUtils.clamp(LEAF_FACES.perPixel * pageArea.value, LEAF_FACES.least, LEAF_FACES.most);
    const wanted = THREE.MathUtils.clamp(this.chosenFor * Math.sqrt(faces / limit), 1, COARSEST);
    if (Math.abs(wanted / this.wanted - 1) > MISSED || (wanted === 1 && this.wanted !== 1)) this.wanted = wanted;
  }

  /** Which are around changes far less often than which are seen. */
  private place(shape: PlantShape, around: Around): void {
    const { plants } = around;
    const before = this.around.get(shape);
    if (before?.plants.length === plants.length && plants.every((plant, index) => plant === before.plants[index])) {
      around.spheres = before.spheres;
      return;
    }
    around.spheres = new Float32Array(plants.length * 4);
    plants.forEach(({ at, size }, index) =>
      around.spheres.set([at[0], at[1], at[2] + size * shape.height / 2, size * shape.reachM], index * 4));
    let meshes = this.drawn.get(shape);
    if (meshes === undefined) this.drawn.set(shape, meshes = {});
    let matrices = meshes.plain?.instanceMatrix;
    if (matrices === undefined || matrices.count < plants.length) {
      matrices = new THREE.InstancedBufferAttribute(new Float32Array(16 * Math.max(8, Math.ceil(plants.length * 1.5))), 16);
    }
    plants.forEach(({ matrix }, index) => matrices.set(matrix.elements, index * 16));
    matrices.needsUpdate = true;
    for (const kind of ["plain", "outlined"] as const) {
      const parts = kind === "plain" ? shape.plain : meshes.outlined && shape.outlined();
      if (parts === undefined) continue;
      const mesh = meshes[kind] ?? this.makeMesh(parts.geometry);
      meshes[kind] = mesh;
      mesh.instanceMatrix = matrices;
      mesh.count = plants.length;
    }
  }

  private makeMesh(geometry: THREE.BufferGeometry): THREE.InstancedMesh {
    const mesh = new THREE.InstancedMesh(geometry, this.material, 0);
    mesh.customDepthMaterial = this.shadow;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.visible = false;
    this.meshes.add(mesh);
    return mesh;
  }

  private drawSeen(shape: PlantShape): void {
    const { plants, levels, close, spheres } = this.around.get(shape)!;
    const meshes = this.drawn.get(shape);
    if (meshes?.plain === undefined) return;
    const outlined = levels.includes(OUTLINED) ? shape.outlined() : undefined;
    const seen: number[][] = Array.from({ length: OUTLINED + 1 }, () => []);
    const shaded: number[][] = Array.from({ length: OUTLINED + 1 }, () => []);
    if (this.aways.length < plants.length) this.aways = new Float32Array(2 * plants.length);
    this.sight?.look(spheres, plants.length, this.aways);
    const casts = shape.height > SHADED_M;
    for (let index = 0; index < plants.length; index += 1) {
      const level = levels[index] === OUTLINED && outlined === undefined ? 0 : levels[index];
      const sees = this.sight === null || this.aways[index] >= 0;
      if (sees) seen[level].push(index);
      if ((sees || close[index]) && casts && level !== PARTS.length - 1) shaded[level].push(index);
    }
    if (outlined !== undefined && meshes.outlined === undefined) {
      meshes.outlined = this.makeMesh(outlined.geometry);
      meshes.outlined.instanceMatrix = meshes.plain.instanceMatrix;
      meshes.outlined.count = plants.length;
    }
    this.draw(meshes.plain, shape.plain, seen.slice(0, OUTLINED), shaded.slice(0, OUTLINED));
    if (meshes.outlined !== undefined) this.draw(meshes.outlined, outlined, [seen[OUTLINED]], [shaded[OUTLINED]]);
  }

  /** The leaves go on changing while the eye moves between two updates. */
  see(camera: THREE.Vector3): void {
    eye.value.copy(camera);
    this.goOn(CHOOSING_LASTS_MS);
    if (this.looked) {
      for (const shape of this.around.keys()) this.drawSeen(shape);
      if (this.choosing === null) this.weigh();
    }
    this.looked = false;
    const now = performance.now();
    const step = COARSER_PER_S * Math.min(0.1, (now - this.lastMs) / 1000);
    this.lastMs = now;
    this.coarse = THREE.MathUtils.clamp(this.wanted, this.coarse * (1 - step), this.coarse * (1 + step));
    leafPixelM.value = metresPerPagePixelAtOneMetre.value * this.coarse;
    if (this.choosing === null && this.asked !== null && Math.min(this.coarse, this.wanted) !== this.chosenFor &&
      (this.coarse === this.wanted || this.wanted < this.chosenFor)) this.choosing = this.choose(...this.asked);
    if (this.changed) this.together.update();
    this.changed = false;
  }

  private draw(mesh: THREE.InstancedMesh, parts: PlantParts | undefined, seen: number[][], shaded: number[][]): void {
    const shown = parts !== undefined && (seen.some(({ length }) => length > 0) || shaded.some(({ length }) => length > 0));
    if (shown || mesh.visible) this.changed = true;
    mesh.visible = shown;
    if (!shown) return;
    const drawing = (levels: number[][], share?: number): Drawing =>
      ({ copies: levels.flat(), parts: partsDrawn(parts, PARTS.map((_, level) => levels[level]?.length ?? 0), share) });
    mesh.userData.drawings = { seen: drawing(seen), shaded: drawing(shaded, SHADED_SHARE) } satisfies Drawings;
  }

  dispose(): void {
    this.disposed = true;
    this.deaf?.();
    for (const meshes of this.drawn.values()) for (const mesh of Object.values(meshes)) mesh.dispose();
    for (const shape of this.shapes.values()) if (shape !== "loading") shape.dispose();
    this.together.dispose();
    this.material.dispose();
    this.shadow.dispose();
  }
}

// Behind the parts without outlines.
const OUTLINED = PARTS.length;

function levelAt(shape: PlantShape, size: number, awayM: number, pixelM: number, outlinedM: number): number {
  if (awayM < outlinedM) return OUTLINED;
  const share = shareAt(shape.leafM * size, awayM, pixelM);
  let level = PARTS.length - 1;
  while (PARTS[level] < share) level -= 1;
  return level;
}

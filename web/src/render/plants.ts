import * as THREE from "three";
import type { HouseProp } from "./houseMesh";
import { buildPlant, FEWER, LARGER, PARTS, PLANT_LEVELS, type BuiltPlant, type Point } from "./plantBuild";
import { metresPerPixelAtOneMetre } from "./thinWire";
import { Together, type Shaded } from "./together";

// A leaf as long as this many points of the picture is worth drawing by itself.
const LEAF_PX = 9;
const LEAST = 0.008;
const SMALLEST_PX = 2;
const OUTLINED_M = 7;
const SHADED_M = 0.3;
// A shadow is blurred anyway, so it takes fewer and larger leaves.
const SHADED_SHARE = 0.25;
const SHADED_AWAY_M = 60;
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

/** `outline` may take its time; until it is there the plant is drawn as from a little further away, and then `grown` is called. */
export function plantShape(plain: BuiltPlant, outline: () => BuiltPlant | Promise<BuiltPlant>, grown: () => void = () => undefined): PlantShape {
  const geometryOf = ({ arrays: { index, ...attributes } }: BuiltPlant) => {
    const geometry = new THREE.BufferGeometry();
    // All normalized: Direct3D reads no other small numbers, and the browser would convert them for every frame.
    for (const [name, array] of Object.entries(attributes)) {
      geometry.setAttribute(name, new THREE.BufferAttribute(array, name === "leafLong" ? 2 : 4, true));
    }
    geometry.setIndex(new THREE.BufferAttribute(index, 1));
    return geometry;
  };
  const whole = geometryOf(plain);
  const parts = plain.draws.map(([first, count]) => {
    const geometry = new THREE.BufferGeometry();
    for (const [name, attribute] of Object.entries(whole.attributes)) geometry.setAttribute(name, attribute);
    geometry.setIndex(whole.index);
    geometry.setDrawRange(first, count);
    return geometry;
  });
  let outlined: THREE.BufferGeometry | undefined;
  let asked = false;
  let disposed = false;
  const near = () => {
    if (!asked) {
      asked = true;
      const take = (made: BuiltPlant) => {
        if (disposed) return;
        outlined = geometryOf(made);
        outlined.setDrawRange(...made.draws[0]);
      };
      const made = outline();
      if (made instanceof Promise) void made.then(take).then(grown, () => undefined);
      else take(made);
    }
    return outlined ?? parts[0];
  };
  const { height, leafM, leavesFrom } = plain;
  return {
    height, leafM, leavesFrom,
    level: (at) => at === 0 ? near() : parts[at - 1],
    dispose: () => {
      disposed = true;
      for (const geometry of [outlined, ...parts]) geometry?.dispose();
    }
  };
}

export const readPlant = (data: ArrayBuffer): PlantShape => plantShape(buildPlant(data, false), () => buildPlant(data, true));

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
  /** What each mesh shows, the seen ones first. */
  private readonly standing = new WeakMap<THREE.InstancedMesh, { plants: readonly Standing[]; seen: number }>();
  private disposed = false;
  private changed = false;
  private lastRead: Promise<void> = Promise.resolve();

  constructor(
    private readonly load: (file: string, part: "plant" | "sparse") => Promise<ArrayBuffer>,
    private readonly grew: () => void,
    private readonly build: (data: ArrayBuffer, outlined: boolean) => BuiltPlant | Promise<BuiltPlant> = buildPlant
  ) {}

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
    this.changed = true;
    for (const mesh of this.drawn.get(shape) ?? []) {
      mesh?.removeFromParent();
      mesh?.dispose();
    }
    this.drawn.delete(shape);
    shape.dispose();
  }

  /** Something drawn as the plants are, to have their shaders made before there are any. */
  sample(shape: THREE.BufferGeometry): THREE.Mesh {
    const mesh = new THREE.Mesh(shape, this.material);
    mesh.customDepthMaterial = this.shadow;
    return mesh;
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
    if (this.changed) this.together.update();
    this.changed = false;
  }

  private draw(shape: PlantShape, level: number, seen: readonly Standing[], shading: readonly Standing[]): void {
    let meshes = this.drawn.get(shape);
    if (meshes === undefined) this.drawn.set(shape, meshes = []);
    const shades = shape.height > SHADED_M && level < PLANT_LEVELS - 1;
    const total = seen.length + (shades ? shading.length : 0);
    let mesh = meshes[level];
    const geometry = shape.level(level);
    const plants = shades ? [...seen, ...shading] : seen;
    const before = mesh === undefined ? undefined : this.standing.get(mesh);
    if (mesh?.geometry === geometry && before!.seen === seen.length && before!.plants.length === plants.length &&
      plants.every((plant, index) => plant === before!.plants[index])) return;
    this.changed = true;
    if (mesh === undefined || mesh.instanceMatrix.count < total) {
      if (total === 0) return;
      mesh?.removeFromParent();
      mesh?.dispose();
      mesh = new THREE.InstancedMesh(geometry, this.material, Math.max(8, Math.ceil(total * 1.5)));
      mesh.customDepthMaterial = this.shadow;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      meshes[level] = mesh;
      this.meshes.add(mesh);
    }
    mesh.geometry = geometry;
    this.standing.set(mesh, { plants, seen: seen.length });
    plants.forEach(({ matrix }, index) => mesh.setMatrixAt(index, matrix));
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

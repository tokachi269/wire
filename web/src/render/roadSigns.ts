import * as THREE from "three";
import { drawnFirstAs } from "./standIns";
import type { SignData } from "../roadside";
import { SUBURB, type StreetConditions } from "../street_conditions";
import { loadGltfScene } from "./modelAssets";
import roadSignsUrl from "../assets/road/road_signs.glb?url";

export type SignModels = ReadonlyMap<string, readonly THREE.Mesh[]>;

interface Board {
  /** From its middle to its lower and upper edge. */
  low: number;
  high: number;
  /** The ribs on its back, where it is held to a post or a pole. */
  ribs: readonly number[];
  bends?: boolean;
}

const STOP: Board = { low: 0.352, high: 0.352, ribs: [0.252, -0.068], bends: true };
const DISC: Board = { low: 0.3, high: 0.3, ribs: [0.13, -0.13], bends: true };
const ARROW: Board = { low: 0.175, high: 0.175, ribs: [0.1, -0.1] };

// As drawn in tools/blender/road_signs.py.
const BOARDS = {
  stop_board: STOP,
  stop_board_old: STOP,
  speed_30: DISC,
  no_parking: DISC,
  no_entry: DISC,
  one_way: ARROW,
  one_way_right: ARROW,
  crossing: { low: 0.337, high: 0.337, ribs: [0.06, -0.2] },
  school: { low: 0.318, high: 0.318, ribs: [0.09, -0.09] },
  both_ways: { low: 0.065, high: 0.065, ribs: [0] },
  care: { low: 0.225, high: 0.225, ribs: [0.14, -0.14] }
} satisfies Record<string, Board>;
type BoardName = keyof typeof BOARDS;

const POST_RADIUS_M = 0.03025;
const POST_TOP_M = 2.6;
const MIRROR_POST_RADIUS_M = 0.03815;
const MIRROR_POST_TOP_M = 2.75;
const MIRROR_RADIUS_M = 0.422;
const OFFSET_M = 0.3;
// A pole may be wrapped in an advertisement or ribbed against bills.
const WRAP_M = 0.012;
// docs/road/street_design.md: the lowest a board beside a road may hang.
const LOWEST_M = 1.8;
const MIRROR_LOWEST_M = 2.0;
const BETWEEN_M = 0.03;
// From July 2017 the board says STOP as well.
const STOP_SINCE = 2017.5;

/** The material of what is printed, which the sun takes the colour from. */
const FACE = "sign_face";
export const isPrinted = (material: THREE.Material): boolean => material.name === FACE;

const FADE = /* glsl */ `
  #ifdef USE_COLOR
    float old = vColor.r;
    float red = smoothstep(0.08, 0.40, diffuseColor.r - max(diffuseColor.g, diffuseColor.b));
    float blue = smoothstep(0.04, 0.22, diffuseColor.b - diffuseColor.r);
    float yellow = smoothstep(0.10, 0.45, min(diffuseColor.r, diffuseColor.g) - diffuseColor.b);
    // One side of a sheet has had more sun than the other.
    float worn = 0.5 + 0.5 * sin(dot(vMapUv, vec2(cos(vColor.g * 6.3), sin(vColor.g * 6.3))) * 7.0 + vColor.g * 40.0);
    float gone = clamp(old * (1.05 + 0.2 * worn), 0.0, 1.0);
    vec3 pale = mix(vec3(0.60, 0.14, 0.15), vec3(0.72, 0.42, 0.36), smoothstep(0.62, 1.0, gone));
    diffuseColor.rgb = mix(diffuseColor.rgb, pale, red * gone);
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.20, 0.36, 0.52), blue * gone * 0.7);
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.70, 0.56, 0.24), yellow * gone * 0.5);
    diffuseColor.rgb *= mix(vec3(1.0), vec3(0.82, 0.80, 0.74), old);
  #endif`;

function fades<T extends THREE.Material>(material: T): T {
  material.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace("#include <color_fragment>", FADE);
  };
  return material;
}

/** The parts of each model, z up. */
export function readRoadSigns(scene: THREE.Object3D): SignModels {
  const models = new Map<string, THREE.Mesh[]>();
  const seen = new Set<THREE.Material>();
  scene.updateMatrixWorld(true);
  for (const model of [...scene.children]) {
    const parts: THREE.Mesh[] = [];
    model.traverse((node) => {
      if (!(node instanceof THREE.Mesh)) return;
      node.geometry.applyMatrix4(node.matrixWorld).rotateX(Math.PI / 2);
      const material = node.material as THREE.MeshStandardMaterial;
      // Front and back of a sheet are so close that from afar either would show through the other.
      material.side = THREE.FrontSide;
      if (material.map !== null) material.map.anisotropy = 8;
      if (isPrinted(material) && !seen.has(material)) {
        seen.add(material);
        drawnFirstAs(fades(material), fades(new THREE.MeshLambertMaterial({ map: material.map, side: material.side })));
      }
      parts.push(node);
    });
    models.set(model.name, parts);
  }
  return models;
}

export async function loadRoadSigns(): Promise<SignModels> {
  try {
    return readRoadSigns(await loadGltfScene(roadSignsUrl));
  } catch (error) {
    console.warn("[road] signs unavailable:", error);
    return new Map();
  }
}

/** Between -1 and 1, always the same for the same sign. */
function chance(seed: number, salt: number): number {
  const value = Math.sin(seed * 127.1 + salt * 311.7) * 43758.5453;
  return (value - Math.floor(value)) * 2 - 1;
}

const share = (seed: number, salt: number) => chance(seed, salt) * 0.5 + 0.5;

export interface PlacedSign {
  place: THREE.Matrix4;
  /** 0 as printed, 1 pale. */
  faded: number;
  seed: number;
}

const moved = (x: number, y: number, z: number) => new THREE.Matrix4().makeTranslation(x, y, z);
const turned = (angle: number) => new THREE.Matrix4().makeRotationZ(angle);
const scaled = (x: number, y: number, z: number) => new THREE.Matrix4().makeScale(x, y, z);
const chain = (...steps: THREE.Matrix4[]) => steps.reduce((all, step) => all.multiply(step), new THREE.Matrix4());

/** What hangs on a post for each use, the lowest first. */
function boardsFor({ use, seed }: SignData): BoardName[] {
  const pick = share(seed, 11);
  switch (use) {
    case "stop": return pick < 0.8 ? ["stop_board"] : ["no_parking", "stop_board"];
    case "street": return pick < 0.4 ? ["no_parking", "speed_30"] : pick < 0.66 ? ["speed_30"] : pick < 0.88 ? ["no_parking"] : ["school"];
    case "main_road": return pick < 0.5 ? ["both_ways", "no_parking"] : pick < 0.85 ? ["no_parking"] : ["school"];
    case "one_way": return ["one_way_right"];
    case "no_entry_left":
    case "no_entry_right": return ["no_entry"];
    case "crosswalk":
    case "crosswalk_beyond": return ["crossing"];
    case "mirror_ahead":
    case "mirror_bend": return [];
  }
}

const isMirror = ({ use }: SignData) => use === "mirror_ahead" || use === "mirror_bend";

export function placeSigns(signs: readonly SignData[], conditions: StreetConditions = SUBURB): Map<string, PlacedSign[]> {
  const places = new Map<string, PlacedSign[]>();
  const put = (model: string, place: THREE.Matrix4, faded = 0, seed = 0): void => {
    const found = places.get(model);
    if (found === undefined) places.set(model, [{ place, faded, seed }]);
    else found.push({ place, faded, seed });
  };
  const groups = new Map<string, SignData[]>();
  for (const sign of signs) {
    const key = sign.at.map((value) => value.toFixed(2)).join();
    const found = groups.get(key);
    if (found === undefined) groups.set(key, [sign]);
    else found.push(sign);
  }
  for (const group of groups.values()) {
    // What was put up first keeps the place everyone reads.
    const boards = group.filter((sign) => !isMirror(sign)).sort((a, b) => a.seed - b.seed);
    const mirror = group.find(isMirror);
    const heights: Array<{ sign: SignData; name: BoardName; heightM: number }> = [];
    let lowestM = LOWEST_M + 0.1 * share(group[0].seed, 12);
    const mirrorScale = mirror === undefined ? 0 : share(mirror.seed, 13) < 0.6 ? 0.75 : 1;
    if (mirror !== undefined) lowestM = MIRROR_LOWEST_M + 2 * MIRROR_RADIUS_M * mirrorScale + 0.1;
    for (const sign of boards) {
      for (const name of boardsFor(sign)) {
        const { low, high } = BOARDS[name];
        heights.push({ sign, name, heightM: lowestM + low });
        lowestM += low + high + BETWEEN_M;
      }
    }
    const [{ at, outward, poleRadiusM, onPlot, seed }] = mirror === undefined ? boards : [mirror];
    const postRadiusM = mirror === undefined ? POST_RADIUS_M : MIRROR_POST_RADIUS_M;
    const onPole = poleRadiusM > 0;
    const topM = Math.max(boards.length === 0 ? 0 : lowestM - 0.02,
      mirror === undefined ? 0 : MIRROR_LOWEST_M + MIRROR_RADIUS_M * mirrorScale + 0.24);
    // The frame of what holds the boards at a height, x out of the plot's way.
    let stands = moved(...at);
    if (!onPole) {
      // Along the road or over it. A post leaning the other way would reach into the house.
      if (onPlot && share(seed, 25) < 0.55) {
        // Poured behind the kerb, so that the post is near its edge.
        const wide = 0.85 + 0.4 * share(seed, 26);
        put("footing", chain(stands, turned(Math.atan2(outward[1], outward[0]) + 0.05 * chance(seed, 27)),
          moved(0.18 * wide - 0.055, 0.04 * chance(seed, 28), 0), scaled(wide, wide * (0.85 + 0.4 * share(seed, 29)), 1)));
      }
      const away = Math.atan2(outward[1], outward[0]) + Math.PI + chance(seed, 2) * Math.PI / 2;
      const lean = (rad: number) => new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(-Math.sin(away), Math.cos(away), 0), rad);
      stands.multiply(lean(0.008 + 0.055 * Math.abs(chance(seed, 3)) ** 3));
      const [post, postTopM] = mirror === undefined ? ["sign_post", POST_TOP_M] as const : ["mirror_post", MIRROR_POST_TOP_M] as const;
      const shape = share(seed, 14);
      if (shape < 0.16 && mirror === undefined) {
        const inward = Math.atan2(outward[1], outward[0]);
        put(`${post}_offset`, chain(stands, turned(inward), scaled(1, 1, topM / postTopM)));
        stands = chain(stands, moved(Math.cos(inward) * OFFSET_M, Math.sin(inward) * OFFSET_M, 0));
      } else if (shape > 0.96) {
        // A wheel folded it over at the foot.
        const kinkM = 0.28 + 0.2 * share(seed, 15);
        put(post, chain(stands, scaled(1, 1, kinkM / postTopM)));
        stands = chain(stands, moved(0, 0, kinkM), lean(0.12 + 0.12 * share(seed, 16)), moved(0, 0, -kinkM));
        put(post, chain(stands, moved(0, 0, kinkM - 0.004), scaled(1, 1, (topM - kinkM) / postTopM)));
      } else {
        put(post, chain(stands, scaled(1, 1, topM / postTopM)));
      }
    }
    const hold = (heightM: number, facing: number): void => {
      if (onPole) put("sign_band", chain(stands, moved(0, 0, heightM), scaled(poleRadiusM + 0.003, poleRadiusM + 0.003, 1)));
      else put("sign_clamp", chain(stands, turned(facing), moved(0, 0, heightM), scaled(postRadiusM / POST_RADIUS_M, 1, 1)));
    };
    const hang = (name: BoardName, own: number, heightM: number, facing: number, order: number): void => {
      const board: Board = BOARDS[name];
      const ageYears = share(own, 4 + order * 20) * (30 - 14 * conditions.upkeep);
      const face = name === "stop_board" && conditions.now - ageYears < STOP_SINCE ? "stop_board_old" : name;
      const bent = board.bends === true && share(own, 6 + order * 20) > 0.95 - 0.03 * (1 - conditions.upkeep);
      // Some hang to one side of the post, clear of the wheels or of a wall.
      const aside = share(own, 7) < 0.14 ? 0.11 * Math.sign(chance(own, 8)) : 0;
      put(bent ? `${face}_bent` : face, chain(stands, turned(facing), moved((onPole ? poleRadiusM + WRAP_M : postRadiusM) - POST_RADIUS_M, aside, heightM),
        new THREE.Matrix4().makeRotationX(chance(own, 5 + order * 20) * 0.035)), THREE.MathUtils.smoothstep(ageYears, 7, 27), own);
      for (const rib of board.ribs) hold(heightM + rib, facing);
    };
    heights.forEach(({ sign, name, heightM }, order) => {
      // An arrow shows its way along the road only to who looks across it.
      const toward = sign.use === "one_way"
        ? [sign.toward[0] * 0.6 - sign.outward[0], sign.toward[1] * 0.6 - sign.outward[1]] : sign.toward;
      // Nobody sets a board dead square to the road.
      hang(name, sign.seed, heightM, Math.atan2(toward[1], toward[0]) + chance(sign.seed, 1) * 0.07, order);
    });
    if (mirror === undefined) continue;
    const own = mirror.seed;
    const facing = Math.atan2(mirror.toward[1], mirror.toward[0]);
    const middleM = MIRROR_LOWEST_M + MIRROR_RADIUS_M * mirrorScale;
    const outM = onPole ? poleRadiusM + WRAP_M - postRadiusM : 0;
    const yaws = mirror.glasses.map((angle) => Math.atan2(Math.sin(angle - facing), Math.cos(angle - facing))).sort((a, b) => a - b);
    const head = (sideM: number, angle: number, salt: number) => put("mirror", chain(stands, turned(facing), moved(outM, sideM, middleM),
      turned(angle + chance(own, salt + 3) * 0.04), new THREE.Matrix4().makeRotationY(0.07 + 0.05 * share(own, salt)), scaled(mirrorScale, mirrorScale, mirrorScale)));
    if (yaws.length > 1) {
      const sideM = MIRROR_RADIUS_M * mirrorScale + 0.05;
      put("mirror_bar", chain(stands, turned(facing), moved(outM, 0, middleM), scaled(1, 2 * sideM, 1)));
      head(-sideM, yaws[0], 20);
      head(sideM, yaws[1], 21);
    } else {
      head(0, yaws[0] ?? 0, 20);
    }
    for (const z of [0.14, -0.14]) hold(middleM + z * mirrorScale, facing);
    if (share(own, 22) < 0.5) hang("care", own, MIRROR_LOWEST_M - 0.1 - BOARDS.care.high, facing, 3);
  }
  return places;
}

export function buildSigns(signs: readonly SignData[], models: SignModels): THREE.InstancedMesh[] {
  const meshes: THREE.InstancedMesh[] = [];
  for (const [model, places] of placeSigns(signs)) {
    for (const part of models.get(model) ?? []) {
      const mesh = new THREE.InstancedMesh(part.geometry, part.material, places.length);
      const fading = isPrinted(part.material as THREE.Material);
      places.forEach(({ place, faded, seed }, index) => {
        mesh.setMatrixAt(index, place);
        if (fading) mesh.setColorAt(index, new THREE.Color(faded, share(seed, 9), 0));
      });
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      meshes.push(mesh);
    }
  }
  return meshes;
}

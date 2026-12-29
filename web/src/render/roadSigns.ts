import * as THREE from "three";
import type { SignData } from "../roadside";
import { SUBURB, type StreetConditions } from "../street_conditions";
import { loadGltfScene } from "./modelAssets";
import roadSignsUrl from "../assets/road/road_signs.glb?url";

export type SignModels = ReadonlyMap<string, readonly THREE.Mesh[]>;

const POST_RADIUS_M = 0.03025;
const BOARD_MIDDLE_M = 2.3;
// From July 2017 the board says STOP as well.
const STOP_SINCE = 2017.5;
// Both ribs of the board, where a band holds it to a pole.
const BAND_HEIGHTS_M = [2.504, 2.184];

// The instance colour carries how far the board has faded. Only the red does.
function fadeRed(material: THREE.MeshStandardMaterial): void {
  material.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace("#include <color_fragment>", `
      #ifdef USE_COLOR
        float red = smoothstep(0.1, 0.45, diffuseColor.r - diffuseColor.g);
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.62, 0.15, 0.17), red * vColor.r);
      #endif`);
  };
}

/** The parts of each model, z up and standing on the ground. */
export function readRoadSigns(scene: THREE.Object3D): SignModels {
  const models = new Map<string, THREE.Mesh[]>();
  scene.updateMatrixWorld(true);
  for (const model of [...scene.children]) {
    const parts: THREE.Mesh[] = [];
    model.traverse((node) => {
      if (!(node instanceof THREE.Mesh)) return;
      node.geometry.applyMatrix4(node.matrixWorld).rotateX(Math.PI / 2);
      const material = node.material as THREE.MeshStandardMaterial;
      if (material.map !== null) {
        material.map.anisotropy = 8;
        fadeRed(material);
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

export interface PlacedSign {
  place: THREE.Matrix4;
  /** 0 as printed, 1 pale. */
  faded: number;
}

export function placeSigns(signs: readonly SignData[], conditions: StreetConditions = SUBURB): Map<string, PlacedSign[]> {
  const places = new Map<string, PlacedSign[]>();
  const put = (model: string, place: THREE.Matrix4, faded = 0): void => {
    const found = places.get(model);
    if (found === undefined) places.set(model, [{ place, faded }]);
    else found.push({ place, faded });
  };
  for (const { at, toward, outward, poleRadiusM, seed } of signs) {
    const ageYears = (chance(seed, 4) * 0.5 + 0.5) * (26 - 12 * conditions.upkeep);
    const board = conditions.now - ageYears < STOP_SINCE ? "stop_board_old" : "stop_board";
    const faded = THREE.MathUtils.smoothstep(ageYears, 8, 30);
    const stands = new THREE.Matrix4().makeTranslation(...at);
    // Nobody sets a post dead upright or a board dead square to the road.
    const turn = Math.atan2(toward[1], toward[0]) + chance(seed, 1) * 0.07;
    const facing = new THREE.Matrix4().makeRotationZ(turn)
      .multiply(new THREE.Matrix4().makeTranslation(0, 0, BOARD_MIDDLE_M))
      .multiply(new THREE.Matrix4().makeRotationX(chance(seed, 5) * 0.035))
      .multiply(new THREE.Matrix4().makeTranslation(0, 0, -BOARD_MIDDLE_M));
    if (poleRadiusM > 0) {
      put(board, stands.clone().multiply(facing)
        .multiply(new THREE.Matrix4().makeTranslation(poleRadiusM - POST_RADIUS_M, 0, 0)), faded);
      for (const heightM of BAND_HEIGHTS_M) {
        put("sign_band", stands.clone().multiply(new THREE.Matrix4().makeTranslation(0, 0, heightM))
          .multiply(new THREE.Matrix4().makeScale(poleRadiusM + 0.003, poleRadiusM + 0.003, 1)));
      }
      continue;
    }
    // Along the road or over it. A post leaning the other way would reach into the house.
    const away = Math.atan2(outward[1], outward[0]) + Math.PI + chance(seed, 2) * Math.PI / 2;
    const leanRad = 0.008 + 0.055 * Math.abs(chance(seed, 3)) ** 3;
    stands.multiply(new THREE.Matrix4().makeRotationAxis(
      new THREE.Vector3(-Math.sin(away), Math.cos(away), 0), leanRad));
    put("sign_post", stands.clone());
    put(board, stands.clone().multiply(facing), faded);
  }
  return places;
}

export function buildSigns(signs: readonly SignData[], models: SignModels): THREE.InstancedMesh[] {
  const meshes: THREE.InstancedMesh[] = [];
  for (const [model, places] of placeSigns(signs)) {
    for (const part of models.get(model) ?? []) {
      const mesh = new THREE.InstancedMesh(part.geometry, part.material, places.length);
      const fades = (part.material as THREE.MeshStandardMaterial).map !== null;
      places.forEach(({ place, faded }, index) => {
        mesh.setMatrixAt(index, place);
        if (fades) mesh.setColorAt(index, new THREE.Color(faded, 0, 0));
      });
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      meshes.push(mesh);
    }
  }
  return meshes;
}

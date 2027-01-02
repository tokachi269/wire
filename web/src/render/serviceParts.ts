import * as THREE from "three";
import serviceFittingsUrl from "../assets/service_fittings.glb?url";
import { loadGltfScene } from "./modelAssets";
import { Together, type Outlook } from "./together";

const CELL_M = 32;
/** From where parts this small are no more than a dot. */
export const PARTS_SEEN_M = 60;

/** What there is of each kind, x along the way it faces and z up. */
export type ServiceModels = ReadonlyMap<string, readonly THREE.BufferGeometry[]>;

export function readServiceModels(scene: THREE.Object3D): ServiceModels {
  const models = new Map<string, THREE.BufferGeometry[]>();
  scene.updateMatrixWorld(true);
  scene.traverse((node) => {
    if (!(node instanceof THREE.Mesh)) return;
    const geometry = (node.geometry as THREE.BufferGeometry).applyMatrix4(node.matrixWorld).rotateX(Math.PI / 2);
    const kind = node.name.replace(/_\d+$/, "");
    models.set(kind, [...(models.get(kind) ?? []), geometry]);
  });
  return models;
}

export async function loadServiceModels(): Promise<ServiceModels> {
  try {
    return readServiceModels(await loadGltfScene(serviceFittingsUrl));
  } catch (error) {
    console.warn("[wire] service fittings unavailable:", error);
    return new Map();
  }
}

/** Always the same for the same house, so that nothing changes its make when it is drawn again. */
export function numberOf(key: string): number {
  let value = 2166136261;
  for (let index = 0; index < key.length; index += 1) value = Math.imul(value ^ key.charCodeAt(index), 16777619);
  return (value ^ (value >>> 15)) >>> 0;
}

export function placeOf(pose: Float64Array): THREE.Matrix4 {
  const along = new THREE.Vector3(pose[3], pose[4], pose[5]);
  const side = new THREE.Vector3(pose[6], pose[7], pose[8]).cross(along).normalize();
  const up = new THREE.Vector3().crossVectors(along, side);
  return new THREE.Matrix4().makeBasis(along, side, up).setPosition(pose[0], pose[1], pose[2]);
}

export const partCoat = () => new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.55, metalness: 0.1 });

/** One thing at its place. The pose is where it is, the way it faces, and its upper side. */
export interface PlacedPart { key: string; kind: string; pose: Float64Array; scale?: readonly [number, number, number] }

interface Cell {
  parts: readonly PlacedPart[];
  /** Where each shape stands here, made when it is first seen. */
  places: Map<THREE.BufferGeometry, number[]> | null;
}

/** The small things that hold the lines to the houses, drawn only where they can be seen. */
export class ServiceParts {
  private readonly meshes = new THREE.Group();
  private readonly together: Together;
  readonly group: THREE.Group;
  readonly material = partCoat();
  private cells = new Map<string, Cell>();
  private shown: string | null = null;

  constructor(
    private readonly models: ServiceModels,
    private readonly seenM = PARTS_SEEN_M,
    private readonly coats: ReadonlyMap<THREE.BufferGeometry, THREE.Material> = new Map(),
    outlook: Outlook | null = null
  ) {
    this.together = new Together(this.meshes, outlook);
    this.group = this.together.group;
  }

  sync(parts: readonly PlacedPart[]): void {
    this.cells = new Map();
    this.shown = null;
    if (this.models.size === 0 || parts.length === 0) {
      this.clear();
      this.together.update();
      return;
    }
    const cells = new Map<string, PlacedPart[]>();
    for (const part of parts) {
      const place = `${Math.floor(part.pose[0] / CELL_M)}:${Math.floor(part.pose[1] / CELL_M)}`;
      const cell = cells.get(place);
      if (cell === undefined) cells.set(place, [part]);
      else cell.push(part);
    }
    for (const [place, held] of cells) this.cells.set(place, { parts: held, places: null });
  }

  /** Puts up what is near, and takes down what is not. */
  update({ x, y }: THREE.Vector3): void {
    const reach = Math.ceil(this.seenM / CELL_M);
    const [middleX, middleY] = [Math.floor(x / CELL_M), Math.floor(y / CELL_M)];
    const near: string[] = [];
    for (let cellX = middleX - reach; cellX <= middleX + reach; cellX += 1) {
      for (let cellY = middleY - reach; cellY <= middleY + reach; cellY += 1) {
        const away = Math.hypot(Math.max(cellX * CELL_M - x, x - (cellX + 1) * CELL_M, 0),
          Math.max(cellY * CELL_M - y, y - (cellY + 1) * CELL_M, 0));
        const place = `${cellX}:${cellY}`;
        if (away < this.seenM && this.cells.has(place)) near.push(place);
      }
    }
    const shown = near.join();
    if (shown === this.shown) return;
    this.shown = shown;
    this.show(near.map((place) => this.cells.get(place)!));
    this.together.update();
  }

  regroup(): void {
    this.together.update();
  }

  dispose(): void {
    this.clear();
    this.together.dispose();
    this.material.dispose();
  }

  private show(cells: readonly Cell[]): void {
    this.clear();
    const all = new Map<THREE.BufferGeometry, number[][]>();
    for (const cell of cells) {
      cell.places ??= this.placed(cell.parts);
      for (const [shape, places] of cell.places) {
        const same = all.get(shape);
        if (same === undefined) all.set(shape, [places]);
        else same.push(places);
      }
    }
    for (const [shape, places] of all) {
      const matrices = new Float32Array(places.reduce((sum, { length }) => sum + length, 0));
      let at = 0;
      for (const some of places) {
        matrices.set(some, at);
        at += some.length;
      }
      const mesh = new THREE.InstancedMesh(shape, this.coats.get(shape) ?? this.material, 0);
      mesh.instanceMatrix = new THREE.InstancedBufferAttribute(matrices, 16);
      mesh.count = matrices.length / 16;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.meshes.add(mesh);
    }
  }

  private placed(parts: readonly PlacedPart[]): Map<THREE.BufferGeometry, number[]> {
    const places = new Map<THREE.BufferGeometry, number[]>();
    for (const { key, kind, pose, scale } of parts) {
      const makes = this.models.get(kind);
      if (makes === undefined) continue;
      const shape = makes[numberOf(key) % makes.length];
      const { elements } = scale === undefined ? placeOf(pose) : placeOf(pose).scale(new THREE.Vector3(...scale));
      const same = places.get(shape);
      if (same === undefined) places.set(shape, [...elements]);
      else same.push(...elements);
    }
    return places;
  }

  /** The shapes belong to the models. */
  private clear(): void {
    for (const mesh of this.meshes.children as THREE.InstancedMesh[]) mesh.dispose();
    this.meshes.clear();
  }
}

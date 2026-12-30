import * as THREE from "three";
import serviceFittingsUrl from "../assets/service_fittings.glb?url";
import { loadGltfScene } from "./modelAssets";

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

/** One thing at its place. The pose is where it is, the way it faces, and its upper side. */
export interface PlacedPart { key: string; kind: string; pose: Float64Array }

/** The small things that hold the lines to the houses, drawn only where they can be seen. */
export class ServiceParts {
  readonly group = new THREE.Group();
  readonly material = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.55, metalness: 0.1 });
  private cells = new Map<string, { parts: PlacedPart[]; mesh: THREE.Mesh | null }>();

  constructor(private readonly models: ServiceModels, private readonly seenM = PARTS_SEEN_M) {}

  sync(parts: readonly PlacedPart[]): void {
    this.clear();
    if (this.models.size === 0) return;
    for (const part of parts) {
      const place = `${Math.floor(part.pose[0] / CELL_M)}:${Math.floor(part.pose[1] / CELL_M)}`;
      const cell = this.cells.get(place);
      if (cell === undefined) this.cells.set(place, { parts: [part], mesh: null });
      else cell.parts.push(part);
    }
  }

  /** Puts up what is near, and takes down what is not. */
  update({ x, y }: THREE.Vector3): void {
    const reach = Math.ceil(this.seenM / CELL_M);
    const [middleX, middleY] = [Math.floor(x / CELL_M), Math.floor(y / CELL_M)];
    const near = new Set<string>();
    for (let cellX = middleX - reach; cellX <= middleX + reach; cellX += 1) {
      for (let cellY = middleY - reach; cellY <= middleY + reach; cellY += 1) {
        const away = Math.hypot(Math.max(cellX * CELL_M - x, x - (cellX + 1) * CELL_M, 0),
          Math.max(cellY * CELL_M - y, y - (cellY + 1) * CELL_M, 0));
        if (away < this.seenM) near.add(`${cellX}:${cellY}`);
      }
    }
    for (const mesh of [...this.group.children] as THREE.Mesh[]) {
      if (near.has(mesh.name)) continue;
      this.takeDown(mesh);
      this.cells.get(mesh.name)!.mesh = null;
    }
    for (const place of near) {
      const cell = this.cells.get(place);
      if (cell === undefined || cell.mesh !== null) continue;
      cell.mesh = new THREE.Mesh(this.joined(cell.parts), this.material);
      cell.mesh.name = place;
      cell.mesh.castShadow = true;
      cell.mesh.receiveShadow = true;
      this.group.add(cell.mesh);
    }
  }

  dispose(): void {
    this.clear();
    this.material.dispose();
  }

  private clear(): void {
    for (const mesh of [...this.group.children] as THREE.Mesh[]) this.takeDown(mesh);
    this.cells = new Map();
  }

  private takeDown(mesh: THREE.Mesh): void {
    mesh.geometry.dispose();
    this.group.remove(mesh);
  }

  private joined(parts: readonly PlacedPart[]): THREE.BufferGeometry {
    const drawn = parts.flatMap(({ key, kind, pose }) => {
      const makes = this.models.get(kind);
      return makes === undefined ? [] : [{ shape: makes[numberOf(key) % makes.length], place: placeOf(pose) }];
    });
    const count = drawn.reduce((sum, { shape }) => sum + shape.getAttribute("position").count, 0);
    const corners = drawn.reduce((sum, { shape }) => sum + shape.getIndex()!.count, 0);
    const positions = new Float32Array(count * 3);
    const normals = new Float32Array(count * 3);
    const colors = new Float32Array(count * 3);
    const indices = new Uint32Array(corners);
    const at = new THREE.Vector3();
    let vertex = 0;
    let corner = 0;
    for (const { shape, place } of drawn) {
      const position = shape.getAttribute("position");
      const normal = shape.getAttribute("normal");
      const color = shape.getAttribute("color");
      const index = shape.getIndex()!;
      for (let from = 0; from < index.count; from += 1) indices[corner + from] = index.getX(from) + vertex;
      for (let from = 0; from < position.count; from += 1) {
        at.fromBufferAttribute(position, from).applyMatrix4(place).toArray(positions, (vertex + from) * 3);
        at.fromBufferAttribute(normal, from).transformDirection(place).toArray(normals, (vertex + from) * 3);
        at.fromBufferAttribute(color, from).toArray(colors, (vertex + from) * 3);
      }
      vertex += position.count;
      corner += index.count;
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 3));
    geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    geometry.setIndex(new THREE.BufferAttribute(indices, 1));
    geometry.computeBoundingSphere();
    return geometry;
  }
}

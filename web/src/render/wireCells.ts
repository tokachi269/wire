import * as THREE from "three";
import { SHADOW_TEXEL_M } from "./shadowMap";
import { THIN_LAYER, thinWire, thinWireShadow } from "./thinWire";

const CELL_M = 32;

/** One wire as it is held for editing: its own shape, and what the drawing takes from it. */
export interface HeldWire {
  geometry: THREE.BufferGeometry;
  color: THREE.Color;
  opacity: number;
  radiusM: number;
}

interface Cell {
  wires: Map<string, HeldWire>;
  mesh: THREE.Mesh | null;
}

/**
 * Draws the wires of each square of ground as one mesh. Drawn one by one they
 * cost more than all the rest of a street; as one mesh for the whole town,
 * every edit would copy the whole town.
 */
export class WireCells {
  readonly group = new THREE.Group();
  private readonly cells = new Map<string, Cell>();
  private readonly cellOf = new Map<string, string>();
  private readonly stale = new Set<string>();
  readonly material = thinWire(new THREE.MeshStandardMaterial({
    vertexColors: true, metalness: 0.12, roughness: 0.58,
    // A cable that ends in the open shows the inside of its tube.
    side: THREE.DoubleSide, shadowSide: THREE.BackSide, forceSinglePass: true
  }));

  private readonly shadow = thinWireShadow(SHADOW_TEXEL_M);

  put(key: string, wire: HeldWire): void {
    const at = wire.geometry.getAttribute("position");
    const place = `${Math.floor(at.getX(0) / CELL_M)}:${Math.floor(at.getY(0) / CELL_M)}`;
    if (this.cellOf.get(key) !== place) this.drop(key);
    let cell = this.cells.get(place);
    if (cell === undefined) this.cells.set(place, cell = { wires: new Map(), mesh: null });
    cell.wires.set(key, wire);
    this.cellOf.set(key, place);
    this.stale.add(place);
  }

  drop(key: string): void {
    const place = this.cellOf.get(key);
    if (place === undefined) return;
    this.cells.get(place)?.wires.delete(key);
    this.cellOf.delete(key);
    this.stale.add(place);
  }

  /** Draws again the squares that changed. */
  update(): void {
    for (const place of this.stale) {
      const cell = this.cells.get(place);
      if (cell === undefined) continue;
      if (cell.mesh !== null) {
        this.group.remove(cell.mesh);
        cell.mesh.geometry.dispose();
        cell.mesh = null;
      }
      if (cell.wires.size === 0) {
        this.cells.delete(place);
        continue;
      }
      cell.mesh = new THREE.Mesh(joined([...cell.wires.values()]), this.material);
      cell.mesh.layers.set(THIN_LAYER);
      cell.mesh.receiveShadow = true;
      cell.mesh.castShadow = true;
      cell.mesh.customDepthMaterial = this.shadow;
      this.group.add(cell.mesh);
    }
    this.stale.clear();
  }

  showWithin({ x, y }: THREE.Vector3, distanceM: number): void {
    for (const { mesh } of this.cells.values()) {
      if (mesh === null) continue;
      const { center, radius } = mesh.geometry.boundingSphere!;
      mesh.visible = Math.hypot(center.x - x, center.y - y) - radius < distanceM;
    }
  }

  dispose(): void {
    for (const cell of this.cells.values()) cell.mesh?.geometry.dispose();
    this.cells.clear();
    this.cellOf.clear();
    this.group.clear();
    this.material.dispose();
    this.shadow.dispose();
  }
}

function joined(wires: HeldWire[]): THREE.BufferGeometry {
  let vertexCount = 0;
  let indexCount = 0;
  for (const { geometry } of wires) {
    vertexCount += geometry.getAttribute("position").count;
    indexCount += geometry.getIndex()!.count;
  }
  const positions = new Float32Array(vertexCount * 3);
  const normals = new Int8Array(vertexCount * 4);
  // Eight bits would step visibly between the dark sheaths.
  const colors = new Uint16Array(vertexCount * 4);
  const radii = new Float32Array(vertexCount);
  const indices = new (vertexCount <= 0xffff ? Uint16Array : Uint32Array)(indexCount);
  let vertex = 0;
  let corner = 0;
  for (const { geometry, color, opacity, radiusM } of wires) {
    const position = geometry.getAttribute("position");
    positions.set(position.array, vertex * 3);
    const normal = geometry.getAttribute("normal").array;
    const paint = [color.r, color.g, color.b, opacity].map((value) => THREE.MathUtils.normalize(value, colors));
    radii.fill(radiusM, vertex, vertex + position.count);
    for (let index = vertex; index < vertex + position.count; index += 1) {
      for (let channel = 0; channel < 4; channel += 1) colors[index * 4 + channel] = paint[channel];
      for (let axis = 0; axis < 3; axis += 1) {
        normals[index * 4 + axis] = Math.round(normal[(index - vertex) * 3 + axis] * 127);
      }
    }
    const index = geometry.getIndex()!;
    for (let from = 0; from < index.count; from += 1) indices[corner + from] = index.array[from] + vertex;
    vertex += position.count;
    corner += index.count;
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 4, true));
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 4, true));
  geometry.setAttribute("wireRadiusM", new THREE.BufferAttribute(radii, 1));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.computeBoundingSphere();
  return geometry;
}

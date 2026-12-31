import * as THREE from "three";
import { tubeFaces } from "./sampledTube";
import { SHADOW_TEXEL_M } from "./shadowMap";
import { THIN_LAYER, thinWire, thinWireShadow } from "./thinWire";

const CELL_M = 32;

/** From how far off a wire is drawn with fewer points, and how far off its line those may leave it: less than a point of the picture. */
const FARTHER = [{ fromM: 35, offM: 0.02 }, { fromM: 120, offM: 0.07 }] as const;

/** One wire as it is held for editing: its own shape, and what the drawing takes from it. */
export interface HeldWire {
  geometry: THREE.BufferGeometry;
  color: THREE.Color;
  opacity: number;
  radiusM: number;
}

type Range = { start: number; count: number };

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
  private readonly seenFrom = new THREE.Vector3(Infinity, 0, 0);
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
      const { geometry, ranges } = joined([...cell.wires.values()]);
      cell.mesh = new THREE.Mesh(geometry, this.material);
      cell.mesh.userData.ranges = ranges;
      cell.mesh.layers.set(THIN_LAYER);
      cell.mesh.receiveShadow = true;
      cell.mesh.castShadow = true;
      cell.mesh.customDepthMaterial = this.shadow;
      this.group.add(cell.mesh);
      this.seenFrom.setX(Infinity);
    }
    this.stale.clear();
  }

  /** Draws each square with as many points as can be told apart from here. */
  see(eye: THREE.Vector3): void {
    if (this.seenFrom.distanceTo(eye) < 2) return;
    this.seenFrom.copy(eye);
    for (const { mesh } of this.cells.values()) {
      if (mesh === null) continue;
      const { center, radius } = mesh.geometry.boundingSphere!;
      const awayM = center.distanceTo(eye) - radius;
      const ranges = mesh.userData.ranges as Range[];
      const { start, count } = ranges[FARTHER.filter(({ fromM }) => awayM > fromM).length];
      mesh.geometry.setDrawRange(start, count);
    }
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

const thinned = new WeakMap<HeldWire, Uint32Array[]>();

/** The faces of a wire at every distance, the nearest first. */
function facesOf(wire: HeldWire): Uint32Array[] {
  let faces = thinned.get(wire);
  if (faces === undefined) {
    const index = wire.geometry.getIndex()!;
    const position = wire.geometry.getAttribute("position").array as Float32Array;
    const sides = position.length / 3 - index.count / 6;
    faces = [Uint32Array.from(index.array), ...FARTHER.map(({ offM }) => tubeFaces(pointsWithin(position, sides, offM), sides))];
    thinned.set(wire, faces);
  }
  return faces;
}

/** Rings that keep the line within a distance of what it was. */
export function pointsWithin(rings: Float32Array, sides: number, offM: number): number[] {
  const count = rings.length / 3 / sides;
  const line = new Float64Array(count * 3);
  for (let at = 0; at < rings.length; at += 1) line[Math.floor(at / 3 / sides) * 3 + at % 3] += rings[at] / sides;
  const keep = new Uint8Array(count);
  keep[0] = keep[count - 1] = 1;
  const spans = [0, count - 1];
  while (spans.length > 0) {
    const last = spans.pop()! * 3;
    const first = spans.pop()! * 3;
    const wayX = line[last] - line[first];
    const wayY = line[last + 1] - line[first + 1];
    const wayZ = line[last + 2] - line[first + 2];
    const long = wayX * wayX + wayY * wayY + wayZ * wayZ;
    let most = offM * offM;
    let worst = -1;
    for (let at = first + 3; at < last; at += 3) {
      const x = line[at] - line[first];
      const y = line[at + 1] - line[first + 1];
      const z = line[at + 2] - line[first + 2];
      const along = long === 0 ? 0 : Math.min(1, Math.max(0, (x * wayX + y * wayY + z * wayZ) / long));
      const off = (x - along * wayX) ** 2 + (y - along * wayY) ** 2 + (z - along * wayZ) ** 2;
      if (off > most) {
        most = off;
        worst = at;
      }
    }
    if (worst < 0) continue;
    keep[worst / 3] = 1;
    spans.push(first / 3, worst / 3, worst / 3, last / 3);
  }
  return Array.from(keep.keys()).filter((at) => keep[at] === 1);
}

function joined(wires: HeldWire[]): { geometry: THREE.BufferGeometry; ranges: Range[] } {
  const faces = wires.map(facesOf);
  const vertexCount = wires.reduce((sum, { geometry }) => sum + geometry.getAttribute("position").count, 0);
  let indexCount = 0;
  const ranges = Array.from({ length: FARTHER.length + 1 }, (_, level) => {
    const start = indexCount;
    for (const own of faces) indexCount += own[level].length;
    return { start, count: indexCount - start };
  });
  const positions = new Float32Array(vertexCount * 3);
  const normals = new Int8Array(vertexCount * 4);
  // Eight bits would step visibly between the dark sheaths.
  const colors = new Uint16Array(vertexCount * 4);
  const radii = new Float32Array(vertexCount);
  const indices = new (vertexCount <= 0xffff ? Uint16Array : Uint32Array)(indexCount);
  let vertex = 0;
  const corner = ranges.map(({ start }) => start);
  for (const [number, { geometry, color, opacity, radiusM }] of wires.entries()) {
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
    faces[number].forEach((own, level) => {
      for (const at of own) indices[corner[level]++] = at + vertex;
    });
    vertex += position.count;
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 4, true));
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 4, true));
  geometry.setAttribute("wireRadiusM", new THREE.BufferAttribute(radii, 1));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.setDrawRange(ranges[0].start, ranges[0].count);
  geometry.computeBoundingSphere();
  return { geometry, ranges };
}

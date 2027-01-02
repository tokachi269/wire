import * as THREE from "three";
import { tubeFaces, WIRE_RADIAL_SEGMENTS, writeTubeRings } from "./sampledTube";
import { drawnFirstAs } from "./standIns";
import { THIN_LAYER, thinWire, thinWireShadow } from "./thinWire";

const CELL_M = 32;

/** From how far off a wire is drawn with fewer points, and how far off its line those may leave it: less than a point of the picture. */
const FARTHER = [{ fromM: 10, offM: 0.006 }, { fromM: 35, offM: 0.02 }, { fromM: 120, offM: 0.07 }] as const;

/**
 * A square is held with all its points only where it may be seen nearer than the last of these, or a large
 * town takes gigabytes for what nobody can tell. Its wires reach out of it, towards the eye too.
 */
const FINE_M = { withinM: 170, beyondM: 200 } as const;

/** A new square nearer than this is drawn at once, and the others over the next frames. */
const AT_ONCE_M = 40;
const DRAWING_LASTS_MS = 8;
const REFITTING_LASTS_MS = 2;
/** Less than this from one frame to the next, as on foot, leaves time to let points go. */
const SLOW_M = 0.3;

/** One wire, and what the drawing takes from it. */
export interface HeldWire {
  /** Where it starts, which says what square it belongs to. */
  at: readonly [number, number];
  /** All its points, asked for whenever its square is drawn. */
  line: () => Float64Array | null;
  sides?: number;
  color: THREE.Color;
  opacity: number;
  radiusM: number;
}

type Range = { start: number; count: number };

interface Cell {
  wires: Map<string, HeldWire>;
  mesh: THREE.Mesh | null;
  fine: boolean;
}

// A cable that ends in the open shows the inside of its tube.
const TUBE = { vertexColors: true, side: THREE.DoubleSide, shadowSide: THREE.BackSide, forceSinglePass: true } as const;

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
  /** Drawn rightly, but with more points than it needs by now or with too few. */
  private readonly misfit = new Set<string>();
  private readonly seenFrom = new THREE.Vector3(Infinity, 0, 0);
  private readonly drewFrom = new THREE.Vector3(Infinity, 0, 0);
  readonly material = drawnFirstAs(
    thinWire(new THREE.MeshStandardMaterial({ ...TUBE, metalness: 0.12, roughness: 0.58 })),
    thinWire(new THREE.MeshLambertMaterial(TUBE)));

  private readonly shadow = thinWireShadow();

  /** Something drawn as the wires are, to have their shaders made before there are any. */
  sample(): THREE.Mesh {
    const shape = new THREE.PlaneGeometry();
    shape.setAttribute("color", new THREE.BufferAttribute(new Uint16Array(16), 4, true));
    shape.setAttribute("wireRadiusM", new THREE.BufferAttribute(new Float32Array(4), 1));
    const mesh = new THREE.Mesh(shape, this.material);
    mesh.customDepthMaterial = this.shadow;
    return mesh;
  }

  put(key: string, wire: HeldWire): void {
    const place = wire.at.map((along) => Math.floor(along / CELL_M)).join(":");
    if (this.cellOf.get(key) !== place) this.drop(key);
    let cell = this.cells.get(place);
    if (cell === undefined) this.cells.set(place, cell = { wires: new Map(), mesh: null, fine: true });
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

  /** Draws again the squares that changed. New ones far from the eye, if one is given, are left to drawMore(). */
  update(eye?: THREE.Vector3): void {
    for (const place of this.stale) {
      const waits = eye !== undefined && this.cells.get(place)?.mesh === null && awayM(place, eye) > AT_ONCE_M;
      if (!waits) this.draw(place, eye);
    }
  }

  /** Draws what was left, the nearest first and only as much as a frame has time for. */
  drawMore(eye: THREE.Vector3): void {
    const slow = this.drewFrom.distanceTo(eye) < SLOW_M;
    this.drewFrom.copy(eye);
    if (this.stale.size + this.misfit.size === 0) return;
    // More points than are needed cannot be seen, and by the end of a long move they may be needed again.
    const misfit = slow ? [...this.misfit] : [...this.misfit].filter((place) => this.cells.get(place)?.fine === false);
    const until = performance.now() + (this.stale.size > 0 ? DRAWING_LASTS_MS : REFITTING_LASTS_MS);
    for (const place of [...new Set([...this.stale, ...misfit])].sort((a, b) => awayM(a, eye) - awayM(b, eye))) {
      this.draw(place, eye);
      if (performance.now() > until) return;
    }
  }

  private draw(place: string, eye: THREE.Vector3 | undefined): void {
    this.stale.delete(place);
    this.misfit.delete(place);
    const cell = this.cells.get(place);
    if (cell === undefined) return;
    if (cell.mesh !== null) {
      this.group.remove(cell.mesh);
      cell.mesh.geometry.dispose();
      cell.mesh = null;
    }
    if (cell.wires.size === 0) {
      this.cells.delete(place);
      return;
    }
    cell.fine = eye === undefined || awayM(place, eye) < FINE_M.withinM;
    const { geometry, ranges } = joined([...cell.wires.values()], cell.fine);
    if (ranges[0].count === 0) return;
    cell.mesh = new THREE.Mesh(geometry, this.material);
    cell.mesh.userData.ranges = ranges;
    cell.mesh.layers.set(THIN_LAYER);
    cell.mesh.receiveShadow = true;
    cell.mesh.castShadow = true;
    cell.mesh.customDepthMaterial = this.shadow;
    this.group.add(cell.mesh);
    this.seenFrom.setX(Infinity);
  }

  /** Draws each square with as many points as can be told apart from here. */
  see(eye: THREE.Vector3): void {
    if (this.seenFrom.distanceTo(eye) < 2) return;
    this.seenFrom.copy(eye);
    for (const [place, { mesh, fine }] of this.cells) {
      if (mesh === null) continue;
      const far = awayM(place, eye);
      if (fine ? far > FINE_M.beyondM : far < FINE_M.withinM) this.misfit.add(place);
      else this.misfit.delete(place);
      const { center, radius } = mesh.geometry.boundingSphere!;
      const nearestM = center.distanceTo(eye) - radius;
      const ranges = mesh.userData.ranges as Range[];
      const { start, count } = ranges[fine ? FARTHER.filter(({ fromM }) => nearestM > fromM).length : 0];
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

function awayM(place: string, eye: THREE.Vector3): number {
  const [x, y] = place.split(":").map((along) => (Number(along) + 0.5) * CELL_M);
  return Math.hypot(x - eye.x, y - eye.y) - CELL_M / 2;
}

/** Points that keep the line within a distance of what it was. */
export function pointsWithin(line: Float64Array, offM: number): number[] {
  const count = line.length / 3;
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
  const kept: number[] = [];
  for (let at = 0; at < count; at += 1) if (keep[at] === 1) kept.push(at);
  return kept;
}

/** All of these in one, with faces for every distance or only for the farthest. */
function joined(wires: readonly HeldWire[], fine: boolean): { geometry: THREE.BufferGeometry; ranges: Range[] } {
  const tubes = wires.flatMap(({ line, sides = WIRE_RADIAL_SEGMENTS, ...look }) => {
    const whole = line();
    if (whole === null || whole.length < 6) return [];
    const all = Array.from({ length: whole.length / 3 }, (_, point) => point);
    if (fine) {
      const levels = [all, ...FARTHER.map(({ offM }) => pointsWithin(whole, offM))];
      return [{ ...look, sides, points: whole, faces: levels.map((rings) => tubeFaces(rings, sides)) }];
    }
    const kept = pointsWithin(whole, FARTHER[FARTHER.length - 1].offM);
    const points = new Float64Array(kept.length * 3);
    kept.forEach((from, to) => points.set(whole.subarray(from * 3, from * 3 + 3), to * 3));
    return [{ ...look, sides, points, faces: [tubeFaces(all.slice(0, kept.length), sides)] }];
  });
  const vertexCount = tubes.reduce((sum, { points, sides }) => sum + points.length / 3 * sides, 0);
  let indexCount = 0;
  const ranges = Array.from({ length: fine ? FARTHER.length + 1 : 1 }, (_, level) => {
    const start = indexCount;
    for (const { faces } of tubes) indexCount += faces[level].length;
    return { start, count: indexCount - start };
  });
  const positions = new Float32Array(vertexCount * 3);
  const normals = new Int8Array(vertexCount * 4);
  // Eight bits would step visibly between the dark sheaths.
  const colors = new Uint16Array(vertexCount * 4);
  const radii = new Float32Array(vertexCount);
  const indices = new (vertexCount <= 0xffff ? Uint16Array : Uint32Array)(indexCount);
  const normal = new Float32Array(Math.max(0, ...tubes.map(({ points, sides }) => points.length * sides)));
  let vertex = 0;
  const corner = ranges.map(({ start }) => start);
  for (const { points, sides, faces, color, opacity, radiusM } of tubes) {
    const count = points.length / 3 * sides;
    writeTubeRings(points, radiusM, positions.subarray(vertex * 3, (vertex + count) * 3), normal, sides);
    const paint = [color.r, color.g, color.b, opacity].map((value) => THREE.MathUtils.normalize(value, colors));
    radii.fill(radiusM, vertex, vertex + count);
    for (let index = vertex; index < vertex + count; index += 1) {
      for (let channel = 0; channel < 4; channel += 1) colors[index * 4 + channel] = paint[channel];
      for (let axis = 0; axis < 3; axis += 1) {
        normals[index * 4 + axis] = Math.round(normal[(index - vertex) * 3 + axis] * 127);
      }
    }
    faces.forEach((own, level) => {
      for (const at of own) indices[corner[level]++] = at + vertex;
    });
    vertex += count;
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

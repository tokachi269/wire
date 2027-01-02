import * as THREE from "three";
import type { RoadWearData } from "../road";
import type { Sight } from "./sight";
import { SUBURB, type StreetConditions } from "../street_conditions";

// In the order of the road's WearKind.
const RIGHT_GUTTER = 4;
const RIGHT_VERGE = 6;
const LEFT_VERGE = 7;
const DRAIN = 8;

const CELL_M = 0.1;
const CHUNK_M = 8;
// The camera has gone this far before the litter around it is laid out again.
const STEP_M = 3;

const KINDS = ["leaf", "curledLeaf", "grass", "weed", "stone", "butt", "can", "wrapper"] as const;
type Kind = (typeof KINDS)[number];
const REACH_M: Record<Kind, number> = {
  leaf: 32, curledLeaf: 32, grass: 70, weed: 70, stone: 18, butt: 18, can: 60, wrapper: 60
};

// Blades are bent at fewer places where they are but a few points tall.
const BLADES = [{ fromM: 0, steps: 4 }, { fromM: 10, steps: 2 }, { fromM: 25, steps: 1 }] as const;
// As far as any of it goes from where it stands.
const ROOM_M = 0.3;

type Point = [number, number, number];

interface Item {
  kind: Kind;
  at: Point;
  matrix: THREE.Matrix4;
  color: THREE.Color;
}

interface Chunk {
  middle: Point;
  verge: boolean;
  // From the foot of the kerb, or the edge of the lot, towards the road.
  foot: [Point, Point];
  inner: [Point, Point];
  drains: Point[];
  items?: Item[];
  /** Those of them that nothing lies on. */
  seen?: Item[];
}

export function hash(x: number, y: number, topic: number): number {
  let mixed = Math.imul(x, 0x9e3779b1) ^ Math.imul(y, 0x85ebca77) ^ Math.imul(topic, 0xc2b2ae3d);
  mixed = Math.imul(mixed ^ (mixed >>> 15), 0x2c1b3c6d);
  mixed = Math.imul(mixed ^ (mixed >>> 12), 0x297a2d39);
  return ((mixed ^ (mixed >>> 15)) >>> 0) / 2 ** 32;
}

function noise(x: number, y: number, topic: number): number {
  const column = Math.floor(x);
  const row = Math.floor(y);
  const ease = (t: number) => t * t * (3 - 2 * t);
  const tx = ease(x - column);
  const ty = ease(y - row);
  const mix = THREE.MathUtils.lerp;
  return mix(mix(hash(column, row, topic), hash(column + 1, row, topic), tx),
    mix(hash(column, row + 1, topic), hash(column + 1, row + 1, topic), tx), ty);
}

/** The strips that hold litter, cut into lengths that can be laid out one at a time. */
export function litterChunks(data: RoadWearData): Chunk[] {
  const count = data.vertices.length / 3;
  const point = (index: number): Point =>
    [data.vertices[index * 3], data.vertices[index * 3 + 1], data.vertices[index * 3 + 2]];
  const kindOf = (index: number) => Math.floor(data.marks[index * 4 + 2] + 0.001);
  const between = (a: Point, b: Point, t: number): Point =>
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
  const chunks: Chunk[] = [];
  const drains: Point[] = [];
  for (let first = 0; first < count;) {
    const kind = kindOf(first);
    // uv0 starts from 0 with every mark.
    let end = first + 1;
    while (end < count && kindOf(end) === kind && data.uv0[end * 2] >= data.uv0[(end - 1) * 2]) end += 1;
    const rows: Array<{ along: number; right: Point; left: Point }> = [];
    for (let from = first; from < end;) {
      let to = from;
      while (to + 1 < end && data.uv0[(to + 1) * 2] === data.uv0[from * 2]) to += 1;
      rows.push({ along: data.uv0[from * 2], right: point(from), left: point(to) });
      from = to + 1;
    }
    first = end;
    if (kind === DRAIN) {
      const last = rows[rows.length - 1];
      drains.push(between(between(rows[0].right, rows[0].left, 0.5), between(last.right, last.left, 0.5), 0.5));
    }
    if (kind < RIGHT_GUTTER || kind > LEFT_VERGE) continue;
    const rightFoot = kind === RIGHT_GUTTER || kind === RIGHT_VERGE;
    for (let index = 0; index + 1 < rows.length; index += 1) {
      const [a, b] = [rows[index], rows[index + 1]];
      const pieces = Math.max(1, Math.ceil((b.along - a.along) / CHUNK_M));
      for (let piece = 0; piece < pieces; piece += 1) {
        const at = (side: "right" | "left", t: number) => between(a[side], b[side], t);
        const [t0, t1] = [piece / pieces, (piece + 1) / pieces];
        const right: [Point, Point] = [at("right", t0), at("right", t1)];
        const left: [Point, Point] = [at("left", t0), at("left", t1)];
        const foot = rightFoot ? right : left;
        chunks.push({
          middle: between(foot[0], foot[1], 0.5),
          verge: kind === RIGHT_VERGE || kind === LEFT_VERGE,
          foot,
          inner: rightFoot ? left : right,
          drains
        });
      }
    }
  }
  return chunks;
}

const LEAVES = [0x6b4526, 0x7d5a2b, 0x8f7136, 0x5a3b22, 0x4b3a28, 0x7a3f22, 0x6f6a38];
const GREENS = [0x718339, 0x83924a, 0x647a36, 0x9a9b58, 0xaaa068];
const WEEDS = [0x49592c, 0x556331, 0x5f6638, 0x6d6440];
const WRAPPERS = [0xd8d6cf, 0xc9ccd0, 0xb9b4a6, 0x9fb0b8, 0xc4a08c];
const CANS = [0xb4b6b8, 0x8f9498, 0x6d4038, 0x3f5a6b, 0xa79a5c];

/** What lies or grows in one chunk. The same for one place, whatever else is drawn. */
export function litterIn(chunk: Chunk, conditions: StreetConditions): Item[] {
  const items: Item[] = [];
  const unswept = 1 - 0.65 * conditions.upkeep;
  const [a, b] = chunk.foot.map((at) => new THREE.Vector3(...at));
  const [c, d] = chunk.inner.map((at) => new THREE.Vector3(...at));
  const length = a.distanceTo(b);
  const width = a.distanceTo(c);
  const heading = Math.atan2(b.y - a.y, b.x - a.x);
  const seen = new Set<string>();
  const at = new THREE.Vector3();
  const across = new THREE.Vector3();
  const turn = new THREE.Quaternion();
  const size = new THREE.Vector3();
  const euler = new THREE.Euler();
  for (let row = 0; row * CELL_M < length; row += 1) {
    for (let column = 0; column * CELL_M < width; column += 1) {
      const place = (s: number, t: number) => {
        across.lerpVectors(c, d, s / length);
        return at.lerpVectors(a, b, s / length).lerp(across, t / width);
      };
      place(row * CELL_M, column * CELL_M);
      const x = Math.floor(at.x / CELL_M);
      const y = Math.floor(at.y / CELL_M);
      if (seen.has(`${x}:${y}`)) continue;
      seen.add(`${x}:${y}`);
      const roll = (topic: number) => hash(x, y, topic);
      const off = Math.min(width, (column + roll(1)) * CELL_M);
      place(Math.min(length, (row + roll(2)) * CELL_M), off);
      const near = Math.max(0, ...chunk.drains.map((drain) =>
        Math.exp(-2.4 * Math.hypot(drain[0] - at.x, drain[1] - at.y))));
      // Wind and water leave heaps with bare lengths between them.
      const heap = THREE.MathUtils.smoothstep(noise(at.x * 0.7, at.y * 0.7, 20), 0.55, 0.85);
      const put = (kind: Kind, scale: number, color: number, tilt: number, turned: number, lift = 0) => {
        euler.set((roll(31) - 0.5) * tilt, (roll(32) - 0.5) * tilt, turned, "ZYX");
        size.setScalar(scale);
        const position = at.clone();
        position.z += lift;
        items.push({
          kind,
          at: [at.x, at.y, at.z],
          matrix: new THREE.Matrix4().compose(position, turn.setFromEuler(euler), size),
          color: new THREE.Color(color).multiplyScalar(0.75 + 0.5 * roll(33))
        });
      };
      const pick = <T>(from: readonly T[], topic: number) => from[Math.floor(roll(topic) * from.length)];
      const leaves = conditions.green * unswept *
        (0.5 * heap * Math.exp(-off * 11) + 0.8 * near * Math.exp(-off * 5) + 0.008 * Math.exp(-off * 3));
      const pile = chunk.verge ? 0.35 * leaves : leaves;
      for (let layer = 0; layer < 3; layer += 1) {
        if (roll(40 + layer) > pile - layer * 0.35) break;
        put(roll(50 + layer) < 0.55 ? "curledLeaf" : "leaf", 0.035 + 0.05 * roll(60 + layer) ** 2,
          pick(LEAVES, 70 + layer), 0.3 + layer * 0.25, roll(80 + layer) * Math.PI * 2, 0.002 + layer * 0.009);
      }
      const rooted = THREE.MathUtils.smoothstep(noise(at.x * 0.45, at.y * 0.45, 21), 0.42, 0.78);
      // Nothing roots in concrete, only in the joint between the kerb and the land.
      if (chunk.verge && column === 0 && roll(90) < conditions.green * (0.10 + 0.9 * unswept) * rooted) {
        at.lerpVectors(a, b, Math.min(1, (row + roll(2)) * CELL_M / length));
        const tall = roll(91) ** 2;
        put(roll(92) < 0.7 ? "grass" : "weed", (roll(92) < 0.7 ? 1 : 0.6) * (0.07 + 0.17 * tall * (0.4 + 0.6 * rooted)),
          pick(roll(92) < 0.7 ? GREENS : WEEDS, 93), 0.25, roll(94) * Math.PI * 2);
      }
      if (chunk.verge) continue;
      if (roll(100) < 0.35 * unswept * Math.exp(-off * 11) * (0.3 + heap)) {
        put("stone", 0.003 + 0.007 * roll(101) ** 2, 0x7d776b, 6, roll(102) * 6.28);
      }
      if (roll(110) < 0.004 * unswept) put("butt", 1, 0xffffff, 0.05, roll(111) * 6.28, 0.004);
      const dropped = 0.0011 * unswept * Math.exp(-off * 5) * (1 + 6 * near);
      if (roll(120) < dropped) {
        if (roll(121) < 0.3) put("can", 1, pick(CANS, 122), 0.05, heading + (roll(123) - 0.5) * 1.2, 0.03);
        else put("wrapper", 0.05 + 0.07 * roll(124), pick(WRAPPERS, 125), 0.3, roll(126) * 6.28, 0.006);
      }
    }
  }
  return items;
}

/** A sheet of `along` by `across` cells, bent to shape. */
function sheet(along: number, across: number, shape: (u: number, v: number) => Point): THREE.BufferGeometry {
  const points: number[] = [];
  const faces: number[] = [];
  for (let i = 0; i <= along; i += 1) {
    for (let j = 0; j <= across; j += 1) points.push(...shape(i / along, j / across * 2 - 1));
  }
  for (let i = 0; i < along; i += 1) {
    for (let j = 0; j < across; j += 1) {
      const at = i * (across + 1) + j;
      faces.push(at, at + across + 1, at + 1, at + 1, at + across + 1, at + across + 2);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
  geometry.setIndex(faces);
  geometry.computeVertexNormals();
  return geometry;
}

function leafShape(curl: number): THREE.BufferGeometry {
  return sheet(5, 2, (u, v) => {
    const half = 0.30 * Math.sin(Math.PI * Math.min(1, u * 1.02) ** 0.8);
    const x = v * half;
    return [u - 0.5, x, curl * (x * x * 5 + 0.55 * (u - 0.45) ** 2) + 0.01];
  });
}

/** Blades from one root, as tall as 1, darker where they crowd at the foot. */
export function tuft(blades: number, blade: (index: number) => { lean: number; tall: number; half: number; droop: number }, steps = 4): THREE.BufferGeometry {
  const points: number[] = [];
  const normals: number[] = [];
  const colors: number[] = [];
  const faces: number[] = [];
  for (let index = 0; index < blades; index += 1) {
    const { lean, tall, half, droop } = blade(index);
    const turned = index * 2.4 + hash(index, 1, 7);
    const [dx, dy] = [Math.cos(turned), Math.sin(turned)];
    const base = points.length / 3;
    for (let step = 0; step <= steps; step += 1) {
      const u = step / steps;
      const out = 0.03 + lean * u ** 1.6;
      const up = tall * (u - droop * u ** 3);
      const wide = half * Math.sin(Math.PI * Math.min(1, 0.18 + 0.82 * u)) ** 0.7;
      for (const side of [-1, 1]) {
        points.push(dx * out - dy * wide * side, dy * out + dx * wide * side, up);
        // Lit as the ground they stand on, so that a tuft does not glitter.
        normals.push(dx * 0.35, dy * 0.35, 0.87);
        colors.push(...new Array<number>(3).fill(0.45 + 0.75 * u));
      }
      if (step > 0) {
        const at = base + step * 2;
        // Both ways round, as a flipped normal would turn half the blades black.
        faces.push(at - 2, at - 1, at, at, at - 1, at + 1, at, at - 1, at - 2, at + 1, at - 1, at);
      }
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
  geometry.setAttribute("normal", new THREE.Float32BufferAttribute(normals, 3));
  geometry.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
  geometry.setIndex(faces);
  return geometry;
}

function shapes(): Record<Kind, THREE.BufferGeometry[]> {
  const vary = (index: number, topic: number) => hash(index, topic, 11);
  const stone = new THREE.IcosahedronGeometry(1, 0);
  const corners = stone.getAttribute("position");
  for (let index = 0; index < corners.count; index += 1) {
    const [x, y, z] = [corners.getX(index), corners.getY(index), corners.getZ(index)];
    const grown = 0.75 + 0.5 * hash(Math.round(x * 50), Math.round(y * 50) + Math.round(z * 50) * 97, 5);
    corners.setXYZ(index, x * grown * 1.2, y * grown, z * grown * 0.7);
  }
  stone.computeVertexNormals();
  const butt = new THREE.CylinderGeometry(0.004, 0.004, 0.028, 7, 2).rotateZ(Math.PI / 2);
  const ends = butt.getAttribute("position");
  butt.setAttribute("color", new THREE.Float32BufferAttribute(
    Array.from({ length: ends.count }, (_, index) => ends.getX(index) > 0.001 ? [0.55, 0.30, 0.12] : [0.62, 0.60, 0.55]).flat(), 3));
  const can = new THREE.CylinderGeometry(0.033, 0.033, 0.122, 16, 5).rotateZ(Math.PI / 2);
  const side = can.getAttribute("position");
  for (let index = 0; index < side.count; index += 1) {
    const [x, y, z] = [side.getX(index), side.getY(index), side.getZ(index)];
    // Stepped on once.
    const pressed = 1 - 0.38 * Math.exp(-((x - 0.01) ** 2) / 0.0007);
    side.setXYZ(index, x, y * (2 - pressed), z * pressed);
  }
  can.computeVertexNormals();
  return {
    leaf: [leafShape(0.25)],
    curledLeaf: [leafShape(0.95)],
    grass: BLADES.map(({ steps }) => tuft(24, (index) => ({
      lean: 0.10 + 0.55 * vary(index, 1), tall: 0.45 + 0.55 * vary(index, 2), half: 0.012, droop: 0.35 * vary(index, 3)
    }), steps)),
    weed: BLADES.map(({ steps }) => tuft(17, (index) => ({
      lean: 0.45 + 0.55 * vary(index, 4), tall: 0.20 + 0.45 * vary(index, 5), half: 0.075, droop: 0.75
    }), steps)),
    stone: [stone],
    butt: [butt],
    can: [can],
    wrapper: [sheet(7, 6, (u, v) => {
      const crumple = noise(u * 5 + 3, v * 2.5 + 3, 31) + 0.5 * noise(u * 11, v * 6, 32);
      return [(u - 0.5) * (1.1 - 0.3 * crumple), v * 0.36 * (0.8 + 0.4 * noise(u * 4, 2, 33)), 0.34 * crumple - 0.05];
    })]
  };
}

function around(vertices: ArrayLike<number>): THREE.Sphere {
  const box = new THREE.Box3();
  const at = new THREE.Vector3();
  for (let index = 0; index + 2 < vertices.length; index += 3) box.expandByPoint(at.set(vertices[index], vertices[index + 1], vertices[index + 2]));
  return box.getBoundingSphere(new THREE.Sphere());
}

/** Leaves, weeds and rubbish with a height of their own, kept only around the camera. */
export class Litter {
  readonly group = new THREE.Group();
  private readonly shapes = shapes();
  private readonly meshes = new Map<THREE.BufferGeometry, THREE.InstancedMesh>();
  private laid: ReadonlyMap<Kind, readonly Item[]> = new Map();
  private readonly deaf: (() => void) | undefined;
  private readonly materials = new Map<Kind, THREE.Material>();
  /** Of the roads near the camera only. */
  private readonly chunks = new Map<RoadWearData, Chunk[]>();
  private readonly middles = new Map<RoadWearData, THREE.Sphere>();
  private readonly laidAt = new THREE.Vector3(Infinity, 0, 0);
  private wear: readonly RoadWearData[] = [];
  private covered = (_x: number, _y: number): boolean => false;

  constructor(private readonly conditions: StreetConditions = SUBURB, private readonly sight: Sight | null = null) {
    this.deaf = sight?.hear(() => this.show());
  }

  setRoads(wear: readonly RoadWearData[]): void {
    if (wear === this.wear) return;
    this.wear = wear;
    const kept = new Set(wear);
    for (const data of this.middles.keys()) {
      if (kept.has(data)) continue;
      this.middles.delete(data);
      this.chunks.delete(data);
    }
    for (const data of wear) if (!this.middles.has(data)) this.middles.set(data, around(data.vertices));
    this.laidAt.setX(Infinity);
  }

  /** Nothing grows or gathers under what lies on the road. */
  setCovered(covered: (x: number, y: number) => boolean): void {
    this.covered = covered;
    for (const chunks of this.chunks.values()) for (const chunk of chunks) chunk.seen = undefined;
    this.laidAt.setX(Infinity);
  }

  /** What takes longer than this to find is left to the next time. */
  update(camera: THREE.Vector3, lastsMs = Infinity): void {
    if (this.laidAt.distanceTo(camera) < STEP_M) return;
    this.laidAt.copy(camera);
    const until = performance.now() + lastsMs;
    const furthest = Math.max(...Object.values(REACH_M));
    const laid = new Map<Kind, Item[]>(KINDS.map((kind) => [kind, []]));
    for (const data of this.wear) {
      if (this.middles.get(data)!.distanceToPoint(camera) > furthest + CHUNK_M) {
        this.chunks.delete(data);
        continue;
      }
      let chunks = this.chunks.get(data);
      if (chunks === undefined) this.chunks.set(data, chunks = litterChunks(data));
      for (const chunk of chunks) {
        const [x, y, z] = chunk.middle;
        if (Math.hypot(x - camera.x, y - camera.y, z - camera.z) > furthest + CHUNK_M) {
          chunk.items = chunk.seen = undefined;
          continue;
        }
        if (chunk.items === undefined && performance.now() > until) {
          this.laidAt.setX(Infinity);
          continue;
        }
        chunk.items ??= litterIn(chunk, this.conditions);
        chunk.seen ??= chunk.items.filter(({ at: [itemX, itemY] }) => !this.covered(itemX, itemY));
        for (const item of chunk.seen) {
          const far = Math.hypot(item.at[0] - camera.x, item.at[1] - camera.y, item.at[2] - camera.z);
          if (far < REACH_M[item.kind]) laid.get(item.kind)!.push(item);
        }
      }
    }
    this.laid = laid;
    this.show();
  }

  private show(): void {
    for (const [kind, items] of this.laid) {
      const shapes = this.shapes[kind];
      const levels = shapes.map(() => [] as Item[]);
      for (const item of items) {
        const [x, y, z] = item.at;
        if (this.sight?.sees(x, y, z, ROOM_M) === false) continue;
        const away = this.sight?.awayM(x, y, z) ?? 0;
        let level = shapes.length - 1;
        while (level > 0 && away < BLADES[level].fromM) level -= 1;
        levels[level].push(item);
      }
      levels.forEach((some, level) => this.fill(kind, shapes[level], some));
    }
  }

  /** One mesh for each shader these are drawn with. */
  samples(): THREE.InstancedMesh[] {
    return (["grass", "leaf"] as const).map((kind) => {
      const mesh = this.makeMesh(kind, this.shapes[kind][0], 1);
      mesh.setColorAt(0, new THREE.Color());
      return mesh;
    });
  }

  private makeMesh(kind: Kind, shape: THREE.BufferGeometry, room: number, material?: THREE.Material): THREE.InstancedMesh {
    return new THREE.InstancedMesh(shape, material ?? new THREE.MeshStandardMaterial({
      roughness: kind === "can" ? 0.35 : 0.85,
      metalness: kind === "can" ? 0.6 : 0,
      side: kind === "grass" || kind === "weed" ? THREE.FrontSide : THREE.DoubleSide,
      vertexColors: shape.hasAttribute("color")
    }), room);
  }

  private fill(kind: Kind, shape: THREE.BufferGeometry, items: Item[]): void {
    let mesh = this.meshes.get(shape);
    if (mesh === undefined && items.length === 0) return;
    if (mesh === undefined || mesh.instanceMatrix.count < items.length) {
      if (mesh !== undefined) {
        this.group.remove(mesh);
        mesh.dispose();
      }
      mesh = this.makeMesh(kind, shape, Math.max(64, items.length * 2), this.materials.get(kind));
      this.materials.set(kind, mesh.material as THREE.Material);
      mesh.receiveShadow = true;
      // Follows the camera, so it is never all out of view.
      mesh.frustumCulled = false;
      this.meshes.set(shape, mesh);
      this.group.add(mesh);
    }
    mesh.count = items.length;
    // Even for no copies the renderer makes a shader, one that no other draw uses, and stops the view for it.
    mesh.visible = items.length > 0;
    items.forEach((item, index) => {
      mesh.setMatrixAt(index, item.matrix);
      mesh.setColorAt(index, item.color);
    });
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor !== null) mesh.instanceColor.needsUpdate = true;
  }

  dispose(): void {
    this.deaf?.();
    for (const mesh of this.meshes.values()) mesh.dispose();
    for (const material of this.materials.values()) material.dispose();
    for (const shape of Object.values(this.shapes).flat()) shape.dispose();
  }
}

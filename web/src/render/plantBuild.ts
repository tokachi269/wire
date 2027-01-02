import * as THREE from "three";

// Leaves go more slowly than they shrink from sight, and grow less than would keep their
// area: a crown has many more of them than it needs to hide what is behind it.
export const FEWER = 2;
export const LARGER = 0.35;
const TRUNK_M = 0.028;
// The parts of the leaves that are given to the graphics card; the shader takes them away one by one.
export const PARTS = [1, 0.63, 0.4, 0.25, 0.16, 0.1, 0.063, 0.04, 0.025, 0.016, 0.01];

export type Point = [number, number, number];

interface Head {
  height: number;
  leaves: number;
  /** Of its leaves, where the file does not have them all. */
  long?: number;
  unit: number;
  blades: Array<Array<[side: number, along: number]>>;
  stems: Array<[color: string, line: Point[], radii: number[], sides: number]>;
  fruits: Array<[color: string, x: number, y: number, z: number, radius: number]>;
}

export interface BuiltPlant {
  arrays: { position: Int16Array; leaf: Int16Array; leafLong: Int16Array; normal: Int8Array; tone: Uint8Array; index: Uint32Array };
  /** Where each of the parts ends in the index. */
  ends: number[];
  height: number;
  reachM: number;
  leafM: number;
  /** The thin stems and the fruits come before these, and the leaves after them. */
  trunksFrom: number;
  leavesFrom: number;
}

class Surface {
  readonly offsets: number[] = [];
  readonly places: number[] = [];
  readonly longs: number[] = [];
  readonly normals: number[] = [];
  readonly colors: number[] = [];
  readonly corners: number[] = [];

  add(offset: ArrayLike<number>, place: ArrayLike<number>, order: number, long: number, normal: ArrayLike<number>, color: ArrayLike<number>): number {
    this.offsets.push(offset[0], offset[1], offset[2], 0);
    this.longs.push(long, 0);
    this.places.push(place[0], place[1], place[2], order);
    this.normals.push(Math.round(normal[0]), Math.round(normal[1]), Math.round(normal[2]), 0);
    this.colors.push(color[0], color[1], color[2], 255);
    return this.offsets.length / 4 - 1;
  }

  arrays(): BuiltPlant["arrays"] {
    return {
      position: new Int16Array(this.offsets),
      leaf: new Int16Array(this.places),
      leafLong: new Int16Array(this.longs),
      normal: new Int8Array(this.normals),
      tone: new Uint8Array(this.colors),
      index: new Uint32Array(this.corners)
    };
  }
}

function openPlant(data: ArrayBuffer) {
  const headLength = new DataView(data).getUint32(0, true);
  const head = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, headLength))) as Head;
  const count = head.leaves;
  const start = 4 + headLength;
  const rows = new Int16Array(data, start, count * 10);
  const towards = new Int8Array(data, start + count * 20, count * 3);
  const tones = new Uint8Array(data, start + count * 23, count * 3);
  const longs = Array.from({ length: count }, (_, at) => 2 * Math.hypot(rows[at * 10 + 3], rows[at * 10 + 4], rows[at * 10 + 5])).sort((a, b) => a - b);
  return { head, count, rows, towards, tones, long: head.long ?? longs[Math.floor(count * 0.9)] ?? 0 };
}

/** What a plant comes down to where it shows no more than this part of its leaves. */
const SPARSE = 0.25;

/** A plant with the first of its leaves alone, as large as shareAt and the shader would draw them. */
export function sparsePlant(data: ArrayBuffer): ArrayBuffer {
  const { head, count, rows, towards, tones, long } = openPlant(data);
  const kept = Math.ceil(count * SPARSE);
  let text = JSON.stringify({ ...head, leaves: kept, long: long * SPARSE ** (-1 / FEWER) });
  text += " ".repeat(-text.length & 3);
  const written = new TextEncoder().encode(text);
  const sparse = new ArrayBuffer(4 + written.length + kept * 26);
  new DataView(sparse).setUint32(0, written.length, true);
  new Uint8Array(sparse, 4).set(written);
  const start = 4 + written.length;
  const larger = SPARSE ** -LARGER;
  new Int16Array(sparse, start, kept * 10).set(
    rows.subarray(0, kept * 10).map((value, at) => at % 10 > 2 && at % 10 < 9 ? Math.round(value * larger) : value));
  new Int8Array(sparse, start + kept * 20, kept * 3).set(towards.subarray(0, kept * 3));
  new Uint8Array(sparse, start + kept * 23, kept * 3).set(tones.subarray(0, kept * 3));
  return sparse;
}

/**
 * Puts together a file of tools/houses/plants.py, or what sparsePlant made of it: with the outline
 * of each leaf, or with four corners for it. Takes too long to be done between two frames.
 */
export function buildPlant(data: ArrayBuffer, outlined: boolean): BuiltPlant {
  const { head, count, rows, towards, tones, long: whole } = openPlant(data);
  const long = Math.min(32767, whole);
  const surface = new Surface();
  const thin = head.stems.filter(([, , radii]) => Math.max(...radii) < TRUNK_M);
  const thick = head.stems.filter((stem) => !thin.includes(stem));
  for (const stem of thin) tube(surface, stem, head.unit);
  for (const fruit of head.fruits) ball(surface, fruit, head.unit);
  const trunks = surface.corners.length;
  for (const stem of thick) tube(surface, stem, head.unit);
  const leaves = surface.corners.length;
  const rings = head.blades.map((blade) => outlined ? blade : diamond(blade))
    .map((outline) => [...outline, ...outline.slice(1, -1).reverse().map(([side, up]) => [-side, up])]);
  let reach = 0;
  const ends: number[] = [];
  const normal = new THREE.Vector3();
  const along = new THREE.Vector3();
  const across = new THREE.Vector3();
  const out = new THREE.Vector3();
  for (let leaf = 0; leaf < count; leaf += 1) {
    const row = rows.subarray(leaf * 10, leaf * 10 + 10);
    along.fromArray(row, 3);
    across.fromArray(row, 6);
    reach = Math.max(reach, Math.hypot(row[0], row[1], row[2] - head.height / head.unit / 2));
    out.fromArray(towards, leaf * 3).normalize();
    // The whole crown turns to the light more than the single leaf does.
    normal.crossVectors(across, along).normalize();
    if (normal.dot(out) < 0) normal.negate();
    normal.multiplyScalar(0.7).add(out).normalize().multiplyScalar(127);
    const facing = normal.toArray();
    const tone = tones.subarray(leaf * 3, leaf * 3 + 3);
    const corner = [0, 0, 0];
    const order = Math.floor((leaf / count) * 32767);
    const ring = rings[row[9]];
    let last = 0;
    for (const [side, up] of ring) {
      for (let axis = 0; axis < 3; axis += 1) corner[axis] = Math.round(side * row[6 + axis] + up * row[3 + axis]);
      last = surface.add(corner, row, order, long, facing, tone);
    }
    const first = last + 1 - ring.length;
    for (let at = 1; at + 1 < ring.length; at += 1) surface.corners.push(first, first + at, first + at + 1);
    ends.push(surface.corners.length);
  }
  return {
    arrays: surface.arrays(),
    ends: PARTS.map((part) => ends[Math.ceil(part * count) - 1] ?? leaves),
    height: head.height,
    reachM: Math.max(head.height / 2, (reach + long) * head.unit),
    leafM: long * head.unit,
    trunksFrom: trunks,
    leavesFrom: leaves
  };
}

/** Four corners that cover as much as the outline does. */
function diamond(outline: Array<[number, number]>): Array<[number, number]> {
  let area = 0;
  for (let at = 1; at < outline.length; at += 1) {
    area += (outline[at][1] - outline[at - 1][1]) * (outline[at][0] + outline[at - 1][0]) / 2;
  }
  return [[0, -1], [area, 0], [0, 1]];
}

const screen = (color: string) => [1, 3, 5].map((at) => Number.parseInt(color.slice(at, at + 2), 16));

function tube(surface: Surface, [color, line, radii, sides]: Head["stems"][number], unit: number): void {
  const points = line.map((point) => new THREE.Vector3(...point));
  const whole = points[points.length - 1].clone().sub(points[0]).normalize();
  const tone = screen(color);
  const rings = points.map((point, at) => {
    const way = points[Math.min(at + 1, points.length - 1)].clone().sub(points[Math.max(at - 1, 0)]).normalize();
    if (way.dot(whole) < 0.5) way.copy(whole);
    const a = new THREE.Vector3(Math.abs(way.x) < 0.8 ? 1 : 0, Math.abs(way.x) < 0.8 ? 0 : 1, 0).cross(way).normalize();
    const b = way.clone().cross(a);
    return Array.from({ length: sides }, (_, side) => {
      const turn = (2 * Math.PI * side) / sides;
      const out = a.clone().multiplyScalar(Math.cos(turn)).addScaledVector(b, Math.sin(turn));
      const place = point.clone().addScaledVector(out, radii[at]).divideScalar(unit).round();
      return surface.add([0, 0, 0], place.toArray(), -1, 0, out.multiplyScalar(127).toArray(), tone);
    });
  });
  for (let at = 0; at + 1 < rings.length; at += 1) {
    for (let side = 0; side < sides; side += 1) {
      const next = (side + 1) % sides;
      surface.corners.push(rings[at][side], rings[at][next], rings[at + 1][next], rings[at][side], rings[at + 1][next], rings[at + 1][side]);
    }
  }
}

const BALL = new THREE.OctahedronGeometry(1, 1);

function ball(surface: Surface, [color, x, y, z, radius]: Head["fruits"][number], unit: number): void {
  const from = BALL.getAttribute("position");
  const tone = screen(color);
  for (let corner = 0; corner < from.count; corner += 1) {
    const out = new THREE.Vector3().fromBufferAttribute(from, corner);
    const place = [x, y, z].map((middle, axis) => Math.round((middle + radius * out.getComponent(axis)) / unit));
    surface.corners.push(surface.add([0, 0, 0], place, -1, 0, out.multiplyScalar(127).toArray(), tone));
  }
}

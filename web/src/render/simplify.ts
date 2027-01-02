/** A surface as the corners of its triangles. Vertices that lie in one place are one point, whatever else they differ in. */
export interface Surface {
  positions: ArrayLike<number>;
  normals: ArrayLike<number>;
  indices: ArrayLike<number>;
}

// A rod that loses more of its surface than this has become a ribbon, which is not seen from its side.
const KEPT_AREA = 0.75;
const TURNED = 0.2;
const LIT = 0.2;

/**
 * The triangles that are left of a surface where it may be off by `offM`: corners go to others that are there
 * already, those first that change least, and everything that stands by itself keeps its thickness.
 */
export function simplified({ positions, normals, indices }: Surface, offM: number): Uint32Array {
  const pointOf = weld(positions);
  const count = pointOf.length;
  const verticesAt: number[][] = Array.from({ length: count }, () => []);
  pointOf.forEach((point, vertex) => verticesAt[point].push(vertex));
  const at = (point: number, axis: number) => positions[point * 3 + axis];
  const faces: Array<[number, number, number] | null> = [];
  for (let corner = 0; corner + 2 < indices.length; corner += 3) faces.push([indices[corner], indices[corner + 1], indices[corner + 2]]);
  const around: Array<Set<number> | undefined> = new Array(count);
  const quadrics = new Float64Array(count * 10);
  const area = new Float64Array(count);
  const things = new Int32Array(count).map((_, point) => point);
  const thingOf = (point: number): number => {
    while (things[point] !== point) point = things[point] = things[things[point]];
    return point;
  };
  const cross = (a: number, b: number, c: number): [number, number, number] => {
    const [ux, uy, uz] = [at(b, 0) - at(a, 0), at(b, 1) - at(a, 1), at(b, 2) - at(a, 2)];
    const [vx, vy, vz] = [at(c, 0) - at(a, 0), at(c, 1) - at(a, 1), at(c, 2) - at(a, 2)];
    return [uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx];
  };
  const addPlane = (point: number, [x, y, z]: readonly number[], far: number, weight: number) => {
    const plane = [x, y, z, far];
    let to = point * 10;
    for (let row = 0; row < 4; row += 1) for (let column = row; column < 4; column += 1) quadrics[to++] += weight * plane[row] * plane[column];
  };
  const edges = new Map<number, number>();
  faces.forEach((face, index) => {
    const [a, b, c] = face!.map((vertex) => pointOf[vertex]);
    const normal = cross(a, b, c);
    const size = Math.hypot(...normal);
    if (a === b || b === c || c === a || size === 0) {
      faces[index] = null;
      return;
    }
    const unit = normal.map((value) => value / size);
    const far = -(unit[0] * at(a, 0) + unit[1] * at(a, 1) + unit[2] * at(a, 2));
    for (const point of [a, b, c]) {
      (around[point] ??= new Set()).add(index);
      addPlane(point, unit, far, 1);
    }
    for (const [from, to] of [[a, b], [b, c], [c, a]]) {
      things[thingOf(from)] = thingOf(to);
      const edge = Math.min(from, to) * count + Math.max(from, to);
      edges.set(edge, (edges.get(edge) ?? 0) + 1);
    }
  });
  faces.forEach((face) => {
    if (face === null) return;
    const [a, b, c] = face.map((vertex) => pointOf[vertex]);
    const normal = cross(a, b, c);
    const size = Math.hypot(...normal);
    area[thingOf(a)] += size;
    for (const [from, to] of [[a, b], [b, c], [c, a]]) {
      if (edges.get(Math.min(from, to) * count + Math.max(from, to)) !== 1) continue;
      // Nothing but this holds the rim of a sheet where it is.
      const way = [0, 1, 2].map((axis) => at(to, axis) - at(from, axis));
      const out = [way[1] * normal[2] - way[2] * normal[1], way[2] * normal[0] - way[0] * normal[2], way[0] * normal[1] - way[1] * normal[0]];
      const long = Math.hypot(...out);
      const unit = out.map((value) => value / long);
      const far = -(unit[0] * at(from, 0) + unit[1] * at(from, 1) + unit[2] * at(from, 2));
      for (const point of [from, to]) addPlane(point, unit, far, 1);
    }
  });
  const least = area.map((value) => value * KEPT_AREA);

  const offAt = (from: number, to: number): number => {
    const [x, y, z] = [at(to, 0), at(to, 1), at(to, 2)];
    const q = (index: number) => quadrics[from * 10 + index] + quadrics[to * 10 + index];
    return q(0) * x * x + 2 * q(1) * x * y + 2 * q(2) * x * z + 2 * q(3) * x + q(4) * y * y + 2 * q(5) * y * z + 2 * q(6) * y + q(7) * z * z + 2 * q(8) * z + q(9);
  };
  const turns = new Int32Array(count);
  const queue = new Queue();
  const ask = (from: number, to: number) => {
    const off = Math.max(0, offAt(from, to));
    if (off <= offM * offM) queue.add([off + 1e-9 * Math.hypot(at(from, 0) - at(to, 0), at(from, 1) - at(to, 1), at(from, 2) - at(to, 2)), from, to, turns[from], turns[to]]);
  };
  const beside = (point: number) => {
    const found = new Set<number>();
    for (const face of around[point] ?? []) for (const vertex of faces[face]!) found.add(pointOf[vertex]);
    found.delete(point);
    return found;
  };
  for (let point = 0; point < count; point += 1) if (around[point] !== undefined) for (const to of beside(point)) ask(point, to);

  for (let next = queue.take(); next !== undefined; next = queue.take()) {
    const [, from, to, fromTurn, toTurn] = next;
    if (turns[from] !== fromTurn || turns[to] !== toTurn || around[from] === undefined || around[to] === undefined) continue;
    const going: number[] = [];
    const turned: Array<[face: number, corner: number, vertex: number]> = [];
    let grows = 0;
    let folds = false;
    for (const face of around[from]!) {
      const points = faces[face]!.map((vertex) => pointOf[vertex]);
      const before = cross(points[0], points[1], points[2]);
      const size = Math.hypot(...before);
      if (points.includes(to)) {
        going.push(face);
        grows -= size;
        continue;
      }
      const [a, b, c] = points.map((point) => point === from ? to : point);
      const after = cross(a, b, c);
      const now = Math.hypot(...after);
      if (before[0] * after[0] + before[1] * after[1] + before[2] * after[2] < TURNED * size * now || now === 0) {
        folds = true;
        break;
      }
      grows += now - size;
      const corner = points.indexOf(from);
      const vertex = likest(normals, faces[face]![corner], verticesAt[to]);
      // Lit from behind it would be black.
      if (after[0] * normals[vertex * 3] + after[1] * normals[vertex * 3 + 1] + after[2] * normals[vertex * 3 + 2] < LIT * now) {
        folds = true;
        break;
      }
      turned.push([face, corner, vertex]);
    }
    const thing = thingOf(from);
    if (folds || area[thing] + grows < least[thing]) continue;
    area[thing] += grows;
    for (const face of going) {
      for (const vertex of faces[face]!) around[pointOf[vertex]]?.delete(face);
      faces[face] = null;
    }
    for (const [face, corner, vertex] of turned) {
      faces[face]![corner] = vertex;
      around[to]!.add(face);
    }
    around[from] = undefined;
    for (let index = 0; index < 10; index += 1) quadrics[to * 10 + index] += quadrics[from * 10 + index];
    turns[to] += 1;
    for (const other of beside(to)) {
      ask(to, other);
      ask(other, to);
    }
  }
  return new Uint32Array(faces.flatMap((face) => face ?? []));
}

/** The same for one surface after another, each from rough to rougher. */
export const simplifiedEach = (surfaces: readonly Surface[], offsM: readonly number[]): Uint32Array[][] => surfaces.map((surface) => {
  let { indices } = surface;
  return offsM.map((offM) => {
    const fewer = simplified({ ...surface, indices }, offM);
    indices = fewer;
    return fewer;
  });
});

/** Of these vertices, the one that is lit most like this one. */
function likest(normals: ArrayLike<number>, vertex: number, among: readonly number[]): number {
  let best = among[0];
  let most = -Infinity;
  for (const one of among) {
    const like = normals[vertex * 3] * normals[one * 3] + normals[vertex * 3 + 1] * normals[one * 3 + 1] + normals[vertex * 3 + 2] * normals[one * 3 + 2];
    if (like > most) [best, most] = [one, like];
  }
  return best;
}

/** For each vertex the first one that lies where it does. */
function weld(positions: ArrayLike<number>): Int32Array {
  const known = new Map<string, number>();
  return Int32Array.from({ length: positions.length / 3 }, (_, vertex) => {
    const key = `${Math.round(positions[vertex * 3] * 1e5)},${Math.round(positions[vertex * 3 + 1] * 1e5)},${Math.round(positions[vertex * 3 + 2] * 1e5)}`;
    const first = known.get(key);
    if (first === undefined) known.set(key, vertex);
    return first ?? vertex;
  });
}

type Collapse = [off: number, from: number, to: number, fromTurn: number, toTurn: number];

/** Gives the least first. */
class Queue {
  private readonly heap: Collapse[] = [];

  add(item: Collapse): void {
    const { heap } = this;
    let at = heap.push(item) - 1;
    while (at > 0) {
      const up = (at - 1) >> 1;
      if (heap[up][0] <= item[0]) break;
      heap[at] = heap[up];
      at = up;
    }
    heap[at] = item;
  }

  take(): Collapse | undefined {
    const { heap } = this;
    const first = heap[0];
    const last = heap.pop();
    if (last === undefined || heap.length === 0) return first;
    let at = 0;
    for (;;) {
      let down = 2 * at + 1;
      if (down >= heap.length) break;
      if (down + 1 < heap.length && heap[down + 1][0] < heap[down][0]) down += 1;
      if (heap[down][0] >= last[0]) break;
      heap[at] = heap[down];
      at = down;
    }
    heap[at] = last;
    return first;
  }
}

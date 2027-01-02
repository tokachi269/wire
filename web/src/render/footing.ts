import { depthIn, type LotRing } from "../houses";

const CELL_M = 0.15;
// Steps and kerbs are walked over, and branches and roofs under.
const FROM_M = 0.5;
const TO_M = 1.5;
/** Further from a thing than this it is not known how far. */
const KNOWN_M = 0.6;
const AROUND = Math.ceil(KNOWN_M / CELL_M);

/** How far it is from each place of a lot to the next wall, fence or car. */
export interface FootingMap {
  awayM: Float32Array;
  from: [number, number];
  across: number;
  along: number;
}

const NEAR: Array<[dx: number, dy: number, awayM: number]> = [];
for (let dy = -AROUND; dy <= AROUND; dy += 1) {
  for (let dx = -AROUND; dx <= AROUND; dx += 1) {
    const awayM = Math.hypot(dx, dy) * CELL_M;
    if (awayM < KNOWN_M) NEAR.push([dx, dy, awayM]);
  }
}

export function mapFooting(ring: LotRing, groundM: number, faces: ReadonlyArray<{ positions: Float32Array; indices: Uint32Array }>): FootingMap {
  const [xs, ys] = [ring.map(([x]) => x), ring.map(([, y]) => y)];
  // What hangs over the edge of the lot counts too.
  const from: [number, number] = [Math.min(...xs) - 2 * KNOWN_M, Math.min(...ys) - 2 * KNOWN_M];
  const across = Math.ceil((Math.max(...xs) + 2 * KNOWN_M - from[0]) / CELL_M) + 1;
  const along = Math.ceil((Math.max(...ys) + 2 * KNOWN_M - from[1]) / CELL_M) + 1;
  const map = { awayM: new Float32Array(across * along).fill(KNOWN_M), from, across, along };
  const filled = new Uint8Array(map.awayM.length);
  for (const { positions, indices } of faces) {
    for (let at = 0; at < indices.length; at += 3) fill(map, filled, positions, indices, at, groundM);
  }
  for (let at = 0; at < filled.length; at += 1) {
    if (filled[at] === 0) continue;
    const [column, row] = [at % across, Math.floor(at / across)];
    for (const [dx, dy, awayM] of NEAR) {
      if (column + dx < 0 || column + dx >= across || row + dy < 0 || row + dy >= along) continue;
      const to = at + dy * across + dx;
      if (awayM < map.awayM[to]) map.awayM[to] = awayM;
    }
  }
  return map;
}

/** What of a lot is in the way of who walks there. */
export class Footing {
  constructor(readonly ring: LotRing, readonly groundM: number, private readonly map: FootingMap) {}

  /** At most KNOWN_M. */
  at(x: number, y: number): number {
    const { awayM, from, across, along } = this.map;
    const [column, row] = [(x - from[0]) / CELL_M, (y - from[1]) / CELL_M];
    const [left, low] = [Math.floor(column), Math.floor(row)];
    if (left < 0 || low < 0 || left >= across - 1 || low >= along - 1) return KNOWN_M;
    const [partX, partY] = [column - left, row - low];
    const at = low * across + left;
    return (awayM[at] * (1 - partX) + awayM[at + 1] * partX) * (1 - partY) +
      (awayM[at + across] * (1 - partX) + awayM[at + across + 1] * partX) * partY;
  }

  within(x: number, y: number): boolean {
    return depthIn(this.ring, x, y) > 0;
  }

}

function fill(
  { from, across, along }: FootingMap, filled: Uint8Array, positions: Float32Array, indices: Uint32Array, at: number, groundM: number
): void {
  const [low, high] = [groundM + FROM_M, groundM + TO_M];
  const [first, second, third] = [indices[at] * 3, indices[at + 1] * 3, indices[at + 2] * 3];
  const [za, zb, zc] = [positions[first + 2], positions[second + 2], positions[third + 2]];
  if (Math.max(za, zb, zc) < low || Math.min(za, zb, zc) > high) return;
  let shape = [first, second, third].map((corner) => [positions[corner], positions[corner + 1], positions[corner + 2]]);
  for (const [edge, way] of [[low, 1], [high, -1]]) {
    shape = shape.flatMap((a, index) => {
      const b = shape[(index + 1) % shape.length];
      const [inA, inB] = [(a[2] - edge) * way, (b[2] - edge) * way];
      const crossed = (inA < 0) !== (inB < 0) ? [a.map((value, axis) => value + (b[axis] - value) * inA / (inA - inB))] : [];
      return inA >= 0 ? [a, ...crossed] : crossed;
    });
  }
  for (let index = 2; index < shape.length; index += 1) {
    const [a, b, c] = [shape[0], shape[index - 1], shape[index]];
    const long = Math.max(Math.hypot(b[0] - a[0], b[1] - a[1]), Math.hypot(c[0] - a[0], c[1] - a[1]), Math.hypot(c[0] - b[0], c[1] - b[1]));
    const steps = Math.max(1, Math.ceil(long / (0.8 * CELL_M)));
    for (let i = 0; i <= steps; i += 1) {
      for (let j = 0; j <= steps - i; j += 1) {
        const column = Math.round((a[0] + ((b[0] - a[0]) * i + (c[0] - a[0]) * j) / steps - from[0]) / CELL_M);
        const row = Math.round((a[1] + ((b[1] - a[1]) * i + (c[1] - a[1]) * j) / steps - from[1]) / CELL_M);
        if (column >= 0 && row >= 0 && column < across && row < along) filled[row * across + column] = 1;
      }
    }
  }
}

import type { HouseOpening } from "./houses";
import type { WorldPoint } from "./store/viewer";

/** docs/roadside/architecture.md says where they lie. */
export interface KerbSlope {
  key: string;
  segment: number;
  kind: string;
  /** The top of the kerb, and the way into the road. */
  at: WorldPoint;
  inward: [number, number];
  /** From there down to the road where the slope ends. */
  dropM: number;
  /** Along the kerb. */
  longScale: number;
  /** As it lies now: away from the kerb, and turned. */
  offM: number;
  turnRad: number;
}

/** How wide and deep one of each is, how many shapes there are of it, and how common it is. */
const KINDS = {
  rubber: { wideM: 1, deepM: 0.354, shapes: 2, weight: 26 },
  striped: { wideM: 1, deepM: 0.354, shapes: 2, weight: 12 },
  iron: { wideM: 0.375, deepM: 0.396, shapes: 4, weight: 14 },
  concrete: { wideM: 0.444, deepM: 0.396, shapes: 3, weight: 15 },
  resin: { wideM: 0.6, deepM: 0.275, shapes: 1, weight: 9 },
  black: { wideM: 0.6, deepM: 0.275, shapes: 1, weight: 6 },
  plate: { wideM: 0.92, deepM: 0.43, shapes: 2, weight: 7 },
  board: { wideM: 2, deepM: 0.3, shapes: 1, weight: 2 },
  mortar: { wideM: 3, deepM: 0.42, shapes: 3, weight: 6 },
  asphalt: { wideM: 3, deepM: 0.5, shapes: 3, weight: 3 }
} as const;
type Kind = keyof typeof KINDS;
const NAMES = Object.keys(KINDS) as Kind[];
const ALL = NAMES.reduce((sum, name) => sum + KINDS[name].weight, 0);
/** What a broken one is made up with. */
const IN_PLACE_OF: Partial<Record<Kind, Kind>> = { rubber: "striped", striped: "rubber", resin: "black", black: "resin" };
const BY_HAND: ReadonlySet<Kind> = new Set<Kind>(["mortar", "asphalt", "board"]);

const SHARE = 0.34;
const CORNER_M = 0.396;
const NUMBERS = 6;
/** From the middle of the longest to its end. */
const MOST_M = 2;

function chance([road, side, fromM]: HouseOpening, salt: number): number {
  const value = Math.sin(road * 91.7 + (side === "left" ? 13.1 : 0) + Math.round(fromM * 10) * 7.31 + salt * 311.7) * 43758.5453;
  return value - Math.floor(value);
}

/** Whether cars go over the kerb on slopes, as nobody had it lowered. */
export const isSloped = (opening: HouseOpening): boolean => opening[4] !== "people" && chance(opening, 1) < SHARE;

/** The same openings, telling the road where its edge stays as it is. */
export function keepingKerbs(openings: readonly HouseOpening[]): HouseOpening[] {
  return openings.map((opening) => (isSloped(opening) ? [opening[0], opening[1], opening[2], opening[3], opening[4] ?? "car", true] : opening));
}

export interface LaidPiece { kind: string; onM: number; longScale: number; offM: number; turnRad: number }

function kindOf(opening: HouseOpening): Kind {
  let left = chance(opening, 2) * ALL;
  return NAMES.find((name) => (left -= KINDS[name].weight) < 0) ?? "rubber";
}

/** What lies side by side before an opening, from its middle. */
export function slopesBefore(opening: HouseOpening): LaidPiece[] {
  const wideM = opening[3] - opening[2];
  const kind = kindOf(opening);
  const { wideM: eachM } = KINDS[kind];
  // Most people take care with them, and a few do not.
  const careless = chance(opening, 4) ** 3;
  const shape = (name: Kind, index: number) => `${name}_${Math.floor(chance(opening, 30 + index) * KINDS[name].shapes)}`;
  if (BY_HAND.has(kind)) {
    const longM = kind === "board" ? Math.min(wideM, 2 + 1.2 * chance(opening, 5)) : wideM * (0.82 + 0.22 * chance(opening, 5));
    return [{
      kind: shape(kind, 0), onM: (chance(opening, 6) - 0.5) * 0.8 * Math.max(0, wideM - longM), longScale: longM / eachM,
      offM: kind === "board" ? 0.01 : -0.004, turnRad: kind === "board" ? (chance(opening, 7) - 0.5) * 0.06 * careless : 0
    }];
  }
  const placed = (name: string, index: number, onM: number, steady: number): LaidPiece => ({
    kind: name, onM: onM + (chance(opening, 90 + index) - 0.5) * 0.05 * careless * steady, longScale: 1,
    offM: 0.005 + (0.012 + 0.05 * careless) * steady * chance(opening, 50 + index),
    turnRad: (chance(opening, 70 + index) - 0.5) * (0.02 + 0.13 * careless) * steady
  });
  // Iron ones are bolted to each other.
  const steady = kind === "iron" ? 0.25 : 1;
  const row = (middleM: number, many: number, from: number) => Array.from({ length: many }, (_, index) => {
    const name = chance(opening, 110 + from + index) < 0.07 ? IN_PLACE_OF[kind] ?? kind : kind;
    return placed(shape(name, from + index), from + index, middleM + (index - (many - 1) / 2) * (eachM + 0.004), steady);
  });
  const roomM = wideM - (kind === "iron" ? 2 * CORNER_M : 0);
  const most = Math.max(1, Math.floor(roomM / (eachM + 0.004)));
  const pairM = eachM < 0.5 ? 2 : 1;
  // Some lay only what the wheels need.
  if (kind !== "iron" && wideM > 2.4 && most >= 2 * pairM + 1 && chance(opening, 3) < 0.28) {
    const apartM = Math.min(0.75, wideM / 2 - (pairM * eachM) / 2);
    return [...row(-apartM, pairM, 0), ...row(apartM, pairM, pairM)];
  }
  const count = most > 2 && chance(opening, 8) < 0.25 ? most - 1 : most;
  const sideM = (chance(opening, 6) - 0.5) * 0.9 * Math.max(0, roomM - count * (eachM + 0.004));
  const all = row(sideM, count, 0);
  if (kind === "iron") {
    // Who stands on the kerb looks into the road; on its right side the edge runs the other way.
    const halfM = ((count * (eachM + 0.004)) / 2) * (opening[1] === "left" ? 1 : -1);
    if (chance(opening, 9) < 0.7) all.push(placed("ironleft_0", 20, sideM + halfM, 0.25), placed("ironright_0", 21, sideM - halfM, 0.25));
    return all;
  }
  // One has broken, and nobody has seen to it.
  return count > 3 && chance(opening, 10) < 0.06 ? all.filter((_, index) => index !== Math.floor(chance(opening, 11) * count)) : all;
}

/** Whether a place lies under one of them. */
export function coveredBy(slopes: readonly KerbSlope[]): (x: number, y: number) => boolean {
  const cellM = 4;
  const cell = (x: number, y: number) => `${Math.floor(x / cellM)}:${Math.floor(y / cellM)}`;
  const near = new Map<string, KerbSlope[]>();
  for (const slope of slopes) {
    const [x, y] = slope.at;
    const cells = new Set([-1, 1].flatMap((dx) => [-1, 1].map((dy) => cell(x + dx * MOST_M, y + dy * MOST_M))));
    for (const key of cells) near.set(key, [...near.get(key) ?? [], slope]);
  }
  return (x, y) => (near.get(cell(x, y)) ?? []).some(({ kind, at, inward, longScale }) => {
    const [dx, dy] = [x - at[0], y - at[1]];
    const inM = dx * inward[0] + dy * inward[1];
    const { wideM, deepM } = sizeOf(kind);
    const halfM = (wideM * longScale) / 2;
    return inM > -0.01 && inM < deepM + 0.04 && Math.abs(dy * inward[0] - dx * inward[1]) < halfM + 0.02;
  });
}

const sizeOf = (kind: string): { wideM: number; deepM: number } => KINDS[kind.split("_")[0] as Kind] ?? { wideM: 2 * CORNER_M, deepM: CORNER_M };

/** For openings that are sloped. `steps` gives for each place on an edge what kerbSteps() of the bridge does. */
export function kerbSlopes(openings: readonly HouseOpening[], steps: (asked: number[]) => Float64Array): KerbSlope[] {
  const pieces = openings.flatMap((opening) => slopesBefore(opening).map((piece, index) => ({ opening, index, ...piece })));
  if (pieces.length === 0) return [];
  const found = steps(pieces.flatMap(({ opening: [road, side, fromM, toM], kind, onM }) =>
    [road, side === "left" ? 1 : 0, (fromM + toM) / 2, onM, sizeOf(kind).deepM]));
  return pieces.flatMap(({ opening, index, kind, longScale, offM, turnRad }, at) => {
    const [x, y, z, inX, inY, dropM] = found.subarray(at * NUMBERS, (at + 1) * NUMBERS);
    if (!Number.isFinite(x)) return [];
    return [{
      key: `${opening[0]}/${opening[1]}/${opening[2].toFixed(1)}/${index}`, segment: opening[0], kind, at: [x, y, z] as WorldPoint,
      inward: [inX, inY] as KerbSlope["inward"], dropM, longScale, offM, turnRad
    }];
  });
}

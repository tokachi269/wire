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
  /** From there down to the foot of the kerb. */
  dropM: number;
  /** How far the gutter rises from there into the road, for each metre. */
  lean: number;
  /** How far the road rises to the left of who looks into it, for each metre. */
  rise: number;
  /** As it lies now: away from the kerb, and turned. */
  offM: number;
  turnRad: number;
}

/** How wide and deep one of each is, how many shapes there are of it, and how common it is. */
const KINDS = {
  rubber: { wideM: 1, deepM: 0.354, shapes: 2, weight: 42 },
  iron: { wideM: 0.375, deepM: 0.396, shapes: 4, weight: 22 },
  concrete: { wideM: 0.444, deepM: 0.396, shapes: 3, weight: 24 },
  plate: { wideM: 0.92, deepM: 0.43, shapes: 2, weight: 12 }
} as const;
type Kind = keyof typeof KINDS;
const NAMES = Object.keys(KINDS) as Kind[];
const SHARE = 0.34;
const CORNER_M = 0.396;
const NUMBERS = 6;
/** How far from the middle of one its ends are asked about, of its width. */
const END = 0.45;
const FOOT_M = 0.03;
/** From the middle of the longest to its end. */
const MOST_M = 0.7;

function chance([road, side, fromM]: HouseOpening, salt: number): number {
  const value = Math.sin(road * 91.7 + (side === "left" ? 13.1 : 0) + Math.round(fromM * 10) * 7.31 + salt * 311.7) * 43758.5453;
  return value - Math.floor(value);
}

/** Whether cars go over the kerb on slopes, as nobody had it lowered. */
export const isSloped = (opening: HouseOpening): boolean => opening[4] !== "people" && opening[5] !== true && chance(opening, 1) < SHARE;

/** The same openings, telling the road where its edge stays as it is. */
export function keepingKerbs(openings: readonly HouseOpening[]): HouseOpening[] {
  return openings.map((opening) => (isSloped(opening) ? [opening[0], opening[1], opening[2], opening[3], opening[4] ?? "car", true, opening[6]] : opening));
}

export interface LaidPiece { kind: string; onM: number; offM: number; turnRad: number }

/** Checkered plate lies there until it is brown, and before a new house it looks out of place. */
const PLATE_BEFORE = 1988;

function kindOf(opening: HouseOpening): Kind {
  const names = (opening[6] ?? 0) >= PLATE_BEFORE ? NAMES.filter((name) => name !== "plate") : NAMES;
  let left = chance(opening, 2) * names.reduce((sum, name) => sum + KINDS[name].weight, 0);
  return names.find((name) => (left -= KINDS[name].weight) < 0) ?? "rubber";
}

/** What lies side by side before an opening, from its middle. */
export function slopesBefore(opening: HouseOpening): LaidPiece[] {
  const wideM = opening[3] - opening[2];
  const kind = kindOf(opening);
  const { wideM: eachM, shapes } = KINDS[kind];
  // Most people take care with them, and a few do not.
  const careless = chance(opening, 4) ** 3;
  const shape = (index: number) => `${kind}_${Math.floor(chance(opening, 30 + index) * shapes)}`;
  const placed = (name: string, index: number, onM: number, steady: number): LaidPiece => ({
    kind: name, onM: onM + (chance(opening, 90 + index) - 0.5) * 0.02 * careless * steady,
    offM: 0.004 + (0.006 + 0.02 * careless) * steady * chance(opening, 50 + index),
    turnRad: (chance(opening, 70 + index) - 0.5) * (0.012 + 0.045 * careless) * steady
  });
  // Iron ones are bolted to each other.
  const steady = kind === "iron" ? 0.25 : 1;
  const row = (middleM: number, many: number, from: number) => Array.from({ length: many }, (_, index) =>
    placed(shape(from + index), from + index, middleM + (index - (many - 1) / 2) * (eachM + 0.004), steady));
  const roomM = wideM - (kind === "iron" ? 2 * CORNER_M : 0);
  const most = Math.max(1, Math.floor(roomM / (eachM + 0.004)));
  const pairM = eachM < 0.5 ? 2 : 1;
  // Some lay only what the wheels need.
  if (kind !== "iron" && wideM > 2.4 && most >= 2 * pairM + 1 && chance(opening, 3) < 0.28) {
    const apartM = Math.min(0.75, wideM / 2 - (pairM * eachM) / 2);
    return [...row(-apartM, pairM, 0), ...row(apartM, pairM, pairM)];
  }
  const count = most > 2 && chance(opening, 8) < 0.25 ? most - 1 : most;
  const sideM = (chance(opening, 6) - 0.5) * 0.5 * Math.max(0, roomM - count * (eachM + 0.004));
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
  const cellM = 2;
  const cell = (x: number, y: number) => `${Math.floor(x / cellM)}:${Math.floor(y / cellM)}`;
  const near = new Map<string, KerbSlope[]>();
  for (const slope of slopes) {
    const [x, y] = slope.at;
    const cells = new Set([-1, 1].flatMap((dx) => [-1, 1].map((dy) => cell(x + dx * MOST_M, y + dy * MOST_M))));
    for (const key of cells) near.set(key, [...near.get(key) ?? [], slope]);
  }
  return (x, y) => (near.get(cell(x, y)) ?? []).some(({ kind, at, inward }) => {
    const [dx, dy] = [x - at[0], y - at[1]];
    const inM = dx * inward[0] + dy * inward[1];
    const { wideM, deepM } = sizeOf(kind);
    const halfM = wideM / 2;
    return inM > -0.01 && inM < deepM + 0.04 && Math.abs(dy * inward[0] - dx * inward[1]) < halfM + 0.02;
  });
}

const sizeOf = (kind: string): { wideM: number; deepM: number } => KINDS[kind.split("_")[0] as Kind] ?? { wideM: 2 * CORNER_M, deepM: CORNER_M };

/** For openings that are sloped. `steps` gives for each place on an edge what kerbSteps() of the bridge does. */
export function kerbSlopes(openings: readonly HouseOpening[], steps: (asked: number[]) => Float64Array): KerbSlope[] {
  const pieces = openings.flatMap((opening) => slopesBefore(opening).map((piece, index) => ({ opening, index, ...piece })));
  if (pieces.length === 0) return [];
  // Asked at the foot of the kerb and at the far side, near both ends of each: it lies as the gutter does, whichever way that falls.
  const found = steps(pieces.flatMap(({ opening: [road, side, fromM, toM], kind, onM }) => {
    const { wideM, deepM } = sizeOf(kind);
    return [-END, END].flatMap((end) => [FOOT_M, deepM].flatMap((reachM) =>
      [road, side === "left" ? 1 : 0, (fromM + toM) / 2, onM + end * wideM, reachM]));
  }));
  return pieces.flatMap(({ opening, index, kind, offM, turnRad }, piece) => {
    const [a, farA, b, farB] = [0, 1, 2, 3].map((one) => found.subarray((piece * 4 + one) * NUMBERS, (piece * 4 + one + 1) * NUMBERS));
    if (!Number.isFinite(a[0]) || !Number.isFinite(b[0])) return [];
    const middle = (number: number) => (a[number] + b[number]) / 2;
    const longM = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const inward = [middle(3) / Math.hypot(middle(3), middle(4)), middle(4) / Math.hypot(middle(3), middle(4))] as KerbSlope["inward"];
    const leftwards = (b[1] - a[1]) * inward[0] - (b[0] - a[0]) * inward[1] > 0 ? 1 : -1;
    return [{
      key: `${opening[0]}/${opening[1]}/${opening[2].toFixed(1)}/${index}`, segment: opening[0], kind,
      at: [middle(0), middle(1), middle(2)] as WorldPoint, inward, dropM: middle(5),
      lean: (middle(5) - (farA[5] + farB[5]) / 2) / (sizeOf(kind).deepM - FOOT_M),
      rise: (leftwards * ((b[2] - b[5]) - (a[2] - a[5]))) / longM, offM, turnRad
    }];
  });
}

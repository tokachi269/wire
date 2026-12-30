import { roadAreas, type HouseLot, type HouseOpening } from "./houses";
import type { WorldPoint } from "./store/viewer";

/** docs/wire/stay_wires.md says which poles get one, and where it may stand. */
export interface StayWire {
  poleId: number;
  top: WorldPoint;
  foot: WorldPoint;
}

interface Obstacle {
  outline: ReadonlyArray<readonly [number, number, ...number[]]>;
  overM: number;
  hollow?: boolean;
  street?: boolean;
}

type Edge = { segment: number; side: "left" | "right"; points: WorldPoint[]; along: number[] };

const OVER_ROAD_M = 4.5;
const OVER_CAR_M = 2.3;
const OVER_PEOPLE_M = 2.1;
const OVER_FENCE_M = 2;
const CAR_M = 5.5;
// A stay at the edge of the street would stand in front of the opening too.
const BEFORE_OPENING_M = 1;
const STAY_NUMBERS = 7;

export function stayObstacles(roads: string, lots: readonly HouseLot[], openings: readonly HouseOpening[]): Obstacle[] {
  return [
    ...roadAreas(roads).map((outline) => ({ outline, overM: Math.min(...outline.map(([, , z]) => z)) + OVER_ROAD_M, street: true })),
    ...entrances(roads, openings),
    ...lots.flatMap(({ ring, groundM, service }) => [
      { outline: ring, overM: groundM + OVER_FENCE_M, hollow: true },
      ...(service == null ? [] : [{ outline: service.walls, overM: groundM + service.top }])
    ])
  ];
}

export function streetEdges(roads: string): Edge[] {
  return (JSON.parse(roads) as { edges: Edge[] }).edges;
}

/** Where the cars of the houses stand and people come out, as far as the roads know. */
function entrances(roads: string, openings: readonly HouseOpening[]): Obstacle[] {
  if (openings.length === 0) return [];
  const edgeOf = new Map(streetEdges(roads).map((edge) => [`${edge.segment}/${edge.side}`, edge]));
  return openings.flatMap(([segment, side, fromM, toM, use]) => {
    const edge = edgeOf.get(`${segment}/${side}`);
    if (edge === undefined) return [];
    const [a, b] = [pointAt(edge, fromM), pointAt(edge, toM)];
    const long = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (long < 1e-6) return [];
    const out = (side === "left" ? 1 : -1) / long;
    const moved = ([x, y]: WorldPoint, byM: number): [number, number] => [x - (b[1] - a[1]) * out * byM, y + (b[0] - a[0]) * out * byM];
    const [deepM, overM] = use === "people" ? [BEFORE_OPENING_M, OVER_PEOPLE_M] : [CAR_M, OVER_CAR_M];
    return [{ outline: [moved(a, -BEFORE_OPENING_M), moved(b, -BEFORE_OPENING_M), moved(b, deepM), moved(a, deepM)] as Obstacle["outline"], overM: a[2] + overM }];
  });
}

function pointAt({ points, along }: { points: WorldPoint[]; along: number[] }, atM: number): WorldPoint {
  const next = Math.max(1, along.findIndex((distance) => distance >= atM));
  const at = along.length > 1 && atM > along[along.length - 1] ? along.length - 1 : next;
  const part = Math.min(1, Math.max(0, (atM - along[at - 1]) / Math.max(1e-9, along[at] - along[at - 1])));
  const [from, to] = [points[at - 1], points[at]];
  return [0, 1, 2].map((axis) => from[axis] + (to[axis] - from[axis]) * part) as WorldPoint;
}

/** As one row, in the order in which the Core reads it. */
export function groundNumbers(edges: ReadonlyArray<{ points: readonly WorldPoint[] }>, obstacles: readonly Obstacle[]): number[] {
  const numbers: number[] = [edges.length];
  for (const { points } of edges) {
    numbers.push(points.length);
    for (const point of points) numbers.push(...point);
  }
  for (const { outline, overM, hollow, street } of obstacles) {
    numbers.push(street ? 1 : 0, overM, hollow ? 1 : 0, outline.length);
    for (const [x, y] of outline) numbers.push(x, y);
  }
  return numbers;
}

export function readStays(numbers: Float64Array): StayWire[] {
  return Array.from({ length: numbers.length / STAY_NUMBERS }, (_, index) => {
    const [poleId, ...at] = numbers.subarray(index * STAY_NUMBERS, (index + 1) * STAY_NUMBERS);
    return { poleId, top: at.slice(0, 3) as WorldPoint, foot: at.slice(3) as WorldPoint };
  });
}

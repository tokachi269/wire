import type { HouseService } from "./service_lines";

export type LotRing = ReadonlyArray<readonly [number, number]>;

export interface HouseLot {
  key: string;
  /** The name of the file with its shape, once the house stands. */
  mesh: string | null;
  /** Counterclockwise, from its edge on the road. */
  ring: LotRing;
  groundM: number;
  /** Where a line from a pole may arrive; null where nothing stands that would need one. */
  service?: HouseService | null;
}

export const lotFront = ([[ax, ay], [bx, by]]: LotRing): [number, number] => [(ax + bx) / 2, (ay + by) / 2];

export const DISTRICTS = ["suburb", "estate", "inner", "villas"] as const;
export type District = (typeof DISTRICTS)[number];

/** A district, and what is different there. The names are those of the generator's `District`. */
export type TownKind = { like: District } & Partial<Record<
  "vacant" | "lot" | "front" | "coverage" | "cars" | "price" | "green" | "upkeep" | "open", number>>;

/** A part of the town that is not like the rest. Where two overlap, the first counts. */
export type TownArea = TownKind & { outline: Array<[number, number]> };

/** What is saved. The plan is the generator's own and is only handed back to it. */
export interface HousesDocument {
  built: boolean;
  district: District;
  areas: readonly TownArea[];
  seed: number;
  plan: Record<string, unknown> | null;
}

export interface HousesState extends HousesDocument {
  lots: readonly HouseLot[];
  /** What a road that is being drawn or moved would take. */
  covered: ReadonlySet<string>;
  /** Houses that stand of those a running request will bring; of none until the lots are known. */
  working: { built: number; of: number } | null;
  refused: readonly string[];
  /** Where the cars get in and out. */
  openings: readonly HouseOpening[];
  error: string;
}

export function createHousesState(): HousesState {
  return { built: false, district: "suburb", areas: [], seed: 1, plan: null, lots: [], covered: new Set(), working: null, refused: [], openings: [], error: "" };
}

/** Everything of a block is named after the block. */
export function blockOf(lotKey: string): string {
  return lotKey.slice(0, lotKey.lastIndexOf("/"));
}

/** With `added` before those it does not cover. */
export function townAreas(areas: readonly TownArea[], added: readonly TownArea[]): TownArea[] {
  const middle = (ring: ReadonlyArray<readonly [number, number]>): [number, number] => [
    ring.reduce((sum, [x]) => sum + x, 0) / ring.length,
    ring.reduce((sum, [, y]) => sum + y, 0) / ring.length
  ];
  return [...added, ...areas.filter(({ outline }) => !added.some((area) => inside(area.outline, ...middle(outline))))];
}

function inside(ring: ReadonlyArray<readonly [number, number]>, x: number, y: number): boolean {
  return ring.reduce((within, [ax, ay], index) => {
    const [bx, by] = ring[(index + 1) % ring.length];
    return (ay > y) !== (by > y) && x < ax + ((y - ay) * (bx - ax)) / (by - ay) ? !within : within;
  }, false);
}

// The generator puts what cars stand on 13 cm over the origin of a lot.
const PAVING_M = 0.13;
const OVER_LOWERED_EDGE_M = 0.02;
const NEIGHBOURHOOD_M = 8;

/**
 * Heights for lots by the roads of blockLines(): a car gets in over the edge where it is
 * lowered by stepM. The edge as it runs on either side counts, or a lot would sink with
 * its own driveway.
 */
export function lotLevels(roads: string, stepM: number): (front: readonly [number, number]) => number {
  const { edges } = JSON.parse(roads) as { edges: Array<{ points: Array<[number, number, number]> }> };
  return ([x, y]) => {
    let nearest = Infinity;
    let along = edges[0]?.points ?? [];
    for (const { points } of edges) {
      for (let index = 1; index < points.length; index += 1) {
        const [ax, ay] = points[index - 1];
        const [dx, dy] = [points[index][0] - ax, points[index][1] - ay];
        const part = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / Math.max(1e-9, dx * dx + dy * dy)));
        const far = Math.hypot(ax + dx * part - x, ay + dy * part - y);
        if (far < nearest) [nearest, along] = [far, points];
      }
    }
    if (along.length < 2) return 0;
    const [first, last] = [along[0], along[along.length - 1]];
    const long = Math.max(1e-9, Math.hypot(last[0] - first[0], last[1] - first[1]));
    const slope = (px: number, py: number) => first[2] + (last[2] - first[2]) *
      ((px - first[0]) * (last[0] - first[0]) + (py - first[1]) * (last[1] - first[1])) / (long * long);
    const over = along.filter(([px, py]) => Math.hypot(px - x, py - y) < NEIGHBOURHOOD_M).map(([px, py, z]) => z - slope(px, py));
    return slope(x, y) + Math.max(0, ...over) - stepM + OVER_LOWERED_EDGE_M - PAVING_M;
  };
}

type Line = ReadonlyArray<readonly [number, number, number]>;

const STEP_M = 1;
const TOUCHING_M = 0.3;
// A road this far below a lot runs under it in a tunnel.
const BENEATH_M = 2;
const CELL_M = 32;

/** The lines that go round every road of blockLines(). */
export function roadOutlines(roads: string): Line[] {
  const { edges } = JSON.parse(roads) as { edges: Array<{ points: Array<[number, number, number]> }> };
  return edges.map(({ points }) => points);
}

/** Outlines that cover every road and junction of blockLines(), and here and there a little more. */
export function roadAreas(roads: string): Line[] {
  type End = [segment: number, end: "start" | "end", side: string];
  type Point = [number, number, number];
  const { segments, edges, corners } = JSON.parse(roads) as {
    segments: Array<{ id: number; nodes: [number, number] }>;
    edges: Array<{ segment: number; side: string; points: Point[] }>;
    corners: Array<{ from: End; points: Point[] }>;
  };
  const sides = new Map(edges.map(({ segment, side, points }) => [`${segment}/${side}`, points]));
  const nodes = new Map(segments.map(({ id, nodes: ends }) => [id, ends]));
  const meeting = new Map<number, Point[]>();
  for (const { from: [segment, end], points } of corners) {
    const node = nodes.get(segment)?.[end === "start" ? 0 : 1];
    if (node !== undefined) meeting.set(node, [...(meeting.get(node) ?? []), ...points]);
  }
  return [
    ...segments.flatMap(({ id }) => {
      const [left, right] = [sides.get(`${id}/left`), sides.get(`${id}/right`)];
      return left === undefined || right === undefined ? [] : [[...left, ...right.slice().reverse()]];
    }),
    ...[...meeting.values()].map(hull).filter((ring) => ring.length > 2)
  ];
}

function hull<Point extends readonly [number, number, ...number[]]>(points: Point[]): Point[] {
  const sorted = points.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = (along: Point[]): Point[] => {
    const ring: Point[] = [];
    for (const at of along) {
      for (;;) {
        const [a, b] = ring.slice(-2);
        if (b === undefined || (b[0] - a[0]) * (at[1] - a[1]) - (b[1] - a[1]) * (at[0] - a[0]) > 0) break;
        ring.pop();
      }
      ring.push(at);
    }
    return ring.slice(0, -1);
  };
  return [...half(sorted), ...half(sorted.reverse())];
}

/** The lots that any of the lines runs into, further than along their edges. */
export function lotsUnder(lots: readonly HouseLot[], lines: readonly Line[]): Set<string> {
  const under = new Set<string>();
  if (lots.length === 0) return under;
  const cells = new Map<string, HouseLot[]>();
  for (const lot of lots) {
    const [xs, ys] = [0, 1].map((axis) => lot.ring.map((at) => at[axis]));
    for (let x = Math.floor(Math.min(...xs) / CELL_M); x <= Math.floor(Math.max(...xs) / CELL_M); x += 1) {
      for (let y = Math.floor(Math.min(...ys) / CELL_M); y <= Math.floor(Math.max(...ys) / CELL_M); y += 1) {
        const cell = cells.get(`${x}/${y}`);
        if (cell === undefined) cells.set(`${x}/${y}`, [lot]);
        else cell.push(lot);
      }
    }
  }
  for (const line of lines) {
    for (let index = 1; index < line.length; index += 1) {
      const [ax, ay, az] = line[index - 1];
      const [bx, by, bz] = line[index];
      const steps = Math.max(1, Math.ceil(Math.hypot(bx - ax, by - ay) / STEP_M));
      for (let step = 0; step <= steps; step += 1) {
        const part = step / steps;
        const [x, y, z] = [ax + (bx - ax) * part, ay + (by - ay) * part, az + (bz - az) * part];
        for (const lot of cells.get(`${Math.floor(x / CELL_M)}/${Math.floor(y / CELL_M)}`) ?? []) {
          if (!under.has(lot.key) && z > lot.groundM - BENEATH_M && depthIn(lot.ring, x, y) > TOUCHING_M) under.add(lot.key);
        }
      }
    }
  }
  return under;
}

/** How far inside an outline a place is; 0 outside. */
export function depthIn(ring: LotRing, x: number, y: number): number {
  let inside = false;
  let nearest = Infinity;
  ring.forEach(([ax, ay], index) => {
    const [bx, by] = ring[(index + 1) % ring.length];
    const [dx, dy] = [bx - ax, by - ay];
    if (ay > y !== by > y && x < ax + ((y - ay) * dx) / dy) inside = !inside;
    const part = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / Math.max(1e-9, dx * dx + dy * dy)));
    nearest = Math.min(nearest, Math.hypot(ax + dx * part - x, ay + dy * part - y));
  });
  return inside ? nearest : 0;
}

export type HouseOpening = [road: number, side: "left" | "right", fromM: number, toM: number];

export type HouseAnswer =
  | { sites: Array<{ lot: string; ring: LotRing }> }
  | { lot: string; mesh: string; ring: LotRing; service?: HouseService | null }
  | {
      done: true;
      lots: Array<{ lot: string; mesh: string; ring: LotRing; service?: HouseService | null }>;
      openings: HouseOpening[];
      plan: Record<string, unknown>;
      refused: string[];
    }
  | { missing: string }
  | { failed: string };

export interface HouseRequest {
  /** JSON, as the roads were told of. */
  roads: string;
  seed: number;
  district: District;
  areas: readonly TownArea[];
  plan: Record<string, unknown> | null;
}

export type HouseMaker = (request: HouseRequest, hear: (answer: HouseAnswer) => void) => Promise<void>;

const SERVICE = "/__wire_houses";

export const meshAddress = (mesh: string, part: "mesh" | "near") => `${SERVICE}/${mesh}.${part}`;

export const askHouses: HouseMaker = async (request, hear) => {
  const { roads, ...rest } = request;
  const response = await fetch(SERVICE, {
    method: "POST",
    headers: { "content-type": "application/json" },
    body: `{"roads":${roads},${JSON.stringify(rest).slice(1)}`
  });
  if (!response.ok || response.body === null) {
    hear({ failed: response.status === 404 ? "houses are only built by the development server" : await response.text() });
    return;
  }
  const reader = response.body.pipeThrough(new TextDecoderStream()).getReader();
  let held = "";
  for (;;) {
    const { done, value } = await reader.read();
    if (done) return;
    const lines = (held + value).split("\n");
    held = lines.pop()!;
    for (const line of lines) if (line !== "") hear(JSON.parse(line) as HouseAnswer);
  }
};

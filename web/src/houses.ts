import { buildInfo } from "./buildInfo";
import type { RoadEdge } from "./roadside";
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
  /** Those that are built and on their way to the view. */
  coming: { built: number; of: number } | null;
  refused: readonly string[];
  /** Where cars and people get in and out. */
  openings: readonly HouseOpening[];
  /** Those of them that the roads know of by now. */
  waysIn: readonly HouseOpening[];
  error: string;
}

export function createHousesState(): HousesState {
  return { built: false, district: "suburb", areas: [], seed: 1, plan: null, lots: [], covered: new Set(), working: null, coming: null, refused: [], openings: [], waysIn: [], error: "" };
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
  const nearestLine = nearestOf(roadOutlines(roads));
  return ([x, y]) => {
    const along = nearestLine(x, y);
    if (along === null) return 0;
    const [first, last] = [along[0], along[along.length - 1]];
    const long = Math.max(1e-9, Math.hypot(last[0] - first[0], last[1] - first[1]));
    const slope = (px: number, py: number) => first[2] + (last[2] - first[2]) *
      ((px - first[0]) * (last[0] - first[0]) + (py - first[1]) * (last[1] - first[1])) / (long * long);
    const over = along.filter(([px, py]) => Math.hypot(px - x, py - y) < NEIGHBOURHOOD_M).map(([px, py, z]) => z - slope(px, py));
    return slope(x, y) + Math.max(0, ...over) - stepM + OVER_LOWERED_EDGE_M - PAVING_M;
  };
}

/** Finds the line nearest to a place by looking only at what runs there, and further out if nothing does. */
function nearestOf(lines: readonly Line[]): (x: number, y: number) => Line | null {
  const cells = new Map<string, Array<[line: Line, index: number]>>();
  const cellOf = (at: number) => Math.floor(at / CELL_M);
  const [low, high] = [[Infinity, Infinity], [-Infinity, -Infinity]];
  for (const line of lines) {
    for (let index = 1; index < line.length; index += 1) {
      const [a, b] = [line[index - 1], line[index]];
      const from = [0, 1].map((axis) => cellOf(Math.min(a[axis], b[axis])));
      const to = [0, 1].map((axis) => cellOf(Math.max(a[axis], b[axis])));
      for (const axis of [0, 1]) {
        low[axis] = Math.min(low[axis], from[axis]);
        high[axis] = Math.max(high[axis], to[axis]);
      }
      for (let x = from[0]; x <= to[0]; x += 1) {
        for (let y = from[1]; y <= to[1]; y += 1) {
          const cell = cells.get(`${x}/${y}`);
          if (cell === undefined) cells.set(`${x}/${y}`, [[line, index]]);
          else cell.push([line, index]);
        }
      }
    }
  }
  return (x, y) => {
    const [cellX, cellY] = [cellOf(x), cellOf(y)];
    const reach = Math.max(high[0] - cellX, cellX - low[0], high[1] - cellY, cellY - low[1]);
    let nearest = Infinity;
    let found: Line | null = null;
    const inset = Math.min(x - cellX * CELL_M, (cellX + 1) * CELL_M - x, y - cellY * CELL_M, (cellY + 1) * CELL_M - y);
    for (let ring = 0; ring <= reach && (ring === 0 || (ring - 1) * CELL_M + inset < nearest); ring += 1) {
      for (let dx = -ring; dx <= ring; dx += 1) {
        for (let dy = -ring; dy <= ring; dy += Math.abs(dx) === ring ? 1 : Math.max(1, 2 * ring)) {
          for (const [line, index] of cells.get(`${cellX + dx}/${cellY + dy}`) ?? []) {
            const [ax, ay] = line[index - 1];
            const [bx, by] = [line[index][0] - ax, line[index][1] - ay];
            const part = Math.max(0, Math.min(1, ((x - ax) * bx + (y - ay) * by) / Math.max(1e-9, bx * bx + by * by)));
            const far = Math.hypot(ax + bx * part - x, ay + by * part - y);
            if (far < nearest) [nearest, found] = [far, line];
          }
        }
      }
    }
    return found;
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

type Boxed = { lot: HouseLot; low: [number, number]; high: [number, number] };

/** The lots that any of the lines runs into, further than along their edges. */
export function lotsUnder(lots: readonly HouseLot[], lines: readonly Line[]): Set<string> {
  const under = new Set<string>();
  if (lots.length === 0) return under;
  const cells = new Map<string, Boxed[]>();
  for (const lot of lots) {
    const [xs, ys] = [0, 1].map((axis) => lot.ring.map((at) => at[axis]));
    const boxed: Boxed = { lot, low: [Math.min(...xs), Math.min(...ys)], high: [Math.max(...xs), Math.max(...ys)] };
    for (let x = Math.floor(boxed.low[0] / CELL_M); x <= Math.floor(boxed.high[0] / CELL_M); x += 1) {
      for (let y = Math.floor(boxed.low[1] / CELL_M); y <= Math.floor(boxed.high[1] / CELL_M); y += 1) {
        const cell = cells.get(`${x}/${y}`);
        if (cell === undefined) cells.set(`${x}/${y}`, [boxed]);
        else cell.push(boxed);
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
        for (const { lot, low, high } of cells.get(`${Math.floor(x / CELL_M)}/${Math.floor(y / CELL_M)}`) ?? []) {
          if (x < low[0] || x > high[0] || y < low[1] || y > high[1]) continue;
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

export type HouseOpening = [road: number, side: "left" | "right", fromM: number, toM: number, use?: "car" | "people", keepsEdge?: boolean, builtIn?: number];

/** `front` is where cars and people come in; null at the corner of two roads. */
export interface HouseSite {
  lot: string;
  ring: LotRing;
  front?: RoadEdge | null;
}

export type HouseAnswer =
  /** Blocks in `kept` are as in the answer before, and not among the rest. */
  | { kept: string[]; sites: HouseSite[]; /** No more lots will be told of. */ whole?: true }
  | { lot: string; mesh: string; ring: LotRing; service?: HouseService | null; openings?: HouseOpening[] }
  | {
      done: true;
      number: string;
      kept: string[];
      lots: Array<{ lot: string; mesh: string | null; ring: LotRing; service?: HouseService | null }>;
      openings: HouseOpening[];
      plan: Record<string, unknown>;
      refused: string[];
    }
  | { missing: string }
  | { failed: string };

/** Where the camera is and the way it looks, seen from above; `wide` is half the angle it takes in. */
export interface HouseView {
  at: [number, number];
  toward: [number, number];
  wide: number;
}

/** How far a place is, one out of sight counting as farther; tools/houses/serve.py builds in this order. */
export function farFrom({ at, toward, wide }: HouseView): (point: readonly number[]) => number {
  const edge = Math.cos(wide);
  return ([x, y]) => {
    const [dx, dy] = [x - at[0], y - at[1]];
    const away = Math.hypot(dx, dy);
    return away < 15 || dx * toward[0] + dy * toward[1] >= away * edge ? away : away * 4;
  };
}

/** What is known of the ways in while the houses are still being built. */
export interface HouseEntrances {
  /** Whether every house entered from here has its ways in. */
  known(edge: RoadEdge): boolean;
  /** Lowers the edges for those that are known. */
  lower(): void;
  /** Resolves when more is known. */
  more(): Promise<void>;
  /** The roads they were asked for were loaded away. */
  gone(): boolean;
}

export interface HouseRequest {
  /** JSON, as the roads were told of. */
  roads: string;
  seed: number;
  district: District;
  areas: readonly TownArea[];
  plan: Record<string, unknown> | null;
  /** The number of the last answer, if all of it is at hand. */
  after: string | null;
  /** What it sees now is built first, also when that changes on the way. */
  view: () => HouseView | null;
}

export type HouseMaker = (request: HouseRequest, hear: (answer: HouseAnswer) => void) => Promise<void>;

const SERVICE = "/__wire_houses";
/** Beside the published page, as tests/townLots.test.ts puts them there while it is built. */
export const PUBLISHED_HOUSES = "houses";

/** The shape of a house as built, as it looks from some way off and from afar, and what stands there before any of these has come. */
export type HouseLevel = "mesh" | "near" | "mid" | "far" | "rough";
/** A plant is "sparse" from as far off as its house is "far"; the development server has only whole ones. */
export type HousePart = HouseLevel | "plant" | "sparse";

/** On the published page "town" stands for all houses; only its name is the same in every build. */
export const meshAddress = (mesh: string, part: HousePart) => import.meta.env.PROD
  ? `${import.meta.env.BASE_URL}${PUBLISHED_HOUSES}/${mesh}.${part}${mesh === "town" ? `?${encodeURIComponent(buildInfo.builtAt)}` : ""}`
  : `${SERVICE}/${mesh}.${part === "sparse" ? "plant" : part}`;

const LOOK_EVERY_MS = 1000;
const MOVED_M = 5;
const TURNED = Math.cos(0.4);

const post = (address: string, body: string) =>
  fetch(address, { method: "POST", headers: { "content-type": "application/json" }, body });

export const askHouses: HouseMaker = async (request, hear) => {
  const { roads, view, ...rest } = request;
  if (import.meta.env.PROD) return hearSaved(roads, hear);
  let seen = view();
  const looking = setInterval(() => {
    const now = view();
    if (now === null || (seen !== null && sameView(seen, now))) return;
    seen = now;
    void post(`${SERVICE}/seen`, JSON.stringify(now)).catch(() => undefined);
  }, LOOK_EVERY_MS);
  try {
    const response = await post(SERVICE, `{"roads":${roads},${JSON.stringify({ ...rest, seen }).slice(1)}`);
    if ([404, 405, 501].includes(response.status)) await hearSaved(roads, hear);
    else await hearAll(response, hear);
  } finally {
    clearInterval(looking);
  }
};

function sameView(a: HouseView, b: HouseView): boolean {
  return Math.hypot(a.at[0] - b.at[0], a.at[1] - b.at[1]) < MOVED_M && a.wide === b.wide &&
    a.toward[0] * b.toward[0] + a.toward[1] * b.toward[1] > TURNED;
}

/** The lots of the sample town, for a page with no one to build its houses. */
export interface SavedLots {
  /** Before the edges step down for these houses, and after. */
  roads: string[];
  sites: Array<{ lot: string; ring: LotRing; mesh?: string | null; service?: HouseService | null }>;
  openings: HouseOpening[];
}

export function markOf(text: string): string {
  let mark = 2166136261;
  for (let at = 0; at < text.length; at += 1) mark = Math.imul(mark ^ text.charCodeAt(at), 16777619);
  return `${text.length}-${(mark >>> 0).toString(16)}`;
}

async function savedLots(): Promise<SavedLots> {
  if (import.meta.env.PROD) {
    try {
      const answer = await fetch(`${import.meta.env.BASE_URL}${PUBLISHED_HOUSES}/town.json?${encodeURIComponent(buildInfo.builtAt)}`);
      if (answer.ok) return await answer.json() as SavedLots;
    } catch { /* The lots alone are part of the page. */ }
  }
  return (await import("./assets/town_lots.json")).default as unknown as SavedLots;
}

async function hearSaved(roads: string, hear: (answer: HouseAnswer) => void): Promise<void> {
  const saved = await savedLots();
  if (!saved.roads.includes(markOf(roads))) {
    hear({ failed: "公開したページでは家を作れません" });
    return;
  }
  hear({ kept: [], sites: saved.sites });
  hear({
    done: true, number: "", kept: [], plan: {}, refused: [], openings: saved.openings,
    lots: saved.sites.map((site) => ({ ...site, mesh: site.mesh ?? null }))
  });
}

async function hearAll(response: Response, hear: (answer: HouseAnswer) => void): Promise<void> {
  if (!response.ok || response.body === null) {
    hear({ failed: await response.text() });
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
}

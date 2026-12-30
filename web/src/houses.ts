/** One lot that stands: its shape by the name of its file, and the ground at its front. */
export interface HouseLot {
  key: string;
  mesh: string;
  /** The middle of its edge on the road. */
  front: [number, number];
  groundM: number;
}

export const DISTRICTS = ["suburb", "estate", "inner", "villas"] as const;
export type District = (typeof DISTRICTS)[number];

/** What is saved. The plan is the generator's own and is only handed back to it. */
export interface HousesDocument {
  built: boolean;
  district: District;
  seed: number;
  plan: Record<string, unknown> | null;
}

export interface HousesState extends HousesDocument {
  lots: readonly HouseLot[];
  /** Lots answered so far while a request runs. */
  working: number | null;
  refused: readonly string[];
  error: string;
}

export function createHousesState(): HousesState {
  return { built: false, district: "suburb", seed: 1, plan: null, lots: [], working: null, refused: [], error: "" };
}

/** Everything of a block is named after the block. */
export function blockOf(lotKey: string): string {
  return lotKey.slice(0, lotKey.lastIndexOf("/"));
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

export type HouseOpening = [road: number, side: "left" | "right", fromM: number, toM: number];

export type HouseAnswer =
  | { lot: string; mesh: string; front: [number, number] }
  | {
      done: true;
      lots: Array<{ lot: string; mesh: string; front: [number, number] }>;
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

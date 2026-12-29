import type { RoadPoint } from "./road";

export interface StreetChoiceInput {
  roadLayoutTemplateId: number;
  cornerRadiusM: number;
  weight: number;
}

export interface StreetRankInput {
  longM: number;
  shortM: number;
  choices: StreetChoiceInput[];
}

export interface StreetPlanInput {
  cornerX: number;
  cornerY: number;
  alongX: number;
  alongY: number;
  lengthM: number;
  depthM: number;
  seed: number;
  ranks: StreetRankInput[];
}

export interface RefusedStreet {
  startX: number;
  startY: number;
  endX: number;
  endY: number;
  why: string;
}

export interface StreetKind {
  longM: number;
  shortM: number;
  /** Presets by key, with how often each is drawn against the others. */
  presets: Array<{ key: string; weight: number }>;
}

/** Widest first. The blocks they leave are sized by eye, not by a standard. */
export const RESIDENTIAL_STREETS: readonly StreetKind[] = [
  { longM: 520, shortM: 520, presets: [{ key: "shouldered-four-lane", weight: 1 }] },
  { longM: 260, shortM: 180, presets: [{ key: "urban-two-lane", weight: 1 }] },
  {
    longM: 95,
    shortM: 34,
    presets: [
      { key: "local-street", weight: 3 },
      { key: "one-way-street", weight: 1 }
    ]
  }
];

export type StreetArea = Omit<StreetPlanInput, "seed" | "ranks">;

/** From the two ends of the first side and a point as far in as the area goes. */
export function streetArea(from: RoadPoint, to: RoadPoint, inside: RoadPoint): StreetArea | null {
  const lengthM = Math.hypot(to.x - from.x, to.y - from.y);
  if (lengthM < 1) return null;
  const along = { x: (to.x - from.x) / lengthM, y: (to.y - from.y) / lengthM };
  const depthM = along.x * (inside.y - from.y) - along.y * (inside.x - from.x);
  if (Math.abs(depthM) < 1) return null;
  const [corner, sign] = depthM > 0 ? [from, 1] : [to, -1];
  return {
    cornerX: corner.x,
    cornerY: corner.y,
    alongX: along.x * sign,
    alongY: along.y * sign,
    lengthM,
    depthM: Math.abs(depthM)
  };
}

export function streetAreaOutline(area: StreetArea, z: number): Float64Array {
  const { cornerX: x, cornerY: y, alongX, alongY, lengthM, depthM } = area;
  const at = (along: number, across: number): number[] =>
    [x + alongX * along - alongY * across, y + alongY * along + alongX * across, z];
  return Float64Array.from([
    at(0, 0), at(lengthM, 0), at(lengthM, depthM), at(0, depthM), at(0, 0)
  ].flat());
}

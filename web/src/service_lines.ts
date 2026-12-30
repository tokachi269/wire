import type { HouseLot } from "./houses";
import type { WorldPoint } from "./store/viewer";

/** Where a line may arrive at a house. Heights are over its lot. */
export interface ServiceEntry {
  point: WorldPoint;
  /** From where, about its middle, in radians. */
  heading: number;
  arc: number;
  /** Along the walls to the meter; empty where it goes inside at once. */
  run: WorldPoint[];
}

export interface HouseService {
  entries: ServiceEntry[];
  /** What another line may not go through, and up to which height. */
  walls: Array<[number, number]>;
  top: number;
}

export type ServiceLineKind = "power" | "lead" | "communication" | "communication_lead" | "conduit";

export type ServicePartKind = "line_hook" | "sleeve" | "tap_grip" | "line_clamp" | "cable_anchor" | "wall_eye" |
  "cabinet" | "protector" | "conduit_cap" | "saddle";

export interface ServiceLine {
  key: string;
  kind: ServiceLineKind;
  points: Float64Array;
}

export interface ServicePart {
  key: string;
  kind: ServicePartKind;
  /** Where it is, the way it faces, and its upper side. */
  pose: Float64Array;
}

export interface ServiceChoice {
  poleId: number;
  entry: number;
}

export interface ServicesState {
  lines: readonly ServiceLine[];
  parts: readonly ServicePart[];
  /** Houses that no line reaches. */
  without: readonly string[];
}

/** docs/wire/service_lines.md says where these come from. */
export const SERVICE_RULES = { longestM: 35, overRoadM: 5, clearOfOthersM: 0.4, stayM: 4 };

export interface ServiceAnswer {
  /** Pole and place of each house, or 0 and -1. */
  choices: Float64Array;
  /** House, kind and number of points of each line. */
  lines: Float64Array;
  points: Float64Array;
  /** House, kind, and three points of each part. */
  parts: Float64Array;
}

const KINDS: ServiceLineKind[] = ["power", "lead", "communication", "communication_lead", "conduit"];
const PART_KINDS: ServicePartKind[] = ["line_hook", "sleeve", "tap_grip", "line_clamp", "cable_anchor", "wall_eye",
  "cabinet", "protector", "conduit_cap", "saddle"];
const PART_NUMBERS = 11;
const NO_POLE: ServiceChoice = { poleId: 0, entry: -1 };

/** The houses in the order in which the lines are planned, as one row of numbers. */
export function serviceNumbers(lots: readonly HouseLot[], before: ReadonlyMap<string, ServiceChoice>): number[] {
  const numbers: number[] = [];
  for (const { key, ring, groundM, service } of lots) {
    const { poleId, entry } = before.get(key) ?? NO_POLE;
    numbers.push(poleId, entry, groundM, service!.entries.length);
    for (const { point: [x, y, z], heading, arc, run } of service!.entries) {
      numbers.push(x, y, z + groundM, heading, arc, run.length);
      for (const [alongX, alongY, alongZ] of run) numbers.push(alongX, alongY, alongZ + groundM);
    }
    numbers.push(service!.top + groundM);
    for (const outline of [service!.walls, ring]) {
      numbers.push(outline.length);
      for (const [x, y] of outline) numbers.push(x, y);
    }
  }
  return numbers;
}

export function readServices(lots: readonly HouseLot[], { choices, lines, points, parts }: ServiceAnswer): {
  chosen: Map<string, ServiceChoice>; lines: ServiceLine[]; parts: ServicePart[]; without: string[];
} {
  const chosen = new Map<string, ServiceChoice>();
  const found: ServiceLine[] = [];
  const without: string[] = [];
  lots.forEach(({ key }, index) => {
    const [poleId, entry] = [choices[index * 2], choices[index * 2 + 1]];
    if (entry < 0) {
      without.push(key);
      return;
    }
    chosen.set(key, { poleId, entry });
  });
  let at = 0;
  for (let index = 0; index < lines.length; index += 3) {
    const [lot, kind, count] = [lines[index], lines[index + 1], lines[index + 2]];
    found.push({ key: lots[lot].key, kind: KINDS[kind], points: points.slice(at, at + count * 3) });
    at += count * 3;
  }
  const held: ServicePart[] = [];
  for (let index = 0; index < parts.length; index += PART_NUMBERS) {
    held.push({
      key: lots[parts[index]].key, kind: PART_KINDS[parts[index + 1]], pose: parts.slice(index + 2, index + PART_NUMBERS)
    });
  }
  return { chosen, lines: found, parts: held, without };
}

const nameOf = ({ key, kind }: ServiceLine, of: Map<string, number>): string => {
  const name = `${key} ${kind}`;
  const count = of.get(name) ?? 0;
  of.set(name, count + 1);
  return `${name} ${count}`;
};

/** Every line under a name of its own that it keeps from one plan to the next. */
export function namedLines(lines: readonly ServiceLine[]): Map<string, ServiceLine> {
  const counts = new Map<string, number>();
  return new Map(lines.map((line) => [nameOf(line, counts), line]));
}

/** With the lines of before wherever they did not move, so that only the others are drawn again. */
export function keepLines(before: readonly ServiceLine[], next: readonly ServiceLine[]): ServiceLine[] {
  const old = namedLines(before);
  return [...namedLines(next)].map(([name, line]) => {
    const kept = old.get(name);
    return kept !== undefined && kept.points.length === line.points.length &&
      kept.points.every((value, index) => value === line.points[index]) ? kept : line;
  });
}

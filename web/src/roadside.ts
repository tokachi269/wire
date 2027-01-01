import type { BrokenLines, RoadWearData } from "./road";
import type { RoadClass } from "./road_templates";
import type { GroundMeshData } from "./ground";

export type FenceChoice = "block" | "block_and_mesh" | "none";

export interface FenceData {
  block: GroundMeshData;
  mesh: GroundMeshData;
}

/** In the order of SignUse in web/wasm/sign_places.hpp. */
export const SIGN_USES = ["stop", "street", "main_road", "one_way", "no_entry_left", "no_entry_right", "mirror_ahead", "mirror_bend", "crosswalk", "crosswalk_beyond"] as const;
export type SignUse = (typeof SIGN_USES)[number];

/** A sign or a mirror, standing on the ground at the axis of what carries it. */
export interface SignData {
  at: [number, number, number];
  use: SignUse;
  /** Level, towards who reads it. */
  toward: [number, number];
  /** Level, away from the road. */
  outward: [number, number];
  /** Of the pole it hangs on, 0 for a post of its own. */
  poleRadiusM: number;
  /** Behind the edge of the road, not on its paving. */
  onPlot: boolean;
  /** The mouth it stands at. */
  seed: number;
  /** The way each glass of a mirror faces, as an angle. */
  glasses: number[];
}

/** Poles in a row, as triples. What an end looks towards is null where the row simply ends. */
export interface PoleRowPart {
  /** A line that only a pole can hold comes in from the side. */
  awaits: boolean;
  points: Float64Array;
  before: Float64Array | null;
  after: Float64Array | null;
}

export type RoadEdge = [road: number, side: "left" | "right"];

export type PoleRow =
  | {
      ok: true;
      parts: PoleRowPart[];
      /** The edges of the roads that it runs along. */
      along: RoadEdge[];
      /** Wires that leave the road, and posts too near another. */
      faults: number;
      /** Whether what only a pole can hold reaches it straight from another. */
      fed: boolean;
      roadClass: RoadClass;
      /** The road leads nowhere at one end. */
      blind: boolean;
      longM: number;
    }
  | { ok: false; error: string; reasonCode: string };

/** A line that ended at a mouth and now reaches a new row. */
export interface PoleRowTail {
  nodeId: string;
  from: Float64Array;
  toward: Float64Array;
  bundleIds: string[];
}

/** Where a kind of line that cannot leave another in the air runs, from a pole that has it. */
export interface PoleRowTrunk {
  points: Float64Array;
  nodeIds: string[];
  /** The first of the posts had it already. */
  carried: boolean;
}

export function signsFrom(values: Float64Array): SignData[] {
  return Array.from({ length: values.length / 13 }, (_, index) => {
    const [x, y, z, towardX, towardY, outwardX, outwardY, poleRadiusM, seed, use, onPlot, ...glasses] = values.subarray(index * 13, (index + 1) * 13);
    return { at: [x, y, z], toward: [towardX, towardY], outward: [outwardX, outwardY], poleRadiusM, seed, use: SIGN_USES[use], onPlot: onPlot === 1, glasses: glasses.filter(Number.isFinite) };
  });
}

export interface RoadsideState {
  fence: FenceChoice;
  fences: FenceData[];
  signs: SignData[];
  brokenLines: readonly BrokenLines[];
  patches: readonly RoadWearData[];
  /** The stretch of road edge a click would change. */
  stretch: Float64Array | null;
}

export function createRoadsideState(): RoadsideState {
  return { fence: "block", fences: [], signs: [], brokenLines: [], patches: [], stretch: null };
}

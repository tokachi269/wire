import type { GroundMeshData } from "./ground";

export type FenceChoice = "block" | "block_and_mesh" | "none";

export interface FenceData {
  block: GroundMeshData;
  mesh: GroundMeshData;
}

export interface RoadsideState {
  fence: FenceChoice;
  fences: FenceData[];
  /** The stretch of road edge a click would change. */
  stretch: Float64Array | null;
}

export function createRoadsideState(): RoadsideState {
  return { fence: "block", fences: [], stretch: null };
}

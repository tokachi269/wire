import type { GroundMeshData } from "./ground";

export type FenceChoice = "block" | "block_and_mesh" | "none";

export interface FenceData {
  block: GroundMeshData;
  mesh: GroundMeshData;
}

/** A stop sign, standing on the ground at the axis of what carries it. */
export interface SignData {
  at: [number, number, number];
  /** Level, towards the traffic it speaks to. */
  toward: [number, number];
  /** Level, away from the road. */
  outward: [number, number];
  /** Of the pole it hangs on, 0 for a post of its own. */
  poleRadiusM: number;
  /** The mouth it stands at. */
  seed: number;
}

export function signsFrom(values: Float64Array): SignData[] {
  return Array.from({ length: values.length / 9 }, (_, index) => {
    const [x, y, z, towardX, towardY, outwardX, outwardY, poleRadiusM, seed] = values.subarray(index * 9);
    return { at: [x, y, z], toward: [towardX, towardY], outward: [outwardX, outwardY], poleRadiusM, seed };
  });
}

export interface RoadsideState {
  fence: FenceChoice;
  fences: FenceData[];
  signs: SignData[];
  /** The stretch of road edge a click would change. */
  stretch: Float64Array | null;
}

export function createRoadsideState(): RoadsideState {
  return { fence: "block", fences: [], signs: [], stretch: null };
}

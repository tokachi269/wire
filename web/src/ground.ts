import type { MeshNumbers } from "./road";

export type GroundOperation = "raise" | "lower" | "level" | "smooth";

export interface GroundMeshData {
  vertices: MeshNumbers;
  normals: MeshNumbers;
  indices: Uint32Array;
  uv0?: MeshNumbers;
}

export interface GroundTileData {
  column: number;
  row: number;
  ground: GroundMeshData;
  walls: GroundMeshData;
  /** Pairs of points, one pair per line. */
  grid: Float64Array;
}

export interface GroundEditInput {
  kind: "raise" | "level" | "smooth";
  x: number;
  y: number;
  radiusM: number;
  heightM: number;
  strength: number;
}

export interface GroundToolState {
  operation: GroundOperation;
  radiusM: number;
  stepM: number;
  tiles: GroundTileData[];
}

export const GROUND_TILE_M = 32;
export const GROUND_TILE_CELLS = 16;

export function createGroundToolState(): GroundToolState {
  return { operation: "raise", radiusM: 12, stepM: 0.5, tiles: [] };
}

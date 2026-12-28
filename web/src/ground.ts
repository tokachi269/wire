export type GroundOperation = "raise" | "lower" | "level" | "smooth";

export interface GroundTileData {
  column: number;
  row: number;
  vertices: Float64Array;
  normals: Float64Array;
  indices: Uint32Array;
  /** The 17 x 17 grid points of the tile, row by row. */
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

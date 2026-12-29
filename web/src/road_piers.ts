import type { RoadMeshData } from "./road";

/** What holds a raised road up at one place, as Core chose it. */
export interface RoadPierData {
  segmentId: number;
  /** Of the middle of the road's underside. */
  position: [number, number, number];
  left: [number, number];
  deckWidthM: number;
  columnWidthM: number;
  material: string;
  /** From the middle towards the left. None where nothing can stand. */
  columnsM: number[];
}

const BELOW_GROUND_M = 1;
const CAP_DEPTH_M = 1.5;
const CAP_END_DEPTH_M = 0.6;
const BEAM_BELOW_M = 0.5;
const BEAM_INTO_DECK_M = 0.45;
/** Into the deck, so that no light shows between the two. */
const JOINT_M = 0.05;

export function pierFeet(pier: RoadPierData): Array<[number, number]> {
  return pier.columnsM.map((column) => [
    pier.position[0] + pier.left[0] * column,
    pier.position[1] + pier.left[1] * column
  ]);
}

/** One column carries a cap as wide as the road, two carry a beam between them. */
export function pierMesh(pier: RoadPierData, feetM: number[]): RoadMeshData {
  const half = pier.columnWidthM / 2;
  const top = pier.position[2];
  const outlines: Array<Array<[number, number]>> = pier.columnsM.map((column, index) => [
    [column - half, feetM[index] - BELOW_GROUND_M],
    [column + half, feetM[index] - BELOW_GROUND_M],
    [column + half, top],
    [column - half, top]
  ]);
  if (pier.columnsM.length === 1) {
    const end = Math.max(half, pier.deckWidthM / 2 - 0.5);
    outlines.push([
      [-half, top - CAP_DEPTH_M], [half, top - CAP_DEPTH_M],
      [end, top - CAP_END_DEPTH_M], [end, top + JOINT_M],
      [-end, top + JOINT_M], [-end, top - CAP_END_DEPTH_M]
    ]);
  } else if (pier.columnsM.length > 1) {
    const from = Math.min(...pier.columnsM) - half;
    const to = Math.max(...pier.columnsM) + half;
    outlines.push([
      [from, top - BEAM_BELOW_M], [to, top - BEAM_BELOW_M],
      [to, top + BEAM_INTO_DECK_M], [from, top + BEAM_INTO_DECK_M]
    ]);
  }

  const vertices: number[] = [];
  const normals: number[] = [];
  const uv0: number[] = [];
  const indices: number[] = [];
  const [leftX, leftY] = pier.left;
  const face = (points: Array<[number, number, number]>, normal: [number, number, number], uvs: number[][]) => {
    const first = vertices.length / 3;
    points.forEach(([across, ahead, z], index) => {
      vertices.push(
        pier.position[0] + leftX * across + leftY * ahead,
        pier.position[1] + leftY * across - leftX * ahead,
        z
      );
      normals.push(
        leftX * normal[0] + leftY * normal[1],
        leftY * normal[0] - leftX * normal[1],
        normal[2]
      );
      uv0.push(uvs[index][0], uvs[index][1]);
    });
    for (let index = 1; index + 1 < points.length; index += 1) {
      indices.push(first, first + index, first + index + 1);
    }
  };
  for (const outline of outlines) {
    const back = [...outline].reverse();
    face(outline.map(([x, z]) => [x, half, z]), [0, 1, 0], outline);
    face(back.map(([x, z]) => [x, -half, z]), [0, -1, 0], back);
    outline.forEach(([x, z], index) => {
      const [nextX, nextZ] = outline[(index + 1) % outline.length];
      const length = Math.hypot(nextX - x, nextZ - z);
      face(
        [[x, half, z], [x, -half, z], [nextX, -half, nextZ], [nextX, half, nextZ]],
        [(nextZ - z) / length, 0, (x - nextX) / length],
        [[half, 0], [-half, 0], [-half, length], [half, length]]
      );
    });
  }
  return {
    ownerSegmentId: pier.segmentId,
    material: pier.material,
    uvMapping: "along_profile",
    vertices: new Float64Array(vertices),
    indices: new Uint32Array(indices),
    normals: new Float64Array(normals),
    uv0: new Float64Array(uv0),
    materialGroups: []
  };
}

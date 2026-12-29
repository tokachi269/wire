import { describe, expect, it } from "vitest";
import { pierFeet, pierMesh, type RoadPierData } from "../src/road_piers";

const pier = (columnsM: number[]): RoadPierData => ({
  segmentId: 3, position: [10, 20, 6], left: [0, 1], deckWidthM: 10, columnWidthM: 2,
  material: "concrete", columnsM
});

describe("road piers", () => {
  it("stands each column on its own ground", () => {
    expect(pierFeet(pier([-6, 6]))).toEqual([[10, 14], [10, 26]]);
    const mesh = pierMesh(pier([-6, 6]), [0, -3]);
    const lowest = (side: number) => Math.min(...[...mesh.vertices].filter((_, index) =>
      index % 3 === 2 && Math.sign(mesh.vertices[index - 1] - 20) === side));
    expect(lowest(-1)).toBe(-1);
    expect(lowest(1)).toBe(-4);
  });

  it("faces outwards all round and draws nothing without a column", () => {
    for (const columns of [[0], [-6, 6]]) {
      const { vertices, indices, normals } = pierMesh(pier(columns), columns.map(() => 0));
      for (let at = 0; at < indices.length; at += 3) {
        const [a, b, c] = [0, 1, 2].map((corner) =>
          [0, 1, 2].map((axis) => vertices[indices[at + corner] * 3 + axis]));
        const u = b.map((value, axis) => value - a[axis]);
        const v = c.map((value, axis) => value - a[axis]);
        const across = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        const facing = across.reduce((sum, value, axis) => sum + value * normals[indices[at] * 3 + axis], 0);
        expect(facing).toBeGreaterThan(0);
      }
      // A closed body has as much facing one way as the other, and holds a volume.
      let volume = 0;
      for (let at = 0; at < indices.length; at += 3) {
        const [a, b, c] = [0, 1, 2].map((corner) =>
          [0, 1, 2].map((axis) => vertices[indices[at + corner] * 3 + axis]));
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) +
          a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
      }
      expect(volume).toBeGreaterThan(20);
    }
    expect(pierMesh(pier([]), []).indices.length).toBe(0);
  });
});

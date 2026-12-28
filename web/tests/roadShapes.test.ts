import { promises as fs } from "node:fs";
import { fileURLToPath } from "node:url";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { beforeAll, describe, expect, it } from "vitest";
import { WireBridge } from "../src/bridge/wire";
import type { RoadMeshData } from "../src/road";
import { readRoadShapes } from "../src/render/roadShapes";
import { seedRoadSections } from "../src/road_templates";
import type { RoadRunShapeInput, RoadSectionInput } from "../src/road_templates";

let shapes: RoadRunShapeInput[] = [];

beforeAll(async () => {
  const bytes = await fs.readFile(fileURLToPath(new URL("../src/assets/road/road_shapes.glb", import.meta.url)));
  shapes = readRoadShapes((await new GLTFLoader().parseAsync(
    bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), ""
  )).scene);
});

function curbProfiles(): string[] {
  const profiles = new Set<string>();
  let id = 0;
  seedRoadSections((section: RoadSectionInput) => {
    for (const { profile } of section.boundaries) {
      if (!profile.some((point) => point.faceStyle === "curb")) continue;
      const left = profile[0].heightM > profile[profile.length - 1].heightM
        ? profile
        : [...profile].reverse().map((point) => ({ ...point, lateralM: -point.lateralM }));
      profiles.add(left.map((point) =>
        `${(point.lateralM - left[0].lateralM).toFixed(4)},${(point.heightM - left[0].heightM).toFixed(4)}`).join(" "));
    }
    id += 1;
    return { ok: true, error: "", roadLayoutTemplateId: id };
  });
  return [...profiles];
}

describe("road shapes", () => {
  it("holds one for every kerb the presets use, at its exact size", () => {
    const made = shapes.map(({ contour }) => contour.map((point) =>
      `${(point.lateralM - contour[0].lateralM).toFixed(4)},${(point.heightM - contour[0].heightM).toFixed(4)}`).join(" "));
    for (const profile of curbProfiles()) expect(made).toContain(profile);
  });

  it("starts and ends on the outer lines of its contour, with outward faces", () => {
    for (const shape of shapes) {
      const first = shape.contour[0];
      const last = shape.contour[shape.contour.length - 1];
      const at = (index: number) => shape.vertices.slice(index * 3, index * 3 + 3);
      const count = shape.vertices.length / 3;
      const touches = (point: { lateralM: number; heightM: number }, x: number) =>
        Array.from({ length: count }, (_, index) => at(index)).some(([vx, vy, vz]) =>
          Math.abs(vx - x) < 1e-5 && Math.abs(vy - point.lateralM) < 1e-5 && Math.abs(vz - point.heightM) < 1e-5);
      for (const point of [first, last]) {
        for (const x of [0, shape.lengthM]) expect(touches(point, x), `${shape.name} ${x}`).toBe(true);
      }
      for (let index = 0; index < shape.indices.length; index += 3) {
        const [a, b, c] = [0, 1, 2].map((corner) => at(shape.indices[index + corner]));
        const facing = shape.normals.slice(shape.indices[index] * 3, shape.indices[index] * 3 + 3);
        const [u, v] = [b.map((value, axis) => value - a[axis]), c.map((value, axis) => value - a[axis])];
        const cross = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        expect(cross[0] * facing[0] + cross[1] * facing[1] + cross[2] * facing[2]).toBeGreaterThan(0);
      }
    }
  });

  it("replaces the swept kerb of roads, corners and junctions and keeps its outer lines", async () => {
    const bridge = await WireBridge.create();
    const sections: Array<{ id: number; divided: boolean }> = [];
    seedRoadSections((section) => {
      const added = bridge.roadAddRoadLayoutTemplate(section);
      sections.push({
        id: added.roadLayoutTemplateId ?? 0,
        divided: section.boundaries.some(({ role }) => role === "median_edge")
      });
      return added;
    });
    const add = (row: number, section: number, x0: number, y0: number, x1: number, y1: number, startNodeId = 0) => {
      const added = bridge.roadAddSegment({
        kind: "line", startX: x0, startY: row + y0, endX: x1, endY: row + y1,
        handleAX: x0, handleAY: row + y0, handleBX: x1, handleBY: row + y1,
        startNodeId, startSegmentId: 0, startSegmentDistanceM: 0,
        connectToFirstNode: false, roadLayoutTemplateId: section
      });
      expect(added.ok, added.error).toBe(true);
      return added.endNodeId ?? 0;
    };
    sections.forEach(({ id: section, divided }, index) => {
      const row = index * 300;
      const junction = add(row, section, 0, 0, 80, 0);
      add(row, section, 80, 0, 160, 0, junction);
      const corner = add(row, section, 80, 0, 80, 80, junction);
      if (!divided) add(row, section, 80, 80, 150, 110, corner);
    });
    const kerbs = () => bridge.roadScene().surfaceMeshes.filter((mesh) => mesh.material === "curb");
    const swept = kerbs();
    expect(bridge.setRoadShapes(shapes).ok).toBe(true);
    const laid = kerbs();
    expect(laid).toHaveLength(swept.length);
    const bounds = ({ vertices }: RoadMeshData) => [0, 1, 2].flatMap((axis) => {
      const values = vertices.filter((_, index) => index % 3 === axis);
      return [Math.min(...values), Math.max(...values)];
    });
    laid.forEach((mesh, index) => {
      expect(mesh.indices.length, `mesh ${index}`).toBeGreaterThan(swept[index].indices.length);
      bounds(mesh).forEach((value, side) => expect(Math.abs(value - bounds(swept[index])[side])).toBeLessThan(0.02));
    });
    bridge.dispose();
  });
});

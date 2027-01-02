import { promises as fs } from "node:fs";
import { fileURLToPath } from "node:url";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { beforeAll, describe, expect, it } from "vitest";
import { ViewerActionContext } from "../src/actions/context";
import { RoadActions } from "../src/actions/road_actions";
import { WireBridge } from "../src/bridge/wire";
import type { RoadMeshData } from "../src/road";
import { readRoadShapes } from "../src/render/roadShapes";
import { ROAD_TEMPLATE_PRESETS, seedRoadSections } from "../src/road_templates";
import type { RoadRunShapeInput, RoadSectionInput } from "../src/road_templates";
import { ViewerStore } from "../src/store/viewer";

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

  it("turns its rounded edges smoothly", () => {
    for (const shape of shapes) {
      const facing = new Map<string, number[]>();
      for (let index = 0; index < shape.vertices.length; index += 3) {
        const place = shape.vertices.slice(index, index + 3).map((value) => value.toFixed(4)).join();
        const normal = shape.normals.slice(index, index + 3);
        const met = facing.get(place) ?? normal;
        facing.set(place, met);
        expect(met[0] * normal[0] + met[1] * normal[1] + met[2] * normal[2], `${shape.name} ${place}`).toBeGreaterThan(0.99);
      }
    }
  });

  it("replaces the swept kerb of roads, corners and junctions and keeps its outer lines", async () => {
    const bridge = await WireBridge.create();
    const sections: Array<{ id: number; divided: boolean; kerbed: boolean }> = [];
    seedRoadSections((section) => {
      const added = bridge.roadAddRoadLayoutTemplate(section);
      sections.push({
        id: added.roadLayoutTemplateId ?? 0,
        divided: section.boundaries.some(({ role }) => role === "median_edge"),
        kerbed: section.boundaries.some(({ role }) => role === "curb")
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
    sections.filter(({ kerbed }) => kerbed).forEach(({ id: section, divided }, index) => {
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
    // What closes the end of a gutter stands upright and stays as it is.
    const closesEnd = ({ vertices, indices }: RoadMeshData) => {
      let seenFromAboveM2 = 0;
      for (let at = 0; at < indices.length; at += 3) {
        const [a, b, c] = [0, 1, 2].map((corner) => vertices.slice(indices[at + corner] * 3, indices[at + corner] * 3 + 2));
        seenFromAboveM2 += Math.abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2;
      }
      return seenFromAboveM2 < 1e-5;
    };
    expect(swept.filter(closesEnd).length).toBeLessThan(swept.length / 4);
    laid.forEach((mesh, index) => {
      if (!closesEnd(swept[index])) expect(mesh.indices.length, `mesh ${index}`).toBeGreaterThan(swept[index].indices.length);
      bounds(mesh).forEach((value, side) => expect(Math.abs(value - bounds(swept[index])[side])).toBeLessThan(0.02));
    });
    bridge.dispose();
  });
});

describe("junction mouths", () => {
  it.each(ROAD_TEMPLATE_PRESETS.map((preset) => [preset.key, preset.section] as const))(
    "%s meets the junction without a gap, whatever stands highest", async (_key, section) => {
      const bridge = await WireBridge.create();
      // A motorway and a ramp make no junction of their own class.
      const id = bridge.roadAddRoadLayoutTemplate({ ...section, roadClass: "arterial" }).roadLayoutTemplateId!;
      const add = (x0: number, y0: number, x1: number, y1: number, startNodeId = 0) => {
        const added = bridge.roadAddSegment({
          kind: "line", startX: x0, startY: y0, endX: x1, endY: y1,
          handleAX: x0, handleAY: y0, handleBX: x1, handleBY: y1,
          startNodeId, startSegmentId: 0, startSegmentDistanceM: 0,
          connectToFirstNode: false, roadLayoutTemplateId: id
        });
        expect(added.ok, added.error).toBe(true);
        return added.endNodeId ?? 0;
      };
      const node = add(-80, 0, 0, 0);
      add(0, 0, 80, 0, node);
      add(0, 0, 0, 80, node);
      const edges = new Map<string, { faces: number; at: number[][] }>();
      for (const mesh of bridge.roadScene().surfaceMeshes) {
        const place = (corner: number) => Array.from(mesh.vertices.slice(mesh.indices[corner] * 3, mesh.indices[corner] * 3 + 3));
        for (let corner = 0; corner < mesh.indices.length; corner += 1) {
          const at = [place(corner), place(corner % 3 === 2 ? corner - 2 : corner + 1)];
          const names = at.map((point) => point.map((value) => Math.round(value * 1e4)).join());
          if (names[0] === names[1]) continue;
          const name = names.sort().join("|");
          edges.set(name, { faces: (edges.get(name)?.faces ?? 0) + 1, at });
        }
      }
      // Across the carriageway of the two arms in line, clear of any island end.
      const halfM = section.strips.reduce((sum, strip) =>
        sum + (strip.function === "carriageway" ? strip.widthM : 0), 0) / 2 - 0.6;
      const open = [...edges.values()].filter(({ faces, at: [a, b] }) =>
        faces === 1 && Math.abs(a[0] - b[0]) < 1e-3 && Math.abs(a[0]) > 3 && Math.abs(a[0]) < 14.5 &&
        Math.abs(a[1] + b[1]) / 2 < halfM && Math.abs(a[1] - b[1]) > 0.01);
      // An edge may meet several shorter ones that lie on it.
      const single = [...edges.values()].filter(({ faces }) => faces === 1);
      const lies = (point: number[], [a, b]: number[][]) => {
        const along = b.map((value, axis) => value - a[axis]);
        const t = along.reduce((sum, value, axis) => sum + value * (point[axis] - a[axis]), 0) /
          along.reduce((sum, value) => sum + value * value, 0);
        return t > -1e-5 && t < 1 + 1e-5 && Math.hypot(...point.map((value, axis) => value - a[axis] - along[axis] * t)) < 1e-4;
      };
      const gaps = open.filter((edge) => [0.05, 0.2, 0.35, 0.5, 0.65, 0.8, 0.95].some((t) => {
        const point = edge.at[0].map((value, axis) => value + (edge.at[1][axis] - value) * t);
        return !single.some((other) => other !== edge && lies(point, other.at));
      }));
      expect(gaps.map(({ at }) => at)).toEqual([]);
      bridge.dispose();
    });
});

describe("ramps", () => {
  it.each([1, -1])("leave a motorway on side %i and give it back whole", async (side) => {
    const bridge = await WireBridge.create();
    const sectionOf = (key: string) => bridge.roadAddRoadLayoutTemplate(
      ROAD_TEMPLATE_PRESETS.find((preset) => preset.key === key)!.section).roadLayoutTemplateId!;
    const [motorway, ramp] = [sectionOf("motorway-two-lane"), sectionOf("ramp")];
    const draw = (section: number, x1: number, y1: number, x0: number, startSegmentId = 0) => {
      const added = bridge.roadAddSegment({
        kind: "line", startX: x0, startY: 0, endX: x1, endY: y1,
        handleAX: 0, handleAY: 0, handleBX: 0, handleBY: 0,
        startNodeId: 0, startSegmentId, startSegmentDistanceM: startSegmentId === 0 ? 0 : 200,
        connectToFirstNode: false, roadLayoutTemplateId: section
      });
      expect(added.ok, added.error).toBe(true);
      return added.segmentId!;
    };
    const crosswalks = () => bridge.roadScene().markingMeshes.filter((mesh) => mesh.material === "road_marking_crosswalk").length;
    const through = draw(motorway, 200, 0, -200);
    const joined = draw(ramp, 200, side * 45, 0, through);
    expect(crosswalks()).toBeGreaterThan(0);
    expect(bridge.roadDeleteSegment(joined).ok).toBe(true);
    expect(crosswalks()).toBe(0);
    bridge.dispose();
  });
});

describe("driveway", () => {
  it("lowers the modelled kerb with a ramp each side, keeps its rounding, and comes back up", async () => {
    const bridge = await WireBridge.create();
    const ctx = new ViewerActionContext(bridge, new ViewerStore());
    const road = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    ctx.store.update((current) => ({
      ...current,
      road: { ...current.road, selectedRoadLayoutTemplateId: seeded.ok ? seeded.sections.initialId : 0 }
    }));
    expect(bridge.setRoadShapes(shapes).ok).toBe(true);
    road.addViewportPoint([0, 0, 0]);
    road.addViewportPoint([60, 0, 0]);
    road.cancelSession();
    const kerb = () => bridge.roadScene().surfaceMeshes.find((mesh) => mesh.material === "curb")!;
    // Of the kerb on one side, the highest point near a place along the road.
    const top = (x: number, side: number, mesh = kerb()) => {
      let high = -1;
      for (let at = 0; at < mesh.vertices.length; at += 3) {
        const [vx, vy, vz] = mesh.vertices.slice(at, at + 3);
        if (Math.abs(vx - x) < 0.31 && vy * side > 0) high = Math.max(high, vz);
      }
      return high;
    };
    const before = kerb();
    road.setOperation("opening");
    road.previewViewportPoint([30, -6, 0]);
    const stretch = ctx.readSnapshot().roadside.stretch!;
    expect([stretch[0], stretch[stretch.length - 3]].map((x) => Math.round(x * 1000) / 1000)).toEqual([28, 32]);
    road.addViewportPoint([30, -6, 0]);
    expect(top(24, -1)).toBeCloseTo(top(24, -1, before), 5);
    // The blocks of the low part begin where it does.
    const low = stretch[0];
    expect(top(24, -1) - top(low, -1)).toBeCloseTo(0.1, 2);
    expect(top(30, 1)).toBeCloseTo(top(30, 1, before), 5);
    // Vertices of the rounding stay the same distances apart where the face is low.
    const arc = (x: number, mesh: RoadMeshData) => {
      const heights = new Set<number>();
      for (let at = 0; at < mesh.vertices.length; at += 3) {
        const [vx, vy, vz] = mesh.vertices.slice(at, at + 3);
        if (Math.abs(vx - x) < 0.01 && vy < 0) heights.add(Math.round(vz * 1e4) / 1e4);
      }
      const high = Math.max(...heights);
      return [...heights].map((z) => Math.round((high - z) * 1e3) / 1e3).filter((drop) => drop < 0.015).sort();
    };
    // A block cut short adds more on its flat faces.
    expect(arc(low, kerb())).toEqual(expect.arrayContaining(arc(30, before)));
    road.addViewportPoint([31, -6, 0]);
    expect(kerb()).toEqual(before);
    bridge.dispose();
  });
});

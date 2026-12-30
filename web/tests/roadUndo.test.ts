import { readFile } from "node:fs/promises";
import path from "node:path";
import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { ViewerActionContext } from "../src/actions/context";
import { RoadActions } from "../src/actions/road_actions";
import { WireBridge } from "../src/bridge/wire";
import { DRIVEWAY, ROAD_TEMPLATE_PRESETS, seedRoadSections } from "../src/road_templates";
import type { RoadSnapInfo } from "../src/road";
import { ViewerStore } from "../src/store/viewer";

type Place = [number, number];
interface Lines {
  segments: Array<{ id: number; nodes: [number, number] }>;
  edges: Array<{ segment: number; side: "left" | "right"; points: Array<[number, number, number]> }>;
  corners: Array<{ from: [number, "start" | "end", "left" | "right"]; to: [number, "start" | "end", "left" | "right"] }>;
}

describe("the last edit of the roads", () => {
  let bridge: WireBridge;
  let ctx: ViewerActionContext;
  let roads: RoadActions;

  beforeEach(async () => {
    bridge = await WireBridge.create({ wasmBinary: await readFile(path.resolve("src/wasm-generated/wire_web_core.wasm")) });
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    roads = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    if (!seeded.ok) throw new Error(seeded.error);
    ctx.store.update((current) => ({
      ...current, road: { ...current.road, selectedRoadLayoutTemplateId: seeded.sections.initialId, scene: bridge.roadScene() }
    }));
    roads.selectRoadPreset("local-street");
  });
  afterEach(() => bridge.dispose());

  const draw = (from: Place, to: Place) => {
    const at = ([x, y]: Place): RoadSnapInfo | undefined => {
      const node = bridge.roadScene().nodes.find((item) => Math.hypot(item.x - x, item.y - y) < 1);
      return node && { kind: "road", nodeId: node.id, segmentId: 0, segmentDistanceM: 0 };
    };
    expect(roads.addViewportPoint([...from, 0], at(from)).kind).toBe("anchor-accepted");
    expect(roads.addViewportPoint([...to, 0], at(to)).kind).toBe("commit-succeeded");
    roads.cancelSession();
  };
  const lines = () => JSON.parse(bridge.blockLines()) as Lines;
  const middle = () => {
    const { points } = lines().edges[0];
    return points[Math.floor(points.length / 2)];
  };

  const edits: Array<[string, () => void]> = [
    ["drawn into another", () => draw([40, -1], [40, 50])],
    ["drawn across another", () => draw([40, -50], [40, 50])],
    ["moved", () => expect(bridge.roadMoveNode(lines().segments[0].nodes[1], 90, 12).ok).toBe(true)],
    ["removed", () => expect(bridge.roadDeleteSegment(lines().segments[0].id).ok).toBe(true)],
    ["given a driveway", () => expect(bridge.toggleEdgeOpening(middle()[0], middle()[1], DRIVEWAY).ok).toBe(true)],
    ["given a fence", () => expect(bridge.setFence(middle()[0], middle()[1], "block").ok).toBe(true)]
  ];

  it.each(edits)("is taken back whole: a road %s", (_name, edit) => {
    draw([0, 0], [90, 0]);
    const before = bridge.roadSaveState();
    edit();
    expect(bridge.roadSaveState()).not.toBe(before);
    roads.undoCommitted();
    expect(bridge.roadSaveState()).toBe(before);
  });

  it("goes back one at a time, and then does nothing", () => {
    const states = [bridge.roadSaveState()];
    draw([0, 0], [90, 0]);
    for (const [, edit] of [4, 5, 0, 3].map((index) => edits[index])) {
      states.push(bridge.roadSaveState());
      edit();
    }
    for (const state of states.reverse()) {
      roads.undoCommitted();
      expect(bridge.roadSaveState()).toBe(state);
    }
    roads.undoCommitted();
    expect(bridge.roadSaveState()).toBe(states.at(-1));
    expect(ctx.readSnapshot().lastCommitFailure).toBeNull();
  });

  it("is not one that was refused", () => {
    draw([0, 0], [90, 0]);
    expect(bridge.roadMoveNode(99999, 0, 0).ok).toBe(false);
    roads.undoCommitted();
    expect(lines().segments).toHaveLength(0);
  });

  it("leaves what was loaded", () => {
    draw([0, 0], [90, 0]);
    const saved = bridge.roadSaveState();
    expect(bridge.roadLoadState(saved).ok).toBe(true);
    roads.undoCommitted();
    expect(bridge.roadSaveState()).toBe(saved);
  });

  it("leaves the driveways that houses have made since", () => {
    draw([0, 0], [90, 0]);
    const segment = lines().segments[0].id;
    draw([0, 40], [90, 40]);
    expect(bridge.setHouseOpenings([[segment, "left", 20, 24]], DRIVEWAY)).toMatchObject({ ok: true, leftOut: 0 });
    roads.undoCommitted();
    const heights = lines().edges.find(({ side }) => side === "left")!.points.map(([, , z]) => z);
    expect(lines().segments).toHaveLength(1);
    expect(Math.max(...heights) - Math.min(...heights)).toBeCloseTo(DRIVEWAY.edgeStepM, 3);
  });

  it("chooses another section where the chosen one is gone", () => {
    draw([0, 0], [90, 0]);
    const added = ROAD_TEMPLATE_PRESETS.find(({ key }) => key === "local-street")!.section;
    const made = bridge.roadAddRoadLayoutTemplate({ ...added, roadClass: "collector" });
    ctx.store.update((current) => ({
      ...current, road: { ...current.road, scene: bridge.roadScene(), selectedRoadLayoutTemplateId: made.roadLayoutTemplateId! }
    }));
    roads.undoCommitted();
    const { selectedRoadLayoutTemplateId, scene } = ctx.readSnapshot().road;
    expect(scene.roadLayoutTemplates.map(({ id }) => id)).toContain(selectedRoadLayoutTemplateId);
  });

  describe("where one road goes on as another", () => {
    /** Walks round as the houses do, with the plot on the left. */
    const round = () => {
      const { segments, edges, corners } = lines();
      const next = new Map(corners.map(({ from, to }) => [to.join(), from]));
      const degree = new Map<number, number>();
      for (const { nodes } of segments) for (const node of nodes) degree.set(node, (degree.get(node) ?? 0) + 1);
      const left = new Set(edges.map(({ segment, side }) => `${segment},${side}`));
      let rings = 0;
      while (left.size > 0) {
        const start = [...left][0];
        let here = start;
        do {
          expect(left.delete(here)).toBe(true);
          const [id, side] = here.split(",") as [string, "left" | "right"];
          const role = side === "left" ? "end" : "start";
          const on = next.get(`${id},${role},${side}`);
          const node = segments.find((segment) => segment.id === Number(id))!.nodes[role === "end" ? 1 : 0];
          expect(on !== undefined || degree.get(node) === 1, `road ${id} goes on at its ${role}`).toBe(true);
          here = on === undefined ? `${id},${side === "left" ? "right" : "left"}` : `${on[0]},${on[2]}`;
        } while (here !== start);
        rings += 1;
      }
      return rings;
    };

    it.each([
      ["gone on with", () => draw([90, 0], [150, 0]), 1],
      ["gone on with from its start", () => draw([0, 0], [-60, 0]), 1],
      ["turned", () => draw([90, 0], [90, 60]), 1],
      ["left of a side road", () => {
        draw([40, -1], [40, 50]);
        bridge.roadDeleteSegment(lines().segments.at(-1)!.id);
      }, 1],
      ["closed to a block", () => {
        draw([90, 0], [90, 60]);
        draw([90, 60], [45, 60]);
        draw([45, 60], [0, 60]);
        draw([0, 60], [0, 0]);
      }, 2]
    ] as Array<[string, () => void, number]>)("the edge goes on: %s", (_name, edit, rings) => {
      draw([0, 0], [90, 0]);
      edit();
      expect(round()).toBe(rings);
    });
  });
});

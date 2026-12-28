import { beforeEach, describe, expect, it } from "vitest";
import { GroundActions } from "../src/actions/ground_actions";
import { RoadActions } from "../src/actions/road_actions";
import { ViewerActionContext } from "../src/actions/context";
import { WireBridge } from "../src/bridge/wire";
import { seedRoadSections } from "../src/road_templates";
import type { FenceData } from "../src/roadside";
import { ViewerStore } from "../src/store/viewer";

function extent(fence: FenceData): { low: number[]; high: number[] } {
  const low = [Infinity, Infinity, Infinity];
  const high = [-Infinity, -Infinity, -Infinity];
  fence.block.vertices.forEach((value, index) => {
    low[index % 3] = Math.min(low[index % 3], value);
    high[index % 3] = Math.max(high[index % 3], value);
  });
  return { low, high };
}

describe("roadside fences", () => {
  let bridge: WireBridge;
  let ctx: ViewerActionContext;
  let road: RoadActions;
  const fences = () => ctx.readSnapshot().roadside.fences;

  beforeEach(async () => {
    bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    road = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    ctx.store.update((current) => ({
      ...current,
      road: { ...current.road, selectedRoadLayoutTemplateId: seeded.ok ? seeded.sections.initialId : 0 }
    }));
    road.addViewportPoint([0, 0, 0]);
    road.addViewportPoint([60, 0, 0]);
    road.cancelSession();
    road.setOperation("fence");
  });

  it("follows the road it stands beside", () => {
    road.previewViewportPoint([30, -6, 0]);
    const stretch = ctx.readSnapshot().roadside.stretch!;
    expect([stretch[0], stretch[stretch.length - 3]]).toEqual([0, 60]);
    road.addViewportPoint([30, -6, 0]);
    road.addViewportPoint([30, 6, 0]);
    expect(fences()).toHaveLength(2);
    const before = extent(fences()[0]);
    expect(before.high[1]).toBeLessThan(0);
    expect(before.high[0]).toBeCloseTo(60);

    const end = bridge.roadScene().nodes.find((node) => node.x > 59)!;
    expect(bridge.roadMoveNode(end.id, 60, 40).ok).toBe(true);
    expect(extent(bridge.fences()[0]).high[1]).toBeGreaterThan(20);
  });

  it("opens where another road comes in and closes round the corner", () => {
    road.addViewportPoint([30, -6, 0]);
    road.addViewportPoint([30, 6, 0]);
    const untouched = fences()[1];
    road.setOperation("draw");
    const segment = bridge.roadScene().editableSegments[0];
    road.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: segment.id, segmentDistanceM: 30
    });
    road.addViewportPoint([30, -50, 0]);
    road.cancelSession();
    // Two on the side of the mouth, two and the straight between them opposite.
    expect(fences()).toHaveLength(5);
    expect(fences()).not.toContain(untouched);
    road.setOperation("fence");
    const kept = fences();
    road.addViewportPoint([25, -30, 0]);
    expect(fences()).toHaveLength(7);
    expect(fences().filter((fence) => kept.includes(fence))).toHaveLength(5);
  });

  it("stands on the wall that holds a cut", () => {
    const ground = new GroundActions(ctx);
    ground.setBrush({ radiusM: 200, stepM: 6 });
    ground.beginStroke([30, 0, 0]);
    expect(bridge.groundHeightAt(30, 0)).toBeGreaterThan(5);
    road.addViewportPoint([30, -6, 0]);
    const { low, high } = extent(fences()[0]);
    expect(high[2]).toBeGreaterThan(6.5);
    expect(low[2]).toBeLessThan(0);
  });

  it("is saved with the roads and goes when they do", () => {
    const bare = bridge.roadSaveState();
    road.addViewportPoint([30, -6, 0]);
    const text = bridge.roadSaveState();
    road.setFenceChoice("none");
    road.addViewportPoint([30, -6, 0]);
    expect(fences()).toHaveLength(0);
    expect(bridge.roadLoadState(text).ok).toBe(true);
    expect(bridge.fences()).toHaveLength(1);
    expect(bridge.roadSaveState()).toBe(text);
    expect(bridge.roadLoadState(text.slice(0, -5)).ok).toBe(false);
    expect(bridge.roadSaveState()).toBe(text);
    expect(bridge.roadDeleteSegment(bridge.roadScene().editableSegments[0].id).ok).toBe(true);
    expect(bridge.fences()).toHaveLength(0);
    expect(bridge.roadLoadState(bare.slice(0, bare.indexOf("\nroadside ") + 1)).ok).toBe(true);
  });
});

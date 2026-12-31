import { beforeEach, describe, expect, it } from "vitest";
import * as THREE from "three";
import { ViewerActionContext } from "../src/actions/context";
import { RoadActions } from "../src/actions/road_actions";
import { WireBridge } from "../src/bridge/wire";
import { conditionOf } from "../src/road";
import { ROAD_TEMPLATE_PRESETS } from "../src/road_templates";
import { keepAs } from "../src/render/scene";
import { ViewerStore } from "../src/store/viewer";

describe("the age and dirt of a road", () => {
  let ctx: ViewerActionContext;
  let roads: RoadActions;
  let segmentId: number;
  const now = () => conditionOf(ctx.readSnapshot().road.scene, segmentId);

  beforeEach(async () => {
    const bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    const { section } = ROAD_TEMPLATE_PRESETS.find(({ key }) => key === "local-street")!;
    const { roadLayoutTemplateId } = bridge.roadAddRoadLayoutTemplate(section);
    ctx.store.update((current) => ({
      ...current, road: { ...current.road, selectedRoadLayoutTemplateId: roadLayoutTemplateId! }
    }));
    roads = new RoadActions(ctx);
    roads.addViewportPoint([0, 0, 0]);
    roads.addViewportPoint([80, 0, 0]);
    roads.cancelSession();
    segmentId = ctx.readSnapshot().road.scene.editableSegments[0].id;
    ctx.store.update((current) => ({
      ...current, road: { ...current.road, operation: "edit", selectedEditSegmentId: segmentId }
    }));
  });

  it("is left to the place until it is given, one value at a time", () => {
    expect(now()).toEqual({ laidYears: null, dirt: null });
    roads.setCondition({ laidYears: 30 });
    roads.setCondition({ dirt: 0.8 });
    expect(now()).toMatchObject({ laidYears: 30, dirt: 0.8 });
    roads.setCondition({ laidYears: null });
    expect(now()).toMatchObject({ laidYears: null, dirt: 0.8 });
  });

  it("refuses what is out of range and keeps what was there", () => {
    roads.setCondition({ dirt: 0.5 });
    roads.setCondition({ dirt: 2 });
    expect(now()).toMatchObject({ laidYears: null, dirt: 0.5 });
  });

  it("is taken back by an undo", () => {
    roads.setCondition({ laidYears: 12 });
    roads.undoCommitted();
    expect(now()).toEqual({ laidYears: null, dirt: null });
  });

  it("tells the surface, and tells it nothing when left to the place", () => {
    const shape = new THREE.PlaneGeometry();
    keepAs(shape, { laidYears: 9, dirt: null });
    const kept = shape.getAttribute("kept");
    expect([kept.count, kept.getX(3), kept.getY(3)]).toEqual([4, 10, 0]);
    keepAs(shape, { laidYears: 9, dirt: null });
    expect(shape.getAttribute("kept")).toBe(kept);
    keepAs(shape, undefined);
    expect(shape.getAttribute("kept")).toBeUndefined();
  });
});

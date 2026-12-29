import { beforeEach, describe, expect, it } from "vitest";
import { GroundActions } from "../src/actions/ground_actions";
import { RoadActions } from "../src/actions/road_actions";
import type { RoadCarrier } from "../src/road_structures";
import { seedRoadSections } from "../src/road_templates";
import { ViewerActionContext } from "../src/actions/context";
import { WireBridge } from "../src/bridge/wire";
import { bareGroundPatches, makeGroundGridGeometry } from "../src/render/scene";
import { ViewerStore } from "../src/store/viewer";

describe("ground tool", () => {
  let bridge: WireBridge;
  let ctx: ViewerActionContext;
  let ground: GroundActions;

  beforeEach(async () => {
    bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    ground = new GroundActions(ctx);
  });

  it("undoes a whole stroke at once", () => {
    ground.setBrush({ radiusM: 10, stepM: 2 });
    ground.beginStroke([0, 0, 0]);
    ground.continueStroke([1, 0, 0]);
    expect(bridge.groundHeightAt(0, 0)).toBe(2);
    ground.continueStroke([5, 0, 0]);
    ground.endStroke();
    expect(bridge.groundHeightAt(5, 0)).toBeGreaterThan(2);
    ground.undo();
    expect(bridge.groundHeightAt(0, 0)).toBeNull();
    expect(ctx.readSnapshot().ground.tiles).toEqual([]);
  });

  it("levels to the ground the stroke started on", () => {
    ground.setBrush({ radiusM: 20, stepM: 4 });
    ground.beginStroke([0, 0, 0]);
    ground.endStroke();
    ground.setBrush({ radiusM: 6 });
    ground.setOperation("level");
    ground.beginStroke([16, 0, 1]);
    for (let pass = 0; pass < 8; pass += 1) {
      ground.endStroke();
      ground.beginStroke([16, 0, 1]);
    }
    expect(bridge.groundHeightAt(16, 0)).toBeCloseTo(1, 1);
    expect(bridge.groundHeightAt(0, 0)).toBe(4);
  });

  it("hands back the same object for a tile no edit reached", () => {
    ground.setBrush({ radiusM: 120 });
    ground.beginStroke([0, 0, 0]);
    const before = ctx.readSnapshot().ground.tiles;
    ground.setBrush({ radiusM: 4 });
    ground.beginStroke([16, 16, 0]);
    const after = ctx.readSnapshot().ground.tiles;
    expect(after).toHaveLength(before.length);
    expect(after.filter((tile) => !before.includes(tile))).toHaveLength(1);
  });

  it("keeps the ground through a save", () => {
    ground.beginStroke([3, 4, 0]);
    const text = bridge.groundSaveState();
    ground.clear();
    expect(bridge.groundHeightAt(3, 4)).toBeNull();
    expect(bridge.groundLoadState(text).ok).toBe(true);
    expect(bridge.groundSaveState()).toBe(text);
    expect(bridge.groundLoadState("broken").ok).toBe(false);
    expect(bridge.groundSaveState()).toBe(text);
  });

  it("puts a drawn road on the ground and moves it only when asked", () => {
    const road = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    ctx.store.update((current) => ({
      ...current,
      road: { ...current.road, selectedRoadLayoutTemplateId: seeded.ok ? seeded.sections.initialId : 0 }
    }));
    const heights = () => bridge.roadScene().nodes.map((node) => node.z);
    ground.setBrush({ radiusM: 60, stepM: 3 });
    ground.beginStroke([0, 0, 0]);
    road.addViewportPoint([0, 0, 3]);
    road.addViewportPoint([100, 0, 0]);
    road.cancelSession();
    expect(heights()).toEqual([3, 0]);
    ground.beginStroke([0, 0, 3]);
    expect(heights()).toEqual([3, 0]);
    const raised = ctx.readSnapshot().ground.tiles;
    road.fitToGround();
    const fitted = ctx.readSnapshot().ground.tiles;
    expect(fitted.some((tile, index) => tile !== raised[index])).toBe(true);
    expect(fitted.some((tile, index) => tile === raised[index])).toBe(true);
    expect(bridge.groundTiles()).toBe(fitted);
    expect(heights()).toEqual([6, 0]);

    ctx.store.update((current) => ({ ...current, drawPlaneZ: 8 }));
    road.addViewportPoint([0, 200, 8]);
    road.addViewportPoint([100, 200, 8]);
    ground.setBrush({ radiusM: 300 });
    ground.beginStroke([0, 200, 0]);
    road.fitToGround();
    expect(heights().slice(2)).toEqual([8, 8]);
  });

  it("lifts a road onto a bridge and brings it down again", () => {
    const road = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    ctx.store.update((current) => ({
      ...current,
      road: { ...current.road, selectedRoadLayoutTemplateId: seeded.ok ? seeded.sections.initialId : 0 }
    }));
    const drawn = () => bridge.roadScene().editableSegments.map((segment) => segment.carrier);
    const concrete = () => bridge.roadScene().surfaceMeshes.filter((mesh) => mesh.material === "concrete");
    const change = (segmentId: number, carrier: RoadCarrier) => {
      road.setOperation("edit");
      road.addViewportPoint([0, 0, 0], { kind: "road", nodeId: 0, segmentId, segmentDistanceM: 0 });
      road.selectCarrier(carrier);
      expect(ctx.readSnapshot().lastCommitFailure).toBeNull();
    };
    road.selectCarrier("elevated");
    expect(ctx.readSnapshot().drawPlaneZ).toBe(7);
    road.addViewportPoint([0, 0, 7]);
    road.addViewportPoint([100, 0, 7]);
    road.cancelSession();
    expect(drawn()).toEqual(["elevated"]);
    expect(concrete().length).toBeGreaterThan(0);
    expect(Math.min(...concrete().flatMap((mesh) => [...mesh.vertices].filter((_, index) => index % 3 === 2))))
      .toBeCloseTo(5.8, 1);
    road.selectCarrier("ground");
    expect(ctx.readSnapshot().drawPlaneZ).toBe(0);
    road.addViewportPoint([0, 60, 0]);
    road.addViewportPoint([100, 60, 0]);
    road.cancelSession();
    expect(drawn()).toEqual(["elevated", "ground"]);
    const piers = bridge.roadScene().piers;
    expect(piers.map((pier) => [pier.material, pier.columnsM])).toEqual(piers.map(() => ["concrete", [0]]));
    expect(piers.length).toBe(3);
    expect(piers[0].position[2]).toBeCloseTo(5.8, 1);
    expect(bridge.roadScene().lowPlaces).toEqual([]);

    const [first, second] = bridge.roadScene().editableSegments.map((segment) => segment.id);
    change(second, "elevated");
    change(first, "tunnel");
    change(first, "cutting");
    expect(ctx.readSnapshot().drawPlaneZ).toBe(0);
    expect(drawn()).toEqual(["cutting", "elevated"]);
    const text = bridge.roadSaveState();
    expect(text.match(/^structure\.\d+\.kind=/gm)).toHaveLength(3);
    expect(bridge.roadLoadState(text).ok).toBe(true);
    expect(drawn()).toEqual(["cutting", "elevated"]);
    change(second, "ground");
    change(first, "ground");
    expect(concrete()).toHaveLength(0);
  });

  it("leaves the bare ground open wherever the ground has been decided", () => {
    const tiles = [[0, 0], [3, 0], [1, 0], [-9, 4], [12, 5]].map(([column, row]) => ({ column, row }));
    const patches = bareGroundPatches(tiles, 1000);
    const over = (x: number, y: number) =>
      patches.filter(([x0, y0, x1, y1]) => x > x0 && x < x1 && y > y0 && y < y1).length;
    for (let row = -20; row < 20; row += 1) {
      for (let column = -20; column < 20; column += 1) {
        const decided = tiles.some((tile) => tile.column === column && tile.row === row);
        expect(over(column * 32 + 16, row * 32 + 16)).toBe(decided ? 0 : 1);
      }
    }
  });

  it("drapes the grid over the ground", () => {
    ground.setBrush({ radiusM: 10, stepM: 3 });
    ground.beginStroke([16, 16, 0]);
    const tile = ctx.readSnapshot().ground.tiles.find((item) => item.column === 0 && item.row === 0)!;
    const geometry = makeGroundGridGeometry(tile);
    expect(geometry.getAttribute("position").count).toBe(2 * 2 * 16 * 17);
    geometry.computeBoundingBox();
    expect(geometry.boundingBox!.max.z).toBeCloseTo(3.02, 5);
  });
});

import { beforeEach, describe, expect, it } from "vitest";
import { RoadActions } from "../src/actions/road_actions";
import { ViewerActionContext } from "../src/actions/context";
import { WireBridge } from "../src/bridge/wire";
import type { RoadSnapInfo } from "../src/road";
import { areaHandles, type AreaChoice } from "../src/road_areas";
import { seedRoadSections } from "../src/road_templates";
import { ViewerStore } from "../src/store/viewer";

describe("open areas", () => {
  let bridge: WireBridge;
  let ctx: ViewerActionContext;
  let road: RoadActions;
  const areas = () => bridge.roadScene().areas;
  const failure = () => ctx.readSnapshot().lastCommitFailure;
  const outline = () => ctx.readSnapshot().roadside.stretch;
  const endAt = (x: number, y: number): RoadSnapInfo => {
    const node = bridge.roadScene().nodes.find((item) => Math.hypot(item.x - x, item.y - y) < 1)!;
    return { kind: "road", nodeId: node.id, segmentId: 0, segmentDistanceM: 0 };
  };
  const drawRoad = (from: [number, number], to: [number, number]) => {
    road.setOperation("draw");
    road.addViewportPoint([...from, 0]);
    road.addViewportPoint([...to, 0]);
    road.cancelSession();
    road.setOperation("area");
    road.setAreaChoice("area");
  };
  const click = (choice: AreaChoice, x: number, y: number) => {
    road.setAreaChoice(choice);
    road.addViewportPoint([x, y, 0]);
    expect(failure()).toBeNull();
  };

  beforeEach(async () => {
    bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    road = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    ctx.store.update((current) => ({
      ...current,
      road: { ...current.road, selectedRoadLayoutTemplateId: seeded.ok ? seeded.sections.initialId : 0 }
    }));
  });

  it("opens across the end of a road, whichever way the road runs", () => {
    for (const [from, to] of [[[0, 0], [60, 0]], [[0, 300], [-40, 340]], [[300, 0], [300, -60]]] as [number, number][][]) {
      drawRoad(from, to);
      const before = areas().length;
      road.previewViewportPoint([...to, 0], endAt(...to));
      expect(outline()).toHaveLength(15);
      road.addViewportPoint([...to, 0], endAt(...to));
      expect(failure()).toBeNull();
      expect(areas()).toHaveLength(before + 1);
      const made = areas().at(-1)!;
      expect(made.outline.points[0].mouths).toEqual([endAt(...to).nodeId]);
      expect(ctx.readSnapshot().road.selectedArea?.id).toBe(made.id);
      for (const corner of made.outline.points)
        expect((corner.x - to[0]) * (to[0] - from[0]) + (corner.y - to[1]) * (to[1] - from[1])).toBeGreaterThan(-1e-6);
    }
  });

  it("is laid with three clicks and takes roads, islands and vehicles", () => {
    road.setOperation("area");
    for (const point of [[0, 0], [80, 0], [80, 60]] as [number, number][]) {
      road.previewViewportPoint([...point, 0]);
      road.addViewportPoint([...point, 0]);
    }
    expect(failure()).toBeNull();
    expect(areas()).toHaveLength(1);
    drawRoad([40, -60], [40, -5]);
    road.addViewportPoint([40, -5, 0], endAt(40, -5));
    expect(failure()).toBeNull();
    expect(areas()).toHaveLength(1);
    expect(areas()[0].outline.points.flatMap((item) => item.mouths)).toEqual([endAt(40, -5).nodeId]);

    click("island", 40, 30);
    expect(areas()[0].islands).toHaveLength(1);
    const bays = () => [areas()[0].outline, ...areas()[0].islands].flatMap((ring) => ring.points.map((item) => item.bays))
      .filter((item) => item !== null);
    click("sawtooth", 40, 24);
    expect(bays()).toMatchObject([{ kind: "sawtooth", count: 2, reversed: false }]);
    click("sawtooth", 40, 24);
    expect(bays()).toMatchObject([{ kind: "sawtooth", count: 2, reversed: true }]);
    click("angled", 40, 58);
    click("parallel", 15, 2);
    expect(bays().map((item) => item!.kind).sort()).toEqual(["angled", "parallel", "sawtooth"]);
    const parked = areas()[0].outline.points.find((item) => item.bays?.kind === "parallel")!.bays!;
    expect(parked.startM + parked.count * parked.lengthM).toBeLessThan(40);
    click("no-bays", 40, 58);
    expect(bays()).toHaveLength(2);

    const saved = bridge.roadSaveState();
    expect(bridge.roadLoadState(saved)).toMatchObject({ ok: true });
    expect(bridge.roadSaveState()).toBe(saved);
    click("remove", 40, 30);
    expect(areas()[0].islands).toHaveLength(0);
    click("remove", 40, 30);
    expect(areas()).toHaveLength(0);
    road.undoCommitted();
    expect(areas()).toHaveLength(1);
  });

  it("is shaped by its corners and keeps its islands where they are", () => {
    drawRoad([0, 0], [60, 0]);
    road.addViewportPoint([60, 0, 0], endAt(60, 0));
    click("island", 90, 0);
    road.setAreaChoice("area");
    road.addViewportPoint([70, 0, 0]);
    const drag = (handle: number, x: number, y: number) => {
      road.previewEditHandle(handle, [x, y, 0]);
      road.commitEditHandle();
    };
    const before = areas()[0];
    const far = before.outline.points[2];
    road.previewEditHandle(2, [far.x + 12, far.y + 5, 0]);
    expect(ctx.readSnapshot().road.previewMeshes.length).toBeGreaterThan(0);
    road.commitEditHandle();
    expect(failure()).toBeNull();
    expect(areas()[0].outline.points[2]).toMatchObject({ x: far.x + 12, y: far.y + 5 });
    expect(areas()[0].islands).toEqual(before.islands);

    const middle = areaHandles(areas()[0]).length - 1;
    const at = areaHandles(areas()[0])[middle];
    drag(middle, at.x + 4, at.y - 3);
    expect(areaHandles(areas()[0])[middle]).toMatchObject({ x: at.x + 4, y: at.y - 3 });

    const shaped = areas();
    drag(middle, at.x + 400, at.y);
    expect(failure()).not.toBeNull();
    expect(areas()).toEqual(shaped);
    expect(ctx.readSnapshot().road.selectedArea).toEqual(shaped[0]);

    const end = endAt(60, 0).nodeId;
    expect(bridge.roadMoveNode(end, 55, 6).ok).toBe(true);
    expect(areas()[0].islands).toEqual(shaped[0].islands);
  });
});

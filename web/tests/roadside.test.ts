import { get } from "svelte/store";
import { beforeAll, beforeEach, describe, expect, it } from "vitest";
import { GroundActions } from "../src/actions/ground_actions";
import { RoadActions } from "../src/actions/road_actions";
import { ViewerActionContext } from "../src/actions/context";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { DRIVEWAY, seedRoadSections } from "../src/road_templates";
import type { ModelAssemblyBootstrapInput } from "../src/model";
import type { FenceData, SignData } from "../src/roadside";
import { RESIDENTIAL_STREETS, type StreetPattern } from "../src/street_kinds";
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

  it("opens where a road is drawn across, and the road goes on from its far end", () => {
    road.addViewportPoint([30, -6, 0]);
    road.addViewportPoint([30, 6, 0]);
    road.setOperation("draw");
    road.addViewportPoint([30, -50, 0]);
    expect(road.addViewportPoint([30, 50, 0]).kind).toBe("commit-succeeded");
    expect(fences()).toHaveLength(4);
    expect(road.addViewportPoint([80, 90, 0]).kind).toBe("commit-succeeded");
    road.cancelSession();
    const { corridors, nodes } = bridge.roadScene();
    expect(corridors.map((corridor) => corridor.segments.length)).toEqual([2, 3]);
    expect(nodes).toHaveLength(6);
  });

  it("goes on from the road it met when the pointer fell just past it", () => {
    road.setOperation("draw");
    road.addViewportPoint([30, -50, 0]);
    expect(road.addViewportPoint([30, 2, 0]).kind).toBe("commit-succeeded");
    expect(ctx.readSnapshot().road.draftStart.y).toBeCloseTo(0);
    expect(road.addViewportPoint([30, 60, 0]).kind).toBe("commit-succeeded");
    road.cancelSession();
    expect(bridge.roadScene().nodes).toHaveLength(5);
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

describe("stop signs", () => {
  let bridge: WireBridge;
  let actions: ViewerActions;
  let store: ViewerStore;
  const snapshot = () => get(store.value);
  const signs = () => snapshot().roadside.signs;
  const stops = () => signs().filter(({ use }) => use === "stop");
  const drawRoad = (from: [number, number], to: [number, number]) => {
    actions.setActiveTool("road");
    actions.setRoadOperation("draw");
    actions.addViewportPoint([...from, 0]);
    actions.addViewportPoint([...to, 0]);
    actions.cancelDrawSession();
  };
  const click = (operation: "sign" | "junction", x: number, y: number) => {
    actions.setRoadOperation(operation);
    actions.addViewportPoint([x, y, 0]);
  };

  beforeEach(async () => {
    bridge = await WireBridge.create();
    store = new ViewerStore();
    actions = new ViewerActions(bridge, store);
    actions.initialize();
    drawRoad([0, 0], [60, 0]);
    drawRoad([30, -50], [30, 50]);
    actions.setJunctionChoice({ of: "junction", priority: "all_stop" });
    click("junction", 34, 1);
  });

  it("stand where the traffic stops, and turn to it", () => {
    expect(stops()).toHaveLength(4);
    for (const { at, toward, outward, poleRadiusM } of stops()) {
      const [x, y] = [at[0] - 30, at[1]];
      expect(x * toward[0] + y * toward[1]).toBeGreaterThan(4);
      // Traffic keeps to the left, so the sign is on its left.
      expect(toward[0] * outward[1] - toward[1] * outward[0]).toBeCloseTo(-1);
      expect(x * outward[0] + y * outward[1]).toBeGreaterThan(2);
      expect(poleRadiusM).toBe(0);
    }
  });

  it("come down at a click, come back at the next, and are kept so in the save", () => {
    const { at } = signs()[0];
    const before = signs();
    const outline = () => snapshot().roadside.stretch;
    actions.setRoadOperation("sign");
    actions.previewViewportPoint([at[0], at[1], 0]);
    expect([...outline()!.slice(0, 3)]).toEqual(at);
    click("sign", at[0], at[1]);
    expect(signs()).toEqual(before.slice(1));
    actions.previewViewportPoint([at[0], at[1], 0]);
    expect([...outline()!.slice(0, 3)]).toEqual(at);
    const text = bridge.roadSaveState();
    click("sign", at[0], at[1]);
    expect(signs()).toEqual(before);
    expect(bridge.roadLoadState(text).ok).toBe(true);
    expect(bridge.signs()).toEqual(before.slice(1));
    click("sign", 5, 0);
    expect(snapshot().lastCommitFailure).not.toBeNull();
  });

  it("go aside while a way into a house needs their place", () => {
    const own = stops()[0];
    const off = ([x, y]: readonly number[]) => Math.hypot(x - own.at[0], y - own.at[1]);
    const { edges } = JSON.parse(bridge.blockLines()) as {
      edges: Array<{ segment: number; side: "left" | "right"; points: number[][]; along: number[] }>;
    };
    const [{ segment, side, at }] = edges.flatMap(({ segment, side, points, along }) =>
      points.map((point, index) => ({ segment, side, at: along[index], offM: off(point) }))).sort((a, b) => a.offM - b.offM);
    expect(own.onPlot).toBe(false);
    bridge.setHouseOpenings([[segment, side, at - 1, at + 1, "car"]], DRIVEWAY);
    const moved = bridge.signs().find(({ seed, use }) => seed === own.seed && use === "stop")!;
    expect(off(moved.at)).toBeGreaterThan(0.3);
    expect(off(moved.at)).toBeLessThan(5);
    bridge.setHouseOpenings([], DRIVEWAY);
    expect(bridge.signs()).toEqual(signs());
  });

  it("take the place of what else hangs at their height on a pole", () => {
    const poster = (id: number, modelKey: string, poleSpace: string): ModelAssemblyBootstrapInput["assemblies"][number] => ({
      id, poleSpace, poleShare: 1, wireSocket: null,
      parts: [{ partId: 1, modelKey, descriptorName: modelKey, descriptorVersion: 1, fitMode: 0, sockets: [],
        localTransform: { positionX: 0, positionY: 0, positionZ: 0, rotationX: 0, rotationY: 0, rotationZ: 0, scaleX: 1, scaleY: 1, scaleZ: 1 } }]
    });
    expect(bridge.configureModelAssemblies({
      assemblies: [poster(9950, "wrap_ad_01", "low"), poster(9951, "number_plate_01", "number")],
      poleAssignments: [], bundleAssignments: []
    } as unknown as ModelAssemblyBootstrapInput)).toMatchObject({ ok: true });
    const sign = stops().find((item) => {
      actions.setActiveTool("wire");
      actions.addViewportPoint([item.at[0], item.at[1], 0]);
      actions.addViewportPoint([item.at[0] + item.toward[0] * 20, item.at[1] + item.toward[1] * 20, 0]);
      actions.cancelDrawSession();
      if (stops().find(({ seed }) => seed === item.seed)!.poleRadiusM > 0) return true;
      actions.undoActiveTool();
      return false;
    })!;
    const nearSign = (modelKey: string) => bridge.scene().models.filter((model) => model.modelKey === modelKey &&
      Math.hypot(model.positionX - sign.at[0], model.positionY - sign.at[1]) < 1).length;
    expect([nearSign("number_plate_01"), nearSign("wrap_ad_01")]).toEqual([1, 0]);
    actions.setActiveTool("road");
    click("sign", ...(stops().find(({ seed }) => seed === sign.seed)!.at.slice(0, 2) as [number, number]));
    expect([nearSign("number_plate_01"), nearSign("wrap_ad_01")]).toEqual([1, 1]);
  });

  it("hang on a pole that comes to stand there, or keep a post just beside it, and get their place back without it", () => {
    const own = signs();
    const held = stops().map(({ at, toward, seed }) => {
      actions.setActiveTool("wire");
      actions.addViewportPoint([at[0], at[1], 0]);
      actions.addViewportPoint([at[0] + toward[0] * 20, at[1] + toward[1] * 20, 0]);
      const sign = stops().find((item) => item.seed === seed)!;
      const pole = bridge.scene().poles.find((item) => Math.hypot(item.positionX - at[0], item.positionY - at[1]) < 0.6)!;
      const apartM = Math.hypot(pole.positionX - sign.at[0], pole.positionY - sign.at[1]);
      // A pole leans, and the board is where the pole is at its height.
      if (sign.poleRadiusM > 0) expect(apartM).toBeLessThan(0.15);
      else {
        expect(apartM).toBeGreaterThan(0.3);
        expect(apartM).toBeLessThan(1);
      }
      actions.undoActiveTool();
      actions.cancelDrawSession();
      expect(signs()).toEqual(own);
      return sign.poleRadiusM > 0;
    });
    expect(new Set(held)).toEqual(new Set([true, false]));
  });
});

describe("choices at a junction", () => {
  it("changes the junction and the corner under the pointer", async () => {
    const bridge = await WireBridge.create();
    const ctx = new ViewerActionContext(bridge, new ViewerStore());
    const road = new RoadActions(ctx);
    const seeded = seedRoadSections((section) => bridge.roadAddRoadLayoutTemplate(section));
    ctx.store.update((current) => ({
      ...current,
      road: { ...current.road, selectedRoadLayoutTemplateId: seeded.ok ? seeded.sections.initialId : 0 }
    }));
    road.addViewportPoint([0, 0, 0]);
    road.addViewportPoint([60, 0, 0]);
    road.cancelSession();
    road.addViewportPoint([30, -50, 0]);
    road.addViewportPoint([30, 50, 0]);
    road.cancelSession();
    road.setOperation("junction");
    const roads = () => bridge.roadSaveState().replace(/^next_id=.*/, "");
    const plain = roads();
    const outline = () => ctx.readSnapshot().roadside.stretch;

    road.previewViewportPoint([31, 1, 0]);
    expect([...outline()!.slice(0, 3)]).toEqual([...outline()!.slice(-3)]);
    road.addViewportPoint([34, 1, 0]);
    expect(ctx.readSnapshot().lastCommitFailure).toBeNull();
    const passing = roads();
    expect(passing).not.toBe(plain);
    road.addViewportPoint([31, 4, 0]);
    expect(roads()).not.toBe(passing);
    road.setJunctionChoice({ of: "junction", priority: "auto" });
    road.addViewportPoint([34, 1, 0]);
    expect(roads()).toBe(plain);

    const saved = new Set<string>();
    for (const [x, y] of [[1, 1], [-1, 1], [-1, -1], [1, -1]]) {
      road.setJunctionChoice({ of: "corner", cut: "cut" });
      road.previewViewportPoint([30 + 6 * x, 6 * y, 0]);
      const line = outline()!;
      const middle = 3 * Math.floor(line.length / 6);
      expect([Math.sign(line[middle] - 30), Math.sign(line[middle + 1])]).toEqual([x, y]);
      road.addViewportPoint([30 + 6 * x, 6 * y, 0]);
      saved.add(roads());
      road.setJunctionChoice({ of: "corner", cut: "auto" });
      road.addViewportPoint([30 + 6 * x, 6 * y, 0]);
      expect(roads()).toBe(plain);
    }
    expect(saved.size).toBe(4);

    road.previewViewportPoint([5, 0, 0]);
    expect(outline()).toBeNull();
    road.addViewportPoint([5, 0, 0]);
    expect(ctx.readSnapshot().lastCommitFailure).not.toBeNull();
    expect(roads()).toBe(plain);
  });
});

describe("poles beside a road", () => {
  let bridge: WireBridge;
  let actions: ViewerActions;
  let store: ViewerStore;
  const poles = () => bridge.scene().poles
    .map((pole) => [pole.positionX, pole.positionY])
    .sort((a, b) => a[0] - b[0]);
  const drawPoles = (...points: [number, number][]) => {
    actions.setActiveTool("wire");
    for (const [x, y] of points) actions.addViewportPoint([x, y, 0]);
  };
  const lift = (dy: number) => {
    for (const node of bridge.roadScene().nodes) {
      expect(bridge.roadMoveNode(node.id, node.x, node.y + dy).ok).toBe(true);
    }
    return bridge.settlePoles();
  };

  beforeEach(async () => {
    bridge = await WireBridge.create();
    store = new ViewerStore();
    actions = new ViewerActions(bridge, store);
    expect(actions.initialize()).toBe(true);
    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([80, 0, 0]);
  });

  it("stand in one line and go where the road goes, through undo and a save", () => {
    const edge = bridge.fenceStretch(40, -6)![1];
    drawPoles([10, edge + 0.3], [40, edge + 0.1]);
    const [first, second] = poles();
    expect(first[1]).toBeCloseTo(second[1], 6);

    expect(lift(3)).toBe(true);
    expect(poles().map((pole) => pole[1])).toEqual([expect.closeTo(first[1] + 3, 2), expect.closeTo(first[1] + 3, 2)]);

    actions.undoActiveTool();
    expect(poles()).toHaveLength(0);
    actions.redoWireEdit();
    expect(poles().map((pole) => pole[1])).toEqual([expect.closeTo(first[1] + 3, 2), expect.closeTo(first[1] + 3, 2)]);

    const saved = { wire: bridge.saveStateBytes(), road: bridge.roadSaveState() };
    const before = poles();
    expect(bridge.loadStateBytes(saved.wire).ok && bridge.roadLoadState(saved.road).ok).toBe(true);
    expect(bridge.settlePoles()).toBe(false);
    expect(poles()).toEqual(before);
    expect(lift(-3)).toBe(true);
    expect(poles()[0][1]).toBeCloseTo(first[1], 2);
  });
});

// One where hardly a street turns, and one where they all do.
const TURNED: StreetPattern = {
  ...RESIDENTIAL_STREETS,
  quarters: RESIDENTIAL_STREETS.quarters.map((quarter) => ({
    ...quarter, streets: quarter.streets.map((kind) => ({ ...kind, forms: [["turned", 1, [["narrow-street", 1]]]] as const }))
  }))
};
describe.each([["mirror_ahead", RESIDENTIAL_STREETS, 8], ["mirror_bend", TURNED, 2]] as const)("mirrors of a whole town: %s", (use, pattern, least) => {
  type Flat = [number, number];
  type Edge = { segment: number; side: "left" | "right"; points: Flat[]; along: number[] };
  let bridge: WireBridge;
  let signs: SignData[];
  let lines: Flat[][];
  let edges: Edge[];
  let corners: Array<{ from: [number, "start" | "end", "left" | "right"]; points: Flat[] }>;
  const mirrors = () => bridge.signs().filter((sign) => sign.use === use);

  beforeAll(async () => {
    bridge = await WireBridge.create();
    const roads = new RoadActions(new ViewerActionContext(bridge, new ViewerStore()));
    roads.layStreets({ outline: [[-150, -150], [150, -150], [150, 150], [-150, 150]], beyondM: 0 }, 4, pattern);
    signs = mirrors();
    ({ edges, corners } = JSON.parse(bridge.blockLines()));
    lines = [...edges, ...corners].map(({ points }) => points);
  });

  /** How far one can look until the edge of a plot is in the way. */
  const clearM = ([x, y]: Flat, [wayX, wayY]: Flat): number => {
    let nearest = Infinity;
    for (const line of lines) {
      for (let index = 1; index < line.length; index += 1) {
        const [ax, ay] = line[index - 1];
        const [bx, by] = [line[index][0] - ax, line[index][1] - ay];
        const across = wayX * by - wayY * bx;
        if (Math.abs(across) < 1e-9) continue;
        const atM = ((ax - x) * by - (ay - y) * bx) / across;
        const part = ((ax - x) * wayY - (ay - y) * wayX) / across;
        if (atM > 0.3 && part >= 0 && part <= 1) nearest = Math.min(nearest, atM);
      }
    }
    return nearest;
  };
  /** The way light goes on from a glass for who looks into it from `toward`. */
  const shown = (toward: Flat, angle: number): Flat => {
    const [nx, ny] = [Math.cos(angle), Math.sin(angle)];
    const along = 2 * (toward[0] * nx + toward[1] * ny);
    return [along * nx - toward[0], along * ny - toward[1]];
  };
  const glasses = () => signs.flatMap(({ at, toward, glasses }) => glasses.map((angle) => ({ from: [at[0], at[1]] as Flat, toward, way: shown(toward, angle) })));

  it("stand at some corners, each with something to show", () => {
    expect(signs.length).toBeGreaterThan(least);
    expect(signs.every(({ glasses }) => glasses.length > 0)).toBe(true);
  });

  it("are seen from the road, and show a road", () => {
    for (const { from, toward, way } of glasses()) {
      expect(clearM(from, toward)).toBeGreaterThan(5);
      expect(clearM(from, way)).toBeGreaterThan(9);
    }
  });

  it("leave the ways in free", () => {
    const [hereM, near] = [1.2, 0.9];
    const openings = signs.map(({ at }) => {
      let best = { offM: Infinity, opening: [0, "left", 0, 0, "car"] as [number, "left" | "right", number, number, "car"] };
      for (const { from: [segment, end, side], points } of corners) {
        const edge = edges.find((one) => one.segment === segment && one.side === side)!;
        const mouthM = end === "start" ? edge.along[0] : edge.along.at(-1)!;
        let goneM = 0;
        for (let index = 1; index < points.length; index += 1) {
          const [from, to] = [points[index - 1], points[index]];
          const longM = Math.hypot(to[0] - from[0], to[1] - from[1]);
          for (let part = 0; part <= 1; part += 0.05) {
            const offM = Math.hypot(at[0] - from[0] - part * (to[0] - from[0]), at[1] - from[1] - part * (to[1] - from[1]));
            const alongM = mouthM + (end === "start" ? -1 : 1) * (goneM + part * longM);
            if (offM < best.offM) best = { offM, opening: [segment, side, alongM - hereM, alongM + hereM, "car"] };
          }
          goneM += longM;
        }
      }
      return best.opening;
    });
    bridge.setHouseOpenings(openings, DRIVEWAY);
    const moved = mirrors().filter(({ seed, at }) => signs.some((before) =>
      before.seed === seed && Math.hypot(before.at[0] - at[0], before.at[1] - at[1]) < near));
    bridge.setHouseOpenings([], DRIVEWAY);
    expect(moved).toEqual([]);
    expect(mirrors()).toEqual(signs);
  });

  it("show what nobody sees without them", () => {
    for (const { from, toward, way } of glasses()) {
      const eye: Flat = [from[0] + 6 * toward[0], from[1] + 6 * toward[1]];
      const there: Flat = [from[0] + 16 * way[0], from[1] + 16 * way[1]];
      const awayM = Math.hypot(there[0] - eye[0], there[1] - eye[1]);
      expect(clearM(eye, [(there[0] - eye[0]) / awayM, (there[1] - eye[1]) / awayM])).toBeLessThan(awayM);
    }
  });
});

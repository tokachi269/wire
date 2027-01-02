import { beforeEach, describe, expect, it } from "vitest";
import { ViewerActionContext } from "../src/actions/context";
import { PoleRowActions } from "../src/actions/pole_row_actions";
import { RoadActions } from "../src/actions/road_actions";
import { WireBridge } from "../src/bridge/wire";
import { DEFAULT_ROUTE_VARIATION_CONTROLS, rowBundleRules } from "../src/profile/defaultBundlePreset";
import { roadStructure } from "../src/road_structures";
import { ROAD_TEMPLATE_PRESETS } from "../src/road_templates";
import { ViewerStore, type WorldPoint } from "../src/store/viewer";

type Place = [number, number];

describe("poles along a road", () => {
  let bridge: WireBridge;
  let ctx: ViewerActionContext;
  let rows: PoleRowActions;
  let sections: Map<string, number>;

  const road = (preset: string, ...line: Place[]): void => {
    if (!sections.has(preset)) {
      const { section } = ROAD_TEMPLATE_PRESETS.find((item) => item.key === preset)!;
      sections.set(preset, bridge.roadAddRoadLayoutTemplate(section).roadLayoutTemplateId!);
    }
    ctx.store.update((current) => ({
      ...current, road: { ...current.road, selectedRoadLayoutTemplateId: sections.get(preset)! }
    }));
    const actions = new RoadActions(ctx);
    line.forEach((at, index) =>
      expect(actions.addViewportPoint([...at, 0]).kind).toBe(index === 0 ? "anchor-accepted" : "commit-succeeded"));
    actions.cancelSession();
  };
  const poles = () => ctx.readSnapshot().poles;
  const lay = (x: number, y: number) => rows.lay([x, y, 0] as WorldPoint);
  /** Each support with the supports its lines lead to, midair ones included. */
  const graph = () => {
    const { supportNodes, backboneEdges } = ctx.readSnapshot();
    const held = new Map(supportNodes.map((node) => [node.id, new Set<string>()]));
    for (const edge of backboneEdges) {
      held.get(edge.nodeAId)!.add(edge.nodeBId);
      held.get(edge.nodeBId)!.add(edge.nodeAId);
    }
    return { nodes: supportNodes, held };
  };
  const midair = () => graph().nodes.filter((node) => node.poleId === "0");
  /** How many separate nets the lines make. */
  const nets = (): number => {
    const { nodes, held } = graph();
    const at = new Map(nodes.map((node) => [node.id, node]));
    // A branch from part way along a line belongs to that line.
    for (const branch of midair()) {
      for (const edge of ctx.readSnapshot().backboneEdges) {
        const [a, b] = [at.get(edge.nodeAId)!, at.get(edge.nodeBId)!];
        const long = Math.hypot(b.x - a.x, b.y - a.y);
        const by = Math.hypot(branch.x - a.x, branch.y - a.y) + Math.hypot(branch.x - b.x, branch.y - b.y);
        if (branch.id === a.id || branch.id === b.id || by > long + 0.01) continue;
        held.get(branch.id)!.add(a.id);
        held.get(a.id)!.add(branch.id);
      }
    }
    const seen = new Set<string>();
    let count = 0;
    for (const start of held.keys()) {
      if (seen.has(start)) continue;
      count += 1;
      const left = [start];
      while (left.length > 0) {
        const node = left.pop()!;
        if (seen.has(node)) continue;
        seen.add(node);
        left.push(...held.get(node)!);
      }
    }
    return count;
  };

  const begin = async () => {
    sections = new Map();
    bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    rows = new PoleRowActions(ctx);
  };
  beforeEach(begin);

  it("stands them along one side, at the kerb", () => {
    road("urban-two-lane", [0, 0], [200, 0]);
    expect(lay(100, 8).kind).toBe("operation-applied");
    expect(poles().length).toBeGreaterThanOrEqual(6);
    const ys = new Set(poles().map((pole) => pole.positionY.toFixed(2)));
    expect(ys.size).toBe(1);
    expect(poles()[0].positionY).toBeGreaterThan(0);
    const xs = poles().map((pole) => pole.positionX).sort((a, b) => a - b);
    const gaps = xs.slice(1).map((x, index) => x - xs[index]);
    expect(Math.min(...gaps)).toBeGreaterThan(20);
    expect(Math.max(...gaps)).toBeLessThan(40);
    expect(new Set(gaps.map((gap) => gap.toFixed(1))).size).toBeGreaterThan(1);
  });

  it("puts one line on a side, and takes the whole of it back at once", () => {
    road("urban-two-lane", [0, 0], [200, 0]);
    lay(100, 8);
    const count = poles().length;
    expect(lay(150, 8)).toEqual({ kind: "commit-rejected", reasonCode: "pole_row_has_line" });
    expect(poles()).toHaveLength(count);
    expect(lay(100, 300)).toEqual({ kind: "commit-rejected", reasonCode: "pole_row_no_road" });
    expect(lay(100, -8).kind).toBe("operation-applied");
    expect(poles().length).toBeGreaterThan(count * 1.5);
    expect(bridge.undoLastEdit().ok).toBe(true);
    ctx.refreshScene();
    expect(poles()).toHaveLength(count);
    expect(bridge.undoLastEdit().ok).toBe(true);
    ctx.refreshScene();
    expect(poles()).toHaveLength(0);
    expect(bridge.redoLastEdit().ok).toBe(true);
    ctx.refreshScene();
    expect(poles()).toHaveLength(count);
  });

  // Where the side street comes in, and which road is given its poles first.
  const arrivals = [60, 75, 90, 100, 115].flatMap((x) => [[x, "main"], [x, "side"]] as const);
  for (const [x, first] of arrivals) {
    it(`branches off the main line at a side street ${x} m along, the ${first} first`, () => {
      const main: Place = [20, 8];
      const side: Place = [x + 3, 60];
      const clicks = first === "main" ? [main, side] : [side, main];
      road("urban-two-lane", [0, 0], [200, 0]);
      road("local-street", [x, 120], [x, -1]);
      for (const at of clicks) {
        expect([lay(...at), ctx.readSnapshot().lastCommitFailure]).toEqual([{ kind: "operation-applied" }, null]);
      }
      expect(nets()).toBe(1);
      expect(midair().length).toBeLessThanOrEqual(1);
      const junctions = [...graph().held.values()].filter((held) => held.size === 3).length;
      expect(junctions + midair().length).toBeGreaterThanOrEqual(1);
    });
  }

  it("takes every kind of line into a side street", () => {
    for (const x of [60, 77, 100, 128]) road("local-street", [x, 90], [x, 0]);
    road("urban-two-lane", [0, 0], [200, 0]);
    expect(lay(20, 8).kind).toBe("operation-applied");
    const kinds = (at: (y: number) => boolean) => {
      const ports = new Map(bridge.allPorts().map((port) => [port.id, port]));
      return new Set(bridge.allSpans().map((span) => ports.get(span.portAId)!)
        .filter((port) => at(port.y)).map((port) => port.category));
    };
    const main = kinds((y) => y < 15);
    for (const x of [60, 77, 100, 128]) {
      lay(x + 3, 50);
    }
    expect(kinds((y) => y > 40)).toEqual(main);
    expect(main.size).toBe(4);
  });

  it("asks for more along a main road and little for a blind alley", () => {
    road("urban-two-lane", [0, 0], [300, 0]);
    road("urban-two-lane", [0, 200], [300, 200]);
    // An end laid just on another road does not join it.
    road("local-street", [100, -1], [100, 201]);
    road("alley", [200, -1], [200, 50]);
    road("local-street", [250, -1], [250, 90]);
    // How many a street gets is drawn by lot, so what it is drawn from is compared.
    const asked = (x: number, y: number) => {
      const row = bridge.poleRow(x, y, 30);
      if (!row.ok) throw new Error(row.error);
      const rules = rowBundleRules(DEFAULT_ROUTE_VARIATION_CONTROLS, row);
      return { kinds: rules.length, lines: rules.reduce((sum, { minInstances, maxInstances }) => sum + (minInstances + maxInstances) / 2, 0) };
    };
    const [main, through, blind, alley] = [asked(20, 8), asked(103, 100), asked(253, 60), asked(202, 30)];
    expect(main.lines).toBeGreaterThan(1.2 * through.lines);
    expect(through.lines).toBeGreaterThan(1.2 * blind.lines);
    expect([main, through, blind, alley].map(({ kinds }) => kinds)).toEqual([4, 4, 4, 3]);
    for (const [x, y] of [[20, 8], [20, 208], [103, 100], [202, 30], [253, 60]]) expect(lay(x, y).kind).toBe("operation-applied");
  });

  for (const x of [60, 77, 100]) {
    it(`is parted where it crosses a line ${x} m along, and both parts join it there`, () => {
      road("urban-two-lane", [0, 0], [200, 0]);
      road("local-street", [x, 100], [x, -100]);
      expect(lay(20, 8).kind).toBe("operation-applied");
      expect(lay(x + 3, 60).kind).toBe("operation-applied");
      expect(nets()).toBe(1);
      expect(midair().length).toBeLessThanOrEqual(1);
      const across = poles().filter((pole) => Math.abs(pole.positionX - x) < 4 && Math.abs(pole.positionY) > 5);
      expect(across.some((pole) => pole.positionY < 0) && across.some((pole) => pole.positionY > 0)).toBe(true);
    });
  }

  it("joins every street of a block into one net, whatever the order", async () => {
    const clicks: Place[] = [[20, 8], [20, 95], [43, 50], [103, 50], [163, 50]];
    for (const order of [[0, 1, 2, 3, 4], [4, 3, 2, 1, 0], [2, 0, 4, 1, 3]]) {
      await begin();
      road("urban-two-lane", [0, 0], [200, 0]);
      road("local-street", [0, 90], [200, 90]);
      for (const x of [40, 100, 160]) road("local-street", [x, 91], [x, -1]);
      for (const at of order) expect(lay(...clicks[at]).kind).toBe("operation-applied");
      expect([order, nets()]).toEqual([order, 1]);
    }
  });

  it("finds the same after each edit, undo and redo as in a town just opened", async () => {
    /** All a row of poles asks of the town round these places. */
    const answers = (of: WireBridge) => {
      const plain = (value: unknown) => JSON.parse(JSON.stringify(value, (_, item) => ArrayBuffer.isView(item) ? [...item as Float64Array] : item));
      const kinds = of.bundleTemplates().map(({ id }) => id);
      const nodes = of.scene().supportNodes;
      return plain({
        rows: [10, 50, 100, 150, 190].flatMap((x) => [-8, 8, 50, 90].map((y) => of.poleRow(x, y, 30))),
        joins: nodes.flatMap(({ x, y, z }) => [[25, 0], [-25, 0], [0, 25], [0, -25]].map(([dx, dy]) =>
          of.poleRowJoin([x, y, z], [x + dx, y + dy, z], [], kinds.slice(0, 1)))),
        trunks: nodes.filter(({ poleId }) => poleId !== "0").flatMap(({ x, y, z }) => kinds.map((kind) =>
          of.poleRowTrunk({ points: Float64Array.of(x, y, z), before: Float64Array.of(x - 20, y, z), after: Float64Array.of(x, y + 20, z), awaits: false }, kind))),
        tails: of.poleRowTails(nodes.slice(0, 6).map(({ id }) => id))
      });
    };
    const check = async (after: string): Promise<void> => {
      const fresh = await WireBridge.create();
      expect(fresh.roadLoadState(bridge.roadSaveState())).toMatchObject({ ok: true });
      expect(fresh.loadStateBytes(bridge.saveStateBytes())).toMatchObject({ ok: true });
      fresh.settlePoles();
      expect({ after, ...answers(bridge) }).toEqual({ after, ...answers(fresh) });
    };
    road("urban-two-lane", [0, 0], [200, 0]);
    road("local-street", [0, 90], [200, 90]);
    for (const x of [40, 100]) road("local-street", [x, 91], [x, -1]);
    for (const at of [[20, 8], [20, 95], [43, 50]] as Place[]) {
      expect(lay(...at).kind).toBe("operation-applied");
      await check(`laid at ${at}`);
    }
    for (const way of ["undoLastEdit", "undoLastEdit", "redoLastEdit"] as const) {
      expect(bridge[way]()).toMatchObject({ ok: true });
      ctx.refreshScene();
      await check(way);
    }
    road("local-street", [160, 91], [160, -1]);
    ctx.refreshRoadside();
    await check("another road");
    expect(lay(163, 50).kind).toBe("operation-applied");
    await check("laid there");
  });

  it.each(["elevated", "tunnel", "cutting"] as const)("stops before a road that is %s", (carrier) => {
    road("urban-two-lane", [0, 0], [100, 0], [200, 0]);
    const deck = bridge.roadScene().editableSegments.find((segment) => segment.points.some((point) => point.x > 150))!;
    expect(bridge.roadSetSegmentStructure(deck.id, roadStructure(carrier)).ok).toBe(true);
    ctx.refreshRoadside();
    expect(lay(150, 8).kind).toBe("commit-rejected");
    expect(lay(50, 8).kind).toBe("operation-applied");
    expect(Math.max(...poles().map((pole) => pole.positionX))).toBeLessThan(100);
  });

  it("stands one pole on a short street only where there is a line to join", () => {
    road("urban-two-lane", [0, 0], [200, 0]);
    road("local-street", [100, 16], [100, -1]);
    expect(lay(103, 12)).toEqual({ kind: "commit-rejected", reasonCode: "pole_row_short" });
    expect(poles()).toHaveLength(0);
    expect(lay(20, 8).kind).toBe("operation-applied");
    const count = poles().length;
    expect(lay(103, 12).kind).toBe("operation-applied");
    expect(poles()).toHaveLength(count + 1);
    expect(nets()).toBe(1);
  });
});

import { mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { createServer, type Server } from "node:http";
import type { AddressInfo } from "node:net";
import { tmpdir } from "node:os";
import path from "node:path";
import { get } from "svelte/store";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { housesPlugin } from "../scripts/houses-plugin";
import { ViewerActionContext } from "../src/actions/context";
import { HouseActions, HOUSES_WAIT_MS } from "../src/actions/house_actions";
import { PoleRowActions } from "../src/actions/pole_row_actions";
import { RoadActions } from "../src/actions/road_actions";
import { SampleActions, sampleIn } from "../src/actions/sample_actions";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { lotLevels, type HouseAnswer, type HouseOpening, type HouseRequest } from "../src/houses";
import { joinFaces, readHouseFile } from "../src/render/houseMesh";
import { HOUSE_KINDS, houseKind } from "../src/render/houseSurface";
import { Houses } from "../src/render/houses";
import { plantShape } from "../src/render/plants";
import { DRIVEWAY, ROAD_TEMPLATE_PRESETS } from "../src/road_templates";
import { ViewerStore } from "../src/store/viewer";
import { WorkspaceCache, type WorkspaceRecord } from "../src/store/workspace";

type Place = [number, number];
type Edge = { segment: number; side: "left" | "right"; points: Array<[number, number, number]>; along: number[] };

/** The house generator as the test answers for it. */
class Maker {
  asked: Array<HouseRequest & { hear: (answer: HouseAnswer) => void; leave: () => void }> = [];
  make = (request: HouseRequest, hear: (answer: HouseAnswer) => void): Promise<void> =>
    new Promise((leave) => this.asked.push({ ...request, hear, leave }));
  get last() {
    return this.asked[this.asked.length - 1];
  }
  lot(lot: string, mesh = `${lot} first`) {
    this.last.hear({ lot, mesh, front: [10, -4] });
  }
  async done(lots: string[], openings: HouseOpening[] = [], plan: Record<string, unknown> = { made: this.asked.length }) {
    this.last.hear({
      done: true, openings, plan, refused: [],
      lots: lots.map((lot) => ({ lot, mesh: `${lot} last`, front: [10, -4] as Place }))
    });
    this.last.leave();
    await settle();
  }
}

const settle = async () => {
  for (let index = 0; index < 10; index += 1) await Promise.resolve();
};

describe("houses beside the roads", () => {
  let bridge: WireBridge;
  let ctx: ViewerActionContext;
  let roads: RoadActions;
  let maker: Maker;
  let houses: HouseActions;
  let section: number;

  beforeEach(async () => {
    vi.useFakeTimers();
    bridge = await WireBridge.create({ wasmBinary: await readFile(path.resolve("src/wasm-generated/wire_web_core.wasm")) });
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    roads = new RoadActions(ctx);
    section = bridge.roadAddRoadLayoutTemplate(
      ROAD_TEMPLATE_PRESETS.find(({ key }) => key === "local-street")!.section
    ).roadLayoutTemplateId!;
    maker = new Maker();
    houses = new HouseActions(ctx, maker.make);
  });
  afterEach(() => {
    houses.dispose();
    bridge.dispose();
    vi.useRealTimers();
  });

  const road = (...line: Place[]) => {
    ctx.store.update((current) => ({ ...current, road: { ...current.road, selectedRoadLayoutTemplateId: section } }));
    line.forEach((at, index) =>
      expect(roads.addViewportPoint([...at, 0]).kind).toBe(index === 0 ? "anchor-accepted" : "commit-succeeded"));
    roads.cancelSession();
  };
  const now = () => ctx.readSnapshot().houses;
  const edges = () => (JSON.parse(bridge.blockLines()) as { edges: Edge[] }).edges;
  const edge = (side: Edge["side"]) => edges().find((item) => item.side === side)!;
  const lowest = (side: Edge["side"]) => Math.min(...edge(side).points.map(([, , z]) => z));
  const highest = (side: Edge["side"]) => Math.max(...edge(side).points.map(([, , z]) => z));
  const wait = async () => {
    await vi.advanceTimersByTimeAsync(HOUSES_WAIT_MS + 1);
    await settle();
  };
  const standing = () => now().lots.map(({ mesh }) => mesh);

  describe("driveways", () => {
    it("tells of the edges by their road and side", () => {
      road([0, 0], [60, 0]);
      const segment = ctx.readSnapshot().road.scene.editableSegments[0].id;
      expect(edges().map((item) => [item.segment, item.side])).toEqual([[segment, "left"], [segment, "right"]]);
      expect(edge("left").points[0][1]).toBeGreaterThan(0);
      expect(edge("right").points[0][1]).toBeLessThan(0);
      expect(edge("left").along).toHaveLength(edge("left").points.length);
    });

    it("lowers the edge for houses and lifts it again without them", () => {
      road([0, 0], [60, 0]);
      const segment = edges()[0].segment;
      expect(bridge.setHouseOpenings([[segment, "left", 20, 24]], DRIVEWAY)).toMatchObject({ ok: true, leftOut: 0 });
      expect(highest("left") - lowest("left")).toBeCloseTo(DRIVEWAY.edgeStepM, 3);
      expect(highest("right")).toBeCloseTo(lowest("right"), 3);
      expect(bridge.setHouseOpenings([], DRIVEWAY)).toMatchObject({ ok: true });
      expect(highest("left")).toBeCloseTo(lowest("left"), 3);
    });

    it("leaves what a person made", () => {
      road([0, 0], [60, 0]);
      const segment = edges()[0].segment;
      const [x, y] = edge("left").points[0];
      expect(bridge.toggleEdgeOpening(x + 30, y, DRIVEWAY).ok).toBe(true);
      expect(bridge.setHouseOpenings([[segment, "left", 29, 32], [segment, "left", 10, 14]], DRIVEWAY)).toMatchObject({ leftOut: 1 });
      bridge.setHouseOpenings([], DRIVEWAY);
      expect(highest("left") - lowest("left")).toBeCloseTo(DRIVEWAY.edgeStepM, 3);
    });

    it("does not take the place of the edit that can be undone", () => {
      road([0, 0], [60, 0]);
      road([0, 40], [60, 40]);
      const segment = edges()[0].segment;
      bridge.setHouseOpenings([[segment, "left", 20, 24]], DRIVEWAY);
      roads.undoCommitted();
      expect(new Set(edges().map((item) => item.segment)).size).toBe(1);
    });

    it("does not move the edge the lots were divided by", () => {
      road([0, 0], [60, 0]);
      const plan = () => edges().map(({ points }) => [points[0], points[points.length - 1]].map(([x, y]) => [x, y]));
      const before = plan();
      bridge.setHouseOpenings([[edges()[0].segment, "left", 20, 24]], DRIVEWAY);
      expect(plan()).toEqual(before);
    });
  });

  describe("when they are asked for", () => {
    it("shows them as they come and lowers the edge at the end", async () => {
      road([0, 0], [60, 0]);
      const built = houses.build();
      expect(maker.last).toMatchObject({ district: "suburb", plan: null });
      maker.lot("a/0");
      expect(now()).toMatchObject({ working: 1 });
      expect(standing()).toEqual(["a/0 first"]);
      expect(highest("left")).toBeCloseTo(lowest("left"), 3);
      await maker.done(["a/0", "a/1"], [[edges()[0].segment, "left", 20, 24]]);
      await built;
      expect(now()).toMatchObject({ working: null, plan: { made: 1 }, error: "" });
      expect(standing()).toEqual(["a/0 last", "a/1 last"]);
      expect(highest("left") - lowest("left")).toBeCloseTo(DRIVEWAY.edgeStepM, 3);
      await wait();
      expect(maker.asked).toHaveLength(1);
    });

    it("asks again with the plan once an edit of the roads has settled", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      await maker.done(["a/0"]);
      road([0, 40], [60, 40]);
      road([0, 80], [60, 80]);
      expect(maker.asked).toHaveLength(1);
      await wait();
      expect(maker.asked).toHaveLength(2);
      expect(maker.last.plan).toEqual({ made: 1 });
      expect(standing()).toEqual(["a/0 last"]);
      await maker.done(["b/0"]);
      expect(standing()).toEqual(["b/0 last"]);
    });

    it("asks once more for all the edits made while it waits", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      road([0, 40], [60, 40]);
      await wait();
      road([0, 80], [60, 80]);
      await wait();
      expect(maker.asked).toHaveLength(1);
      await maker.done(["a/0"]);
      expect(maker.asked).toHaveLength(2);
      expect(maker.last.roads).toBe(bridge.blockLines());
      await maker.done(["a/0"]);
      expect(maker.asked).toHaveLength(2);
    });

    it("keeps what stands when an answer fails", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      await maker.done(["a/0"]);
      road([0, 40], [60, 40]);
      await wait();
      maker.last.hear({ failed: "why" });
      maker.last.leave();
      await settle();
      expect(now()).toMatchObject({ working: null, error: "why", plan: { made: 1 } });
      expect(standing()).toEqual(["a/0 last"]);
      void houses.build();
      expect(maker.asked).toHaveLength(3);
      expect(now().error).toBe("");
    });

    it.each([
      ["the generator is not there", { missing: "D:/elsewhere" } as HouseAnswer, "D:/elsewhere"],
      ["it stops without an end", null, "途中で止まりました"]
    ])("says so when %s", async (_name, answer, text) => {
      road([0, 0], [60, 0]);
      void houses.build();
      if (answer !== null) maker.last.hear(answer);
      maker.last.leave();
      await settle();
      expect(now().error).toContain(text);
      expect(now().lots).toEqual([]);
    });

    it("drops the plan with the kind of town, and only then", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      await maker.done(["a/0"]);
      void houses.setDistrict("suburb");
      expect(maker.asked).toHaveLength(1);
      void houses.setDistrict("inner");
      expect(maker.last).toMatchObject({ district: "inner", plan: null });
    });

    it("chooses the kind of town before there are houses", () => {
      void houses.setDistrict("villas");
      expect(maker.asked).toHaveLength(0);
      expect(now()).toMatchObject({ district: "villas", built: false });
    });

    it("clears houses and driveways but brings the same ones back", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      await maker.done(["a/0"], [[edges()[0].segment, "left", 20, 24]]);
      houses.clear();
      expect(now()).toMatchObject({ built: false, lots: [], plan: { made: 1 } });
      expect(highest("left")).toBeCloseTo(lowest("left"), 3);
      road([0, 40], [60, 40]);
      await wait();
      expect(maker.asked).toHaveLength(1);
      void houses.build();
      expect(maker.last.plan).toEqual({ made: 1 });
    });

    it.each([
      ["cleared", () => houses.clear()],
      ["loaded away", () => houses.restore(undefined)]
    ])("does not hear an answer to roads that were %s", async (_name, leave) => {
      road([0, 0], [60, 0]);
      void houses.build();
      maker.lot("a/0");
      leave();
      maker.lot("a/1");
      await maker.done(["a/0"], [[edges()[0].segment, "left", 20, 24]]);
      expect(now()).toMatchObject({ built: false, lots: [], working: null, plan: null });
      expect(highest("left")).toBeCloseTo(lowest("left"), 3);
      expect(maker.asked).toHaveLength(1);
    });

    it("asks for the world that was loaded while it waited", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      houses.restore({ built: true, district: "estate", seed: 4, plan: { saved: true } });
      await maker.done(["a/0"]);
      expect(maker.asked).toHaveLength(2);
      expect(maker.last).toMatchObject({ district: "estate", seed: 4, plan: { saved: true } });
      expect(now().lots).toEqual([]);
    });
  });

  describe("the sample town", () => {
    const open = async (answer: () => Promise<void>) => {
      const sample = new SampleActions(ctx, roads, houses, new PoleRowActions(ctx));
      const opened = sample.open("town");
      await settle();
      await answer();
      await opened;
    };

    it("is asked for by name", () => {
      expect(["?sample=town", "?sample=city", "", "?town"].map(sampleIn)).toEqual(["town", null, null, null]);
    });

    it("stands poles along its roads, clear of the driveways", async () => {
      let opening: Edge | undefined;
      await open(() => {
        opening = edges().find(({ along }) => along[along.length - 1] > 50)!;
        return maker.done(["a/0"], [[opening.segment, "left", 20, 24], [opening.segment, "right", 20, 24]]);
      });
      const { poles, lastCommitFailure } = ctx.readSnapshot();
      expect(poles.length).toBeGreaterThan(30);
      expect(lastCommitFailure).toBeNull();
      for (const { points, along } of edges().filter(({ segment }) => segment === opening!.segment)) {
        const open = points.filter((_, index) => along[index] > 20 && along[index] < 24);
        for (const [x, y] of open) {
          for (const pole of poles) expect(Math.hypot(pole.positionX - x, pole.positionY - y)).toBeGreaterThan(0.3);
        }
      }
    });

    it("has roads and poles without the generator", async () => {
      await open(async () => {
        maker.last.hear({ missing: "nowhere" });
        maker.last.leave();
      });
      expect(ctx.readSnapshot().poles.length).toBeGreaterThan(30);
      expect(now().error).toContain("nowhere");
    });

    it("does not build over roads that are there", async () => {
      road([0, 0], [60, 0]);
      await new SampleActions(ctx, roads, houses, new PoleRowActions(ctx)).open("town");
      expect(ctx.readSnapshot().road.scene.segmentCount).toBe(1);
      expect(maker.asked).toHaveLength(0);
    });
  });
});

describe("the height of a lot", () => {
  const level = (points: Array<[number, number, number]>, at: Place) =>
    lotLevels(JSON.stringify({ edges: [{ points: [[0, 90, 9], [100, 90, 9]] }, { points }] }), 0.05)(at) + 0.13;
  // 2 cm over the edge where it is lowered by 5.
  it.each([
    ["along a level edge", [[0, 0, 0.1], [100, 0, 0.1]], [50, 0.5], 0.07],
    ["where its own driveway is", [[0, 0, 0.1], [46, 0, 0.1], [47, 0, 0.05], [53, 0, 0.05], [54, 0, 0.1], [100, 0, 0.1]], [50, 0.5], 0.07],
    ["on a slope", [[0, 0, 0.1], [100, 0, 5.1]], [50, 0.5], 2.57]
  ] as Array<[string, Array<[number, number, number]>, Place, number]>)("is set by the lowered edge %s", (_name, points, at, height) => {
    expect(level(points, at)).toBeCloseTo(height, 6);
  });

  it("is that of the plain where there is no edge", () => {
    expect(lotLevels('{"edges":[]}', 0.05)([0, 0])).toBe(0);
  });
});

/** A file as tools/houses/mesh.py writes it, with one triangle. */
function houseFile(origin: Place, group: "wide" | "narrow", kind = "tile", props: unknown[] = []): ArrayBuffer {
  const groups = group === "wide" ? { wide: [3, 3], clear: [0, 0] } : { narrow: [3, 3] };
  let head = JSON.stringify({ origin, scale: 0.01, kinds: ["mortar", kind], props, groups });
  head += " ".repeat((4 - (head.length % 4)) % 4);
  const text = new TextEncoder().encode(head);
  const data = new ArrayBuffer(4 + text.length + 3 * 20 + 12);
  new DataView(data).setUint32(0, text.length, true);
  new Uint8Array(data, 4).set(text);
  const at = 4 + text.length;
  new Int16Array(data, at, 12).set([0, 0, 0, 0, 100, 0, 0, 0, 0, 0, 200, 0]);
  new Int8Array(data, at + 24, 12).set([0, 127, 0, 0, 0, 127, 0, 0, 0, 127, 0, 0]);
  new Uint8Array(data, at + 36, 12).set([10, 20, 30, 40, 10, 20, 30, 40, 10, 20, 30, 40]);
  new Uint8Array(data, at + 48, 12).set([1, 7, 0, 0, 1, 7, 0, 0, 1, 7, 0, 0]);
  new Uint32Array(data, at + 60, 3).set([0, 1, 2]);
  return data;
}

describe("the shapes of houses", () => {
  it("are set down on their ground", () => {
    const { groups, props } = readHouseFile(houseFile([50, 60], "wide", "tile", [["ball", 51, 61, 0.12, 1, 0]]), 3);
    expect([...groups.wide.positions]).toEqual([50, 60, 3, 51, 60, 3, 50, 60, 5]);
    expect([...groups.wide.made.slice(0, 2)]).toEqual([houseKind("tile"), 7]);
    expect(groups.wide.made[10]).toBe(100);
    expect(props).toEqual([["ball", 51, 61, 3.12, 1, 0]]);
  });

  it("are joined into one", () => {
    const parts = [[0, 0], [10, 0]].map((at) => readHouseFile(houseFile(at as Place, "wide"), 0).groups.wide);
    const joined = joinFaces(parts);
    expect([...joined.indices]).toEqual([0, 1, 2, 3, 4, 5]);
    expect(joined.positions[9]).toBe(10);
  });

  it("have a surface for every name the generator may use", () => {
    expect(houseKind("siding brick")).toBe(HOUSE_KINDS.indexOf("siding brick"));
    expect(houseKind("glass")).toBe(HOUSE_KINDS.findIndex((kind) => kind.startsWith("glass")));
    expect(houseKind("something new")).toBe(0);
  });

  it("have plants of finite size, finer close by", () => {
    for (const kind of ["shrub", "ball", "loose", "hedge", "tree", "slender", "conifer", "broad", "flower", "pot", "flower pot", "tall pot", "weed"]) {
      const [near, far] = (["near", "far"] as const).map((detail) => plantShape(kind, detail));
      for (const shape of [near, far]) {
        shape.computeBoundingBox();
        const size = shape.boundingBox!.getSize(new THREE.Vector3());
        expect(size.length(), kind).toBeGreaterThan(0.05);
        expect(size.length(), kind).toBeLessThan(9);
      }
      expect(near.getAttribute("position").count, kind).toBeGreaterThanOrEqual(far.getAttribute("position").count);
    }
  });

  describe("on the scene", () => {
    let asked: string[];
    let shown: Houses;
    const lot = (key: string, x: number, mesh = key) => ({ key, mesh, front: [x, 0] as Place, groundM: 0 });
    beforeEach(() => {
      vi.useFakeTimers();
      asked = [];
      shown = new Houses(async (mesh, part) => {
        asked.push(`${mesh}.${part}`);
        if (mesh === "broken") throw new Error("no such file");
        const x = Number(mesh.split("@")[1] ?? 0);
        return houseFile([x, 0], part === "near" ? "narrow" : "wide", "tile", part === "near" ? [] : [["ball", x, 0, 0, 1, 0]]);
      });
    });
    afterEach(() => {
      shown.dispose();
      vi.useRealTimers();
    });
    const load = () => vi.advanceTimersByTimeAsync(1000);
    const from = async (x: number) => {
      shown.update(new THREE.Vector3(x, 0, 2));
      await load();
    };
    const triangles = () => shown.group.children.filter((child) => !(child instanceof THREE.InstancedMesh))
      .reduce((sum, child) => sum + (child as THREE.Mesh).geometry.index!.count / 3, 0);

    it("stand by the block, and only a changed block is loaded again", async () => {
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("b/0", 200)]);
      await load();
      expect(shown.group.children).toHaveLength(2);
      expect(asked.sort()).toEqual(["a/0.mesh", "a/1.mesh", "b/0.mesh"]);
      asked.length = 0;
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("b/0", 200, "b/0 again")]);
      await load();
      expect(asked).toEqual(["b/0 again.mesh"]);
      shown.sync([lot("b/0", 200, "b/0 again")]);
      expect(shown.group.children).toHaveLength(1);
      shown.sync([]);
      expect(triangles()).toBe(0);
    });

    it("load once for lots that come one after the other", async () => {
      shown.sync([lot("a/0", 0)]);
      await load();
      asked.length = 0;
      shown.sync([lot("a/0", 0), lot("a/1", 5)]);
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("a/2", 9)]);
      expect(triangles()).toBe(1);
      await load();
      expect(asked).toHaveLength(3);
      expect(triangles()).toBe(3);
    });

    it("have their fine parts and plants near the eye alone", async () => {
      shown.sync([lot("a@0/0", 0, "a@0"), lot("b@500/0", 500, "b@500")]);
      await load();
      await from(20);
      expect(asked).toContain("a@0.near");
      expect(asked).not.toContain("b@500.near");
      expect(triangles()).toBe(3);
      const plants = () => shown.group.children.reduce((sum, child) => sum + (child instanceof THREE.InstancedMesh ? child.count : 0), 0);
      expect(plants()).toBe(1);
      await from(55);
      expect(triangles()).toBe(3);
      await from(-900);
      expect(triangles()).toBe(2);
      expect(plants()).toBe(0);
    });

    it("keep the block that stands when a file is gone", async () => {
      const warned = vi.spyOn(console, "warn").mockImplementation(() => undefined);
      shown.sync([lot("a/0", 0)]);
      await load();
      shown.sync([lot("a/0", 0, "broken")]);
      await load();
      expect(triangles()).toBe(1);
      expect(warned).toHaveBeenCalled();
      warned.mockRestore();
    });
  });
});

describe("houses in a saved workspace", () => {
  it("come back from their plan and are gone after a reset", async () => {
    const wasmBinary = await readFile(path.resolve("src/wasm-generated/wire_web_core.wasm"));
    const values = new Map<string, WorkspaceRecord>();
    const cache = () => new WorkspaceCache({
      get: async (key) => values.get(key) ?? null,
      set: async (key, value) => void values.set(key, value),
      remove: async (key) => void values.delete(key)
    });
    const asked: Array<{ plan: unknown; district: string }> = [];
    const answer = { done: true, lots: [{ lot: "a/0", mesh: "m", front: [0, 0] }], openings: [], plan: { "1/a": 1 }, refused: [] };
    vi.stubGlobal("fetch", async (_url: string, init: RequestInit) => {
      asked.push(JSON.parse(init.body as string));
      // Lines do not end where the parts of an answer do.
      const text = `${JSON.stringify({ lot: "a/0", mesh: "m", front: [0, 0] })}\n${JSON.stringify(answer)}\n`;
      return new Response(new ReadableStream({
        start(out) {
          for (const part of [text.slice(0, 9), text.slice(9, 80), text.slice(80)]) out.enqueue(new TextEncoder().encode(part));
          out.close();
        }
      }));
    });
    const begin = async () => {
      const bridge = await WireBridge.create({ wasmBinary });
      const store = new ViewerStore();
      const actions = new ViewerActions(bridge, store, cache());
      actions.initialize();
      await actions.restoreWorkspace();
      return { bridge, actions, houses: () => get(store.value).houses };
    };
    try {
      const first = await begin();
      first.actions.setDistrict("estate");
      first.actions.setHousesBuilt(true);
      await vi.waitFor(() => expect(first.houses().working === null && first.houses().lots.length).toBe(1));
      await first.actions.flushWorkspaceCache();
      first.actions.dispose();
      first.bridge.dispose();

      const second = await begin();
      await vi.waitFor(() => expect(second.houses().lots).toHaveLength(1));
      expect(asked).toHaveLength(2);
      expect(asked[1]).toMatchObject({ plan: { "1/a": 1 }, district: "estate" });
      await second.actions.resetWorkspace();
      expect(second.houses()).toMatchObject({ built: false, plan: null, lots: [], district: "suburb" });
      second.actions.dispose();
      second.bridge.dispose();
    } finally {
      vi.unstubAllGlobals();
    }
  });
});

describe("the development server's way to the generator", () => {
  let folder: string;
  let server: Server;
  let at: string;
  /** A generator that says what a request tells it to. */
  const GENERATOR = `
    const lines = require("node:readline").createInterface({ input: process.stdin });
    let count = 0;
    lines.on("line", (line) => {
      const { say } = JSON.parse(line);
      count += 1;
      if (say === "stop") { console.error("it broke"); process.exit(1); }
      if (say === "stale" && count > 1) { console.log(JSON.stringify({ stale: true })); process.exit(0); }
      console.log(JSON.stringify({ lot: "a/0", process: process.pid }));
      setTimeout(() => console.log(JSON.stringify({ done: true, say, count })), 30);
    });
  `;

  beforeEach(async () => {
    folder = await mkdtemp(path.join(tmpdir(), "houses-"));
    const program = path.join(folder, "generator.cjs");
    await writeFile(program, GENERATOR);
    let handle!: (request: unknown, response: unknown) => void;
    server = createServer((request, response) => {
      request.url = request.url!.replace("/__wire_houses", "");
      handle(request, response);
    });
    const plugin = housesPlugin(folder, [process.execPath, program]);
    (plugin.configureServer as (server: unknown) => void)({
      httpServer: server, middlewares: { use: (_path: string, use: typeof handle) => (handle = use) }
    });
    await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
    at = `http://127.0.0.1:${(server.address() as AddressInfo).port}/__wire_houses`;
  });
  afterEach(async () => {
    server.closeAllConnections();
    await new Promise((resolve) => server.close(resolve));
    await rm(folder, { recursive: true, force: true, maxRetries: 10, retryDelay: 50 });
  });

  const ask = async (say: string) => {
    const response = await fetch(at, { method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify({ say }) });
    return (await response.text()).trim().split("\n").map((line) => JSON.parse(line) as Record<string, unknown>);
  };

  it("passes answers on, one request after the other, from one process", async () => {
    const [first, second] = await Promise.all([ask("one"), ask("two")]);
    expect([first, second].map((answer) => answer.map((line) => Object.keys(line)[0]))).toEqual([["lot", "done"], ["lot", "done"]]);
    expect(new Set([first[1].count, second[1].count])).toEqual(new Set([1, 2]));
    expect(first[0].process).toBe(second[0].process);
  });

  it("starts the generator anew when its code has changed", async () => {
    const [before] = await ask("one");
    const [lot, done] = await ask("stale");
    expect(done).toMatchObject({ done: true, count: 1 });
    expect(lot.process).not.toBe(before.process);
  });

  it("says why the generator stopped and is ready for the next", async () => {
    expect(await ask("stop")).toEqual([{ failed: "it broke" }]);
    expect((await ask("one"))[1]).toMatchObject({ done: true });
  });

  it("serves files of its own making only", async () => {
    const name = "0123456789abcdef0123456789abcdef";
    const { mkdir } = await import("node:fs/promises");
    await mkdir(path.join(folder, "out", "houses"), { recursive: true });
    await writeFile(path.join(folder, "out", "houses", `${name}.mesh`), "shape");
    expect(await (await fetch(`${at}/${name}.mesh`)).text()).toBe("shape");
    for (const other of [`${name}.near`, `${name}.lot`, "..%2f..%2fgenerator.cjs"]) {
      expect((await fetch(`${at}/${other}`)).status, other).toBe(404);
    }
    expect((await fetch(at, { method: "POST", body: "{}" })).status).toBe(404);
  });
});

import { mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { createServer, type Server } from "node:http";
import type { AddressInfo } from "node:net";
import { tmpdir } from "node:os";
import path from "node:path";
import { gzipSync } from "node:zlib";
import { get } from "svelte/store";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { housesPlugin } from "../scripts/houses-plugin";
import { ViewerActionContext } from "../src/actions/context";
import { HouseActions, HOUSES_WAIT_MS } from "../src/actions/house_actions";
import { PoleRowActions } from "../src/actions/pole_row_actions";
import { RoadActions } from "../src/actions/road_actions";
import { WorkspaceActions } from "../src/actions/workspace_actions";
import { SampleActions, sampleIn } from "../src/actions/sample_actions";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import {
  askHouses, depthIn, lotLevels, lotsUnder, markOf, meshAddress, townAreas,
  type District, type HouseAnswer, type HouseOpening, type HouseRequest, type HouseView, type LotRing, type TownArea
} from "../src/houses";
import { isSloped } from "../src/kerb_slopes";
import { joinFaces, readHouseFile } from "../src/render/houseMesh";
import { HOUSE_KINDS, houseKind } from "../src/render/houseSurface";
import { ArrivingBundle, bundled, openHouseFile, packHouse } from "../src/render/housePack";
import { Houses } from "../src/render/houses";
import { plainPlace } from "../src/render/plainHouses";
import { buildPlant, PARTS, sparsePlant, type BuiltPlant } from "../src/render/plantBuild";
import { setViewScale, THIN_LAYER } from "../src/render/thinWire";
import type { Drawings } from "../src/render/together";
import { partsDrawn, Plants, plantShape, readPlant, shareAt, standing, type PlantShape } from "../src/render/plants";
import { DRIVEWAY, ROAD_TEMPLATE_PRESETS } from "../src/road_templates";
import { RESIDENTIAL_STREETS } from "../src/street_kinds";
import { ViewerStore } from "../src/store/viewer";
import { WorkspaceCache, type WorkspaceRecord } from "../src/store/workspace";

type Place = [number, number];
type Edge = { segment: number; side: "left" | "right"; points: Array<[number, number, number]>; along: number[]; pavement: boolean };

const square = (x: number, y: number, long = 10): LotRing => [[x, y], [x + long, y], [x + long, y + long], [x, y + long]];
const AWAY = square(1000, 1000);

/** The house generator as the test answers for it. */
class Maker {
  asked: Array<HouseRequest & { hear: (answer: HouseAnswer) => void; leave: () => void }> = [];
  make = (request: HouseRequest, hear: (answer: HouseAnswer) => void): Promise<void> =>
    new Promise((leave) => this.asked.push({ ...request, hear, leave }));
  get last() {
    return this.asked[this.asked.length - 1];
  }
  sites(sites: Record<string, LotRing>, kept: string[] = []) {
    this.last.hear({ kept, sites: Object.entries(sites).map(([lot, ring]) => ({ lot, ring })) });
  }
  lot(lot: string, mesh = `${lot} first`, ring = AWAY) {
    this.last.hear({ lot, mesh, ring });
  }
  async done(
    lots: string[], openings: HouseOpening[] = [], plan: Record<string, unknown> = { made: this.asked.length }, ring = AWAY, kept: string[] = []
  ) {
    this.last.hear({
      done: true, openings, plan, refused: [], kept, number: `answer ${this.asked.length}`,
      lots: lots.map((lot) => ({ lot, mesh: `${lot} last`, ring }))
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

    it("lowers no kerb of a pavement where only people cross it", () => {
      road([0, 0], [60, 0]);
      section = bridge.roadAddRoadLayoutTemplate(
        ROAD_TEMPLATE_PRESETS.find(({ key }) => key === "urban-two-lane")!.section
      ).roadLayoutTemplateId!;
      road([0, 40], [60, 40]);
      const [street, paved] = [...new Set(edges().map((item) => item.segment))];
      const told = (id: number) => edges().filter((item) => item.segment === id).map((item) => item.pavement);
      expect([told(street), told(paved)]).toEqual([[false, false], [true, true]]);
      // The whole opening where there is one, else the length asked for.
      const lowered = (segment: number) => {
        const [x, y] = edges().find((item) => item.segment === segment && item.side === "left")!.points[0];
        const line = bridge.edgeOpening(x + 22, y, 1)!;
        return Math.abs(line[line.length - 3] - line[0]) > 2;
      };
      for (const [segment, use, lowers] of [
        [street, "people", true], [street, "car", true], [paved, "people", false], [paved, "car", true], [paved, undefined, true]
      ] as const) {
        expect(bridge.setHouseOpenings([[segment, "left", 20, 24, use]], DRIVEWAY)).toMatchObject({ ok: true, leftOut: 0 });
        expect(lowered(segment), `${segment === paved ? "pavement" : "street"} ${use}`).toBe(lowers);
      }
    });

    it("lowers a door and a drive with no room for two ramps between them as one", () => {
      road([0, 0], [60, 0]);
      section = bridge.roadAddRoadLayoutTemplate(
        ROAD_TEMPLATE_PRESETS.find(({ key }) => key === "urban-two-lane")!.section
      ).roadLayoutTemplateId!;
      road([0, 40], [60, 40]);
      const [street, paved] = [...new Set(edges().map((item) => item.segment))];
      const door = 2 * DRIVEWAY.rampM;
      for (const [segment, gap, longM] of [
        [street, 0.01, 4.51], [street, door - 0.1, 4.4 + door], [street, door + 0.5, 3], [paved, 0.01, 3]
      ] as const) {
        expect(bridge.setHouseOpenings(
          [[segment, "left", 23 + gap, 26 + gap, "car"], [segment, "left", 21.5, 23, "people"]], DRIVEWAY
        )).toMatchObject({ ok: true, leftOut: 0 });
        const [x, y] = edges().find((item) => item.segment === segment && item.side === "left")!.points[0];
        const line = bridge.edgeOpening(x + 25, y, 1)!;
        expect(Math.abs(line[line.length - 3] - line[0]), `${segment === paved ? "pavement" : "street"}, ${gap} m`).toBeCloseTo(longM, 1);
      }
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
      expect(now()).toMatchObject({ working: { built: 1, of: 1 } });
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

    it("tells of the ways in on a side of a road once all that face it have answered", async () => {
      road([0, 0], [60, 0]);
      const built = houses.build();
      const entrances = houses.entrances();
      const [{ segment }] = edges();
      const known = () => (["left", "right"] as const).map((side) => entrances.known([segment, side]));
      const sites = [["a/0", "left"], ["a/1", "left"], ["a/2", null]].map(([lot, side]) =>
        ({ lot: lot!, ring: AWAY, front: side === null ? null : [segment, "left"] as [number, "left"] }));
      expect(known()).toEqual([false, false]);
      maker.last.hear({ kept: [], sites });
      expect(known()).toEqual([false, false]);
      maker.last.hear({ kept: [], sites, whole: true });
      expect(known()).toEqual([false, true]);
      let heard = 0;
      const lowers = (near: number) => [0, 1, 2, 3, 4, 5].map((on) => near + on).find((from) => !isSloped([segment, "left", from, from + 4]))!;
      const answer = async (lot: string, from: number) => {
        void entrances.more().then(() => (heard += 1));
        maker.last.hear({ lot, mesh: lot, ring: AWAY, openings: [[segment, "left", from, from + 4]] });
        await settle();
      };
      await answer("a/0", lowers(10));
      expect([heard, ...known()]).toEqual([1, false, true]);
      await answer("a/1", lowers(30));
      expect([heard, ...known()]).toEqual([2, true, true]);
      const lowered = () => edges()[0].along.filter((_, index) => edges()[0].points[index][2] < highest("left") - 0.05);
      expect(lowered()).toEqual([]);
      entrances.lower();
      expect(lowered().some((m) => m > 9 && m < 20) && lowered().some((m) => m > 29 && m < 40)).toBe(true);
      await maker.done(["a/0", "a/1", "a/2"], [[segment, "left", 10, 14]]);
      await built;
      expect(lowered().some((m) => m > 29)).toBe(false);
      await wait();
      expect(maker.asked).toHaveLength(1);
      expect(entrances.gone()).toBe(false);
      houses.clear();
      expect(entrances.gone()).toBe(true);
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

    describe("until they stand", () => {
      const seen = () => now().lots.map(({ key, mesh }) => [key, mesh]);

      it("are plain, and counted as they come", async () => {
        road([0, 0], [60, 0]);
        void houses.build();
        maker.sites({ "a/0": square(10, 5), "a/1": square(20, 5) });
        expect(seen()).toEqual([["a/0", null], ["a/1", null]]);
        expect(now().working).toEqual({ built: 0, of: 2 });
        maker.lot("a/1", "one", square(20, 5));
        expect(seen()).toEqual([["a/0", null], ["a/1", "one"]]);
        expect(now().working).toEqual({ built: 1, of: 2 });
      });

      it("only where the lot is another than before", async () => {
        road([0, 0], [60, 0]);
        void houses.build();
        await maker.done(["a/0", "a/1", "a/2"]);
        road([0, 40], [60, 40]);
        await wait();
        maker.sites({ "a/0": AWAY, "a/1": square(20, 5) });
        expect(seen()).toEqual([["a/0", "a/0 last"], ["a/1", null]]);
        maker.last.hear({ failed: "why" });
        maker.last.leave();
        await settle();
        expect(seen()).toEqual([["a/0", "a/0 last"], ["a/1", null]]);
      });
    });

    describe("under a road", () => {
      const lots = async (...rings: LotRing[]) => {
        void houses.build();
        const keys = rings.map((_, index) => `a/${index}`);
        maker.last.hear({
          done: true, number: "x", kept: [], openings: [], plan: {}, refused: [],
          lots: rings.map((ring, index) => ({ lot: keys[index], mesh: `m${index}`, ring }))
        });
        maker.last.leave();
        await settle();
      };
      const keys = () => now().lots.map(({ key }) => key);

      it("go as soon as it is laid, and do not come back with an answer", async () => {
        road([0, 0], [60, 0]);
        await lots(square(10, 20), square(40, 20));
        expect(keys()).toEqual(["a/0", "a/1"]);
        road([15, 14], [16, 40]);
        expect(keys()).toEqual(["a/1"]);
        await wait();
        maker.sites({ "a/0": square(10, 20), "a/1": square(40, 20) });
        expect(keys()).toEqual(["a/1"]);
        maker.lot("a/0", "m0", square(10, 20));
        await maker.done(["a/0"], [], {}, square(10, 20));
        expect(keys()).toEqual([]);
      });

      it("come back when it is taken back", async () => {
        road([0, 0], [60, 0]);
        await lots(square(10, 20));
        road([15, 14], [16, 40]);
        await wait();
        await maker.done(["a/0"], [], {}, square(10, 20));
        expect(keys()).toEqual([]);
        roads.undoCommitted();
        await wait();
        await maker.done(["a/0"], [], {}, square(10, 20));
        expect(keys()).toEqual(["a/0"]);
      });

      it("are told of while it is being drawn", async () => {
        road([0, 0], [60, 0]);
        await lots(square(10, 20), square(40, 20));
        expect(roads.addViewportPoint([15, 14, 0]).kind).toBe("anchor-accepted");
        roads.previewViewportPoint([16, 40, 0]);
        expect([...now().covered]).toEqual(["a/0"]);
        expect(keys()).toEqual(["a/0", "a/1"]);
        roads.cancelSession();
        expect([...now().covered]).toEqual([]);
      });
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

    it("keeps the blocks that the answer only names", async () => {
      road([0, 0], [60, 0]);
      void houses.build();
      expect(maker.last.after).toBeNull();
      maker.sites({ "1/1l/0": AWAY, "1/2l/0": square(1100, 0) });
      await maker.done(["1/1l/0", "1/2l/0"], [], { "1/1l": "first", "1/2l": "first", "1/3l": "gone" });
      road([0, 40], [60, 40]);
      await wait();
      expect(maker.last.after).toBe("answer 1");
      maker.sites({ "1/2l/0": square(1100, 5), "1/2l/1": AWAY }, ["1/1l"]);
      expect(now().lots.map(({ key, mesh }) => [key, mesh])).toEqual([["1/1l/0", "1/1l/0 last"], ["1/2l/0", null], ["1/2l/1", null]]);
      await maker.done(["1/2l/0"], [], { "1/2l": "second" }, AWAY, ["1/1l"]);
      expect(now().lots.map(({ key }) => key)).toEqual(["1/1l/0", "1/2l/0"]);
      expect(now().plan).toEqual({ "1/1l": "first", "1/2l": "second" });

      road([0, 80], [60, 80]);
      await wait();
      expect(maker.last.after).toBe("answer 2");
      maker.sites({ "1/2l/0": AWAY }, ["1/1l"]);
      maker.last.hear({ failed: "it broke" });
      maker.last.leave();
      await settle();
      road([0, 120], [60, 120]);
      await wait();
      expect(maker.last.after, "not all of the answer came").toBeNull();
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
      houses.restore({ built: true, district: "estate", areas: [], seed: 4, plan: { saved: true } });
      await maker.done(["a/0"]);
      expect(maker.asked).toHaveLength(2);
      expect(maker.last).toMatchObject({ district: "estate", seed: 4, plan: { saved: true } });
      expect(now().lots).toEqual([]);
    });
  });

  // Angles at which the outline of the junction once broke, or began at the wrong road.
  it.each([
    ["urban-two-lane", 60.4], ["urban-two-lane", 118.5], ["one-walk-two-lane", 112.9], ["one-walk-two-lane", 124.8]
  ])("has all three corners where an alley leaves %s at %f degrees", (wide, degrees) => {
    const add = (name: string) => bridge.roadAddRoadLayoutTemplate(
      ROAD_TEMPLATE_PRESETS.find(({ key }) => key === name)!.section
    ).roadLayoutTemplateId!;
    section = add(wide);
    road([-60, 0], [60, 0]);
    const segmentId = ctx.readSnapshot().road.scene.editableSegments[0].id;
    section = add("alley");
    ctx.store.update((current) => ({ ...current, road: { ...current.road, selectedRoadLayoutTemplateId: section } }));
    roads.addViewportPoint([0, 0, 0], { kind: "road", nodeId: 0, segmentId, segmentDistanceM: 60 });
    const turn = degrees * Math.PI / 180;
    expect(roads.addViewportPoint([50 * Math.cos(turn), 50 * Math.sin(turn), 0]).kind).toBe("commit-succeeded");
    expect(JSON.parse(bridge.blockLines()).corners).toHaveLength(3);
  });

  // Each lays a whole town of roads and poles.
  describe("the sample town", { timeout: 20_000 }, () => {
    const open = async (answer: () => Promise<void>) => {
      const sample = new SampleActions(ctx, roads, houses, new PoleRowActions(ctx), new WorkspaceActions(ctx, houses));
      const opened = sample.open("town");
      while (maker.asked.length === 0) await vi.advanceTimersByTimeAsync(1);
      await answer();
      let still = true;
      void opened.finally(() => (still = false));
      while (still) await vi.advanceTimersByTimeAsync(1);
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

    // Three homes in ten face a road under 4 m, by the national housing survey.
    it("has as many narrow streets as a Japanese town", async () => {
      await open(async () => {
        maker.last.hear({ missing: "nowhere" });
        maker.last.leave();
      });
      const { segments } = JSON.parse(bridge.blockLines()) as { segments: Array<{ id: number; width: number }> };
      const width = new Map(segments.map(({ id, width }) => [id, width]));
      const longM = { narrow: 0, all: 0 };
      for (const { segment, side, along } of edges()) {
        if (side !== "left") continue;
        const run = along[along.length - 1];
        longM.all += run;
        if (width.get(segment)! < 3.99) longM.narrow += run;
      }
      expect(longM.narrow / longM.all).toBeGreaterThan(0.3);
      // The houses here have cars, and nothing yet makes a street of houses without.
      expect(Math.min(...width.values())).toBeGreaterThan(2.4);
    });

    it("has roads and poles without the generator", async () => {
      await open(async () => {
        maker.last.hear({ missing: "nowhere" });
        maker.last.leave();
      });
      expect(ctx.readSnapshot().poles.length).toBeGreaterThan(30);
      expect(now().error).toContain("nowhere");
    });

    it("opens as a view, on a fair day with the panels closed", async () => {
      await open(() => maker.done(["a/0"]));
      expect(ctx.readSnapshot()).toMatchObject({
        weather: "fair", showLeftPanel: false, showRightPanel: false, showGroundGrid: false, showBackboneOverlay: false
      });
    });

    it("says what it is doing and draws between one road and the next", async () => {
      // As on a machine that takes a second for every road.
      let clock = 0;
      const now = vi.spyOn(performance, "now").mockImplementation(() => (clock += 1001));
      const seen: string[] = [];
      let polesAt = 0;
      let mostAtOnce = 0;
      const stop = ctx.store.value.subscribe(({ laying, poles }) => {
        const step = laying === null ? "" : laying.what === "poles" ? `${laying.done}/${laying.of}` : laying.what;
        if (step !== seen[seen.length - 1]) {
          seen.push(step);
          mostAtOnce = Math.max(mostAtOnce, poles.length - polesAt);
          polesAt = poles.length;
        }
      });
      await open(() => maker.done(["a/0"]));
      stop();
      now.mockRestore();
      const roadsWithEdges = new Set(edges().map(({ segment }) => segment)).size;
      expect(seen.slice(0, 4)).toEqual(["", "streets", "", `0/${roadsWithEdges}`]);
      expect(seen[seen.length - 1]).toBe("");
      expect(mostAtOnce).toBeLessThan(ctx.readSnapshot().poles.length / 4);
    });

    it.each(["clear", "dispose"] as const)("lays no more poles for a town after %s while it waited", async (end) => {
      const opened = new SampleActions(ctx, roads, houses, new PoleRowActions(ctx), new WorkspaceActions(ctx, houses)).open("town");
      while (maker.asked.length === 0) await vi.advanceTimersByTimeAsync(1);
      maker.last.hear({ kept: [], whole: true, sites: edges().map(({ segment, side }, index) =>
        ({ lot: `a/${index}`, ring: AWAY, front: [segment, side] as [number, "left" | "right"] })) });
      await vi.advanceTimersByTimeAsync(100);
      expect(ctx.readSnapshot().laying).toMatchObject({ what: "poles", done: 0, waiting: true });
      houses[end]();
      await vi.advanceTimersByTimeAsync(100);
      expect(ctx.readSnapshot().laying).toBeNull();
      maker.last.leave();
      await opened;
      expect(ctx.readSnapshot().poles).toEqual([]);
    });

    it("goes on laying poles after a road is taken away in between", async () => {
      await open(async () => {
        const [{ segment }] = edges();
        ctx.store.value.subscribe(({ laying }) => {
          if (laying?.what === "poles" && laying.done === 1) queueMicrotask(() => ctx.bridge.roadDeleteSegment(segment));
        });
        await maker.done(["a/0"]);
      });
      expect(ctx.readSnapshot().poles.length).toBeGreaterThan(30);
      expect(ctx.readSnapshot().laying).toBeNull();
      expect(ctx.readSnapshot().lastCommitFailure).toBeNull();
    });

    it.each([1, 2, 3, 4, 7, 8])("has a corner wherever two of its edges meet, laid from %i", (seed) => {
      type End = [number, "start" | "end", "left" | "right"];
      const area = { outline: [[-40, -135], [120, -115], [185, -10], [130, 110], [-60, 135], [-175, -70]] as [number, number][], beyondM: 45 };
      roads.layStreets(area, seed, RESIDENTIAL_STREETS);
      const lines = JSON.parse(bridge.blockLines()) as {
        segments: Array<{ id: number; nodes: [number, number] }>; edges: Edge[]; corners: Array<{ from: End; to: End }>;
      };
      const met = new Map<number, number>();
      for (const node of lines.segments.flatMap(({ nodes }) => nodes)) met.set(node, (met.get(node) ?? 0) + 1);
      const nodes = new Map(lines.segments.map((segment) => [segment.id, segment.nodes]));
      const joined = new Set(lines.corners.flatMap(({ from, to }) => [from.join(), to.join()]));
      const loose = lines.edges.flatMap(({ segment, side }) => (["start", "end"] as const)
        .filter((end) => met.get(nodes.get(segment)![end === "start" ? 0 : 1])! > 1)
        .map((end) => [segment, end, side].join())
        .filter((end) => !joined.has(end)));
      expect(loose).toEqual([]);
    });

    it("is one town that differs by degrees from place to place", async () => {
      await open(() => maker.done(["a/0"]));
      const { areas } = maker.last;
      expect(new Set(areas.map(({ like }) => like))).toEqual(new Set(["suburb"]));
      expect(new Set(areas.map(({ lot }) => lot)).size).toBeGreaterThan(1);
      expect(now().areas).toEqual(areas);
      const width = ({ segment, points: [[x, y]] }: Edge) => Math.min(...edges()
        .filter((other) => other.segment === segment && other.side === "right")
        .flatMap(({ points }) => points.map(([bx, by]) => Math.hypot(bx - x, by - y))));
      const widths = new Set(edges().filter(({ side }) => side === "left").map((item) => width(item).toFixed(1)));
      expect(widths.size).toBeGreaterThanOrEqual(5);
    });

    it("becomes all of one kind when one is chosen", async () => {
      await open(() => maker.done(["a/0"]));
      void houses.setDistrict("suburb");
      expect(maker.last).toMatchObject({ district: "suburb", areas: [], plan: null });
    });

    it("does not build over roads that are there", async () => {
      road([0, 0], [60, 0]);
      await new SampleActions(ctx, roads, houses, new PoleRowActions(ctx), new WorkspaceActions(ctx, houses)).open("town");
      expect(ctx.readSnapshot().road.scene.segmentCount).toBe(1);
      expect(maker.asked).toHaveLength(0);
    });
  });
});

describe("parts of a town", () => {
  const area = (like: District, x: number, size = 100): TownArea => ({ like, outline: [[x, 0], [x + size, 0], [x + size, size], [x, size]] });
  it("put the newest first and drop what it covers", () => {
    const old = [area("suburb", 0), area("estate", 200)];
    expect(townAreas(old, [])).toEqual(old);
    expect(townAreas(old, [area("inner", 20)])).toEqual([area("inner", 20), area("estate", 200)]);
    expect(townAreas(old, [area("inner", 90)])).toEqual([area("inner", 90), ...old]);
  });
});

describe("a lot that a road runs into", () => {
  const lot = (ring: LotRing, groundM = 0) => ({ key: "a/0", mesh: null, ring, groundM });
  it.each([
    ["through it", [[-5, 5, 0], [15, 5, 0]], true],
    ["along its edge", [[-5, 0, 0], [15, 0, 0]], false],
    ["a hand's breadth inside its edge", [[-5, 0.2, 0], [15, 0.2, 0]], false],
    ["past it", [[-5, -3, 0], [15, -3, 0]], false],
    ["over it on piers", [[-5, 5, 7], [15, 5, 7]], true],
    ["under it in a tunnel", [[-5, 5, -7], [15, 5, -7]], false]
  ] as Array<[string, Array<[number, number, number]>, boolean]>)("%s", (_name, line, taken) => {
    expect(lotsUnder([lot(square(0, 0))], [line]).size).toBe(taken ? 1 : 0);
  });

  it("is found however many there are", () => {
    const lots = Array.from({ length: 40000 }, (_, index) => ({ ...lot(square((index % 200) * 12, Math.floor(index / 200) * 12)), key: `a/${index}` }));
    const began = performance.now();
    expect(lotsUnder(lots, [[[0, 5, 0], [2400, 5, 0]]]).size).toBe(200);
    expect(performance.now() - began).toBeLessThan(1000);
  });
});

describe("a plain house", () => {
  it.each([
    ["a square lot", square(0, 0, 12), true],
    ["a slanting lot", [[0, 0], [12, 0], [16, 14], [2, 13]], true],
    ["an L", [[0, 0], [4, 0], [4, 12], [16, 12], [16, 22], [0, 22]], true],
    ["a sliver", [[0, 0], [20, 0], [20, 3]], false]
  ] as Array<[string, LotRing, boolean]>)("stands within %s", (_name, ring, stands) => {
    const place = plainPlace(ring);
    expect(place !== null).toBe(stands);
    if (place === null) return;
    const [cos, sin] = [Math.cos(place.turn), Math.sin(place.turn)];
    for (const u of [-0.5, 0, 0.5]) {
      for (const v of [-0.5, 0, 0.5]) {
        const [x, y] = [u * place.widthM, v * place.depthM];
        expect(depthIn(ring, place.middle[0] + x * cos - y * sin, place.middle[1] + x * sin + y * cos)).toBeGreaterThan(0.3);
      }
    }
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

  it("is that of the nearest edge, however far that is", () => {
    let state = 7;
    const chance = () => (state = (state * 16807) % 2147483647) / 2147483647;
    const edges = Array.from({ length: 60 }, (_, height) => {
      const [x, y, turn, long] = [chance() * 900, chance() * 900, chance() * 7, 5 + chance() * 200];
      return { points: [[x, y, height], [x + Math.cos(turn) * long, y + Math.sin(turn) * long, height]] as Array<[number, number, number]> };
    });
    const levelAt = lotLevels(JSON.stringify({ edges }), 0);
    for (let index = 0; index < 200; index += 1) {
      const [x, y] = [chance() * 1500 - 300, chance() * 1500 - 300];
      const away = edges.map(({ points: [[ax, ay], [bx, by]] }) => {
        const [dx, dy] = [bx - ax, by - ay];
        const part = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)));
        return Math.hypot(ax + dx * part - x, ay + dy * part - y);
      });
      expect(levelAt([x, y]) + 0.11).toBeCloseTo(away.indexOf(Math.min(...away)), 6);
    }
  });

  it("is that of the plain where there is no edge", () => {
    expect(lotLevels('{"edges":[]}', 0.05)([0, 0])).toBe(0);
  });
});

/** A file as tools/houses/mesh.py writes it, with one triangle. */
function houseFile(origin: Place, group: "big" | "narrow" | "clear", kind = "tile", props: unknown[] = []): ArrayBuffer {
  const groups = { big: [0, 0], narrow: [0, 0], clear: [0, 0], [group]: [3, 3] };
  let head = JSON.stringify({ origin, scale: 0.01, kinds: ["mortar", kind], props, plants: props.length > 0 ? { "azalea 1": "file" } : {}, groups });
  head += " ".repeat((4 - (head.length % 4)) % 4);
  const text = new TextEncoder().encode(head);
  const data = new ArrayBuffer(4 + text.length + 3 * 24 + 12);
  new DataView(data).setUint32(0, text.length, true);
  new Uint8Array(data, 4).set(text);
  const at = 4 + text.length;
  new Int16Array(data, at, 12).set([0, 0, 0, 0, 100, 0, 0, 0, 0, 0, 200, 0]);
  new Int8Array(data, at + 24, 12).set([0, 127, 0, 0, 0, 127, 0, 0, 0, 127, 0, 0]);
  new Uint8Array(data, at + 36, 12).set([10, 20, 30, 40, 10, 20, 30, 40, 10, 20, 30, 40]);
  new Uint8Array(data, at + 48, 12).set([1, 7, 12, 90, 1, 7, 12, 90, 1, 7, 12, 90]);
  new Int16Array(data, at + 60, 6).set([5, 6, 1005, 6, 5, 2006]);
  new Uint32Array(data, at + 72, 3).set([0, 1, 2]);
  return data;
}

/** A file as tools/houses/plants.py writes it: a trunk, a twig and some leaves one centimetre long. */
function plantFile(leaves = 64): ArrayBuffer {
  let head = JSON.stringify({
    height: 1, leaves, unit: 0.0002, blades: [[[0, -1], [0.7, -0.5], [1, 0], [0.7, 0.5], [0, 1]]],
    stems: [["#806040", [[0, 0, 0], [0, 0, 1]], [0.05, 0.04], 4], ["#806040", [[0, 0, 0], [0.2, 0, 1]], [0.005, 0.004], 4]], fruits: []
  });
  head += " ".repeat((4 - (head.length % 4)) % 4);
  const text = new TextEncoder().encode(head);
  const data = new ArrayBuffer(4 + text.length + leaves * 26);
  new DataView(data).setUint32(0, text.length, true);
  new Uint8Array(data, 4).set(text);
  const rows = new Int16Array(data, 4 + text.length, leaves * 10);
  for (let leaf = 0; leaf < leaves; leaf += 1) rows.set([leaf, 0, 2500, 0, 0, 25, 10, 0, 0, 0], leaf * 10);
  new Int8Array(data, 4 + text.length + leaves * 20, leaves * 3).fill(70);
  new Uint8Array(data, 4 + text.length + leaves * 23, leaves * 3).fill(120);
  return data;
}

describe("the shapes of houses", () => {
  it("are set down on their ground", () => {
    const { groups, props } = readHouseFile(houseFile([50, 60], "big", "tile", [["azalea 1", 51, 61, 0.12, 1, 0, 0.1]]), 3);
    expect([...groups.big.positions]).toEqual([50, 60, 3, 51, 60, 3, 50, 60, 5]);
    expect([...groups.big.made.slice(0, 2)]).toEqual([houseKind("tile"), 7]);
    expect([...groups.big.made.slice(10, 12)]).toEqual([100, 90]);
    expect([...groups.big.laid]).toEqual([5, 6, 12, 0, 1005, 6, 12, 0, 5, 2006, 12, 0]);
    expect(props).toEqual([["azalea 1", 51, 61, 3.12, 1, 0, 0.1]]);
  });

  it("are painted in their own colour where the generator gives none", () => {
    const paintOf = (kind: string) => [...readHouseFile(houseFile([0, 0], "big", kind), 0).groups.big.paint.slice(0, 4)];
    expect(paintOf("tile")).toEqual([10, 20, 30, 40]);
    const [r, g, b, grime] = paintOf("soil earth");
    expect([r > g, g > b, r < 150, b > 60, grime]).toEqual([true, true, true, true, 40]);
  });

  it("are joined into one", () => {
    const parts = [[0, 0], [10, 0]].map((at) => readHouseFile(houseFile(at as Place, "big"), 0).groups.big);
    const joined = joinFaces(parts);
    expect([...joined.indices]).toEqual([0, 1, 2, 3, 4, 5]);
    expect(joined.positions[9]).toBe(10);
  });

  it("have a surface for every name the generator may use", () => {
    expect(houseKind("siding brick")).toBe(HOUSE_KINDS.indexOf("siding brick"));
    expect(houseKind("glass")).toBe(HOUSE_KINDS.findIndex((kind) => kind.startsWith("glass")));
    expect(houseKind("something new")).toBe(0);
  });

  it("have plants that lose leaves with the distance and never their trunk", () => {
    const { plain, outlined, leafM } = readPlant(plantFile());
    expect(leafM).toBeCloseTo(0.01);
    const trunk = 4 * 2;
    const order = plain.geometry.getAttribute("leaf");
    const corners = plain.geometry.index!.array;
    const drawnAt = (level: number) => {
      const parts = partsDrawn(plain, PARTS.map((_, at) => at === level ? 3 : 0));
      expect(new Set(parts.map(([, , copies]) => copies))).toEqual(new Set([3]));
      return parts.flatMap(([start, count]) => [...corners.slice(start, start + count)]);
    };
    const drawn = PARTS.map((_, level) => drawnAt(level));
    PARTS.forEach((part, level) => {
      const leaves = Math.ceil(64 * part);
      expect([level, drawn[level].length / 3]).toEqual([level, (part > 0.4 ? 2 : 1) * trunk + leaves * 2]);
      expect(Math.max(...drawn[level].map((corner) => order.getW(corner)))).toBeLessThan(32767 * part);
      // The leaves left are the first ones of the more detailed shape, so that none comes back or moves.
      if (level > 0) expect(drawn[level - 1]).toEqual(expect.arrayContaining(drawn[level]));
    });
    const whole = partsDrawn(outlined()!, PARTS.map((_, level) => level === 0 ? 1 : 0)).reduce((sum, [, count]) => sum + count, 0);
    expect(whole / 3).toBe(2 * trunk + 64 * 6);
  });

  it("have plants of one kind drawn at once, each with the leaves for its distance", () => {
    const { plain } = readPlant(plantFile());
    const counts = PARTS.map((_, level) => [2, 0, 0, 1, 0, 0, 0, 4, 0, 0, 0][level]);
    for (const share of [1, 0.25]) {
      const parts = partsDrawn(plain, counts, share);
      const perPlant = Array.from({ length: 7 }, () => 0);
      for (const [, count, copies] of parts) for (let copy = 0; copy < copies; copy += 1) perPlant[copy] += count / 3;
      const own = (level: number) => (PARTS[level] > 0.4 ? 16 : 8) + Math.ceil(2 * Math.ceil(64 * PARTS[level]) * share);
      expect(perPlant).toEqual([0, 0, 3, 7, 7, 7, 7].map(own));
      expect(parts.length).toBeLessThanOrEqual(4);
    }
    expect(partsDrawn(plain, PARTS.map(() => 0))).toEqual([]);
  });

  it.each([[100, false], [6000, true]])("have %i plants with no more leaves than the town may take", async (count, coarser) => {
    let clock = 0;
    const now = vi.spyOn(performance, "now").mockImplementation(() => (clock += 1));
    setViewScale(new THREE.PerspectiveCamera(48, 0.5), 920, 1);
    const plants = new Plants(async () => plantFile(), () => undefined);
    try {
      plants.want({ bush: "bush" }, true);
      await vi.waitFor(() => expect((plants as unknown as { shapes: Map<string, unknown> }).shapes.get("bush")).not.toBe("loading"));
      const lot = Array.from({ length: count }, (_, at) => standing(["bush", 6 + (at % 50) * 0.001, 0, 0, 8, 0, 0]));
      const eye = new THREE.Vector3();
      const faces = () => (plants.meshes.children as THREE.InstancedMesh[]).filter(({ visible }) => visible)
        .flatMap(({ userData }) => (userData.drawings as Drawings).seen.parts).reduce((sum, [, corners, copies]) => sum + corners * copies / 3, 0);
      plants.update(eye, 0, [{ plants: lot, awayM: 6 }]);
      plants.see(eye);
      const first = faces();
      for (let frame = 0; frame < 2000; frame += 1) plants.see(eye);
      expect(first).toBe(count * (16 + 2 * 64));
      if (coarser) expect(faces()).toBeLessThan(0.6 * first);
      else expect(faces()).toBe(first);
    } finally {
      now.mockRestore();
      plants.dispose();
    }
  });

  it("have plants that are seen without their outlines until these are made", async () => {
    let finish = (_: BuiltPlant) => {};
    let grown = 0;
    const file = plantFile();
    const { plain, outlined } = plantShape(buildPlant(file, false), () => new Promise((resolve) => { finish = resolve; }), () => { grown += 1; });
    expect(outlined()).toBeUndefined();
    finish(buildPlant(file, true));
    await Promise.resolve().then(() => undefined);
    expect(grown).toBe(1);
    expect(outlined()!.ends[0]).toBeGreaterThan(plain.ends[0]);
  });

  it("have sparse plants that look from afar as the whole ones do", () => {
    const [whole, sparse] = [plantFile(), sparsePlant(plantFile())].map(readPlant);
    expect(sparse.height).toBe(whole.height);
    const pixelM = 0.001;
    for (const awayM of [3, 10, 100]) {
      const [all, few] = [whole, sparse].map(({ leafM }) => shareAt(leafM, awayM, pixelM));
      if (all > 0.03) expect(few * 0.25).toBeCloseTo(Math.min(all, 0.25), 2);
    }
    const leaves = ({ plain: { geometry: { index, attributes }, ends, leavesFrom } }: PlantShape) => {
      const from = index!.getX(leavesFrom);
      return { count: (ends[0] - leavesFrom) / 6, long: attributes.position.getZ(from + 2), at: attributes.leaf.getX(from) };
    };
    expect(leaves(sparse).count).toBe(leaves(whole).count / 4);
    expect(leaves(sparse).at).toBe(leaves(whole).at);
    expect(leaves(sparse).long / leaves(whole).long).toBeCloseTo(0.25 ** -0.35, 1);
  });

  it("have plants whose leaves go steadily", () => {
    const pixelM = 0.001;
    const shares = Array.from({ length: 300 }, (_, awayM) => shareAt(0.05, awayM, pixelM));
    expect(shares[4]).toBe(1);
    expect(shares.at(-1)).toBeGreaterThan(0);
    shares.slice(1).forEach((share, at) => {
      expect(share).toBeLessThanOrEqual(shares[at]);
      expect(share).toBeGreaterThan(shares[at] * 0.6);
    });
  });

  it("have plants that lean before they are turned", () => {
    const { matrix } = standing(["azalea 1", 5, 6, 1, 2, Math.PI / 2, Math.PI / 2]);
    const top = new THREE.Vector3(0, 0, 1).applyMatrix4(matrix);
    [7, 6, 1].forEach((value, axis) => expect(top.getComponent(axis)).toBeCloseTo(value));
  });

  describe("on the scene", () => {
    let asked: string[];
    let shown: Houses;
    const lot = (key: string, x: number, mesh: string | null = key) => ({ key, mesh, ring: square(x, 0), groundM: 0 });
    beforeEach(() => {
      vi.useFakeTimers();
      asked = [];
      shown = new Houses(async (mesh, part) => {
        if (part === "plant" || part === "sparse") return plantFile();
        if (part !== "rough") asked.push(`${mesh}.${part}`);
        if (mesh === "broken") throw new Error("no such file");
        const x = Number(mesh.split("@")[1] ?? 0);
        return houseFile([x, 0], "big", "tile", [["azalea 1", x, 0, 0, 1, 0, 0]]);
      });
    });
    afterEach(() => {
      shown.dispose();
      vi.useRealTimers();
    });
    const load = () => vi.advanceTimersByTimeAsync(1000);
    const from = async (x: number) => {
      // The view goes on being drawn after it has come to rest.
      for (let look = 0; look < 2; look += 1) {
        shown.update(new THREE.Vector3(x, 0, 2));
        await load();
      }
    };
    const meshes = () => shown.group.children.filter((child): child is THREE.Mesh => child instanceof THREE.Mesh && !(child instanceof THREE.InstancedMesh) && child.visible);
    const triangles = () => meshes().reduce((sum, { geometry }) => {
      const at = geometry.index!.array;
      return sum + Array.from({ length: at.length / 3 }, (_, index) => at[index * 3] !== at[index * 3 + 1]).filter(Boolean).length;
    }, 0);
    const plain = () => shown.plain.group.children.reduce((sum, child) => sum + (child instanceof THREE.InstancedMesh ? child.count / 2 : 0), 0);

    it("stand by the block, and only a changed block is loaded again", async () => {
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("b/0", 200)]);
      await load();
      expect(triangles()).toBe(3);
      expect(asked.sort()).toEqual(["a/0.far", "a/1.far", "b/0.far"]);
      asked.length = 0;
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("b/0", 200, "b/0 again")]);
      await load();
      expect(asked).toEqual(["b/0 again.far"]);
      shown.sync([lot("b/0", 200, "b/0 again")]);
      expect(triangles()).toBe(1);
      shown.sync([]);
      expect(triangles()).toBe(0);
    });

    it("are sent to the card one in a frame, before they come into view", async () => {
      shown.sync(Array.from({ length: 5 }, (_, at) => lot(`${at}/0`, 200 * at)));
      await load();
      const sent: THREE.Mesh[] = [];
      for (let frame = 0; frame < 8; frame += 1) {
        shown.see(new THREE.Vector3());
        const sending = meshes().filter(({ frustumCulled }) => !frustumCulled);
        expect(sending.length).toBeLessThan(2);
        for (const { geometry } of sending) {
          for (const attribute of Object.values(geometry.attributes)) (attribute as THREE.BufferAttribute).onUploadCallback();
        }
        sent.push(...sending);
      }
      expect(new Set(sent)).toEqual(new Set(meshes()));
      expect(sent).toHaveLength(5);
    });

    it("are drawn the nearest first where all of them are here already", async () => {
      shown.update(new THREE.Vector3(600, 0, 2));
      shown.sync([lot("a/0", 0), lot("b/0", 300), lot("c/0", 600)]);
      await load();
      expect(asked.slice(0, 3)).toEqual(["c/0.far", "b/0.far", "a/0.far"]);
    });

    it("load once for lots that come one after the other", async () => {
      shown.sync([lot("a/0", 0)]);
      await load();
      asked.length = 0;
      shown.sync([lot("a/0", 0), lot("a/1", 5)]);
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("a/2", 9)]);
      expect([triangles(), plain()]).toEqual([1, 0]);
      await load();
      expect([asked.length, plain()]).toEqual([3, 0]);
      expect(triangles()).toBe(3);
    });

    it("are not loaded while the view swings past them, and are once it rests", async () => {
      shown.sync([lot("a/0", 0), lot("b/0", 400)]);
      await from(1000);
      asked.length = 0;
      for (let x = 900; x >= 0; x -= 60) {
        shown.update(new THREE.Vector3(x, 0, 2));
        await vi.advanceTimersByTimeAsync(100);
      }
      expect(asked).toEqual([]);
      await from(0);
      await from(0);
      expect(asked.sort()).toEqual(["a/0.mesh", "a/0.mid", "a/0.near"]);
    });

    it("stand by themselves until their block is whole", async () => {
      const drawn = () => meshes().length;
      shown.sync([lot("a/0", 0), lot("a/1", 5, null), lot("a/2", 9, null)]);
      await load();
      expect([triangles(), plain(), drawn()]).toEqual([1, 2, 1]);
      shown.sync([lot("a/0", 0), lot("a/1", 5), lot("a/2", 9, null)]);
      await load();
      expect([triangles(), plain(), drawn()]).toEqual([2, 1, 2]);
      expect(asked).toEqual(["a/0.far", "a/1.far"]);
      shown.sync([lot("a/0", 0, "a/0 again"), lot("a/1", 5), lot("a/2", 9, null)]);
      await load();
      expect([triangles(), plain()]).toEqual([2, 1]);
      shown.sync([lot("a/0", 0, "a/0 again"), lot("a/1", 5), lot("a/2", 9)]);
      await load();
      expect([triangles(), plain(), drawn()]).toEqual([3, 0, 1]);
      shown.sync([lot("a/0", 0, "a/0 again"), lot("a/1", 5, "a/1 again"), lot("a/2", 9, null)]);
      await vi.advanceTimersByTimeAsync(200);
      shown.sync([]);
      await load();
      expect(drawn()).toBe(0);
    });

    it("give way to a plain one that a road covers, and come back", async () => {
      shown.sync([lot("a@0/0", 0, "a@0"), lot("a@0/1", 5, "a@5")]);
      await load();
      await from(3);
      const drawn = triangles();
      asked.length = 0;
      shown.sync([lot("a@0/0", 0, "a@0"), lot("a@0/1", 5, "a@5")], new Set(["a@0/1"]));
      expect(plain()).toBe(1);
      expect(triangles()).toBe(drawn - 1);
      shown.sync([lot("a@0/0", 0, "a@0"), lot("a@0/1", 5, "a@5")]);
      expect([triangles(), plain()]).toEqual([drawn, 0]);
      await load();
      expect(asked).toEqual([]);
    });

    it("are gone at once from a lot that is no more", async () => {
      shown.sync([lot("a/0", 0), lot("a/1", 5)]);
      await load();
      shown.sync([lot("a/0", 0), lot("a/2", 20, null)]);
      expect([triangles(), plain()]).toEqual([1, 1]);
    });

    it("are in the finest shape for their distance, and never plain again", async () => {
      const lots = [lot("a@0/0", 0, "a@0"), lot("a@0/1", 60, "a@60"), lot("b@200/0", 200, "b@200"), lot("c@900/0", 900, "c@900")];
      shown.sync(lots);
      await load();
      expect(asked.sort()).toEqual(["a@0.far", "a@60.far", "b@200.far", "c@900.far"]);
      const plants = () => shown.plants.meshes.children.reduce((sum, child) => sum + (child as THREE.InstancedMesh).count, 0);
      // From the eye at x: what is asked for on the way there. Shapes go at 1.4 times the distance they come at.
      for (const [x, files] of [
        [-88, ["a@0.mid", "a@60.mid"]], [-40, ["a@0.near"]], [-60, []], [-75, []], [-40, ["a@0.near"]],
        [-15, ["a@0.mesh"]], [-28, []], [-36, []], [-15, ["a@0.mesh"]], [20, ["a@60.near"]], [45, ["a@60.mesh"]],
        [115, ["b@200.mid"]], [160, ["b@200.near"]], [245, []], [255, []], [245, []],
        [20, ["a@0.mesh", "a@0.mid", "a@0.near", "a@60.mid", "a@60.near"]]
      ] as Array<[number, string[]]>) {
        asked.length = 0;
        await from(x);
        expect([x, asked.sort(), triangles(), plain()]).toEqual([x, files, 4, 0]);
      }
      expect(plants()).toBeGreaterThan(0);
      shown.sync(lots, new Set(["a@0/0"]));
      expect([triangles(), plain()]).toEqual([3, 1]);
      shown.sync(lots);
      expect([triangles(), plain()]).toEqual([4, 0]);
    });

    it("have their glass drawn after the corners are dark, or the dark behind would lie over it", async () => {
      for (const [group, late] of [["big", false], ["narrow", false], ["clear", true]] as const) {
        shown.dispose();
        shown = new Houses(async () => houseFile([0, 0], group));
        shown.sync([lot("a/0", 0)]);
        await from(5);
        const drawn = new Set<boolean>();
        shown.group.traverse((mesh) => {
          if (mesh instanceof THREE.Mesh && [shown.solid, shown.fine, shown.clear].includes(mesh.material)) drawn.add(mesh.layers.isEnabled(THIN_LAYER));
        });
        expect([group, [...drawn]]).toEqual([group, [late]]);
      }
    });

    it("stay coarse where the finer file is gone", async () => {
      shown.dispose();
      const warned = vi.spyOn(console, "warn").mockImplementation(() => undefined);
      shown = new Houses(async (_, part) => {
        if (part === "mesh") throw new Error("no such file");
        return part === "plant" || part === "sparse" ? plantFile() : houseFile([0, 0], "big");
      });
      shown.sync([lot("a/0", 0)]);
      await from(5);
      expect([triangles(), plain()]).toEqual([1, 0]);
      expect(warned).toHaveBeenCalled();
      warned.mockRestore();
    });

    it("come a few at a time, the roughest first and the nearest block before others", async () => {
      shown.dispose();
      const files: string[] = [];
      const ready: Array<() => void> = [];
      shown = new Houses(async (mesh, part) => {
        if (part === "plant" || part === "sparse") return plantFile();
        files.push(`${mesh}.${part}`);
        await new Promise<void>((resolve) => ready.push(resolve));
        return houseFile([0, 0], "big");
      });
      const block = (name: string, x: number) => Array.from({ length: 10 }, (_, index) => lot(`${name}/${index}`, x + index * 5, `${name}${index}`));
      shown.update(new THREE.Vector3(1000, 0, 2));
      shown.sync([...block("far", 0), ...block("mid", 500), ...block("near", 1000)]);
      await load();
      expect(files.length).toBe(8);
      while (ready.length > 0) {
        ready.shift()!();
        await vi.advanceTimersByTimeAsync(0);
      }
      const rough = files.filter((name) => name.endsWith(".rough"));
      expect(rough.length).toBe(30);
      expect(files.slice(0, 30)).toEqual(rough);
      // Once every lot has a shape the near ones get theirs as built, without waiting for all that are further off.
      expect(files.slice(30).findIndex((name) => name.endsWith(".mesh"))).toBeLessThan(9);
      expect(files.slice(0, 10).every((name) => name.startsWith("near"))).toBe(true);
      expect(files.slice(10, 20).every((name) => name.startsWith("mid"))).toBe(true);
      expect(plain()).toBe(0);
    });

    it("stand roughly before any other shape is there, and never as another house", async () => {
      shown.dispose();
      const ready = new Map<string, () => void>();
      shown = new Houses(async (mesh, part) => {
        if (part === "plant" || part === "sparse") return plantFile();
        await new Promise<void>((resolve) => ready.set(part, resolve));
        if (mesh === "broken") throw new Error("no such file");
        return houseFile([0, 0], "big", "tile", [["azalea 1", 0, 0, 0, 1, 0, 0]]);
      });
      const state = () => [triangles(), plain(), shown.coming, [...shown.standing]];
      shown.sync([lot("a/0", 0), lot("b/0", 200, null)]);
      expect(state()).toEqual([0, 1, 1, []]);
      await load();
      expect(state()).toEqual([0, 1, 1, []]);
      ready.get("rough")!();
      await load();
      expect(state()).toEqual([1, 1, 0, ["a/0"]]);
      expect(shown.plants.meshes.children).toEqual([]);
      const before = shown.standing;
      ready.get("far")!();
      await load();
      await from(0);
      expect(state()).toEqual([1, 1, 0, ["a/0"]]);
      expect(shown.standing).toBe(before);
      expect(shown.plants.meshes.children.length).toBeGreaterThan(0);
      const warned = vi.spyOn(console, "warn").mockImplementation(() => undefined);
      shown.sync([lot("a/0", 0, "broken"), lot("b/0", 200, null)]);
      await load();
      for (const part of ["rough", "far"]) {
        expect(state()).toEqual([0, 1, 1, []]);
        ready.get(part)!();
        await load();
      }
      expect(state()).toEqual([0, 2, 0, []]);
      warned.mockRestore();
    });

    it("come back after the card has lost them", async () => {
      shown.sync([lot("a/0", 0), lot("a/1", 5)]);
      await load();
      await from(0);
      await from(0);
      const held = () => shown.group.children.filter((child): child is THREE.Mesh => child instanceof THREE.Mesh)
        .map(({ geometry }) => geometry.attributes.position.array.length);
      const before = [triangles(), held().length];
      for (const child of shown.group.children) child.traverse((each) => {
        if (each instanceof THREE.Mesh) for (const attribute of Object.values(each.geometry.attributes)) (attribute as THREE.BufferAttribute).onUploadCallback();
      });
      expect(held().some((length) => length > 0)).toBe(false);
      shown.drawAgain();
      await load();
      await from(0);
      await from(0);
      expect([triangles(), held().length]).toEqual(before);
      expect(held().every((length) => length > 0)).toBe(true);
    });

    it("give way to a plain one when a file is gone", async () => {
      const warned = vi.spyOn(console, "warn").mockImplementation(() => undefined);
      shown.sync([lot("a/0", 0)]);
      await load();
      shown.sync([lot("a/0", 0, "broken")]);
      await load();
      expect([triangles(), plain()]).toEqual([0, 1]);
      expect(warned).toHaveBeenCalled();
      warned.mockRestore();
    });
  });
});

describe("the files of the published page", () => {
  const pack = async (data: Uint8Array) => openHouseFile(new Blob([new Uint8Array(gzipSync(data))]), "mesh");

  it("come out as they went in", async () => {
    for (const group of ["big", "narrow"] as const) {
      const file = new Uint8Array(houseFile([3, -4], group, "tile", [["azalea 1", 1, 2, 0, 1, 0, 0]]));
      const packed = packHouse(file);
      expect(packed).not.toEqual(file);
      expect(new Uint8Array(await pack(packed))).toEqual(file);
    }
  });

  it("keep numbers that jump over their whole range", async () => {
    const file = new Uint8Array(houseFile([0, 0], "big", "tile", []));
    const from = 4 + new DataView(file.buffer).getUint32(0, true);
    for (let at = from; at < file.length; at += 1) file[at] = (at * 151 + (at % 3 === 0 ? 255 : 0)) & 255;
    expect(new Uint8Array(await pack(packHouse(file)))).toEqual(file);
  });

  it("are had out of the one file with the whole town as soon as each has come", async () => {
    const houses = new Map([["one", 3], ["two", -4], ["three", 5]].map(([name, x]) => [String(name), new Uint8Array(houseFile([Number(x), 0], "big"))]));
    const all = bundled(houses);
    const last = houses.get("three")!.length;
    let send!: ReadableStreamDefaultController<Uint8Array>;
    const bundle = new ArrivingBundle(new ReadableStream({ start: (controller) => { send = controller; } }));
    const had: string[] = [];
    const asked = new Map([...houses.keys()].reverse().map((name) => [name, bundle.file(name).then((data) => {
      had.push(name);
      return data;
    })]));
    const settled = () => new Promise((resolve) => setTimeout(resolve));
    // In pieces that end within the numbers, the list and the files.
    const pieces = [2, 3, 9, 50, all.length - last - 64, 1, last - 1];
    let at = 0;
    for (const [index, length] of pieces.entries()) {
      send.enqueue(all.slice(at, at += length));
      await settled();
      if (index === 4) expect(had).toEqual(["two", "one"]);
    }
    expect(at).toBe(all.length);
    for (const [name, data] of houses) expect(await asked.get(name)).toEqual(data);
    expect(await bundle.names()).toEqual(["one", "two", "three"]);
    await expect(bundle.file("four")).rejects.toThrow("four");
    send.close();
    await bundle.ended;
    expect(await bundle.file("one")).toEqual(houses.get("one"));
  });

  it("are not waited for once the line is cut", async () => {
    const all = bundled(new Map([["one", new Uint8Array(40)], ["two", new Uint8Array(40)]]));
    for (const end of [1, 12, all.length - 20]) {
      const bundle = new ArrivingBundle(new ReadableStream({
        start: (controller) => {
          controller.enqueue(all.slice(0, end));
          controller.close();
        }
      }));
      await expect(bundle.file("two")).rejects.toThrow("too early");
    }
  });

  it("are not read where they are of another make", () => {
    const file = new Uint8Array(houseFile([0, 0], "big", "tile", []));
    expect(() => packHouse(file.slice(0, -1))).toThrow();
  });

  it("are asked for beside the page, and nobody is asked to build", async () => {
    const roads = "{}";
    const site = { lot: "a/0", ring: [[0, 0], [1, 0], [1, 1]], mesh: "0".repeat(32), service: null };
    const asked: string[] = [];
    vi.stubEnv("PROD", true);
    vi.stubGlobal("fetch", async (address: string) => {
      asked.push(address);
      return new Response(JSON.stringify({ roads: [markOf(roads)], sites: [site], openings: [] }));
    });
    try {
      const heard: HouseAnswer[] = [];
      await askHouses({ roads, seed: 1, district: "suburb", areas: [], plan: null, after: null, view: () => null }, (answer) => heard.push(answer));
      expect(asked).toHaveLength(1);
      expect(asked[0]).toContain("houses/town.json?");
      expect(heard.at(-1)).toMatchObject({ done: true, lots: [site] });
      expect(meshAddress(site.mesh, "mid")).toMatch(/\/houses\/0{32}\.mid$/);
      expect(meshAddress(site.mesh, "mid")).not.toContain("__wire");
      vi.stubGlobal("fetch", async () => new Response(null, { status: 404 }));
      heard.length = 0;
      await askHouses({ roads, seed: 1, district: "suburb", areas: [], plan: null, after: null, view: () => null }, (answer) => heard.push(answer));
      expect(heard).toMatchObject([{ failed: expect.any(String) }]);
    } finally {
      vi.unstubAllGlobals();
      vi.unstubAllEnvs();
    }
  });
});

describe("the request for houses", () => {
  it("tells where the camera is, and again only once it has gone elsewhere", async () => {
    vi.useFakeTimers();
    const posted: Array<[string, Record<string, unknown>]> = [];
    let end!: () => void;
    vi.stubGlobal("fetch", async (url: string, init: RequestInit) => {
      posted.push([url, JSON.parse(init.body as string)]);
      return new Response(url.endsWith("/seen") ? null : new ReadableStream({ start: (out) => void (end = () => out.close()) }));
    });
    try {
      let view: HouseView | null = { at: [0, 0], toward: [1, 0], wide: 0.6 };
      const asking = askHouses({ roads: "{}", seed: 1, district: "suburb", areas: [], plan: null, after: null, view: () => view }, () => undefined);
      await vi.advanceTimersByTimeAsync(2500);
      expect(posted).toEqual([["/__wire_houses", { roads: {}, seed: 1, district: "suburb", areas: [], plan: null, after: null, seen: view }]]);
      for (const next of [{ ...view, at: [2, 0] }, { ...view, at: [9, 0] }, { ...view, at: [9, 0], toward: [0, 1] }] as HouseView[]) {
        view = next;
        await vi.advanceTimersByTimeAsync(1000);
      }
      expect(posted.slice(1)).toEqual([
        ["/__wire_houses/seen", { at: [9, 0], toward: [1, 0], wide: 0.6 }],
        ["/__wire_houses/seen", { at: [9, 0], toward: [0, 1], wide: 0.6 }]
      ]);
      end();
      await asking;
      view = { ...view, at: [99, 0] };
      await vi.advanceTimersByTimeAsync(5000);
      expect(posted).toHaveLength(3);
    } finally {
      vi.unstubAllGlobals();
      vi.useRealTimers();
    }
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
    const answer = { done: true, lots: [{ lot: "a/0", mesh: "m", ring: AWAY }], openings: [], plan: { "1/a": 1 }, refused: [], kept: [], number: "x" };
    vi.stubGlobal("fetch", async (_url: string, init: RequestInit) => {
      asked.push(JSON.parse(init.body as string));
      // Lines do not end where the parts of an answer do.
      const text = `${JSON.stringify({ lot: "a/0", mesh: "m", ring: AWAY })}\n${JSON.stringify(answer)}\n`;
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
    let looked = null;
    let slow = null;
    lines.on("line", (line) => {
      const { say, seen, gone } = JSON.parse(line);
      if (gone) { clearTimeout(slow); if (slow) console.log(JSON.stringify({ failed: "gone" })); slow = null; return; }
      if (seen !== undefined) { looked = seen; return; }
      count += 1;
      if (say === "stop") { console.error("it broke"); process.exit(1); }
      if (say === "stale" && count > 1) { console.log(JSON.stringify({ stale: true })); process.exit(0); }
      console.log(JSON.stringify({ sites: [] }));
      console.log(JSON.stringify({ lot: "a/0", process: process.pid }));
      slow = setTimeout(() => {
        slow = null;
        console.log(JSON.stringify({ done: true, say, count, looked }));
      }, say === "endless" ? 60000 : say === "slow" ? 600 : 30);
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
    expect([first, second].map((answer) => answer.map((line) => Object.keys(line)[0]))).toEqual([["sites", "lot", "done"], ["sites", "lot", "done"]]);
    expect(new Set([first[2].count, second[2].count])).toEqual(new Set([1, 2]));
    expect(first[1].process).toBe(second[1].process);
  });

  it("tells a generator at work where the camera has gone", async () => {
    const tell = (seen: unknown) => fetch(`${at}/seen`, {
      method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify(seen)
    });
    expect((await tell({ at: [0, 0] })).status).toBe(204);
    await ask("one");
    const slow = ask("slow");
    await tell({ at: [1, 2] });
    expect((await slow)[2]).toMatchObject({ say: "slow", looked: { at: [1, 2] } });
  });

  it("gives up what nobody waits for any more", async () => {
    const page = new AbortController();
    const left = await fetch(at, {
      method: "POST", headers: { "content-type": "application/json" }, body: JSON.stringify({ say: "endless" }), signal: page.signal
    });
    await left.body!.getReader().read();
    const next = ask("one");
    page.abort();
    expect((await next)[2]).toMatchObject({ done: true, say: "one", count: 2 });
  });

  it("starts the generator anew when its code has changed", async () => {
    const [, before] = await ask("one");
    const [, lot, done] = await ask("stale");
    expect(done).toMatchObject({ done: true, count: 1 });
    expect(lot.process).not.toBe(before.process);
  });

  it("says why the generator stopped and is ready for the next", async () => {
    expect(await ask("stop")).toEqual([{ failed: "it broke" }]);
    expect((await ask("one"))[2]).toMatchObject({ done: true });
  });

  it("serves files of its own making only", async () => {
    const name = "0123456789abcdef0123456789abcdef";
    const { mkdir } = await import("node:fs/promises");
    await mkdir(path.join(folder, "out", "houses"), { recursive: true });
    await writeFile(path.join(folder, "out", "houses", `${name}.mesh`), "shape");
    expect(await (await fetch(`${at}/${name}.mesh`)).text()).toBe("shape");
    for (const other of [`${name}.far`, `${name}.lot`, "..%2f..%2fgenerator.cjs"]) {
      expect((await fetch(`${at}/${other}`)).status, other).toBe(404);
    }
    expect((await fetch(at, { method: "POST", body: "{}" })).status).toBe(404);
  });
});

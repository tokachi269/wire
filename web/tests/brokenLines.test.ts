import { beforeAll, describe, expect, it, vi } from "vitest";
import { ViewerActionContext } from "../src/actions/context";
import { HouseActions } from "../src/actions/house_actions";
import { LineActions } from "../src/actions/line_actions";
import { PoleRowActions } from "../src/actions/pole_row_actions";
import { RoadActions } from "../src/actions/road_actions";
import { WorkspaceActions } from "../src/actions/workspace_actions";
import { SampleActions } from "../src/actions/sample_actions";
import { WireBridge } from "../src/bridge/wire";
import type { RoadMeshData } from "../src/road";
import { ViewerStore } from "../src/store/viewer";

/** How near any painted triangle comes to a place, 0 inside one. */
function paintNear(meshes: readonly RoadMeshData[], [x, y]: [number, number]): number {
  let least = Infinity;
  for (const { material, vertices, indices } of meshes) {
    if (material === "road_marking_crosswalk") continue;
    for (let at = 0; at + 2 < indices.length; at += 3) {
      const corners = [0, 1, 2].map((corner) => indices[at + corner] * 3).map((from) => [vertices[from], vertices[from + 1]]);
      const sides = corners.map(([ax, ay], index) => {
        const [bx, by] = corners[(index + 1) % 3];
        const long = Math.hypot(bx - ax, by - ay) ** 2;
        const t = long === 0 ? 0 : Math.max(0, Math.min(1, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / long));
        least = Math.min(least, Math.hypot(ax + (bx - ax) * t - x, ay + (by - ay) * t - y));
        return Math.sign((bx - ax) * (y - ay) - (by - ay) * (x - ax));
      });
      if (Math.abs(sides[0] + sides[1] + sides[2]) === 3) least = 0;
    }
  }
  return least;
}

describe("the lines of a town with poles", { timeout: 60_000 }, () => {
  let ctx: ViewerActionContext;
  let lines: LineActions;
  const shown = () => {
    const { road, roadside } = ctx.readSnapshot();
    const instead = new Map(roadside.brokenLines.flatMap(({ whole, broken }) =>
      whole.map((mesh, index) => [mesh, index === 0 ? broken : []] as const)));
    return road.scene.markingMeshes.flatMap((mesh) => instead.get(mesh) ?? [mesh]);
  };

  beforeAll(async () => {
    ctx = new ViewerActionContext(await WireBridge.create(), new ViewerStore());
    lines = new LineActions(ctx);
    const houses = new HouseActions(ctx, async (_ask, hear) => hear({ missing: "nowhere" }));
    await new SampleActions(ctx, new RoadActions(ctx), houses, new PoleRowActions(ctx), new WorkspaceActions(ctx, houses)).open("town");
    houses.dispose();
    await vi.waitFor(() => expect(ctx.readSnapshot().roadside.brokenLines.length).toBeGreaterThan(10));
  }, 60_000);

  it("close the paving round half the poles, and only again round one that has changed", async () => {
    await vi.waitFor(() => expect(ctx.readSnapshot().roadside.patches.length).toBe(ctx.bridge.patches().length));
    const { poles, roadside } = ctx.readSnapshot();
    const near = poles.filter(({ positionX, positionY }) => roadside.patches.some(({ vertices }) => {
      for (let at = 0; at < vertices.length; at += 3) if (Math.hypot(vertices[at] - positionX, vertices[at + 1] - positionY) < 0.65) return true;
      return false;
    }));
    expect(near.length).toBeGreaterThan(poles.length * 0.3);
    expect(near.length).toBeLessThan(poles.length * 0.7);
    const again = ctx.bridge.patches();
    expect(again.length).toBe(roadside.patches.length);
    again.forEach((mesh, index) => expect(mesh).toBe(roadside.patches[index]));
  });

  it("show a crosswalk without lights to both ways, and say where wheels wear the paint", () => {
    const { signs } = ctx.readSnapshot().roadside;
    const [near, beyond] = (["crosswalk", "crosswalk_beyond"] as const).map((use) => signs.filter((sign) => sign.use === use));
    expect(near.length).toBeGreaterThan(2);
    expect(beyond.length).toBe(near.length);
    const apart = (a: { at: number[] }, b: { at: number[] }) => Math.hypot(a.at[0] - b.at[0], a.at[1] - b.at[1]);
    for (const one of near) {
      const other = beyond.reduce((best, sign) => apart(sign, one) < apart(best, one) ? sign : best);
      expect(apart(one, other)).toBeLessThan(14);
      expect(one.toward[0] * other.toward[0] + one.toward[1] * other.toward[1]).toBeLessThan(-0.95);
    }
    const worn = shown().filter(({ besideM }) => besideM !== undefined);
    expect(worn.length).toBeGreaterThan(20);
    for (const { besideM, vertices } of worn) expect(besideM!.length * 3).toBe(vertices.length);
  });

  it("pass under no pole", () => {
    const { poles, road } = ctx.readSnapshot();
    const under = (meshes: readonly RoadMeshData[]) => poles.filter(({ positionX, positionY }) => {
      const beside = meshes.filter(({ vertices }) => {
        for (let at = 0; at < vertices.length; at += 3) if (Math.abs(vertices[at] - positionX) < 60 && Math.abs(vertices[at + 1] - positionY) < 60) return true;
        return false;
      });
      return paintNear(beside, [positionX, positionY]) < 0.2;
    }).length;
    expect(under(road.scene.markingMeshes)).toBeGreaterThan(10);
    expect(under(shown())).toBe(0);
  });

  it("replaces only meshes the scene shows, and hands back the same ones while nothing moved", () => {
    const whole = new Set(ctx.readSnapshot().road.scene.markingMeshes);
    const first = ctx.bridge.brokenLines();
    expect(first.every((item) => item.whole.length > 0 && item.whole.every((mesh) => whole.has(mesh)))).toBe(true);
    const again = ctx.bridge.brokenLines();
    expect(again.map(({ broken }) => broken[0])).toEqual(first.map(({ broken }) => broken[0]));
    expect(again.every(({ broken }, index) => broken[0] === first[index].broken[0])).toBe(true);
  });

  it("is quick enough for every edit", () => {
    const from = performance.now();
    for (let round = 0; round < 5; round += 1) ctx.bridge.brokenLines();
    expect((performance.now() - from) / 5).toBeLessThan(60);
    console.info(`broken lines: ${((performance.now() - from) / 5).toFixed(1)} ms`);
  });

  it("go on again where an undo takes the poles away", async () => {
    const before = ctx.readSnapshot().roadside.brokenLines.length;
    while (ctx.bridge.undoDepth() > 0 && ctx.bridge.brokenLines().length >= before) {
      ctx.bridge.undoLastEdit();
      ctx.refreshScene();
    }
    expect(ctx.bridge.brokenLines().length).toBeLessThan(before);
    await vi.waitFor(() => expect(ctx.readSnapshot().roadside.brokenLines.length).toBeLessThan(before));
    lines.dispose();
  });
});

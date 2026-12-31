import { beforeAll, describe, expect, it } from "vitest";
import { ViewerActionContext } from "../src/actions/context";
import { HouseActions } from "../src/actions/house_actions";
import { PoleRowActions } from "../src/actions/pole_row_actions";
import { RoadActions } from "../src/actions/road_actions";
import { SampleActions } from "../src/actions/sample_actions";
import { WireBridge } from "../src/bridge/wire";
import { roadAreas } from "../src/houses";
import { ViewerStore } from "../src/store/viewer";

type Place = readonly [number, number, ...number[]];

// ConnectionCategory in the core.
const HIGH_VOLTAGE = 0;

const apart = (a: Place, b: Place) => Math.hypot(b[0] - a[0], b[1] - a[1]);
const toLine = (at: Place, line: readonly Place[]) => {
  let least = Infinity;
  for (let index = 1; index < line.length; index += 1) {
    const [a, b] = [line[index - 1], line[index]];
    const long = apart(a, b);
    const t = long === 0 ? 0 : Math.max(0, Math.min(1,
      ((at[0] - a[0]) * (b[0] - a[0]) + (at[1] - a[1]) * (b[1] - a[1])) / (long * long)));
    least = Math.min(least, apart(at, [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]));
  }
  return least;
};
const inside = ([x, y]: Place, ring: readonly Place[]) => ring.reduce((within, a, index) => {
  const b = ring[(index + 1) % ring.length];
  return (a[1] > y) !== (b[1] > y) && x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) ? !within : within;
}, false);
const say = (at: Place) => `(${at[0].toFixed(1)}, ${at[1].toFixed(1)})`;

describe("the poles of a whole town", { timeout: 60_000 }, () => {
  let ctx: ViewerActionContext;
  let areas: ReturnType<typeof roadAreas>;
  let edges: Array<{ segment: number; side: string; points: Place[] }>;
  let poles: Place[];

  beforeAll(async () => {
    const bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    const houses = new HouseActions(ctx, async (_ask, hear) => hear({ missing: "nowhere" }));
    await new SampleActions(ctx, new RoadActions(ctx), houses, new PoleRowActions(ctx)).open("town");
    houses.dispose();
    areas = roadAreas(bridge.blockLines());
    edges = JSON.parse(bridge.blockLines()).edges;
    poles = ctx.readSnapshot().poles.map(({ positionX, positionY }) => [positionX, positionY]);
  }, 60_000);

  it("stand apart from each other", () => {
    const close = poles.flatMap((a, index) => poles.slice(index + 1).filter((b) => apart(a, b) < 7.9)
      .map((b) => `${say(a)} ${say(b)} ${apart(a, b).toFixed(1)} m`));
    expect(close).toEqual([]);
  });

  it("stand along one side of a road", () => {
    const along = (segment: number, side: string) => {
      const line = edges.find((edge) => edge.segment === segment && edge.side === side)?.points ?? [];
      return poles.filter((at) => line.length > 1 && toLine(at, line) < 1.2 &&
        apart(at, line[0]) > 4 && apart(at, line[line.length - 1]) > 4);
    };
    const both = [...new Set(edges.map(({ segment }) => segment))].flatMap((segment) => {
      const [left, right] = [along(segment, "left"), along(segment, "right")];
      return left.length > 0 && right.length > 0 ? [`${segment}: ${left.map(say)} | ${right.map(say)}`] : [];
    });
    expect(both).toEqual([]);
  });

  it("keep their lines off the lots", () => {
    const { supportNodes, backboneEdges } = ctx.readSnapshot();
    const at = new Map(supportNodes.map(({ id, x, y }) => [id, [x, y] as Place]));
    const over = backboneEdges.flatMap(({ nodeAId, nodeBId }) => {
      const [a, b] = [at.get(nodeAId)!, at.get(nodeBId)!];
      const steps = Math.ceil(apart(a, b) / 0.5);
      let overM = 0;
      for (let step = 0; step < steps; step += 1) {
        const t = (step + 0.5) / steps;
        const here: Place = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        if (areas.some((ring) => inside(here, ring)) || edges.some(({ points }) => toLine(here, points) < 2)) continue;
        overM += apart(a, b) / steps;
      }
      return overM > 1.5 ? [`${say(a)} ${say(b)} ${overM.toFixed(1)} m`] : [];
    });
    expect(over).toEqual([]);
  });

  it("leave no long road without a line", () => {
    const bare = [...new Set(edges.map(({ segment }) => segment))].flatMap((segment) => {
      const sides = edges.filter((edge) => edge.segment === segment && edge.points.length > 1);
      const long = Math.max(...sides.map(({ points }) =>
        points.slice(1).reduce((sum, at, index) => sum + apart(points[index], at), 0)));
      const led = sides.some(({ points }) => {
        const [x, y] = points[Math.floor(points.length / 2)];
        const row = ctx.bridge.poleRow(x, y, 30);
        return !row.ok && row.reasonCode === "pole_row_has_line";
      });
      return long > 40 && !led ? [`${segment}: ${long.toFixed(0)} m at ${say(sides[0].points[0])}`] : [];
    });
    expect(edges.length).toBeGreaterThan(100);
    expect(bare).toEqual([]);
  });

  it("send no two lines of a kind the same way from a pole", () => {
    const { supportNodes, backboneEdges } = ctx.readSnapshot();
    const at = new Map(supportNodes.map(({ id, x, y }) => [id, [x, y] as Place]));
    const ports = new Map(ctx.bridge.allPorts().map((port) => [port.id, port.category]));
    const kindOf = new Map(ctx.bridge.allSpans().map(({ bundleId, portAId }) => [bundleId, ports.get(portAId)!]));
    const from = new Map<string, Array<{ way: [number, number]; kinds: Set<number> }>>();
    for (const { nodeAId, nodeBId, bundleIds } of backboneEdges) {
      const [a, b] = [at.get(nodeAId)!, at.get(nodeBId)!];
      const long = apart(a, b);
      const kinds = new Set(bundleIds.map((id) => kindOf.get(id)!));
      for (const [id, sign] of [[nodeAId, 1], [nodeBId, -1]] as const) {
        const way: [number, number] = [sign * (b[0] - a[0]) / long, sign * (b[1] - a[1]) / long];
        from.set(id, [...(from.get(id) ?? []), { way, kinds }]);
      }
    }
    const twice = [...from].flatMap(([id, ways]) => ways.some((a, index) => ways.slice(index + 1).some((b) =>
      a.way[0] * b.way[0] + a.way[1] * b.way[1] > 0.985 && [...a.kinds].some((kind) => b.kinds.has(kind)))) ? [say(at.get(id)!)] : []);
    expect(from.size).toBeGreaterThan(100);
    expect(twice).toEqual([]);
  });

  it("carry high voltage along nearly every road, all of it from one place", () => {
    const ports = new Map(ctx.bridge.allPorts().map((port) => [port.id, port]));
    const pole = ({ x, y }: { x: number; y: number }) => poles.findIndex((at) => apart(at, [x, y]) < 3);
    const next = new Map<number, number[]>();
    for (const { portAId, portBId } of ctx.bridge.allSpans()) {
      const [a, b] = [ports.get(portAId)!, ports.get(portBId)!];
      if (a.category !== HIGH_VOLTAGE) continue;
      const [from, to] = [pole(a), pole(b)];
      next.set(from, [...(next.get(from) ?? []), to]);
      next.set(to, [...(next.get(to) ?? []), from]);
    }
    const nets: number[][] = [];
    const seen = new Set<number>();
    for (const start of next.keys()) {
      const left = [start];
      const net: number[] = [];
      while (left.length > 0) {
        const here = left.pop()!;
        if (seen.has(here)) continue;
        seen.add(here);
        net.push(here);
        left.push(...next.get(here)!);
      }
      if (net.length > 0) nets.push(net);
    }
    expect(next.has(-1)).toBe(false);
    expect(next.size / poles.length).toBeGreaterThan(0.8);
    expect(nets.slice().sort((a, b) => b.length - a.length).slice(1).map((net) => net.map((index) => say(poles[index])))).toEqual([]);
  });

  it("branch their lines off in the air at most junctions", () => {
    const { supportNodes } = ctx.readSnapshot();
    const branches = supportNodes.filter(({ poleId }) => poleId === "0").length;
    expect(branches / poles.length).toBeGreaterThan(0.2);
  });

  it("are all joined up", () => {
    const { supportNodes, backboneEdges } = ctx.readSnapshot();
    const held = new Map(supportNodes.map(({ id }) => [id, 0]));
    for (const { nodeAId, nodeBId } of backboneEdges) for (const id of [nodeAId, nodeBId]) held.set(id, held.get(id)! + 1);
    expect(supportNodes.filter(({ id }) => held.get(id) === 0).map(({ x, y }) => say([x, y]))).toEqual([]);
  });
});

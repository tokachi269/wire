import { readFileSync } from "node:fs";
import { beforeAll, describe, expect, it, vi } from "vitest";
import { ViewerActionContext } from "../src/actions/context";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { farFrom, lotFront, roadAreas, type HouseAnswer, type HouseOpening, type HouseView, type SavedLots } from "../src/houses";
import type { RoadEdge } from "../src/roadside";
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

const viewFrom = (at: [number, number]): HouseView => ({ at, toward: [1, 0], wide: Math.PI });

const alongEdge = ({ points, along }: { points: Place[]; along: number[] }, atM: number): Place => {
  const next = Math.max(1, along.findIndex((m) => m >= atM));
  const [a, b] = [points[next - 1], points[next]];
  const t = (atM - along[next - 1]) / (along[next] - along[next - 1]);
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
};

/** Builds the lots of the sample town one by one, waiting each time for the poles that may stand then. */
async function oneByOne(ctx: ViewerActionContext, view: HouseView, stood: number[], hear: (answer: HouseAnswer) => void): Promise<void> {
  const saved = JSON.parse(readFileSync("src/assets/town_lots.json", "utf8")) as SavedLots;
  const { edges } = JSON.parse(ctx.bridge.blockLines()) as { edges: Array<{ segment: number; side: RoadEdge[1]; points: Place[]; along: number[] }> };
  const far = farFrom(view);
  const edgeOf = (road: number, side: string) => edges.find((edge) => edge.segment === road && edge.side === side);
  const lots = saved.sites.map((site) => {
    const front = lotFront(site.ring);
    const { segment, side } = edges.reduce((best, next) => toLine(front, next.points) < toLine(front, best.points) ? next : best);
    return { ...site, front: [segment, side] as RoadEdge, openings: [] as HouseOpening[] };
  }).sort((a, b) => far(a.ring[0]) - far(b.ring[0]));
  for (const opening of saved.openings) {
    const [road, side, from, to] = opening;
    const edge = edgeOf(road, side)!;
    const at = alongEdge(edge, (from + to) / 2);
    const facing = lots.filter(({ ring }) => toLine(lotFront(ring), edge.points) < 0.5);
    const lot = facing.reduce((best, next) => apart(at, lotFront(next.ring)) < apart(at, lotFront(best.ring)) ? next : best);
    lot.front = [road, side];
    lot.openings.push(opening);
  }
  hear({ kept: [], sites: lots, whole: true });
  for (const { lot, ring, openings } of lots) {
    hear({ lot, mesh: lot, ring, openings });
    // The answer is read, and then a road at a time is laid.
    do await new Promise((resolve) => setTimeout(resolve, 2)); while (ctx.readSnapshot().laying?.waiting === false);
    stood.push(ctx.readSnapshot().poles.length);
  }
  hear({ done: true, number: "1", kept: [], plan: {}, refused: [], openings: saved.openings, lots: lots.map((lot) => ({ ...lot, mesh: lot.lot })) });
}

describe.each([
  // Seen from these the roads come in an order that is hard to join up.
  ["with nothing beside its roads", false, [40, -100]],
  ["whose houses come one by one", true, [-60, 110]]
] as Array<[string, boolean, [number, number]]>)("the poles of a whole town %s", { timeout: 60_000 }, (_name, built, at) => {
  let ctx: ViewerActionContext;
  let areas: ReturnType<typeof roadAreas>;
  let edges: Array<{ segment: number; side: string; points: Place[] }>;
  let kerbs: Place[][];
  let poles: Place[];
  const stood: number[] = [];

  beforeAll(async () => {
    const bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    vi.stubGlobal("fetch", async (address: string) => new Response(address.endsWith("/seen") ? null : new ReadableStream<Uint8Array>({
      async start(answers) {
        const hear = (answer: HouseAnswer) => answers.enqueue(new TextEncoder().encode(`${JSON.stringify(answer)}\n`));
        if (built) void oneByOne(ctx, viewFrom(at), stood, hear).then(() => answers.close(), (error) => answers.error(error));
        else {
          hear({ missing: "nowhere" });
          answers.close();
        }
      }
    })));
    const actions = new ViewerActions(bridge, ctx.store);
    actions.initialize();
    actions.buildHousesFrom(() => viewFrom(at));
    await actions.open("town", Promise.resolve());
    expect(ctx.readSnapshot().houses.error).toEqual(built ? "" : expect.stringContaining("nowhere"));
    actions.dispose();
    vi.unstubAllGlobals();
    areas = roadAreas(bridge.blockLines());
    const lines = JSON.parse(bridge.blockLines()) as { edges: typeof edges; corners: Array<{ points: Place[] }> };
    edges = lines.edges;
    kerbs = [...lines.edges, ...lines.corners].map(({ points }) => points);
    poles = ctx.readSnapshot().poles.map(({ positionX, positionY }) => [positionX, positionY]);
  }, 60_000);

  it.runIf(built)("come along with the houses", () => {
    const share = (part: number) => stood[Math.floor(part * (stood.length - 1))] / poles.length;
    expect(share(0)).toBeLessThan(0.3);
    expect(share(0.2)).toBeGreaterThan(0.15);
    expect(share(0.8)).toBeGreaterThan(0.5);
    expect(share(0.8)).toBeLessThan(1);
  });

  it.runIf(built)("leave the ways in clear", () => {
    const { openings } = ctx.readSnapshot().houses;
    const lines = JSON.parse(ctx.bridge.blockLines()).edges as Array<{ segment: number; side: string; points: Place[]; along: number[] }>;
    const RADIUS_M = 0.19;
    const blocking = openings.flatMap(([road, side, a, b]) => {
      const line = lines.find((edge) => edge.segment === road && edge.side === side);
      if (line === undefined) return [];
      const [from, to] = [Math.min(a, b), Math.max(a, b)];
      const steps = Math.ceil((to - from) / 0.1);
      const way = Array.from({ length: steps + 1 }, (_, step) => alongEdge(line, from + (to - from) * step / steps));
      return poles.filter((at) => {
        const near = way.reduce((best, next, index) => apart(at, next) < apart(at, way[best]) ? index : best, 0);
        const beside = toLine(at, line.points);
        return beside < 1 && Math.sqrt(Math.max(0, apart(at, way[near]) ** 2 - beside ** 2)) < RADIUS_M - 0.05;
      }).map(say);
    });
    expect(openings.length).toBeGreaterThan(100);
    expect(blocking).toEqual([]);
  });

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
        if (areas.some((ring) => inside(here, ring)) || kerbs.some((points) => toLine(here, points) < 2)) continue;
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
    // High voltage comes at a slant from the pole beside a crossing.
    const same = (kind: number) => kind === HIGH_VOLTAGE ? 0.996 : 0.985;
    const twice = [...from].flatMap(([id, ways]) => ways.some((a, index) => ways.slice(index + 1).some((b) =>
      [...a.kinds].some((kind) => b.kinds.has(kind) && a.way[0] * b.way[0] + a.way[1] * b.way[1] > same(kind)))) ? [say(at.get(id)!)] : []);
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

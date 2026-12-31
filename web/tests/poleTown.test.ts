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
    const offRing = ({ ring }: { ring: readonly Place[] }) => toLine(at, [...ring, ring[0]]);
    const lot = facing.length > 0
      ? facing.reduce((best, next) => apart(at, lotFront(next.ring)) < apart(at, lotFront(best.ring)) ? next : best)
      // On a corner, the way in may be from the other road.
      : lots.reduce((best, next) => offRing(next) < offRing(best) ? next : best);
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
    // How many lines each road carries is drawn by chance.
    let drawn = 7;
    vi.spyOn(globalThis.crypto, "getRandomValues").mockImplementation((words) => {
      (words as Uint32Array).forEach((_, index, all) => { all[index] = drawn = (drawn * 16807) % 2147483647; });
      return words;
    });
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
    vi.restoreAllMocks();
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
    const same = (kind: number) => kind === HIGH_VOLTAGE ? 0.996 : 0.985;
    const twice = [...from].flatMap(([id, ways]) => ways.some((a, index) => ways.slice(index + 1).some((b) =>
      [...a.kinds].some((kind) => b.kinds.has(kind) && a.way[0] * b.way[0] + a.way[1] * b.way[1] > same(kind)))) ? [say(at.get(id)!)] : []);
    expect(from.size).toBeGreaterThan(100);
    expect(twice).toEqual([]);
  });

  it("run their lines straight on through a pole, few of them ending at one", () => {
    const { supportNodes, backboneEdges } = ctx.readSnapshot();
    const nodes = new Map(supportNodes.map((node) => [node.id, node]));
    const ports = new Map(ctx.bridge.allPorts().map((port) => [port.id, port]));
    const spans = new Map<string, string[][]>();
    for (const { bundleId, portAId, portBId } of ctx.bridge.allSpans()) {
      spans.set(bundleId, [...(spans.get(bundleId) ?? []), [portAId, portBId]]);
    }
    const letGo: string[] = [];
    let straight = 0;
    let thinned = 0;
    for (const node of supportNodes) {
      if (node.poleId === "0") continue;
      const here: Place = [node.x, node.y];
      const ways = backboneEdges.filter(({ nodeAId, nodeBId }) => nodeAId === node.id || nodeBId === node.id).map((edge) => {
        const other = nodes.get(edge.nodeAId === node.id ? edge.nodeBId : edge.nodeAId)!;
        const there: Place = [other.x, other.y];
        const long = apart(here, there);
        const held = edge.bundleIds.flatMap((id) => (spans.get(id) ?? []).flatMap((ends) => {
          const [near, far] = ends.map((end) => ports.get(end)!).sort((a, b) => apart(here, [a.x, a.y]) - apart(here, [b.x, b.y]));
          return apart(here, [near.x, near.y]) < 3 && apart(there, [far.x, far.y]) < 3 ? [near] : [];
        }));
        return { way: [(there[0] - here[0]) / long, (there[1] - here[1]) / long], held, inAir: other.poleId === "0" };
      });
      ways.forEach((a, index) => ways.slice(index + 1).forEach((b) => {
        if (a.way[0] * b.way[0] + a.way[1] * b.way[1] > -0.95) return;
        const kinds = [...new Set(a.held.map(({ category }) => category))].filter((kind) => b.held.some(({ category }) => category === kind));
        for (const kind of kinds) {
          const through = a.held.some((one) => one.category === kind && b.held.some((other) =>
            Math.hypot(one.x - other.x, one.y - other.y, one.z - other.z) < 0.12));
          if (!through) letGo.push(`${say(here)} ${kind}`);
        }
        if (a.inAir || b.inAir) return;
        const count = ({ held }: typeof a) => held.filter(({ category }) => category !== HIGH_VOLTAGE).length;
        if (count(a) === 0 || count(b) === 0) return;
        straight += 1;
        if (Math.abs(count(a) - count(b)) > 3) thinned += 1;
      }));
    }
    expect(straight).toBeGreaterThan(50);
    // A route round a block is let go where it would close on itself.
    expect(new Set(letGo.map((at) => at.slice(0, at.lastIndexOf(" ")))).size, letGo.join()).toBeLessThan(2);
    // Between 2 and 12 of a hundred, by what is drawn.
    expect(thinned / straight).toBeLessThan(0.15);
  });

  it("keep high voltage at one height where it runs straight through a pole", () => {
    const { supportNodes, backboneEdges, parts } = ctx.readSnapshot();
    const nodes = new Map(supportNodes.map((node) => [node.id, node]));
    const ports = new Map(ctx.bridge.allPorts().map((port) => [port.id, port]));
    // Where the wire is drawn: what stacks a line below another leaves its port as it was.
    const drawn = new Map<string, [number, number, number][]>();
    for (const { info, samples } of parts) {
      if (info.kind !== 0) continue;
      const ends = [samples.slice(0, 3), samples.slice(-3)].map((at) => [...at] as [number, number, number]);
      drawn.set(info.sourceSpanId, [...(drawn.get(info.sourceSpanId) ?? []), ...ends]);
    }
    const spans = new Map<string, Array<{ a: Place; b: Place; ends: [number, number, number][] }>>();
    for (const { id, bundleId, portAId, portBId } of ctx.bridge.allSpans()) {
      const [a, b] = [ports.get(portAId)!, ports.get(portBId)!];
      if (a.category !== HIGH_VOLTAGE) continue;
      spans.set(bundleId, [...(spans.get(bundleId) ?? []), { a: [a.x, a.y], b: [b.x, b.y], ends: drawn.get(id) ?? [] }]);
    }
    let through = 0;
    const stepped: string[] = [];
    for (const node of supportNodes) {
      if (node.poleId === "0") continue;
      const here: Place = [node.x, node.y];
      const ways = backboneEdges.filter(({ nodeAId, nodeBId }) => nodeAId === node.id || nodeBId === node.id).flatMap((edge) => {
        const other = nodes.get(edge.nodeAId === node.id ? edge.nodeBId : edge.nodeAId)!;
        const there: Place = [other.x, other.y];
        const heights = edge.bundleIds.flatMap((id) => (spans.get(id) ?? [])
          .filter(({ a, b }) => (apart(a, here) < 3 && apart(b, there) < 3) || (apart(b, here) < 3 && apart(a, there) < 3))
          .flatMap(({ ends }) => ends.filter((at) => apart([at[0], at[1]], here) < 3).map((at) => at[2])));
        const long = apart(here, there);
        return heights.length === 0 ? [] : [{
          way: [(there[0] - here[0]) / long, (there[1] - here[1]) / long],
          at: heights.reduce((sum, z) => sum + z, 0) / heights.length
        }];
      });
      // Where a third one leaves, it hangs below the two that pass.
      if (ways.length !== 2) continue;
      const [a, b] = ways;
      if (a.way[0] * b.way[0] + a.way[1] * b.way[1] > -0.94) continue;
      through += 1;
      if (Math.abs(a.at - b.at) > 0.3) stepped.push(`${say(here)} ${a.at.toFixed(2)} ${b.at.toFixed(2)}`);
    }
    expect(through).toBeGreaterThan(40);
    expect(stepped).toEqual([]);
  });

  it("carry high voltage along most roads, none of it from nowhere", () => {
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
    // The roads it cannot reach without crossing a junction at a slant live on low voltage.
    expect(next.size / poles.length).toBeGreaterThan(0.6);
    // Past the end of a road that leads out of town its line runs on.
    const MAIN_M = 6;
    const { segments } = JSON.parse(ctx.bridge.blockLines()) as { segments: Array<{ id: number; nodes: number[]; width: number }> };
    const joined = segments.flatMap((segment) => segment.nodes);
    const ends = segments.filter(({ width }) => width > MAIN_M).flatMap(({ id, nodes }) =>
      edges.filter(({ segment }) => segment === id).flatMap(({ points }) => [points[0], points[points.length - 1]]
        .filter((_at, index) => joined.filter((node) => node === nodes[index]).length === 1)));
    expect(ends.length).toBeGreaterThan(0);
    const alone = nets.sort((a, b) => b.length - a.length).slice(1)
      .filter((net) => !net.some((index) => ends.some((at) => apart(at, poles[index]) < 15)));
    expect(alone.map((net) => net.map((index) => say(poles[index])))).toEqual([]);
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

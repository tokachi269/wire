import {
  askHouses, blockOf, createHousesState, lotFront, lotLevels, lotsUnder, roadOutlines,
  type District, type HouseAnswer, type HouseEntrances, type HouseLot, type HouseOpening, type HouseMaker, type HousesDocument, type HousesState, type HouseView, type LotRing
} from "../houses";
import { roadGuideEdges, roadGuideHalfWidth, type RoadMeshData, type RoadToolState } from "../road";
import { keepingKerbs } from "../kerb_slopes";
import { DRIVEWAY } from "../road_templates";
import type { RoadEdge } from "../roadside";
import type { ViewerActionContext } from "./context";

// The generator takes the whole answer of a drag at once, not each step of it.
export const HOUSES_WAIT_MS = 800;
const SHOW_EVERY_MS = 250;

/** Keeps the houses beside the roads. docs/houses/architecture.md has the table of states. */
export class HouseActions {
  private running: Promise<void> | null = null;
  private again = false;
  // What the houses that stand were asked for.
  private answered = "";
  private after: string | null = null;
  // Every lot there is, with those that a road took since they were asked for.
  private lots = new Map<string, HouseLot>();
  private under: ReadonlySet<string> = new Set();
  private view: () => HouseView | null = () => null;
  // Answers to roads that were loaded away are dropped.
  private world = 0;
  // The lots without an answer yet, by the side of the road that they are entered from.
  private unknown = new Map<string, Set<string>>();
  private whole = true;
  // The ways in that came ahead of the whole answer, and how many of them the roads have.
  private early: HouseOpening[] = [];
  private lowered = 0;
  private roads = "";
  private hearers: Array<() => void> = [];
  private timer: ReturnType<typeof setTimeout> | null = null;
  private seenRoads: unknown = null;
  private seenGround: unknown = null;
  private seenPreview: unknown = null;
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext, private readonly ask: HouseMaker = askHouses) {
    this.stop = ctx.store.value.subscribe(({ houses, road, ground }) => {
      const preview = road.previewState === "guide" ? road.previewRequest : road.previewMeshes;
      if (preview !== this.seenPreview) {
        this.seenPreview = preview;
        this.cover(houses, road);
      }
      const roads = road.scene.surfaceMeshes;
      if (roads === this.seenRoads && ground.tiles === this.seenGround) return;
      this.seenRoads = roads;
      this.seenGround = ground.tiles;
      if (!houses.built) return;
      this.keepClear();
      if (houses.lots.some(({ key }) => this.under.has(key))) this.show();
      if (this.timer !== null) clearTimeout(this.timer);
      this.timer = setTimeout(() => void this.follow(), HOUSES_WAIT_MS);
    });
  }

  /** Houses that this sees are built first. */
  watchFrom(view: () => HouseView | null): void {
    this.view = view;
  }

  /** So many are yet to be seen. */
  come(left: number): void {
    const of = Math.max(this.state().coming?.of ?? 0, left);
    this.set({ coming: left === 0 ? null : { built: of - left, of } });
  }

  entrances(): HouseEntrances {
    const world = this.world;
    return {
      known: (edge) => this.whole && !this.unknown.has(sideOf(edge)),
      lower: () => {
        if (this.early.length === this.lowered) return;
        this.lowered = this.early.length;
        const edited = this.ctx.bridge.blockLines() !== this.roads;
        this.lower([...this.state().openings, ...this.early]);
        if (!edited) this.roads = this.ctx.bridge.blockLines();
      },
      more: () => this.running === null ? Promise.resolve() : new Promise((heard) => this.hearers.push(heard)),
      gone: () => this.world !== world
    };
  }

  build(): Promise<void> {
    this.set({ built: true, error: "" });
    return this.follow();
  }

  clear(): void {
    this.world += 1;
    this.tell();
    this.answered = "";
    this.after = null;
    this.lots = new Map();
    this.set({ built: false, lots: [], covered: new Set(), working: null, refused: [], error: "" });
    this.lower([]);
  }

  setDistrict(district: District): Promise<void> {
    if (district === this.state().district && this.state().areas.length === 0) return Promise.resolve();
    this.set({ district, areas: [], plan: null });
    return this.follow();
  }

  /** What a workspace was saved with; nothing for one without houses. */
  restore(saved: HousesDocument | undefined): void {
    this.world += 1;
    this.tell();
    this.answered = "";
    this.after = null;
    this.lots = new Map();
    this.set({ ...createHousesState(), ...saved });
    if (saved?.built) void this.follow();
  }

  dispose(): void {
    this.world += 1;
    this.tell();
    this.stop();
    if (this.timer !== null) clearTimeout(this.timer);
  }

  private follow(): Promise<void> {
    if (this.timer !== null) clearTimeout(this.timer);
    this.timer = null;
    if (this.running !== null) {
      this.again = true;
      return this.running;
    }
    this.running = (async () => {
      do {
        this.again = false;
        await this.request();
      } while (this.again);
    })().finally(() => {
      this.running = null;
      this.tell();
    });
    return this.running;
  }

  private async request(): Promise<void> {
    const { built, district, areas, seed, plan } = this.state();
    if (!built) return;
    const roads = this.ctx.bridge.blockLines();
    const asked = (lines: string) => JSON.stringify([district, areas, seed, lines]);
    if (asked(roads) === this.answered) return;
    this.roads = roads;
    this.whole = false;
    this.unknown.clear();
    this.early = [];
    this.lowered = 0;
    const levelAt = lotLevels(roads, DRIVEWAY.edgeStepM);
    const lotOf = ({ lot, mesh = null, ring, service = null }:
      { lot: string; mesh?: string | null; ring: LotRing; service?: HouseLot["service"] }): HouseLot =>
      ({ key: lot, mesh, ring, groundM: levelAt(lotFront(ring)), service });
    const world = this.world;
    const after = this.after;
    this.after = null;
    const stay = (blocks: readonly string[]): HouseLot[] => {
      const kept = new Set(blocks);
      return [...this.lots.values()].filter(({ key }) => kept.has(blockOf(key)));
    };
    const take = (lots: HouseLot[]) => {
      this.lots = new Map(inBlocks(lots).map((lot) => [lot.key, lot]));
      this.keepClear();
      this.show();
    };
    let standing = 0;
    let of = 0;
    let shownAt = -Infinity;
    let ended = false;
    const hear = (answer: HouseAnswer) => {
      this.tell();
      if (this.world !== world) return;
      if ("sites" in answer) {
        of = answer.sites.length;
        this.unknown.clear();
        for (const { lot, front } of answer.sites) {
          if (front == null) continue;
          const lots = this.unknown.get(sideOf(front)) ?? new Set();
          this.unknown.set(sideOf(front), lots.add(lot));
        }
        this.whole = answer.whole === true;
        this.set({ working: { built: 0, of } });
        const kept = stay(answer.kept).map((lot) => ({ ...lot, groundM: levelAt(lotFront(lot.ring)) }));
        take(kept.concat(answer.sites.map((site) => {
          const before = this.lots.get(site.lot);
          const stands = before !== undefined && sameRing(before.ring, site.ring);
          return lotOf(stands ? { ...site, mesh: before.mesh, service: before.service } : site);
        })));
        return;
      }
      if ("lot" in answer) {
        standing += 1;
        this.early.push(...(answer.openings ?? []));
        for (const [side, lots] of this.unknown) {
          if (lots.delete(answer.lot) && lots.size === 0) this.unknown.delete(side);
        }
        const place = this.lots.get(answer.lot);
        if (place === undefined || !sameRing(place.ring, answer.ring)) take([...this.lots.values(), lotOf(answer)]);
        else this.lots.set(answer.lot, { ...place, mesh: answer.mesh, service: answer.service ?? null });
        if (performance.now() - shownAt < SHOW_EVERY_MS) return;
        shownAt = performance.now();
        this.set({ working: { built: standing, of: Math.max(of, standing) } });
        this.show();
        return;
      }
      ended = true;
      if ("done" in answer) {
        const kept = answer.kept.flatMap((block) => plan !== null && block in plan ? [[block, plan[block]] as const] : []);
        this.after = answer.number;
        this.set({ plan: { ...Object.fromEntries(kept), ...answer.plan }, refused: answer.refused, openings: answer.openings, error: "" });
        // Roads that were edited in the meantime have yet to be answered.
        const still = this.ctx.bridge.blockLines() === this.roads;
        this.early = [];
        this.lowered = 0;
        this.lower(answer.openings);
        take(stay(answer.kept).concat(answer.lots.map(lotOf)));
        this.answered = still ? asked(this.ctx.bridge.blockLines()) : "";
      } else {
        this.show();
        this.set({ error: "missing" in answer ? `家を作るroof_generatorが${answer.missing}にありません` : answer.failed });
      }
    };
    this.set({ working: { built: 0, of: 0 }, error: "" });
    try {
      await this.ask({ roads, seed, district, areas, plan, after, view: this.view }, hear);
      if (!ended) hear({ failed: "家を作るプログラムが途中で止まりました" });
    } catch (error) {
      hear({ failed: error instanceof Error ? error.message : String(error) });
    }
    this.whole = true;
    this.unknown.clear();
    if (this.world === world) this.set({ working: null });
  }

  private tell(): void {
    for (const heard of this.hearers.splice(0)) heard();
  }

  private keepClear(): void {
    this.under = lotsUnder([...this.lots.values()], roadOutlines(this.ctx.bridge.blockLines()));
  }

  private show(): void {
    this.set({ lots: [...this.lots.values()].filter(({ key }) => !this.under.has(key)) });
  }

  private cover({ lots, covered }: HousesState, road: RoadToolState): void {
    const next = lots.length === 0 ? new Set<string>() : lotsUnder(lots, previewLines(road));
    if (next.size === covered.size && [...next].every((key) => covered.has(key))) return;
    this.set({ covered: next });
  }

  /** The edge steps down where the houses let cars out. */
  private lower(openings: Parameters<ViewerActionContext["bridge"]["setHouseOpenings"]>[0]): void {
    const { bridge, store } = this.ctx;
    const set = bridge.setHouseOpenings(keepingKerbs(openings), DRIVEWAY);
    if (!set.ok) {
      store.setError(`house driveways: ${set.error}`);
      return;
    }
    this.ctx.refreshRoadside();
    const tiles = bridge.groundTiles();
    const fences = bridge.fences();
    const scene = bridge.roadScene();
    this.seenRoads = scene.surfaceMeshes;
    this.seenGround = tiles;
    store.update((current) => ({
      ...current,
      ground: { ...current.ground, tiles },
      roadside: { ...current.roadside, fences },
      road: { ...current.road, scene },
      houses: { ...current.houses, waysIn: openings }
    }));
  }

  private state(): HousesState {
    return this.ctx.readSnapshot().houses;
  }

  private set(change: Partial<HousesState>): void {
    this.ctx.store.update((current) => ({ ...current, houses: { ...current.houses, ...change } }));
  }
}

const sideOf = ([road, side]: RoadEdge): string => `${road} ${side}`;

function previewLines(road: RoadToolState): Array<Array<[number, number, number]>> {
  const { previewState, previewRequest, previewMeshes, scene } = road;
  if (previewState !== "guide") return previewMeshes.flatMap(sidesOf);
  if (previewRequest === null) return [];
  return roadGuideEdges(previewRequest, roadGuideHalfWidth(scene.roadLayoutTemplates, previewRequest.roadLayoutTemplateId));
}

function sidesOf({ vertices, indices }: RoadMeshData): Array<Array<[number, number, number]>> {
  const at = (index: number): [number, number, number] =>
    [vertices[index * 3], vertices[index * 3 + 1], vertices[index * 3 + 2]];
  const sides: Array<Array<[number, number, number]>> = [];
  for (let index = 0; index < indices.length; index += 3) {
    const [a, b, c] = [at(indices[index]), at(indices[index + 1]), at(indices[index + 2])];
    sides.push([a, b, c, a]);
  }
  return sides;
}

function sameRing(a: LotRing, b: LotRing): boolean {
  return a.length === b.length && a.every(([x, y], index) => Math.hypot(x - b[index][0], y - b[index][1]) < 1e-2);
}

function inBlocks(lots: HouseLot[]): HouseLot[] {
  const place = (lot: HouseLot): number => Number(lot.key.slice(blockOf(lot.key).length + 1));
  return lots.sort((a, b) => blockOf(a.key).localeCompare(blockOf(b.key)) || place(a) - place(b));
}

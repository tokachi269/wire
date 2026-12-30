import {
  askHouses, blockOf, createHousesState, lotFront, lotLevels, lotsUnder, roadOutlines,
  type District, type HouseAnswer, type HouseLot, type HouseMaker, type HousesDocument, type HousesState, type LotRing
} from "../houses";
import { roadGuideEdges, roadGuideHalfWidth, type RoadMeshData, type RoadToolState } from "../road";
import { DRIVEWAY } from "../road_templates";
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
  // Answers to roads that were loaded away are dropped.
  private world = 0;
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
      const standing = this.clearOfRoads(houses.lots);
      if (standing.length < houses.lots.length) this.set({ lots: standing });
      if (this.timer !== null) clearTimeout(this.timer);
      this.timer = setTimeout(() => void this.follow(), HOUSES_WAIT_MS);
    });
  }

  build(): Promise<void> {
    this.set({ built: true, error: "" });
    return this.follow();
  }

  clear(): void {
    this.world += 1;
    this.answered = "";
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
    this.answered = "";
    this.set({ ...createHousesState(), ...saved });
    if (saved?.built) void this.follow();
  }

  dispose(): void {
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
    })().finally(() => (this.running = null));
    return this.running;
  }

  private async request(): Promise<void> {
    const { built, district, areas, seed, plan } = this.state();
    if (!built) return;
    const roads = this.ctx.bridge.blockLines();
    const asked = (lines: string) => JSON.stringify([district, areas, seed, lines]);
    if (asked(roads) === this.answered) return;
    const levelAt = lotLevels(roads, DRIVEWAY.edgeStepM);
    const lotOf = ({ lot, mesh = null, ring, service = null }:
      { lot: string; mesh?: string | null; ring: LotRing; service?: HouseLot["service"] }): HouseLot =>
      ({ key: lot, mesh, ring, groundM: levelAt(lotFront(ring)), service });
    const world = this.world;
    let shown = new Map(this.state().lots.map((lot) => [lot.key, lot]));
    const show = () => this.set({ lots: this.clearOfRoads(inBlocks([...shown.values()])) });
    let standing = 0;
    let of = 0;
    let shownAt = -Infinity;
    let ended = false;
    const hear = (answer: HouseAnswer) => {
      if (this.world !== world) return;
      if ("sites" in answer) {
        of = answer.sites.length;
        shown = new Map(answer.sites.map((site) => {
          const before = shown.get(site.lot);
          const stands = before !== undefined && sameRing(before.ring, site.ring);
          return [site.lot, lotOf(stands ? { ...site, mesh: before.mesh, service: before.service } : site)];
        }));
        this.set({ working: { built: 0, of } });
        show();
        return;
      }
      if ("lot" in answer) {
        standing += 1;
        shown.set(answer.lot, lotOf(answer));
        if (performance.now() - shownAt < SHOW_EVERY_MS) return;
        shownAt = performance.now();
        this.set({ working: { built: standing, of: Math.max(of, standing) } });
        show();
        return;
      }
      ended = true;
      if ("done" in answer) {
        this.set({ plan: answer.plan, refused: answer.refused, openings: answer.openings, error: "" });
        // Roads that were edited in the meantime have yet to be answered.
        const still = this.ctx.bridge.blockLines() === roads;
        this.lower(answer.openings);
        shown = new Map(answer.lots.map((lot) => [lot.lot, lotOf(lot)]));
        show();
        this.answered = still ? asked(this.ctx.bridge.blockLines()) : "";
      } else {
        show();
        this.set({ error: "missing" in answer ? `家を作るroof_generatorが${answer.missing}にありません` : answer.failed });
      }
    };
    this.set({ working: { built: 0, of: 0 }, error: "" });
    try {
      await this.ask({ roads, seed, district, areas, plan }, hear);
      if (!ended) hear({ failed: "家を作るプログラムが途中で止まりました" });
    } catch (error) {
      hear({ failed: error instanceof Error ? error.message : String(error) });
    }
    if (this.world === world) this.set({ working: null });
  }

  private clearOfRoads(lots: readonly HouseLot[]): readonly HouseLot[] {
    const under = lotsUnder(lots, roadOutlines(this.ctx.bridge.blockLines()));
    return under.size === 0 ? lots : lots.filter(({ key }) => !under.has(key));
  }

  private cover({ lots, covered }: HousesState, road: RoadToolState): void {
    const next = lots.length === 0 ? new Set<string>() : lotsUnder(lots, previewLines(road));
    if (next.size === covered.size && [...next].every((key) => covered.has(key))) return;
    this.set({ covered: next });
  }

  /** The edge steps down where the houses let cars out. */
  private lower(openings: Parameters<ViewerActionContext["bridge"]["setHouseOpenings"]>[0]): void {
    const { bridge, store } = this.ctx;
    const set = bridge.setHouseOpenings(openings, DRIVEWAY);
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
      road: { ...current.road, scene }
    }));
  }

  private state(): HousesState {
    return this.ctx.readSnapshot().houses;
  }

  private set(change: Partial<HousesState>): void {
    this.ctx.store.update((current) => ({ ...current, houses: { ...current.houses, ...change } }));
  }
}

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

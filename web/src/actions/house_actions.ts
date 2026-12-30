import {
  askHouses, blockOf, createHousesState, lotLevels,
  type District, type HouseAnswer, type HouseLot, type HouseMaker, type HousesDocument, type HousesState
} from "../houses";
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
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext, private readonly ask: HouseMaker = askHouses) {
    this.stop = ctx.store.value.subscribe(({ houses, road, ground }) => {
      const roads = road.scene.surfaceMeshes;
      if (roads === this.seenRoads && ground.tiles === this.seenGround) return;
      this.seenRoads = roads;
      this.seenGround = ground.tiles;
      if (!houses.built) return;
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
    this.set({ built: false, lots: [], working: null, refused: [], error: "" });
    this.lower([]);
  }

  setDistrict(district: District): Promise<void> {
    if (district === this.state().district) return Promise.resolve();
    this.set({ district, plan: null });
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
    const { built, district, seed, plan } = this.state();
    if (!built) return;
    const roads = this.ctx.bridge.blockLines();
    if (`${district}/${seed}/${roads}` === this.answered) {
      return;
    }
    const levelAt = lotLevels(roads, DRIVEWAY.edgeStepM);
    const lotOf = ({ lot, mesh, front }: { lot: string; mesh: string; front: [number, number] }): HouseLot =>
      ({ key: lot, mesh, front, groundM: levelAt(front) });
    const world = this.world;
    const shown = new Map(this.state().lots.map((lot) => [lot.key, lot]));
    let heard = 0;
    let shownAt = -Infinity;
    let ended = false;
    const hear = (answer: HouseAnswer) => {
      if (this.world !== world) return;
      if ("lot" in answer) {
        heard += 1;
        shown.set(answer.lot, lotOf(answer));
        if (performance.now() - shownAt < SHOW_EVERY_MS) return;
        shownAt = performance.now();
        this.set({ lots: inBlocks([...shown.values()]), working: heard });
        return;
      }
      ended = true;
      if ("done" in answer) {
        this.set({ plan: answer.plan, refused: answer.refused, error: "" });
        // Roads that were edited in the meantime have yet to be answered.
        const still = this.ctx.bridge.blockLines() === roads;
        this.lower(answer.openings);
        this.set({ lots: inBlocks(answer.lots.map(lotOf)) });
        this.answered = still ? `${district}/${seed}/${this.ctx.bridge.blockLines()}` : "";
      } else {
        this.set({ error: "missing" in answer ? `家を作るroof_generatorが${answer.missing}にありません` : answer.failed });
      }
    };
    this.set({ working: 0, error: "" });
    try {
      await this.ask({ roads, seed, district, plan }, hear);
      if (!ended) hear({ failed: "家を作るプログラムが途中で止まりました" });
    } catch (error) {
      hear({ failed: error instanceof Error ? error.message : String(error) });
    }
    if (this.world === world) this.set({ working: null });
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

function inBlocks(lots: HouseLot[]): HouseLot[] {
  const place = (lot: HouseLot): number => Number(lot.key.slice(blockOf(lot.key).length + 1));
  return lots.sort((a, b) => blockOf(a.key).localeCompare(blockOf(b.key)) || place(a) - place(b));
}

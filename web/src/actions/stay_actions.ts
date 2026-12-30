import { groundNumbers, readStays, stayObstacles, streetEdges } from "../stay_wires";
import type { ViewerActionContext } from "./context";

/** Keeps the stays of the poles up to date. They are drawn only, and never saved. */
export class StayActions {
  private seen: readonly unknown[] = [];
  private timer: ReturnType<typeof setTimeout> | null = null;
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext) {
    this.stop = ctx.store.value.subscribe(({ houses, sceneRevision, road, laying }) => {
      // They would move about while the houses come one by one.
      if (laying !== null || houses.working !== null) return;
      const seen = [sceneRevision, road.scene.surfaceMeshes, houses.lots, houses.openings];
      if (seen.every((item, index) => item === this.seen[index])) return;
      this.seen = seen;
      this.timer ??= setTimeout(() => {
        this.timer = null;
        this.plan();
      }, 0);
    });
  }

  dispose(): void {
    this.stop();
    if (this.timer !== null) clearTimeout(this.timer);
  }

  private plan(): void {
    const { store, bridge } = this.ctx;
    const { houses, poles, stays } = this.ctx.readSnapshot();
    if (poles.length === 0 && stays.length === 0) return;
    const roads = bridge.blockLines();
    const ground = groundNumbers(streetEdges(roads), stayObstacles(roads, houses.lots, houses.openings));
    store.update((current) => ({ ...current, stays: readStays(bridge.stayWires(ground)) }));
  }
}

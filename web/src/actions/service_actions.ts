import type { HouseLot } from "../houses";
import { SERVICE_RULES, keepLines, readServices, serviceNumbers, type ServiceChoice } from "../service_lines";
import type { ViewerActionContext } from "./context";

/** Keeps the lines from the poles to the houses up to date. They are drawn only, and never saved. */
export class ServiceActions {
  private chosen = new Map<string, ServiceChoice>();
  private seenLots: readonly HouseLot[] = [];
  private seenWires = -1;
  private timer: ReturnType<typeof setTimeout> | null = null;
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext) {
    this.stop = ctx.store.value.subscribe(({ houses, sceneRevision, laying }) => {
      // Every row of poles would plan the whole town once more.
      if (laying !== null) return;
      if (houses.lots === this.seenLots && (sceneRevision === this.seenWires || houses.lots.length === 0)) return;
      this.seenLots = houses.lots;
      this.seenWires = sceneRevision;
      // An edit tells of the wires and of the houses one after the other.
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
    const { services, houses } = this.ctx.readSnapshot();
    const lots = houses.lots.filter(({ service }) => service != null);
    if (lots.length === 0 && services.lines.length === 0) return;
    const { chosen, lines, parts, without } = readServices(lots, bridge.serviceLines(serviceNumbers(lots, this.chosen), SERVICE_RULES));
    this.chosen = chosen;
    store.update((current) => ({ ...current, services: { lines: keepLines(current.services.lines, lines), parts, without } }));
  }
}

import type { HouseLot } from "../houses";
import { SERVICE_RULES, keepLines, readServices, serviceNumbers, type ServiceChoice } from "../service_lines";
import type { ViewerActionContext } from "./context";

const REST_FOR = 20;

/** Keeps the lines from the poles to the houses up to date. They are drawn only, and never saved. */
export class ServiceActions {
  private chosen = new Map<string, ServiceChoice>();
  private seenLots: readonly HouseLot[] = [];
  private seenWires = -1;
  private timer: ReturnType<typeof setTimeout> | null = null;
  private tookMs = 0;
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext) {
    this.stop = ctx.store.value.subscribe(({ houses, wiresRevision, laying }) => {
      // Every row of poles would plan the whole town once more.
      if (laying !== null && !laying.waiting) return;
      if (houses.lots === this.seenLots && (wiresRevision === this.seenWires || houses.lots.length === 0)) return;
      this.seenLots = houses.lots;
      this.seenWires = wiresRevision;
      // An edit tells of the wires and of the houses one after the other. While houses come
      // one by one, planning the lines for all of them takes a small part of the time.
      this.timer ??= setTimeout(() => {
        this.timer = null;
        const began = performance.now();
        this.plan();
        this.tookMs = performance.now() - began;
      }, houses.working === null ? 0 : this.tookMs * REST_FOR);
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
    const { chosen, lines, parts, poles, without } = readServices(lots, bridge.serviceLines(serviceNumbers(lots, this.chosen), SERVICE_RULES));
    this.chosen = chosen;
    store.update((current) => ({ ...current, services: { lines: keepLines(current.services.lines, lines), parts, poles, without } }));
  }
}

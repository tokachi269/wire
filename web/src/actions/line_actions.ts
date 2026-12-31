import type { ViewerActionContext } from "./context";

/** Keeps the lines of the road off what stands on it, and closes the paving round it. Both are drawn only, and never saved. */
export class LineActions {
  private seen: readonly unknown[] = [];
  private timer: ReturnType<typeof setTimeout> | null = null;
  private readonly stop: () => void;

  constructor(private readonly ctx: ViewerActionContext) {
    this.stop = ctx.store.value.subscribe(({ poles, road, roadside }) => {
      const seen = [poles, road.scene.surfaceMeshes, road.scene.markingMeshes, roadside.signs];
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
    const { road, roadside } = this.ctx.readSnapshot();
    if (road.scene.surfaceMeshes.length === 0 && roadside.brokenLines.length === 0 && roadside.patches.length === 0) return;
    const brokenLines = this.ctx.bridge.brokenLines();
    const patches = this.ctx.bridge.patches();
    this.ctx.store.update((current) => ({ ...current, roadside: { ...current.roadside, brokenLines, patches } }));
  }
}

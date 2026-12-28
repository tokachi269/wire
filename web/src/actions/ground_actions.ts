import type { GroundOperation, GroundToolState } from "../ground";
import type { DrawActionResult, WorldPoint } from "../store/viewer";
import type { ViewerActionContext } from "./context";

const BRUSH_STRENGTH = 0.5;
// Dabs this far apart, in brush radii, run together into one even stroke.
const DAB_SPACING = 0.25;

export class GroundActions {
  private lastDab: WorldPoint | null = null;
  private levelTo = 0;

  constructor(private readonly ctx: ViewerActionContext) {}

  beginStroke(point: WorldPoint): DrawActionResult {
    this.levelTo = point[2];
    this.ctx.bridge.groundBeginStroke();
    return this.dab(point);
  }

  continueStroke(point: WorldPoint): void {
    const { radiusM } = this.ctx.readSnapshot().ground;
    if (this.lastDab === null ||
        Math.hypot(point[0] - this.lastDab[0], point[1] - this.lastDab[1]) < radiusM * DAB_SPACING) {
      return;
    }
    this.dab(point);
  }

  endStroke(): DrawActionResult {
    if (this.lastDab === null) return { kind: "ignored", reasonCode: "session-inactive" };
    this.lastDab = null;
    return { kind: "session-ended" };
  }

  undo(): void {
    if (this.ctx.bridge.groundUndo()) this.refresh();
  }

  clear(): void {
    this.ctx.bridge.groundBeginStroke();
    this.ctx.bridge.groundClear();
    this.refresh();
  }

  setOperation(operation: GroundOperation): void {
    this.update({ operation });
  }

  setBrush(change: Partial<Pick<GroundToolState, "radiusM" | "stepM">>): void {
    this.update(change);
  }

  private dab(point: WorldPoint): DrawActionResult {
    const { operation, radiusM, stepM } = this.ctx.readSnapshot().ground;
    const result = this.ctx.bridge.groundEdit({
      kind: operation === "lower" ? "raise" : operation,
      x: point[0],
      y: point[1],
      radiusM,
      heightM: operation === "level" ? this.levelTo : operation === "lower" ? -stepM : stepM,
      strength: BRUSH_STRENGTH
    });
    if (!result.ok) {
      this.ctx.store.setError(result.error);
      return { kind: "commit-rejected", reasonCode: "ground-edit-rejected" };
    }
    this.lastDab = point;
    this.refresh();
    return { kind: "operation-applied" };
  }

  private refresh(): void {
    this.ctx.refreshRoadside();
    this.update({ tiles: this.ctx.bridge.groundTiles() });
    this.ctx.store.update((current) => ({
      ...current,
      roadside: { ...current.roadside, fences: this.ctx.bridge.fences() }
    }));
  }

  private update(change: Partial<GroundToolState>): void {
    this.ctx.store.update((current) => ({ ...current, ground: { ...current.ground, ...change } }));
  }
}

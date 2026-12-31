import { framePassed } from "../frames";
import { CommitFailureCategory, type EditResult, type PathPickInfo } from "../model";
import { DEFAULT_PREFERRED_SIDE_SIGN, rowBundleRules } from "../profile/defaultBundlePreset";
import { sideOfRoad } from "../road";
import type { PoleRow } from "../roadside";
import type { DrawActionResult, PathPointSpec, WorldPoint } from "../store/viewer";
import type { ViewerActionContext } from "./context";
import { newRouteSeed } from "./draw_defaults";

// docs/roadside/architecture.md says where the number comes from.
const USUAL_SPACING_M = 30;
const MARK_M = 11;
const SHOW_EVERY_MS = 1000;
const SUPPORT_POLE = 0;

type Lines = {
  templates: number[];
  /** All of them, or `only` one kind. */
  put: (points: WorldPoint[], specs: Array<PathPointSpec | null>, only?: number) => EditResult;
};

/** Lines of poles laid along one side of a road at a time. */
export class PoleRowActions {
  constructor(private readonly ctx: ViewerActionContext) {}

  preview(point: WorldPoint): void {
    const row = this.ctx.bridge.poleRow(point[0], point[1], this.spacing());
    const marks: number[] = [];
    if (row.ok) {
      for (const { points } of row.parts) {
        for (let at = 0; at < points.length; at += 3) {
          const [x, y, z] = points.subarray(at);
          marks.push(x, y, z, x, y, z + MARK_M, x, y, z);
        }
      }
    }
    this.show(marks.length === 0 ? null : Float64Array.from(marks));
  }

  clear(): void {
    if (this.ctx.readSnapshot().roadside.stretch !== null) this.show(null);
  }

  /** One line along every road on the ground that has none yet. */
  async layAlongAll(): Promise<void> {
    const { bridge, store } = this.ctx;
    const { edges, segments } = JSON.parse(bridge.blockLines()) as {
      edges: Array<{ segment: number; points: WorldPoint[] }>;
      segments: Array<{ id: number; width: number }>;
    };
    const widths = new Map(segments.map(({ id, width }) => [id, width]));
    const sides = new Map<number, WorldPoint[]>();
    for (const { segment, points } of edges) {
      if (points.length > 0) sides.set(segment, [...(sides.get(segment) ?? []), points[Math.floor(points.length / 2)]]);
    }
    let done = 0;
    let shownAt = performance.now();
    let waiting = false;
    const show = (): void => {
      this.ctx.refreshScene();
      shownAt = performance.now();
      waiting = false;
    };
    // The wide roads carry the main lines, and the rest branch off them.
    const widestFirst = [...sides].sort(([a], [b]) => widths.get(b)! - widths.get(a)!);
    for (const [segment, middles] of widestFirst) {
      store.update((current) => ({ ...current, laying: { what: "poles", done, of: sides.size } }));
      await framePassed();
      done += 1;
      // Either side will do, but a road needs only one.
      if (middles.some(([x, y]) => !bridge.poleRow(x, y, this.spacing()).ok)) continue;
      const before = this.ctx.readSnapshot().lastCommitFailure;
      const { kind } = this.lay(middles[segment % middles.length], false);
      if (kind === "commit-rejected") store.update((current) => ({ ...current, lastCommitFailure: before }));
      else waiting = true;
      // Reading what is to be drawn takes several times as long as laying a row.
      if (waiting && performance.now() - shownAt > SHOW_EVERY_MS) show();
    }
    if (waiting) show();
    store.update((current) => ({ ...current, laying: null }));
  }

  lay(point: WorldPoint, show = true): DrawActionResult {
    const { bridge, store } = this.ctx;
    const refuse = (error: string, reasonCode: string, failureCategory: CommitFailureCategory): DrawActionResult => {
      store.setCommitFailure({ ok: false, error, failureCategory, reasonCode }, "poles along a road", point);
      return { kind: "commit-rejected", reasonCode };
    };
    const row = bridge.poleRow(point[0], point[1], this.spacing());
    if (!row.ok) return refuse(row.error, row.reasonCode, CommitFailureCategory.RequirementConstraint);

    bridge.pushUndoSnapshot();
    const lines = this.lines(row);
    const grounded = bridge.bundleTemplates()
      .filter(({ id, allowMidairBranch }) => !allowMidairBranch && lines.templates.includes(id)).map(({ id }) => id);
    const fresh: string[] = [];
    let failed: EditResult | null = null;
    const put = (points: WorldPoint[], specs: Array<PathPointSpec | null>, only?: number): void => {
      const made = lines.put(points, specs, only);
      if (made.ok) fresh.push(...(made.generatedNodeIds ?? []));
      else failed = made;
    };
    for (const part of row.parts) {
      const points = worldPoints(part.points);
      const specs: Array<PathPointSpec | null> = points.map(() => null);
      const before = this.join(points[0], part.before, lines.templates, fresh);
      const after = this.join(points[points.length - 1], part.after, lines.templates, fresh);
      if (before !== null) {
        points.unshift(before.point);
        specs.unshift(before.spec);
      }
      if (after !== null && after.spec.nodeId !== before?.spec.nodeId) {
        points.push(after.point);
        specs.push(after.spec);
      }
      if (points.length > 1) put(points, specs);
      if (failed !== null) break;
      // What cannot leave a line in the air comes from the pole beside the crossing.
      if ([before, after].every((end) => end === null || end.spec.supportKind === SUPPORT_POLE)) continue;
      for (const kind of grounded) {
        const trunk = bridge.poleRowTrunk(part, kind);
        if (trunk === null) continue;
        put(worldPoints(trunk.points), trunk.nodeIds.map((nodeId) => ({ supportKind: SUPPORT_POLE, nodeId })), kind);
      }
      if (failed !== null) break;
    }
    const laid = fresh.length > 0;
    if (failed === null && laid) {
      for (const tail of bridge.poleRowTails([...fresh])) {
        const from = worldPoints(tail.from)[0];
        const end = this.join(from, tail.toward, lines.templates, []);
        if (end !== null) put([from, end.point], [{ supportKind: 0, nodeId: tail.nodeId }, end.spec]);
        if (failed !== null) break;
      }
    }
    bridge.clearPendingSupportNodes();
    if (failed !== null || !laid) {
      if (laid) bridge.undoLastEdit();
      else bridge.dropUndoSnapshot();
      const why = failed as EditResult | null;
      return why === null
        ? refuse("the road is too short for a line of poles", "pole_row_short", CommitFailureCategory.RequirementConstraint)
        : refuse(why.error, why.reasonCode ?? "pole_row_rejected", why.failureCategory ?? CommitFailureCategory.InternalError);
    }
    if (show) this.ctx.refreshScene();
    store.update((current) => ({
      ...current,
      roadside: { ...current.roadside, stretch: null },
      error: "",
      lastCommitFailure: null
    }));
    return { kind: "operation-applied" };
  }

  private spacing(): number {
    const { clickedPointsOnly, intervalM } = this.ctx.readSnapshot();
    return clickedPointsOnly || intervalM <= 0 ? USUAL_SPACING_M : intervalM;
  }

  private show(stretch: Float64Array | null): void {
    this.ctx.store.update((current) => ({ ...current, roadside: { ...current.roadside, stretch } }));
  }

  private join(
    from: WorldPoint,
    toward: Float64Array | null,
    templates: number[],
    own: string[]
  ): { point: WorldPoint; spec: PathPointSpec } | null {
    if (toward === null) return null;
    const pick: PathPickInfo | null = this.ctx.bridge.poleRowJoin(from, worldPoints(toward)[0], own);
    if (pick === null) return null;
    const resolved = this.ctx.bridge.resolveBranchPick(pick, templates);
    return resolved.ok
      ? {
        point: [resolved.positionX, resolved.positionY, resolved.positionZ],
        spec: { supportKind: resolved.supportKind, nodeId: resolved.nodeId }
      }
      : null;
  }

  // One set of lines for the whole road, even where it is parted.
  private lines(row: Extract<PoleRow, { ok: true }>): Lines {
    const { bridge } = this.ctx;
    const current = this.ctx.readSnapshot();
    const poleType = current.selectedPoleTemplateId ?? 1;
    const flat = (points: WorldPoint[]) => Float64Array.from(points.flat());
    const nodes = (specs: Array<PathPointSpec | null>) => specs.flatMap((spec, pointIndex) =>
      spec === null ? [] : [{ pointIndex, supportKind: spec.supportKind, nodeId: spec.nodeId }]);
    if (current.drawBundleSource !== "variation" && current.drawBundlePlacements.length > 0) {
      const placements = current.drawBundlePlacements.map(({ generatedBundleId: _id, ...placement }) => placement);
      return {
        templates: [...new Set(placements.map((placement) => placement.bundleTemplateId))],
        put: (points, specs, only) => bridge.generate(
          flat(points), placements.filter(({ bundleTemplateId }) => only === undefined || bundleTemplateId === only), 0, poleType, current.directionMode, current.maxTiltDeg, nodes(specs))
      };
    }
    const rules = rowBundleRules(current.routeVariation, row);
    const seed = newRouteSeed();
    const longest = row.parts.reduce((best, part) => part.points.length > best.points.length ? part : best);
    const side = sideOfRoad(worldPoints(longest.points), current.road.scene.centerlineSegments) ||
      DEFAULT_PREFERRED_SIDE_SIGN;
    const resolved = bridge.resolveRouteBundleVariation(rules, seed, side, poleType);
    return {
      templates: [...new Set(resolved.placements.map((placement) => placement.bundleTemplateId))],
      put: (points, specs, only) => bridge.generateBundleVariation(
        flat(points), rules.filter(({ bundleTemplateId }) => only === undefined || bundleTemplateId === only), seed, side, 0, poleType, current.directionMode, current.maxTiltDeg, nodes(specs))
    };
  }
}

function worldPoints(values: Float64Array): WorldPoint[] {
  return Array.from({ length: values.length / 3 }, (_, index) =>
    [values[index * 3], values[index * 3 + 1], values[index * 3 + 2]] as WorldPoint);
}

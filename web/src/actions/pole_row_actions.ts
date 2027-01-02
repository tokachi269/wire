import { framePassed } from "../frames";
import { farFrom, type HouseEntrances, type HouseView } from "../houses";
import { CommitFailureCategory, type EditResult, type PathPickInfo } from "../model";
import { DEFAULT_PREFERRED_SIDE_SIGN, rowBundleRules } from "../profile/defaultBundlePreset";
import { sideOfRoad } from "../road";
import type { PoleRow, PoleRowPart, PoleRowTrunk, RoadEdge } from "../roadside";
import type { DrawActionResult, PathPointSpec, WorldPoint } from "../store/viewer";
import type { ViewerActionContext } from "./context";
import { newRouteSeed } from "./draw_defaults";

// docs/roadside/architecture.md says where the number comes from.
const USUAL_SPACING_M = 30;
const MARK_M = 11;
const SHOW_EVERY_MS = 1000;
const SUPPORT_POLE = 0;
// Farther than any end looks for a line, and the spacing of the poles beyond it.
const FEED_REACH_M = 60;

type Lines = {
  templates: number[];
  /** All of them, or `only` some kinds. */
  put: (points: WorldPoint[], specs: Array<PathPointSpec | null>, only?: number[]) => EditResult;
};

interface Road {
  id: number;
  width: number;
  sides: Array<{ side: RoadEdge[1]; points: WorldPoint[] }>;
}

const ALL_KNOWN: HouseEntrances = { known: () => true, lower: () => undefined, more: () => Promise.resolve(), gone: () => false };

/** Lines of poles laid along one side of a road at a time. */
export class PoleRowActions {
  private view: () => HouseView | null = () => null;
  /** Parts laid without what only a pole can hold, for want of a pole that has it. */
  private unfed: Array<{ part: PoleRowPart; kind: number; lines: Lines }> = [];

  private read = { lines: "", roads: [] as Road[] };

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

  /** Roads near this are laid first. */
  watchFrom(view: () => HouseView | null): void {
    this.view = view;
  }

  /** One line along every road on the ground that has none yet, as the ways into the houses beside it are known. */
  async layAlongAll(entrances: HouseEntrances = ALL_KNOWN): Promise<void> {
    const { store } = this.ctx;
    const settled = new Set<number>();
    this.unfed = [];
    let shownAt = performance.now();
    let unseen = false;
    const show = (): void => {
      this.ctx.refreshScene();
      shownAt = performance.now();
      unseen = false;
    };
    const tell = (of: number, waiting: boolean): void =>
      store.update((current) => ({ ...current, laying: { what: "poles", done: settled.size, of, waiting } }));
    while (!entrances.gone()) {
      const roads = this.roads();
      const next = this.nextRow(roads, settled, entrances);
      if (roads.every(({ id }) => settled.has(id))) break;
      if (next === null) {
        if (unseen) show();
        tell(roads.length, true);
        await entrances.more();
        continue;
      }
      tell(roads.length, false);
      await framePassed();
      if (entrances.gone()) break;
      entrances.lower();
      for (const [id] of next.along) settled.add(id);
      const before = this.ctx.readSnapshot().lastCommitFailure;
      const { kind } = this.lay(next.at, false);
      if (kind === "commit-rejected") store.update((current) => ({ ...current, lastCommitFailure: before }));
      else unseen = true;
      // Reading what is to be drawn takes several times as long as laying a row.
      if (unseen && performance.now() - shownAt > SHOW_EVERY_MS) show();
    }
    this.unfed = [];
    if (unseen && !entrances.gone()) show();
    store.update((current) => ({ ...current, laying: null }));
  }

  private roads(): Road[] {
    const lines = this.ctx.bridge.blockLines();
    if (lines !== this.read.lines) this.read = { lines, roads: this.readRoads(lines) };
    return this.read.roads;
  }

  private readRoads(lines: string): Road[] {
    const { edges, segments } = JSON.parse(lines) as {
      edges: Array<{ segment: number; side: RoadEdge[1]; points: WorldPoint[] }>;
      segments: Array<{ id: number; width: number }>;
    };
    const roads = new Map(segments.map(({ id, width }) => [id, { id, width, sides: [] as Road["sides"] }]));
    for (const { segment, side, points } of edges) if (points.length > 0) roads.get(segment)!.sides.push({ side, points });
    return [...roads.values()].filter(({ sides }) => sides.length > 0);
  }

  /** The nearest road that can have its poles, the wider of two as near. */
  private nextRow(roads: Road[], settled: Set<number>, entrances: HouseEntrances): { along: RoadEdge[]; at: WorldPoint } | null {
    const view = this.view();
    const far = view === null ? () => 0 : farFrom(view);
    const inTurn = roads
      .filter(({ id, sides }) => !settled.has(id) && sides.some(({ side }) => entrances.known([id, side])))
      .map((road) => ({ road, farM: Math.min(...road.sides.flatMap(({ points }) => points.map(far))) }))
      .sort((a, b) => a.farM - b.farM || b.road.width - a.road.width);
    for (const { road: { id, sides } } of inTurn) {
      const rows = sides.map(({ points }) => {
        const at = points[Math.floor(points.length / 2)];
        return { at, row: this.ctx.bridge.poleRow(at[0], at[1], this.spacing()) };
      });
      // Either side will do, but a road needs only one.
      if (rows.some(({ row }) => !row.ok)) {
        settled.add(id);
        continue;
      }
      const [first, ...others] = [rows[id % rows.length], ...rows]
        .flatMap(({ at, row }) => row.ok ? [{ at, ...row, ready: row.along.every((edge) => entrances.known(edge)) }] : []);
      const best = others.reduce((least, row) => row.faults < least.faults || (row.faults === least.faults && row.fed && !least.fed) ? row : least, first);
      // A side at fault waits to be compared with the other.
      const row = [best, ...others].find(({ ready, faults }) => ready && faults <= best.faults);
      if (row !== undefined) return { along: row.along, at: row.at };
    }
    return null;
  }

  lay(point: WorldPoint, show = true): DrawActionResult {
    return this.ctx.bridge.asOneStep(() => this.layRow(point, show));
  }

  private layRow(point: WorldPoint, show: boolean): DrawActionResult {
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
    const put = (points: WorldPoint[], specs: Array<PathPointSpec | null>, only?: number[]): void => {
      const made = lines.put(points, specs, only);
      if (made.ok) fresh.push(...(made.generatedNodeIds ?? []));
      else failed = made;
    };
    const unfed: typeof this.unfed = [];
    const trunks = (part: PoleRowPart, wanted: (trunk: PoleRowTrunk) => boolean = () => true): void => {
      for (const kind of grounded) {
        const trunk = bridge.poleRowTrunk(part, kind);
        if (trunk === null) unfed.push({ part, kind, lines });
        if (trunk === null || !wanted(trunk)) continue;
        put(worldPoints(trunk.points), trunk.nodeIds.map((nodeId) => ({ supportKind: SUPPORT_POLE, nodeId })), [kind]);
      }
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
      const others = lines.templates.filter((kind) => !grounded.includes(kind));
      if (points.length > 1) put(points, specs, others.length > 0 ? others : undefined);
      if (failed !== null) break;
      if (others.length === 0) continue;
      // A main road that leads out of town brings its own from there.
      trunks({ ...part, awaits: part.awaits || (row.blind && row.roadClass !== "local") });
      if (failed !== null) break;
    }
    this.unfed.push(...unfed.splice(0));
    const laid = fresh.length > 0;
    if (failed === null && laid) {
      for (const tail of bridge.poleRowTails([...fresh])) {
        const from = worldPoints(tail.from)[0];
        const own = this.linesOf(tail.bundleIds) ?? lines;
        const end = this.join(from, tail.toward, own.templates, []);
        if (end === null) continue;
        const run = own.put([from, end.point], [{ supportKind: SUPPORT_POLE, nodeId: tail.nodeId }, end.spec]);
        if (run.ok) fresh.push(...(run.generatedNodeIds ?? []));
        else failed = run;
        if (failed === null && end.spec.supportKind !== SUPPORT_POLE) {
          trunks({ points: tail.from, before: null, after: tail.toward, awaits: false }, ({ carried }) => carried);
        }
        if (failed !== null) break;
      }
    }
    if (failed === null && laid) failed = this.feed(row.parts);
    bridge.clearPendingSupportNodes();
    if (failed !== null || !laid) {
      if (laid) bridge.undoLastEdit();
      else bridge.dropUndoSnapshot();
      const why = failed as EditResult | null;
      return why === null
        ? refuse("the road is too short for a line of poles", "pole_row_short", CommitFailureCategory.RequirementConstraint)
        : refuse(why.error, why.reasonCode ?? "pole_row_rejected", why.failureCategory ?? CommitFailureCategory.InternalError);
    }
    // The next row has to know which of these stand at a mouth.
    if (show) this.ctx.refreshScene();
    else bridge.settlePoles();
    store.update((current) => ({
      ...current,
      roadside: { ...current.roadside, stretch: null },
      error: "",
      lastCommitFailure: null
    }));
    return { kind: "operation-applied" };
  }

  /** Runs what could not reach the parts near these before, now that it may. */
  private feed(near: PoleRowPart[]): EditResult | null {
    const posts = near.flatMap(({ points }) => worldPoints(points));
    let close = posts;
    while (close.length > 0) {
      const reached: WorldPoint[] = [];
      const waiting = this.unfed;
      this.unfed = [];
      for (const [index, one] of waiting.entries()) {
        const ends = worldPoints(one.part.points);
        const within = [ends[0], ends[ends.length - 1]].some(([x, y]) =>
          close.some((at) => Math.hypot(at[0] - x, at[1] - y) < FEED_REACH_M));
        const trunk = within ? this.ctx.bridge.poleRowTrunk(one.part, one.kind) : null;
        if (trunk === null) {
          this.unfed.push(one);
          continue;
        }
        const made = one.lines.put(
          worldPoints(trunk.points), trunk.nodeIds.map((nodeId) => ({ supportKind: SUPPORT_POLE, nodeId })), [one.kind]);
        if (!made.ok) {
          this.unfed.push(...waiting.slice(index));
          return made;
        }
        reached.push(...ends);
      }
      close = reached;
    }
    return null;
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
    const pick: PathPickInfo | null = this.ctx.bridge.poleRowJoin(from, worldPoints(toward)[0], own, templates);
    if (pick === null) return null;
    const resolved = this.ctx.bridge.resolveBranchPick(pick, templates);
    return resolved.ok
      ? {
        point: [resolved.positionX, resolved.positionY, resolved.positionZ],
        spec: { supportKind: resolved.supportKind, nodeId: resolved.nodeId }
      }
      : null;
  }

  /** The lines of the route that has these, to run it on. */
  private linesOf(bundleIds: string[]): Lines | null {
    const { bridge } = this.ctx;
    const route = bundleIds.map((id) => bridge.backboneBundleVariationForBundle(id)).find(({ found }) => found);
    if (route?.variationId === undefined) return null;
    const { variationId, rules = [], poleTypeId = 0 } = route;
    const { directionMode, maxTiltDeg } = this.ctx.readSnapshot();
    return {
      templates: [...new Set(rules.map(({ bundleTemplateId }) => bundleTemplateId))],
      put: (points, specs) => bridge.extendBundleVariation(
        variationId, flat(points), poleTypeId, directionMode, maxTiltDeg, nodesOf(specs))
    };
  }

  // One set of lines for the whole road, even where it is parted.
  private lines(row: Extract<PoleRow, { ok: true }>): Lines {
    const { bridge } = this.ctx;
    const current = this.ctx.readSnapshot();
    const poleType = current.selectedPoleTemplateId ?? 1;
    if (current.drawBundleSource !== "variation" && current.drawBundlePlacements.length > 0) {
      const placements = current.drawBundlePlacements.map(({ generatedBundleId: _id, ...placement }) => placement);
      return {
        templates: [...new Set(placements.map((placement) => placement.bundleTemplateId))],
        put: (points, specs, only) => bridge.generate(
          flat(points), placements.filter(({ bundleTemplateId }) => only?.includes(bundleTemplateId) ?? true), 0, poleType, current.directionMode, current.maxTiltDeg, nodesOf(specs))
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
        flat(points), rules.filter(({ bundleTemplateId }) => only?.includes(bundleTemplateId) ?? true), seed, side, 0, poleType, current.directionMode, current.maxTiltDeg, nodesOf(specs))
    };
  }
}

const flat = (points: WorldPoint[]) => Float64Array.from(points.flat());

const nodesOf = (specs: Array<PathPointSpec | null>) => specs.flatMap((spec, pointIndex) =>
  spec === null ? [] : [{ pointIndex, supportKind: spec.supportKind, nodeId: spec.nodeId }]);

function worldPoints(values: Float64Array): WorldPoint[] {
  return Array.from({ length: values.length / 3 }, (_, index) =>
    [values[index * 3], values[index * 3 + 1], values[index * 3 + 2]] as WorldPoint);
}

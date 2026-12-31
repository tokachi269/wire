import {
  roadSegmentInput,
  withRoadCurveEnd,
  withRoadEnd,
  type JunctionChoice,
  type RoadSnapInfo,
  type RoadPoint,
  type RoadToolMode,
  type RoadToolState,
  conditionOf,
  type RoadCondition
} from "../road";
import type { FenceChoice } from "../roadside";
import { CommitFailureCategory } from "../model";
import {
  composeRoadSection,
  DRIVEWAY,
  LANE_LINE,
  ROAD_TEMPLATE_PRESETS,
  roadSectionLines,
  type RoadSectionMarkingInput,
  roadCarriagewayCornerRadiusM,
  roadSectionParts,
  seedRoadSections,
  type RoadCarriagewayKey,
  type RoadSectionAdjustments,
  type RoadSectionInput,
  type RoadSideKey
} from "../road_templates";
import { townAreas } from "../houses";
import {
  RESIDENTIAL_STREETS, sectionsIn,
  type StreetArea, type StreetChoiceInput, type StreetKind, type StreetPattern, type StreetSections
} from "../street_kinds";
import {
  AREA_EDGE_PRESET,
  areaAhead,
  areaAt,
  cornersAhead,
  cornersFrom,
  edgeLine,
  islandCorners,
  looseEnd,
  newArea,
  outlineOf,
  ringAt,
  withBays,
  withHandle,
  withIsland,
  withMouth,
  withoutIsland,
  type AreaChoice,
  type LooseEnd,
  type RoadAreaData
} from "../road_areas";
import { ROAD_CARRIERS, roadStructure, type RoadCarrier } from "../road_structures";
import type { DrawActionResult, WorldPoint } from "../store/viewer";
import { ViewerActionContext } from "./context";

export class RoadActions {
  constructor(private readonly ctx: ViewerActionContext) {}

  clearPreview(): void {
    this.ctx.store.update((current) => ({
      ...current,
      road: {
        ...current.road,
        previewMeshes: [],
        previewState: "none",
        previewRequest: null,
        previewIssue: ""
      }
    }));
  }

  /** Of the road being edited, or else of the next one drawn. */
  selectCarrier(carrier: RoadCarrier): void {
    const road = this.ctx.readSnapshot().road;
    if (road.operation === "edit" && road.selectedEditSegmentId !== 0) {
      this.finish(
        this.ctx.bridge.roadSetSegmentStructure(road.selectedEditSegmentId, roadStructure(carrier)),
        "road structure"
      );
      return;
    }
    this.ctx.store.update((current) => ({
      ...current,
      drawPlaneZ: ROAD_CARRIERS.find((item) => item.key === carrier)?.heightM ?? 0,
      road: { ...current.road, carrier, previewIssue: "", lastError: "" }
    }));
  }

  /** Of the road being edited. */
  setCondition(change: Partial<RoadCondition>): void {
    const { selectedEditSegmentId: segmentId, scene } = this.ctx.readSnapshot().road;
    if (segmentId === 0) return;
    const { laidYears, dirt } = conditionOf(scene, segmentId);
    this.finish(this.ctx.bridge.roadSetSegmentCondition(segmentId, { laidYears, dirt, ...change }), "road condition");
  }

  setMode(mode: RoadToolMode): void {
    this.ctx.store.update((current) => ({
      ...current,
      lastCommitFailure: null,
      road: {
        ...current.road,
        mode,
        phase: "start",
        previewMeshes: [],
        previewState: "none",
        previewRequest: null,
        previewIssue: "",
        lastError: ""
      }
    }));
  }

  setOperation(operation: RoadToolState["operation"]): void {
    this.ctx.store.update((current) => ({
      ...current,
      roadside: { ...current.roadside, stretch: null },
      lastCommitFailure: null,
      road: {
        ...current.road,
        operation,
        phase: "start",
        streetCorners: [],
        selectedArea: null,
        markingDraftSegmentId: 0,
        hoveredDeleteSegmentId: 0,
        hoveredLaneSegmentId: 0,
        hoveredLaneId: 0,
        selectedLaneSegmentId: 0,
        laneEditStage: "select",
        laneCorridorId: 0,
        laneTransitionStartSegmentId: 0,
        laneTransitionStartT: 0,
        laneTransitionCompleteSegmentId: 0,
        laneTransitionCompleteT: 0,
        selectedEditSegmentId: 0,
        selectedEditNodeAId: 0,
        selectedEditNodeBId: 0,
        activeEditPointIndex: -1,
        editPoints: [],
        previewMeshes: [],
        previewState: "none",
        previewRequest: null,
        previewIssue: "",
        lastError: ""
      }
    }));
  }

  previewEditHandle(handleIndex: number, point: WorldPoint): void {
    const road = this.ctx.readSnapshot().road;
    if (road.selectedArea !== null) {
      const selectedArea = withHandle(road.selectedArea, handleIndex, { x: point[0], y: point[1] });
      this.applyPreview({ ...road, selectedArea }, this.ctx.bridge.previewArea(selectedArea));
      return;
    }
    if (road.operation !== "edit" || road.selectedEditSegmentId === 0 || handleIndex >= road.editPoints.length) return;
    const editPoints = road.editPoints.map((value, index) => index === handleIndex ? { x: point[0], y: point[1] } : value);
    const endpoint = handleIndex === 0 || handleIndex === road.editPoints.length - 1;
    const edited = {
      ...road,
      editPoints,
      activeEditPointIndex: handleIndex,
      editKind: endpoint ? road.editKind : "bezier" as const
    };
    const nodeId = handleIndex === 0
      ? road.selectedEditNodeAId
      : road.selectedEditNodeBId;
    const preview = endpoint
      ? this.ctx.bridge.roadPreviewMoveNode(nodeId, point[0], point[1])
      : this.ctx.bridge.roadPreviewEditSegment(
          road.selectedEditSegmentId,
          editInput(edited)
        );
    this.applyPreview(edited, preview);
  }

  commitEditHandle(): void {
    const road = this.ctx.readSnapshot().road;
    if (road.selectedArea !== null) {
      this.setArea(road.selectedArea);
      return;
    }
    if (road.operation !== "edit" || road.selectedEditSegmentId === 0 ||
        road.activeEditPointIndex < 0) return;
    const handleIndex = road.activeEditPointIndex;
    const endpoint = handleIndex === 0 || handleIndex === road.editPoints.length - 1;
    if (endpoint) {
      const nodeId = handleIndex === 0
        ? road.selectedEditNodeAId
        : road.selectedEditNodeBId;
      const point = road.editPoints[handleIndex];
      this.finish(this.ctx.bridge.roadMoveNode(nodeId, point.x, point.y),
                  "road move node");
      return;
    }
    this.finish(
      this.ctx.bridge.roadEditSegment(
        road.selectedEditSegmentId,
        editInput(road)
      ),
      "road edit alignment"
    );
  }

  setSetting<K extends keyof RoadToolState>(key: K, value: RoadToolState[K]): void {
    this.ctx.store.update((current) => ({
      ...current,
      road: {
        ...current.road,
        [key]: value,
        previewIssue: "",
        lastError: ""
      }
    }));
  }

  selectRoadLayoutTemplate(templateId: number): void {
    this.ctx.store.update((current) => ({
      ...current,
      road: {
        ...current.road,
        selectedRoadLayoutTemplateId: templateId,
        junctionCornerRadiusM:
          current.road.roadJunctionCornerRadiusDefaults[templateId] ?? 4,
        previewIssue: "",
        lastError: ""
      }
    }));
  }

  updateSelectedRoadLayoutTemplate(input: RoadSectionAdjustments): void {
    const road = this.ctx.readSnapshot().road;
    const template = road.scene.roadLayoutTemplates.find(
      (item) => item.id === road.selectedRoadLayoutTemplateId
    );
    if (template === undefined) return;
    // The alignment keeps its share of the width, so a centred road stays centred.
    const strips = template.strips;
    const width = (of: (strip: (typeof strips)[number]) => number): number =>
      strips.reduce((sum, strip) => sum + of(strip), 0);
    const nextWidthM = width((strip) =>
      strip.function === "sidewalk"
        ? input.sidewalkWidthM
        : strip.function === "carriageway"
          ? input.laneWidthM
          : strip.function === "median"
            ? input.medianWidthM
            : strip.widthM
    );
    const { hasCenterLine, hasOuterLines, ...sizes } = input;
    const boundaries = new Map<number, RoadSectionMarkingInput | null>();
    // Only a changed switch repaints; a width edit leaves an edge that was
    // drawn without a line as it is.
    for (const switched of [
      hasCenterLine === template.hasCenterLine ? null : { between: true, outer: false },
      hasOuterLines === template.hasOuterLines ? null : { between: false, outer: true }
    ]) {
      if (switched === null) continue;
      const on = switched.between ? hasCenterLine : hasOuterLines;
      for (const [id, marking] of roadSectionLines(template, switched))
        boundaries.set(id, on ? marking : null);
    }
    this.finish(
      this.ctx.bridge.roadUpdateRoadLayoutTemplate({
        id: template.id,
        ...sizes,
        lines: [...boundaries].map(([boundaryId, marking]) => ({ boundaryId, marking })),
        alignmentOffsetFromLeftM:
          (template.alignmentOffsetFromLeftM * nextWidthM) / width((strip) => strip.widthM)
      }),
      "road update section template"
    );
  }

  // Roads already drawn keep the section they were drawn with: the choice makes
  // another section, or picks the one that already has these parts.
  selectRoadSide(side: "left" | "right", key: RoadSideKey): void {
    const road = this.ctx.readSnapshot().road;
    const templates = road.scene.roadLayoutTemplates;
    const selected = templates.find((item) => item.id === road.selectedRoadLayoutTemplateId);
    const current = selected === undefined ? null : roadSectionParts(selected);
    if (selected === undefined || current === null || current[side] === key) return;
    const parts = { ...current, [side]: key };
    const section = composeRoadSection(parts, selected);
    const widths = (strips: ReadonlyArray<{ id: number; widthM: number }>): string =>
      strips.map((strip) => `${strip.id}:${strip.widthM.toFixed(6)}`).join();
    const existing = templates.find((item) => {
      const itemParts = roadSectionParts(item);
      return itemParts !== null &&
        itemParts.carriageway === parts.carriageway &&
        itemParts.left === parts.left &&
        itemParts.right === parts.right &&
        item.roadClass === selected.roadClass &&
        item.hasCenterLine === selected.hasCenterLine &&
        item.hasOuterLines === section.boundaries.some(
          (boundary) => boundary.marking?.role === "carriageway_edge"
        ) &&
        widths(item.strips) === widths(section.strips);
    });
    if (existing !== undefined) {
      this.selectRoadLayoutTemplate(existing.id);
      return;
    }
    this.addSection(section, parts.carriageway);
  }

  selectRoadPreset(key: string): void {
    const preset = ROAD_TEMPLATE_PRESETS.find((item) => item.key === key);
    if (preset !== undefined) this.addSection(preset.section, preset.parts.carriageway);
  }

  private addSection(section: RoadSectionInput, carriageway: RoadCarriagewayKey): void {
    const added = this.ctx.bridge.roadAddRoadLayoutTemplate(section);
    this.finish(added, "road add section template");
    const id = added.roadLayoutTemplateId;
    if (!added.ok || id === undefined) return;
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: {
        ...snapshot.road,
        roadJunctionCornerRadiusDefaults: {
          ...snapshot.road.roadJunctionCornerRadiusDefaults,
          [id]: roadCarriagewayCornerRadiusM(carriageway)
        }
      }
    }));
    this.selectRoadLayoutTemplate(id);
  }

  setFenceChoice(fence: FenceChoice): void {
    this.ctx.store.update((current) => ({ ...current, roadside: { ...current.roadside, fence } }));
  }

  setJunctionChoice(junctionChoice: JunctionChoice): void {
    this.ctx.store.update((current) => ({ ...current, road: { ...current.road, junctionChoice } }));
  }

  setAreaChoice(areaChoice: AreaChoice): void {
    this.ctx.store.update((current) => ({
      ...current,
      roadside: { ...current.roadside, stretch: null },
      road: { ...current.road, areaChoice, streetCorners: [], lastError: "" }
    }));
  }

  setConnectToFirstNode(value: boolean): void {
    this.ctx.store.update((current) => ({
      ...current,
      road: {
        ...current.road,
        connectToFirstNode: value,
        previewIssue: "",
        lastError: ""
      }
    }));
  }

  addViewportPoint(point: WorldPoint, snap?: RoadSnapInfo): DrawActionResult {
    const target = { x: point[0], y: point[1] };
    const targetElevationM = point[2];
    const current = this.ctx.readSnapshot().road;
    if (current.operation === "fence") {
      this.finish(
        this.ctx.bridge.setFence(target.x, target.y, this.ctx.readSnapshot().roadside.fence),
        "roadside fence"
      );
      return { kind: "operation-applied" };
    }
    if (current.operation === "opening") {
      this.finish(this.ctx.bridge.toggleEdgeOpening(target.x, target.y, DRIVEWAY), "driveway");
      return { kind: "operation-applied" };
    }
    if (current.operation === "sign") {
      this.finish(this.ctx.bridge.toggleSign(target.x, target.y), "stop sign");
      return { kind: "operation-applied" };
    }
    if (current.operation === "junction") {
      const choice = current.junctionChoice;
      this.finish(
        choice.of === "junction"
          ? this.ctx.bridge.setJunctionPriority(target.x, target.y, choice.priority)
          : this.ctx.bridge.setCornerCut(target.x, target.y, choice.cut),
        "road junction"
      );
      return { kind: "operation-applied" };
    }
    if (current.operation === "streets") return this.addStreetCorner(current, target);
    if (current.operation === "area") return this.editArea(current, target, targetElevationM, snap);
    if (current.operation !== "draw") {
      this.applyOperation(current, target, snap);
      return { kind: "operation-applied" };
    }
    if (current.phase === "start") {
      this.beginAt(target, snap, targetElevationM);
      return { kind: "anchor-accepted" };
    }
    if (sameRoadPoint(current.draftStart, target)) {
      this.clearPreview();
      return { kind: "ignored", reasonCode: "road_endpoint_matches_anchor" };
    }
    const road = current.mode !== "line"
      ? withRoadCurveEnd({ ...current, ...this.endHeight(targetElevationM) }, target)
      : withRoadEnd({ ...current, ...this.endHeight(targetElevationM) }, target);
    const request = current.previewState === "guide" && current.previewRequest !== null &&
        sameRoadPoint({ x: current.previewRequest.endX, y: current.previewRequest.endY }, target) &&
        current.previewRequest.endElevationM === targetElevationM &&
        current.previewRequest.endFollowsGround === this.drawsOnGround()
      ? current.previewRequest
      : roadSegmentInput(road, snap);
    return this.commitInterval(request, target, true);
  }

  private addStreetCorner(road: RoadToolState, target: RoadPoint): DrawActionResult {
    const [from, to] = road.streetCorners;
    const corners = from !== undefined && to !== undefined ? cornersFrom(from, to, target) : null;
    if (corners !== null) {
      this.layStreets({ outline: corners.map(({ x, y }) => [x, y]), beyondM: 0 }, road.streetSeed);
      return { kind: "operation-applied" };
    }
    return this.addCorner(road, target);
  }

  private addCorner(road: RoadToolState, target: RoadPoint): DrawActionResult {
    const [from, to] = road.streetCorners;
    if (to !== undefined || (from !== undefined && sameRoadPoint(from, target)))
      return { kind: "ignored", reasonCode: "road_endpoint_matches_anchor" };
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: { ...snapshot.road, streetCorners: [...road.streetCorners, target], lastError: "" }
    }));
    return { kind: "anchor-accepted" };
  }

  private editArea(road: RoadToolState, target: RoadPoint, elevationM: number, snap?: RoadSnapInfo): DrawActionResult {
    const here = areaAt(road.scene, target);
    const applied: DrawActionResult = { kind: "operation-applied" };
    if (road.areaChoice === "area") {
      const [from, to] = road.streetCorners;
      const end = from === undefined ? this.looseEndAt(road, snap) : null;
      if (end !== null) {
        const ahead = areaAhead(road.scene, end);
        if (ahead !== null) this.setArea(withMouth(ahead.area, ahead.edge, end.nodeId));
        else this.addArea(cornersAhead(end, this.areaEdgeWidthM()), end.z, end);
        return applied;
      }
      if (from === undefined && here !== null) {
        this.selectArea(here);
        return applied;
      }
      const corners = from !== undefined && to !== undefined ? cornersFrom(from, to, target) : null;
      if (corners !== null) {
        this.addArea(corners, elevationM, null);
        return applied;
      }
      return this.addCorner(road, target);
    }
    if (here === null) {
      this.rejectInput("road area", "Select an area", "road_area_not_selected");
      return applied;
    }
    if (road.areaChoice === "remove") {
      const rest = withoutIsland(here, target);
      if (rest !== null) {
        this.setArea(rest);
        return applied;
      }
      this.finish(this.ctx.bridge.removeArea(here.id), "road area");
      return applied;
    }
    const edited = road.areaChoice === "island"
      ? withIsland(here, target)
      : withBays(here, road.scene, target, road.areaChoice === "no-bays" ? null : road.areaChoice);
    if (edited === null)
      this.rejectInput("road area", "No vehicle fits along this edge", "road_area_edge_too_short");
    else this.setArea(edited);
    return applied;
  }

  private looseEndAt(road: RoadToolState, snap?: RoadSnapInfo): LooseEnd | null {
    return snap === undefined || snap.nodeId === 0
      ? null
      : looseEnd(road.scene, snap.nodeId, road.junctionCornerRadiusM);
  }

  private areaEdgeWidthM(): number {
    return ROAD_TEMPLATE_PRESETS.find((item) => item.key === AREA_EDGE_PRESET)!.section.strips[0].widthM;
  }

  private addArea(corners: readonly RoadPoint[], elevationM: number, end: LooseEnd | null): void {
    const edgeTemplateId = this.sectionOf(ROAD_TEMPLATE_PRESETS.find((item) => item.key === AREA_EDGE_PRESET)!);
    if (edgeTemplateId !== null) this.setArea(newArea(corners, edgeTemplateId, elevationM, end));
  }

  private setArea(area: RoadAreaData): void {
    const result = this.ctx.bridge.setArea(area);
    this.finish(result, "road area");
    const id = result.ok ? result.areaId : area.id;
    this.selectArea(this.ctx.bridge.roadScene().areas.find((item) => item.id === id) ?? null);
  }

  private selectArea(selectedArea: RoadAreaData | null): void {
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: { ...snapshot.road, selectedArea, streetCorners: [], previewMeshes: [], previewState: "none", previewRequest: null }
    }));
  }

  private areaOutline(road: RoadToolState, point: WorldPoint, snap?: RoadSnapInfo): Float64Array | null {
    const target = { x: point[0], y: point[1] };
    const here = areaAt(road.scene, target);
    if (road.areaChoice === "area") {
      const [from, to] = road.streetCorners;
      if (from === undefined) {
        const end = this.looseEndAt(road, snap);
        if (end === null || areaAhead(road.scene, end) !== null) return null;
        return outlineOf(cornersAhead(end, this.areaEdgeWidthM()), end.z);
      }
      return outlineOf((to === undefined ? null : cornersFrom(from, to, target)) ?? [from, to ?? target], point[2]);
    }
    if (here === null) return null;
    const z = here.outline.points[0].z;
    if (road.areaChoice === "island") return outlineOf(islandCorners(here, target), z);
    if (road.areaChoice === "remove") return outlineOf(ringAt(here, target), z);
    return outlineOf(edgeLine(here, target), z);
  }

  layStreets(area: StreetArea, seed: number, pattern: StreetPattern = RESIDENTIAL_STREETS): void {
    const sections = new Map<string, Omit<StreetChoiceInput, "weight">>();
    for (const [key] of sectionsIn(pattern)) {
      if (sections.has(key)) continue;
      const preset = ROAD_TEMPLATE_PRESETS.find((item) => item.key === key)!;
      const roadLayoutTemplateId = this.sectionOf(preset);
      if (roadLayoutTemplateId === null) return;
      sections.set(key, { roadLayoutTemplateId, cornerRadiusM: preset.junctionCornerRadiusM });
    }
    const choices = (wanted: StreetSections = []) => wanted.map(([key, weight]) => ({ ...sections.get(key)!, weight }));
    const ranks = (kinds: readonly StreetKind[]) => kinds.map((kind) => ({
      longM: kind.longM,
      shortM: kind.shortM,
      choices: choices(kind.sections),
      mostLeanRad: kind.mostLeanRad ?? 0.06,
      mostOffCentre: kind.mostOffCentre ?? 0.22,
      forms: (kind.forms ?? []).map(([form, weight, own]) => ({ form, weight, choices: choices(own) }))
    }));
    const result = this.ctx.bridge.layStreets({
      ...area, seed, ranks: ranks(pattern.streets),
      quarters: pattern.quarters.map(({ weight, streets }) => ({ weight, ranks: ranks(streets) }))
    });
    this.finish(result, "road streets");
    const quarters = (result.quarters ?? []).map(({ kind, outline }) => ({ ...pattern.quarters[kind].town, outline }));
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      houses: { ...snapshot.houses, areas: townAreas(snapshot.houses.areas, quarters) },
      roadside: { ...snapshot.roadside, stretch: null },
      road: {
        ...snapshot.road,
        streetCorners: [],
        streetSeed: result.ok ? seed + 1 : seed,
        ...(result.ok && result.refused !== undefined && result.refused.length > 0
          ? { lastError: `${result.refused.length} streets were left out: ${result.error}` }
          : {})
      }
    }));
  }

  /** The section a preset stands for, as this workspace has it. */
  private sectionOf(preset: (typeof ROAD_TEMPLATE_PRESETS)[number]): number | null {
    const wanted = JSON.stringify(preset.parts);
    const known = this.ctx.bridge.roadScene().roadLayoutTemplates.find((template) => {
      const parts = roadSectionParts(template);
      return parts !== null &&
        JSON.stringify({ carriageway: parts.carriageway, left: parts.left, right: parts.right }) === wanted;
    });
    if (known !== undefined) return known.id;
    const added = this.ctx.bridge.roadAddRoadLayoutTemplate(preset.section);
    if (added.ok && added.roadLayoutTemplateId !== undefined) return added.roadLayoutTemplateId;
    this.finish(added, "road add section template");
    return null;
  }

  previewViewportPoint(point: WorldPoint, snap?: RoadSnapInfo): void {
    const current = this.ctx.readSnapshot().road;
    if (["fence", "opening", "sign", "junction"].includes(current.operation)) {
      const stretch = current.operation === "fence"
        ? this.ctx.bridge.fenceStretch(point[0], point[1])
        : current.operation === "sign"
        ? this.ctx.bridge.signOutline(point[0], point[1])
        : current.operation === "junction"
        ? this.ctx.bridge.junctionOutline(point[0], point[1], current.junctionChoice.of === "corner")
        : this.ctx.bridge.edgeOpening(point[0], point[1], DRIVEWAY.lengthM);
      this.ctx.store.update((snapshot) => ({ ...snapshot, roadside: { ...snapshot.roadside, stretch } }));
      return;
    }
    if (current.operation === "streets") {
      const [from, to] = current.streetCorners;
      const target = { x: point[0], y: point[1] };
      if (from === undefined) return;
      const corners = to === undefined ? null : cornersFrom(from, to, target);
      const along = corners === null ? [from, to ?? target] : [...corners, corners[0]];
      const stretch = Float64Array.from(along.flatMap(({ x, y }) => [x, y, point[2]]));
      this.ctx.store.update((snapshot) => ({ ...snapshot, roadside: { ...snapshot.roadside, stretch } }));
      return;
    }
    if (current.operation === "area") {
      const stretch = this.areaOutline(current, point, snap);
      this.ctx.store.update((snapshot) => ({ ...snapshot, roadside: { ...snapshot.roadside, stretch } }));
      return;
    }
    if (current.operation === "add-lane") {
      const hoveredLaneSegmentId = snap?.laneId === undefined ? 0 : snap.segmentId;
      const hoveredLaneId = snap?.laneId ?? 0;
      let road = { ...current, hoveredLaneSegmentId, hoveredLaneId };
      if (current.operation === "add-lane") {
        if (current.laneEditStage === "transition-complete" && snap !== undefined) {
          const position = segmentPositionForSnap(current, snap);
          if (position !== null) {
            road = {
              ...road,
              laneTransitionCompleteSegmentId: position.segmentId,
              laneTransitionCompleteT: position.t,
              previewMeshes: [],
              previewState: "guide",
              previewIssue: ""
            };
            this.ctx.store.update((snapshot) => ({ ...snapshot, road }));
            return;
          }
        }
      }
      this.ctx.store.update((snapshot) => ({ ...snapshot, road }));
      return;
    }
    if (current.operation === "delete") {
      const hoveredDeleteSegmentId = snap?.segmentId ?? 0;
      if (hoveredDeleteSegmentId !== current.hoveredDeleteSegmentId) {
        this.ctx.store.update((snapshot) => ({
          ...snapshot,
          road: { ...snapshot.road, hoveredDeleteSegmentId }
        }));
      }
      return;
    }
    if (current.operation !== "draw") return;
    if (current.phase === "start") return;
    const target: RoadPoint = { x: point[0], y: point[1] };
    if (sameRoadPoint(current.draftStart, target)) {
      this.clearPreview();
      return;
    }
    const road = this.previewState({ ...current, ...this.endHeight(point[2]) }, target);
    // Core owns the curve rule, so the guide asks for the interval it would
    // commit instead of shaping one of its own.
    const shaped = this.ctx.bridge.roadPreviewInterval(roadSegmentInput(road, snap));
    const request = roadSegmentInput({
      ...road,
      handleA: { x: shaped.handleAX, y: shaped.handleAY },
      handleB: { x: shaped.handleBX, y: shaped.handleBY }
    }, snap);
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: {
        ...road,
        previewMeshes: [],
        previewState: "guide",
        previewRequest: request,
        previewIssue: "",
        lastError: ""
      }
    }));
  }

  private applyOperation(road: RoadToolState, point: RoadPoint, snap?: RoadSnapInfo): void {
    if (road.operation === "add-lane") {
      this.applyLaneOperation(road, point, snap);
      return;
    }
    if (snap === undefined || snap.segmentId === 0) {
      this.rejectInput("road operation", "Select a road segment",
                       "road_segment_not_selected");
      return;
    }
    if (road.operation === "delete") {
      this.finish(
        this.ctx.bridge.roadDeleteSegment(snap.segmentId),
        "road delete segment"
      );
      return;
    }
    if (road.operation === "edit") {
      const editable = road.scene.editableSegments.find((segment) => segment.id === snap.segmentId);
      if (editable === undefined) {
        this.rejectInput("road edit", "Road alignment is not editable",
                         "road_alignment_not_editable");
        return;
      }
      this.ctx.store.update((snapshot) => ({
        ...snapshot,
        road: {
          ...snapshot.road,
          selectedEditSegmentId: editable.id,
          selectedEditNodeAId: editable.nodeAId,
          selectedEditNodeBId: editable.nodeBId,
          activeEditPointIndex: -1,
          editKind: editable.kind,
          editPoints: editable.points.map((point) => ({ ...point })),
          previewMeshes: [],
          previewIssue: "",
          lastError: ""
        },
        error: ""
      }));
      return;
    }
    this.rejectInput("road edit", "Select and drag a road control point",
                     "road_control_point_not_selected");
  }

  private applyLaneOperation(road: RoadToolState, _point: RoadPoint, snap?: RoadSnapInfo): void {
    if (road.operation === "add-lane") {
      if (road.laneEditStage === "select") {
        if (snap === undefined || snap.segmentId === 0) {
          this.rejectInput("road add lane",
                           "車線が増え始める位置を道路上で選択してください",
                           "lane_start_not_selected");
          return;
        }
        const position = segmentPositionForSnap(road, snap);
        const corridor = road.scene.corridors.find((item) =>
          item.segments.some((ref) => ref.segmentId === snap.segmentId)
        );
        if (position === null || corridor === undefined) {
          this.rejectInput("road add lane",
                           "Selected road is not in a corridor",
                           "lane_corridor_not_found");
          return;
        }
        const endpointDirections = road.scene.lanePaths
          .filter((lane) => lane.segmentId === snap.segmentId)
          .map((lane) => lane.direction);
        const templateDirections = road.scene.roadLayoutTemplates
          .find((template) => template.id === corridor?.roadLayoutTemplateId)
          ?.lanes.map((lane) => lane.direction) ?? [];
        const availableDirections = Array.from(new Set(
          endpointDirections.length > 0 ? endpointDirections : templateDirections
        ));
        const selectedLaneDirection = availableDirections.includes(
          road.selectedLaneDirection
        )
          ? road.selectedLaneDirection
          : availableDirections[0] ?? road.selectedLaneDirection;
        this.ctx.store.update((snapshot) => ({
          ...snapshot,
          road: {
            ...snapshot.road,
            laneEditStage: "transition-complete",
            laneCorridorId: corridor.id,
            selectedLaneSegmentId: snap.segmentId,
            selectedLaneDirection,
            laneTransitionStartSegmentId: position.segmentId,
            laneTransitionStartT: position.t,
            laneTransitionCompleteSegmentId: position.segmentId,
            laneTransitionCompleteT: position.t,
            previewIssue: "",
            lastError: ""
          }
        }));
        return;
      }
      if (road.laneEditStage === "transition-complete") {
        const position = snap === undefined ? null : segmentPositionForSnap(road, snap);
        if (position === null) {
          this.rejectInput("road add lane", "3車線が完成する位置を道路上で選択してください",
                           "lane_transition_complete_not_selected");
          return;
        }
        const laneRoad = {
          ...road,
          laneTransitionCompleteSegmentId: position.segmentId,
          laneTransitionCompleteT: position.t
        };
        this.ctx.store.update((snapshot) => ({ ...snapshot, road: laneRoad }));
        this.commitLane(laneRoad);
        return;
      }
      return;
    }
  }

  cancelSession(): DrawActionResult {
    const current = this.ctx.readSnapshot().road;
    if (current.streetCorners.length > 0) {
      this.ctx.store.update((snapshot) => ({
        ...snapshot,
        roadside: { ...snapshot.roadside, stretch: null },
        road: { ...snapshot.road, streetCorners: [] }
      }));
      return { kind: "session-ended" };
    }
    if (current.phase === "start" &&
        current.laneEditStage === "select" &&
        current.previewMeshes.length === 0 && current.previewIssue === "") {
      return { kind: "ignored", reasonCode: "session-inactive" };
    }
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: {
        ...snapshot.road,
        phase: "start",
        draftStartNodeId: 0,
        draftStartSegmentId: 0,
        draftStartSegmentDistanceM: 0,
        draftStartElevationM: 0,
        draftEndElevationM: 0,
        draftExtensionCorridorId: 0,
        laneEditStage: "select",
        laneCorridorId: 0,
        selectedLaneSegmentId: 0,
        laneTransitionStartSegmentId: 0,
        laneTransitionStartT: 0,
        laneTransitionCompleteSegmentId: 0,
        laneTransitionCompleteT: 0,
        previewMeshes: [],
        previewState: "none",
        previewRequest: null,
        previewIssue: "",
        lastError: ""
      },
      error: "",
      lastCommitFailure: null
    }));
    return { kind: "session-ended" };
  }

  confirmSession(): DrawActionResult {
    const road = this.ctx.readSnapshot().road;
    if (road.operation === "add-lane") return this.commitLane(road);
    if (road.operation !== "draw" || road.previewRequest === null) {
      return { kind: "ignored", reasonCode: "preview-unavailable" };
    }
    const request = road.previewRequest;
    return this.commitInterval(
      request,
      { x: request.endX, y: request.endY },
      true
    );
  }

  undoCommitted(): void {
    const result = this.ctx.bridge.roadUndoSegment();
    this.finish(result, "road undo");
    // The section that was chosen may have been added since.
    const { selectedRoadLayoutTemplateId, scene } = this.ctx.readSnapshot().road;
    const { roadLayoutTemplates } = scene;
    if (roadLayoutTemplates.length > 0 && !roadLayoutTemplates.some(({ id }) => id === selectedRoadLayoutTemplateId)) {
      this.selectRoadLayoutTemplate(roadLayoutTemplates[0].id);
    }
  }

  // Clearing throws away the whole road state, sections included, so the
  // catalogue is registered again before the workspace is usable.
  clear(): void {
    const result = this.ctx.bridge.roadClear();
    if (!result.ok) {
      this.finish(result, "road clear");
      return;
    }
    const seeded = seedRoadSections((section) =>
      this.ctx.bridge.roadAddRoadLayoutTemplate(section)
    );
    if (!seeded.ok) {
      this.finish({ ok: false, error: seeded.error }, "road clear");
      return;
    }
    this.ctx.store.update((current) => ({
      ...current,
      road: {
        ...current.road,
        roadLayoutTemplateLabels: seeded.sections.labels,
        roadJunctionCornerRadiusDefaults:
          seeded.sections.junctionCornerRadiusDefaults,
        selectedRoadLayoutTemplateId: seeded.sections.initialId,
        junctionCornerRadiusM:
          seeded.sections.junctionCornerRadiusDefaults[
            seeded.sections.initialId
          ] ?? 4
      }
    }));
    this.finish(result, "road clear");
  }

  commitPath(): DrawActionResult {
    const road = this.ctx.readSnapshot().road;
    if (road.operation === "add-lane") return this.commitLane(road);
    if (road.operation !== "draw") return { kind: "ignored", reasonCode: "non-draw-operation" };
    if (road.phase === "start") {
      return { kind: "ignored", reasonCode: "session-inactive" };
    }
    if (road.previewRequest === null) {
      return this.cancelSession();
    }
    const request = road.previewRequest;
    return this.commitInterval(
      request,
      { x: request.endX, y: request.endY },
      false
    );
  }

  private commitLane(road: RoadToolState): DrawActionResult {
    if (road.laneEditStage !== "transition-complete" ||
        road.laneTransitionStartSegmentId === 0 ||
        road.laneTransitionCompleteSegmentId === 0) {
      return { kind: "ignored", reasonCode: "lane-range-incomplete" };
    }
    const ends = road.laneChange === "end";
    const change = laneChangeInput(road);
    const result = ends
      ? this.ctx.bridge.roadEndLane(change)
      : this.ctx.bridge.roadAddLane({ ...change, laneWidthM: road.laneWidthM, divider: LANE_LINE });
    this.finish(result, ends ? "road end lane" : "road add lane");
    return result.ok
      ? { kind: "commit-succeeded" }
      : {
          kind: "commit-rejected",
          reasonCode: result.reasonCode || "road_add_lane_rejected"
        };
  }

  private commitInterval(
    request: ReturnType<typeof roadSegmentInput>,
    endpoint: RoadPoint,
    continueSession: boolean
  ): DrawActionResult {
    // A road is drawn with a cross section. Without one the workspace never
    // finished registering its catalogue.
    if (request.roadLayoutTemplateId === 0) {
      return { kind: "ignored", reasonCode: "no-section-selected" };
    }
    if (sameRoadPoint({ x: request.startX, y: request.startY },
                      { x: request.endX, y: request.endY })) {
      this.clearPreview();
      return { kind: "ignored", reasonCode: "road_endpoint_matches_anchor" };
    }
    const result = this.ctx.bridge.roadAddSegment(request);
    if (!result.ok) {
      this.ctx.store.update((snapshot) => ({
        ...snapshot,
        road: {
          ...snapshot.road,
          previewState: "guide",
          previewRequest: request,
          previewIssue: "",
          lastError: ""
        }
      }));
      this.ctx.store.setCommitFailure(result, "road segment", [endpoint.x, endpoint.y, 0]);
      return { kind: "commit-rejected", reasonCode: result.reasonCode || "road_commit_rejected" };
    }
    this.ctx.refreshRoadside();
    const scene = this.ctx.bridge.roadScene();
    // A road that meets another just before the pointer ends there.
    const node = scene.nodes.find(({ id }) => id === result.endNodeId);
    const end = node ? { x: node.x, y: node.y } : endpoint;
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      ground: { ...snapshot.ground, tiles: this.ctx.bridge.groundTiles() },
      roadside: { ...snapshot.roadside, fences: this.ctx.bridge.fences(), stretch: null },
      road: continueSession
        ? withRoadEnd({
            ...snapshot.road,
            phase: "end",
            draftStart: end,
            draftStartNodeId: result.endNodeId ?? 0,
            draftStartSegmentId: 0,
            draftStartSegmentDistanceM: 0,
            draftStartElevationM: request.endElevationM ?? snapshot.road.draftEndElevationM,
            draftEndElevationM: request.endElevationM ?? snapshot.road.draftEndElevationM,
            draftExtensionCorridorId: result.corridorId ?? 0,

            scene,
            previewMeshes: [],
            previewState: "none",
            previewRequest: null,
            previewIssue: "",
            lastError: ""
          }, end)
        : {
            ...snapshot.road,
            phase: "start",
            draftStartNodeId: 0,
            draftStartSegmentId: 0,
            draftStartSegmentDistanceM: 0,
            draftStartElevationM: 0,
            draftEndElevationM: 0,
            draftExtensionCorridorId: 0,
            scene,
            previewMeshes: [],
            previewState: "none",
            previewRequest: null,
            previewIssue: "",
            lastError: ""
          },
      error: "",
      lastCommitFailure: null,
      logs: [...snapshot.logs, "road add segment"]
    }));
    return { kind: "commit-succeeded" };
  }

  // A draw plane lifted off the ground sets the height itself.
  private drawsOnGround(): boolean {
    return this.ctx.readSnapshot().drawPlaneZ === 0;
  }

  private endHeight(elevationM: number): Pick<RoadToolState, "draftEndElevationM" | "draftEndFollowsGround"> {
    return { draftEndElevationM: elevationM, draftEndFollowsGround: this.drawsOnGround() };
  }

  fitToGround(): void {
    this.finish(this.ctx.bridge.roadFitToGround(), "road fit to ground");
  }

  private previewState(current: RoadToolState, target: RoadPoint): RoadToolState {
    if (current.mode === "line") {
      return withRoadEnd(current, target);
    }
    return withRoadCurveEnd(current, target);
  }

  private beginAt(target: RoadPoint, snap?: RoadSnapInfo, elevationM = 0): void {
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: withRoadEnd({
        ...snapshot.road,
        draftStart: target,
        draftStartNodeId: snap?.nodeId ?? 0,
        draftStartSegmentId: snap?.segmentId ?? 0,
        draftStartSegmentDistanceM: snap?.segmentDistanceM ?? 0,
        draftStartElevationM: elevationM,
        draftStartFollowsGround: this.drawsOnGround(),
        ...this.endHeight(elevationM),
        draftExtensionCorridorId: snap?.extensionCorridorId ?? 0,
        phase: "end"
      }, target),
      lastCommitFailure: null
    }));
  }

  private finish(result: { ok: boolean; error: string; failureCategory?: CommitFailureCategory; reasonCode?: string }, log: string): void {
    if (!result.ok) {
      this.ctx.store.setCommitFailure(result, log);
      return;
    }
    this.ctx.refreshRoadside();
    const scene = this.ctx.bridge.roadScene();
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      ground: { ...snapshot.ground, tiles: this.ctx.bridge.groundTiles() },
      roadside: { ...snapshot.roadside, fences: this.ctx.bridge.fences(), stretch: null },
      road: {
        ...snapshot.road,
        phase: "start",
        draftStartNodeId: 0,
        draftStartSegmentId: 0,
        draftStartSegmentDistanceM: 0,
        draftExtensionCorridorId: 0,
        markingDraftSegmentId: 0,
        activeEditPointIndex: -1,
        hoveredDeleteSegmentId: 0,
        hoveredLaneSegmentId: 0,
        hoveredLaneId: 0,
        selectedLaneSegmentId: 0,
        laneEditStage: "select",
        scene,
        selectedArea: scene.areas.find((area) => area.id === snapshot.road.selectedArea?.id) ?? null,
        previewMeshes: [],
        previewState: "none",
        previewRequest: null,
        previewIssue: "",
        lastError: ""
      },
      error: "",
      lastCommitFailure: null,
      logs: [...snapshot.logs, log]
    }));
  }

  private rejectInput(operation: string, error: string,
                      reasonCode: string): void {
    this.ctx.store.setCommitFailure({
      ok: false,
      error,
      failureCategory: CommitFailureCategory.InvalidInput,
      reasonCode
    }, operation);
  }

  private applyPreview(
    road: RoadToolState,
    preview: {
      ok: boolean;
      error: string;
      failureCategory?: CommitFailureCategory;
      meshes: RoadToolState["previewMeshes"];
    },
    request: ReturnType<typeof roadSegmentInput> = roadSegmentInput(road)
  ): void {
    this.ctx.store.update((snapshot) => ({
      ...snapshot,
      road: {
        ...road,
        previewMeshes: preview.ok ? preview.meshes : road.previewMeshes,
        previewState: preview.ok ? "valid" : road.previewState,
        previewRequest: request,
        previewIssue: "",
        lastError: ""
      }
    }));
  }
}
function editInput(road: RoadToolState) {
  const start = road.editPoints[0] ?? { x: 0, y: 0 };
  const end = road.editPoints.at(-1) ?? start;
  const handleA = road.editPoints[1] ?? start;
  const handleB = road.editPoints[2] ?? end;
  return {
    kind: road.editKind,
    startX: start.x,
    startY: start.y,
    endX: end.x,
    endY: end.y,
    handleAX: handleA.x,
    handleAY: handleA.y,
    handleBX: handleB.x,
    handleBY: handleB.y,
    startNodeId: 0,
    startSegmentId: 0,
    startSegmentDistanceM: 0,
    endNodeId: 0,
    endSegmentId: 0,
    endSegmentDistanceM: 0,
    extensionCorridorId: 0,
    connectToFirstNode: false,
    roadLayoutTemplateId: road.selectedRoadLayoutTemplateId
  };
}

function sameRoadPoint(a: RoadPoint, b: RoadPoint): boolean {
  return Math.hypot(a.x - b.x, a.y - b.y) <= 1e-6;
}

function laneChangeInput(road: RoadToolState) {
  return {
    corridorId: road.laneCorridorId,
    direction: road.selectedLaneDirection,
    side: road.laneSide,
    startSegmentId: road.laneTransitionStartSegmentId,
    startT: road.laneTransitionStartT,
    completeSegmentId: road.laneTransitionCompleteSegmentId,
    completeT: road.laneTransitionCompleteT
  };
}
function segmentPositionForSnap(
  road: RoadToolState,
  snap: RoadSnapInfo
): { segmentId: number; t: number } | null {
  const ref = road.scene.corridors
    .flatMap((corridor) => corridor.segments)
    .find((item) => item.segmentId === snap.segmentId);
  if (ref === undefined || ref.lengthM <= 1e-9) return null;
  return {
    segmentId: snap.segmentId,
    t: Math.max(0, Math.min(1, snap.segmentDistanceM / ref.lengthM))
  };
}

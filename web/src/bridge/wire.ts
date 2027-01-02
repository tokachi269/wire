import { SceneChanges } from "./sceneChanges";
import {
  loadWireModule,
  type RoadAddLaneInput,
  type RoadLaneChangeInput,
  type RoadSegmentResult,
  type RoadStateHandle,
  type WireModuleOptions,
  type WireStateHandle
} from "./wasm";
import type { SERVICE_RULES, ServiceAnswer } from "../service_lines";
import type {
  BackboneEdgeInfo,
  BundlePlacement,
  RandomBundleRule,
  RouteBundleVariationResult,
  BackboneBundleVariationInfo,
  BundleTemplateInfo,
  CableTemplateInfo,
  DefaultBundlePlacementInfo,
  EditResult,
  GenerationTiming,
  GeometrySettings,
  LayoutSettings,
  ModelAssemblyBootstrapInput,
  OperationResult,
  PathPickInfo,
  PoleInfo,
  PoleTemplateInfo,
  PortInfo,
  ResolvedPathPointInfo,
  SpanInfo,
  SupportNodeInfo,
  VisualPartInfo,
  VisualModelInstanceInfo,
  VisualSettings,
  VariationSettings,
  WireIntervalRequest,
  WireIntervalResult
} from "../model";
import type { BrokenLines, CornerCut, JunctionPriority, RoadCondition, RoadMeshData, RoadSceneData, RoadSegmentInput, RoadWearData } from "../road";
import type { GroundEditInput, GroundTileData } from "../ground";
import type { RoadStructureInput } from "../road_structures";
import type { PlannedQuarter, RefusedStreet, StreetPlanInput } from "../street_kinds";
import type { HouseOpening } from "../houses";
import type { RoadAreaData } from "../road_areas";
import {
  signsFrom,
  type FenceChoice,
  type FenceData,
  type PoleRow,
  type PoleRowPart,
  type PoleRowTail,
  type PoleRowTrunk,
  type SignData
} from "../roadside";
import type { PackedChanges, PackedList, RoadIntervalPreview, TerrainStateHandle } from "./wasm";
import {
  decodeBackboneEdges,
  decodePoles,
  decodePorts,
  decodeSpans,
  decodeSupportNodes,
  decodeVisualModels,
  decodeVisualParts
} from "./visual_scene";

import type { RoadSectionEditInput } from "./wasm";
import type { RoadEdgeOpening, RoadRunShapeInput, RoadSectionInput } from "../road_templates";

export interface VisualPartData {
  info: VisualPartInfo;
  samples: Float64Array;
}

export interface SceneData {
  parts: VisualPartData[];
  models: VisualModelInstanceInfo[];
  poles: PoleInfo[];
  supportNodes: SupportNodeInfo[];
  backboneEdges: BackboneEdgeInfo[];
  sceneRevision: number;
  changes?: SceneChanges;
  lastGenerationTiming?: GenerationTiming | null;
}

export interface WireIntervalPreview extends WireIntervalResult {
  parts: VisualPartData[];
  poles: PoleInfo[];
}

// A list kept across edits. An item away from the edit stays the same object and an
// untouched list the same array, so the viewer can tell at a glance.
class KeptList<T> {
  private readonly held = new Map<string, T>();
  private list: T[] = [];

  constructor(
    private readonly decode: (rows: PackedList) => T[],
    private readonly keyOf: (item: T) => string
  ) {}

  apply(changes: PackedChanges): T[] {
    if (changes.count === 0 && changes.removed.length === 0) return this.list;
    for (const key of changes.removed.split("\n")) this.held.delete(key);
    for (const item of this.decode(changes)) this.held.set(this.keyOf(item), item);
    this.list = [...this.held.values()];
    return this.list;
  }
}

export class WireBridge {
  private drawnGround: GroundTileData[] = [];
  private signValues: Float64Array = new Float64Array();
  private heldSigns: SignData[] = [];
  private modelBootstrap: ModelAssemblyBootstrapInput | null = null;
  // The world as the viewer has it. An edit sends back the parts it changed,
  // and every other part keeps the object the viewer already drew.
  private readonly worldParts = new Map<string, {
    part: VisualPartData;
    models: VisualModelInstanceInfo[];
    slot: number;
  }>();
  // The viewer is handed the same two lists it had, with this edit's parts put
  // in: building them again from the whole world is what an edit used to cost.
  private readonly scenePartList: VisualPartData[] = [];
  private readonly scenePartKeyBySlot: string[] = [];
  private readonly sceneModelList: VisualModelInstanceInfo[] = [];
  private readonly sceneModelKeyBySlot: string[] = [];
  private readonly sceneModelSlots = new Map<string, number>();

  private constructor(
    private readonly state: WireStateHandle,
    private readonly roadState: RoadStateHandle,
    private readonly terrainState: TerrainStateHandle,
    private readonly wasmBuildSourceHash: string,
    private readonly wasmBuildVersion: string
  ) {
    this.roadState.useGround(this.terrainState);
  }

  static async create(options?: WireModuleOptions): Promise<WireBridge> {
    const module = await loadWireModule(options);
    return new WireBridge(
      new module.WireState(),
      new module.RoadState(),
      new module.TerrainState(),
      module.wireBuildSourceHash(),
      module.wireBuildVersion()
    );
  }

  buildIdentity(): { sourceHash: string; version: string } {
    return { sourceHash: this.wasmBuildSourceHash, version: this.wasmBuildVersion };
  }

  generate(
    points: Float64Array,
    bundlePlacements: BundlePlacement[],
    intervalM?: number,
    poleTypeId?: number,
    directionMode?: number,
    maxTiltDeg?: number,
    nodeSpecs?: Array<{ pointIndex: number; supportKind: number; nodeId: string }>
  ): EditResult;
  generate(
    points: Float64Array,
    bundleTemplateIds: number[],
    intervalM?: number,
    poleTypeId?: number,
    counts?: number[],
    directionMode?: number,
    maxTiltDeg?: number,
    nodeSpecs?: Array<{ pointIndex: number; supportKind: number; nodeId: string }>
  ): EditResult;
  generate(
    points: Float64Array,
    bundleInput: BundlePlacement[] | number[],
    intervalM = 0,
    poleTypeId = 1,
    countsOrDirection: number[] | number = 0,
    directionOrTilt = 0,
    tiltOrSpecs: number | Array<{ pointIndex: number; supportKind: number; nodeId: string }> = 0,
    legacyNodeSpecs: Array<{ pointIndex: number; supportKind: number; nodeId: string }> = []
  ): EditResult {
    const isPlacementInput = bundleInput.length === 0 || typeof bundleInput[0] === "object";
    const bundlePlacements = isPlacementInput
      ? bundleInput as BundlePlacement[]
      : (bundleInput as number[]).map((bundleTemplateId, index) => {
          const template = this.bundleTemplates().find((item) => item.id === bundleTemplateId);
          return {
            id: index + 1,
            bundleTemplateId,
            count: Array.isArray(countsOrDirection)
              ? countsOrDirection[index] ?? template?.defaultCount ?? 1
              : template?.defaultCount ?? 1,
            explicit: false,
            height: 0,
            offset: 0,
            spacing: template?.defaultSpacing ?? 0.2
          };
        });
    const directionMode = isPlacementInput
      ? countsOrDirection as number
      : directionOrTilt;
    const maxTiltDeg = isPlacementInput
      ? directionOrTilt
      : typeof tiltOrSpecs === "number" ? tiltOrSpecs : 0;
    const nodeSpecs = isPlacementInput
      ? Array.isArray(tiltOrSpecs) ? tiltOrSpecs : []
      : legacyNodeSpecs;
    return this.state.generatePlacements(
      points,
      bundlePlacements,
      intervalM,
      poleTypeId,
      directionMode,
      maxTiltDeg,
      nodeSpecs
    );
  }

  resolveBranchPick(
    input: PathPickInfo,
    selectedBundleTemplateIds: number[]
  ): ResolvedPathPointInfo {
    return this.state.resolveBranchPick(input, selectedBundleTemplateIds);
  }

  resolveBundleVariationBranchPick(
    input: PathPickInfo,
    variationId: string
  ): ResolvedPathPointInfo {
    return this.state.resolveBundleVariationBranchPick(input, variationId);
  }

  resolveRouteBundleVariation(
    rules: RandomBundleRule[],
    routeSeed: number,
    preferredSideSign: number,
    poleTypeId: number
  ): RouteBundleVariationResult {
    return this.state.resolveRouteBundleVariation(
      rules, routeSeed, preferredSideSign, poleTypeId
    );
  }

  generateBundleVariation(
    points: Float64Array,
    rules: RandomBundleRule[],
    routeSeed: number,
    preferredSideSign: number,
    intervalM: number,
    poleTypeId: number,
    directionMode: number,
    maxTiltDeg: number,
    nodeSpecs: Array<{ pointIndex: number; supportKind: number; nodeId: string }> = []
  ): EditResult {
    return this.state.generateBundleVariation(
      points, rules, routeSeed, preferredSideSign, intervalM, poleTypeId,
      directionMode, maxTiltDeg, nodeSpecs
    );
  }

  /** Runs the lines of a route on, the same number in the same places. */
  extendBundleVariation(
    variationId: string,
    points: Float64Array,
    poleTypeId: number,
    directionMode: number,
    maxTiltDeg: number,
    nodeSpecs: Array<{ pointIndex: number; supportKind: number; nodeId: string }>
  ): EditResult {
    return this.state.extendBundleVariation(variationId, points, 0, poleTypeId, directionMode, maxTiltDeg, nodeSpecs);
  }

  backboneBundleVariationForBundle(bundleId: string): BackboneBundleVariationInfo {
    return this.state.backboneBundleVariationForBundle(bundleId);
  }

  backboneBundleVariation(variationId: string): BackboneBundleVariationInfo {
    return this.state.backboneBundleVariation(variationId);
  }

  applyBackboneBundleVariation(
    variationId: string,
    rules: RandomBundleRule[],
    routeSeed: number,
    preferredSideSign: number,
    poleTypeId: number
  ): OperationResult {
    return this.state.applyBackboneBundleVariation(
      variationId, rules, routeSeed, preferredSideSign, poleTypeId
    );
  }

  previewWireInterval(input: WireIntervalRequest): WireIntervalPreview {
    const prepared = this.prepareWireInterval(input, true);
    if (!prepared.ok) return { ...prepared, parts: [], poles: [] };
    const preview = input.variationId !== undefined
      ? this.state.previewExtendBundleVariation(
        input.variationId, prepared.points, input.intervalM, input.poleTypeId,
        input.directionMode, input.maxTiltDeg, prepared.nodeSpecs
      )
      : input.variationRules !== undefined && input.routeSeed !== undefined
        ? this.state.previewBundleVariation(
          prepared.points, input.variationRules, input.routeSeed,
          input.preferredSideSign ?? 0, input.intervalM, input.poleTypeId,
          input.directionMode, input.maxTiltDeg, prepared.nodeSpecs
        )
        : this.state.previewPlacements(
          prepared.points, input.bundlePlacements, input.intervalM,
          input.poleTypeId, input.directionMode, input.maxTiltDeg,
          prepared.nodeSpecs
        );
    if (!preview.ok) {
      return {
        ...preview,
        endpoint: prepared.endpoint,
        endpointSpec: prepared.endpointSpec,
        parts: [],
        poles: []
      };
    }
    const sceneSamples = new Float64Array(preview.samples);
    const generatedSpanIds = new Set(preview.generatedSpanIds ?? []);
    return {
      ...preview,
      endpoint: prepared.endpoint,
      endpointSpec: prepared.endpointSpec,
      parts: decodeVisualParts(preview)
        .filter((info) => generatedSpanIds.has(info.sourceSpanId))
        .map((info) => ({
          info,
          samples: sceneSamples.subarray(info.sampleOffset, info.sampleOffset + info.sampleCount * 3)
        })),
      poles: preview.poles
    };
  }

  generateWireInterval(input: WireIntervalRequest): WireIntervalResult {
    const prepared = this.prepareWireInterval(input, false);
    if (!prepared.ok) return prepared;
    const generated = input.variationId !== undefined
      ? this.state.extendBundleVariation(
        input.variationId, prepared.points, input.intervalM,
        input.poleTypeId, input.directionMode,
        input.maxTiltDeg, prepared.nodeSpecs
      )
      : input.variationRules !== undefined && input.routeSeed !== undefined
        ? this.state.generateBundleVariation(
          prepared.points, input.variationRules, input.routeSeed,
          input.preferredSideSign ?? 0, input.intervalM, input.poleTypeId,
          input.directionMode, input.maxTiltDeg, prepared.nodeSpecs
        )
        : this.state.generatePlacements(
          prepared.points, input.bundlePlacements, input.intervalM,
          input.poleTypeId, input.directionMode, input.maxTiltDeg,
          prepared.nodeSpecs
        );
    return {
      ...generated,
      endpoint: prepared.endpoint,
      endpointSpec: prepared.endpointSpec
    };
  }

  private prepareWireInterval(input: WireIntervalRequest, preview: boolean): WireIntervalResult & {
    points: Float64Array;
    nodeSpecs: Array<{ pointIndex: number; supportKind: number; nodeId: string }>;
  } {
    let endpoint = input.points[1];
    let endpointSpec = input.pointSpecs[1];
    if (input.targetPick !== undefined) {
      const selected = [...new Set(
        input.bundlePlacements.map((placement) => placement.bundleTemplateId)
      )];
      const resolved = input.variationId !== undefined
        ? this.state.resolveBundleVariationBranchPick(
          input.targetPick, input.variationId
        )
        : preview
          ? this.state.previewResolveBranchPick(input.targetPick, selected)
          : this.state.resolveBranchPick(input.targetPick, selected);
      if (!resolved.ok) {
        return {
          ...emptyWireIntervalResult(endpoint, endpointSpec, resolved.error),
          points: new Float64Array(),
          nodeSpecs: []
        };
      }
      endpoint = [resolved.positionX, resolved.positionY, resolved.positionZ];
      endpointSpec = { supportKind: resolved.supportKind, nodeId: resolved.nodeId };
    }
    const points = new Float64Array([...input.points[0], ...endpoint]);
    const nodeSpecs = [input.pointSpecs[0], endpointSpec]
      .map((spec, pointIndex) => spec === null ? null : ({ pointIndex, ...spec }))
      .filter((spec): spec is { pointIndex: number; supportKind: number; nodeId: string } => spec !== null);
    return {
      ...emptyWireIntervalResult(endpoint, endpointSpec, ""),
      ok: true,
      points,
      nodeSpecs
    };
  }

  clearPendingSupportNodes(): OperationResult {
    return this.state.clearPendingSupportNodes();
  }

  bundleTemplates(): BundleTemplateInfo[] {
    const templates: BundleTemplateInfo[] = [];
    for (let index = 0; index < this.state.bundleTemplateCount(); index += 1) {
      templates.push(this.state.bundleTemplate(index));
    }
    return templates;
  }

  updateBundleTemplate(template: BundleTemplateInfo): OperationResult {
    return this.state.updateBundleTemplate(template);
  }

  resolveDefaultBundlePlacement(
    bundleTemplateId: number,
    poleTypeId: number,
    count: number
  ): DefaultBundlePlacementInfo {
    return this.state.resolveDefaultBundlePlacement(bundleTemplateId, poleTypeId, count);
  }

  updateBackboneBundlePlacement(
    bundleId: string,
    placement: BundlePlacement
  ): OperationResult {
    return this.state.updateBackboneBundlePlacement(bundleId, placement);
  }

  applyRelatedPoleType(bundleTemplateId: number): OperationResult {
    return this.state.applyRelatedPoleType(bundleTemplateId);
  }

  cableTemplates(): CableTemplateInfo[] {
    const templates: CableTemplateInfo[] = [];
    for (let index = 0; index < this.state.cableTemplateCount(); index += 1) {
      templates.push(this.state.cableTemplate(index));
    }
    return templates;
  }

  updateCableTemplate(
    template: CableTemplateInfo,
    preferredSpanIds: string[]
  ): OperationResult {
    return this.state.updateCableTemplate(template, preferredSpanIds);
  }

  poleTemplates(): PoleTemplateInfo[] {
    const templates: PoleTemplateInfo[] = [];
    for (let index = 0; index < this.state.poleTemplateCount(); index += 1) {
      templates.push(this.state.poleTemplate(index));
    }
    return templates;
  }

  updatePoleTemplate(template: PoleTemplateInfo): OperationResult {
    return this.state.updatePoleTemplate(template);
  }

  configureModelAssemblies(input: ModelAssemblyBootstrapInput): OperationResult {
    const result = this.state.configureModelAssemblies(input);
    if (result.ok) this.modelBootstrap = input;
    return result;
  }

  geometrySettings(): GeometrySettings {
    return this.state.geometrySettings();
  }

  updateGeometrySettings(settings: GeometrySettings): OperationResult {
    return this.state.updateGeometrySettings(settings);
  }

  layoutSettings(): LayoutSettings {
    return this.state.layoutSettings();
  }

  updateLayoutSettings(settings: LayoutSettings): OperationResult {
    return this.state.updateLayoutSettings(settings);
  }

  visualSettings(): VisualSettings {
    return this.state.visualSettings();
  }

  updateVisualSettings(settings: VisualSettings): OperationResult {
    return this.state.updateVisualSettings(settings);
  }

  variationSettings(): VariationSettings {
    return this.state.variationSettings();
  }

  updateVariationSettings(settings: VariationSettings): OperationResult {
    return this.state.updateVariationSettings(settings);
  }

  applyPoleTilt(poleIds: string[], maxTiltDeg: number): OperationResult {
    return this.state.applyPoleTilt(poleIds, maxTiltDeg);
  }

  resetSpanReferenceLengths(): OperationResult {
    return this.state.resetSpanReferenceLengths();
  }

  saveStateBytes(): Uint8Array {
    // The view points into wasm memory, which the next call may move.
    return new Uint8Array(this.state.saveStateBytes());
  }

  pushUndoSnapshot(): OperationResult {
    return this.state.pushUndoSnapshot();
  }

  beginPreviewEdit(): void {
    this.state.beginPreviewEdit();
  }

  cancelPreviewEdit(): void {
    this.state.cancelPreviewEdit();
  }

  redoLastEdit(): OperationResult {
    return this.state.redoLastEdit();
  }

  undoLastEdit(): OperationResult {
    return this.state.undoLastEdit();
  }

  dropUndoSnapshot(): void {
    this.state.dropUndoSnapshot();
  }

  /** Makes one step of whatever `edits` does, to be undone at once. */
  asOneStep<T>(edits: () => T): T {
    this.state.beginUndoStep();
    try {
      return edits();
    } finally {
      this.state.endUndoStep();
    }
  }

  undoDepth(): number {
    return this.state.undoDepth();
  }

  /** `drawsLater` leaves the wires and what hangs on the poles to drawNearest(). */
  loadStateBytes(bytes: Uint8Array, drawsLater = false): OperationResult {
    return this.modelBootstrap === null
      ? this.state.loadStateBytes(bytes)
      : this.state.loadStateBytesWithModels(bytes, this.modelBootstrap, drawsLater);
  }

  /** Draws about `most` of the wires still undrawn, the nearest first, and tells how many are left. */
  drawNearest(x: number, y: number, most: number): number {
    const drawn = this.state.drawNearest(x, y, most);
    if (!drawn.ok) throw new Error(drawn.error);
    return drawn.left;
  }

  // An edit leaves most of the world alone, and the lists it did not touch are
  // handed back as they were, so the viewer can tell at a glance.
  private readonly poleList = new KeptList(decodePoles, (pole) => pole.id);
  private readonly nodeList = new KeptList(decodeSupportNodes, (node) => node.id);
  private readonly edgeList = new KeptList(decodeBackboneEdges, (edge) => `${edge.nodeAId}|${edge.nodeBId}`);

  // Nothing draws ports or spans, so the whole world's worth of them is not
  // handed over per edit; the panels that list them ask pole by pole.
  private readonly portsByPole = new Map<string, PortInfo[]>();
  private readonly spansByPole = new Map<string, SpanInfo[]>();

  portsOfPole(poleId: string): PortInfo[] {
    const held = this.portsByPole.get(poleId);
    if (held !== undefined) return held;
    const ports = decodePorts(this.state.portsOfPole(poleId));
    this.portsByPole.set(poleId, ports);
    return ports;
  }

  spansOfPole(poleId: string): SpanInfo[] {
    const held = this.spansByPole.get(poleId);
    if (held !== undefined) return held;
    const spans = decodeSpans(this.state.spansOfPole(poleId));
    this.spansByPole.set(poleId, spans);
    return spans;
  }

  spanById(spanId: string): SpanInfo | null {
    return this.state.spanById(spanId);
  }

  /** The lines from the poles as they stand to the houses of serviceNumbers(). */
  serviceLines(numbers: number[], rules: typeof SERVICE_RULES): ServiceAnswer {
    return this.state.serviceLines(numbers, rules);
  }

  stayWires(obstacles: number[]): Float64Array {
    return this.state.stayWires(obstacles);
  }

  unownedPorts(): PortInfo[] {
    return decodePorts(this.state.unownedPorts());
  }

  allPorts(): PortInfo[] {
    return decodePorts(this.state.ports());
  }

  allSpans(): SpanInfo[] {
    return decodeSpans(this.state.spans());
  }

  private dropWorldPart(partKey: string): void {
    const held = this.worldParts.get(partKey);
    if (held === undefined) return;
    this.changes.part(partKey, null);
    this.worldParts.delete(partKey);
    for (const model of held.models) this.dropSceneModel(model.stableKey);
    const last = this.scenePartList.length - 1;
    const movedKey = this.scenePartKeyBySlot[last];
    if (held.slot !== last) {
      this.scenePartList[held.slot] = this.scenePartList[last];
      this.scenePartKeyBySlot[held.slot] = movedKey;
      const moved = this.worldParts.get(movedKey);
      if (moved !== undefined) moved.slot = held.slot;
    }
    this.scenePartList.length = last;
    this.scenePartKeyBySlot.length = last;
  }

  private putSceneModel(model: VisualModelInstanceInfo): void {
    this.changes.model(model.stableKey, model);
    const slot = this.sceneModelSlots.get(model.stableKey);
    if (slot !== undefined) {
      this.sceneModelList[slot] = model;
      return;
    }
    this.sceneModelSlots.set(model.stableKey, this.sceneModelList.length);
    this.sceneModelKeyBySlot.push(model.stableKey);
    this.sceneModelList.push(model);
  }

  private dropSceneModel(stableKey: string): void {
    const slot = this.sceneModelSlots.get(stableKey);
    if (slot === undefined) return;
    this.changes.model(stableKey, null);
    this.sceneModelSlots.delete(stableKey);
    const last = this.sceneModelList.length - 1;
    if (slot !== last) {
      const movedKey = this.sceneModelKeyBySlot[last];
      this.sceneModelList[slot] = this.sceneModelList[last];
      this.sceneModelKeyBySlot[slot] = movedKey;
      this.sceneModelSlots.set(movedKey, slot);
    }
    this.sceneModelList.length = last;
    this.sceneModelKeyBySlot.length = last;
  }

  // The scene lists are kept across edits and written in place, so their
  // identity cannot say whether the viewer has to draw again.
  private sceneRevision = 0;
  private readonly changes = new SceneChanges();
  private lines = { version: 0, text: "" };

  scene(): SceneData {
    const visual = this.state.visualSceneUpdate();
    if (visual.whole || visual.wholeModels !== false || visual.partCount > 0 ||
        (visual.removedCount ?? 0) > 0 || (visual.removedModelCount ?? 0) > 0 ||
        visual.standaloneModelCount > 0) {
      this.sceneRevision += 1;
      this.changes.next(this.sceneRevision);
    }
    if (visual.whole || visual.wholeModels !== false) this.changes.forget();
    const parts = decodeVisualParts(visual);
    const decodedModels = decodeVisualModels(visual);
    // The WASM view is one scene-owned scratch buffer. Copy it before any
    // subsequent state call, then keep zero-copy subarray views per part.
    const sceneSamples = new Float64Array(visual.samples);
    if (visual.whole) {
      this.worldParts.clear();
      this.scenePartList.length = 0;
      this.scenePartKeyBySlot.length = 0;
    } else {
      const removed = (visual.removedText ?? "").split("\n");
      for (let index = 0; index < (visual.removedCount ?? 0); index += 1) {
        this.dropWorldPart(removed[index]);
      }
    }
    if (visual.wholeModels !== false) {
      this.sceneModelList.length = 0;
      this.sceneModelSlots.clear();
      this.sceneModelKeyBySlot.length = 0;
    } else {
      const removed = (visual.removedModelText ?? "").split("\n");
      for (let index = 0; index < (visual.removedModelCount ?? 0); index += 1) {
        this.dropSceneModel(removed[index]);
      }
    }
    for (let index = 0; index < visual.standaloneModelCount; index += 1) {
      this.putSceneModel(decodedModels[index]);
    }
    let modelIndex = visual.standaloneModelCount;
    for (const info of parts) {
      const held = this.worldParts.get(info.partKey);
      const part = {
        info,
        samples: sceneSamples.subarray(info.sampleOffset, info.sampleOffset + info.sampleCount * 3)
      };
      const fittings = decodedModels.slice(modelIndex, modelIndex + info.fittingCount);
      modelIndex += info.fittingCount;
      this.changes.part(info.partKey, part);
      if (held !== undefined) {
        const live = new Set(fittings.map((model) => model.stableKey));
        for (const model of held.models) {
          if (!live.has(model.stableKey)) this.dropSceneModel(model.stableKey);
        }
      }
      for (const model of fittings) this.putSceneModel(model);
      if (held !== undefined) {
        held.part = part;
        held.models = fittings;
        this.scenePartList[held.slot] = part;
        continue;
      }
      const slot = this.scenePartList.length;
      this.scenePartList.push(part);
      this.scenePartKeyBySlot.push(info.partKey);
      this.worldParts.set(info.partKey, { part, models: fittings, slot });
    }

    const lists = this.state.sceneListChanges();
    const poles = this.poleList.apply(lists.poles);
    const supportNodes = this.nodeList.apply(lists.nodes);
    const backboneEdges = this.edgeList.apply(lists.edges);
    this.portsByPole.clear();
    this.spansByPole.clear();
    const timing = this.state.lastGenerationTiming();
    const lastGenerationTiming = timing.totalMs > 0 ? timing : null;
    return {
      parts: this.scenePartList,
      models: this.sceneModelList,
      poles,
      supportNodes,
      backboneEdges,
      sceneRevision: this.sceneRevision,
      changes: this.changes,
      lastGenerationTiming
    };
  }

  clearPoleOrientationOverride(poleId: string): OperationResult {
    return this.state.clearPoleOrientationOverride(poleId);
  }

  clearSpanSocketOverride(spanId: string, isStartEndpoint: boolean): OperationResult {
    return this.state.clearSpanSocketOverride(spanId, isStartEndpoint);
  }

  clearSpanBranchDownOverride(spanId: string): OperationResult {
    return this.state.clearSpanBranchDownOverride(spanId);
  }

  roadAddSegment(input: RoadSegmentInput): RoadSegmentResult {
    return this.roadState.addSegment(input);
  }

  roadPreviewSegment(input: RoadSegmentInput): OperationResult & { meshes: RoadMeshData[] } {
    return this.roadState.previewSegment(input);
  }

  roadPreviewInterval(input: RoadSegmentInput): RoadIntervalPreview {
    return this.roadState.previewInterval(input);
  }

  /** Drawn from the next read of the road on. */
  setRoadShapes(shapes: RoadRunShapeInput[]): OperationResult {
    return this.roadState.setRunShapes(shapes);
  }

  roadScene(): RoadSceneData {
    return this.roadState.scene();
  }

  roadDeleteSegment(segmentId: number): OperationResult {
    return this.roadState.deleteSegment(segmentId);
  }

  roadSetSegmentCondition(segmentId: number, { laidYears, dirt }: RoadCondition): OperationResult {
    return this.roadState.setSegmentCondition(segmentId, laidYears, dirt);
  }

  roadSetSegmentStructure(segmentId: number, structure: RoadStructureInput | null): OperationResult {
    return this.roadState.setSegmentStructure(segmentId, structure);
  }

  roadAddLane(input: RoadAddLaneInput): OperationResult & { laneId?: number } {
    return this.roadState.addLane(input);
  }

  roadEndLane(input: RoadLaneChangeInput): OperationResult & { laneId?: number } {
    return this.roadState.endLane(input);
  }

  roadMoveNode(nodeId: number, x: number, y: number): OperationResult {
    return this.roadState.moveNode({ nodeId, x, y });
  }

  roadPreviewMoveNode(
    nodeId: number,
    x: number,
    y: number
  ): OperationResult & { meshes: RoadMeshData[] } {
    return this.roadState.previewMoveNode({ nodeId, x, y });
  }

  roadEditSegment(segmentId: number, input: RoadSegmentInput): OperationResult {
    return this.roadState.editSegment(segmentId, input);
  }

  roadPreviewEditSegment(segmentId: number, input: RoadSegmentInput): OperationResult & { meshes: RoadMeshData[] } {
    return this.roadState.previewEditSegment(segmentId, input);
  }

  roadAddRoadLayoutTemplate(
    input: RoadSectionInput
  ): OperationResult & { roadLayoutTemplateId?: number } {
    return this.roadState.addRoadLayoutTemplate(input);
  }

  roadUpdateRoadLayoutTemplate(input: RoadSectionEditInput): OperationResult {
    return this.roadState.updateRoadLayoutTemplate(input);
  }

  setArea(area: RoadAreaData): OperationResult & { areaId?: number } {
    return this.roadState.setArea(area);
  }

  removeArea(areaId: number): OperationResult {
    return this.roadState.removeArea(areaId);
  }

  previewArea(area: RoadAreaData): OperationResult & { meshes: RoadMeshData[] } {
    return this.roadState.previewArea(area);
  }

  layStreets(input: StreetPlanInput): OperationResult & { laid?: number; refused?: RefusedStreet[]; quarters?: PlannedQuarter[] } {
    return this.roadState.layStreets(input);
  }

  roadUndoSegment(): OperationResult {
    return this.roadState.undoSegment();
  }

  roadClear(): OperationResult {
    return this.roadState.clear();
  }

  roadSaveState(): string {
    return this.roadState.saveState();
  }

  roadLoadState(text: string): OperationResult {
    return this.roadState.loadState(text);
  }

  groundBeginStroke(): void {
    this.terrainState.beginStroke();
  }

  groundEdit(input: GroundEditInput): OperationResult {
    return this.terrainState.edit(input);
  }

  roadFitToGround(): OperationResult {
    return this.roadState.fitToGround();
  }

  groundUndo(): boolean {
    return this.terrainState.undo();
  }

  groundClear(): void {
    this.terrainState.clear();
  }

  groundHeightAt(x: number, y: number): number | null {
    return this.terrainState.heightAt(x, y);
  }

  groundPick(
    origin: [number, number, number],
    toward: [number, number, number],
    aboveM: number
  ): [number, number, number] | null {
    return this.terrainState.pick(...origin, ...toward, aboveM);
  }

  /** The ground as the roads leave it. The same array while nothing changed. */
  groundTiles(): GroundTileData[] {
    const tiles = this.roadState.groundTiles(this.terrainState);
    if (tiles.length !== this.drawnGround.length || tiles.some((tile, index) => tile !== this.drawnGround[index])) {
      this.drawnGround = tiles;
    }
    return this.drawnGround;
  }

  /** What stands beside the roads, on the ground `groundTiles` last gave. */
  fences(): FenceData[] {
    return this.roadState.fences(this.terrainState);
  }

  /** Keeps the poles beside their roads after an edit to either. Whether any moved. */
  settlePoles(): boolean {
    return this.roadState.settlePoles(this.state);
  }

  /** Where poles would stand along the side of the road nearest here. */
  poleRow(x: number, y: number, spacingM: number): PoleRow {
    return this.roadState.poleRow(x, y, spacingM, this.state);
  }

  poleRowJoin(from: ArrayLike<number>, toward: ArrayLike<number>, ownNodeIds: string[], bundleTemplateIds: number[]): PathPickInfo | null {
    return this.roadState.poleRowJoin(from, toward, ownNodeIds, bundleTemplateIds, this.state);
  }

  poleRowTrunk(part: PoleRowPart, bundleTemplateId: number): PoleRowTrunk | null {
    return this.roadState.poleRowTrunk(part.points, part.before, part.after, part.awaits, bundleTemplateId, this.state);
  }

  poleRowTails(newNodeIds: string[]): PoleRowTail[] {
    return this.roadState.poleRowTails(newNodeIds, this.state);
  }

  /** The same list as last time while nothing about it has changed. */
  signs(): SignData[] {
    const values = this.roadState.signs(this.state);
    if (values.length !== this.signValues.length || values.some((value, index) => value !== this.signValues[index])) {
      this.signValues = values;
      this.heldSigns = signsFrom(values);
    }
    return this.heldSigns;
  }

  /** The lines of the scene last read that something stands on, and what to draw instead. */
  brokenLines(): BrokenLines[] {
    return this.roadState.brokenLines(this.state);
  }

  /** Where the paving was closed again round what stands in it. */
  patches(): RoadWearData[] {
    return this.roadState.patches(this.state);
  }

  signOutline(x: number, y: number): Float64Array | null {
    return this.roadState.signOutline(x, y);
  }

  toggleSign(x: number, y: number): OperationResult {
    return this.roadState.toggleSign(x, y);
  }

  fenceStretch(x: number, y: number): Float64Array | null {
    return this.roadState.fenceStretch(x, y);
  }

  setFence(x: number, y: number, kind: FenceChoice): OperationResult {
    return this.roadState.setFence(x, y, kind);
  }

  /** The roads as JSON for what is built on the blocks between them. */
  blockLines(): string {
    const version = this.roadState.roadsVersion();
    if (this.lines.version !== version) this.lines = { version, text: this.roadState.blockLines() };
    return this.lines.text;
  }

  /** Six numbers for each road, side (1 the left), distance, metres on along its edge and reach into the road, as bindings.cpp has them. */
  kerbSteps(asked: number[]): Float64Array {
    return this.roadState.kerbSteps(asked);
  }

  /** Lowers the edge where houses want it and nowhere else, besides what was lowered by hand. */
  setHouseOpenings(openings: HouseOpening[], shape: RoadEdgeOpening): OperationResult & { leftOut?: number } {
    return this.roadState.setHouseOpenings(openings, shape);
  }

  edgeOpening(x: number, y: number, lengthM: number): Float64Array | null {
    return this.roadState.edgeOpening(x, y, lengthM);
  }

  toggleEdgeOpening(x: number, y: number, opening: RoadEdgeOpening): OperationResult {
    return this.roadState.toggleEdgeOpening(x, y, opening);
  }

  junctionOutline(x: number, y: number, oneCorner: boolean): Float64Array | null {
    return this.roadState.junctionOutline(x, y, oneCorner);
  }

  setJunctionPriority(x: number, y: number, priority: JunctionPriority): OperationResult {
    return this.roadState.setJunctionPriority(x, y, priority);
  }

  setCornerCut(x: number, y: number, cut: CornerCut): OperationResult {
    return this.roadState.setCornerCut(x, y, cut);
  }

  groundSaveState(): string {
    return this.terrainState.saveState();
  }

  groundLoadState(text: string): OperationResult {
    return this.terrainState.loadState(text);
  }

  dispose(): void {
    this.terrainState.delete();
    this.roadState.delete();
    this.state.delete();
  }
}

function emptyWireIntervalResult(
  endpoint: [number, number, number],
  endpointSpec: { supportKind: number; nodeId: string } | null,
  error: string
): WireIntervalResult {
  return {
    ok: error.length === 0,
    error,
    generatedPoleCount: 0,
    generatedSpanCount: 0,
    totalMs: 0,
    timing: {
      stateCopyMs: 0,
      prepareMs: 0,
      checkMs: 0,
      pairsMs: 0,
      preflightMs: 0,
      intentMs: 0,
      supportGroupsMs: 0,
      emitMs: 0,
      saveGraphMs: 0,
      rulesMs: 0,
      layoutMs: 0,
      geomMs: 0,
      drawMs: 0,
      cacheMs: 0,
      finishMs: 0,
      totalMs: 0
    },
    endpoint,
    endpointSpec
  };
}

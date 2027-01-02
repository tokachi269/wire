import { framePassed } from "../frames";
import type { WireBridge } from "../bridge/wire";
import type {
  BundlePlacement,
  BundleTemplateInfo,
  CableTemplateInfo,
  GeometrySettings,
  LayoutSettings,
  PathPickInfo,
  PoleTemplateInfo,
  PortInfo,
  RouteVariationControls,
  SpanInfo,
  SceneContentSyncStats,
  VariationSettings,
  VisualSettings
} from "../model";
import type { ActiveTool, DrawActionResult, SelectionKind, ViewerStore, WalkStyle, WireOperation, WorldPoint } from "../store/viewer";
import type { WorkspaceCache, WorkspaceDocument } from "../store/workspace";
import { ViewerActionContext } from "./context";
import { DrawActions } from "./draw_actions";
import { PoleRowActions } from "./pole_row_actions";
import { DrawSessionController, type DrawPick } from "./draw_session";
import { SelectionActions } from "./selection_actions";
import type { GroundOperation, GroundToolState } from "../ground";
import type { RoadCondition, RoadSnapInfo } from "../road";
import type { RoadSectionAdjustments, RoadSideKey } from "../road_templates";
import type { District, HouseView } from "../houses";
import { GroundActions } from "./ground_actions";
import { HouseActions } from "./house_actions";
import { dressedForSample, SampleActions, type Sample } from "./sample_actions";
import { ServiceActions } from "./service_actions";
import { LineActions } from "./line_actions";
import { KerbSlopeActions } from "./kerb_slope_actions";
import { StayActions } from "./stay_actions";
import type { RoadCarrier } from "../road_structures";
import { RoadActions } from "./road_actions";
import { SettingsActions } from "./settings_actions";
import { TemplateActions } from "./template_actions";
import { WorkspaceActions } from "./workspace_actions";

export class ViewerActions {
  private readonly ctx: ViewerActionContext;
  private readonly draw: DrawActions;
  private readonly poleRows: PoleRowActions;
  private readonly drawSession: DrawSessionController;
  private readonly selection: SelectionActions;
  private readonly road: RoadActions;
  private readonly ground: GroundActions;
  private readonly settings: SettingsActions;
  private readonly templates: TemplateActions;
  private readonly workspace: WorkspaceActions;
  private readonly houses: HouseActions;
  private readonly services: ServiceActions;
  private readonly lines: LineActions;
  private readonly stays: StayActions;
  private readonly kerbSlopes: KerbSlopeActions;
  private readonly samples: SampleActions;
  private sample: Sample | null = null;

  constructor(
    bridge: WireBridge,
    store: ViewerStore,
    workspaceCache: WorkspaceCache | null = null
  ) {
    this.ctx = new ViewerActionContext(bridge, store, workspaceCache);
    this.draw = new DrawActions(this.ctx);
    this.poleRows = new PoleRowActions(this.ctx);
    this.selection = new SelectionActions(this.ctx);
    this.road = new RoadActions(this.ctx);
    this.ground = new GroundActions(this.ctx);
    this.drawSession = new DrawSessionController(
      () => this.ctx.readSnapshot().activeTool,
      {
        road: {
          primary: (point, pick) => this.road.addViewportPoint(point, roadPick(pick)),
          confirm: () => this.road.confirmSession(),
          preview: (point, pick) => this.road.previewViewportPoint(point, roadPick(pick)),
          leave: () => this.road.clearPreview(),
          enter: () => this.road.commitPath(),
          escape: () => this.road.cancelSession(),
          undo: () => this.road.undoCommitted()
        },
        ground: {
          primary: (point) => this.ground.beginStroke(point),
          confirm: () => ({ kind: "ignored", reasonCode: "nothing-to-confirm" }),
          // The scene draws the brush ring itself.
          preview: () => {},
          leave: () => {},
          enter: () => this.ground.endStroke(),
          escape: () => this.ground.endStroke(),
          undo: () => this.ground.undo()
        },
        wire: {
          primary: (point, pick) => this.laysRows()
            ? this.poleRows.lay(point)
            : this.draw.primaryViewportPoint(point, wirePick(pick)),
          confirm: () => this.draw.confirmSession(),
          preview: (point, pick) => this.laysRows()
            ? this.poleRows.preview(point)
            : this.draw.previewViewportPoint(point, wirePick(pick)),
          leave: () => {
            this.poleRows.clear();
            this.draw.clearPreview();
          },
          enter: () => this.draw.finishSession(),
          escape: () => {
            this.poleRows.clear();
            return this.draw.cancelSession();
          },
          undo: () => this.draw.undoCommitted(() => this.selection.clearSelection())
        }
      }
    );
    this.settings = new SettingsActions(this.ctx);
    this.templates = new TemplateActions(this.ctx);
    this.houses = new HouseActions(this.ctx);
    this.services = new ServiceActions(this.ctx);
    this.lines = new LineActions(this.ctx);
    this.stays = new StayActions(this.ctx);
    this.kerbSlopes = new KerbSlopeActions(this.ctx);
    this.workspace = new WorkspaceActions(this.ctx, this.houses);
    this.samples = new SampleActions(this.ctx, this.road, this.houses, this.poleRows, this.workspace);
  }

  initialize(): boolean {
    return this.workspace.initialize();
  }

  async restoreWorkspace(): Promise<void> {
    return this.workspace.restoreWorkspace();
  }

  /** Before anything is drawn. */
  dressFor(sample: Sample | null, saved: Promise<WorkspaceDocument | null>): void {
    if (sample === null) return;
    this.ctx.store.update(dressedForSample);
    this.samples.openFrom(saved);
  }

  /**
   * Shows what there is while the parts of the poles are still coming. `drawn` tells when those
   * can be seen; no one edits what does not show. `opened` is called even if they never come.
   */
  async open(
    sample: Sample | null, parts: Promise<void>,
    drawn: () => Promise<void> = () => Promise.resolve(), opened: () => void = () => undefined,
    stood: () => void = () => undefined
  ): Promise<void> {
    this.sample = sample;
    const opening = (value: boolean) => this.ctx.store.update((current) => ({ ...current, opening: value }));
    opening(true);
    const laid = sample === null ? null : this.samples.open(sample, parts, stood).finally(stood);
    try {
      await parts;
      if (sample === null) await this.restoreWorkspace();
      await drawn();
      opening(false);
      await framePassed();
    } finally {
      opened();
      if (laid === null) stood();
    }
    await laid;
  }

  addPathPoint(point: WorldPoint, pick?: PathPickInfo): void {
    this.draw.addPathPoint(point, pick);
  }

  setActiveTool(tool: ActiveTool): void {
    this.drawSession.switchTool(tool, (next) => this.settings.setDrawOption("activeTool", next));
  }

  addViewportPoint(point: WorldPoint, pick?: PathPickInfo | RoadSnapInfo): DrawActionResult {
    if (this.ctx.readSnapshot().opening) return { kind: "ignored", reasonCode: "parts-loading" };
    return this.recordDrawAction(this.drawSession.primary(point, pick));
  }

  confirmDrawStep(): DrawActionResult {
    return this.recordDrawAction(this.drawSession.confirm());
  }

  previewViewportPoint(point: WorldPoint, pick?: PathPickInfo | RoadSnapInfo): void {
    this.drawSession.preview(point, pick);
  }

  clearViewportPreview(): void {
    this.drawSession.leave();
  }

  redoWireEdit(): void {
    if (this.ctx.readSnapshot().activeTool === "wire") {
      this.draw.undoCommitted(() => this.selection.clearSelection(), true);
    }
  }

  undoActiveTool(): void {
    this.drawSession.undo();
  }

  cancelDrawSession(): DrawActionResult {
    return this.recordDrawAction(this.drawSession.escape());
  }

  finishDrawSession(): DrawActionResult {
    return this.recordDrawAction(this.drawSession.enter());
  }

  clearActiveTool(): void {
    if (this.ctx.readSnapshot().activeTool === "road") {
      this.road.clear();
      return;
    }
    if (this.ctx.readSnapshot().activeTool === "ground") {
      this.ground.clear();
      return;
    }
    this.draw.clearPath();
  }

  clearPath(): void {
    this.draw.clearPath();
  }

  undoPathPoint(): void {
    this.draw.undoPathPoint();
  }

  undoPathPointOrClearSelection(): void {
    this.draw.undoPathPointOrClearSelection(() => this.selection.clearSelection());
  }

  setDrawOption(
    param:
      | "cameraFov"
      | "showBackboneOverlay"
      | "showGroundGrid"
      | "showPreview"
      | "keepPathAfterGenerate"
      | "drawPlaneZ"
      | "intervalM"
      | "clickedPointsOnly"
      | "directionMode"
      | "maxTiltDeg"
      | "solidSupportRender"
      | "selectionIncludePoles"
      | "selectionIncludeMidair"
      | "selectionIncludeSpans"
      | "showLeftPanel"
      | "showRightPanel"
      | "autoSaveWorkspace"
      | "rightPanelMode"
      | "weather"
      | "panini"
      | "activeTool"
      | "workspaceLeftWidth"
      | "workspaceWidth",
    value: number | boolean | string
  ): void {
    this.settings.setDrawOption(param, value);
  }

  /** What is being drawn is left as it is until the walk is over. */
  setWalking(walking: WalkStyle | null): void {
    this.settings.setWalking(walking);
  }

  setWalkAhead(walkAhead: boolean): void {
    this.settings.setWalkAhead(walkAhead);
  }

  select(kind: SelectionKind, id: string): void {
    this.selection.select(kind, id);
  }

  portsOfPole(poleId: string): PortInfo[] {
    return this.ctx.bridge.portsOfPole(poleId);
  }

  spansOfPole(poleId: string): SpanInfo[] {
    return this.ctx.bridge.spansOfPole(poleId);
  }

  unownedPorts(): PortInfo[] {
    return this.ctx.bridge.unownedPorts();
  }

  spanById(spanId: string): SpanInfo | null {
    return this.ctx.bridge.spanById(spanId);
  }

  clearSelection(): void {
    this.selection.clearSelection();
  }

  fitRoadsToGround(): void {
    this.road.fitToGround();
  }

  setGroundOperation(operation: GroundOperation): void {
    this.ground.setOperation(operation);
  }

  setGroundBrush(change: Partial<Pick<GroundToolState, "radiusM" | "stepM">>): void {
    this.ground.setBrush(change);
  }

  continueGroundStroke(point: WorldPoint): void {
    this.ground.continueStroke(point);
  }

  endGroundStroke(): void {
    this.ground.endStroke();
  }

  setRoadMode(mode: "line" | "bezier"): void {
    this.road.setMode(mode);
  }

  setWireOperation(operation: WireOperation): void {
    if (operation === this.ctx.readSnapshot().wireOperation) return;
    if (this.ctx.readSnapshot().pathPoints.length > 0) this.draw.cancelSession();
    this.poleRows.clear();
    this.ctx.store.update((current) => ({ ...current, wireOperation: operation }));
  }

  private laysRows(): boolean {
    return this.ctx.readSnapshot().wireOperation === "along-road";
  }

  setRoadOperation(operation: import("../road").RoadOperation): void {
    this.road.setOperation(operation);
  }

  setFenceChoice(fence: import("../roadside").FenceChoice): void {
    this.road.setFenceChoice(fence);
  }

  setJunctionChoice(choice: import("../road").JunctionChoice): void {
    this.road.setJunctionChoice(choice);
  }

  setAreaChoice(choice: import("../road_areas").AreaChoice): void {
    this.road.setAreaChoice(choice);
  }

  setRoadSetting<K extends keyof import("../road").RoadToolState>(
    key: K,
    value: import("../road").RoadToolState[K]
  ): void {
    this.road.setSetting(key, value);
  }

  selectRoadLayoutTemplate(templateId: number): void {
    this.road.selectRoadLayoutTemplate(templateId);
  }

  updateSelectedRoadLayoutTemplate(input: RoadSectionAdjustments): void {
    this.road.updateSelectedRoadLayoutTemplate(input);
  }

  setRoadCondition(change: Partial<RoadCondition>): void {
    this.road.setCondition(change);
  }

  selectRoadCarrier(carrier: RoadCarrier): void {
    this.road.selectCarrier(carrier);
  }

  selectRoadPreset(key: string): void {
    this.road.selectRoadPreset(key);
  }

  selectRoadSide(side: "left" | "right", key: RoadSideKey): void {
    this.road.selectRoadSide(side, key);
  }

  previewRoadEditHandle(handleIndex: number, point: WorldPoint): void {
    this.road.previewEditHandle(handleIndex, point);
  }

  commitRoadEditHandle(): void {
    this.road.commitEditHandle();
  }

  commitRoadPath(): void {
    this.recordDrawAction(this.road.commitPath());
  }

  private recordDrawAction(result: DrawActionResult): DrawActionResult {
    this.ctx.store.update((snapshot) => ({ ...snapshot, lastDrawActionResult: result }));
    return result;
  }

  setRoadConnectToFirstNode(value: boolean): void {
    this.road.setConnectToFirstNode(value);
  }

  selectBundleTemplate(id: number): void {
    this.templates.selectBundleTemplate(id);
  }

  updateDrawBundlePlacement(id: number, change: Partial<Omit<BundlePlacement, "id">>): void {
    this.draw.updateDrawBundlePlacement(id, change);
  }

  duplicateDrawBundlePlacement(id: number): void {
    this.draw.duplicateDrawBundlePlacement(id);
  }

  selectCableTemplate(id: number): void {
    this.templates.selectCableTemplate(id);
  }

  selectPoleTemplate(id: number): void {
    this.templates.selectPoleTemplate(id);
  }

  exportWorkspaceRecord(): Uint8Array {
    return this.workspace.exportWorkspaceRecord();
  }

  exportWorkspaceFile(): Promise<void> {
    return this.workspace.exportWorkspaceFile();
  }

  importWorkspace(data: Uint8Array): Promise<void> {
    return this.workspace.importWorkspace(data);
  }

  setAutoSaveWorkspace(enabled: boolean): void {
    this.workspace.setAutoSave(enabled);
  }

  /** A sample goes back to the sample, not to bare ground. */
  async resetWorkspace(): Promise<void> {
    const { opening, laying } = this.ctx.readSnapshot();
    if (opening || (laying !== null && !laying.waiting)) return;
    await this.workspace.resetWorkspace();
    if (this.sample !== null) await this.samples.open(this.sample);
  }

  flushWorkspaceCache(): Promise<void> {
    return this.workspace.flushWorkspaceCache();
  }

  setHousesBuilt(built: boolean): void {
    if (built) void this.houses.build();
    else this.houses.clear();
  }

  housesCome(left: number): void {
    this.houses.come(left);
  }

  buildHousesFrom(view: () => HouseView | null): void {
    this.houses.watchFrom(view);
    this.poleRows.watchFrom(view);
    this.workspace.watchFrom(view);
  }

  setDistrict(district: District): void {
    void this.houses.setDistrict(district);
  }

  dispose(): void {
    this.houses.dispose();
    this.services.dispose();
    this.lines.dispose();
    this.stays.dispose();
    this.kerbSlopes.dispose();
    this.workspace.dispose();
  }

  generatePath(): void {
    this.draw.generatePath();
  }

  setRouteVariation<K extends keyof RouteVariationControls>(
    param: K,
    value: RouteVariationControls[K]
  ): void {
    const snapshot = this.ctx.readSnapshot();
    if (snapshot.pathPoints.length === 0 && snapshot.selectedRouteVariation !== null) {
      this.selection.setRouteVariation(param, value);
      return;
    }
    this.draw.setRouteVariation(param, value);
  }

  rerollRouteSeed(): void {
    const snapshot = this.ctx.readSnapshot();
    if (snapshot.pathPoints.length === 0 && snapshot.selectedRouteVariation !== null) {
      this.selection.rerollRouteVariation();
      return;
    }
    this.draw.rerollRouteSeed();
  }

  previewGeometry<K extends keyof GeometrySettings>(
    param: K,
    value: GeometrySettings[K]
  ): void {
    this.settings.previewGeometry(param, value);
  }

  commitGeometry<K extends keyof GeometrySettings>(
    param: K,
    value: GeometrySettings[K]
  ): void {
    this.settings.commitGeometry(param, value);
  }

  commitLayout<K extends keyof LayoutSettings>(
    param: K,
    value: LayoutSettings[K]
  ): void {
    this.settings.commitLayout(param, value);
  }

  previewVisual<K extends keyof VisualSettings>(
    param: K,
    value: VisualSettings[K]
  ): void {
    this.settings.previewVisual(param, value);
  }

  commitVisual<K extends keyof VisualSettings>(
    param: K,
    value: VisualSettings[K]
  ): void {
    this.settings.commitVisual(param, value);
  }

  previewVariation<K extends keyof VariationSettings>(
    param: K,
    value: VariationSettings[K]
  ): void {
    this.settings.previewVariation(param, value);
  }

  commitVariation<K extends keyof VariationSettings>(
    param: K,
    value: VariationSettings[K]
  ): void {
    this.settings.commitVariation(param, value);
  }

  applyTiltToAll(maxTiltDeg: number): void {
    this.selection.applyTiltToAll(maxTiltDeg);
  }

  applyTiltToSelection(maxTiltDeg: number): void {
    this.selection.applyTiltToSelection(maxTiltDeg);
  }

  clearSelectedOverride(which: "pole" | "socketA" | "socketB" | "branchDown"): void {
    this.selection.clearSelectedOverride(which);
  }

  resetSpanReferenceLengths(): void {
    this.templates.resetSpanReferenceLengths();
  }

  previewCableTemplate<K extends keyof CableTemplateInfo>(
    param: K,
    value: CableTemplateInfo[K]
  ): void {
    this.templates.previewCableTemplate(param, value);
  }

  commitCableTemplate(template: CableTemplateInfo): void {
    this.templates.commitCableTemplate(template);
  }

  commitBundleTemplate(template: BundleTemplateInfo): void {
    this.templates.commitBundleTemplate(template);
  }

  previewBundleTemplate(
    template: BundleTemplateInfo,
    controlId: string,
    param: string,
    startValue: number
  ): void {
    this.templates.previewBundleTemplate(template, controlId, param, startValue);
  }

  applyRelatedPoleType(bundleTemplateId: number): void {
    this.templates.applyRelatedPoleType(bundleTemplateId);
  }

  previewPoleDefaultHeight(value: number): void {
    this.templates.previewPoleDefaultHeight(value);
  }

  previewPoleTemplate(
    template: PoleTemplateInfo,
    controlId: string,
    param: string,
    startValue: number
  ): void {
    this.templates.previewPoleTemplate(template, controlId, param, startValue);
  }

  commitPoleTemplate(template: PoleTemplateInfo): void {
    this.templates.commitPoleTemplate(template);
  }

  cancel(suppressBlurCommit = false): void {
    this.ctx.cancel(suppressBlurCommit);
  }

  recordFrame(deltaMs: number): void {
    this.ctx.recordFrame(deltaMs);
  }

  recordSceneContentSync(stats: SceneContentSyncStats): void {
    this.ctx.recordSceneContentSync(stats);
  }
}

function roadPick(pick: DrawPick): RoadSnapInfo | undefined {
  return pick !== undefined && "kind" in pick && pick.kind === "road" ? pick : undefined;
}

function wirePick(pick: DrawPick): PathPickInfo | undefined {
  return pick !== undefined && (!("kind" in pick) || pick.kind !== "road")
    ? pick as PathPickInfo
    : undefined;
}

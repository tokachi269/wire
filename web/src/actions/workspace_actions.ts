import type { ViewerActionContext } from "./context";
import { framePassed } from "../frames";
import type { HouseActions } from "./house_actions";
import {
  bundlePlacementDefault,
  placementUsesTransientZeroDefaults
} from "./draw_defaults";
import { DEFAULT_BUNDLE_RULES, DEFAULT_PREFERRED_SIDE_SIGN } from "../profile/defaultBundlePreset";
import type { HouseView } from "../houses";
import { seedRoadSections } from "../road_templates";
import { createViewerSnapshot } from "../store/viewer";
import {
  createWorkspaceDocument,
  decodeWorkspaceRecord,
  encodeWorkspaceRecord,
  type WorkspaceDocument,
  type WorkspacePreferences
} from "../store/workspace";

// Writing the world costs the whole world, so it waits for the drawing to stop
// instead of running after every click.
export const WORKSPACE_SAVE_IDLE_MS = 1500;

export class WorkspaceActions {
  // What the road sections registered for this workspace are called, and which
  // one a new road starts on. Reset restores the factory road state, which
  // already holds those sections, so it reuses these instead of registering
  // them a second time.
  private seededRoadSections: {
    labels: Record<number, string>;
    junctionCornerRadiusDefaults: Record<number, number>;
    initialId: number;
  } | null = null;

  private view: () => HouseView | null = () => null;

  constructor(
    private readonly ctx: ViewerActionContext,
    private readonly houses: Pick<HouseActions, "restore">
  ) {}

  watchFrom(view: () => HouseView | null): void {
    this.view = view;
  }

  // A new workspace starts with no road section at all, so the product
  // catalogue is registered once, here. Reopening a saved workspace goes
  // through loadState instead and keeps the sections it was saved with.
  initialize(): boolean {
    if (!this.seedRoadTemplates()) return false;
    this.initializeCatalogs();
    this.ctx.saveFactoryCoreState();
    return true;
  }

  private seedRoadTemplates(): boolean {
    const seeded = seedRoadSections((section) =>
      this.ctx.bridge.roadAddRoadLayoutTemplate(section)
    );
    if (!seeded.ok) {
      this.ctx.store.setError(`Workspace road sections failed: ${seeded.error}`);
      return false;
    }
    this.seededRoadSections = seeded.sections;
    this.applySeededRoadSections();
    return true;
  }

  private applySeededRoadSections(): void {
    const seeded = this.seededRoadSections;
    if (seeded === null) return;
    this.ctx.store.update((current) => ({
      ...current,
      road: {
        ...current.road,
        roadLayoutTemplateLabels: seeded.labels,
        roadJunctionCornerRadiusDefaults:
          seeded.junctionCornerRadiusDefaults,
        selectedRoadLayoutTemplateId: seeded.initialId,
        junctionCornerRadiusM:
          seeded.junctionCornerRadiusDefaults[seeded.initialId] ?? 4
      }
    }));
  }

  private initializeCatalogs(): void {
    const bundleTemplates = this.ctx.bridge.bundleTemplates();
    const cableTemplates = this.ctx.bridge.cableTemplates();
    const poleTemplates = this.ctx.bridge.poleTemplates();
    const presetBundleTemplateId = DEFAULT_BUNDLE_RULES[0]?.bundleTemplateId;
    const defaultBundleId =
      bundleTemplates.find((template) => template.id === presetBundleTemplateId)?.id ??
      bundleTemplates[0]?.id ??
      null;
    const defaultCableId =
      cableTemplates.find((template) => template.name === "HV_BARE")?.id ??
      cableTemplates[0]?.id ??
      null;
    const defaultPoleId =
      poleTemplates.find((template) => template.name === "CommunicationPole")?.id ??
      poleTemplates[0]?.id ??
      null;
    const initialVariation = defaultPoleId === null
      ? { ok: false, error: "default pole template is unavailable", placements: [] }
      : this.ctx.bridge.resolveRouteBundleVariation(
          [...DEFAULT_BUNDLE_RULES], 8, DEFAULT_PREFERRED_SIDE_SIGN, defaultPoleId
        );
    const initialPlacements = [...initialVariation.placements]
      .sort((a, b) => b.height - a.height || a.id - b.id);
    this.ctx.store.update((current) => ({
      ...current,
      bundleTemplates,
      selectedBundleTemplateId:
        current.selectedBundleTemplateId ?? defaultBundleId,
      drawBundlePlacements:
        current.drawBundlePlacements.length > 0
          ? current.drawBundlePlacements
          : initialPlacements,
      cableTemplates,
      selectedCableTemplateId:
        current.selectedCableTemplateId ?? defaultCableId,
      poleTemplates,
      selectedPoleTemplateId:
        current.selectedPoleTemplateId ?? defaultPoleId,
      geometry: this.ctx.bridge.geometrySettings(),
      layout: this.ctx.bridge.layoutSettings(),
      visual: this.ctx.bridge.visualSettings(),
      variation: this.ctx.bridge.variationSettings(),
      road: {
        ...current.road,
        scene: this.ctx.bridge.roadScene()
      }
    }));
    if (!initialVariation.ok) {
      this.ctx.store.setError(initialVariation.error);
    }
  }

  async restoreWorkspace(): Promise<void> {
    const cached = await this.ctx.readWorkspaceCache();
    if (cached !== null) {
      const result = this.ctx.bridge.loadStateBytes(cached.coreState, true);
      if (result.ok) {
        const roadError = this.loadGroundAndRoads(cached);
        if (roadError !== "") await this.ctx.setAsideWorkspaceCache();
        this.ctx.refreshCatalogs();
        this.restoreWorkspacePreferences(cached.viewer);
        this.ctx.store.update((current) => ({
          ...current,
          geometry: this.ctx.bridge.geometrySettings(),
          layout: this.ctx.bridge.layoutSettings(),
          visual: this.ctx.bridge.visualSettings(),
          variation: this.ctx.bridge.variationSettings(),
          error: roadError
        }));
        this.ctx.refreshScene();
        this.drawWhileUsed();
        this.refreshGroundAndRoads();
        this.houses.restore(roadError === "" ? cached.houses : undefined);
      } else {
        this.ctx.pausePersistence();
        this.ctx.store.setError(`Workspace restore failed: ${result.error}`);
        return;
      }
    }
    this.ctx.resumePersistence();
    this.startWorkspacePersistence();
  }

  private loadGroundAndRoads(document: { roadState?: string; terrainState?: string }): string {
    const ground = document.terrainState === undefined
      ? this.ctx.loadFactoryTerrainState()
      : this.ctx.bridge.groundLoadState(document.terrainState);
    if (!ground.ok) this.ctx.loadFactoryTerrainState();
    const roadError = this.loadRoads(document.roadState);
    if (ground.ok) return roadError;
    return [`Saved ground could not be opened: ${ground.error}`, roadError]
      .filter((message) => message !== "").join(" / ");
  }

  // Roads carry no save compatibility, so roads this build cannot read must not
  // hold back the wires saved beside them.
  private loadRoads(roadState: string | undefined): string {
    if (roadState === undefined) return "";
    const loaded = this.ctx.bridge.roadLoadState(roadState);
    if (loaded.ok) return "";
    const emptied = this.ctx.loadFactoryRoadState();
    return `Saved roads could not be opened, everything else was: ${loaded.error}` +
      (emptied.ok ? "" : ` / ${emptied.error}`);
  }

  exportWorkspaceRecord(): Uint8Array {
    return encodeWorkspaceRecord(createWorkspaceDocument(
      this.ctx.currentCoreStateBytes(),
      this.ctx.readSnapshot(),
      this.ctx.currentRoadState(),
      this.ctx.currentTerrainState()
    ));
  }

  async exportWorkspaceFile(): Promise<void> {
    const record = this.exportWorkspaceRecord();
    const url = URL.createObjectURL(new Blob([record.slice().buffer], { type: "application/octet-stream" }));
    const link = document.createElement("a");
    link.href = url;
    link.download = `wire-workspace-${new Date().toISOString().replace(/[:.]/g, "-")}.wire`;
    document.body.append(link);
    link.click();
    link.remove();
    URL.revokeObjectURL(url);
    this.ctx.store.update((current) => ({
      ...current,
      logs: [...current.logs, "workspace downloaded"]
    }));
  }

  async importWorkspace(data: Uint8Array): Promise<void> {
    const document = decodeWorkspaceRecord(data);
    if (document === null) {
      this.ctx.store.setError("Workspace import failed: invalid workspace document");
      return;
    }
    const result = this.ctx.bridge.loadStateBytes(document.coreState, true);
    if (!result.ok) {
      this.ctx.store.setError(`Workspace import failed: ${result.error}`);
      return;
    }
    const roadError = this.loadGroundAndRoads(document);
    this.ctx.refreshCatalogs();
    this.restoreWorkspacePreferences(document.viewer);
    this.ctx.store.update((current) => ({
      ...current,
      geometry: this.ctx.bridge.geometrySettings(),
      layout: this.ctx.bridge.layoutSettings(),
      visual: this.ctx.bridge.visualSettings(),
      variation: this.ctx.bridge.variationSettings(),
      error: roadError
    }));
    this.ctx.refreshScene();
    this.drawWhileUsed();
    this.refreshGroundAndRoads();
    this.houses.restore(roadError === "" ? document.houses : undefined);
    await this.flushWorkspaceCache();
  }

  async resetWorkspace(): Promise<void> {
    if (!this.ctx.hasFactoryCoreState()) {
      this.ctx.store.setError("Workspace reset is unavailable before initialization");
      return;
    }
    const beforeReset = this.ctx.readSnapshot();
    this.ctx.pausePersistence();
    await this.ctx.clearWorkspaceCache();
    const result = this.ctx.loadFactoryCoreState();
    if (!result.ok) {
      this.ctx.resumePersistence();
      this.ctx.store.setError(`Workspace reset failed: ${result.error}`);
      return;
    }
    this.ctx.store.replace({
      ...createViewerSnapshot(),
      showLeftPanel: beforeReset.showLeftPanel,
      showRightPanel: beforeReset.showRightPanel,
      autoSaveWorkspace: beforeReset.autoSaveWorkspace,
      workspaceLeftWidth: beforeReset.workspaceLeftWidth,
      workspaceWidth: beforeReset.workspaceWidth
    });
    // The factory road state already holds the registered sections.
    this.applySeededRoadSections();
    this.initializeCatalogs();
    this.ctx.refreshScene();
    this.refreshGroundAndRoads();
    this.houses.restore(undefined);
    this.ctx.resumePersistence();
    this.ctx.store.update((current) => ({
      ...current,
      logs: [...current.logs, "Workspace reset"]
    }));
    await this.flushWorkspaceCache();
  }

  setAutoSave(enabled: boolean): void {
    this.ctx.store.update((current) => ({ ...current, autoSaveWorkspace: enabled }));
    // Switching off is itself worth saving, or a reload would come back on.
    if (!enabled) void this.flushWorkspaceCache();
  }

  async flushWorkspaceCache(): Promise<void> {
    if (!this.ctx.hasWorkspaceCache() || this.ctx.isPersistencePaused()) return;
    try {
      const writeStart = performance.now();
      await this.ctx.writeWorkspaceCache();
      this.ctx.recordWorkspaceSave(performance.now() - writeStart);
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      this.ctx.pausePersistence();
      this.ctx.store.setError(`Workspace cache failed: ${message}`);
    }
  }

  /** False where this build cannot read them. */
  async openRoads({ roadState }: WorkspaceDocument): Promise<boolean> {
    if (roadState === undefined || !this.ctx.bridge.roadLoadState(roadState).ok) return false;
    await framePassed();
    this.ctx.refreshRoadside();
    const read = this.readGroundAndRoads();
    await framePassed();
    this.showGroundAndRoads(read);
    return true;
  }

  /** For the roads they were saved with. False where this build cannot read them. */
  async openPoles({ coreState }: WorkspaceDocument): Promise<boolean> {
    if (!this.ctx.bridge.loadStateBytes(coreState, true).ok) return false;
    await framePassed();
    this.ctx.refreshCatalogs();
    this.ctx.refreshScene();
    await this.drawFromView();
    return true;
  }

  private drawFromView(): Promise<void> {
    return this.ctx.drawFromNear(() => this.view()?.at ?? [0, 0]);
  }

  private drawWhileUsed(): void {
    void this.drawFromView().catch((error: unknown) => this.ctx.store.setError(String(error)));
  }

  private refreshGroundAndRoads(): void {
    this.showGroundAndRoads(this.readGroundAndRoads());
  }

  private readGroundAndRoads() {
    const { bridge } = this.ctx;
    return { scene: bridge.roadScene(), tiles: bridge.groundTiles(), fences: bridge.fences() };
  }

  private showGroundAndRoads({ scene, tiles, fences }: ReturnType<WorkspaceActions["readGroundAndRoads"]>): void {
    this.ctx.store.update((current) => ({
      ...current,
      ground: { ...current.ground, tiles },
      roadside: { ...current.roadside, fences, stretch: null },
      road: { ...current.road, scene, previewMeshes: [], phase: "start", lastError: "" }
    }));
  }

  dispose(): void {
    void this.flushWorkspaceCache();
    this.ctx.disposeWorkspacePersistence();
  }

  private restoreWorkspacePreferences(preferences: WorkspacePreferences): void {
    let defaultPlacementError = "";
    const resolveDefault = this.ctx.bridge.resolveDefaultBundlePlacement.bind(this.ctx.bridge);
    this.ctx.store.update((current) => {
      const legacyIds = preferences.selectedDrawBundleTemplateIds ?? [];
      const placements = preferences.drawBundlePlacements ?? legacyIds.map((bundleTemplateId, index) => {
        const template = current.bundleTemplates.find((item) => item.id === bundleTemplateId);
        const count = preferences.drawBundleCounts?.[bundleTemplateId] ?? template?.defaultCount ?? 1;
        return {
          id: index + 1,
          bundleTemplateId,
          count,
          explicit: true,
          ...(template === undefined
            ? { height: 0, offset: 0, spacing: 0.2 }
            : (() => {
                try {
                  return bundlePlacementDefault(
                    template,
                    current.selectedPoleTemplateId,
                    count,
                    resolveDefault
                  );
                } catch (error) {
                  defaultPlacementError = error instanceof Error ? error.message : String(error);
                  return { height: 0, offset: 0, spacing: template.defaultSpacing };
                }
              })())
        };
      });
      const transientZeroDefaults = preferences.drawBundlePlacements !== undefined &&
        placementUsesTransientZeroDefaults(preferences.drawBundlePlacements);
      const normalizedPlacements = placements.map((placement) => {
        const legacy = placement as import("../model").BundlePlacement & {
          heightOffset?: number;
          lateralOffset?: number;
        };
        const template = current.bundleTemplates.find(
          (item) => item.id === placement.bundleTemplateId
        );
        const defaults = template === undefined
          ? { height: 0, offset: 0, spacing: placement.spacing }
          : (() => {
              try {
                return bundlePlacementDefault(
                  template,
                  current.selectedPoleTemplateId,
                  placement.count,
                  resolveDefault
                );
              } catch (error) {
                defaultPlacementError = error instanceof Error ? error.message : String(error);
                return { height: 0, offset: 0, spacing: placement.spacing };
              }
            })();
        return {
          id: placement.id,
          bundleTemplateId: placement.bundleTemplateId,
          count: placement.count,
          explicit: legacy.explicit ?? true,
          height: transientZeroDefaults
            ? defaults.height
            : placement.height ?? defaults.height + (legacy.heightOffset ?? 0),
          offset: transientZeroDefaults
            ? defaults.offset
            : placement.offset ?? defaults.offset + (legacy.lateralOffset ?? 0),
          spacing: placement.spacing
        };
      });
      const uniqueTemplates = new Set(
        normalizedPlacements.map((placement) => placement.bundleTemplateId)
      ).size === normalizedPlacements.length;
      const orderedPlacements = uniqueTemplates
        ? [...normalizedPlacements].sort((a, b) => b.height - a.height)
        : normalizedPlacements;
      return {
        ...current,
        ...preferences,
        drawBundlePlacements: orderedPlacements.length > 0
          ? orderedPlacements
          : current.drawBundlePlacements,
        showGroundGrid: preferences.showGroundGrid ?? current.showGroundGrid,
        weather: preferences.weather ?? current.weather,
        panini: preferences.panini ?? current.panini,
        pathPoints: [],
        pathPointSpecs: [],
        wirePreview: { state: "none", request: null }
      };
    });
    if (defaultPlacementError.length > 0) {
      this.ctx.store.setError(`Workspace placement defaults failed: ${defaultPlacementError}`);
    }
  }

  private startWorkspacePersistence(): void {
    if (!this.ctx.hasWorkspaceCache() || this.ctx.hasWorkspacePersistence()) return;
    this.ctx.subscribeWorkspacePersistence(() => {
      if (this.ctx.isPersistencePaused() || !this.ctx.readSnapshot().autoSaveWorkspace) return;
      this.ctx.scheduleWorkspaceSave(() => {
        void this.flushWorkspaceCache();
      }, WORKSPACE_SAVE_IDLE_MS);
    });
  }
}

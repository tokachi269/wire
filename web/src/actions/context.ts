import type { WireBridge } from "../bridge/wire";
import { framePassed } from "../frames";
import type {
  BundleTemplateInfo,
  CableTemplateInfo,
  OperationResult,
  PoleTemplateInfo,
  SceneContentSyncStats
} from "../model";
import type { ViewerSnapshot, ViewerStore } from "../store/viewer";
import type { WorkspaceCache } from "../store/workspace";

const DRAW_STEP_MS = { least: 30, most: 50 };

export class ViewerActionContext {
  private pendingPreview: ReturnType<typeof setTimeout> | null = null;
  private activeCancel: (() => void) | null = null;
  private interactionFrames: number[] = [];
  private interactionActive = false;
  private suppressNextCommit = false;
  private factoryCoreState: Uint8Array = new Uint8Array();
  private factoryRoadState = "";
  private factoryTerrainState = "";
  private workspaceSaveTimer: ReturnType<typeof setTimeout> | null = null;
  private workspaceSubscription: (() => void) | null = null;
  private persistencePaused = true;
  private pendingSceneSyncStats: SceneContentSyncStats | null = null;
  private sceneReadMs: number | null = null;
  private sceneApplyMs: number | null = null;
  private sceneRedrawnParts: number | null = null;
  private scenePartCount: number | null = null;
  private workspaceSaveMs: number | null = null;

  constructor(
    readonly bridge: WireBridge,
    readonly store: ViewerStore,
    readonly workspaceCache: WorkspaceCache | null = null
  ) {}

  readSnapshot(): ViewerSnapshot {
    let snapshot!: ViewerSnapshot;
    const unsubscribe = this.store.value.subscribe((current) => {
      snapshot = current;
    });
    unsubscribe();
    return snapshot;
  }

  refreshCatalogs(): void {
    const bundleTemplates = this.bridge.bundleTemplates();
    const cableTemplates = this.bridge.cableTemplates();
    const poleTemplates = this.bridge.poleTemplates();
    this.store.update((current) => ({
      ...current,
      bundleTemplates,
      cableTemplates,
      poleTemplates
    }));
  }

  /** After an edit to the roads or the ground. */
  refreshRoadside(): void {
    if (this.bridge.settlePoles()) this.readScene();
    this.readSigns();
  }

  refreshScene(): void {
    this.bridge.settlePoles();
    this.readScene();
    this.readSigns();
  }

  /** What a loaded town still lacks, from the view outwards, with the page drawn and answering between. */
  async drawFromNear(near: () => readonly [number, number]): Promise<void> {
    // A small world shows whole at once.
    for (let left = 1, most = 64, asked = performance.now(); left > 0; asked = performance.now(), await framePassed()) {
      const from = performance.now();
      left = this.bridge.drawNearest(...near(), most);
      this.readScene(true);
      // As long as the page takes for everything else, so that neither keeps the other waiting.
      const wantedMs = Math.max(DRAW_STEP_MS.least, Math.min(DRAW_STEP_MS.most, from - asked));
      most = Math.max(8, Math.min(most * 2, Math.round(most * wantedMs / Math.max(1, performance.now() - from))));
    }
  }

  private readSigns(): void {
    const signs = this.bridge.signs();
    if (signs === this.readSnapshot().roadside.signs) return;
    this.store.update((current) => ({ ...current, roadside: { ...current.roadside, signs } }));
  }

  private readScene(onlyDrawn = false): void {
    const readStart = performance.now();
    const scene = this.bridge.scene();
    this.sceneReadMs = performance.now() - readStart;
    this.store.update((current) => ({
      ...current,
      parts: scene.parts,
      models: scene.models,
      poles: scene.poles,
      supportNodes: scene.supportNodes,
      backboneEdges: scene.backboneEdges,
      sceneRevision: scene.sceneRevision,
      sceneChanges: scene.changes,
      wiresRevision: onlyDrawn ? current.wiresRevision : scene.sceneRevision,
      generationMs: scene.lastGenerationTiming?.totalMs ?? current.generationMs,
      generationTiming: scene.lastGenerationTiming ?? current.generationTiming
    }));
  }

  preferredSpanIds(): string[] {
    return [
      ...new Set(
        this.readSnapshot()
          .parts.map((part) => part.info.sourceSpanId)
          .filter((id) => id !== "0")
      )
    ];
  }

  selectedCableTemplate(): CableTemplateInfo | null {
    const current = this.readSnapshot();
    return (
      current.cableTemplates.find(
        (template) => template.id === current.selectedCableTemplateId
      ) ?? null
    );
  }

  selectedBundleTemplate(): BundleTemplateInfo | null {
    const current = this.readSnapshot();
    return (
      current.bundleTemplates.find(
        (template) => template.id === current.selectedBundleTemplateId
      ) ?? null
    );
  }

  selectedPoleTemplate(): PoleTemplateInfo | null {
    const current = this.readSnapshot();
    return (
      current.poleTemplates.find(
        (template) => template.id === current.selectedPoleTemplateId
      ) ?? null
    );
  }

  saveFactoryCoreState(): void {
    this.factoryCoreState = this.bridge.saveStateBytes();
    this.factoryRoadState = this.bridge.roadSaveState();
    this.factoryTerrainState = this.bridge.groundSaveState();
  }

  hasFactoryCoreState(): boolean {
    return this.factoryCoreState.length > 0;
  }

  loadFactoryCoreState(): OperationResult {
    const wire = this.bridge.loadStateBytes(this.factoryCoreState);
    if (!wire.ok) return wire;
    const terrain = this.loadFactoryTerrainState();
    if (!terrain.ok) return terrain;
    return this.loadFactoryRoadState();
  }

  loadFactoryTerrainState(): OperationResult {
    return this.bridge.groundLoadState(this.factoryTerrainState);
  }

  loadFactoryRoadState(): OperationResult {
    return this.bridge.roadLoadState(this.factoryRoadState);
  }

  currentCoreStateBytes(): Uint8Array {
    return this.bridge.saveStateBytes();
  }

  currentRoadState(): string {
    return this.bridge.roadSaveState();
  }

  currentTerrainState(): string {
    return this.bridge.groundSaveState();
  }

  async readWorkspaceCache(): Promise<Awaited<ReturnType<WorkspaceCache["read"]>> | null> {
    return this.workspaceCache?.read() ?? null;
  }

  async setAsideWorkspaceCache(): Promise<void> {
    await this.workspaceCache?.setAside();
  }

  async clearWorkspaceCache(): Promise<void> {
    await this.workspaceCache?.clear();
  }

  async writeWorkspaceCache(): Promise<void> {
    if (this.workspaceCache === null) return;
    await this.workspaceCache.write(
      this.currentCoreStateBytes(),
      this.readSnapshot(),
      this.currentRoadState(),
      this.currentTerrainState()
    );
  }

  hasWorkspaceCache(): boolean {
    return this.workspaceCache !== null;
  }

  pausePersistence(): void {
    this.persistencePaused = true;
  }

  resumePersistence(): void {
    this.persistencePaused = false;
  }

  isPersistencePaused(): boolean {
    return this.persistencePaused;
  }

  subscribeWorkspacePersistence(callback: () => void): void {
    if (this.workspaceSubscription !== null) return;
    this.workspaceSubscription = this.store.value.subscribe(callback);
  }

  disposeWorkspacePersistence(): void {
    this.workspaceSubscription?.();
    this.workspaceSubscription = null;
    this.clearWorkspaceSaveTimer();
  }

  hasWorkspacePersistence(): boolean {
    return this.workspaceSubscription !== null;
  }

  scheduleWorkspaceSave(callback: () => void, delayMs: number): void {
    this.clearWorkspaceSaveTimer();
    this.workspaceSaveTimer = setTimeout(() => {
      this.workspaceSaveTimer = null;
      callback();
    }, delayMs);
  }

  beginInteraction(
    controlId: string,
    param: string,
    startValue: number | boolean,
    cancel: () => void
  ): void {
    this.store.update((current) => ({
      ...current,
      interaction: { controlId, param, startValue }
    }));
    this.interactionFrames = [];
    this.interactionActive = true;
    this.bridge.beginPreviewEdit();
    this.activeCancel = cancel;
  }

  schedulePreview(callback: () => void, intervalMs: number): void {
    this.clearPendingPreview();
    this.pendingPreview = setTimeout(() => {
      this.pendingPreview = null;
      callback();
    }, intervalMs);
  }

  consumeSceneContentSyncStats(): SceneContentSyncStats | null {
    const stats = this.pendingSceneSyncStats;
    this.pendingSceneSyncStats = null;
    return stats;
  }

  previewSetting<T>(
    controlId: string,
    param: string,
    value: T,
    intervalMs: number,
    read: (current: ViewerSnapshot) => T,
    write: (current: ViewerSnapshot, value: T) => ViewerSnapshot,
    apply: () => OperationResult
  ): void {
    const before = this.readSnapshot();
    if (before.interaction === null) {
      const startValue = read(before);
      if (typeof startValue !== "number" && typeof startValue !== "boolean") {
        throw new Error("interaction value must be numeric or boolean");
      }
      this.beginInteraction(controlId, param, startValue, () => {
        this.store.update((current) => write(current, startValue));
        this.refreshScene();
        this.store.update((current) => ({ ...current, interaction: null }));
      });
    }
    this.store.update((current) => write(current, value));
    this.schedulePreview(() => {
      const result = apply();
      if (!result.ok) {
        const error = result.error;
        this.cancel();
        this.store.setError(error);
        return;
      }
      this.refreshScene();
    }, intervalMs);
  }

  commitSetting<T>(
    controlId: string,
    value: T,
    write: (current: ViewerSnapshot, value: T) => ViewerSnapshot,
    apply: () => OperationResult,
    recover: () => void
  ): void {
    if (this.consumeCancelledCommit()) return;
    this.finishInteractionBeforeCommit();
    this.store.update((current) => write(current, value));
    const result = apply();
    if (!result.ok) {
      recover();
      this.refreshScene();
    }
    this.finishOperation(result, `${controlId}=${String(value)}`);
  }

  consumeCancelledCommit(): boolean {
    if (!this.suppressNextCommit) return false;
    this.suppressNextCommit = false;
    return true;
  }

  finishOperation(result: OperationResult, log: string): void {
    if (!result.ok) {
      this.store.setError(result.error);
      return;
    }
    this.refreshScene();
    this.store.update((current) => ({
      ...current,
      error: "",
      logs: [...current.logs, log]
    }));
  }

  finishTemplateOperation(result: OperationResult, log: string): void {
    if (!result.ok) {
      this.refreshCatalogs();
      this.refreshScene();
      this.store.setError(result.error);
      return;
    }
    this.refreshCatalogs();
    this.finishOperation(result, log);
  }

  cancel(suppressBlurCommit = false): void {
    this.clearPendingPreview();
    if (this.activeCancel) this.bridge.cancelPreviewEdit();
    this.activeCancel?.();
    this.activeCancel = null;
    this.finishFrameMeasurement();
    this.suppressNextCommit = suppressBlurCommit;
  }

  recordFrame(deltaMs: number): void {
    if (this.interactionActive && Number.isFinite(deltaMs)) {
      this.interactionFrames.push(deltaMs);
    }
  }

  // The renderer runs on a store update, so writing a timing back into the
  // store would start it over: the edit that asked for it picks these up.
  recordSceneContentSync(stats: SceneContentSyncStats): void {
    this.pendingSceneSyncStats = stats;
    this.sceneApplyMs = stats.syncMs;
    this.sceneRedrawnParts = stats.rebuilt + stats.removed;
    this.scenePartCount = stats.total;
  }

  recordWorkspaceSave(durationMs: number): void {
    this.workspaceSaveMs = durationMs;
  }

  consumeTimings(): {
    sceneReadMs: number | null;
    sceneApplyMs: number | null;
    sceneRedrawnParts: number | null;
    scenePartCount: number | null;
    workspaceSaveMs: number | null;
  } {
    return {
      sceneReadMs: this.sceneReadMs,
      sceneApplyMs: this.sceneApplyMs,
      sceneRedrawnParts: this.sceneRedrawnParts,
      scenePartCount: this.scenePartCount,
      workspaceSaveMs: this.workspaceSaveMs
    };
  }

  private clearWorkspaceSaveTimer(): void {
    if (this.workspaceSaveTimer !== null) {
      clearTimeout(this.workspaceSaveTimer);
      this.workspaceSaveTimer = null;
    }
  }

  clearPendingPreview(): void {
    if (this.pendingPreview !== null) {
      clearTimeout(this.pendingPreview);
      this.pendingPreview = null;
    }
  }

  finishInteractionBeforeCommit(): void {
    this.clearPendingPreview();
    if (this.activeCancel) this.bridge.cancelPreviewEdit();
    this.activeCancel = null;
    this.store.update((current) => ({ ...current, interaction: null }));
    this.finishFrameMeasurement();
  }

  private finishFrameMeasurement(): void {
    if (!this.interactionActive) {
      return;
    }
    const frames = this.interactionFrames;
    this.interactionActive = false;
    this.interactionFrames = [];
    this.store.update((current) => ({
      ...current,
      lastInteractionFrames: {
        sampleCount: frames.length,
        maxFrameMs: frames.length === 0 ? 0 : Math.max(...frames),
        longFrameCount: frames.filter((delta) => delta > 34).length
      }
    }));
  }
}

import { describe, expect, it, vi } from "vitest";
import { readFileSync } from "node:fs";
import { ViewerActions } from "../src/actions/viewer";
import type { RoadSectionEditInput } from "../src/bridge/wasm";
import type { SceneData, WireBridge } from "../src/bridge/wire";
import { CommitFailureCategory, type OperationResult } from "../src/model";
import {
  createRoadToolState,
  roadSectionName,
  withRoadCurveEnd,
  type RoadSegmentInput
} from "../src/road";
import {
  ROAD_TEMPLATE_PRESETS,
  type RoadSectionInput
} from "../src/road_templates";
import type {
  BundleTemplateInfo,
  BundlePlacement,
  CableTemplateInfo,
  GenerationTiming,
  PoleTemplateInfo,
  WireIntervalRequest
} from "../src/model";
import { ViewerStore, type ViewerSnapshot } from "../src/store/viewer";
import {
  decodeWorkspaceRecord,
  WorkspaceCache,
  WORKSPACE_CACHE_KEY,
  WORKSPACE_SET_ASIDE_KEY,
  type WorkspaceRecord
} from "../src/store/workspace";
import { missingBackboneEntryCells } from "./backbone_semantics_contract";
import { DEFAULT_BUNDLE_RULES, routeBundleRules } from "../src/profile/defaultBundlePreset";
import { verifySharedDrawContract } from "./drawSessionContract";
import { WORKSPACE_SAVE_IDLE_MS } from "../src/actions/workspace_actions";

function current(store: ViewerStore): ViewerSnapshot {
  let snapshot: ViewerSnapshot | undefined;
  const unsubscribe = store.value.subscribe((value) => {
    snapshot = value;
  });
  unsubscribe();
  if (snapshot === undefined) {
    throw new Error("store did not emit");
  }
  return snapshot;
}

describe("workspace cache", () => {
  it("restores core state and viewer preferences, then resets both", async () => {
    vi.useFakeTimers();
    const values = new Map<string, Uint8Array>();
    const storage = {
      get: async (key: string) => values.get(key) ?? null,
      set: async (key: string, value: Uint8Array) => { values.set(key, value); },
      remove: async (key: string) => { values.delete(key); }
    };
    const cache = new WorkspaceCache(storage);
    let firstCoreState = "factory-core";
    let firstRoadState = "factory-road";
    const firstStore = new ViewerStore();
    const firstActions = new ViewerActions(
      actionBridge({
        saveStateText: () => firstCoreState,
        loadStateText: (text: string) => {
          firstCoreState = text;
          return { ok: true, error: "" };
        },
        groundSaveState: () => "factory-ground",
        groundLoadState: () => ({ ok: true, error: "" }),
        groundTiles: () => [],
        fences: () => [],
        signs: () => [],
        settlePoles: () => false,
        roadSaveState: () => firstRoadState,
        roadLoadState: (text: string) => {
          firstRoadState = text;
          return { ok: true, error: "" };
        }
      }),
      firstStore,
      cache
    );
    firstActions.initialize();
    await firstActions.restoreWorkspace();
    firstCoreState = "edited-core";
    firstRoadState = "edited-road";
    firstActions.setDrawOption("cameraFov", 73);
    firstActions.setDrawOption("showRightPanel", false);
    firstActions.setDrawOption("rightPanelMode", "road");
    firstActions.setDrawOption("workspaceLeftWidth", 240);
    firstActions.setDrawOption("workspaceWidth", 370);
    firstActions.addPathPoint([1, 2, 3]);
    await vi.advanceTimersByTimeAsync(WORKSPACE_SAVE_IDLE_MS + 1);
    firstActions.dispose();

    let secondCoreState = "fresh-core";
    let secondRoadState = "fresh-road";
    const secondStore = new ViewerStore();
    const secondActions = new ViewerActions(
      actionBridge({
        saveStateText: () => secondCoreState,
        loadStateText: (text: string) => {
          secondCoreState = text;
          return { ok: true, error: "" };
        },
        groundSaveState: () => "factory-ground",
        groundLoadState: () => ({ ok: true, error: "" }),
        groundTiles: () => [],
        fences: () => [],
        signs: () => [],
        settlePoles: () => false,
        roadSaveState: () => secondRoadState,
        roadLoadState: (text: string) => {
          secondRoadState = text;
          return { ok: true, error: "" };
        }
      }),
      secondStore,
      cache
    );
    secondActions.initialize();
    await secondActions.restoreWorkspace();

    expect(secondCoreState).toBe("edited-core");
    expect(secondRoadState).toBe("edited-road");
    expect(current(secondStore)).toEqual(expect.objectContaining({
      cameraFov: 73,
      showRightPanel: false,
      rightPanelMode: "road",
      workspaceLeftWidth: 240,
      workspaceWidth: 370,
      pathPoints: []
    }));
    expect((await cache.read())?.viewer).not.toHaveProperty("pathPoints");
    expect((await cache.read())?.viewer).not.toHaveProperty("pathPointSpecs");

    await secondActions.resetWorkspace();
    expect(secondCoreState).toBe("fresh-core");
    expect(secondRoadState).toBe("fresh-road");
    expect(current(secondStore)).toEqual(expect.objectContaining({
      cameraFov: 48,
      showRightPanel: false,
      rightPanelMode: "wire",
      workspaceLeftWidth: 240,
      workspaceWidth: 370,
      pathPoints: []
    }));
    expect(await cache.read()).toEqual(expect.objectContaining({
      coreState: new TextEncoder().encode("fresh-core"),
      roadState: "fresh-road",
      viewer: expect.objectContaining({ cameraFov: 48 })
    }));
    secondActions.dispose();
    vi.useRealTimers();
  });

  it("writes nothing more once auto save is switched off", async () => {
    vi.useFakeTimers();
    const values = new Map<string, Uint8Array>();
    const cache = new WorkspaceCache({
      get: async (key: string) => values.get(key) ?? null,
      set: async (key: string, value: Uint8Array) => { values.set(key, value); },
      remove: async (key: string) => { values.delete(key); }
    });
    let coreState = "first-core";
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ saveStateText: () => coreState }), store, cache
    );
    actions.initialize();
    await actions.restoreWorkspace();
    coreState = "saved-core";
    actions.addPathPoint([1, 2, 3]);
    await vi.advanceTimersByTimeAsync(WORKSPACE_SAVE_IDLE_MS + 1);
    expect(coreText(await cache.read())).toBe("saved-core");

    actions.setAutoSaveWorkspace(false);
    await vi.advanceTimersByTimeAsync(1);
    coreState = "unsaved-core";
    actions.addPathPoint([4, 5, 6]);
    await vi.advanceTimersByTimeAsync(WORKSPACE_SAVE_IDLE_MS + 1);
    expect(coreText(await cache.read())).toBe("saved-core");

    actions.setAutoSaveWorkspace(true);
    actions.addPathPoint([7, 8, 9]);
    await vi.advanceTimersByTimeAsync(WORKSPACE_SAVE_IDLE_MS + 1);
    expect(coreText(await cache.read())).toBe("unsaved-core");
    actions.dispose();
    vi.useRealTimers();
  });

  it("comes back switched off after a reload", async () => {
    vi.useFakeTimers();
    const values = new Map<string, Uint8Array>();
    const cache = new WorkspaceCache({
      get: async (key: string) => values.get(key) ?? null,
      set: async (key: string, value: Uint8Array) => { values.set(key, value); },
      remove: async (key: string) => { values.delete(key); }
    });
    const firstStore = new ViewerStore();
    const firstActions = new ViewerActions(
      actionBridge({ saveStateText: () => "core" }), firstStore, cache
    );
    firstActions.initialize();
    await firstActions.restoreWorkspace();
    firstActions.setAutoSaveWorkspace(false);
    await vi.advanceTimersByTimeAsync(1);
    firstActions.dispose();

    const secondStore = new ViewerStore();
    const secondActions = new ViewerActions(
      actionBridge({ saveStateText: () => "core" }), secondStore, cache
    );
    secondActions.initialize();
    await secondActions.restoreWorkspace();
    expect(current(secondStore).autoSaveWorkspace).toBe(false);
    secondActions.dispose();
    vi.useRealTimers();
  });

  it("restores the wires when only the saved roads cannot be read", async () => {
    const values = new Map<string, Uint8Array>();
    const cache = new WorkspaceCache({
      get: async (key: string) => values.get(key) ?? null,
      set: async (key: string, value: Uint8Array) => { values.set(key, value); },
      remove: async (key: string) => { values.delete(key); }
    });
    const store = new ViewerStore();
    await cache.write(new TextEncoder().encode("my-wires"), current(store), "old-roads");
    let coreState = "factory-core";
    let roadState = "factory-road";
    const actions = new ViewerActions(
      actionBridge({
        saveStateText: () => coreState,
        loadStateText: (text: string) => {
          coreState = text;
          return { ok: true, error: "" };
        },
        groundSaveState: () => "factory-ground",
        groundLoadState: () => ({ ok: true, error: "" }),
        groundTiles: () => [],
        fences: () => [],
        signs: () => [],
        settlePoles: () => false,
        roadSaveState: () => roadState,
        roadLoadState: (text: string) => {
          if (text === "old-roads") return { ok: false, error: "missing key" };
          roadState = text;
          return { ok: true, error: "" };
        }
      }),
      store,
      cache
    );

    actions.initialize();
    await actions.restoreWorkspace();
    expect(coreState).toBe("my-wires");
    expect(roadState).toBe("factory-road");
    expect(current(store).error).toContain("missing key");

    await actions.flushWorkspaceCache();
    expect(coreText(await cache.read())).toBe("my-wires");
    // The next save replaces the roads it could not read, so the original stays.
    const kept = decodeWorkspaceRecord(values.get(WORKSPACE_SET_ASIDE_KEY)!);
    expect(kept?.roadState).toBe("old-roads");
    actions.dispose();
  });

  it("preserves a workspace that the current core cannot restore", async () => {
    const values = new Map<string, Uint8Array>();
    const cache = new WorkspaceCache({
      get: async (key: string) => values.get(key) ?? null,
      set: async (key: string, value: Uint8Array) => { values.set(key, value); },
      remove: async (key: string) => { values.delete(key); }
    });
    const store = new ViewerStore();
    await cache.write(new TextEncoder().encode("future-core-state"), current(store));
    const actions = new ViewerActions(
      actionBridge({
        saveStateText: () => "factory-core",
        loadStateText: () => ({ ok: false, error: "loaded state failed validation: Example" })
      }),
      store,
      cache
    );

    actions.initialize();
    await actions.restoreWorkspace();
    await actions.flushWorkspaceCache();

    expect(coreText(await cache.read())).toBe("future-core-state");
    expect(current(store).error).toContain("loaded state failed validation: Example");
    actions.dispose();
  });

  it("stores the workspace as bytes", async () => {
    const values = new Map<string, WorkspaceRecord>();
    const cache = new WorkspaceCache({
      get: async (key: string) => values.get(key) ?? null,
      set: async (key: string, value: WorkspaceRecord) => { values.set(key, value); },
      remove: async (key: string) => { values.delete(key); }
    });
    const store = new ViewerStore();
    const coreState = `wire_state_v2\n${"edge_bundle ".repeat(128)}`;

    await cache.write(new TextEncoder().encode(coreState), current(store));

    const stored = values.get(WORKSPACE_CACHE_KEY);
    expect(stored).toBeInstanceOf(Uint8Array);
    expect(coreText(await cache.read())).toBe(coreState);

    values.set(WORKSPACE_CACHE_KEY, new TextEncoder().encode("not a workspace record"));
    expect(await cache.read()).toBeNull();
  });

  it("exports a workspace record and imports it", async () => {
    const sourceStore = new ViewerStore();
    const sourceActions = new ViewerActions(
      actionBridge({
        saveStateText: () => "workspace-core-state"
      }),
      sourceStore
    );
    sourceActions.initialize();
    sourceActions.setDrawOption("cameraFov", 66);

    const exported = sourceActions.exportWorkspaceRecord();
    expect(coreText(decodeWorkspaceRecord(exported))).toBe("workspace-core-state");

    let loadedState = "";
    const targetStore = new ViewerStore();
    const targetActions = new ViewerActions(
      actionBridge({
        loadStateText: (text: string) => {
          loadedState = text;
          return { ok: true, error: "" };
        }
      }),
      targetStore
    );
    targetActions.initialize();
    await targetActions.importWorkspace(exported);
    expect(loadedState).toBe("workspace-core-state");
    expect(current(targetStore).cameraFov).toBe(66);

  });
});

function timing(totalMs: number): GenerationTiming {
  return {
    stateCopyMs: 0.1,
    prepareMs: 0.1,
    checkMs: 0.1,
    pairsMs: 0.1,
    preflightMs: 0.1,
    intentMs: 0.1,
    supportGroupsMs: 0.1,
    emitMs: 0.1,
    saveGraphMs: 0.1,
    rulesMs: 0.1,
    layoutMs: 0.1,
    geomMs: 0.1,
    drawMs: 0.1,
    cacheMs: 0.1,
    finishMs: 0.1,
    totalMs
  };
}

describe("viewer actions", () => {
  it("refreshes finite scene data after path generation", () => {
    const scene: SceneData = {
      parts: [
        {
          info: {
            partKey: "edge:2",
            sourceVersion: "1",
            sampleOffset: 0,
            kind: 0,
            supplementalKind: 0,
            wireRadius: 0.02,
            materialStyle: 0,
            colorRgba: 0xffffffff,
            sourceNodeId: "0",
            sourceEdgeId: "1",
            sourceSpanId: "2",
            sourceBundleId: "3",
            bundleTemplateId: 0,
            laneIndex: 0,
            runId: 1,
            sampleCount: 2,
            resolvedHelixRadius: 0,
            fittingCount: 0,
            tiedToMessenger: false
          },
          samples: new Float64Array([0, 0, 2, 10, 0, 2])
        }
      ],
      models: [],
      poles: [],
      supportNodes: [],
      backboneEdges: [],
      sceneRevision: 0
    };
    const bridge = {
      bundleTemplates: () => [
        {
          id: 102, kind: 0, name: "DEFAULT_SINGLE", defaultCount: 1, defaultSpacing: 0.2, fixedCount: true,
          fixedCountValue: 1, minCount: 1, maxCount: 1,
          cableTemplateId: 2, relatedPoleTypeId: 1, defaultLayer: 2,
          allowMidairNode: true, allowMidairBranch: true,
          enableBranchDownOffset: false, branchEndpointOffset: 0,
          supportWirePoleBandId: 0,
          rowFixtureAssemblyId: 0,
          endpointFixtureAssemblyId: 0,
          spanVisualAssembly: {
            supportPathEnabled: false,
            helixEnabled: false, helixRadius: 0, helixClearance: 0, endpointTrim: 0,
            visualMemberCount: 1, visualMemberSpacing: 0
          },
        }
      ],
      cableTemplates: () => [],
      poleTemplates: () => [],
      roadAddRoadLayoutTemplate: () => ({ ok: true, error: "", roadLayoutTemplateId: 41 }),
      geometrySettings: () => ({
        curveSamples: 16,
        sagEnabled: true,
        sagFactor: 0.03,
        poleClearance: 0.05
      }),
      layoutSettings: () => ({
        angleCorrectionEnabled: true,
        cornerThresholdDeg: 70,
        minSideScale: 1,
        maxSideScale: 1.7
      }),
      visualSettings: () => ({
        enableInsulators: true,
        insulatorRadius: 0.07,
        insulatorLength: 0.16
      }),
      variationSettings: () => ({
        enabled: true, globalSeed: 1, worldCellSize: 40, worldBiasScale: 0.35,
        flowBiasScale: 0.4, poleDeltaScale: 0.18, localJitterScale: 0.07,
        sagVariationScale: 0.12, branchDownOffsetVariationScale: 0
      }),
      resolveRouteBundleVariation: () => ({
        ok: true,
        error: "",
        placements: [{
          id: 1, bundleTemplateId: 102, count: 1, explicit: true,
          height: 7.4, offset: -0.25, spacing: 0.2
        }]
      }),
      saveStateBytes: () => new TextEncoder().encode("factory-state"),
      groundSaveState: () => "factory-ground",
      groundLoadState: () => ({ ok: true, error: "" }),
      groundTiles: () => [],
      fences: () => [],
      signs: () => [],
      settlePoles: () => false,
      roadSaveState: () => "factory-road-state",
      roadScene: () => actionBridge().roadScene(),
      generateBundleVariation: () => ({
        ok: true,
        error: "",
        generatedPoleCount: 2,
        generatedSpanCount: 1,
        totalMs: 1.25,
        timing: timing(1.25)
      }),
      scene: () => scene
    } as unknown as WireBridge;
    const store = new ViewerStore();
    const actions = new ViewerActions(bridge, store);
    actions.initialize();

    actions.addPathPoint([0, 0, 0]);
    actions.addPathPoint([16, 2, 0]);
    actions.addPathPoint([32, 0, 0]);
    actions.recordSceneContentSync({
      syncMs: 0, total: 1, reused: 0, rebuilt: 1, removed: 0,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    actions.generatePath();

    const snapshot = current(store);
    expect(snapshot.parts).toHaveLength(1);
    expect([...snapshot.parts[0].samples].every(Number.isFinite)).toBe(true);
    expect(snapshot.generationMs).toBe(1.25);
    expect(snapshot.error).toBe("");
    expect(snapshot.logs.at(-1)).toMatch(
      /^route generated: 2 poles \/ 1 spans \| perf core=1\.25ms wasm-call=.+ms scene=.+ms action=.+ms emit=0\.10ms save-graph=0\.10ms geom=0\.10ms \| scene parts total=1 reused=0 rebuilt=1 removed=0 models total=0 reused=0 updated=0 rebuilt=0 removed=0$/
    );
  });

  it("records how long the meshes took without waking the renderer again", () => {
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge(), store);
    actions.initialize();
    let notified = 0;
    const unsubscribe = store.value.subscribe(() => { notified += 1; });
    const before = notified;
    actions.recordSceneContentSync({
      syncMs: 4, total: 1, reused: 0, rebuilt: 1, removed: 0,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    expect(notified).toBe(before);
    unsubscribe();
    actions.dispose();
  });

  it("keeps derived parts when generation fails", () => {
    let generatedPoints: Float64Array | undefined;
    const bridge = {
      bundleTemplates: () => [
        {
          id: 102, kind: 0, name: "DEFAULT_SINGLE", defaultCount: 1, defaultSpacing: 0.2, fixedCount: true,
          fixedCountValue: 1, minCount: 1, maxCount: 1,
          cableTemplateId: 2, relatedPoleTypeId: 1, defaultLayer: 2,
          allowMidairNode: true, allowMidairBranch: true,
           supportWirePoleBandId: 0,
           rowFixtureAssemblyId: 0,
           endpointFixtureAssemblyId: 0,
          spanVisualAssembly: {
            supportPathEnabled: false,
            helixEnabled: false, helixRadius: 0, helixClearance: 0, endpointTrim: 0,
            visualMemberCount: 1, visualMemberSpacing: 0
          },
        }
      ],
      generateBundleVariation: (points: Float64Array) => {
        generatedPoints = points;
        return {
          ok: false,
          error: "backbone unsupported: test failure",
          generatedPoleCount: 0,
          generatedSpanCount: 0,
          totalMs: 0,
          timing: timing(0)
        };
      },
      scene: () => {
        throw new Error("scene must not refresh after failure");
      }
    } as unknown as WireBridge;
    const store = new ViewerStore();
    const existingPart = {
      info: {
        partKey: "edge:2",
        sourceVersion: "1",
        sampleOffset: 0,
        kind: 0,
        supplementalKind: 0,
        wireRadius: 0.02,
        materialStyle: 0,
        colorRgba: 0xffffffff,
        sourceNodeId: "0",
        sourceEdgeId: "1",
        sourceSpanId: "2",
        sourceBundleId: "3",
        bundleTemplateId: 0,
        laneIndex: 0,
        runId: 1,
        sampleCount: 2,
        resolvedHelixRadius: 0,
        fittingCount: 0,
        tiedToMessenger: false
      },
      samples: new Float64Array([0, 0, 2, 10, 0, 2])
    };
    store.update((current) => ({
      ...current,
      parts: [existingPart],
      pathPoints: [
        [0, 0, 0],
        [10, 0, 0]
      ],
      bundleTemplates: [
        {
          id: 102, kind: 0, category: 1, name: "DEFAULT_SINGLE", defaultCount: 1, defaultSpacing: 0.2, fixedCount: true,
          fixedCountValue: 1, minCount: 1, maxCount: 1,
          cableTemplateId: 2, relatedPoleTypeId: 1, defaultLayer: 2,
          allowMidairNode: true, allowMidairBranch: true,
          enableBranchDownOffset: false, branchEndpointOffset: 0,
          supportWirePoleBandId: 0,
          rowFixtureAssemblyId: 0,
          endpointFixtureAssemblyId: 0,
          spanVisualAssembly: {
            supportPathEnabled: false,
            helixEnabled: false, helixRadius: 0, helixClearance: 0, endpointTrim: 0,
            visualMemberCount: 1, visualMemberSpacing: 0
          },
        }
      ],
      selectedBundleTemplateId: 102,
      drawBundlePlacements: [{
        id: 1, bundleTemplateId: 102, count: 1,
        explicit: true, height: 7.4, offset: 0, spacing: 0.2
      }]
    }));

    new ViewerActions(bridge, store).generatePath();

    const snapshot = current(store);
    expect(generatedPoints).toEqual(new Float64Array([0, 0, 0, 10, 0, 0]));
    expect(snapshot.parts).toEqual([existingPart]);
    expect(snapshot.error).toBe("backbone unsupported: test failure");
  });
});

const bundleTemplate: BundleTemplateInfo = {
  id: 102,
  kind: 0,
  category: 1,
  name: "DEFAULT_SINGLE",
  defaultCount: 1,
  defaultSpacing: 0.2,
  fixedCount: true,
  fixedCountValue: 1,
  minCount: 1,
  maxCount: 1,
  cableTemplateId: 2,
  relatedPoleTypeId: 1,
  defaultLayer: 2,
  allowMidairNode: true,
  allowMidairBranch: true,
  enableBranchDownOffset: false,
  branchEndpointOffset: 0,
  supportWirePoleBandId: 0,
  rowFixtureAssemblyId: 0,
  endpointFixtureAssemblyId: 0,
  spanVisualAssembly: {
    supportPathEnabled: false,
    helixEnabled: false, helixRadius: 0, helixClearance: 0, endpointTrim: 0,
    visualMemberCount: 1, visualMemberSpacing: 0
  }
};

const cableTemplate: CableTemplateInfo = {
  id: 2,
  name: "LV",
  outerDiameter: 0.03,
  bendStiffness: 1,
  minBendRadius: 0.2,
  connectionSlack: 0.08,
  materialStyle: 2,
  colorRgba: 0xffffffff,
  sagFactor: 0.03,
  continuityPolicy: 0,
  supplementalEnabled: false,
  supplementalLateralOffset: 0,
  supplementalVerticalOffset: 0,
  supplementalWobbleAmplitude: 0,
  supplementalWobbleWavelength: 0,
  supplementalWobblePhase: 0,
  supplementalEndpointEnvelope: 0
};

const poleTemplate: PoleTemplateInfo = {
  id: 1,
  name: "DistributionPole",
  description: "default",
  defaultHeight: 10,
  poleVisualAssemblyId: 0,
  portBands: [],
  anchorSlots: []
};

type BridgeOverrides = Partial<WireBridge> & {
  saveStateText?: () => string;
  loadStateText?: (text: string) => OperationResult;
};

function actionBridge(overrides: BridgeOverrides = {}): WireBridge {
  let nextRoadLayoutTemplateId = 41;
  const emptyScene: SceneData = {
    parts: [],
    models: [],
    poles: [],
    supportNodes: [],
    backboneEdges: [],
    sceneRevision: 0
  };
  const bridge = {
    drawNearest: () => 0,
    spanById: (spanId: string) => ({
      id: spanId, portAId: "0", portBId: "0", bundleId: "501"
    }),
    bundleTemplates: () => [bundleTemplate],
    cableTemplates: () => [cableTemplate],
    poleTemplates: () => [poleTemplate],
    geometrySettings: () => ({
      curveSamples: 16,
      sagEnabled: true,
      sagFactor: 0.03,
      poleClearance: 0.05
    }),
    layoutSettings: () => ({
      angleCorrectionEnabled: true,
      cornerThresholdDeg: 70,
      minSideScale: 1,
      maxSideScale: 1.7
    }),
    visualSettings: () => ({
      enableInsulators: true,
      insulatorRadius: 0.07,
      insulatorLength: 0.16
    }),
    variationSettings: () => ({
      enabled: true, globalSeed: 1, worldCellSize: 40, worldBiasScale: 0.35,
      flowBiasScale: 0.4, poleDeltaScale: 0.18, localJitterScale: 0.07,
      sagVariationScale: 0.12, branchDownOffsetVariationScale: 0
    }),
    resolveDefaultBundlePlacement: () => ({
      ok: true,
      error: "",
      height: 7.4,
      offset: 0,
      spacing: bundleTemplate.defaultSpacing
    }),
    resolveRouteBundleVariation: () => ({
      ok: true,
      error: "",
      placements: [{
        id: 1,
        bundleTemplateId: bundleTemplate.id,
        count: 1,
        explicit: true,
        height: 7.4,
        offset: -0.25,
        spacing: bundleTemplate.defaultSpacing
      }]
    }),
    backboneBundleVariationForBundle: () => ({ ok: true, error: "", found: false }),
    backboneBundleVariation: () => ({ ok: true, error: "", found: false }),
    applyBackboneBundleVariation: () => ({ ok: true, error: "" }),
    resolveBundleVariationBranchPick: () => ({
      ok: true, error: "", positionX: 0, positionY: 0, positionZ: 0,
      supportKind: 0, nodeId: "0"
    }),
    updateCableTemplate: () => ({ ok: true, error: "" }),
    updateBackboneBundlePlacement: () => ({ ok: true, error: "" }),
    updatePoleTemplate: () => ({ ok: true, error: "" }),
    updateVariationSettings: () => ({ ok: true, error: "" }),
    clearPendingSupportNodes: () => ({ ok: true, error: "" }),
    roadAddSegment: () => ({ ok: true, error: "" }),
    roadPreviewSegment: () => ({ ok: true, error: "", meshes: [] }),
    roadPreviewInterval: (input: RoadSegmentInput) => ({
      startX: input.startX,
      startY: input.startY,
      handleAX: input.handleAX,
      handleAY: input.handleAY,
      handleBX: input.handleBX,
      handleBY: input.handleBY,
      endX: input.endX,
      endY: input.endY
    }),
    roadAddLane: () => ({ ok: true, error: "" }),
    roadScene: () => ({
      segmentCount: 0,
      roadLayoutTemplateCount: 0,
      transitionCount: 0,
      markingCount: 0,
      connectionGateCount: 0,
      junctionCount: 0,
      corridorCount: 0,
      nodes: [],
      centerlineSegments: [],
      lanePaths: [],
      corridors: [],
      roadLayoutTemplates: [],
      editableSegments: [],
      conditions: [],
      surfaceMeshes: [],
      markingMeshes: [],
      wearMeshes: [],
      piers: [],
      lowPlaces: [],
      areas: []
    }),
    roadUndoSegment: () => ({ ok: true, error: "" }),
    roadDeleteSegment: () => ({ ok: true, error: "" }),
    roadMoveNode: () => ({ ok: true, error: "" }),
    roadPreviewMoveNode: () => ({ ok: true, error: "", meshes: [] }),
    roadEditSegment: () => ({ ok: true, error: "" }),
    roadPreviewEditSegment: () => ({ ok: true, error: "", meshes: [] }),
    roadUpdateRoadLayoutTemplate: () => ({ ok: true, error: "" }),
    // Core assigns section IDs; the mock hands back a fresh one per call so no
    // test can lean on a particular number.
    roadAddRoadLayoutTemplate: () => ({
      ok: true,
      error: "",
      roadLayoutTemplateId: nextRoadLayoutTemplateId++
    }),
    roadClear: () => ({ ok: true, error: "" }),
    groundSaveState: () => "factory-ground",
    groundLoadState: () => ({ ok: true, error: "" }),
    groundTiles: () => [],
    fences: () => [],
    signs: () => [],
    settlePoles: () => false,
    roadSaveState: () => "factory-road-state",
    roadLoadState: () => ({ ok: true, error: "" }),
    beginPreviewEdit: () => undefined,
    cancelPreviewEdit: () => undefined,
    redoLastEdit: () => ({ ok: true, error: "" }),
    pushUndoSnapshot: () => ({ ok: true, error: "" }),
    undoLastEdit: () => ({ ok: true, error: "" }),
    dropUndoSnapshot: () => undefined,
    undoDepth: () => 0,
    scene: () => emptyScene,
    ...overrides
  } as WireBridge;
  if (overrides.saveStateBytes === undefined) {
    const saved = overrides.saveStateText ?? (() => "factory-state");
    bridge.saveStateBytes = () => new TextEncoder().encode(saved());
  }
  if (overrides.loadStateBytes === undefined) {
    const loaded = overrides.loadStateText ?? (() => ({ ok: true, error: "" }));
    bridge.loadStateBytes = (bytes: Uint8Array) => loaded(new TextDecoder().decode(bytes));
  }
  return bridge;
}

describe("viewport tool routing", () => {
  it("derives curved road handles independently of pointer motion history", () => {
    const base = {
      ...createRoadToolState(),
      mode: "bezier" as const,
      phase: "end" as const,
      draftStart: { x: 0, y: 0 },
      curveContinuationTangent: { x: 1, y: 0 }
    };
    const fromAbove = withRoadCurveEnd(
      { ...base, draftEnd: { x: 7, y: 12 } },
      { x: 20, y: 20 }
    );
    const fromBelow = withRoadCurveEnd(
      { ...base, draftEnd: { x: 12, y: 3 } },
      { x: 20, y: 20 }
    );
    expect(fromAbove.handleA).toEqual(fromBelow.handleA);
    expect(fromAbove.handleB).toEqual(fromBelow.handleB);
  });

  it("uses a lightweight wire guide and commits each interval without preview validation", () => {
    const previewWireInterval = vi.fn(() => ({
      ok: false,
      error: "preview generation must not gate a primary click",
      generatedPoleCount: 0,
      generatedSpanCount: 0,
      totalMs: 0,
      timing: timing(0),
      parts: [],
      poles: [],
      endpoint: [0, 0, 0] as [number, number, number],
      endpointSpec: null
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true,
      error: "",
      generatedPoleCount: 2,
      generatedSpanCount: 1,
      generatedPoleIds: ["101", "102"],
      generatedSpanIds: ["201"],
      generatedBundleIds: ["301"],
      totalMs: 1,
      timing: timing(1),
      endpoint: request.points[1],
      endpointSpec: null
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ previewWireInterval, generateWireInterval }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([12, 0, 0]);
    expect(previewWireInterval).not.toHaveBeenCalled();
    expect(current(store).wirePreview.request?.points).toEqual([[0, 0, 0], [12, 0, 0]]);

    actions.addViewportPoint([12, 0, 0]);
    expect(generateWireInterval).toHaveBeenCalledOnce();
    expect(generateWireInterval.mock.calls[0][0].points).toEqual([[0, 0, 0], [12, 0, 0]]);
    expect(current(store).pathPoints).toEqual([[12, 0, 0]]);
    expect(current(store).pathPointSpecs).toEqual([{ supportKind: 0, nodeId: "102" }]);

    actions.previewViewportPoint([24, 4, 0]);
    actions.addViewportPoint([24, 4, 0]);
    expect(generateWireInterval).toHaveBeenCalledTimes(2);
    expect(generateWireInterval.mock.calls[1][0].points).toEqual([[12, 0, 0], [24, 4, 0]]);
    expect(previewWireInterval).not.toHaveBeenCalled();
  });

  it("commits the displayed wire interval with Enter and then ends the session", () => {
    const requestResult = {
      ok: true,
      error: "",
      generatedPoleCount: 2,
      generatedSpanCount: 1,
      generatedPoleIds: ["101", "102"],
      generatedSpanIds: ["201"],
      generatedBundleIds: ["301"],
      totalMs: 1,
      timing: timing(1)
    };
    const previewWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ...requestResult, parts: [], poles: [], endpoint: request.points[1], endpointSpec: null
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ...requestResult, endpoint: request.points[1], endpointSpec: null
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ previewWireInterval, generateWireInterval }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([12, 3, 0]);
    actions.finishDrawSession();

    expect(generateWireInterval).toHaveBeenCalledOnce();
    expect(generateWireInterval.mock.calls[0][0].points).toEqual([[0, 0, 0], [12, 3, 0]]);
    expect(previewWireInterval).not.toHaveBeenCalled();
    expect(current(store).pathPoints).toEqual([]);
    expect(current(store).wirePreview.state).toBe("none");
  });

  it("keeps the wire guide and reports the commit reason when Enter fails", () => {
    const previewWireInterval = vi.fn();
    const generateWireInterval = vi.fn(() => ({
      ok: false,
      error: "wire connection needs more length",
      generatedPoleCount: 0,
      generatedSpanCount: 0,
      totalMs: 0,
      timing: timing(0),
      endpoint: [0.1, 0, 0] as [number, number, number],
      endpointSpec: null
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ previewWireInterval, generateWireInterval }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([0.1, 0, 0]);
    actions.finishDrawSession();

    expect(previewWireInterval).not.toHaveBeenCalled();
    expect(generateWireInterval).toHaveBeenCalledOnce();
    expect(current(store).pathPoints).toEqual([[0, 0, 0]]);
    expect(current(store).wirePreview.state).toBe("guide");
    expect(current(store).error).toBe("");
    expect(current(store).lastCommitFailure).toEqual(expect.objectContaining({
      message: "wire connection needs more length",
      operation: "wire interval"
    }));
  });

  it("updates the lightweight wire guide without asking Core to validate it", () => {
    const previewWireInterval = vi.fn();
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ previewWireInterval }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([1, 0, 0]);
    expect(current(store).wirePreview.state).toBe("guide");
    expect(current(store).wirePreview.request?.points[1]).toEqual([1, 0, 0]);
    actions.previewViewportPoint([10, 0, 0]);
    expect(current(store).wirePreview.state).toBe("guide");
    expect(current(store).wirePreview.request?.points[1]).toEqual([10, 0, 0]);
    expect(previewWireInterval).not.toHaveBeenCalled();
  });

  it("keeps committed wire intervals when Escape cancels the next preview", () => {
    const previewWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true, error: "", generatedPoleCount: 2, generatedSpanCount: 1,
      generatedPoleIds: ["101", "102"], generatedSpanIds: ["201"],
      generatedBundleIds: ["301"], totalMs: 1, timing: timing(1), parts: [], poles: [],
      endpoint: request.points[1], endpointSpec: null
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true, error: "", generatedPoleCount: 2, generatedSpanCount: 1,
      generatedPoleIds: ["101", "102"], generatedSpanIds: ["201"],
      generatedBundleIds: ["301"], totalMs: 1, timing: timing(1),
      endpoint: request.points[1], endpointSpec: null
    }));
    const loadStateText = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ previewWireInterval, generateWireInterval, loadStateText }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([12, 0, 0]);
    actions.addViewportPoint([12, 0, 0]);
    actions.previewViewportPoint([24, 4, 0]);
    actions.cancelDrawSession();
    actions.cancelDrawSession();

    expect(generateWireInterval).toHaveBeenCalledOnce();
    expect(loadStateText).not.toHaveBeenCalled();
    expect(current(store).pathPoints).toEqual([]);
    expect(current(store).wirePreview.state).toBe("none");
  });

  it("resolves route variation once and shares its concrete placement across preview and commit", () => {
    const resolveRouteBundleVariation = vi.fn((_rules: unknown, routeSeed: number) => ({
      ok: true,
      error: "",
      placements: [{
        id: routeSeed,
        bundleTemplateId: 102,
        count: 1,
        explicit: true,
        height: 7.2,
        offset: -0.31,
        spacing: 0.2
      }]
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true, error: "", generatedPoleCount: 2, generatedSpanCount: 1,
      generatedBundleIds: ["301"], generatedPoleIds: ["101", "102"],
      generatedSpanIds: ["201"], totalMs: 1, timing: timing(1),
      variationId: "901",
      endpoint: request.points[1], endpointSpec: null
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ resolveRouteBundleVariation, generateWireInterval }), store);
    actions.initialize();
    resolveRouteBundleVariation.mockClear();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([12, 0, 0]);
    const previewPlacement = current(store).wirePreview.request?.bundlePlacements[0];
    actions.addViewportPoint([12, 0, 0]);

    expect(resolveRouteBundleVariation).toHaveBeenCalledOnce();
    expect(generateWireInterval.mock.calls[0][0].bundlePlacements[0]).toEqual(previewPlacement);
    expect(generateWireInterval.mock.calls[0][0]).toMatchObject({
      routeSeed: current(store).wireRouteSeed,
      preferredSideSign: -1
    });
    expect(generateWireInterval.mock.calls[0][0].variationRules).toHaveLength(4);
    expect(current(store).wireRouteSeed).not.toBeNull();

    actions.cancelDrawSession();
    actions.addViewportPoint([30, 0, 0]);
    expect(resolveRouteBundleVariation).toHaveBeenCalledTimes(2);
  });

  it("ties a drawn placement to its own line when the route put up fewer than it lists", () => {
    const placement = (id: number, bundleTemplateId: number, height: number) => ({
      id, bundleTemplateId, count: 1, explicit: true, height, offset: -0.3, spacing: 0.2
    });
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      resolveRouteBundleVariation: () => ({
        ok: true, error: "", placements: [placement(1, 101, 11.15), placement(2, 102, 8.6)]
      }),
      generateWireInterval: (request: WireIntervalRequest) => ({
        ok: true, error: "", generatedPoleCount: 1, generatedSpanCount: 1,
        generatedBundleIds: ["302"], generatedPoleIds: ["101"],
        generatedSpanIds: ["201"], totalMs: 1, timing: timing(1),
        variationId: "901", endpoint: request.points[1], endpointSpec: null
      }),
      backboneBundleVariation: () => ({
        ok: true, error: "", found: true, variationId: "901", routeSeed: 123,
        preferredSideSign: -1, poleTypeId: 1,
        rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
        instances: [{ placementKey: 2, bundleId: "302" }]
      })
    }), store);
    actions.initialize();
    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([12, 0, 0]);

    expect(current(store).drawBundlePlacements.map((item) => [item.id, item.generatedBundleId]))
      .toEqual([[1, undefined], [2, "302"]]);
  });

  it.each([
    ["left", [0, 4], 1], ["right", [0, -4], -1], ["nowhere near", [0, 40], -1]
  ] as const)("leans the lines over the road when it lies %s", (_where, [, roadY], side) => {
    const resolveRouteBundleVariation = vi.fn((_rules: unknown, _seed: number, sign: number) => ({
      ok: true, error: "", placements: [{
        id: 1, bundleTemplateId: 104, count: 1, explicit: true, height: 6, offset: 0.3 * sign, spacing: 0.2
      }]
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true, error: "", generatedPoleCount: 1, generatedSpanCount: 1,
      generatedBundleIds: ["301"], generatedPoleIds: ["101"],
      generatedSpanIds: ["201"], totalMs: 1, timing: timing(1),
      endpoint: request.points[1], endpointSpec: null
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ resolveRouteBundleVariation, generateWireInterval }), store);
    actions.initialize();
    store.update((snapshot) => ({
      ...snapshot,
      road: {
        ...snapshot.road,
        scene: {
          ...snapshot.road.scene,
          centerlineSegments: [{
            id: 1, startX: -20, startY: roadY, startZ: 0, endX: 40, endY: roadY, endZ: 0,
            startSegmentDistanceM: 0, endSegmentDistanceM: 60, pickHalfWidthM: 3
          }]
        }
      }
    }));

    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([12, 0, 0]);

    expect(generateWireInterval.mock.calls[0][0].preferredSideSign).toBe(side);
    expect(generateWireInterval.mock.calls[0][0].bundlePlacements[0].offset).toBeCloseTo(0.3 * side);
    expect(current(store).drawBundlePlacements[0].offset).toBeCloseTo(0.3 * side);
  });

  it("keeps the finished route as the variation target until a new route starts", () => {
    const descriptor = {
      ok: true, error: "", found: true, variationId: "901", routeSeed: 123,
      preferredSideSign: -1, poleTypeId: 1,
      rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
      instances: [{ placementKey: 11, bundleId: "301" }]
    };
    const applyBackboneBundleVariation = vi.fn((_variationId: string) => ({
      ok: true, error: ""
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true, error: "", generatedPoleCount: 2, generatedSpanCount: 1,
      generatedBundleIds: ["301"], generatedPoleIds: ["101", "102"],
      generatedSpanIds: ["201"], totalMs: 1, timing: timing(1),
      variationId: "901", endpoint: request.points[1], endpointSpec: null
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      generateWireInterval,
      backboneBundleVariation: () => descriptor,
      applyBackboneBundleVariation
    }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([12, 0, 0]);
    expect(current(store).wireVariationId).toBe("901");
    actions.finishDrawSession();

    expect(current(store).wireVariationId).toBeNull();
    expect(current(store).selectedRouteVariation?.variationId).toBe("901");
    actions.setRouteVariation("heightSpread", 0.5);
    expect(applyBackboneBundleVariation).toHaveBeenCalledOnce();
    expect(applyBackboneBundleVariation.mock.calls[0][0]).toBe("901");

    actions.addViewportPoint([30, 0, 0]);
    expect(current(store).selectedRouteVariation).toBeNull();
  });

  it("loads the exact persisted variation for a selected Span and applies unified controls immediately", () => {
    const descriptor = {
      ok: true,
      error: "",
      found: true,
      variationId: "901",
      routeSeed: 123,
      preferredSideSign: -1,
      poleTypeId: 1,
      rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
      instances: [
        { placementKey: 11, bundleId: "301" },
        { placementKey: 12, bundleId: "302" }
      ]
    };
    const backboneBundleVariationForBundle = vi.fn(() => descriptor);
    const backboneBundleVariation = vi.fn(() => ({
      ...descriptor,
      routeSeed: appliedRouteSeed || descriptor.routeSeed
    }));
    let appliedVariationId = "";
    let appliedRules = descriptor.rules;
    let appliedRouteSeed = 0;
    const applyBackboneBundleVariation = vi.fn((
      variationId: string,
      rules: typeof descriptor.rules,
      routeSeed: number
    ) => {
      appliedVariationId = variationId;
      appliedRules = rules;
      appliedRouteSeed = routeSeed;
      return { ok: true, error: "" };
    });
    const store = new ViewerStore();
    const spans = [
      { id: "201", portAId: "101", portBId: "102", bundleId: "301" },
      { id: "203", portAId: "105", portBId: "106", bundleId: "302" }
    ];
    const actions = new ViewerActions(actionBridge({
      spanById: (spanId: string) => spans.find((span) => span.id === spanId) ?? null,
      backboneBundleVariationForBundle,
      backboneBundleVariation,
      applyBackboneBundleVariation
    }), store);

    actions.select("span", "201");
    expect(backboneBundleVariationForBundle).toHaveBeenCalledWith("301");
    expect(current(store).selectedRouteVariation?.variationId).toBe("901");
    actions.select("span", "203");
    expect(backboneBundleVariationForBundle).toHaveBeenLastCalledWith("302");
    expect(current(store).selectedRouteVariation?.variationId).toBe("901");

    actions.setRouteVariation("heightSpread", 0.5);
    actions.setRouteVariation("lateralSpread", 0.75);
    actions.rerollRouteSeed();
    const rerolledSeed = current(store).selectedRouteVariation?.routeSeed;
    expect(rerolledSeed).not.toBe(123);

    expect(applyBackboneBundleVariation).toHaveBeenCalledTimes(3);
    expect(appliedVariationId).toBe("901");
    expect(appliedRouteSeed).toBe(rerolledSeed);
    const authored = DEFAULT_BUNDLE_RULES[1];
    expect(appliedRules[1].heightMax - appliedRules[1].heightMin)
      .toBeCloseTo((authored.heightMax - authored.heightMin) * 0.5, 12);
    expect(appliedRules[1].lateralAbsMax - appliedRules[1].lateralAbsMin)
      .toBeCloseTo((authored.lateralAbsMax - authored.lateralAbsMin) * 0.75, 12);
  });

  it("uses the persisted descriptor as the neutral Apply baseline", () => {
    const persistedRules = [{
      bundleTemplateId: 104, minInstances: 2, maxInstances: 3,
      conductorCount: 1, heightMin: 6, heightMax: 7,
      lateralAbsMin: 0.3, lateralAbsMax: 0.7
    }];
    const descriptor = {
      ok: true, error: "", found: true, variationId: "904", routeSeed: 321,
      preferredSideSign: -1, poleTypeId: 1, rules: persistedRules,
      instances: [{ placementKey: 31, bundleId: "501" }]
    };
    const applyBackboneBundleVariation = vi.fn((
      _variationId: string,
      _rules: typeof persistedRules
    ) => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      selectedRouteVariation: { ...descriptor, variationId: "previous-route" },
      selectedRouteVariationControls: { density: 2, heightSpread: 0.5, lateralSpread: 0.5 }
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => descriptor,
      backboneBundleVariation: () => descriptor,
      applyBackboneBundleVariation
    }), store);

    actions.select("span", "205");
    actions.setRouteVariation("heightSpread", 1);

    expect(applyBackboneBundleVariation.mock.calls[0][1]).toEqual(persistedRules);
    expect(current(store).selectedRouteVariationControls).toEqual({
      density: 1, heightSpread: 1, lateralSpread: 1
    });
  });

  it.each(["same span", "sibling span", "cleared selection", "pole selection"])(
    "keeps one persisted baseline across control changes and %s reselection", (reselection) => {
    const persistedRules = [{
      bundleTemplateId: 104, minInstances: 2, maxInstances: 4,
      conductorCount: 1, heightMin: 5, heightMax: 7,
      lateralAbsMin: 0.2, lateralAbsMax: 0.6
    }];
    const descriptor = {
      ok: true, error: "", found: true, variationId: "907", routeSeed: 777,
      preferredSideSign: -1, poleTypeId: 1, rules: persistedRules,
      instances: [
        { placementKey: 71, bundleId: "801" },
        { placementKey: 72, bundleId: "802" }
      ]
    };
    let appliedRules = persistedRules;
    const applyBackboneBundleVariation = vi.fn((
      _variationId: string,
      rules: typeof persistedRules
    ) => {
      appliedRules = rules;
      return { ok: true, error: "" };
    });
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => ({ ...descriptor, rules: appliedRules }),
      backboneBundleVariation: () => ({ ...descriptor, rules: appliedRules }),
      scene: () => ({
        parts: [], models: [], poles: [], supportNodes: [], backboneEdges: [], sceneRevision: 0
      }),
      applyBackboneBundleVariation
    }), store);

    actions.select("span", "207");
    actions.setRouteVariation("heightSpread", 0.5);

    expect(applyBackboneBundleVariation.mock.calls[0][1][0]).toMatchObject({
      heightMin: 5.5, heightMax: 6.5
    });
    expect(current(store).selectedRouteVariation?.rules).toEqual(persistedRules);
    expect(current(store).selectedRouteVariationControls.heightSpread).toBe(0.5);

    if (reselection === "cleared selection") actions.clearSelection();
    if (reselection === "pole selection") actions.select("pole", "101");
    const spanId = reselection === "sibling span" ? "208" : "207";
    actions.select("span", spanId);
    expect(current(store).selection).toEqual({ kind: "span", id: spanId });
    actions.setRouteVariation("lateralSpread", 0.5);

    expect(appliedRules[0]).toMatchObject({
      heightMin: 5.5, heightMax: 6.5
    });
    expect(appliedRules[0].lateralAbsMin).toBeCloseTo(0.3, 12);
    expect(appliedRules[0].lateralAbsMax).toBeCloseTo(0.5, 12);
    expect(current(store).selectedRouteVariation?.rules).toEqual(persistedRules);
    expect(current(store).selectedRouteVariationControls).toEqual({
      density: 1, heightSpread: 0.5, lateralSpread: 0.5
    });

    actions.setRouteVariation("heightSpread", 1);
    expect(appliedRules[0]).toMatchObject({ heightMin: 5, heightMax: 7 });
  });

  it("applies route controls to the persisted variation while the same route is active", () => {
    const descriptor = {
      ok: true, error: "", found: true, variationId: "905", routeSeed: 654,
      preferredSideSign: -1, poleTypeId: 1,
      rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
      instances: [{ placementKey: 51, bundleId: "601" }]
    };
    const applyBackboneBundleVariation = vi.fn((
      _variationId: string,
      _rules: ReturnType<typeof routeBundleRules>,
      _routeSeed: number
    ) => ({ ok: true, error: "" }));
    const resolveRouteBundleVariation = vi.fn(() => ({
      ok: true, error: "", placements: [{
        id: 51, bundleTemplateId: 104, count: 1, explicit: true,
        height: 5.4, offset: -0.31, spacing: 0.16
      }]
    }));
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      spans: [{ id: "206", portAId: "111", portBId: "112", bundleId: "601" }],
      pathPoints: [[0, 0, 0]],
      wireRouteSeed: 654,
      wireVariationId: "905"
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => descriptor,
      backboneBundleVariation: () => descriptor,
      resolveRouteBundleVariation,
      applyBackboneBundleVariation
    }), store);

    actions.select("span", "206");
    actions.setRouteVariation("density", 1.25);

    expect(applyBackboneBundleVariation).toHaveBeenCalledOnce();
    expect(applyBackboneBundleVariation.mock.calls[0][0]).toBe("905");
    expect(applyBackboneBundleVariation.mock.calls[0][2]).toBe(654);
    expect(current(store).routeVariation.density).toBe(1.25);
    expect(current(store).drawBundlePlacements).toEqual([expect.objectContaining({
      id: 51, generatedBundleId: "601", height: 5.4, offset: -0.31
    })]);
    expect(current(store).error).toBe("");
  });

  it("rejects an individual placement edit on an active recipe-backed route without staging it", () => {
    const updateBackboneBundlePlacement = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      wireVariationId: "906",
      pathPoints: [[0, 0, 0]],
      drawBundlePlacements: [{
        id: 51, bundleTemplateId: 104, count: 1, explicit: true,
        height: 5.2, offset: -0.25, spacing: 0.16,
        generatedBundleId: "701"
      }]
    }));
    const actions = new ViewerActions(
      actionBridge({
        backboneBundleVariationForBundle: () => ({
          ok: true, error: "", found: true, variationId: "906"
        }),
        updateBackboneBundlePlacement
      }), store
    );

    actions.updateDrawBundlePlacement(51, { height: 8.8 });

    expect(updateBackboneBundlePlacement).not.toHaveBeenCalled();
    expect(current(store).drawBundlePlacements[0].height).toBe(5.2);
    expect(current(store).error).toContain("recipe-backed Bundle");
  });

  it("rejects finished recipe Bundle edits and implicit manual duplicates without stale state", () => {
    const updateBackboneBundlePlacement = vi.fn(() => ({
      ok: false, error: "core recipe ownership guard"
    }));
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      wireVariationId: null,
      pathPoints: [],
      drawBundleSource: "variation",
      drawBundlePlacements: [{
        id: 52, bundleTemplateId: 104, count: 1, explicit: true,
        height: 5.2, offset: -0.25, spacing: 0.16,
        generatedBundleId: "702"
      }]
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => ({
        ok: true, error: "", found: true, variationId: "907"
      }),
      updateBackboneBundlePlacement
    }), store);

    actions.updateDrawBundlePlacement(52, { height: 8.8 });
    expect(updateBackboneBundlePlacement).not.toHaveBeenCalled();
    expect(current(store).drawBundlePlacements).toHaveLength(1);
    expect(current(store).drawBundlePlacements[0].height).toBe(5.2);

    actions.duplicateDrawBundlePlacement(52);
    expect(current(store).drawBundlePlacements).toHaveLength(1);
    expect(current(store).drawBundleSource).toBe("variation");
    expect(current(store).error).toContain("implicit manual");
  });

  it("does not expose recipe controls for a manually generated selected Span", () => {
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      spans: [{ id: "201", portAId: "101", portBId: "102", bundleId: "301" }]
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => ({ ok: true, error: "", found: false })
    }), store);

    actions.select("span", "201");
    expect(current(store).selectedRouteVariation).toBeNull();
  });

  it("keeps the variation scope inspectable when the selected rule reaches zero instances", () => {
    const initial = {
      ok: true, error: "", found: true, variationId: "903", routeSeed: 789,
      preferredSideSign: -1, poleTypeId: 1,
      rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
      instances: [
        { placementKey: 21, bundleId: "401" },
        { placementKey: 22, bundleId: "402" }
      ]
    };
    const after = {
      ...initial,
      rules: initial.rules.map((rule) => rule.bundleTemplateId === 105
        ? { ...rule, minInstances: 0, maxInstances: 0 }
        : rule),
      instances: [{ placementKey: 21, bundleId: "401" }]
    };
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      spans: [{ id: "204", portAId: "107", portBId: "108", bundleId: "402" }]
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => initial,
      backboneBundleVariation: () => after,
      applyBackboneBundleVariation: () => ({ ok: true, error: "" })
    }), store);

    actions.select("span", "204");
    actions.setRouteVariation("density", 1);

    expect(current(store).selectedRouteVariation).toMatchObject({
      found: true,
      variationId: "903",
      instances: [{ placementKey: 21, bundleId: "401" }]
    });
  });

  it("keeps the selected descriptor staged and reports Core Apply failure", () => {
    const descriptor = {
      ok: true, error: "", found: true, variationId: "901", routeSeed: 123,
      preferredSideSign: -1, poleTypeId: 1,
      rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
      instances: [{ placementKey: 11, bundleId: "301" }]
    };
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      spans: [{ id: "201", portAId: "101", portBId: "102", bundleId: "301" }]
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => descriptor,
      backboneBundleVariation: () => descriptor,
      applyBackboneBundleVariation: () => ({
        ok: false,
        error: "backbone unsupported: zero-instance variation has no live exact membership source"
      })
    }), store);

    actions.select("span", "201");
    actions.setRouteVariation("density", 1.25);

    expect(current(store).selectedRouteVariation?.variationId).toBe("901");
    expect(current(store).selectedRouteVariation?.routeSeed).toBe(123);
    expect(current(store).selectedRouteVariationControls.density).toBe(1);
    expect(current(store).error).toContain("zero-instance variation");
  });

  it("surfaces an exact-target rejection and restores the persisted controls", () => {
    const descriptor = {
      ok: true, error: "", found: true, variationId: "902", routeSeed: 456,
      preferredSideSign: -1, poleTypeId: 1,
      rules: routeBundleRules({ density: 1, heightSpread: 1, lateralSpread: 1 }),
      instances: [{ placementKey: 12, bundleId: "302" }]
    };
    const store = new ViewerStore();
    store.update((snapshot) => ({
      ...snapshot,
      spans: [{ id: "202", portAId: "103", portBId: "104", bundleId: "302" }]
    }));
    const actions = new ViewerActions(actionBridge({
      backboneBundleVariationForBundle: () => descriptor,
      backboneBundleVariation: () => descriptor,
      applyBackboneBundleVariation: () => ({
        ok: false,
        error: "backbone unsupported: exact Bundle retirement target is missing"
      })
    }), store);

    actions.select("span", "202");
    actions.setRouteVariation("density", 1.25);

    expect(current(store).selectedRouteVariationControls.density).toBe(1);
    expect(current(store).error).toContain("retirement target");
  });

  it("applies route controls before the route and delegates active changes to persisted Apply", () => {
    const resolveRouteBundleVariation = vi.fn((_rules: Array<{
      bundleTemplateId: number; minInstances: number; maxInstances: number;
      heightMin: number; heightMax: number;
    }>, routeSeed: number) => ({
      ok: true,
      error: "",
      placements: [{
        id: routeSeed, bundleTemplateId: 102, count: 1, explicit: true,
        height: 7.2, offset: -0.31, spacing: 0.2
      }]
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ resolveRouteBundleVariation }), store);
    actions.initialize();
    resolveRouteBundleVariation.mockClear();

    actions.setRouteVariation("density", 0.5);
    actions.setRouteVariation("heightSpread", 0.5);
    actions.rerollRouteSeed();

    const rules = resolveRouteBundleVariation.mock.calls[0][0];
    expect(rules[0]).toMatchObject({ bundleTemplateId: 101, minInstances: 1, maxInstances: 1 });
    expect(rules[1]).toMatchObject({
      bundleTemplateId: 102, minInstances: 1, maxInstances: 2
    });
    expect(rules[1].heightMax - rules[1].heightMin)
      .toBeCloseTo((DEFAULT_BUNDLE_RULES[1].heightMax - DEFAULT_BUNDLE_RULES[1].heightMin) * 0.5, 12);
    const seed = current(store).wireRouteSeed;
    expect(seed).not.toBeNull();

    actions.addViewportPoint([0, 0, 0]);
    actions.setRouteVariation("density", 1.25);
    expect(current(store).routeVariation.density).toBe(1.25);
    expect(current(store).error).toBe("");
    expect(resolveRouteBundleVariation).toHaveBeenCalledTimes(2);
  });

  it("keeps a committed picked midair endpoint usable as the next wire anchor", () => {
    const midairPick = {
      hitKind: 2,
      hitId: "201",
      hitX: 6,
      hitY: 0,
      hitZ: 7.4,
      hasSegmentEndpoints: true,
      segmentNodeAId: "101",
      segmentNodeBId: "102",
      segmentEndpointAX: 0,
      segmentEndpointAY: 0,
      segmentEndpointAZ: 7.4,
      segmentEndpointBX: 12,
      segmentEndpointBY: 0,
      segmentEndpointBZ: 7.4
    };
    const resolveBranchPick = vi.fn(() => ({
      ok: true,
      error: "",
      positionX: 6,
      positionY: 0,
      positionZ: 7.4,
      supportKind: 1,
      nodeId: "9001",
      resolution: 1,
      snappedFromSegmentEndpoint: false
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true,
      error: "",
      generatedPoleCount: 1,
      generatedSpanCount: 1,
      generatedPoleIds: request.targetPick === undefined ? ["104"] : ["103"],
      generatedNodeIds: request.targetPick === undefined ? ["5001", "5002"] : ["5000", "7001"],
      generatedSpanIds: request.targetPick === undefined ? ["203"] : ["202"],
      generatedBundleIds: request.targetPick === undefined ? ["303"] : ["302"],
      totalMs: 1,
      timing: timing(1),
      endpoint: request.targetPick === undefined ? request.points[1] : [6, 0, 7.4] as [number, number, number],
      endpointSpec: request.targetPick === undefined ? null : { supportKind: 1, nodeId: "9001" }
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ resolveBranchPick, generateWireInterval }), store);
    actions.initialize();

    actions.addViewportPoint([0, 8, 0]);
    actions.addViewportPoint([6, 0, 7.4], midairPick);
    expect(current(store).pathPointSpecs).toEqual([{ supportKind: 1, nodeId: "7001" }]);

    actions.addViewportPoint([12, 8, 0]);
    expect(generateWireInterval).toHaveBeenCalledTimes(2);
    expect(generateWireInterval.mock.calls[1][0].pointSpecs[0]).toEqual({ supportKind: 1, nodeId: "7001" });
  });

  it("undoes only the last committed wire interval with the operation snapshot", () => {
    let coreState = "before-wire-interval";
    const previewWireInterval = vi.fn((request: WireIntervalRequest) => ({
      ok: true, error: "", generatedPoleCount: 2, generatedSpanCount: 1,
      generatedPoleIds: ["101", "102"], generatedSpanIds: ["201"],
      generatedBundleIds: ["301"], totalMs: 1, timing: timing(1), parts: [], poles: [],
      endpoint: request.points[1], endpointSpec: null
    }));
    const generateWireInterval = vi.fn((request: WireIntervalRequest) => {
      coreState = "after-wire-interval";
      return {
        ok: true, error: "", generatedPoleCount: 2, generatedSpanCount: 1,
        generatedPoleIds: ["101", "102"], generatedSpanIds: ["201"],
        generatedBundleIds: ["301"], totalMs: 1, timing: timing(1),
        endpoint: request.points[1], endpointSpec: null
      };
    });
    const kept: string[] = [];
    const pushUndoSnapshot = vi.fn(() => {
      kept.push(coreState);
      return { ok: true, error: "" };
    });
    const undoLastEdit = vi.fn(() => {
      const previous = kept.pop();
      if (previous === undefined) return { ok: false, error: "nothing kept" };
      coreState = previous;
      return { ok: true, error: "" };
    });
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      previewWireInterval,
      generateWireInterval,
      saveStateText: () => coreState,
      pushUndoSnapshot,
      undoLastEdit,
      undoDepth: () => kept.length
    }), store);
    actions.initialize();

    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([12, 0, 0]);
    actions.addViewportPoint([12, 0, 0]);
    actions.undoActiveTool();

    expect(pushUndoSnapshot).toHaveBeenCalledOnce();
    expect(undoLastEdit).toHaveBeenCalledOnce();
    expect(coreState).toBe("before-wire-interval");
    expect(kept).toEqual([]);
    expect(current(store).pathPoints).toEqual([]);
  });

  it("commits a complete straight road interval on the second viewport click", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();
    actions.setRoadSetting("junctionCornerRadiusM", 6.5);

    actions.setActiveTool("road");
    actions.addViewportPoint([2, 3, 0]);
    actions.previewViewportPoint([18, 5, 0]);

    expect(current(store).pathPoints).toEqual([]);
    expect(current(store).road.phase).toBe("end");
    expect(current(store).road.draftEnd).toEqual({ x: 18, y: 5 });

    actions.addViewportPoint([18, 5, 0]);

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      kind: "line",
      junctionCornerRadiusM: 6.5,
      startX: 2,
      startY: 3,
      endX: 18,
      endY: 5,
      spans: [expect.objectContaining({
        startX: 2,
        startY: 3,
        endX: 18,
        endY: 5
      })]
    }));
    expect(current(store).pathPoints).toEqual([]);
    expect(current(store).road.phase).toBe("end");
    expect(current(store).road.draftStart).toEqual({ x: 18, y: 5 });
  });

  it("passes draw plane height into road endpoint elevations", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({
      ok: true,
      error: "",
      segmentId: 22,
      corridorId: 9,
      endNodeId: 13
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.setDrawOption("drawPlaneZ", 3);
    actions.addViewportPoint([0, 0, 3]);
    actions.setDrawOption("drawPlaneZ", 6);
    actions.previewViewportPoint([18, 0, 6]);
    actions.addViewportPoint([18, 0, 6]);

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startElevationM: 3,
      endElevationM: 6
    }));
    expect(current(store).road.draftStartElevationM).toBe(6);
    expect(current(store).road.draftEndElevationM).toBe(6);
  });

  it("ignores a duplicate road endpoint click before committing an extension", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({
      ok: true,
      error: "",
      segmentId: 22,
      corridorId: 9,
      endNodeId: 13
    }));
    const roadPreviewInterval = vi.fn((input: RoadSegmentInput) => ({
      startX: input.startX,
      startY: input.startY,
      handleAX: input.handleAX,
      handleAY: input.handleAY,
      handleBX: input.handleBX,
      handleBY: input.handleBY,
      endX: input.endX,
      endY: input.endY
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment, roadPreviewInterval }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint(
      [40, 0, 0],
      {
        kind: "road",
        nodeId: 12,
        segmentId: 7,
        segmentDistanceM: 40,
        extensionCorridorId: 9
      }
    );
    const duplicate = actions.addViewportPoint(
      [40, 0, 0],
      {
        kind: "road",
        nodeId: 12,
        segmentId: 7,
        segmentDistanceM: 40,
        extensionCorridorId: 9
      }
    );
    actions.previewViewportPoint([60, 12, 0]);
    actions.addViewportPoint([60, 12, 0]);

    expect(duplicate).toEqual({
      kind: "ignored",
      reasonCode: "road_endpoint_matches_anchor"
    });
    expect(roadPreviewInterval).toHaveBeenCalledOnce();
    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startX: 40,
      startY: 0,
      endX: 60,
      endY: 12,
      startNodeId: 12,
      startSegmentId: 7,
      startSegmentDistanceM: 40,
      extensionCorridorId: 9
    }));
    expect(current(store).lastCommitFailure).toBeNull();
    expect(current(store).road.phase).toBe("end");
    expect(current(store).road.draftStart).toEqual({ x: 60, y: 12 });
  });

  it("uses a local road guide without calling Core during pointer movement", () => {
    const roadPreviewSegment = vi.fn(() => ({
      ok: false,
      error: "road span has zero length",
      failureCategory: CommitFailureCategory.InvalidInput,
      meshes: []
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ roadPreviewSegment }),
      store
    );
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([0.1, 0, 0]);

    expect(roadPreviewSegment).not.toHaveBeenCalled();
    expect(current(store).error).toBe("");
    expect(current(store).road.previewState).toBe("guide");
    expect(current(store).road.previewRequest).toEqual(expect.objectContaining({
      startX: 0,
      startY: 0,
      endX: 0.1,
      endY: 0
    }));
    expect(current(store).road.previewIssue).toBe("");
    expect(current(store).road.lastError).toBe("");
  });

  it("does not let pointer movement replace a prior commit failure", () => {
    const roadPreviewSegment = vi.fn(() => ({
      ok: false,
      error: "road preview internal failure",
      failureCategory: CommitFailureCategory.InternalError,
      meshes: []
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ roadPreviewSegment }),
      store
    );
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    store.setCommitFailure({
      ok: false,
      error: "commit failed",
      failureCategory: CommitFailureCategory.StateConflict,
      reasonCode: "stale_road_anchor"
    }, "road segment", [2, 3, 0]);
    actions.previewViewportPoint([10, 0, 0]);

    expect(roadPreviewSegment).not.toHaveBeenCalled();
    expect(current(store).error).toBe("");
    expect(current(store).road.previewIssue).toBe("");
    expect(current(store).lastCommitFailure).toEqual(expect.objectContaining({
      category: CommitFailureCategory.StateConflict,
      reasonCode: "stale_road_anchor",
      message: "commit failed"
    }));
  });

  it("commits each straight interval as one operation while continuing the session", () => {
    const roadAddSegment = vi.fn(() => ({
      ok: true,
      error: "",
      segmentId: 11,
      corridorId: 21,
      endNodeId: 12
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([20, 0, 0]);
    actions.addViewportPoint([32, 16, 0]);

    expect(roadAddSegment).toHaveBeenCalledTimes(2);
    expect(roadAddSegment).toHaveBeenNthCalledWith(1, expect.objectContaining({
      startNodeId: 0,
      extensionCorridorId: 0,
      spans: [expect.objectContaining({ startX: 0, startY: 0, endX: 20, endY: 0 })]
    }));
    expect(roadAddSegment).toHaveBeenNthCalledWith(2, expect.objectContaining({
      spans: [expect.objectContaining({ startX: 20, startY: 0, endX: 32, endY: 16 })]
    }));
    expect(current(store).road.phase).toBe("end");
  });

  it("commits the current straight preview with Enter and then ends the session", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({ ok: true, error: "", segmentId: 11, corridorId: 21, endNodeId: 12 }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([12, 4, 0]);
    actions.finishDrawSession();

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startX: 0,
      startY: 0,
      endX: 12,
      endY: 4
    }));
    expect(current(store).road.phase).toBe("start");
  });

  it("keeps committed road intervals when Escape cancels the next preview", () => {
    const roadAddSegment = vi.fn(() => ({ ok: true, error: "", segmentId: 11, corridorId: 21, endNodeId: 12 }));
    const roadUndoSegment = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment, roadUndoSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([10, 0, 0]);
    actions.addViewportPoint([10, 0, 0]);
    actions.previewViewportPoint([20, 4, 0]);
    actions.cancelDrawSession();
    actions.cancelDrawSession();

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadUndoSegment).not.toHaveBeenCalled();
    expect(current(store).road.phase).toBe("start");
    expect(current(store).road.previewState).toBe("none");
  });

  it("retains the straight anchor and preview request when commit fails", () => {
    const roadAddSegment = vi.fn(() => ({
      ok: false,
      error: "road connection needs more length",
      failureCategory: CommitFailureCategory.NotImplemented
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([10, 2, 0]);
    actions.addViewportPoint([10, 2, 0]);

    expect(current(store).road.phase).toBe("end");
    expect(current(store).road.previewState).toBe("guide");
    expect(current(store).road.previewRequest).not.toBeNull();
    expect(current(store).road.previewIssue).toBe("");
    expect(current(store).lastCommitFailure).toEqual(expect.objectContaining({
      category: CommitFailureCategory.NotImplemented,
      message: "road connection needs more length",
      operation: "road segment",
      attemptedPosition: [10, 2, 0]
    }));
  });

  it("normalizes a resumed degree-one endpoint to extension", () => {
    const roadAddSegment = vi.fn(() => ({ ok: true, error: "", segmentId: 11, endNodeId: 12 }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint(
      [20, 0, 0],
      { kind: "road", nodeId: 12, segmentId: 0, segmentDistanceM: 0, extensionCorridorId: 11 }
    );
    actions.addViewportPoint([32, 16, 0]);
    actions.commitRoadPath();

    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startNodeId: 12,
      extensionCorridorId: 11
    }));
  });

  it("passes a road segment snap target to the authoritative road state", () => {
    const roadAddSegment = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([20, 0, 0], { kind: "road", nodeId: 0, segmentId: 7, segmentDistanceM: 20 });
    actions.addViewportPoint([20, 24, 0]);
    actions.commitRoadPath();

    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startX: 20,
      startY: 0,
      endX: 20,
      endY: 24,
      startNodeId: 0,
      startSegmentId: 7,
      startSegmentDistanceM: 20
    }));
  });

  it("passes an end road segment snap target to the authoritative road state", () => {
    const roadAddSegment = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([20, 24, 0]);
    actions.addViewportPoint(
      [20, 0, 0],
      { kind: "road", nodeId: 0, segmentId: 7, segmentDistanceM: 20 }
    );

    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startX: 20,
      startY: 24,
      endX: 20,
      endY: 0,
      endNodeId: 0,
      endSegmentId: 7,
      endSegmentDistanceM: 20
    }));
  });

  it("passes both road segment snap targets in one authoritative request", () => {
    const roadAddSegment = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint(
      [20, 0, 0],
      { kind: "road", nodeId: 0, segmentId: 7, segmentDistanceM: 20 }
    );
    actions.addViewportPoint(
      [20, 24, 0],
      { kind: "road", nodeId: 0, segmentId: 9, segmentDistanceM: 12 }
    );

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      startSegmentId: 7,
      startSegmentDistanceM: 20,
      endSegmentId: 9,
      endSegmentDistanceM: 12
    }));
  });

  it("starts a new road branch when an existing road segment is snapped during continuous drawing", () => {
    const roadAddSegment = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([40, 0, 0]);
    actions.commitRoadPath();
    actions.addViewportPoint([20, 0, 0], { kind: "road", nodeId: 0, segmentId: 7, segmentDistanceM: 20 });
    actions.addViewportPoint([20, 24, 0]);
    actions.commitRoadPath();

    expect(roadAddSegment).toHaveBeenLastCalledWith(expect.objectContaining({
      startX: 20,
      startY: 0,
      endX: 20,
      endY: 24,
      startNodeId: 0,
      startSegmentId: 7,
      startSegmentDistanceM: 20
    }));
    expect(current(store).road.draftStartSegmentId).toBe(0);
    expect(current(store).road.draftStartSegmentDistanceM).toBe(0);
  });

  it("commits one curved road interval with one primary action after the anchor", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({ ok: true, error: "" }));
    const roadPreviewSegment = vi.fn((_input: RoadSegmentInput) => ({ ok: true, error: "", meshes: [] }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment, roadPreviewSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.setRoadMode("bezier");
    actions.addViewportPoint([0, 0, 0]);

    expect(current(store).road.phase).toBe("end");

    actions.previewViewportPoint([9, 9, 0]);
    actions.previewViewportPoint([18, 0, 0]);
    const displayedRequest = current(store).road.previewRequest;
    actions.addViewportPoint([18, 0, 0]);

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadPreviewSegment).not.toHaveBeenCalled();
    expect(roadAddSegment.mock.calls[0]?.[0]).toEqual(displayedRequest);
    expect(roadAddSegment).toHaveBeenCalledWith(expect.objectContaining({
      kind: "bezier",
      startX: 0,
      startY: 0,
      endX: 18,
      endY: 0,
      handleAX: expect.any(Number),
      handleAY: expect.any(Number),
      handleBX: expect.any(Number),
      handleBY: expect.any(Number)
    }));
    expect(current(store).road.phase).toBe("end");
  });

  it("commits the displayed curved preview with Enter and ends the session", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({ ok: true, error: "", segmentId: 11, corridorId: 21, endNodeId: 12 }));
    const roadPreviewSegment = vi.fn((_input: RoadSegmentInput) => ({ ok: true, error: "", meshes: [] }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ roadAddSegment, roadPreviewSegment }), store);
    actions.initialize();

    actions.setActiveTool("road");
    actions.setRoadMode("bezier");
    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([8, 6, 0]);
    actions.previewViewportPoint([18, 0, 0]);
    actions.finishDrawSession();

    expect(roadAddSegment).toHaveBeenCalledOnce();
    expect(roadPreviewSegment).not.toHaveBeenCalled();
    expect(current(store).road.phase).toBe("start");
  });

  it("reports the drawing mode on every interval of a continued curve", () => {
    const roadAddSegment = vi.fn((_input: RoadSegmentInput) => ({
      ok: true,
      error: "",
      segmentId: 11,
      endNodeId: 12,
      corridorId: 21
    }));
    const roadPreviewSegment = vi.fn((_input: RoadSegmentInput) => ({
      ok: true,
      error: "",
      meshes: []
    }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ roadAddSegment, roadPreviewSegment }),
      store
    );
    actions.initialize();

    actions.setActiveTool("road");
    actions.setRoadMode("bezier");
    actions.addViewportPoint([0, 0, 0]);
    actions.previewViewportPoint([9, 9, 0]);
    actions.previewViewportPoint([18, 0, 0]);
    actions.addViewportPoint([18, 0, 0]);
    actions.previewViewportPoint([24, -6, 0]);
    actions.addViewportPoint([30, -12, 0]);

    expect(roadAddSegment).toHaveBeenCalledTimes(2);
    expect(roadPreviewSegment).not.toHaveBeenCalled();
    // The tangent at a shared point needs the points on both sides of it, which
    // only core has. The viewer has to say which mode was drawn so core can
    // decide; it must not decide the shape itself.
    const first = roadAddSegment.mock.calls[0]?.[0];
    const continued = roadAddSegment.mock.calls[1]?.[0];
    expect(first?.kind).toBe("bezier");
    expect(continued?.kind).toBe("bezier");
    expect(continued?.extensionCorridorId).toBe(21);
  });

  it("routes one-click whole-segment deletion from the hovered centerline pick", () => {
    const roadDeleteSegment = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      roadDeleteSegment
    }), store);
    actions.initialize();
    actions.setActiveTool("road");

    actions.setRoadOperation("delete");
    actions.previewViewportPoint(
      [8, 0, 0],
      { kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 8 }
    );
    expect(current(store).road.hoveredDeleteSegmentId).toBe(12);
    actions.addViewportPoint([8, 0, 0], { kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 8 });
    expect(roadDeleteSegment).toHaveBeenCalledOnce();
    expect(roadDeleteSegment).toHaveBeenCalledWith(12);
    expect(current(store).road.hoveredDeleteSegmentId).toBe(0);
  });

  it("routes endpoint and control handle edits to their owning operations", () => {
    const roadPreviewEditSegment = vi.fn(() => ({ ok: true, error: "", meshes: [] }));
    const roadEditSegment = vi.fn(() => ({ ok: true, error: "" }));
    const roadPreviewMoveNode = vi.fn(() => ({ ok: true, error: "", meshes: [] }));
    const roadMoveNode = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const actions = new ViewerActions(actionBridge({
      roadScene: () => ({
        ...baseScene,
        editableSegments: [{
          id: 12,
          nodeAId: 20,
          nodeBId: 21,
          kind: "line",
          points: [{ x: 0, y: 0 }, { x: 6.6666666667, y: 0 }, { x: 13.3333333333, y: 0 }, { x: 20, y: 0 }],
          carrier: "ground"
        }]
      }),
      roadPreviewEditSegment,
      roadEditSegment,
      roadPreviewMoveNode,
      roadMoveNode
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("edit");
    actions.addViewportPoint([10, 0, 0], { kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10 });

    actions.previewRoadEditHandle(0, [-2, 3, 0]);
    expect(roadPreviewMoveNode).toHaveBeenCalledWith(20, -2, 3);
    actions.commitRoadEditHandle();
    expect(roadMoveNode).toHaveBeenCalledWith(20, -2, 3);
    expect(roadEditSegment).not.toHaveBeenCalled();

    actions.setRoadOperation("edit");
    actions.addViewportPoint([10, 0, 0], { kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10 });
    actions.previewRoadEditHandle(1, [7, 10, 0]);
    expect(roadPreviewEditSegment).toHaveBeenCalledWith(12, expect.objectContaining({
      kind: "bezier",
      handleAX: 7,
      handleAY: 10
    }));
    actions.commitRoadEditHandle();
    expect(roadEditSegment).toHaveBeenCalledWith(12, expect.objectContaining({ handleAX: 7, handleAY: 10 }));
  });



  it("ends a lane over the range that was picked", () => {
    const end = vi.fn((_input: unknown) => ({ ok: true, error: "" }));
    const add = vi.fn((_input: unknown) => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const scene = {
      ...actionBridge().roadScene(),
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 1 as const }], boundaries: []
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene, roadAddLane: add, roadEndLane: end
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.setRoadSetting("laneChange", "end");
    for (const at of [10, 30]) {
      actions.addViewportPoint([at, 0, 0], {
        kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: at
      });
    }
    expect(add).not.toHaveBeenCalled();
    expect(end.mock.calls).toEqual([[{
      corridorId: 30, direction: 1, side: "left",
      startSegmentId: 12, startT: 10 / 60, completeSegmentId: 12, completeT: 0.5
    }]]);
  });

  it("collects three arbitrary positions on one corridor", () => {
    const commit = vi.fn((_input: unknown) => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const scene = {
      ...baseScene,
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 1 as const }],
        boundaries: [
          { id: 100, role: 1 },
          { id: 200, role: 2 }
        ]
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene,
      roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });
    expect(current(store).road).toMatchObject({
      selectedLaneSegmentId: 12,
      selectedLaneDirection: 1,
      laneCorridorId: 30,
      laneEditStage: "transition-complete",
      laneTransitionStartSegmentId: 12,
      laneTransitionStartT: 10 / 60
    });
    actions.previewViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 30,
      laneId: 1010
    });
    expect(current(store).road).toMatchObject({
      hoveredLaneSegmentId: 12,
      hoveredLaneId: 1010,
      laneTransitionCompleteSegmentId: 12,
      laneTransitionCompleteT: 0.5
    });
    actions.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 30
    });
    expect(commit).toHaveBeenCalledOnce();
    expect(commit).toHaveBeenCalledWith(expect.objectContaining({
      corridorId: 30,
      direction: 1,
      startSegmentId: 12,
      startT: 10 / 60,
      completeSegmentId: 12,
      completeT: 0.5
    }));
  });
  it("resets the active add-lane range on cancel and operation switch", () => {
    const store = new ViewerStore();
    const scene = {
      ...actionBridge().roadScene(),
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 1 as const }], boundaries: []
      }]
    };
    const actions = new ViewerActions(actionBridge({ roadScene: () => scene }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    const start = () => actions.addViewportPoint([10, 0, 0], {
      kind: "road" as const, nodeId: 0, segmentId: 12,
      segmentDistanceM: 10
    });

    start();
    actions.cancelDrawSession();
    expect(current(store).road).toMatchObject({
      laneEditStage: "select",
      selectedLaneSegmentId: 0,
      laneCorridorId: 0,
      laneTransitionStartSegmentId: 0,
      laneTransitionCompleteSegmentId: 0
    });

    actions.setRoadOperation("add-lane");
    start();
    actions.setRoadOperation("draw");
    expect(current(store).road).toMatchObject({
      laneEditStage: "select",
      selectedLaneSegmentId: 0,
      laneCorridorId: 0,
      laneTransitionStartSegmentId: 0,
      laneTransitionCompleteSegmentId: 0
    });
  });
  it("commits add-lane after the completion point without a maintained end", () => {
    const commit = vi.fn((_input: unknown) => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const scene = {
      ...baseScene,
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 1 as const }], boundaries: []
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene, roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });
    actions.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 30
    });
    expect(commit).toHaveBeenCalledOnce();
  });
  it.each([
    ["same segment", 12, 30, ""],
    ["another segment in the corridor", 13, 30, "road_add_lane_taper_crosses_segment_boundary"],
    ["another corridor", 14, 30, "road_add_lane_position_not_on_selected_corridor"],
    ["the start position", 12, 10, "road_add_lane_positions_identical"]
  ])("sends the same add-lane request for click and confirm at %s",
    (_label, completeSegmentId, completeDistanceM, reasonCode) => {
      const baseScene = actionBridge().roadScene();
      const scene = {
        ...baseScene,
        corridors: [
          { id: 30, roadLayoutTemplateId: 1, lengthM: 120, segments: [
            { segmentId: 12, reversed: false, lengthM: 60 },
            { segmentId: 13, reversed: false, lengthM: 60 }
          ] },
          { id: 31, roadLayoutTemplateId: 1, lengthM: 60,
            segments: [{ segmentId: 14, reversed: false, lengthM: 60 }] }
        ],
        roadLayoutTemplates: [{
          id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
          laneWidthM: 3, medianWidthM: 0, laneCount: 2,
          hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
          lanes: [{ id: 1010, stripId: 1010, direction: 0 as const }], boundaries: []
        }]
      };
      const requests: unknown[] = [];
      const makeActions = () => {
        const store = new ViewerStore();
        const commit = vi.fn((input: unknown) => {
          requests.push(input);
          return {
            ok: reasonCode === "",
            error: reasonCode === "" ? "" : "mock Core rejection",
            failureCategory: CommitFailureCategory.InvalidInput,
            reasonCode
          };
        });
        const actions = new ViewerActions(actionBridge({
          roadScene: () => scene, roadAddLane: commit
        }), store);
        actions.initialize();
        actions.setActiveTool("road");
        actions.setRoadOperation("add-lane");
        actions.addViewportPoint([10, 0, 0], {
          kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
        });
        return { actions, store, commit };
      };
      const snap = {
        kind: "road" as const, nodeId: 0, segmentId: completeSegmentId,
        segmentDistanceM: completeDistanceM
      };
      const clicked = makeActions();
      clicked.actions.addViewportPoint([completeDistanceM, 0, 0], snap);
      const confirmed = makeActions();
      confirmed.actions.previewViewportPoint([completeDistanceM, 0, 0], snap);
      confirmed.actions.commitRoadPath();

      expect(clicked.commit).toHaveBeenCalledOnce();
      expect(confirmed.commit).toHaveBeenCalledOnce();
      expect(requests).toHaveLength(2);
      expect(requests[1]).toEqual(requests[0]);
      if (reasonCode !== "") {
        expect(current(clicked.store).lastCommitFailure?.reasonCode).toBe(reasonCode);
        expect(current(confirmed.store).lastCommitFailure?.reasonCode).toBe(reasonCode);
        expect(current(confirmed.store).road.laneTransitionCompleteSegmentId)
          .toBe(completeSegmentId);
      }
    });
  it("uses the Core reason for an add-lane taper crossing a segment boundary", () => {
    const commit = vi.fn((_input: unknown) => ({
      ok: false, error: "lane taper must stay within one road segment",
      failureCategory: CommitFailureCategory.NotImplemented,
      reasonCode: "road_add_lane_taper_crosses_segment_boundary"
    }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const scene = {
      ...baseScene,
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 120,
        segments: [
          { segmentId: 12, reversed: false, lengthM: 60 },
          { segmentId: 13, reversed: false, lengthM: 60 }
        ] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 0 as const }], boundaries: []
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene, roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 30
    });
    actions.addViewportPoint([90, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 13, segmentDistanceM: 30
    });

    expect(commit).toHaveBeenCalledOnce();
    expect(current(store).lastCommitFailure?.reasonCode)
      .toBe("road_add_lane_taper_crosses_segment_boundary");
    expect(current(store).road.laneEditStage).toBe("transition-complete");
  });
  it("normalizes add-lane picks against the hidden corridor direction", () => {
    const commit = vi.fn((_input: unknown) => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const scene = {
      ...baseScene,
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: true, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 0 as const }],
        boundaries: [
          { id: 100, role: 1 },
          { id: 200, role: 2 }
        ]
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene,
      roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 30
    });
    actions.previewViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });

    expect(current(store).road.laneTransitionCompleteT).toBe(10 / 60);

    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });
    expect(commit).toHaveBeenCalledWith(expect.objectContaining({
      corridorId: 30,
      startT: 0.5,
      completeT: 10 / 60
    }));
  });
  it("uses the Core reason for identical add-lane start and completion", () => {
    const commit = vi.fn((_input: unknown) => ({
      ok: false, error: "lane start and completion positions must be different",
      failureCategory: CommitFailureCategory.InvalidInput,
      reasonCode: "road_add_lane_positions_identical"
    }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const scene = {
      ...baseScene,
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 0 as const }],
        boundaries: []
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene,
      roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });
    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });

    expect(commit).toHaveBeenCalledOnce();
    expect(current(store).lastCommitFailure?.reasonCode)
      .toBe("road_add_lane_positions_identical");
    expect(current(store).road.laneEditStage).toBe("transition-complete");
  });
  it("uses the Core reason for an add-lane completion point on another corridor", () => {
    const commit = vi.fn((_input: unknown) => ({
      ok: false, error: "lane position is not on the selected corridor",
      failureCategory: CommitFailureCategory.InvalidInput,
      reasonCode: "road_add_lane_position_not_on_selected_corridor"
    }));
    const store = new ViewerStore();
    const baseScene = actionBridge().roadScene();
    const scene = {
      ...baseScene,
      corridors: [
        { id: 30, roadLayoutTemplateId: 1, lengthM: 60,
          segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] },
        { id: 31, roadLayoutTemplateId: 1, lengthM: 60,
          segments: [{ segmentId: 13, reversed: false, lengthM: 60 }] }
      ],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 0 as const }],
        boundaries: []
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene,
      roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });
    actions.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 13, segmentDistanceM: 50
    });

    expect(commit).toHaveBeenCalledOnce();
    expect(current(store).lastCommitFailure?.reasonCode)
      .toBe("road_add_lane_position_not_on_selected_corridor");
    expect(current(store).lastCommitFailure?.message)
      .toContain("lane position is not on the selected corridor");
    expect(current(store).road.laneEditStage).toBe("transition-complete");
  });
  it("keeps all add-lane selections after one rejected confirmation", () => {
    const commit = vi.fn(() => ({
      ok: false,
      error: "this road segment already has a section transition",
      failureCategory: CommitFailureCategory.InvalidInput,
      reasonCode: "road_add_lane_transition_conflict"
    }));
    const store = new ViewerStore();
    const scene = {
      ...actionBridge().roadScene(),
      corridors: [{ id: 30, roadLayoutTemplateId: 1, lengthM: 60,
        segments: [{ segmentId: 12, reversed: false, lengthM: 60 }] }],
      roadLayoutTemplates: [{
        id: 1, name: "JP 2 lane", strips: [], sidewalkWidthM: 2,
        laneWidthM: 3, medianWidthM: 0, laneCount: 2,
        hasCenterLine: true, hasOuterLines: true, roadClass: "collector" as const, alignmentOffsetFromLeftM: 5,
        lanes: [{ id: 1010, stripId: 1010, direction: 0 as const }],
        boundaries: [{ id: 200, role: 2 }]
      }]
    };
    const actions = new ViewerActions(actionBridge({
      roadScene: () => scene,
      roadAddLane: commit
    }), store);
    actions.initialize();
    actions.setActiveTool("road");
    actions.setRoadOperation("add-lane");
    actions.addViewportPoint([10, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 10
    });
    actions.addViewportPoint([30, 0, 0], {
      kind: "road", nodeId: 0, segmentId: 12, segmentDistanceM: 30
    });
    const rejected = current(store);
    expect(rejected.lastCommitFailure?.reasonCode)
      .toBe("road_add_lane_transition_conflict");
    expect(rejected.road.laneEditStage).toBe("transition-complete");
    expect(rejected.road.laneTransitionStartT).toBe(10 / 60);
    expect(rejected.road.laneTransitionCompleteT).toBe(0.5);
    actions.previewViewportPoint([55, 0, 0], {
      kind: "road", nodeId: 22, segmentId: 12, segmentDistanceM: 55
    });
    expect(commit).toHaveBeenCalledTimes(1);
    expect(current(store).lastCommitFailure?.reasonCode)
      .toBe("road_add_lane_transition_conflict");
  });
});
describe("shared draw outcomes", () => {
  // Road and wire answer the same questions about a draw session. Both run the
  // one contract so the viewer never reads an error string to tell what
  // happened.
  const rejection = {
    ok: false,
    error: "core state conflict: unknown node reference",
    failureCategory: CommitFailureCategory.StateConflict,
    reasonCode: "stale_anchor_reference"
  };

  it("road reports draw outcomes through the shared contract", () => {
    let reject = false;
    let committed = 0;
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        roadAddSegment: () => {
          if (reject) return rejection;
          committed += 1;
          return { ok: true, error: "" };
        }
      }),
      store
    );
    actions.initialize();
    actions.setActiveTool("road");

    verifySharedDrawContract({
      anchor: () => actions.addViewportPoint([0, 0, 0]),
      hoverValid: () => actions.previewViewportPoint([20, 0, 0]),
      commit: () => {
        reject = false;
        return actions.addViewportPoint([20, 0, 0]);
      },
      commitRejected: () => {
        reject = true;
        return actions.addViewportPoint([20, 0, 0]);
      },
      confirm: () => actions.finishDrawSession(),
      cancel: () => actions.cancelDrawSession(),
      hasAnchor: () => current(store).road.phase !== "start",
      committedCount: () => committed,
      lastFailure: () => {
        const failure = current(store).lastCommitFailure;
        return failure === null
          ? null
          : { category: failure.category, reasonCode: failure.reasonCode };
      }
    });
  });

  it("wire reports draw outcomes through the shared contract", () => {
    let reject = false;
    let committed = 0;
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        generateWireInterval: (request: WireIntervalRequest) => {
          const base = {
            generatedPoleCount: 0,
            generatedSpanCount: 0,
            generatedPoleIds: [] as string[],
            generatedSpanIds: [] as string[],
            generatedBundleIds: [] as string[],
            totalMs: 1,
            timing: timing(1),
            endpoint: request.points[1],
            endpointSpec: null
          };
          if (reject) return { ...base, ...rejection };
          committed += 1;
          return { ...base, ok: true, error: "", generatedSpanCount: 1 };
        }
      }),
      store
    );
    actions.initialize();
    actions.setActiveTool("wire");

    let x = 0;
    verifySharedDrawContract({
      anchor: () => actions.addViewportPoint([0, 0, 0]),
      hoverValid: () => actions.previewViewportPoint([x + 20, 0, 0]),
      commit: () => {
        reject = false;
        x += 20;
        return actions.addViewportPoint([x, 0, 0]);
      },
      commitRejected: () => {
        reject = true;
        return actions.addViewportPoint([x + 20, 0, 0]);
      },
      confirm: () => actions.finishDrawSession(),
      cancel: () => actions.cancelDrawSession(),
      hasAnchor: () => current(store).pathPoints.length > 0,
      committedCount: () => committed,
      lastFailure: () => {
        const failure = current(store).lastCommitFailure;
        return failure === null
          ? null
          : { category: failure.category, reasonCode: failure.reasonCode };
      }
    });
  });
});

describe("road section catalogue", () => {
  it("registers the catalogue once and selects the initial section by its assigned ID", () => {
    const registered: RoadSectionInput[] = [];
    let nextId = 71;
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        roadAddRoadLayoutTemplate: (section: RoadSectionInput) => {
          registered.push(section);
          return { ok: true, error: "", roadLayoutTemplateId: nextId++ };
        }
      }),
      store
    );

    expect(actions.initialize()).toBe(true);

    expect(registered).toHaveLength(ROAD_TEMPLATE_PRESETS.length);
    expect(registered.map((section) => section.strips.length)).toEqual(
      ROAD_TEMPLATE_PRESETS.map((preset) => preset.section.strips.length)
    );
    const snapshot = current(store);
    const initialPreset = ROAD_TEMPLATE_PRESETS.findIndex((preset) => preset.initial);
    expect(snapshot.road.selectedRoadLayoutTemplateId).toBe(71 + initialPreset);
    expect(snapshot.road.junctionCornerRadiusM).toBe(4);
    expect(snapshot.road.roadJunctionCornerRadiusDefaults[71 + initialPreset]).toBe(4);
    expect(snapshot.road.roadLayoutTemplateLabels[71 + initialPreset]).toBe(
      ROAD_TEMPLATE_PRESETS[initialPreset].label
    );
    // Restoring a saved workspace must not run the catalogue a second time.
    expect(registered).toHaveLength(ROAD_TEMPLATE_PRESETS.length);

    actions.setRoadSetting("junctionCornerRadiusM", 7.5);
    expect(current(store).road.junctionCornerRadiusM).toBe(7.5);
    actions.selectRoadLayoutTemplate(72);
    expect(current(store).road.selectedRoadLayoutTemplateId).toBe(72);
    expect(current(store).road.junctionCornerRadiusM).toBe(4);
  });

  it("makes a section for a side choice once and leaves the original alone", () => {
    const registered: RoadSectionInput[] = [];
    const roleIndex = ["outer_edge", "curb", "lane_divider", "median_edge"];
    const updated = vi.fn((_input: RoadSectionEditInput) => ({ ok: true, error: "" }));
    const bridge: WireBridge = actionBridge({
      roadUpdateRoadLayoutTemplate: updated,
      roadAddRoadLayoutTemplate: (section: RoadSectionInput) => {
        registered.push(section);
        return { ok: true, error: "", roadLayoutTemplateId: 70 + registered.length };
      },
      roadScene: () => ({
        ...actionBridge().roadScene(),
        roadLayoutTemplates: registered.map((section, index) => ({
          id: 71 + index,
          alignmentOffsetFromLeftM: section.alignmentOffsetFromLeftM,
          roadClass: section.roadClass,
          strips: section.strips,
          sidewalkWidthM: section.strips.find((s) => s.function === "sidewalk")?.widthM ?? 0,
          laneWidthM: section.laneBands[0].lateralEndM,
          medianWidthM: 0,
          laneCount: section.laneBands.length,
          hasCenterLine: section.boundaries.some((b) => b.marking?.role === "center_line"),
          hasOuterLines: section.boundaries.some((b) => b.marking?.role === "carriageway_edge"),
          lanes: section.laneBands,
          boundaries: section.boundaries.map((b) => ({ id: b.id, role: roleIndex.indexOf(b.role) }))
        }))
      })
    });
    const store = new ViewerStore();
    const actions = new ViewerActions(bridge, store);
    expect(actions.initialize()).toBe(true);
    const street = 71 + ROAD_TEMPLATE_PRESETS.findIndex((preset) => preset.key === "local-street");
    actions.selectRoadLayoutTemplate(street);

    actions.selectRoadSide("right", "none");
    const added = current(store).road.selectedRoadLayoutTemplateId;
    expect(added).toBe(70 + ROAD_TEMPLATE_PRESETS.length + 1);
    const section = registered.at(-1)!;
    expect(section.roadClass).toBe("local");
    expect(section.boundaries.map((boundary) => boundary.role))
      .toEqual(["curb", "lane_divider", "outer_edge"]);
    expect(section.boundaries.at(-1)!.marking).toBeUndefined();
    expect(section.alignmentOffsetFromLeftM).toBeCloseTo(2.0, 9);
    expect(roadSectionName(current(store).road, added)).toBe("JP local street / gutter | none");

    actions.selectRoadSide("right", "gutter");
    expect(current(store).road.selectedRoadLayoutTemplateId).toBe(street);
    actions.selectRoadSide("right", "none");
    expect(current(store).road.selectedRoadLayoutTemplateId).toBe(added);
    expect(registered).toHaveLength(ROAD_TEMPLATE_PRESETS.length + 1);

    actions.updateSelectedRoadLayoutTemplate({
      roadClass: "collector", sidewalkWidthM: 0, laneWidthM: 2.5, medianWidthM: 0,
      hasCenterLine: false, hasOuterLines: false
    });
    expect(updated).toHaveBeenCalledWith(expect.objectContaining({
      id: added, roadClass: "collector", alignmentOffsetFromLeftM: 2.5, lines: []
    }));
    actions.updateSelectedRoadLayoutTemplate({
      roadClass: "local", sidewalkWidthM: 0, laneWidthM: 2, medianWidthM: 0,
      hasCenterLine: true, hasOuterLines: false
    });
    expect(updated.mock.lastCall![0].lines).toEqual([
      { boundaryId: 200, marking: expect.objectContaining({ role: "center_line" }) }
    ]);
  });

  it("leaves the workspace unset when a section is rejected part way", () => {
    let calls = 0;
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        roadAddRoadLayoutTemplate: () => {
          calls += 1;
          return calls < 3
            ? { ok: true, error: "", roadLayoutTemplateId: 80 + calls }
            : { ok: false, error: "section template chain is incomplete" };
        }
      }),
      store
    );

    expect(actions.initialize()).toBe(false);

    const snapshot = current(store);
    expect(snapshot.error).toContain("section template chain is incomplete");
    expect(snapshot.road.selectedRoadLayoutTemplateId).toBe(0);
    expect(snapshot.road.roadLayoutTemplateLabels).toEqual({});
  });

  it("does not commit a road while no section is selected", () => {
    const added = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        roadAddRoadLayoutTemplate: () => ({ ok: false, error: "rejected" }),
        roadAddSegment: added
      }),
      store
    );

    expect(actions.initialize()).toBe(false);
    expect(current(store).road.selectedRoadLayoutTemplateId).toBe(0);

    actions.setActiveTool("road");
    actions.addViewportPoint([0, 0, 0]);
    actions.addViewportPoint([20, 0, 0]);

    expect(added).not.toHaveBeenCalled();
  });
});

describe("P1 action contracts", () => {
  it("uses the desktop viewer template defaults", () => {
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        bundleTemplates: () => [
          bundleTemplate,
          { ...bundleTemplate, id: 1, name: "HV_3PH" }
        ],
        cableTemplates: () => [
          cableTemplate,
          { ...cableTemplate, id: 7, name: "HV_BARE" }
        ],
        poleTemplates: () => [
          poleTemplate,
          { ...poleTemplate, id: 9, name: "CommunicationPole" }
        ]
      }),
      store
    );

    actions.initialize();

    const snapshot = current(store);
    expect(snapshot.selectedBundleTemplateId).toBe(102);
    expect(snapshot.selectedCableTemplateId).toBe(7);
    expect(snapshot.selectedPoleTemplateId).toBe(9);
  });

  it("does not mutate authoritative Core templates on startup", () => {
    const cableUpdates: CableTemplateInfo[] = [];
    const poleUpdates: PoleTemplateInfo[] = [];
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        cableTemplates: () => [
          { ...cableTemplate, id: 1, name: "HV_BARE", outerDiameter: 0.03 },
          { ...cableTemplate, id: 2, name: "LV_INSULATED", outerDiameter: 0.03 },
          { ...cableTemplate, id: 3, name: "COMM_MULTI", outerDiameter: 0.03 },
          { ...cableTemplate, id: 4, name: "OPTICAL_FIBER", outerDiameter: 0.03 }
        ],
        poleTemplates: () => [{
          ...poleTemplate,
          name: "CommunicationPole",
          defaultHeight: 11.35,
          portBands: [
            { bandId: 1, category: 0, layer: 2, side: 0, role: 1, lateralCenter: -0.6, lateralMin: -0.8, lateralMax: -0.4, heightCenter: 9, heightMin: 8.8, heightMax: 9.2, priority: 3, minSpacing: 0.2, allowMultiple: false, overflowPolicy: 0, enabled: true },
            { bandId: 2, category: 0, layer: 2, side: 1, role: 1, lateralCenter: 0, lateralMin: -0.2, lateralMax: 0.2, heightCenter: 9, heightMin: 8.8, heightMax: 9.2, priority: 2, minSpacing: 0.2, allowMultiple: false, overflowPolicy: 0, enabled: true },
            { bandId: 3, category: 0, layer: 2, side: 2, role: 1, lateralCenter: 0.6, lateralMin: 0.4, lateralMax: 0.8, heightCenter: 9, heightMin: 8.8, heightMax: 9.2, priority: 1, minSpacing: 0.2, allowMultiple: false, overflowPolicy: 0, enabled: true },
            { bandId: 4, category: 1, layer: 1, side: 0, role: 1, lateralCenter: -0.4, lateralMin: -0.5, lateralMax: -0.3, heightCenter: 8, heightMin: 7.8, heightMax: 8.2, priority: 1, minSpacing: 0.2, allowMultiple: true, overflowPolicy: 2, enabled: true },
            { bandId: 5, category: 2, layer: 1, side: 1, role: 1, lateralCenter: 0.2, lateralMin: 0, lateralMax: 0.4, heightCenter: 6.2, heightMin: 6, heightMax: 6.4, priority: 1, minSpacing: 0.2, allowMultiple: true, overflowPolicy: 2, enabled: true },
            { bandId: 6, category: 3, layer: 1, side: 1, role: 1, lateralCenter: 0.1, lateralMin: 0, lateralMax: 0.4, heightCenter: 6.6, heightMin: 6.4, heightMax: 6.8, priority: 1, minSpacing: 0.2, allowMultiple: true, overflowPolicy: 2, enabled: true },
            { bandId: 7, category: 4, layer: 0, side: 1, role: 3, lateralCenter: 0, lateralMin: -0.1, lateralMax: 0.1, heightCenter: 4.2, heightMin: 4.1, heightMax: 4.3, priority: 1, minSpacing: 0.2, allowMultiple: true, overflowPolicy: 2, enabled: true }
          ]
        }],
        updateCableTemplate: (template) => {
          cableUpdates.push(template);
          return { ok: true, error: "" };
        },
        updatePoleTemplate: (template) => {
          poleUpdates.push(template);
          return { ok: true, error: "" };
        }
      }),
      store
    );

    actions.initialize();

    expect(cableUpdates).toEqual([]);
    expect(poleUpdates).toEqual([]);
  });

  it("does not mutate authoritative geometry settings on startup", () => {
    let geometry = {
      curveSamples: 8,
      sagEnabled: true,
      sagFactor: 0.03,
      poleClearance: 0.05
    };
    const update = vi.fn((next: typeof geometry) => {
      geometry = { ...next };
      return { ok: true, error: "" };
    });
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        geometrySettings: () => geometry,
        updateGeometrySettings: update
      }),
      store
    );

    actions.initialize();

    expect(update).not.toHaveBeenCalled();
    expect(current(store).geometry.sagEnabled).toBe(true);
  });

  it("keeps startup free of authoritative update calls in source", () => {
    const source = readFileSync(new URL("../src/actions/viewer.ts", import.meta.url), "utf8");
    const start = source.indexOf("  initialize(): boolean {");
    const end = source.indexOf("  async restoreWorkspace()", start);
    expect(start).toBeGreaterThanOrEqual(0);
    expect(end).toBeGreaterThan(start);
    const initializeSource = source.slice(start, end);
    expect(initializeSource).not.toContain("updateCableTemplate(");
    expect(initializeSource).not.toContain("updatePoleTemplate(");
    expect(initializeSource).not.toContain("updateGeometrySettings(");
    expect(source).not.toContain("patchedCableTemplate");
    expect(source).not.toContain("patchedPoleTemplate");
    expect(source).not.toContain("JAPAN_DISTRIBUTION_PRIMITIVE");
  });


  it("sends geometry preview and logs only its commit", async () => {
    vi.useFakeTimers();
    const update = vi.fn(() => ({ ok: true, error: "" }));
    const bridge = actionBridge({ updateGeometrySettings: update });
    const store = new ViewerStore();
    const actions = new ViewerActions(bridge, store);
    actions.initialize();

    actions.previewGeometry("sagFactor", 0.05);
    expect(current(store).logs).toEqual([]);
    actions.recordFrame(16);
    actions.recordFrame(42);
    await vi.advanceTimersByTimeAsync(33);
    expect(update).toHaveBeenLastCalledWith(
      expect.objectContaining({ sagFactor: 0.05 })
    );

    actions.commitGeometry("sagFactor", 0.06);
    expect(update).toHaveBeenLastCalledWith(
      expect.objectContaining({ sagFactor: 0.06 })
    );
    expect(current(store).logs).toHaveLength(1);
    expect(current(store).lastInteractionFrames).toEqual({
      sampleCount: 2,
      maxFrameMs: 42,
      longFrameCount: 1
    });
    vi.useRealTimers();
  });

  it("refreshes settings and template catalogs on undo and redo", () => {
    let angle = 55;
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      undoDepth: () => 1,
      undoLastEdit: () => { angle = 70; return { ok: true, error: "" }; },
      redoLastEdit: () => { angle = 55; return { ok: true, error: "" }; },
      layoutSettings: () => ({ ...actionBridge().layoutSettings(), cornerThresholdDeg: angle }),
      bundleTemplates: () => [{ ...bundleTemplate, name: String(angle) }]
    }), store);
    actions.initialize();
    actions.undoActiveTool();
    expect(current(store).layout.cornerThresholdDeg).toBe(70);
    expect(current(store).bundleTemplates[0].name).toBe("70");
    actions.redoWireEdit();
    expect(current(store).layout.cornerThresholdDeg).toBe(55);
    expect(current(store).bundleTemplates[0].name).toBe("55");
  });

  it("routes layout failure to the visible error", () => {
    const update = vi.fn(() => ({ ok: false, error: "layout unsupported" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ updateLayoutSettings: update }),
      store
    );
    actions.initialize();

    actions.commitLayout("cornerThresholdDeg", 55);

    expect(update).toHaveBeenCalledWith(
      expect.objectContaining({ cornerThresholdDeg: 55 })
    );
    expect(current(store).error).toBe("layout unsupported");
    expect(current(store).layout.cornerThresholdDeg).toBe(70);
  });

  it("sends visual settings through the visual API", () => {
    const update = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ updateVisualSettings: update }),
      store
    );
    actions.initialize();

    actions.commitVisual("enableInsulators", false);

    expect(update).toHaveBeenCalledWith(
      expect.objectContaining({ enableInsulators: false })
    );
  });

  it("sends sag spread through the variation API", () => {
    const update = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ updateVariationSettings: update }),
      store
    );
    actions.initialize();

    actions.commitVariation("sagVariationScale", 0.24);

    expect(update).toHaveBeenCalledWith(
      expect.objectContaining({ sagVariationScale: 0.24 })
    );
  });

  it("keeps related pole application independent from bundle update", () => {
    const updateBundle = vi.fn(() => ({ ok: true, error: "" }));
    const applyRelated = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({
        updateBundleTemplate: updateBundle,
        applyRelatedPoleType: applyRelated
      }),
      store
    );
    actions.initialize();

    actions.commitBundleTemplate({ ...bundleTemplate, allowMidairNode: false });
    expect(updateBundle).toHaveBeenCalledOnce();
    expect(applyRelated).not.toHaveBeenCalled();

    actions.applyRelatedPoleType(bundleTemplate.id);
    expect(applyRelated).toHaveBeenCalledWith(bundleTemplate.id);
  });

  it("sends cable shape updates with the selected template", () => {
    const update = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ updateCableTemplate: update }),
      store
    );
    actions.initialize();

    actions.commitCableTemplate({ ...cableTemplate, sagFactor: 0.08 });

    expect(update).toHaveBeenCalledWith(
      expect.objectContaining({ id: cableTemplate.id, sagFactor: 0.08 }),
      []
    );
  });

  it("sends pole placement updates through pole template update", () => {
    const update = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(
      actionBridge({ updatePoleTemplate: update }),
      store
    );
    actions.initialize();

    actions.commitPoleTemplate({ ...poleTemplate, defaultHeight: 11 });

    expect(update).toHaveBeenCalledWith(
      expect.objectContaining({ id: poleTemplate.id, defaultHeight: 11 })
    );
  });

  it("routes tilt, reset, and override operations explicitly", () => {
    const tilt = vi.fn(() => ({ ok: true, error: "" }));
    const reset = vi.fn(() => ({ ok: true, error: "" }));
    const clearPole = vi.fn(() => ({ ok: true, error: "" }));
    const clearSocket = vi.fn(() => ({ ok: true, error: "" }));
    const clearBranch = vi.fn(() => ({ ok: true, error: "" }));
    const bridge = actionBridge({
      scene: () => ({
        parts: [],
        models: [],
        poles: [
          {
            id: "42",
            height: 10,
            positionX: 0, positionY: 0, positionZ: 0,
            rotationX: 0, rotationY: 0, rotationZ: 0,
            scaleX: 1, scaleY: 1, scaleZ: 1
          }
        ],
        ports: [],
        spans: [],
        supportNodes: [],
        backboneEdges: [],
        sceneRevision: 0
      }),
      applyPoleTilt: tilt,
      resetSpanReferenceLengths: reset,
      clearPoleOrientationOverride: clearPole,
      clearSpanSocketOverride: clearSocket,
      clearSpanBranchDownOverride: clearBranch
    });
    const store = new ViewerStore();
    const actions = new ViewerActions(bridge, store);
    actions.initialize();
    store.update((current) => ({
      ...current,
      poles: bridge.scene().poles
    }));

    actions.applyTiltToAll(3);
    expect(tilt).toHaveBeenCalledWith(["42"], 3);
    actions.select("pole", "42");
    actions.applyTiltToSelection(4);
    expect(tilt).toHaveBeenCalledWith(["42"], 4);
    actions.resetSpanReferenceLengths();
    expect(reset).toHaveBeenCalledOnce();

    actions.clearSelectedOverride("pole");
    expect(clearPole).toHaveBeenCalledWith("42");
    actions.select("span", "77");
    actions.clearSelectedOverride("socketA");
    actions.clearSelectedOverride("socketB");
    actions.clearSelectedOverride("branchDown");
    expect(clearSocket).toHaveBeenNthCalledWith(1, "77", true);
    expect(clearSocket).toHaveBeenNthCalledWith(2, "77", false);
    expect(clearBranch).toHaveBeenCalledWith("77");
    actions.dispose();
  });

  it("updates draw and selection state without touching the bridge", () => {
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge(), store);
    actions.initialize();

    actions.setDrawOption("directionMode", 2);
    actions.setDrawOption("showPreview", false);
    actions.select("span", "8");

    expect(current(store)).toEqual(
      expect.objectContaining({
        directionMode: 2,
        showPreview: false,
        selection: { kind: "span", id: "8" }
      })
    );
    actions.clearSelection();
    expect(current(store).selection).toBeNull();
  });

  it("ignores a path point that overlaps the previous point", () => {
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge(), store);
    actions.initialize();

    actions.addPathPoint([1, 2, 3]);
    actions.addPathPoint([1, 2, 3]);

    expect(current(store).pathPoints).toEqual([[1, 2, 3]]);
  });

  it("clears pending support-node drafts when clearing the draw path", () => {
    const clearPendingSupportNodes = vi.fn(() => ({ ok: true, error: "" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ clearPendingSupportNodes }), store);
    actions.initialize();

    actions.addPathPoint([1, 2, 3]);
    actions.clearPath();

    expect(clearPendingSupportNodes).toHaveBeenCalledTimes(1);
    expect(current(store).pathPoints).toEqual([]);
    expect(current(store).pathPointSpecs).toEqual([]);
  });

  it("keeps the draw path when pending support-node draft clear fails", () => {
    const clearPendingSupportNodes = vi.fn(() => ({ ok: false, error: "clear failed" }));
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({ clearPendingSupportNodes }), store);
    actions.initialize();

    actions.addPathPoint([1, 2, 3]);
    actions.clearPath();

    expect(clearPendingSupportNodes).toHaveBeenCalledTimes(1);
    expect(current(store).pathPoints).toEqual([[1, 2, 3]]);
    expect(current(store).error).toBe("clear failed");
  });

  it("does not send stale generated bundle ids during route generation", () => {
    let placements: BundlePlacement[] | undefined;
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      generate: (_points, sentPlacements) => {
        placements = sentPlacements as BundlePlacement[];
        return {
          ok: true,
          error: "",
          generatedPoleCount: 1,
          generatedSpanCount: 1,
          generatedBundleIds: ["new-bundle"],
          totalMs: 1,
          timing: timing(1)
        };
      }
    }), store);
    actions.initialize();
    store.update((snapshot) => ({
      ...snapshot,
      drawBundlePlacements: snapshot.drawBundlePlacements.map((placement) => ({
        ...placement,
        generatedBundleId: "stale-bundle"
      }))
    }));

    actions.addPathPoint([0, 0, 0]);
    actions.addPathPoint([10, 0, 0]);

    expect(placements?.[0]?.generatedBundleId).toBeUndefined();
  });

  it("passes required resolved snap identities through the viewer action entry", () => {
    const coveredEntries = new Set<string>();
    const scenarios = [
      { cell: "BOS:add_one_edge:S1", supportKind: 0, nodeId: "42" },
      { cell: "BOS:add_one_edge:SM", supportKind: 1, nodeId: "9001" }
    ];
    for (const scenario of scenarios) {
      let nodeSpecs: Array<{ pointIndex: number; supportKind: number; nodeId: string }> | undefined;
      const store = new ViewerStore();
      const actions = new ViewerActions(actionBridge({
        resolveBranchPick: () => ({
          ok: true,
          error: "",
          positionX: 5,
          positionY: 0,
          positionZ: 4,
          supportKind: scenario.supportKind,
          nodeId: scenario.nodeId
        }),
        generateBundleVariation: (
          _points, _rules, _seed, _side, _interval, _poleType, _direction, _tilt, specs
        ) => {
          nodeSpecs = Array.isArray(specs) ? specs : undefined;
          return {
            ok: true,
            error: "",
            generatedPoleCount: 1,
            generatedSpanCount: 1,
            totalMs: 1,
            timing: timing(1)
          };
        },
        scene: () => ({
          parts: [],
          models: [],
          poles: [],
          ports: [],
          spans: [],
          supportNodes: [],
          backboneEdges: [],
          sceneRevision: 0
        })
      }), store);
      actions.initialize();

      actions.addPathPoint([5, 0, 0], {
        hitKind: 2,
        hitId: "0",
        hitX: 5,
        hitY: 0,
        hitZ: 0,
        hasSegmentEndpoints: true,
        segmentNodeAId: "10",
        segmentNodeBId: "11",
        segmentEndpointAX: 0,
        segmentEndpointAY: 0,
        segmentEndpointAZ: 0,
        segmentEndpointBX: 10,
        segmentEndpointBY: 0,
        segmentEndpointBZ: 0
      });
      actions.addPathPoint([5, 8, 0]);
      actions.generatePath();

      expect(nodeSpecs).toEqual([{
        pointIndex: 0,
        supportKind: scenario.supportKind,
        nodeId: scenario.nodeId
      }]);
      coveredEntries.add(scenario.cell);
    }
    expect(missingBackboneEntryCells("viewer_action", coveredEntries)).toEqual([]);
  });

  it("starts a new path after generation by default and undoes one point", () => {
    const store = new ViewerStore();
    const actions = new ViewerActions(actionBridge({
      generateBundleVariation: () => ({
        ok: true,
        error: "",
        generatedPoleCount: 2,
        generatedSpanCount: 1,
        totalMs: 1,
        timing: timing(1)
      }),
      scene: () => ({
        parts: [],
        models: [],
        poles: [],
        ports: [],
        spans: [],
        supportNodes: [],
        backboneEdges: [],
        sceneRevision: 0
      })
    }), store);
    actions.initialize();
    actions.addPathPoint([0, 0, 0]);
    actions.addPathPoint([10, 0, 0]);

    actions.generatePath();
    expect(current(store).pathPoints).toEqual([]);

    actions.addPathPoint([20, 0, 0]);
    actions.addPathPoint([30, 0, 0]);
    actions.undoPathPoint();
    expect(current(store).pathPoints).toEqual([[20, 0, 0]]);
  });
});

function coreText(document: { coreState: Uint8Array } | null): string {
  return document === null ? "" : new TextDecoder().decode(document.coreState);
}

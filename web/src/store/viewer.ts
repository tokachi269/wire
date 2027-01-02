import type { SceneChanges } from "../bridge/sceneChanges";
import { writable, type Readable } from "svelte/store";
import type {
  BundleTemplateInfo,
  BundlePlacement,
  CableTemplateInfo,
  BackboneEdgeInfo,
  GenerationTiming,
  GeometrySettings,
  LayoutSettings,
  PoleInfo,
  PoleTemplateInfo,
  SupportNodeInfo,
  VisualModelInstanceInfo,
  VisualPartInfo,
  VisualSettings,
  VariationSettings,
  RouteVariationControls,
  BackboneBundleVariationInfo,
  WireIntervalRequest
} from "../model";
import { CommitFailureCategory, type CommitFailure, type OperationResult } from "../model";
import type { WeatherName } from "../daylight";
import { createHousesState, type HousesState } from "../houses";
import type { ServicesState } from "../service_lines";
import type { KerbSlope } from "../kerb_slopes";
import type { StayWire } from "../stay_wires";
import { createGroundToolState, type GroundToolState } from "../ground";
import { createRoadsideState, type RoadsideState } from "../roadside";
import { createRoadToolState, type RoadToolState } from "../road";

export type { ChangedSince, SceneChanges } from "../bridge/sceneChanges";

export type WorldPoint = [number, number, number];
export type SelectionKind =
  | "pole"
  | "port"
  | "span"
  | "supportNode"
  | "road"
  | "roadSegment";
export const RIGHT_PANELS = ["wire", "road", "houses", "view"] as const;
export type RightPanelMode = (typeof RIGHT_PANELS)[number];
/** Work that takes many frames, and how much of it is done. */
export interface Progress {
  what: "parts" | "streets" | "poles" | "houses";
  done: number;
  of: number;
  /** Nothing can be done just now. */
  waiting?: boolean;
}
/** One line from point to point, or poles along the whole side of a road. */
export type WireOperation = "line" | "along-road";

export type ActiveTool = "wire" | "road" | "ground";
export type DrawActionResult =
  | { kind: "anchor-accepted" }
  | { kind: "commit-succeeded" }
  | { kind: "commit-rejected"; reasonCode: string }
  | { kind: "session-ended" }
  | { kind: "operation-applied" }
  | { kind: "ignored"; reasonCode: string };

export interface VisualPart {
  info: VisualPartInfo;
  samples: Float64Array;
}

export interface PathPointSpec {
  supportKind: number;
  nodeId: string;
}

export interface WirePreviewState {
  state: "none" | "guide";
  request: WireIntervalRequest | null;
}

/** Easy to look about, or as a video taken by hand. */
export type WalkStyle = "steady" | "handheld";

export interface ViewerSnapshot {
  parts: VisualPart[];
  models: VisualModelInstanceInfo[];
  poles: PoleInfo[];
  supportNodes: SupportNodeInfo[];
  backboneEdges: BackboneEdgeInfo[];
  sceneRevision: number;
  sceneChanges?: SceneChanges;
  /** The same, but still while only the drawing of what is there goes on. */
  wiresRevision: number;
  error: string;
  lastCommitFailure: CommitFailure | null;
  lastDrawActionResult: DrawActionResult | null;
  buildMismatch: {
    webSourceHash: string;
    webVersion: string;
    wasmSourceHash: string;
    wasmVersion: string;
  } | null;
  generationMs: number | null;
  generationTiming: GenerationTiming | null;
  generationCallMs: number | null;
  sceneUpdateMs: number | null;
  sceneReadMs: number | null;
  sceneApplyMs: number | null;
  sceneRedrawnParts: number | null;
  scenePartCount: number | null;
  workspaceSaveMs: number | null;
  viewerUpdateMs: number | null;
  pathPoints: WorldPoint[];
  pathPointSpecs: Array<PathPointSpec | null>;
  wirePreview: WirePreviewState;
  bundleTemplates: BundleTemplateInfo[];
  selectedBundleTemplateId: number | null;
  drawBundlePlacements: BundlePlacement[];
  drawBundleSource: "variation" | "manual";
  wireRouteSeed: number | null;
  wireVariationId: string | null;
  routeVariation: RouteVariationControls;
  selectedRouteVariation: BackboneBundleVariationInfo | null;
  selectedRouteVariationControls: RouteVariationControls;
  cableTemplates: CableTemplateInfo[];
  selectedCableTemplateId: number | null;
  poleTemplates: PoleTemplateInfo[];
  selectedPoleTemplateId: number | null;
  geometry: GeometrySettings;
  layout: LayoutSettings;
  visual: VisualSettings;
  variation: VariationSettings;
  interaction: {
    controlId: string;
    param: string;
    startValue: number | boolean;
  } | null;
  logs: string[];
  selection: { kind: SelectionKind; id: string } | null;
  cameraFov: number;
  weather: WeatherName;
  panini: boolean;
  /** Not saved: a page opens with the town seen from above. */
  walking: WalkStyle | null;
  /** A finger holds the button that goes ahead. */
  walkAhead: boolean;
  /** The parts of the poles are on their way, and nothing can be edited yet. */
  opening: boolean;
  laying: Progress | null;
  showBackboneOverlay: boolean;
  showGroundGrid: boolean;
  showPreview: boolean;
  keepPathAfterGenerate: boolean;
  drawPlaneZ: number;
  intervalM: number;
  clickedPointsOnly: boolean;
  directionMode: number;
  maxTiltDeg: number;
  solidSupportRender: boolean;
  selectionIncludePoles: boolean;
  selectionIncludeMidair: boolean;
  selectionIncludeSpans: boolean;
  showLeftPanel: boolean;
  showRightPanel: boolean;
  autoSaveWorkspace: boolean;
  rightPanelMode: RightPanelMode;
  activeTool: ActiveTool;
  wireOperation: WireOperation;
  workspaceLeftWidth: number;
  workspaceWidth: number;
  lastInteractionFrames: {
    sampleCount: number;
    maxFrameMs: number;
    longFrameCount: number;
  } | null;
  road: RoadToolState;
  ground: GroundToolState;
  roadside: RoadsideState;
  houses: HousesState;
  services: ServicesState;
  stays: readonly StayWire[];
  /** Laid against the kerb by the houses, and never saved. */
  kerbSlopes: readonly KerbSlope[];
}

export function createViewerSnapshot(): ViewerSnapshot {
  return {
    parts: [],
    models: [],
    poles: [],
    sceneRevision: 0,
    wiresRevision: 0,
    supportNodes: [],
    backboneEdges: [],
    error: "",
    lastCommitFailure: null,
    lastDrawActionResult: null,
    buildMismatch: null,
    generationMs: null,
    generationTiming: null,
    generationCallMs: null,
    sceneUpdateMs: null,
    sceneReadMs: null,
    sceneApplyMs: null,
    sceneRedrawnParts: null,
    scenePartCount: null,
    workspaceSaveMs: null,
    viewerUpdateMs: null,
    pathPoints: [],
    pathPointSpecs: [],
    wirePreview: { state: "none", request: null },
    bundleTemplates: [],
    selectedBundleTemplateId: null,
    drawBundlePlacements: [],
    drawBundleSource: "variation",
    wireRouteSeed: null,
    wireVariationId: null,
    routeVariation: { density: 1, heightSpread: 1, lateralSpread: 1 },
    selectedRouteVariation: null,
    selectedRouteVariationControls: { density: 1, heightSpread: 1, lateralSpread: 1 },
    cableTemplates: [],
    selectedCableTemplateId: null,
    poleTemplates: [],
    selectedPoleTemplateId: null,
    geometry: {
      curveSamples: 24,
      sagEnabled: true,
      sagFactor: 0.03,
      poleClearance: 0.05
    },
    layout: {
      angleCorrectionEnabled: true,
      cornerThresholdDeg: 70,
      minSideScale: 1,
      maxSideScale: 1.7
    },
    visual: {
      enableInsulators: true,
      insulatorRadius: 0.07,
      insulatorLength: 0.16
    },
    variation: {
      enabled: true,
      globalSeed: 1,
      worldCellSize: 40,
      worldBiasScale: 0.35,
      flowBiasScale: 0.4,
      poleDeltaScale: 0.18,
      localJitterScale: 0.07,
      sagVariationScale: 0.3,
      branchDownOffsetVariationScale: 0,
      cableGaugeVariationScale: 0.18,
      sectionSpreadVariationScale: 0.35,
      sectionTwistVariationScale: 0.3,
      connectionSlackVariationScale: 0.12
    },
    interaction: null,
    logs: [],
    selection: null,
    cameraFov: 48,
    weather: "cloudy",
    panini: false,
    walking: null,
    walkAhead: false,
    opening: false,
    laying: null,
    showBackboneOverlay: true,
    showGroundGrid: true,
    showPreview: true,
    keepPathAfterGenerate: false,
    drawPlaneZ: 0,
    intervalM: 0,
    clickedPointsOnly: true,
    directionMode: 0,
    maxTiltDeg: 5,
    solidSupportRender: true,
    selectionIncludePoles: true,
    selectionIncludeMidair: true,
    selectionIncludeSpans: true,
    showLeftPanel: true,
    showRightPanel: true,
    autoSaveWorkspace: true,
    rightPanelMode: "wire",
    activeTool: "wire",
    wireOperation: "line",
    workspaceLeftWidth: 220,
    workspaceWidth: 320,
    lastInteractionFrames: null,
    road: createRoadToolState(),
    ground: createGroundToolState(),
    roadside: createRoadsideState(),
    houses: createHousesState(),
    services: { lines: [], parts: [], poles: [], without: [] },
    stays: [],
    kerbSlopes: []
  };
}

export class ViewerStore {
  readonly value: Readable<ViewerSnapshot>;
  private readonly writable = writable<ViewerSnapshot>(createViewerSnapshot());

  constructor() {
    this.value = { subscribe: this.writable.subscribe };
  }

  replace(snapshot: ViewerSnapshot): void {
    this.writable.set(snapshot);
  }

  setError(error: string): void {
    this.writable.update((current) => ({ ...current, error }));
  }

  setCommitFailure(
    result: OperationResult,
    operation: string,
    attemptedPosition: WorldPoint | null = null
  ): void {
    const category = result.failureCategory ?? CommitFailureCategory.InternalError;
    this.writable.update((current) => ({
      ...current,
      error: "",
      lastCommitFailure: {
        category,
        reasonCode: result.reasonCode || "internal_error",
        message: result.error || "The operation could not be completed",
        operation,
        attemptedPosition
      }
    }));
  }

  update(change: (current: ViewerSnapshot) => ViewerSnapshot): void {
    this.writable.update(change);
  }
}

import {
  roadSectionParts,
  roadSectionPartsLabel,
  type RoadClass
} from "./road_templates";
import type { AreaChoice, RoadAreaData } from "./road_areas";
import type { RoadPierData } from "./road_piers";
import { roadStructure, type RoadCarrier, type RoadStructureInput } from "./road_structures";

export type RoadToolMode = "line" | "bezier";
export type RoadToolPhase = "start" | "end";
export type RoadOperation = "draw" | "edit" | "delete" | "add-lane" | "fence" | "opening" | "sign" | "junction" | "streets" | "area";

export type JunctionPriority = "auto" | "one_road_passes" | "all_stop";
export type CornerCut = "auto" | "none" | "cut";
export type JunctionChoice =
  | { of: "junction"; priority: JunctionPriority }
  | { of: "corner"; cut: CornerCut };

export interface RoadPoint {
  x: number;
  y: number;
}

export interface RoadSpanInput {
  kind: RoadToolMode;
  startX: number;
  startY: number;
  endX: number;
  endY: number;
  handleAX: number;
  handleAY: number;
  handleBX: number;
  handleBY: number;
}

export interface RoadSegmentInput extends RoadSpanInput {
  spans?: RoadSpanInput[];
  startNodeId: number;
  startSegmentId: number;
  startSegmentDistanceM: number;
  startElevationM?: number;
  endElevationM?: number;
  /** The end sits on the ground wherever the ground has been decided. */
  startFollowsGround?: boolean;
  endFollowsGround?: boolean;
  endNodeId?: number;
  endSegmentId?: number;
  endSegmentDistanceM?: number;
  extensionCorridorId?: number;
  connectToFirstNode: boolean;
  roadLayoutTemplateId?: number;
  junctionCornerRadiusM?: number;
  /** What carries the road, null on the ground. */
  structure?: RoadStructureInput | null;
}

/** The core hands them over as they are drawn. */
export type MeshNumbers = Float32Array | Float64Array;

/** What use and repairs leave on one road. `marks` holds length, width, kind and share, strength. */
export interface RoadWearData {
  ownerSegmentId: number;
  vertices: MeshNumbers;
  indices: Uint32Array;
  uv0: MeshNumbers;
  marks: MeshNumbers;
}

export interface RoadMeshData {
  ownerSegmentId: number;
  material: string;
  uvMapping: "world" | "along_profile";
  vertices: MeshNumbers;
  indices: Uint32Array;
  normals: MeshNumbers;
  uv0: MeshNumbers;
  /** Eight numbers a vertex, as `LaidLength` in the core has them. */
  laid?: MeshNumbers;
  /** Of paint: how far each vertex is from the middle of a lane, negative where no wheels run. */
  besideM?: MeshNumbers;
  materialGroups: Array<{
    material: string;
    indexStart: number;
    indexCount: number;
  }>;
}

/** Where a raised road leaves less room above another than it should. */
export interface RoadLowPlaceData {
  position: [number, number, number];
  clearM: number;
  wantedM: number;
}

/** Lines that something stands on: the meshes that show them whole, and those to draw instead. */
export interface BrokenLines {
  whole: readonly RoadMeshData[];
  broken: readonly RoadMeshData[];
}

export interface RoadSceneData {
  segmentCount: number;
  roadLayoutTemplateCount: number;
  transitionCount: number;
  markingCount: number;
  connectionGateCount: number;
  junctionCount: number;
  corridorCount: number;
  nodes: RoadNodeData[];
  centerlineSegments: RoadCenterlineSegmentData[];
  lanePaths: RoadLanePathData[];
  corridors: RoadCorridorData[];
  roadLayoutTemplates: RoadLayoutTemplateData[];
  editableSegments: RoadEditableSegmentData[];
  conditions: Array<RoadCondition & { segmentId: number }>;
  surfaceMeshes: RoadMeshData[];
  markingMeshes: RoadMeshData[];
  wearMeshes: RoadWearData[];
  piers: RoadPierData[];
  lowPlaces: RoadLowPlaceData[];
  areas: RoadAreaData[];
  approaches: RoadApproachLayoutData[];
  junctions: RoadJunctionData[];
}

export interface RoadLanePathData {
  segmentId: number;
  laneId: number;
  direction: 0 | 1;
  startRoadLayoutTemplateId: number;
  endRoadLayoutTemplateId: number;
  startSegmentDistanceM: number;
  endSegmentDistanceM: number;
  nodeAId: number;
  nodeBId: number;
  points: number[];
}

export interface RoadCorridorData {
  id: number;
  roadLayoutTemplateId: number;
  lengthM: number;
  segments: Array<{ segmentId: number; reversed: boolean; lengthM: number }>;
}

export interface RoadJunctionMarkingBoundaryData {
  boundaryId: number;
  role: number;
}

export interface RoadJunctionGateData {
  nodeId: number;
  segmentId: number;
  endpointRole: 0 | 1;
  markingBoundaries: RoadJunctionMarkingBoundaryData[];
}

export interface RoadJunctionMarkingOverrideData {
  overrideId: number;
  action: number;
  sourceSegmentId: number;
  sourceBoundaryId: number;
  sourceRole: number;
  hasTarget: boolean;
  targetSegmentId?: number;
  targetBoundaryId?: number;
  targetRole?: number;
}

export interface RoadJunctionData {
  nodeId: number;
  gates: RoadJunctionGateData[];
  markingOverrides: RoadJunctionMarkingOverrideData[];
}

export interface RoadApproachLayoutData {
  nodeId: number;
  segmentId: number;
  endpointRole: 0 | 1;
  kind: number;
  autoSetbackM: number;
  resolvedSetbackM: number;
  manualSetback: boolean;
  manualSetbackM: number;
  autoLateralShiftM: number;
  resolvedLateralShiftM: number;
  manualLateralShift: boolean;
  manualLateralShiftM: number;
}

export interface RoadNodeData {
  id: number;
  x: number;
  y: number;
  z: number;
  extensionCorridorId?: number;
}

export interface RoadCenterlineSegmentData {
  id: number;
  startX: number;
  startY: number;
  startZ: number;
  endX: number;
  endY: number;
  endZ: number;
  startSegmentDistanceM: number;
  endSegmentDistanceM: number;
  pickHalfWidthM: number;
}

export interface RoadLayoutTemplateData {
  id: number;
  alignmentOffsetFromLeftM: number;
  roadClass: RoadClass;
  strips: Array<{
    id: number;
    function: "sidewalk" | "shoulder" | "carriageway" | "median";
    widthM: number;
  }>;
  sidewalkWidthM: number;
  laneWidthM: number;
  medianWidthM: number;
  laneCount: number;
  hasCenterLine: boolean;
  hasOuterLines: boolean;
  lanes: Array<{ id: number; stripId: number; direction: 0 | 1 }>;
  boundaries: Array<{ id: number; role: number }>;
}

/** What a person settled about how a road looks; null for what follows from the place. */
export interface RoadCondition {
  laidYears: number | null;
  /** 0 is swept, 1 is left alone. */
  dirt: number | null;
}

export interface RoadEditableSegmentData {
  id: number;
  nodeAId: number;
  nodeBId: number;
  kind: RoadToolMode;
  points: RoadPoint[];
  carrier: RoadCarrier;
}

export interface RoadSnapInfo {
  kind: "road";
  nodeId: number;
  segmentId: number;
  segmentDistanceM: number;
  extensionCorridorId?: number;
  laneId?: number;
}

export interface RoadToolState {
  mode: RoadToolMode;
  operation: RoadOperation;
  phase: RoadToolPhase;
  draftStart: RoadPoint;
  draftEnd: RoadPoint;
  handleA: RoadPoint;
  handleB: RoadPoint;
  draftStartNodeId: number;
  draftStartSegmentId: number;
  draftStartSegmentDistanceM: number;
  draftStartElevationM: number;
  draftEndElevationM: number;
  draftStartFollowsGround: boolean;
  draftEndFollowsGround: boolean;
  draftExtensionCorridorId: number;
  connectToFirstNode: boolean;
  selectedRoadLayoutTemplateId: number;
  /** What the next road is carried by. */
  carrier: RoadCarrier;
  /** Labels for the sections this session registered, keyed by the ID Core assigned. */
  roadLayoutTemplateLabels: Record<number, string>;
  /** Product-preset defaults keyed by the Core section ID assigned at startup. */
  roadJunctionCornerRadiusDefaults: Record<number, number>;
  junctionCornerRadiusM: number;
  junctionChoice: JunctionChoice;
  areaChoice: AreaChoice;
  /** The area whose corners can be dragged, with the drag so far. */
  selectedArea: RoadAreaData | null;
  /** The ends of the first side of an area to fill or to pave, as far as clicked. */
  streetCorners: RoadPoint[];
  streetSeed: number;
  manualLineOffsetM: number;
  manualAreaWidthM: number;
  manualAreaLengthM: number;
  markingDraftSegmentId: number;
  markingDraftSegmentDistanceM: number;
  hoveredDeleteSegmentId: number;
  hoveredLaneSegmentId: number;
  hoveredLaneId: number;
  selectedLaneSegmentId: number;
  selectedLaneDirection: 0 | 1;
  laneEditStage: "select" | "transition-complete";
  laneChange: "add" | "end";
  laneSide: "left" | "right";
  laneWidthM: number;
  laneTransitionStartSegmentId: number;
  laneTransitionStartT: number;
  laneTransitionCompleteSegmentId: number;
  laneTransitionCompleteT: number;
  laneCorridorId: number;
  selectedEditSegmentId: number;
  selectedEditNodeAId: number;
  selectedEditNodeBId: number;
  activeEditPointIndex: number;
  editKind: RoadToolMode;
  editPoints: RoadPoint[];
  scene: RoadSceneData;
  previewMeshes: RoadMeshData[];
  previewState: "none" | "guide" | "valid" | "invalid";
  previewRequest: RoadSegmentInput | null;
  previewIssue: string;
  lastError: string;
}

/** A section the catalogue can describe reads as its parts, wherever it came from. */
export function roadSectionName(road: RoadToolState, id: number): string {
  const template = road.scene.roadLayoutTemplates.find((item) => item.id === id);
  const parts = template === undefined ? null : roadSectionParts(template);
  if (parts !== null) return roadSectionPartsLabel(parts);
  return road.roadLayoutTemplateLabels[id] ?? `Section ${id}`;
}

export function createRoadToolState(): RoadToolState {
  return {
    mode: "line",
    operation: "draw",
    phase: "start",
    draftStart: { x: 0, y: 0 },
    draftEnd: { x: 0, y: 0 },
    handleA: { x: 0, y: 0 },
    handleB: { x: 0, y: 0 },
    draftStartNodeId: 0,
    draftStartSegmentId: 0,
    draftStartSegmentDistanceM: 0,
    draftStartElevationM: 0,
    draftEndElevationM: 0,
    draftStartFollowsGround: true,
    draftEndFollowsGround: true,
    draftExtensionCorridorId: 0,
    connectToFirstNode: false,
    selectedRoadLayoutTemplateId: 0,
    carrier: "ground",
    roadLayoutTemplateLabels: {},
    roadJunctionCornerRadiusDefaults: {},
    junctionCornerRadiusM: 4,
    junctionChoice: { of: "junction", priority: "one_road_passes" },
    areaChoice: "area",
    selectedArea: null,
    streetCorners: [],
    streetSeed: 1,
    manualLineOffsetM: 0,
    manualAreaWidthM: 4,
    manualAreaLengthM: 6,
    markingDraftSegmentId: 0,
    markingDraftSegmentDistanceM: 0,
    hoveredDeleteSegmentId: 0,
    hoveredLaneSegmentId: 0,
    hoveredLaneId: 0,
    selectedLaneSegmentId: 0,
    selectedLaneDirection: 0,
    laneEditStage: "select",
    laneChange: "add",
    laneSide: "left",
    laneWidthM: 3,
    laneTransitionStartSegmentId: 0,
    laneTransitionStartT: 0,
    laneTransitionCompleteSegmentId: 0,
    laneTransitionCompleteT: 0,
    laneCorridorId: 0,
    selectedEditSegmentId: 0,
    selectedEditNodeAId: 0,
    selectedEditNodeBId: 0,
    activeEditPointIndex: -1,
    editKind: "line",
    editPoints: [],
    scene: emptyRoadScene(),
    previewMeshes: [],
    previewState: "none",
    previewRequest: null,
    previewIssue: "",
    lastError: ""
  };
}

export function roadSpanInput(state: RoadToolState): RoadSpanInput {
  return {
    kind: state.mode,
    startX: state.draftStart.x,
    startY: state.draftStart.y,
    endX: state.draftEnd.x,
    endY: state.draftEnd.y,
    handleAX: state.handleA.x,
    handleAY: state.handleA.y,
    handleBX: state.handleB.x,
    handleBY: state.handleB.y
  };
}

export function roadSegmentInput(
  state: RoadToolState,
  endSnap?: RoadSnapInfo
): RoadSegmentInput {
  const first = roadSpanInput(state);
  return {
    ...first,
    spans: [first],
    startNodeId: state.draftStartNodeId,
    startSegmentId: state.draftStartSegmentId,
    startSegmentDistanceM: state.draftStartSegmentDistanceM,
    startElevationM: state.draftStartElevationM,
    endElevationM: state.draftEndElevationM,
    startFollowsGround: state.draftStartFollowsGround,
    endFollowsGround: state.draftEndFollowsGround,
    endNodeId: endSnap?.nodeId ?? 0,
    endSegmentId: endSnap?.segmentId ?? 0,
    endSegmentDistanceM: endSnap?.segmentDistanceM ?? 0,
    extensionCorridorId: state.draftExtensionCorridorId,
    connectToFirstNode: state.connectToFirstNode,
    roadLayoutTemplateId: state.selectedRoadLayoutTemplateId,
    junctionCornerRadiusM: state.junctionCornerRadiusM,
    structure: roadStructure(state.carrier)
  };
}

export function withRoadEnd(state: RoadToolState, end: RoadPoint): RoadToolState {
  const dx = end.x - state.draftStart.x;
  const dy = end.y - state.draftStart.y;
  return {
    ...state,
    draftEnd: end,
    handleA: { x: state.draftStart.x + dx / 3, y: state.draftStart.y + dy / 3 },
    handleB: { x: state.draftStart.x + dx * 2 / 3, y: state.draftStart.y + dy * 2 / 3 },
    previewIssue: "",
    lastError: ""
  };
}

// The curve tangent at a shared point is decided by core, which sees the points
// on both sides of it. The viewer only reports where the interval ends.
export function withRoadCurveEnd(state: RoadToolState, end: RoadPoint): RoadToolState {
  return withRoadEnd(state, end);
}

export function emptyRoadScene(): RoadSceneData {
  return {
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
    areas: [],
    approaches: [],
    junctions: []
  };
}

const ROADSIDE_REACH_M = 3;

/** Which side of a line its road lies on: 1 left, -1 right, 0 where no road runs beside it. */
export function sideOfRoad(
  line: ReadonlyArray<readonly [number, number, number]>,
  centerline: ReadonlyArray<RoadCenterlineSegmentData>
): -1 | 0 | 1 {
  let left = 0;
  for (let index = 1; index < line.length; index += 1) {
    const [ax, ay] = line[index - 1];
    const dx = line[index][0] - ax;
    const dy = line[index][1] - ay;
    const steps = Math.max(2, Math.ceil(Math.hypot(dx, dy) / 2));
    for (let step = 0; step <= steps; step += 1) {
      const x = ax + (dx * step) / steps;
      const y = ay + (dy * step) / steps;
      let nearest = Infinity;
      let side = 0;
      for (const segment of centerline) {
        const sx = segment.endX - segment.startX;
        const sy = segment.endY - segment.startY;
        const along = Math.max(0, Math.min(1,
          ((x - segment.startX) * sx + (y - segment.startY) * sy) / Math.max(1e-12, sx * sx + sy * sy)));
        const toX = segment.startX + sx * along - x;
        const toY = segment.startY + sy * along - y;
        const distance = Math.hypot(toX, toY);
        if (distance > segment.pickHalfWidthM + ROADSIDE_REACH_M || distance >= nearest) continue;
        nearest = distance;
        side = Math.sign(dx * toY - dy * toX);
      }
      left += side;
    }
  }
  return left > 0 ? 1 : left < 0 ? -1 : 0;
}

type GuidePoint = [x: number, y: number, z: number];

export function roadGuidePoints(request: RoadSegmentInput, sampleCount = 32): GuidePoint[] {
  const points: GuidePoint[] = [];
  const spans = request.spans?.length ? request.spans : [request];
  const startZ = request.startElevationM ?? 0;
  const endZ = request.endElevationM ?? startZ;
  for (const [spanIndex, span] of spans.entries()) {
    const count = span.kind === "line" ? 1 : sampleCount;
    for (let index = spanIndex === 0 ? 0 : 1; index <= count; index += 1) {
      const t = count === 0 ? 0 : index / count;
      const inverse = 1 - t;
      points.push([
        inverse ** 3 * span.startX + 3 * inverse ** 2 * t * span.handleAX +
          3 * inverse * t ** 2 * span.handleBX + t ** 3 * span.endX,
        inverse ** 3 * span.startY + 3 * inverse ** 2 * t * span.handleAY +
          3 * inverse * t ** 2 * span.handleBY + t ** 3 * span.endY,
        startZ + (endZ - startZ) * t
      ]);
    }
  }
  return points;
}

/** The left and the right edge of a road that is being drawn. */
export function roadGuideEdges(request: RoadSegmentInput, halfWidthM: number): [GuidePoint[], GuidePoint[]] {
  const middle = roadGuidePoints(request);
  const beside = (side: number): GuidePoint[] => middle.map(([x, y, z], index) => {
    const [ax, ay] = middle[Math.max(0, index - 1)];
    const [bx, by] = middle[Math.min(middle.length - 1, index + 1)];
    const away = (side * halfWidthM) / Math.max(1e-6, Math.hypot(bx - ax, by - ay));
    return [x - (by - ay) * away, y + (bx - ax) * away, z];
  });
  return [beside(1), beside(-1)];
}

export function roadGuideHalfWidth(
  roadLayoutTemplates: RoadLayoutTemplateData[],
  roadLayoutTemplateId: number | undefined
): number {
  const section = roadLayoutTemplates.find((item) => item.id === roadLayoutTemplateId);
  const width = section?.strips.reduce((sum, strip) => sum + strip.widthM, 0) ?? 0;
  return Math.max(0.5, width * 0.5);
}

export function conditionOf({ conditions }: RoadSceneData, segmentId: number): RoadCondition {
  return conditions.find((item) => item.segmentId === segmentId) ?? { laidYears: null, dirt: null };
}

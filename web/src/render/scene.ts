import * as THREE from "three";
import { makeSampledTubeGeometry, writeSampledTubeBuffers, WIRE_RADIAL_SEGMENTS } from "./sampledTube";
export { makeSampledTubeGeometry, WIRE_RADIAL_SEGMENTS } from "./sampledTube";
import type {
  PathPickInfo,
  PoleInfo,
  SceneContentSyncStats,
  SupportNodeInfo,
  VisualModelInstanceInfo
} from "../model";
import type { ViewerSnapshot, ViewerStore, VisualPart } from "../store/viewer";
import type { WorldPoint } from "../store/viewer";
import { GROUND_TILE_CELLS, GROUND_TILE_M, type GroundTileData } from "../ground";
import type { RoadSnapInfo } from "../road";
import { areaHandles } from "../road_areas";
import type { FenceData, SignData } from "../roadside";
import { buildSigns, type SignModels } from "./roadSigns";
import type { RoadMeshData, RoadSegmentInput, RoadLayoutTemplateData, RoadWearData } from "../road";
import { pierFeet, pierMesh, type RoadPierData } from "../road_piers";
import roadAlbedoUrl from "../assets/road/materials/Asphalt025A_2K-JPG_Color.jpg";
import roadNormalUrl from "../assets/road/materials/Asphalt025A_2K-JPG_NormalGL.jpg";
import roadRoughnessUrl from "../assets/road/materials/Asphalt025A_2K-JPG_Roughness.jpg";
import roadSpecularUrl from "../assets/road/materials/Asphalt025A_2K-JPG_Specular.png";
import {
  type LoadedModelAsset,
  modelAssetCache
} from "./modelAssets";
import { materializeWirePattern } from "./wirePatternAssets";
import { Litter } from "./litter";
import { Daylight } from "./sky";
import { setViewScale, setWireRadius, THIN_LAYER, thinWire } from "./thinWire";
import { setAsphaltScan, weathered } from "./weathering";
import { colorFromRgba } from "./wireColor";

const POLE_TOP_DIAMETER_M = 0.190;
const POLE_TAPER_RATIO = 75;
export const POLE_RENDER_SIDES = 16;
const BACKBONE_DISPLAY_PLANE_Z = 0.0;
const HIDDEN_SUPPORT_DETAIL_MODEL_KEYS = new Set([
  "pole_transformer_20kva_proxy",
  "transformer_intermediate_insulator_proxy",
  "transformer_support_bracket_proxy",
  "pc6_cutout_proxy",
  "tma13_cutout_mount_proxy",
  "arrester_gl_b6g_proxy",
  "hv_triplex_termination_60_proxy",
  "aerial_optical_closure_rca3ao_proxy"
]);

interface ModelBatch {
  meshes: THREE.InstancedMesh[];
  capacity: number;
  meshSources: ModelMeshSource[];
  slots: Map<string, number>;
  free: number[];
  used: number;
  drawn: Array<VisualModelInstanceInfo | null>;
}

interface ModelMeshSource {
  geometry: THREE.BufferGeometry;
  material: THREE.Material | THREE.Material[];
  localMatrix: THREE.Matrix4;
}

export interface GroundAccess {
  pick(origin: WorldPoint, toward: WorldPoint, aboveM: number): WorldPoint | null;
  heightAt(x: number, y: number): number | null;
  continueStroke(point: WorldPoint): void;
  endStroke(): void;
}

const GROUND_RING_POINTS = 64;
// Bare ground reaches this many tiles from the origin on every side.
const BARE_GROUND_TILES = 3;
// Nothing is cut out of bare ground, so it lies below the lowest part of a
// gutter that is drawn on it.
const BARE_GROUND_Z = -0.05;
// Past where haze has hidden the ground.
const HORIZON_M = 1900;

const BACKBONE_NODE_SNAP_PX = 24;
const BACKBONE_ENDPOINT_SNAP_PX = 40;
const BACKBONE_EDGE_SNAP_PX = 16;

export function makeBackbonePick(point: WorldPoint, hitKind: number, hitId: string): PathPickInfo {
  return {
    hitKind,
    hitId,
    hitX: point[0],
    hitY: point[1],
    hitZ: point[2],
    hasSegmentEndpoints: false,
    segmentNodeAId: "0",
    segmentNodeBId: "0",
    segmentEndpointAX: 0,
    segmentEndpointAY: 0,
    segmentEndpointAZ: 0,
    segmentEndpointBX: 0,
    segmentEndpointBY: 0,
    segmentEndpointBZ: 0
  };
}

export function backboneNodeHitId(node: SupportNodeInfo): string {
  return node.id;
}

interface PickTargets {
  nodes: SupportNodeInfo[];
  poles: PoleInfo[];
  nodeById: Map<string, SupportNodeInfo>;
  axisByPoleId: Map<string, [THREE.Vector3, THREE.Vector3]>;
}

const poleAxes = new WeakMap<PoleInfo, [THREE.Vector3, THREE.Vector3]>();

export function poleAxisEndpoints(pole: PoleInfo): [THREE.Vector3, THREE.Vector3] {
  const root = new THREE.Object3D();
  setPoleRotation(root, pole.rotationX, pole.rotationY, pole.rotationZ);
  const base = new THREE.Vector3(pole.positionX, pole.positionY, pole.positionZ);
  const top = new THREE.Vector3(0, 0, pole.height * pole.scaleZ).applyEuler(root.rotation).add(base);
  return [base, top];
}

export function distanceToScreenSegmentPx(point: THREE.Vector2, a: THREE.Vector2, b: THREE.Vector2): number {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const length2 = dx * dx + dy * dy;
  const t = length2 > 0
    ? THREE.MathUtils.clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / length2, 0, 1)
    : 0;
  return point.distanceTo(new THREE.Vector2(a.x + dx * t, a.y + dy * t));
}

export function setPoleRotation(
  object: THREE.Object3D,
  rotationXDeg: number,
  rotationYDeg: number,
  rotationZDeg: number
): void {
  // Core applies X, then Y, then Z to the local vector. Three.js expresses
  // that same composition with a ZYX Euler order.
  object.rotation.set(
    THREE.MathUtils.degToRad(rotationXDeg),
    THREE.MathUtils.degToRad(rotationYDeg),
    THREE.MathUtils.degToRad(rotationZDeg),
    "ZYX"
  );
}

export class SampledWireCurve extends THREE.Curve<THREE.Vector3> {
  private readonly lengths: number[] = [0];
  private readonly totalLength: number;

  constructor(private readonly points: THREE.Vector3[]) {
    super();
    for (let index = 1; index < points.length; index += 1) {
      this.lengths[index] = this.lengths[index - 1] + points[index].distanceTo(points[index - 1]);
    }
    this.totalLength = this.lengths[this.lengths.length - 1] ?? 0;
  }

  override getPoint(t: number, target = new THREE.Vector3()): THREE.Vector3 {
    if (this.points.length === 0) return target.set(0, 0, 0);
    if (this.points.length === 1 || this.totalLength <= 0) return target.copy(this.points[0]);

    const distance = THREE.MathUtils.clamp(t, 0, 1) * this.totalLength;
    let low = 1;
    let high = this.lengths.length - 1;
    while (low < high) {
      const middle = Math.floor((low + high) / 2);
      if (this.lengths[middle] < distance) {
        low = middle + 1;
      } else {
        high = middle;
      }
    }
    const index = low;

    const start = this.points[index - 1];
    const end = this.points[index];
    const segmentLength = this.lengths[index] - this.lengths[index - 1];
    const segmentT = segmentLength > 0
      ? (distance - this.lengths[index - 1]) / segmentLength
      : 0;
    return target.copy(start).lerp(end, segmentT);
  }
}

/** Rectangles that cover everything but the tiles, as x0, y0, x1, y1. */
export function bareGroundPatches(
  tiles: ReadonlyArray<{ column: number; row: number }>,
  reachM: number
): Array<[number, number, number, number]> {
  const rows = new Map<number, number[]>();
  for (const tile of tiles) {
    const row = rows.get(tile.row);
    if (row === undefined) rows.set(tile.row, [tile.column]);
    else row.push(tile.column);
  }
  const patches: Array<[number, number, number, number]> = [];
  let from = -reachM;
  for (const [row, columns] of [...rows].sort(([a], [b]) => a - b)) {
    const y0 = row * GROUND_TILE_M;
    const y1 = y0 + GROUND_TILE_M;
    if (y0 > from) patches.push([-reachM, from, reachM, y0]);
    let x = -reachM;
    for (const column of columns.sort((a, b) => a - b)) {
      if (column * GROUND_TILE_M > x) patches.push([x, y0, column * GROUND_TILE_M, y1]);
      x = (column + 1) * GROUND_TILE_M;
    }
    if (reachM > x) patches.push([x, y0, reachM, y1]);
    from = y1;
  }
  if (reachM > from) patches.push([-reachM, from, reachM, reachM]);
  return patches;
}

export function makeGroundGridGeometry(tile: GroundTileData): THREE.BufferGeometry {
  const points = new Float32Array(tile.grid.length);
  for (let index = 0; index < points.length; index += 1) {
    points[index] = tile.grid[index] + (index % 3 === 2 ? 0.02 : 0);
  }
  return new THREE.BufferGeometry()
    .setAttribute("position", new THREE.BufferAttribute(points, 3));
}

export function makeRoadMeshGeometry(data: {
  vertices: Float64Array;
  indices: Uint32Array;
  normals?: Float64Array;
  uv0?: Float64Array;
  materialGroups?: Array<{ material: string; indexStart: number; indexCount: number }>;
}): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  const positions = new Float32Array(data.vertices);
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(data.indices), 1));
  const vertexCount = Math.floor(data.vertices.length / 3);
  if (data.normals !== undefined && data.normals.length === vertexCount * 3) {
    geometry.setAttribute("normal", new THREE.BufferAttribute(new Float32Array(data.normals), 3));
  } else {
    geometry.computeVertexNormals();
  }
  if (data.uv0 !== undefined && data.uv0.length === vertexCount * 2) {
    geometry.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(data.uv0), 2));
    geometry.setAttribute("uv0", geometry.getAttribute("uv"));
  }
  if (data.materialGroups !== undefined && data.materialGroups.length > 0) {
    geometry.clearGroups();
    for (let index = 0; index < data.materialGroups.length; index += 1) {
      const group = data.materialGroups[index];
      geometry.addGroup(group.indexStart, group.indexCount, index);
    }
  }
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

function makeRoadWearGeometry(data: RoadWearData): THREE.BufferGeometry {
  const geometry = makeRoadMeshGeometry(data);
  geometry.setAttribute("mark", new THREE.BufferAttribute(new Float32Array(data.marks), 4));
  return geometry;
}

export function roadSurfaceColor(material: string): number {
  if (material === "sidewalk") return 0x8a8884;
  if (material === "curb") return 0xa9a8a3;
  if (material === "median") return 0x747b72;
  if (material === "concrete") return 0xa3a29a;
  if (material.startsWith("road_marking")) return 0xf4f3ee;
  return 0x3f4345;
}

export interface RoadMaterialTextureDefinition {
  albedoUrl: string;
  normalUrl: string;
  roughnessUrl: string;
  specularUrl: string;
}

interface RoadTextureSet {
  albedo: THREE.Texture;
  normal: THREE.Texture;
  roughness: THREE.Texture;
  specular: THREE.Texture;
}

export const defaultRoadMaterialTextureDefinition: RoadMaterialTextureDefinition = {
  albedoUrl: roadAlbedoUrl,
  normalUrl: roadNormalUrl,
  roughnessUrl: roadRoughnessUrl,
  specularUrl: roadSpecularUrl
};

const roadTextureSets = new Map<string, RoadTextureSet>();
// An image element is unpacked while it is sent to the GPU, which stops the view.
const roadImageLoader = new THREE.ImageBitmapLoader()
  .setOptions({ imageOrientation: "flipY", premultiplyAlpha: "none", colorSpaceConversion: "none" });

function roadTextureSeed(material: string): number {
  let seed = 2166136261;
  for (let index = 0; index < material.length; index += 1) {
    seed = Math.imul(seed ^ material.charCodeAt(index), 16777619);
  }
  return seed >>> 0;
}

function makeDataTexture(data: Uint8Array, colorSpace: THREE.ColorSpace = THREE.NoColorSpace): THREE.DataTexture {
  const texture = new THREE.DataTexture(data, 64, 64, THREE.RGBAFormat);
  configureRoadTexture(texture, colorSpace);
  texture.needsUpdate = true;
  return texture;
}

function configureRoadTexture(
  texture: THREE.Texture,
  colorSpace: THREE.ColorSpace = THREE.NoColorSpace
): THREE.Texture {
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.magFilter = THREE.LinearFilter;
  texture.minFilter = THREE.LinearMipmapLinearFilter;
  texture.anisotropy = 8;
  texture.generateMipmaps = true;
  texture.colorSpace = colorSpace;
  return texture;
}

function loadRoadTexture(
  url: string,
  colorSpace: THREE.ColorSpace,
  fallback: THREE.Texture
): THREE.Texture {
  if (url.length === 0) return fallback;
  if (typeof document === "undefined") {
    const texture = configureRoadTexture(new THREE.Texture(), colorSpace);
    texture.userData.sourceUrl = url;
    return texture;
  }
  const texture = configureRoadTexture(new THREE.Texture(), colorSpace);
  texture.flipY = false;
  roadImageLoader.load(url, (image) => {
    texture.image = image;
    texture.needsUpdate = true;
  });
  texture.userData.sourceUrl = url;
  return texture;
}

function makeFallbackRoadTextureSet(material: string): RoadTextureSet {
  const color = new THREE.Color(roadSurfaceColor(material));
  const albedo = new Uint8Array(64 * 64 * 4);
  const normal = new Uint8Array(64 * 64 * 4);
  const roughness = new Uint8Array(64 * 64 * 4);
  const specular = new Uint8Array(64 * 64 * 4);
  const seed = roadTextureSeed(material);
  const rough = material === "asphalt" ? 230 : material.startsWith("road_marking") ? 190 : 215;
  const spec = material.startsWith("road_marking") ? 80 : material === "asphalt" ? 18 : 35;
  for (let y = 0; y < 64; y += 1) {
    for (let x = 0; x < 64; x += 1) {
      const offset = (y * 64 + x) * 4;
      const seam = x % 16 === 0 || y % 16 === 0;
      const grain = (((x * 73856093) ^ (y * 19349663) ^ seed) & 15) - 7;
      const shade = seam ? 1.16 : 0.92 + (((x >> 3) + (y >> 3)) % 2) * 0.08;
      albedo[offset] = Math.max(0, Math.min(255, Math.round(color.r * 255 * shade + grain)));
      albedo[offset + 1] = Math.max(0, Math.min(255, Math.round(color.g * 255 * shade + grain)));
      albedo[offset + 2] = Math.max(0, Math.min(255, Math.round(color.b * 255 * shade + grain)));
      albedo[offset + 3] = 255;

      normal[offset] = 128 + (grain > 0 ? 2 : -2);
      normal[offset + 1] = 128 + (seam ? 3 : 0);
      normal[offset + 2] = 255;
      normal[offset + 3] = 255;

      roughness[offset] = roughness[offset + 1] = roughness[offset + 2] =
        Math.max(0, Math.min(255, rough - (seam ? 18 : 0) + grain));
      roughness[offset + 3] = 255;

      specular[offset] = specular[offset + 1] = specular[offset + 2] =
        Math.max(0, Math.min(255, spec + (seam ? 24 : 0) - grain));
      specular[offset + 3] = 255;
    }
  }
  return {
    albedo: makeDataTexture(albedo, THREE.SRGBColorSpace),
    normal: makeDataTexture(normal),
    roughness: makeDataTexture(roughness),
    specular: makeDataTexture(specular)
  };
}

function makeRoadTextureSet(material: string): RoadTextureSet {
  const cached = roadTextureSets.get(material);
  if (cached !== undefined) return cached;
  const fallback = makeFallbackRoadTextureSet(material);
  const definition = defaultRoadMaterialTextureDefinition;
  const set = {
    albedo: loadRoadTexture(definition.albedoUrl, THREE.SRGBColorSpace, fallback.albedo),
    normal: loadRoadTexture(definition.normalUrl, THREE.NoColorSpace, fallback.normal),
    roughness: loadRoadTexture(definition.roughnessUrl, THREE.NoColorSpace, fallback.roughness),
    specular: loadRoadTexture(definition.specularUrl, THREE.NoColorSpace, fallback.specular)
  };
  roadTextureSets.set(material, set);
  setAsphaltScan(set.albedo);
  return set;
}

function usesRoadSurfaceTexture(material: string): boolean {
  return material === "asphalt";
}

export function makeRoadSurfaceMaterial(material: string): THREE.MeshPhysicalMaterial {
  if (!usesRoadSurfaceTexture(material)) {
    const marking = material.startsWith("road_marking");
    return weathered(new THREE.MeshPhysicalMaterial({
      color: roadSurfaceColor(material),
      roughness: marking ? 0.72 : 0.88,
      metalness: 0,
      specularIntensity: marking ? 0.28 : 0.3
    }), marking ? "marking" : material === "curb" ? "precast" : material === "concrete" ? "concrete" : "paving");
  }
  const textures = makeRoadTextureSet(material);
  return weathered(new THREE.MeshPhysicalMaterial({
    map: textures.albedo,
    normalMap: textures.normal,
    normalScale: new THREE.Vector2(0.6, 0.6),
    roughnessMap: textures.roughness,
    roughness: 0.9,
    metalness: 0,
    specularIntensity: 1,
    specularIntensityMap: textures.specular
  }), "asphalt");
}

function makeRoadWearMaterial(): THREE.MeshStandardMaterial {
  return weathered(new THREE.MeshStandardMaterial({
    roughness: 0.9,
    transparent: true,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -1
  }), "wear");
}

export function roadGuideHalfWidth(
  roadLayoutTemplates: RoadLayoutTemplateData[],
  roadLayoutTemplateId: number | undefined
): number {
  const section = roadLayoutTemplates.find((item) => item.id === roadLayoutTemplateId);
  const width = section?.strips.reduce((sum, strip) => sum + strip.widthM, 0) ?? 0;
  return Math.max(0.5, width * 0.5);
}

export function roadGuidePoints(request: RoadSegmentInput, sampleCount = 32): THREE.Vector3[] {
  const points: THREE.Vector3[] = [];
  const spans = request.spans?.length ? request.spans : [request];
  const startZ = request.startElevationM ?? 0;
  const endZ = request.endElevationM ?? startZ;
  for (const [spanIndex, span] of spans.entries()) {
    const count = span.kind === "line" ? 1 : sampleCount;
    for (let index = spanIndex === 0 ? 0 : 1; index <= count; index += 1) {
      const t = count === 0 ? 0 : index / count;
      const inverse = 1 - t;
      points.push(new THREE.Vector3(
        inverse ** 3 * span.startX + 3 * inverse ** 2 * t * span.handleAX +
          3 * inverse * t ** 2 * span.handleBX + t ** 3 * span.endX,
        inverse ** 3 * span.startY + 3 * inverse ** 2 * t * span.handleAY +
          3 * inverse * t ** 2 * span.handleBY + t ** 3 * span.endY,
        startZ + (endZ - startZ) * t
      ));
    }
  }
  return points;
}

export class WireScene {
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(48, 1, 0.05, 2000);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: false });
  private readonly cameraTarget = new THREE.Vector3(16, 0, 5);
  private readonly content = new THREE.Group();
  private readonly backbone = new THREE.Group();
  private readonly guide = new THREE.Group();
  private readonly snapPreview = new THREE.Group();
  private readonly road = new THREE.Group();
  private readonly roadWear = new THREE.Group();
  private readonly stock: THREE.Group;
  private readonly roadPreview = new THREE.Group();
  private readonly roadEditHandles = new THREE.Group();
  private readonly snapPreviewRing = new THREE.Mesh(
    new THREE.TorusGeometry(0.28, 0.018, 8, 32),
    new THREE.MeshBasicMaterial({
      color: 0xffb13b,
      depthTest: false,
      depthWrite: false
    })
  );
  private readonly groundGrid = new THREE.Group();
  private readonly ground = new THREE.Group();
  private readonly fences = new THREE.Group();
  private readonly fenceBlockMaterial = weathered(
    new THREE.MeshStandardMaterial({ color: 0xa5a49e, roughness: 0.95 }), "block");
  private readonly fenceMeshMaterial = weathered(new THREE.MeshStandardMaterial({
    color: 0xa9aeab, roughness: 0.5, metalness: 0.3, transparent: true, depthWrite: false
  }), "wire_mesh");
  private drawnFences: FenceData[] | null = null;
  private readonly signs = new THREE.Group();
  private drawnSigns: SignData[] = [];
  private fenceDrawn = new Map<FenceData, THREE.Mesh[]>();
  private readonly wallMaterial = weathered(
    new THREE.MeshStandardMaterial({ color: 0xa3a29a, roughness: 0.95 }), "concrete");
  private readonly groundMaterial = weathered(new THREE.MeshStandardMaterial({ roughness: 1 }), "grass");
  private readonly gridMaterial = new THREE.LineBasicMaterial({
    color: 0xdfe6d8, transparent: true, opacity: 0.09, depthWrite: false
  });
  private bareAround: string | null = null;
  private readonly bareGround = new THREE.Mesh(new THREE.BufferGeometry(), this.groundMaterial);
  private readonly groundRing = new THREE.LineLoop(
    new THREE.BufferGeometry().setAttribute(
      "position", new THREE.BufferAttribute(new Float32Array(GROUND_RING_POINTS * 3), 3)),
    new THREE.LineBasicMaterial({ color: 0xffb13b, depthTest: false })
  );
  private groundTiles: GroundTileData[] | null = null;
  private bareGrid: THREE.LineSegments | null = null;
  private groundDrawn = new Map<GroundTileData, { meshes: THREE.Mesh[]; grid: THREE.LineSegments }>();
  private readonly litter = new Litter();
  private readonly daylight: Daylight;
  private disposed = false;
  private readonly unsubscribe: () => void;
  private frame = 0;
  private resizeObserver: ResizeObserver | null = null;
  private detachInput: (() => void) | null = null;
  private snapshot: ViewerSnapshot | null = null;
  private lastFrameTime: number | null = null;
  private heldPickTargets: PickTargets | null = null;
  private readonly backboneLines = new Map<string, { line: THREE.Line; nodeA: SupportNodeInfo; nodeB: SupportNodeInfo }>();
  private readonly backboneMarkers = new Map<string, { marker: THREE.Mesh; node: SupportNodeInfo }>();
  private backboneLineMaterial: THREE.LineBasicMaterial | null = null;
  private backboneNodeMaterial: THREE.MeshBasicMaterial | null = null;
  private backboneNodeGeometry: THREE.SphereGeometry | null = null;
  private backboneNodes: ViewerSnapshot["supportNodes"] | null = null;
  private backboneEdges: ViewerSnapshot["backboneEdges"] | null = null;
  private guideSignature = "";
  private roadOverlaySignature = "";
  private contentRevision = -1;
  private poleSupportRender: boolean | null = null;
  private contentParts: ViewerSnapshot["parts"] | null = null;
  private contentModels: ViewerSnapshot["models"] | null = null;
  private contentPoles: ViewerSnapshot["poles"] | null = null;
  private contentSolidSupportRender: boolean | null = null;
  private roadSurfaceMeshes: ViewerSnapshot["road"]["scene"]["surfaceMeshes"] | null = null;
  private roadMarkingMeshes: ViewerSnapshot["road"]["scene"]["markingMeshes"] | null = null;
  private roadDrawn = new Map<RoadMeshData | RoadWearData, THREE.Mesh>();
  private roadPiers: RoadPierData[] | null = null;
  private piersDrawn = new Map<RoadPierData, { feet: string; mesh: THREE.Mesh }>();
  private cameraFov: number | null = null;
  private readonly partMeshes = new Map<string, {
    mesh: THREE.Mesh;
    drawn: VisualPart;
    materialKey: string;
  }>();
  private readonly modelObjects = new Map<string, {
    modelKey: string;
    version: string;
  }>();
  private readonly modelBatches = new Map<string, ModelBatch>();
  private readonly pendingModelKeys = new Set<string>();
  private readonly poleMeshes = new Map<string, {
    object: THREE.Object3D;
    version: string;
    drawn: PoleInfo | null;
    ownsResources: boolean;
  }>();
  private contentSyncStats: SceneContentSyncStats = {
    syncMs: 0,
    total: 0,
    reused: 0,
    rebuilt: 0,
    removed: 0,
    modelTotal: 0,
    modelReused: 0,
    modelUpdated: 0,
    modelRebuilt: 0,
    modelRemoved: 0
  };

  constructor(
    private readonly store: ViewerStore,
    private readonly onGroundClick: (point: WorldPoint, pick?: PathPickInfo | RoadSnapInfo) => void,
    private readonly onGroundPreview: (point: WorldPoint, pick?: PathPickInfo | RoadSnapInfo) => void,
    private readonly onGroundPreviewCancel: () => void,
    private readonly onContextAction: () => void,
    private readonly onFrame: (deltaMs: number) => void,
    private readonly onContentSync?: (stats: SceneContentSyncStats) => void,
    private readonly onRoadEditPreview?: (handleIndex: number, point: WorldPoint) => void,
    private readonly onRoadEditCommit?: () => void,
    private readonly groundAccess?: GroundAccess,
    private readonly signModels: SignModels = new Map()
  ) {
    this.scene.add(this.backbone);
    this.scene.add(this.content);
    this.scene.add(this.guide);
    this.scene.add(this.snapPreview);
    this.scene.add(this.road);
    this.road.add(this.roadWear);
    this.stock = this.makeStock();
    this.scene.add(this.litter.group);
    this.scene.add(this.roadPreview);
    this.scene.add(this.roadEditHandles);
    this.snapPreviewRing.renderOrder = 60;
    this.snapPreview.add(this.snapPreviewRing);
    this.snapPreview.visible = false;
    this.daylight = new Daylight(this.renderer, this.scene, this.camera);

    this.bareGround.position.z = BARE_GROUND_Z;
    this.bareGround.receiveShadow = true;
    this.scene.add(this.bareGround);
    this.scene.add(this.groundGrid);
    this.scene.add(this.ground);
    this.scene.add(this.fences);
    this.scene.add(this.signs);
    this.groundRing.renderOrder = 61;
    this.groundRing.frustumCulled = false;
    this.groundRing.visible = false;
    this.scene.add(this.groundRing);

    this.camera.up.set(0, 0, 1);
    this.camera.position.set(24, -30, 20);
    this.camera.lookAt(this.cameraTarget);
    this.unsubscribe = this.store.value.subscribe((snapshot) => this.applySnapshot(snapshot));
  }

  mount(host: HTMLElement): void {
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.domElement.tabIndex = 0;
    host.appendChild(this.renderer.domElement);
    const activePointers = new Map<number, { x: number; y: number }>();
    let pointerDown: {
      x: number;
      y: number;
      startX: number;
      startY: number;
      button: number;
      mode: "orbit" | "pan" | "dolly";
      moved: boolean;
      orbitAnchor: THREE.Vector3 | null;
    } | null = null;
    let pinch: {
      distance: number;
      centerX: number;
      centerY: number;
    } | null = null;
    let roadHandleDrag: number | null = null;
    let groundStroke = false;
    const canvas = this.renderer.domElement;
    canvas.style.touchAction = "none";
    const currentPinch = () => {
      const pointers = [...activePointers.values()];
      if (pointers.length < 2) return null;
      const [a, b] = pointers;
      return {
        distance: Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)),
        centerX: (a.x + b.x) / 2,
        centerY: (a.y + b.y) / 2
      };
    };
    const onPointerDown = (event: PointerEvent) => {
      if (event.button !== 0 && event.button !== 1) return;
      this.renderer.domElement.focus();
      this.clearSnapPreview();
      if (event.pointerType === "mouse" && event.button === 0) {
        const handleIndex = this.pickRoadEditHandle(event.clientX, event.clientY);
        if (handleIndex !== null) {
          roadHandleDrag = handleIndex;
          event.preventDefault();
          this.renderer.domElement.setPointerCapture(event.pointerId);
          return;
        }
        this.addGroundPoint(event);
        if (this.snapshot?.activeTool === "ground" && !event.altKey) {
          groundStroke = true;
          this.renderer.domElement.setPointerCapture(event.pointerId);
        }
        return;
      }
      activePointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
      if (activePointers.size >= 2) {
        pinch = currentPinch();
        pointerDown = null;
        event.preventDefault();
        this.renderer.domElement.setPointerCapture(event.pointerId);
        return;
      }
      const mode = event.button === 1
        ? event.shiftKey ? "pan" : event.ctrlKey ? "dolly" : "orbit"
        : "orbit";
      pointerDown = {
        x: event.clientX,
        y: event.clientY,
        startX: event.clientX,
        startY: event.clientY,
        button: event.button,
        mode,
        moved: false,
        orbitAnchor: mode === "orbit" ? this.pointerWorldPoint(event.clientX, event.clientY) : null
      };
      event.preventDefault();
      this.renderer.domElement.setPointerCapture(event.pointerId);
    };
    const onPointerMove = (event: PointerEvent) => {
      if (roadHandleDrag !== null) {
        const point = this.groundPoint(event.clientX, event.clientY,
          this.roadEditAboveGround(roadHandleDrag));
        if (point !== null) this.onRoadEditPreview?.(roadHandleDrag, point);
        event.preventDefault();
        return;
      }
      if (groundStroke) {
        const point = this.groundPoint(event.clientX, event.clientY, 0);
        if (point !== null) this.groundAccess?.continueStroke(point);
        this.showGroundRing(point);
        event.preventDefault();
        return;
      }
      if (activePointers.has(event.pointerId)) {
        activePointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
      }
      if (activePointers.size >= 2) {
        const next = currentPinch();
        if (pinch !== null && next !== null) {
          this.dolly(-Math.log(next.distance / pinch.distance), this.pointerWorldPoint(next.centerX, next.centerY));
          this.pan(next.centerX - pinch.centerX, next.centerY - pinch.centerY);
        }
        pinch = next;
        event.preventDefault();
        return;
      }
      if (pointerDown === null) {
        if (event.pointerType === "mouse") {
          this.updateSnapPreview(event);
        }
        return;
      }
      this.clearSnapPreview();
      const dx = event.clientX - pointerDown.x;
      const dy = event.clientY - pointerDown.y;
      const totalDx = event.clientX - pointerDown.startX;
      const totalDy = event.clientY - pointerDown.startY;
      pointerDown.x = event.clientX;
      pointerDown.y = event.clientY;
      pointerDown.moved ||= Math.hypot(totalDx, totalDy) > 6;
      if (!pointerDown.moved) return;
      if (pointerDown.mode === "orbit") this.orbit(dx, dy, pointerDown.orbitAnchor);
      if (pointerDown.mode === "pan") this.pan(dx, dy);
      if (pointerDown.mode === "dolly") this.dolly(dy * 0.01, this.pointerWorldPoint(event.clientX, event.clientY));
      event.preventDefault();
    };
    const onPointerUp = (event: PointerEvent) => {
      if (roadHandleDrag !== null) {
        roadHandleDrag = null;
        this.onRoadEditCommit?.();
        return;
      }
      if (groundStroke) {
        groundStroke = false;
        this.groundAccess?.endStroke();
        return;
      }
      const finished = pointerDown;
      activePointers.delete(event.pointerId);
      pinch = activePointers.size >= 2 ? currentPinch() : null;
      if (finished !== null && event.button === 0 && !finished.moved) {
        this.addGroundPoint(event);
        if (this.snapshot?.activeTool === "ground") this.groundAccess?.endStroke();
      }
      pointerDown = null;
      roadHandleDrag = null;
    };
    const onPointerCancel = () => {
      activePointers.clear();
      pinch = null;
      pointerDown = null;
      if (groundStroke) {
        groundStroke = false;
        this.groundAccess?.endStroke();
      }
      this.clearSnapPreview();
      this.onGroundPreviewCancel();
    };
    const onContextMenu = (event: MouseEvent) => {
      event.preventDefault();
      this.onContextAction();
    };
    const onWheel = (event: WheelEvent) => {
      event.preventDefault();
      this.dolly(event.deltaY * 0.0012, this.pointerWorldPoint(event.clientX, event.clientY));
    };
    canvas.addEventListener("pointerdown", onPointerDown);
    canvas.addEventListener("pointermove", onPointerMove);
    canvas.addEventListener("pointerleave", onPointerCancel);
    canvas.addEventListener("pointerup", onPointerUp);
    canvas.addEventListener("pointercancel", onPointerCancel);
    canvas.addEventListener("contextmenu", onContextMenu);
    canvas.addEventListener("wheel", onWheel, { passive: false });
    this.detachInput = () => {
      canvas.removeEventListener("pointerdown", onPointerDown);
      canvas.removeEventListener("pointermove", onPointerMove);
      canvas.removeEventListener("pointerleave", onPointerCancel);
      canvas.removeEventListener("pointerup", onPointerUp);
      canvas.removeEventListener("pointercancel", onPointerCancel);
      canvas.removeEventListener("contextmenu", onContextMenu);
      canvas.removeEventListener("wheel", onWheel);
    };
    this.resizeObserver = new ResizeObserver(() => this.resize(host));
    this.resizeObserver.observe(host);
    this.resize(host);
    this.litter.update(this.camera.position);
    void this.startDrawing();
  }

  private async startDrawing(): Promise<void> {
    // The shader of what lies on the road takes several times as long as any other.
    this.road.remove(this.roadWear);
    const first = Promise.all([this.daylight.translate(this.scene), this.daylight.translatePasses()]);
    const rest = this.daylight.translate(this.stock);
    await first.catch(() => undefined);
    if (this.disposed) return;
    this.frame = requestAnimationFrame(this.animate);
    await rest.catch(() => undefined);
    if (!this.disposed) this.road.add(this.roadWear);
  }

  /** One of each thing a street can hold, so that drawing the first of its kind does not stop the view. */
  private makeStock(): THREE.Group {
    const stock = new THREE.Group();
    const shape = new THREE.PlaneGeometry();
    const flat = ["asphalt", "road_marking", "curb", "concrete", "paving"].map(makeRoadSurfaceMaterial);
    for (const material of [...flat, makeRoadWearMaterial(), this.fenceBlockMaterial, this.fenceMeshMaterial, this.wallMaterial, this.groundMaterial]) {
      stock.add(new THREE.Mesh(shape, material));
    }
    const fitted = new Set<THREE.Material>();
    for (const asset of modelAssetCache.loadedModels()) {
      for (const { material } of this.modelMeshSources(asset)) [material].flat().forEach((one) => fitted.add(one));
    }
    for (const material of fitted) stock.add(new THREE.InstancedMesh(shape, material, 1));
    return stock;
  }

  dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.frame);
    this.resizeObserver?.disconnect();
    this.detachInput?.();
    this.unsubscribe();
    for (const item of this.partMeshes.values()) this.disposeContentMesh(item.mesh);
    for (const batch of this.modelBatches.values()) this.disposeModelBatch(batch);
    for (const item of this.poleMeshes.values()) this.disposePoleObject(item);
    this.partMeshes.clear();
    this.modelObjects.clear();
    this.modelBatches.clear();
    this.poleMeshes.clear();
    this.backboneLines.clear();
    this.backboneMarkers.clear();
    this.disposeGroup(this.backbone);
    this.disposeGroup(this.guide);
    this.disposeGroup(this.snapPreview);
    this.disposeGroup(this.roadWear);
    this.disposeGroup(this.road);
    this.disposeGroup(this.roadPreview);
    this.disposeGroup(this.roadEditHandles);
    this.disposeGroup(this.ground);
    this.disposeGroup(this.fences);
    this.disposeGroup(this.signs);
    this.disposeGroup(this.groundGrid);
    this.bareGround.geometry.dispose();
    this.groundRing.geometry.dispose();
    this.litter.dispose();
    this.daylight.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }

  private resize(host: HTMLElement): void {
    const width = Math.max(1, host.clientWidth);
    const height = Math.max(1, host.clientHeight);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
    this.daylight.setSize(width, height);
    setViewScale(this.camera, height * this.renderer.getPixelRatio());
  }

  private addGroundPoint(event: PointerEvent): void {
    const backboneHit = this.snapshot?.activeTool === "wire"
      ? this.pickBackbonePoint(event.clientX, event.clientY)
      : null;
    if (backboneHit !== null) {
      this.onGroundClick(backboneHit.point, backboneHit.pick);
      return;
    }
    const roadHit = this.snapshot?.activeTool === "road" && !this.picksRoadside()
      ? this.pickRoadPoint(event.clientX, event.clientY)
      : null;
    if (roadHit !== null) {
      this.onGroundClick(roadHit.point, roadHit.snap);
      return;
    }
    const hit = this.picksRoadside() && !event.altKey
      ? this.roadsidePoint(event.clientX, event.clientY)
      : this.drawPoint(event.clientX, event.clientY);
    if (hit === null) return;
    if (event.altKey) {
      this.cameraTarget.set(...hit);
      this.camera.lookAt(this.cameraTarget);
      return;
    }
    this.onGroundClick(hit);
  }

  // From afar, depth cannot tell a gutter from the ground a few millimetres
  // below it unless the near plane moves out as well.
  private keepDepthFine(): void {
    const near = Math.max(0.05, this.camera.position.distanceTo(this.cameraTarget) * 0.01);
    if (Math.abs(near - this.camera.near) < this.camera.near * 0.1) return;
    this.camera.near = near;
    this.camera.updateProjectionMatrix();
  }

  private picksRoadside(): boolean {
    return this.snapshot?.activeTool === "road" &&
      ["fence", "opening", "sign", "junction"].includes(this.snapshot.road.operation);
  }

  // On what is drawn, because a road in a cut lies well below the ground the
  // draw point is read from.
  private roadsidePoint(clientX: number, clientY: number): WorldPoint | null {
    const ray = new THREE.Raycaster();
    ray.setFromCamera(this.pointerFromClient(clientX, clientY), this.camera);
    const hit = ray.intersectObjects([this.road, this.fences, this.signs, this.ground], true)[0];
    return hit === undefined ? this.drawPoint(clientX, clientY) : hit.point.toArray();
  }

  private drawPoint(clientX: number, clientY: number): WorldPoint | null {
    const aboveM = this.snapshot?.activeTool === "ground" ? 0 : this.snapshot?.drawPlaneZ ?? 0;
    return this.groundPoint(clientX, clientY, aboveM);
  }

  // Ground that has not been decided is drawn on as if it were level.
  private groundPoint(clientX: number, clientY: number, aboveM: number): WorldPoint | null {
    const ray = new THREE.Raycaster();
    ray.setFromCamera(this.pointerFromClient(clientX, clientY), this.camera);
    const { origin, direction } = ray.ray;
    const ground = this.groundAccess?.pick(origin.toArray(), direction.toArray(), aboveM) ?? null;
    const level = new THREE.Vector3();
    if (!ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), -aboveM), level)) return ground;
    if (ground !== null &&
        (this.groundAccess?.heightAt(level.x, level.y) !== null ||
          origin.distanceTo(new THREE.Vector3(...ground)) <= origin.distanceTo(level))) {
      return ground;
    }
    return [level.x, level.y, level.z];
  }

  private showGroundRing(centre: WorldPoint | null): void {
    this.groundRing.visible = centre !== null && this.snapshot?.activeTool === "ground";
    if (centre === null || this.snapshot === null) return;
    const positions = this.groundRing.geometry.getAttribute("position") as THREE.BufferAttribute;
    for (let index = 0; index < GROUND_RING_POINTS; index += 1) {
      const angle = (index / GROUND_RING_POINTS) * Math.PI * 2;
      const x = centre[0] + Math.cos(angle) * this.snapshot.ground.radiusM;
      const y = centre[1] + Math.sin(angle) * this.snapshot.ground.radiusM;
      positions.setXYZ(index, x, y, (this.groundAccess?.heightAt(x, y) ?? 0) + 0.05);
    }
    positions.needsUpdate = true;
  }

  private pointerFromClient(clientX: number, clientY: number): THREE.Vector2 {
    const bounds = this.renderer.domElement.getBoundingClientRect();
    return new THREE.Vector2(
      ((clientX - bounds.left) / bounds.width) * 2 - 1,
      -((clientY - bounds.top) / bounds.height) * 2 + 1
    );
  }

  private pointerWorldPoint(clientX: number, clientY: number): THREE.Vector3 | null {
    const ray = new THREE.Raycaster();
    ray.setFromCamera(this.pointerFromClient(clientX, clientY), this.camera);
    const hit = new THREE.Vector3();
    const forward = this.cameraTarget.clone().sub(this.camera.position).normalize();
    if (forward.lengthSq() <= 0) return null;
    const targetPlane = new THREE.Plane().setFromNormalAndCoplanarPoint(forward, this.cameraTarget);
    if (ray.ray.intersectPlane(targetPlane, hit)) {
      return hit.clone();
    }
    return null;
  }

  // The pointer asks on every move, so what it looks through is built once per edit.
  private pickTargets(nodes: SupportNodeInfo[], poles: PoleInfo[]): PickTargets {
    if (this.heldPickTargets?.nodes === nodes && this.heldPickTargets.poles === poles) return this.heldPickTargets;
    const axisByPoleId = new Map<string, [THREE.Vector3, THREE.Vector3]>();
    for (const pole of poles) {
      let axis = poleAxes.get(pole);
      if (axis === undefined) poleAxes.set(pole, (axis = poleAxisEndpoints(pole)));
      axisByPoleId.set(pole.id, axis);
    }
    this.heldPickTargets = { nodes, poles, axisByPoleId, nodeById: new Map(nodes.map((node) => [node.id, node])) };
    return this.heldPickTargets;
  }

  private pickBackbonePoint(
    clientX: number,
    clientY: number
  ): { point: WorldPoint; pick: PathPickInfo } | null {
    if (this.snapshot?.showBackboneOverlay !== true) return null;
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const pointerPx = new THREE.Vector2(clientX - bounds.left, clientY - bounds.top);
    const { nodeById, axisByPoleId } = this.pickTargets(this.snapshot.supportNodes, this.snapshot.poles);
    let bestNode: { distance: number; point: WorldPoint; pick: PathPickInfo } | null = null;
    for (const node of this.snapshot.supportNodes) {
      const displayPoint = new THREE.Vector3(node.x, node.y, BACKBONE_DISPLAY_PLANE_Z);
      const screenPoint = this.projectToCanvas(displayPoint, bounds);
      let distance = screenPoint === null ? Number.POSITIVE_INFINITY : screenPoint.distanceTo(pointerPx);
      const axis = axisByPoleId.get(node.poleId);
      if (axis !== undefined) {
        const [base, top] = axis;
        const screenBase = this.projectToCanvas(base, bounds);
        const screenTop = this.projectToCanvas(top, bounds);
        if (screenBase !== null && screenTop !== null) {
          distance = Math.min(distance, distanceToScreenSegmentPx(pointerPx, screenBase, screenTop));
        }
      }
      if (distance <= BACKBONE_NODE_SNAP_PX && (bestNode === null || distance < bestNode.distance)) {
        const point: WorldPoint = [node.x, node.y, node.z];
        bestNode = {
          distance,
          point,
          pick: makeBackbonePick(point, 1, backboneNodeHitId(node))
        };
      }
    }
    if (bestNode !== null) {
      return { point: bestNode.point, pick: bestNode.pick };
    }

    let bestEdge: { distance: number; point: WorldPoint; pick: PathPickInfo } | null = null;
    for (const edge of this.snapshot.backboneEdges) {
      const nodeA = nodeById.get(edge.nodeAId);
      const nodeB = nodeById.get(edge.nodeBId);
      if (nodeA === undefined || nodeB === undefined) continue;
      const screenA = this.projectToCanvas(new THREE.Vector3(nodeA.x, nodeA.y, BACKBONE_DISPLAY_PLANE_Z), bounds);
      const screenB = this.projectToCanvas(new THREE.Vector3(nodeB.x, nodeB.y, BACKBONE_DISPLAY_PLANE_Z), bounds);
      if (screenA === null || screenB === null) continue;
      const distanceA = screenA.distanceTo(pointerPx);
      const distanceB = screenB.distanceTo(pointerPx);
      if (distanceA <= BACKBONE_ENDPOINT_SNAP_PX || distanceB <= BACKBONE_ENDPOINT_SNAP_PX) {
        const useA = distanceA <= distanceB;
        const node = useA ? nodeA : nodeB;
        const point: WorldPoint = [node.x, node.y, node.z];
        return {
          point,
          pick: makeBackbonePick(point, 1, backboneNodeHitId(node))
        };
      }
      const dx = screenB.x - screenA.x;
      const dy = screenB.y - screenA.y;
      const length2 = dx * dx + dy * dy;
      const t = length2 > 0
        ? THREE.MathUtils.clamp(
            ((pointerPx.x - screenA.x) * dx + (pointerPx.y - screenA.y) * dy) / length2,
            0,
            1
          )
        : 0;
      const closest = new THREE.Vector2(screenA.x + dx * t, screenA.y + dy * t);
      const distance = closest.distanceTo(pointerPx);
      if (distance > BACKBONE_EDGE_SNAP_PX || (bestEdge !== null && distance >= bestEdge.distance)) {
        continue;
      }
      const endpointA: WorldPoint = [nodeA.x, nodeA.y, nodeA.z];
      const endpointB: WorldPoint = [nodeB.x, nodeB.y, nodeB.z];
      const point: WorldPoint = [
        endpointA[0] + (endpointB[0] - endpointA[0]) * t,
        endpointA[1] + (endpointB[1] - endpointA[1]) * t,
        endpointA[2] + (endpointB[2] - endpointA[2]) * t
      ];
      bestEdge = {
        distance,
        point,
        pick: {
          ...makeBackbonePick(point, 2, "0"),
          hasSegmentEndpoints: true,
          segmentNodeAId: edge.nodeAId,
          segmentNodeBId: edge.nodeBId,
          segmentEndpointAX: endpointA[0],
          segmentEndpointAY: endpointA[1],
          segmentEndpointAZ: endpointA[2],
          segmentEndpointBX: endpointB[0],
          segmentEndpointBY: endpointB[1],
          segmentEndpointBZ: endpointB[2]
        }
      };
    }
    if (bestEdge !== null) {
      return { point: bestEdge.point, pick: bestEdge.pick };
    }

    return null;
  }

  private groundHeight(x: number, y: number): number {
    return this.groundAccess?.heightAt(x, y) ?? 0;
  }

  // Handles keep the height above the ground that the road's own ends have.
  private roadEditAboveGround(index: number): number {
    const road = this.snapshot?.road;
    if (road === undefined) return 0;
    if (road.selectedArea !== null) {
      const { x, y, z } = areaHandles(road.selectedArea)[index];
      return z - this.groundHeight(x, y);
    }
    const above = [road.selectedEditNodeAId, road.selectedEditNodeBId].map((id) => {
      const node = road.scene.nodes.find((item) => item.id === id);
      return node === undefined ? 0 : node.z - this.groundHeight(node.x, node.y);
    });
    return THREE.MathUtils.lerp(above[0], above[1], index / Math.max(1, road.editPoints.length - 1));
  }

  private roadHandles(): ReadonlyArray<{ x: number; y: number }> {
    const road = this.snapshot?.road;
    if (road === undefined) return [];
    return road.selectedArea !== null ? areaHandles(road.selectedArea) : road.editPoints;
  }

  private roadEditHandlePosition(index: number): THREE.Vector3 {
    const { x, y } = this.roadHandles()[index];
    return new THREE.Vector3(x, y, this.groundHeight(x, y) + this.roadEditAboveGround(index) + 0.12);
  }

  private pickRoadEditHandle(clientX: number, clientY: number): number | null {
    const road = this.snapshot?.road;
    const area = road?.operation === "area" && road.selectedArea !== null && road.areaChoice === "area";
    if (!area && (road?.operation !== "edit" || road.selectedEditSegmentId === 0)) return null;
    const handles = this.roadHandles();
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const pointer = new THREE.Vector2(clientX - bounds.left, clientY - bounds.top);
    let best: { index: number; distance: number } | null = null;
    for (let index = 0; index < handles.length; index += 1) {
      const projected = this.projectToCanvas(this.roadEditHandlePosition(index), bounds);
      if (projected === null) continue;
      const distance = projected.distanceTo(pointer);
      if (distance <= 16 && (best === null || distance < best.distance)) best = { index, distance };
    }
    return best === null ? null : best.index;
  }

  private pickRoadPoint(
    clientX: number,
    clientY: number
  ): { point: WorldPoint; snap: RoadSnapInfo } | null {
    if (this.snapshot === null) return null;
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const pointerPx = new THREE.Vector2(clientX - bounds.left, clientY - bounds.top);
    let bestNode: { distance: number; point: WorldPoint; snap: RoadSnapInfo } | null = null;
    for (const node of this.snapshot.road.scene.nodes) {
      const point: WorldPoint = [node.x, node.y, node.z];
      const screenPoint = this.projectToCanvas(new THREE.Vector3(...point), bounds);
      if (screenPoint === null) continue;
      const distance = screenPoint.distanceTo(pointerPx);
      if (distance <= BACKBONE_NODE_SNAP_PX && (bestNode === null || distance < bestNode.distance)) {
        bestNode = {
          distance,
          point,
          snap: {
            kind: "road",
            nodeId: node.id,
            segmentId: 0,
            segmentDistanceM: 0,
            extensionCorridorId: node.extensionCorridorId ?? 0
          }
        };
      }
    }
    if (bestNode !== null) {
      return { point: bestNode.point, snap: bestNode.snap };
    }

    let bestSegment: { distance: number; point: WorldPoint; snap: RoadSnapInfo } | null = null;
    for (const segment of this.snapshot.road.scene.centerlineSegments) {
      const endpointA: WorldPoint = [segment.startX, segment.startY, segment.startZ];
      const endpointB: WorldPoint = [segment.endX, segment.endY, segment.endZ];
      const worldDx = endpointB[0] - endpointA[0];
      const worldDy = endpointB[1] - endpointA[1];
      const worldLength = Math.hypot(worldDx, worldDy);
      const screenA = this.projectToCanvas(new THREE.Vector3(...endpointA), bounds);
      const screenB = this.projectToCanvas(new THREE.Vector3(...endpointB), bounds);
      if (screenA === null || screenB === null) continue;
      const dx = screenB.x - screenA.x;
      const dy = screenB.y - screenA.y;
      const length2 = dx * dx + dy * dy;
      const t = length2 > 0
        ? THREE.MathUtils.clamp(
            ((pointerPx.x - screenA.x) * dx + (pointerPx.y - screenA.y) * dy) / length2,
            0,
            1
          )
        : 0;
      const closest = new THREE.Vector2(screenA.x + dx * t, screenA.y + dy * t);
      const distance = closest.distanceTo(pointerPx);
      let snapPx = BACKBONE_EDGE_SNAP_PX;
      if (worldLength > 1e-9 && segment.pickHalfWidthM > 0) {
        const worldClosest = new THREE.Vector3(
          endpointA[0] + worldDx * t,
          endpointA[1] + worldDy * t,
          endpointA[2] + (endpointB[2] - endpointA[2]) * t
        );
        const normal = new THREE.Vector3(-worldDy / worldLength, worldDx / worldLength, 0);
        const edge = this.projectToCanvas(
          worldClosest.clone().addScaledVector(normal, segment.pickHalfWidthM),
          bounds
        );
        if (edge !== null) {
          snapPx = Math.max(snapPx, edge.distanceTo(closest) + 8);
        }
      }
      if (distance > snapPx || (bestSegment !== null && distance >= bestSegment.distance)) {
        continue;
      }
      const point: WorldPoint = [
        endpointA[0] + (endpointB[0] - endpointA[0]) * t,
        endpointA[1] + (endpointB[1] - endpointA[1]) * t,
        endpointA[2] + (endpointB[2] - endpointA[2]) * t
      ];
      bestSegment = {
        distance,
        point,
        snap: {
          kind: "road",
          nodeId: 0,
          segmentId: segment.id,
          segmentDistanceM: segment.startSegmentDistanceM + (segment.endSegmentDistanceM - segment.startSegmentDistanceM) * t
        }
      };
    }
    if (bestSegment !== null) {
      return { point: bestSegment.point, snap: bestSegment.snap };
    }
    return null;
  }

  private projectToCanvas(point: THREE.Vector3, bounds: DOMRect): THREE.Vector2 | null {
    const projected = point.clone().project(this.camera);
    if (projected.z < -1 || projected.z > 1) return null;
    return new THREE.Vector2(
      ((projected.x + 1) * 0.5) * bounds.width,
      ((1 - projected.y) * 0.5) * bounds.height
    );
  }

  private animate = (time: number): void => {
    if (this.lastFrameTime !== null) {
      this.onFrame(time - this.lastFrameTime);
    }
    this.lastFrameTime = time;
    this.keepDepthFine();
    this.litter.update(this.camera.position);
    this.daylight.render(this.cameraTarget);
    this.frame = requestAnimationFrame(this.animate);
  };

  private orbit(dx: number, dy: number, anchor: THREE.Vector3 | null = null): void {
    if (anchor !== null) {
      const cameraOffset = this.camera.position.clone().sub(anchor);
      const targetOffset = this.cameraTarget.clone().sub(anchor);
      const yawAxis = this.camera.up.clone().normalize();
      cameraOffset.applyAxisAngle(yawAxis, -dx * 0.006);
      targetOffset.applyAxisAngle(yawAxis, -dx * 0.006);
      const forward = targetOffset.clone().sub(cameraOffset).normalize();
      const right = forward.clone().cross(this.camera.up).normalize();
      if (right.lengthSq() > 0) {
        const pitchedCamera = cameraOffset.clone().applyAxisAngle(right, -dy * 0.006);
        const pitchedTarget = targetOffset.clone().applyAxisAngle(right, -dy * 0.006);
        const pitchedForward = pitchedTarget.clone().sub(pitchedCamera).normalize();
        if (Math.abs(pitchedForward.dot(this.camera.up)) < 0.995) {
          cameraOffset.copy(pitchedCamera);
          targetOffset.copy(pitchedTarget);
        }
      }
      this.camera.position.copy(anchor).add(cameraOffset);
      this.cameraTarget.copy(anchor).add(targetOffset);
      this.camera.lookAt(this.cameraTarget);
      return;
    }
    const offset = this.camera.position.clone().sub(this.cameraTarget);
    offset.applyAxisAngle(this.camera.up, -dx * 0.006);
    const forward = offset.clone().negate().normalize();
    const right = forward.clone().cross(this.camera.up).normalize();
    const pitched = offset.clone().applyAxisAngle(right, -dy * 0.006);
    if (Math.abs(pitched.clone().normalize().dot(this.camera.up)) < 0.995) {
      offset.copy(pitched);
    }
    this.camera.position.copy(this.cameraTarget).add(offset);
    this.camera.lookAt(this.cameraTarget);
  }

  private pan(dx: number, dy: number): void {
    const distance = this.camera.position.distanceTo(this.cameraTarget);
    const forward = this.cameraTarget.clone().sub(this.camera.position).normalize();
    const right = forward.clone().cross(this.camera.up).normalize();
    const shift = right.multiplyScalar(-dx * distance * 0.002)
      .add(this.camera.up.clone().normalize().multiplyScalar(dy * distance * 0.002));
    this.camera.position.add(shift);
    this.cameraTarget.add(shift);
  }

  private dolly(amount: number, anchor: THREE.Vector3 | null = null): void {
    const offset = this.camera.position.clone().sub(this.cameraTarget);
    const currentDistance = offset.length();
    if (!Number.isFinite(currentDistance) || currentDistance <= 0) return;
    const distance = THREE.MathUtils.clamp(currentDistance * Math.exp(amount), 0.2, 2000);
    const factor = distance / currentDistance;
    if (anchor !== null) {
      const nextPosition = anchor.clone().add(this.camera.position.clone().sub(anchor).multiplyScalar(factor));
      const nextTarget = anchor.clone().add(this.cameraTarget.clone().sub(anchor).multiplyScalar(factor));
      if (!Number.isFinite(nextPosition.x) || !Number.isFinite(nextPosition.y) ||
          !Number.isFinite(nextPosition.z) || !Number.isFinite(nextTarget.x) ||
          !Number.isFinite(nextTarget.y) || !Number.isFinite(nextTarget.z)) {
        return;
      }
      this.camera.position.copy(nextPosition);
      this.cameraTarget.copy(nextTarget);
      this.camera.lookAt(this.cameraTarget);
      return;
    }
    this.camera.position.copy(this.cameraTarget).add(offset.normalize().multiplyScalar(distance));
  }

  private applySnapshot(snapshot: ViewerSnapshot): void {
    this.snapshot = snapshot;
    this.content.visible = true;
    this.backbone.visible = snapshot.showBackboneOverlay;
    this.guide.visible = snapshot.showPreview;
    this.groundGrid.visible = snapshot.showGroundGrid;

    if (this.cameraFov !== snapshot.cameraFov) {
      this.cameraFov = snapshot.cameraFov;
      this.camera.fov = snapshot.cameraFov;
      this.camera.updateProjectionMatrix();
    }

    if (this.wireContentSourcesChanged(snapshot) && this.syncContent(snapshot)) {
      this.clearSnapPreview();
    }
    this.onContentSync?.(this.contentSyncStats);

    // The lists come from one read of the world, so the same list is the same
    // backbone: reading every node and edge again on each pointer move is not.
    if (this.backboneNodes !== snapshot.supportNodes ||
        this.backboneEdges !== snapshot.backboneEdges) {
      this.backboneNodes = snapshot.supportNodes;
      this.backboneEdges = snapshot.backboneEdges;
      this.rebuildBackbone(snapshot);
      this.clearSnapPreview();
    }

    const nextGuideSignature = this.sceneGuideSignature(snapshot);
    if (this.guideSignature !== nextGuideSignature) {
      this.guideSignature = nextGuideSignature;
      this.rebuildGuide(snapshot);
    }

    const groundChanged = this.groundTiles !== snapshot.ground.tiles;
    if (groundChanged) {
      this.groundTiles = snapshot.ground.tiles;
      this.syncGround(snapshot.ground.tiles);
    }

    if (this.drawnFences !== snapshot.roadside.fences) {
      this.drawnFences = snapshot.roadside.fences;
      this.syncFences(snapshot.roadside.fences);
    }

    if (this.drawnSigns !== snapshot.roadside.signs) {
      this.drawnSigns = snapshot.roadside.signs;
      for (const mesh of [...this.signs.children] as THREE.InstancedMesh[]) {
        mesh.removeFromParent();
        mesh.dispose();
      }
      const signs = buildSigns(snapshot.roadside.signs, this.signModels);
      if (signs.length > 0) this.signs.add(...signs);
    }

    if (this.roadContentSourcesChanged(snapshot)) {
      this.syncRoadContent(snapshot);
    }
    if (groundChanged || this.roadPiers !== snapshot.road.scene.piers) {
      this.roadPiers = snapshot.road.scene.piers;
      this.syncPiers(snapshot.road.scene.piers);
    }
    const nextRoadOverlaySignature = this.sceneRoadOverlaySignature(snapshot);
    if (this.roadOverlaySignature !== nextRoadOverlaySignature) {
      this.roadOverlaySignature = nextRoadOverlaySignature;
      this.rebuildRoadOverlay(snapshot);
    }
  }

  private sceneGuideSignature(snapshot: ViewerSnapshot): string {
    const points = snapshot.pathPoints.map((point) => point.join(":")).join("|");
    const specs = snapshot.pathPointSpecs.map((spec) =>
      spec === null ? "null" : `${spec.supportKind}:${spec.nodeId}`
    ).join("|");
    const preview = snapshot.wirePreview;
    const request = preview.request?.points.map((point) => point.join(":")).join("|") ?? "";
    return `${points};${specs};${preview.state};${request}`;
  }

  private wireContentSourcesChanged(snapshot: ViewerSnapshot): boolean {
    // The part and model lists are written in place, so what the core redrew
    // shows in the revision rather than in a new list.
    const changed = this.contentRevision !== snapshot.sceneRevision ||
      this.contentParts !== snapshot.parts ||
      this.contentModels !== snapshot.models ||
      this.contentPoles !== snapshot.poles ||
      this.contentSolidSupportRender !== snapshot.solidSupportRender;
    this.contentRevision = snapshot.sceneRevision;
    this.contentParts = snapshot.parts;
    this.contentModels = snapshot.models;
    this.contentPoles = snapshot.poles;
    this.contentSolidSupportRender = snapshot.solidSupportRender;
    return changed;
  }

  private roadContentSourcesChanged(snapshot: ViewerSnapshot): boolean {
    const changed = this.roadSurfaceMeshes !== snapshot.road.scene.surfaceMeshes ||
      this.roadMarkingMeshes !== snapshot.road.scene.markingMeshes;
    this.roadSurfaceMeshes = snapshot.road.scene.surfaceMeshes;
    this.roadMarkingMeshes = snapshot.road.scene.markingMeshes;
    return changed;
  }

  private sceneRoadOverlaySignature(snapshot: ViewerSnapshot): string {
    const arrayKey = (values?: Float64Array | Uint32Array) => {
      if (values === undefined || values.length === 0) return "0:0";
      const samples = Math.min(16, values.length);
      let hash = 2166136261;
      for (let i = 0; i < samples; i += 1) {
        const index = Math.floor((i * (values.length - 1)) / Math.max(1, samples - 1));
        hash = Math.imul(hash ^ Math.round(Number(values[index]) * 1000000), 16777619);
      }
      return `${values.length}:${hash >>> 0}`;
    };
    const meshKey = (mesh: { ownerSegmentId: number; material: string; vertices: Float64Array; indices: Uint32Array; normals?: Float64Array; uv0?: Float64Array }) =>
      `${mesh.ownerSegmentId}:${mesh.material}:${arrayKey(mesh.vertices)}:${arrayKey(mesh.indices)}:${arrayKey(mesh.normals)}:${arrayKey(mesh.uv0)}`;
    return [
      ...snapshot.road.previewMeshes.map(meshKey),
      `guide:${snapshot.road.previewState}:` +
        (snapshot.road.previewRequest === null
          ? ""
          : JSON.stringify(snapshot.road.previewRequest)),
      `delete-hover:${snapshot.road.hoveredDeleteSegmentId}`,
      `fence-stretch:${arrayKey(snapshot.roadside.stretch ?? undefined)}`,
      `lane-hover:${snapshot.road.hoveredLaneSegmentId}:${snapshot.road.hoveredLaneId}`,
      `lane-range:${snapshot.road.laneCorridorId}:${snapshot.road.laneEditStage}:` +
        `${snapshot.road.laneTransitionStartSegmentId}:${snapshot.road.laneTransitionStartT}:` +
        `${snapshot.road.laneTransitionCompleteSegmentId}:${snapshot.road.laneTransitionCompleteT}`,
      `edit:${snapshot.road.operation}:${snapshot.road.selectedEditSegmentId}:` +
        snapshot.road.editPoints.map((point) => `${point.x}:${point.y}`).join("|"),
      `area:${JSON.stringify(snapshot.road.selectedArea)}`
    ].join("|");
  }

  private syncGround(tiles: GroundTileData[]): void {
    const drawn: typeof this.groundDrawn = new Map();
    for (const tile of tiles) {
      let item = this.groundDrawn.get(tile);
      if (item === undefined) {
        const meshes = [new THREE.Mesh(makeRoadMeshGeometry(tile.ground), this.groundMaterial)];
        if (tile.walls.indices.length > 0) {
          meshes.push(new THREE.Mesh(makeRoadMeshGeometry(tile.walls), this.wallMaterial));
        }
        for (const mesh of meshes) {
          mesh.receiveShadow = true;
          mesh.castShadow = true;
          this.ground.add(mesh);
        }
        item = { meshes, grid: new THREE.LineSegments(makeGroundGridGeometry(tile), this.gridMaterial) };
        this.groundGrid.add(item.grid);
      }
      drawn.set(tile, item);
    }
    for (const [tile, item] of this.groundDrawn) {
      if (drawn.has(tile)) continue;
      for (const object of [...item.meshes, item.grid]) {
        object.removeFromParent();
        object.geometry.dispose();
      }
    }
    this.groundDrawn = drawn;
    const places = tiles.map((tile) => `${tile.column}:${tile.row}`).join();
    if (places !== this.bareAround) this.rebuildBareGround(tiles);
    this.bareAround = places;
  }

  private syncFences(fences: FenceData[]): void {
    const drawn: typeof this.fenceDrawn = new Map();
    for (const fence of fences) {
      let meshes = this.fenceDrawn.get(fence);
      if (meshes === undefined) {
        meshes = [new THREE.Mesh(makeRoadMeshGeometry(fence.block), this.fenceBlockMaterial)];
        meshes[0].castShadow = true;
        meshes[0].receiveShadow = true;
        if (fence.mesh.indices.length > 0) {
          meshes.push(new THREE.Mesh(makeRoadMeshGeometry(fence.mesh), this.fenceMeshMaterial));
        }
        this.fences.add(...meshes);
      }
      drawn.set(fence, meshes);
    }
    for (const [fence, meshes] of this.fenceDrawn) {
      if (drawn.has(fence)) continue;
      for (const mesh of meshes) {
        mesh.removeFromParent();
        mesh.geometry.dispose();
      }
    }
    this.fenceDrawn = drawn;
  }

  private rebuildBareGround(tiles: ReadonlyArray<GroundTileData>): void {
    const lines: number[] = [];
    const cell = GROUND_TILE_M / GROUND_TILE_CELLS;
    for (let row = -BARE_GROUND_TILES; row < BARE_GROUND_TILES; row += 1) {
      for (let column = -BARE_GROUND_TILES; column < BARE_GROUND_TILES; column += 1) {
        if (tiles.some((tile) => tile.column === column && tile.row === row)) continue;
        const x = column * GROUND_TILE_M;
        const y = row * GROUND_TILE_M;
        for (let index = 0; index <= GROUND_TILE_CELLS; index += 1) {
          const along = index * cell;
          lines.push(x + along, y, 0, x + along, y + GROUND_TILE_M, 0);
          lines.push(x, y + along, 0, x + GROUND_TILE_M, y + along, 0);
        }
      }
    }
    const corners: number[] = [];
    const normals: number[] = [];
    for (const [x0, y0, x1, y1] of bareGroundPatches(tiles, HORIZON_M)) {
      for (const [x, y] of [[x0, y0], [x1, y0], [x1, y1], [x0, y0], [x1, y1], [x0, y1]]) {
        corners.push(x, y, 0);
        normals.push(0, 0, 1);
      }
    }
    this.bareGround.geometry.dispose();
    this.bareGround.geometry = new THREE.BufferGeometry()
      .setAttribute("position", new THREE.Float32BufferAttribute(corners, 3))
      .setAttribute("normal", new THREE.Float32BufferAttribute(normals, 3));
    if (this.bareGrid === null) {
      this.bareGrid = new THREE.LineSegments(new THREE.BufferGeometry(), this.gridMaterial);
      this.bareGrid.position.z = BARE_GROUND_Z;
      this.groundGrid.add(this.bareGrid);
    }
    this.bareGrid.geometry.dispose();
    this.bareGrid.geometry = new THREE.BufferGeometry()
      .setAttribute("position", new THREE.Float32BufferAttribute(lines, 3));
  }

  // Core hands back the same object for a mesh it did not make again.
  private syncRoadContent(snapshot: ViewerSnapshot): void {
    const drawn = new Map<RoadMeshData | RoadWearData, THREE.Mesh>();
    const draw = (data: RoadMeshData | RoadWearData, make: () => THREE.Mesh, group = this.road) => {
      const kept = this.roadDrawn.get(data);
      const mesh = kept ?? make();
      if (kept === undefined) group.add(mesh);
      drawn.set(data, mesh);
    };
    for (const data of snapshot.road.scene.surfaceMeshes) {
      draw(data, () => {
        const mesh = new THREE.Mesh(makeRoadMeshGeometry(data), makeRoadSurfaceMaterial(data.material));
        mesh.receiveShadow = true;
        mesh.castShadow = true;
        return mesh;
      });
    }
    for (const data of snapshot.road.scene.markingMeshes) {
      draw(data, () => {
        const material = makeRoadSurfaceMaterial(data.material);
        material.polygonOffset = true;
        material.polygonOffsetFactor = -2;
        return new THREE.Mesh(makeRoadMeshGeometry(data), material);
      });
    }
    this.litter.setRoads(snapshot.road.scene.wearMeshes);
    for (const data of snapshot.road.scene.wearMeshes) {
      draw(data, () => {
        const mesh = new THREE.Mesh(makeRoadWearGeometry(data), makeRoadWearMaterial());
        mesh.receiveShadow = true;
        return mesh;
      }, this.roadWear);
    }
    const gone = new THREE.Group();
    for (const [data, mesh] of this.roadDrawn) {
      if (!drawn.has(data)) gone.add(mesh);
    }
    this.disposeGroup(gone);
    this.roadDrawn = drawn;
  }

  private syncPiers(piers: RoadPierData[]): void {
    const drawn: typeof this.piersDrawn = new Map();
    const gone = new THREE.Group();
    for (const pier of piers) {
      if (pier.columnsM.length === 0) continue;
      const feetM = pierFeet(pier).map(([x, y]) => this.groundHeight(x, y));
      const feet = feetM.map((foot) => foot.toFixed(2)).join();
      let kept = this.piersDrawn.get(pier);
      if (kept?.feet !== feet) {
        const mesh = new THREE.Mesh(makeRoadMeshGeometry(pierMesh(pier, feetM)), makeRoadSurfaceMaterial(pier.material));
        mesh.receiveShadow = true;
        mesh.castShadow = true;
        this.road.add(mesh);
        kept = { feet, mesh };
      }
      drawn.set(pier, kept);
    }
    for (const [pier, { mesh }] of this.piersDrawn) {
      if (drawn.get(pier)?.mesh !== mesh) gone.add(mesh);
    }
    this.disposeGroup(gone);
    this.piersDrawn = drawn;
  }

  private rebuildRoadOverlay(snapshot: ViewerSnapshot): void {
    this.disposeGroup(this.roadPreview);
    this.disposeGroup(this.roadEditHandles);
    if (snapshot.road.operation === "delete" &&
        snapshot.road.hoveredDeleteSegmentId !== 0) {
      for (const data of snapshot.road.scene.surfaceMeshes) {
        if (data.ownerSegmentId !== snapshot.road.hoveredDeleteSegmentId)
          continue;
        const mesh = new THREE.Mesh(
          makeRoadMeshGeometry(data),
          new THREE.MeshStandardMaterial({
            color: 0xe85d3f,
            emissive: 0x522012,
            roughness: 0.9,
            transparent: true,
            opacity: 0.82,
            depthWrite: false
          })
        );
        mesh.position.z += 0.025;
        mesh.renderOrder = 75;
        this.roadPreview.add(mesh);
      }
      for (const data of snapshot.road.scene.markingMeshes) {
        if (data.ownerSegmentId !== snapshot.road.hoveredDeleteSegmentId)
          continue;
        const mesh = new THREE.Mesh(
          makeRoadMeshGeometry(data),
          new THREE.MeshStandardMaterial({
            color: 0xffb13b,
            emissive: 0x4a2600,
            transparent: true,
            opacity: 0.9,
            depthWrite: false
          })
        );
        mesh.position.z += 0.03;
        mesh.renderOrder = 76;
        this.roadPreview.add(mesh);
      }
    }
    const stretch = snapshot.roadside.stretch;
    if (stretch !== null && stretch.length > 0) {
      const line = new THREE.Line(
        new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(stretch, 3)),
        new THREE.LineBasicMaterial({ color: 0xffb13b, depthTest: false, transparent: true })
      );
      line.position.z = 0.05;
      line.renderOrder = 80;
      this.roadPreview.add(line);
    }
    if (snapshot.road.operation === "add-lane" &&
        snapshot.road.laneEditStage !== "select") {
      const corridor = snapshot.road.scene.corridors.find(
        (item) => item.id === snapshot.road.laneCorridorId
      );
      if (corridor !== undefined) {
        const material = new THREE.LineBasicMaterial({
          color: 0x66a8d8,
          depthTest: false,
          transparent: true,
          opacity: 0.95
        });
        const corridorDistance = (segmentId: number, t: number) => {
          let distance = 0;
          for (const ref of corridor.segments) {
            if (ref.segmentId === segmentId) {
              const localDistance = THREE.MathUtils.clamp(t, 0, 1) * ref.lengthM;
              return distance + (ref.reversed
                ? ref.lengthM - localDistance
                : localDistance);
            }
            distance += ref.lengthM;
          }
          return null;
        };
        const startDistance = corridorDistance(
          snapshot.road.laneTransitionStartSegmentId,
          snapshot.road.laneTransitionStartT
        );
        const completeDistance = corridorDistance(
          snapshot.road.laneTransitionCompleteSegmentId,
          snapshot.road.laneTransitionCompleteT
        );
        const operationDelta = startDistance === null || completeDistance === null
          ? 0
          : completeDistance - startDistance;
        const rangeEndDistance = completeDistance === null
          ? null
          : Math.abs(operationDelta) <= 1e-9
            ? completeDistance
            : (operationDelta > 0 ? corridor.lengthM : 0);
        const rangeMinimum = startDistance === null || rangeEndDistance === null
          ? null
          : Math.min(startDistance, rangeEndDistance);
        const rangeMaximum = startDistance === null || rangeEndDistance === null
          ? null
          : Math.max(startDistance, rangeEndDistance);
        let segmentBegin = 0;
        for (let refIndex = 0; refIndex < corridor.segments.length; ++refIndex) {
          const ref = corridor.segments[refIndex];
          const segmentEnd = segmentBegin + ref.lengthM;
          const corridorMinimum = rangeMinimum === null
            ? segmentBegin
            : Math.max(segmentBegin, rangeMinimum);
          const corridorMaximum = rangeMaximum === null
            ? segmentBegin
            : Math.min(segmentEnd, rangeMaximum);
          if (corridorMaximum <= corridorMinimum) {
            segmentBegin = segmentEnd;
            continue;
          }
          const localMinimum = ref.reversed
            ? segmentEnd - corridorMaximum
            : corridorMinimum - segmentBegin;
          const localMaximum = ref.reversed
            ? segmentEnd - corridorMinimum
            : corridorMaximum - segmentBegin;
          for (const segment of snapshot.road.scene.centerlineSegments) {
            if (segment.id !== ref.segmentId) continue;
            const pieceMinimum = Math.min(segment.startSegmentDistanceM,
              segment.endSegmentDistanceM);
            const pieceMaximum = Math.max(segment.startSegmentDistanceM,
              segment.endSegmentDistanceM);
            const overlapStart = Math.max(localMinimum, pieceMinimum);
            const overlapEnd = Math.min(localMaximum, pieceMaximum);
            if (overlapEnd <= overlapStart ||
                Math.abs(segment.endSegmentDistanceM -
                  segment.startSegmentDistanceM) <= 1e-9) continue;
            const pointAt = (distance: number) => {
              const t = (distance - segment.startSegmentDistanceM) /
                (segment.endSegmentDistanceM - segment.startSegmentDistanceM);
              return new THREE.Vector3(
                THREE.MathUtils.lerp(segment.startX, segment.endX, t),
                THREE.MathUtils.lerp(segment.startY, segment.endY, t),
                snapshot.drawPlaneZ + 0.1
              );
            };
            const line = new THREE.Line(
              new THREE.BufferGeometry().setFromPoints([
                pointAt(overlapStart), pointAt(overlapEnd)
              ]),
              material.clone()
            );
            line.renderOrder = 80;
            this.roadPreview.add(line);
          }
          segmentBegin = segmentEnd;
        }
        material.dispose();
      }
    }
    for (const data of snapshot.road.previewMeshes) {
      const material = new THREE.MeshStandardMaterial({
        color: 0x66a8d8,
        transparent: true,
        opacity: 0.68,
        depthWrite: false,
        side: THREE.DoubleSide
      });
      const mesh = new THREE.Mesh(makeRoadMeshGeometry(data), material);
      mesh.position.z += 0.03;
      this.roadPreview.add(mesh);
    }
    if (snapshot.road.operation === "draw" && snapshot.road.previewState === "guide" &&
        snapshot.road.previewRequest !== null) {
      const centerline = roadGuidePoints(snapshot.road.previewRequest);
      const halfWidth = roadGuideHalfWidth(
        snapshot.road.scene.roadLayoutTemplates,
        snapshot.road.previewRequest.roadLayoutTemplateId
      );
      const onGround = snapshot.road.previewRequest.startFollowsGround === true &&
        snapshot.road.previewRequest.endFollowsGround === true;
      const left: THREE.Vector3[] = [];
      const right: THREE.Vector3[] = [];
      centerline.forEach((point, index) => {
        const previous = centerline[Math.max(0, index - 1)];
        const next = centerline[Math.min(centerline.length - 1, index + 1)];
        const tangent = next.clone().sub(previous);
        const lateral = tangent.lengthSq() > 1e-12
          ? new THREE.Vector3(-tangent.y, tangent.x, 0).normalize().multiplyScalar(halfWidth)
          : new THREE.Vector3();
        const raised = point.clone();
        if (onGround) raised.z = this.groundAccess?.heightAt(point.x, point.y) ?? raised.z;
        raised.z += 0.08;
        left.push(raised.clone().add(lateral));
        right.push(raised.clone().sub(lateral));
      });
      const material = new THREE.LineBasicMaterial({
        color: 0x66a8d8,
        depthTest: false,
        transparent: true,
        opacity: 0.9
      });
      for (const points of [left, right]) {
        if (points.length < 2) continue;
        const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material.clone());
        line.renderOrder = 45;
        this.roadPreview.add(line);
      }
    }
    for (const lane of snapshot.road.scene.lanePaths) {
      const hovered = lane.segmentId === snapshot.road.hoveredLaneSegmentId &&
        lane.laneId === snapshot.road.hoveredLaneId;
      if (!hovered) continue;
      const points: THREE.Vector3[] = [];
      for (let index = 0; index + 2 < lane.points.length; index += 3) {
        points.push(new THREE.Vector3(lane.points[index], lane.points[index + 1], lane.points[index + 2] + 0.08));
      }
      if (points.length < 2) continue;
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineBasicMaterial({ color: 0x58b9dc, depthTest: false })
      );
      line.renderOrder = 80;
      this.roadPreview.add(line);
    }
    if (snapshot.road.selectedArea !== null) {
      this.roadHandles().forEach((_, index) => {
        const handle = new THREE.Mesh(
          new THREE.SphereGeometry(0.4, 12, 8),
          new THREE.MeshBasicMaterial({ color: 0xffb13b, depthTest: false })
        );
        handle.position.copy(this.roadEditHandlePosition(index));
        handle.renderOrder = 70;
        this.roadEditHandles.add(handle);
      });
    }
    if (snapshot.road.operation === "edit" && snapshot.road.selectedEditSegmentId !== 0) {
      snapshot.road.editPoints.forEach((_, index) => {
        const handle = new THREE.Mesh(
          new THREE.SphereGeometry(index === 0 || index === snapshot.road.editPoints.length - 1 ? 0.22 : 0.18, 12, 8),
          new THREE.MeshBasicMaterial({ color: index === 0 || index === snapshot.road.editPoints.length - 1
            ? 0xffb13b : 0x58b9dc, depthTest: false })
        );
        handle.position.copy(this.roadEditHandlePosition(index));
        handle.renderOrder = 70;
        this.roadEditHandles.add(handle);
      });
    }
  }

  private syncContent(snapshot: ViewerSnapshot): boolean {
    const syncStart = performance.now();
    let changed = false;
    let reused = 0;
    let rebuilt = 0;
    let removed = 0;
    let visiblePartCount = 0;
    const nextPartKeys = new Set<string>();
    for (const part of snapshot.parts) {
      visiblePartCount += 1;
      const key = part.info.partKey;
      nextPartKeys.add(key);
      const previous = this.partMeshes.get(key);
      // A part the core did not rebuild arrives as the object it drew before.
      if (previous?.drawn === part) {
        reused += 1;
        continue;
      }
      if (part.samples.length < 6) {
        if (previous !== undefined) {
          this.disposeContentMesh(previous.mesh);
          this.partMeshes.delete(key);
        }
        changed = true;
        continue;
      }

      const radius = THREE.MathUtils.clamp(part.info.wireRadius, 0.003, 0.08);
      let renderedSamples: Float64Array;
      try {
        renderedSamples = materializeWirePattern(part.info, part.samples);
      } catch (error) {
        console.error(`[wire] pattern asset unavailable for ${key}: ${String(error)}`);
        if (previous !== undefined) {
          this.disposeContentMesh(previous.mesh);
          this.partMeshes.delete(key);
          changed = true;
        }
        continue;
      }
      const materialKey = `${part.info.supplementalKind}:${part.info.materialStyle}:${part.info.colorRgba}`;
      if (previous !== undefined && this.updateSampledTubeGeometry(previous.mesh.geometry, renderedSamples, radius)) {
        if (previous.materialKey !== materialKey) {
          this.disposeMeshMaterial(previous.mesh);
          previous.mesh.material = this.makePartMaterial(part, radius);
          previous.materialKey = materialKey;
        }
        setWireRadius(previous.mesh.material, radius);
        previous.drawn = part;
        rebuilt += 1;
        changed = true;
        continue;
      }
      if (previous !== undefined) {
        this.disposeContentMesh(previous.mesh);
        this.partMeshes.delete(key);
      }
      const geometry = makeSampledTubeGeometry(renderedSamples, radius);
      const material = this.makePartMaterial(part, radius);
      const mesh = new THREE.Mesh(geometry, material);
      mesh.layers.set(THIN_LAYER);
      mesh.receiveShadow = true;
      this.content.add(mesh);
      this.partMeshes.set(key, { mesh, drawn: part, materialKey });
      rebuilt += 1;
      changed = true;
    }
    for (const [key, previous] of [...this.partMeshes]) {
      if (nextPartKeys.has(key)) continue;
      this.disposeContentMesh(previous.mesh);
      this.partMeshes.delete(key);
      removed += 1;
      changed = true;
    }

    let modelReused = 0;
    let modelUpdated = 0;
    let modelRebuilt = 0;
    let modelRemoved = 0;
    const modeledPoleIds = new Set<string>();
    const touchedModelKeys = new Set<string>();
    const nextModelKeys = new Set<string>();
    const modelsByKey = new Map<string, VisualModelInstanceInfo[]>();
    let visibleModelCount = 0;
    for (const model of snapshot.models) {
      if (HIDDEN_SUPPORT_DETAIL_MODEL_KEYS.has(model.modelKey)) continue;
      visibleModelCount += 1;
      nextModelKeys.add(model.stableKey);
      if (model.stableKey.startsWith("pole:")) {
        const separator = model.stableKey.indexOf(":", 5);
        if (separator > 5) modeledPoleIds.add(model.stableKey.slice(5, separator));
      }
      const group = modelsByKey.get(model.modelKey) ?? [];
      group.push(model);
      modelsByKey.set(model.modelKey, group);
      const previous = this.modelObjects.get(model.stableKey);
      if (previous?.modelKey === model.modelKey) {
        if (previous.version === model.contentVersion) {
          modelReused += 1;
        } else {
          previous.version = model.contentVersion;
          touchedModelKeys.add(model.modelKey);
          modelUpdated += 1;
          changed = true;
        }
        continue;
      }
      const asset = modelAssetCache.loadedModel(model.modelKey);
      if (asset === null) {
        if (!this.pendingModelKeys.has(model.modelKey)) {
          this.pendingModelKeys.add(model.modelKey);
          void modelAssetCache.loadModel(model.modelKey).then(() => {
            this.pendingModelKeys.delete(model.modelKey);
            if (this.snapshot !== null) this.syncContent(this.snapshot);
          }).catch((error: unknown) => {
            this.pendingModelKeys.delete(model.modelKey);
            console.error(`[wire] model asset unavailable: ${model.modelKey}: ${String(error)}`);
          });
        }
        continue;
      }
      if (previous !== undefined) {
        // The instance is leaving the model it was drawn from, so that model's
        // batch has to be written again without it.
        touchedModelKeys.add(previous.modelKey);
        this.modelObjects.delete(model.stableKey);
      }
      this.modelObjects.set(model.stableKey, {
        modelKey: model.modelKey,
        version: model.contentVersion
      });
      touchedModelKeys.add(model.modelKey);
      modelRebuilt += 1;
      changed = true;
    }
    for (const [key, held] of [...this.modelObjects]) {
      if (nextModelKeys.has(key)) continue;
      this.modelObjects.delete(key);
      touchedModelKeys.add(held.modelKey);
      modelRemoved += 1;
      changed = true;
    }
    const liveModelKeys = new Set(modelsByKey.keys());
    for (const [modelKey, batch] of [...this.modelBatches]) {
      if (liveModelKeys.has(modelKey)) continue;
      this.disposeModelBatch(batch);
      this.modelBatches.delete(modelKey);
      changed = true;
    }
    for (const [modelKey, models] of modelsByKey) {
      const asset = modelAssetCache.loadedModel(modelKey);
      if (asset === null) continue;
      let batch = this.modelBatches.get(modelKey);
      if (batch === undefined || batch.used + models.length > batch.capacity) {
        if (batch !== undefined) this.disposeModelBatch(batch);
        batch = this.makeModelBatch(asset, models.length);
        this.modelBatches.set(modelKey, batch);
        changed = true;
      } else if (!touchedModelKeys.has(modelKey)) {
        // Nothing in this batch moved, and writing every instance again is what
        // made an edit cost the whole world.
        continue;
      }
      this.updateModelBatch(batch, models);
    }

    const nextPoleKeys = new Set<string>();
    // An untouched pole is reused by identity, which says nothing about how it
    // is drawn, so the option is answered for the pass rather than per pole.
    const poleRenderChanged = this.poleSupportRender !== snapshot.solidSupportRender;
    this.poleSupportRender = snapshot.solidSupportRender;
    for (const pole of snapshot.poles) {
      if (modeledPoleIds.has(pole.id)) continue;
      const key = pole.id;
      nextPoleKeys.add(key);
      const previousPole = this.poleMeshes.get(key);
      // An untouched pole arrives as the object it was drawn from.
      if (previousPole?.drawn === pole && !poleRenderChanged) continue;
      const version = [
        pole.poleTypeId,
        pole.positionX,
        pole.positionY,
        pole.positionZ,
        pole.rotationX,
        pole.rotationY,
        pole.rotationZ,
        pole.scaleX,
        pole.scaleY,
        pole.scaleZ,
        pole.height,
        snapshot.solidSupportRender ? 1 : 0
      ].join(":");
      if (previousPole?.version === version) {
        previousPole.drawn = pole;
        continue;
      }
      if (previousPole !== undefined) {
        this.disposePoleObject(previousPole);
        this.poleMeshes.delete(key);
      }
      const entry = this.makePolePrimitive(pole, snapshot.solidSupportRender);
      this.content.add(entry.object);
      this.poleMeshes.set(key, { ...entry, version, drawn: pole });
      changed = true;
    }
    for (const [key, previous] of [...this.poleMeshes]) {
      if (nextPoleKeys.has(key)) continue;
      this.disposePoleObject(previous);
      this.poleMeshes.delete(key);
      changed = true;
    }
    this.contentSyncStats = {
      syncMs: performance.now() - syncStart,
      total: visiblePartCount,
      reused,
      rebuilt,
      removed,
      modelTotal: visibleModelCount,
      modelReused,
      modelUpdated,
      modelRebuilt,
      modelRemoved
    };
    return changed;
  }

  private makePartMaterial(part: ViewerSnapshot["parts"][number], radiusM: number): THREE.Material {
    return thinWire(this.makeWireMaterial(part.info.colorRgba), radiusM);
  }

  private updateSampledTubeGeometry(geometry: THREE.BufferGeometry, samples: Float64Array, radius: number): boolean {
    const position = geometry.getAttribute("position");
    const normal = geometry.getAttribute("normal");
    const index = geometry.getIndex();
    if (!(position instanceof THREE.BufferAttribute) ||
        !(normal instanceof THREE.BufferAttribute) ||
        !(index instanceof THREE.BufferAttribute) ||
        !(position.array instanceof Float32Array) ||
        !(normal.array instanceof Float32Array) ||
        !(index.array instanceof Uint16Array || index.array instanceof Uint32Array)) {
      return false;
    }
    const pointCount = Math.floor(samples.length / 3);
    if (position.count !== pointCount * WIRE_RADIAL_SEGMENTS ||
        normal.count !== pointCount * WIRE_RADIAL_SEGMENTS ||
        index.count !== (pointCount - 1) * WIRE_RADIAL_SEGMENTS * 6) {
      return false;
    }
    writeSampledTubeBuffers(samples, radius, {
      positions: position.array,
      normals: normal.array,
      indices: index.array
    });
    position.needsUpdate = true;
    normal.needsUpdate = true;
    index.needsUpdate = true;
    geometry.computeBoundingSphere();
    geometry.computeBoundingBox();
    return true;
  }

  private makeWireMaterial(colorRgba: number): THREE.MeshStandardMaterial {
    const appearance = colorFromRgba(colorRgba);
    return new THREE.MeshStandardMaterial({
      color: appearance.color,
      metalness: 0.12,
      roughness: 0.58,
      opacity: appearance.opacity,
      transparent: appearance.opacity < 1
    });
  }

  private disposeContentMesh(mesh: THREE.Mesh): void {
    mesh.geometry.dispose();
    this.disposeMeshMaterial(mesh);
    this.content.remove(mesh);
  }

  private disposeMeshMaterial(mesh: THREE.Mesh): void {
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const material of materials) {
      material.dispose();
    }
  }

  private makeModelBatch(asset: LoadedModelAsset, wanted: number): ModelBatch {
    const meshSources = this.modelMeshSources(asset);
    // Room to grow: a batch rebuilt on every added fitting costs the whole
    // batch each time a line is drawn.
    const capacity = Math.max(32, 1 << Math.ceil(Math.log2(Math.max(1, wanted) * 2)));
    const meshes = meshSources.map((source) => {
      const mesh = new THREE.InstancedMesh(source.geometry, source.material, capacity);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.userData.sourceKind = "model";
      mesh.userData.modelKey = asset.modelKey;
      this.content.add(mesh);
      return mesh;
    });
    return { meshes, capacity, meshSources, slots: new Map(), free: [], used: 0, drawn: [] };
  }

  private modelMeshSources(asset: LoadedModelAsset): ModelMeshSource[] {
    const sources: ModelMeshSource[] = [];
    asset.source.updateMatrixWorld(true);
    asset.source.traverse((object) => {
      if (!(object instanceof THREE.Mesh)) return;
      object.updateMatrixWorld(true);
      sources.push({
        geometry: object.geometry,
        material: object.material,
        localMatrix: object.matrixWorld.clone()
      });
    });
    return sources;
  }

  private updateModelBatch(batch: ModelBatch, models: VisualModelInstanceInfo[]): void {
    const live = new Set<string>();
    for (const model of models) live.add(model.stableKey);
    for (const [key, slot] of [...batch.slots]) {
      if (live.has(key)) continue;
      batch.slots.delete(key);
      batch.free.push(slot);
      batch.drawn[slot] = null;
      this.writeModelMatrix(batch, slot, null);
    }
    for (const model of models) {
      let slot = batch.slots.get(model.stableKey);
      if (slot === undefined) {
        slot = batch.free.pop() ?? batch.used;
        if (slot === batch.used) batch.used += 1;
        batch.slots.set(model.stableKey, slot);
      }
      // An untouched fitting arrives as the object it was drawn from.
      if (batch.drawn[slot] === model) continue;
      batch.drawn[slot] = model;
      this.writeModelMatrix(batch, slot, model);
    }
    for (const mesh of batch.meshes) {
      mesh.count = batch.used;
      mesh.instanceMatrix.needsUpdate = true;
      // Instance transforms changed. Three recomputes the culling sphere on its next use.
      mesh.boundingSphere = null;
    }
  }

  private writeModelMatrix(
    batch: ModelBatch,
    slot: number,
    model: VisualModelInstanceInfo | null
  ): void {
    const rootMatrix = new THREE.Matrix4();
    if (model === null) {
      rootMatrix.makeScale(0, 0, 0);
      for (const mesh of batch.meshes) mesh.setMatrixAt(slot, rootMatrix);
      return;
    }
    const euler = new THREE.Euler(
      THREE.MathUtils.degToRad(model.rotationX),
      THREE.MathUtils.degToRad(model.rotationY),
      THREE.MathUtils.degToRad(model.rotationZ),
      "ZYX"
    );
    rootMatrix.compose(
      new THREE.Vector3(model.positionX, model.positionY, model.positionZ),
      new THREE.Quaternion().setFromEuler(euler),
      new THREE.Vector3(model.scaleX, model.scaleY, model.scaleZ)
    );
    const modelMatrix = new THREE.Matrix4();
    for (let meshIndex = 0; meshIndex < batch.meshes.length; meshIndex += 1) {
      modelMatrix.multiplyMatrices(rootMatrix, batch.meshSources[meshIndex].localMatrix);
      batch.meshes[meshIndex].setMatrixAt(slot, modelMatrix);
    }
  }

  private disposeModelBatch(batch: { meshes: THREE.InstancedMesh[] }): void {
    for (const mesh of batch.meshes) {
      this.content.remove(mesh);
      mesh.dispose();
    }
  }

  private makePolePrimitive(
    pole: ViewerSnapshot["poles"][number],
    solidSupportRender: boolean
  ): { object: THREE.Object3D; ownsResources: boolean } {
    const topRadius = POLE_TOP_DIAMETER_M / 2;
    const groundRadius = (POLE_TOP_DIAMETER_M + pole.height / POLE_TAPER_RATIO) / 2;
    const geometry = new THREE.CylinderGeometry(topRadius, groundRadius, pole.height, POLE_RENDER_SIDES);
    geometry.rotateX(Math.PI / 2);
    geometry.translate(0, 0, pole.height / 2);
    const material = new THREE.MeshStandardMaterial({
      color: 0x434b48,
      roughness: 0.88,
      wireframe: !solidSupportRender
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(pole.positionX, pole.positionY, pole.positionZ);
    setPoleRotation(mesh, pole.rotationX, pole.rotationY, pole.rotationZ);
    mesh.scale.set(pole.scaleX, pole.scaleY, pole.scaleZ);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.userData.sourceKind = "pole";
    mesh.userData.sourceId = pole.id;
    return { object: mesh, ownsResources: true };
  }

  private disposePoleObject(entry: {
    object: THREE.Object3D;
    ownsResources: boolean;
  }): void {
    if (entry.ownsResources) {
      entry.object.traverse((object) => {
        if (!(object instanceof THREE.Mesh)) return;
        object.geometry.dispose();
        const materials = Array.isArray(object.material) ? object.material : [object.material];
        for (const material of materials) material.dispose();
      });
    }
    this.content.remove(entry.object);
  }

  private rebuildBackbone(snapshot: ViewerSnapshot): void {
    this.syncBackboneOverlay(snapshot);
  }

  private rebuildGuide(snapshot: ViewerSnapshot): void {
    this.disposeGroup(this.guide);
    this.buildPathGuide(snapshot);
    this.buildWirePreview(snapshot);
  }

  private buildWirePreview(snapshot: ViewerSnapshot): void {
    const preview = snapshot.wirePreview;
    if (preview.state === "none" || preview.request === null) return;
    const color = 0x39b8d4;
    const candidate = preview.request.points.map(
      (point) => new THREE.Vector3(point[0], point[1], point[2] + 0.08)
    );
    const candidateLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(candidate),
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.9, depthTest: false })
    );
    candidateLine.renderOrder = 45;
    this.guide.add(candidateLine);

  }

  private buildPathGuide(snapshot: ViewerSnapshot): void {
    if (snapshot.pathPoints.length === 0) return;

    const guidePoints = snapshot.pathPoints.map(
      (point) => new THREE.Vector3(point[0], point[1], point[2] + 0.12)
    );
    const guideLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(guidePoints),
      new THREE.LineBasicMaterial({
        color: 0x4db6d1,
        transparent: true,
        opacity: 0.92,
        depthTest: false,
        depthWrite: false
      })
    );
    guideLine.renderOrder = 40;
    this.guide.add(guideLine);

    for (let index = 0; index < guidePoints.length; index += 1) {
      const point = guidePoints[index];
      const snapped = snapshot.pathPointSpecs[index] !== null;
      if (snapped) {
        this.addSnappedPathMarker(point);
        continue;
      }
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(0.18, 10, 8),
        new THREE.MeshBasicMaterial({
          color: 0x4db6d1,
          depthTest: false,
          depthWrite: false
        })
      );
      marker.position.copy(point);
      marker.renderOrder = 41;
      this.guide.add(marker);
    }
  }

  private addSnappedPathMarker(point: THREE.Vector3): void {
    const ring = new THREE.Mesh(
      new THREE.TorusGeometry(0.52, 0.035, 8, 40),
      new THREE.MeshBasicMaterial({
        color: 0xffb13b,
        depthTest: false,
        depthWrite: false
      })
    );
    ring.position.copy(point);
    ring.renderOrder = 44;
    this.guide.add(ring);
  }

  private updateSnapPreview(event: PointerEvent): void {
    this.clearSnapPreview();
    if (this.snapshot?.activeTool === "ground") {
      this.showGroundRing(this.groundPoint(event.clientX, event.clientY, 0));
      return;
    }
    if (this.picksRoadside()) {
      const point = this.roadsidePoint(event.clientX, event.clientY);
      if (point !== null) this.onGroundPreview(point);
      return;
    }
    if (this.snapshot?.activeTool === "road") {
      const roadHit = this.pickRoadPoint(event.clientX, event.clientY);
      if (roadHit !== null) {
        const point = new THREE.Vector3(roadHit.point[0], roadHit.point[1], roadHit.point[2] + 0.08);
        this.snapPreviewRing.position.copy(point);
        this.snapPreview.visible = true;
        this.onGroundPreview(roadHit.point, roadHit.snap);
        return;
      }
      const hit = this.drawPoint(event.clientX, event.clientY);
      if (hit !== null) this.onGroundPreview(hit);
      return;
    }
    const hit = this.pickBackbonePoint(event.clientX, event.clientY);
    if (hit !== null) {
      const point = new THREE.Vector3(hit.point[0], hit.point[1], hit.point[2] + 0.08);
      this.snapPreviewRing.position.copy(point);
      this.snapPreview.visible = true;
      this.onGroundPreview(hit.point, hit.pick);
      return;
    }
    const point = this.drawPoint(event.clientX, event.clientY);
    if (point !== null) this.onGroundPreview(point);
  }

  private clearSnapPreview(): void {
    this.snapPreview.visible = false;
    this.groundRing.visible = false;
  }

  private syncBackboneOverlay(snapshot: ViewerSnapshot): void {
    const nodeById = new Map<string, SupportNodeInfo>();
    for (const node of snapshot.supportNodes) {
      nodeById.set(node.id, node);
    }
    if (this.backboneLineMaterial === null) {
      this.backboneLineMaterial = new THREE.LineBasicMaterial({
        color: 0x1f6f88,
        transparent: true,
        opacity: 0.9,
        depthTest: false,
        depthWrite: false
      });
      this.backboneNodeMaterial = new THREE.MeshBasicMaterial({
        color: 0xffc247,
        depthTest: false,
        depthWrite: false
      });
      this.backboneNodeGeometry = new THREE.SphereGeometry(0.14, 10, 8);
    }
    const liveEdges = new Set<string>();
    for (const edge of snapshot.backboneEdges) {
      const nodeA = nodeById.get(edge.nodeAId);
      const nodeB = nodeById.get(edge.nodeBId);
      if (nodeA === undefined || nodeB === undefined) continue;
      const key = `${edge.nodeAId}|${edge.nodeBId}`;
      liveEdges.add(key);
      const endpointA: WorldPoint = [nodeA.x, nodeA.y, nodeA.z];
      const endpointB: WorldPoint = [nodeB.x, nodeB.y, nodeB.z];
      const held = this.backboneLines.get(key);
      if (held !== undefined && held.nodeA === nodeA && held.nodeB === nodeB) continue;
      const points = [
        new THREE.Vector3(nodeA.x, nodeA.y, BACKBONE_DISPLAY_PLANE_Z),
        new THREE.Vector3(nodeB.x, nodeB.y, BACKBONE_DISPLAY_PLANE_Z)
      ];
      const pickData = {
        pickableBackbone: true,
        pickKind: "edge",
        nodeAId: edge.nodeAId,
        nodeBId: edge.nodeBId,
        endpointA,
        endpointB
      };
      if (held !== undefined) {
        held.line.geometry.dispose();
        held.line.geometry = new THREE.BufferGeometry().setFromPoints(points);
        held.line.userData = pickData;
        held.nodeA = nodeA;
        held.nodeB = nodeB;
        continue;
      }
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points),
        this.backboneLineMaterial
      );
      line.renderOrder = 20;
      line.userData = pickData;
      this.backbone.add(line);
      this.backboneLines.set(key, { line, nodeA, nodeB });
    }
    for (const [key, held] of [...this.backboneLines]) {
      if (liveEdges.has(key)) continue;
      this.backbone.remove(held.line);
      held.line.geometry.dispose();
      this.backboneLines.delete(key);
    }

    const liveNodes = new Set<string>();
    for (const node of snapshot.supportNodes) {
      liveNodes.add(node.id);
      const held = this.backboneMarkers.get(node.id);
      if (held?.node === node) continue;
      const userData = {
        pickableBackbone: true,
        pickKind: "node",
        hitId: backboneNodeHitId(node),
        worldPoint: [node.x, node.y, node.z]
      };
      if (held !== undefined) {
        held.marker.position.set(node.x, node.y, BACKBONE_DISPLAY_PLANE_Z);
        held.marker.userData = userData;
        held.node = node;
        continue;
      }
      const marker = new THREE.Mesh(
        this.backboneNodeGeometry as THREE.BufferGeometry,
        this.backboneNodeMaterial as THREE.Material
      );
      marker.position.set(node.x, node.y, BACKBONE_DISPLAY_PLANE_Z);
      marker.renderOrder = 21;
      marker.userData = userData;
      this.backbone.add(marker);
      this.backboneMarkers.set(node.id, { marker, node });
    }
    for (const [key, held] of [...this.backboneMarkers]) {
      if (liveNodes.has(key)) continue;
      this.backbone.remove(held.marker);
      this.backboneMarkers.delete(key);
    }
  }

  private disposeGroup(group: THREE.Group): void {
    for (const child of [...group.children]) {
      child.traverse((object) => {
        if (!(object instanceof THREE.Mesh || object instanceof THREE.Line)) {
          return;
        }
        object.geometry.dispose();
        const materials = Array.isArray(object.material)
          ? object.material
          : [object.material];
        for (const material of materials) {
          material.dispose();
        }
      });
      group.remove(child);
    }
  }
}

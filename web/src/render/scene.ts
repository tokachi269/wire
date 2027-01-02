import * as THREE from "three";
export { makeSampledTubeGeometry, WIRE_RADIAL_SEGMENTS } from "./sampledTube";
import type {
  PathPickInfo,
  PoleInfo,
  SceneContentSyncStats,
  SupportNodeInfo,
  VisualModelInstanceInfo
} from "../model";
import type { ChangedSince, SceneChanges, ViewerSnapshot, ViewerStore, VisualPart, WalkStyle } from "../store/viewer";
import type { WorldPoint } from "../store/viewer";
import { GROUND_TILE_CELLS, GROUND_TILE_M, type GroundTileData } from "../ground";
import type { RoadSnapInfo } from "../road";
import { areaHandles } from "../road_areas";
import type { FenceData, SignData } from "../roadside";
import { buildSigns, isPrinted, type SignModels } from "./roadSigns";
import { roadGuideEdges, roadGuideHalfWidth, type MeshNumbers, type RoadCondition, type RoadMeshData, type RoadWearData } from "../road";
import { pierFeet, pierMesh, type RoadPierData } from "../road_piers";
import lidsUrl from "../assets/road/lids.webp";
import lidReliefsUrl from "../assets/road/lids_normal.webp";
import roadAlbedoUrl from "../assets/road/materials/Asphalt025A_2K_Color.webp";
import roadNormalUrl from "../assets/road/materials/Asphalt025A_2K_NormalGL.jpg";
import roadRoughnessUrl from "../assets/road/materials/Asphalt025A_2K_Roughness.webp";
import roadSpecularUrl from "../assets/road/materials/Asphalt025A_2K-JPG_Specular.png";
import {
  type LoadedModelAsset,
  modelAssetCache
} from "./modelAssets";
import { materializeWirePattern } from "./wirePatternAssets";
import type { HouseLot, HouseView } from "../houses";
import { Houses, fetchHouse, type FetchHouse } from "./houses";
import { loadHousePictures } from "./housePatterns";
import { OwnPoles } from "./ownPoles";
import { ServiceLines } from "./serviceLines";
import { tanToEdge, toDrawn, toSeen } from "./panini";
import { readStayBead, StayWires } from "./stayWires";
import { coveredBy } from "../kerb_slopes";
import { drawnSlopes, slopePart, type KerbSlopeModels } from "./kerbSlopeParts";
import { partCoat, ServiceParts, type ServiceModels } from "./serviceParts";
import { Litter } from "./litter";
import { WEATHERS, type WeatherName } from "../daylight";
import { Daylight } from "./sky";
import { Coarser } from "./coarser";
import { Sight } from "./sight";
import { setViewScale } from "./thinWire";
import { samplesTogether, Together } from "./together";
import { drawnFirstAs } from "./standIns";
import { Flight } from "./flight";
import { roadNear, Walker } from "./walker";
import { CameraRig, FIRST_VIEW, Lens, nearFor, wheelZoom, type KeyMoves } from "./cameraRig";
import { GUIDE_COLORS, GuideMarks, GuideSegments, guideBand, guideDots, guideLine, moveGuideLine } from "./guides";
import { WireCells } from "./wireCells";
import { makeSurfaceNoise } from "./surfaceNoise";
import { setAsphaltScan, setLids, setSurfaceNoise, traceOf, TRACES, weathered, type Trace } from "./weathering";
import { colorFromRgba } from "./wireColor";

const POLE_TOP_DIAMETER_M = 0.190;
const POLE_TAPER_RATIO = 75;
export const POLE_RENDER_SIDES = 16;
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
const POLE_HOLD_PX = 12;
/** Less than the camera comes to what it nears, which is to stay in hold. */
const HOLDS_FROM_M = 1.4;
const STEEP = 0.3;
const MIDAIR_NODE = 1;
const DRAFT_DOT_PX: [number, number] = [14, 18];

/** Right, ahead and turn for each key, by where it is on the keyboard. */
const MOUSE_TURN_PER_PX = 0.0022;
const LITTER_LASTS_MS = 5;
const FOLLOWING_LASTS_MS = 2;
const MOUSE_LEAP_PX = 400;
/** Whoever comes this near to a road, and nearer still, wants to stand on it. */
const LANDS_M = { eye: 3.5, road: 8, ahead: 9, off: 1 };
/** How high above the walk the view goes back to, and how steeply it looks down from there. */
const OVER_M = 35;
const OVER_DOWN = { least: 0.7, most: 1.3 };
/** As wheelZoom() counts it: about two notches, so that a brush of the wheel does not end a walk. */
const LEAVES_AT = 0.35;
const LEAVES_WITHIN_MS = 600;
const MOVE_KEYS: Record<string, [number, number, number]> = {
  KeyW: [0, 1, 0], ArrowUp: [0, 1, 0],
  KeyS: [0, -1, 0], ArrowDown: [0, -1, 0],
  KeyA: [-1, 0, 0], ArrowLeft: [-1, 0, 0],
  KeyD: [1, 0, 0], ArrowRight: [1, 0, 0],
  KeyQ: [0, 0, -1], KeyE: [0, 0, 1],
  ShiftLeft: [0, 0, 0], ShiftRight: [0, 0, 0]
};

function lifted([x, y, z]: WorldPoint, byM = 0): [number, number, number] {
  return [x, y, z + 0.08 + byM];
}

export function takesKey(target: EventTarget | null, code: string): boolean {
  if (!(target instanceof HTMLElement)) return false;
  if (target instanceof HTMLInputElement && /^(range|checkbox|radio|color|button)$/.test(target.type)) return code.startsWith("Arrow");
  return target.isContentEditable || /^(INPUT|SELECT|TEXTAREA)$/.test(target.tagName);
}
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

const asDrawn = (values: MeshNumbers) => values instanceof Float32Array ? values : new Float32Array(values);

export function makeRoadMeshGeometry(data: {
  vertices: MeshNumbers;
  indices: Uint32Array;
  normals?: MeshNumbers;
  uv0?: MeshNumbers;
  laid?: MeshNumbers;
  besideM?: MeshNumbers;
  materialGroups?: Array<{ material: string; indexStart: number; indexCount: number }>;
}): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  const positions = asDrawn(data.vertices);
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(new THREE.BufferAttribute(data.indices, 1));
  const vertexCount = Math.floor(data.vertices.length / 3);
  if (data.normals !== undefined && data.normals.length === vertexCount * 3) {
    geometry.setAttribute("normal", new THREE.BufferAttribute(asDrawn(data.normals), 3));
  } else {
    geometry.computeVertexNormals();
  }
  if (data.uv0 !== undefined && data.uv0.length === vertexCount * 2) {
    geometry.setAttribute("uv", new THREE.BufferAttribute(asDrawn(data.uv0), 2));
    geometry.setAttribute("uv0", geometry.getAttribute("uv"));
  }
  if (data.laid !== undefined) {
    const laid = new THREE.InterleavedBuffer(asDrawn(data.laid), 8);
    geometry.setAttribute("laidFrom", new THREE.InterleavedBufferAttribute(laid, 4, 0));
    geometry.setAttribute("laidTo", new THREE.InterleavedBufferAttribute(laid, 4, 4));
  }
  if (data.besideM !== undefined) {
    // A mesh without the attribute reads 0, so that stands for no wheels.
    geometry.setAttribute("driven", new THREE.BufferAttribute(Float32Array.from(data.besideM, (value) => value < 0 ? 0 : value + 1), 1));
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

/** Without the attribute every vertex reads as 0, which is for what follows from the place. */
export function keepAs(geometry: THREE.BufferGeometry, condition: RoadCondition | undefined): void {
  const kept = condition === undefined ? null : [(condition.laidYears ?? -1) + 1, (condition.dirt ?? -1) + 1];
  const before = geometry.getAttribute("kept");
  if (kept === null ? before === undefined : before?.getX(0) === Math.fround(kept[0]) && before.getY(0) === Math.fround(kept[1])) return;
  if (kept === null) {
    geometry.deleteAttribute("kept");
    return;
  }
  const values = new Float32Array(geometry.getAttribute("position").count * 2);
  for (let at = 0; at < values.length; at += 1) values[at] = kept[at % 2];
  geometry.setAttribute("kept", new THREE.BufferAttribute(values, 2));
}

/** The traces on a road, apart for each of the shaders that draw them. */
export function makeTraceGeometries(data: RoadWearData): Map<Trace, THREE.BufferGeometry> {
  const corners = new Map<Trace, number[]>();
  for (let at = 0; at < data.indices.length; at += 3) {
    const trace = traceOf(data.marks[data.indices[at] * 4 + 2]);
    const own = corners.get(trace) ?? corners.set(trace, []).get(trace)!;
    own.push(data.indices[at], data.indices[at + 1], data.indices[at + 2]);
  }
  return new Map([...corners].map(([trace, own]) => {
    const places = new Int32Array(data.vertices.length / 3).fill(-1);
    const taken: number[] = [];
    const indices = own.map((corner) => places[corner] < 0 ? (places[corner] = taken.push(corner) - 1) : places[corner]);
    const pick = (from: MeshNumbers, size: number) => {
      const picked = new Float32Array(taken.length * size);
      for (let at = 0; at < taken.length; at += 1) for (let part = 0; part < size; part += 1) picked[at * size + part] = from[taken[at] * size + part];
      return picked;
    };
    const geometry = makeRoadMeshGeometry({ vertices: pick(data.vertices, 3), indices: Uint32Array.from(indices), uv0: pick(data.uv0, 2) });
    geometry.setAttribute("mark", new THREE.BufferAttribute(pick(data.marks, 4), 4));
    return [trace, geometry];
  }));
}

export function roadSurfaceColor(material: string): number {
  if (material === "sidewalk") return 0x8a8884;
  if (material === "curb") return 0xa9a8a3;
  if (material === "median") return 0x747b72;
  if (material === "concrete") return 0xa3a29a;
  if (material.startsWith("road_marking")) return 0xf4f3ee;
  return 0x474742;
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
const roadPictures: Array<() => void> = [];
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

function asCanvas({ image }: THREE.Texture): HTMLCanvasElement {
  const { data, width, height } = image as { data: Uint8Array; width: number; height: number };
  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  canvas.getContext("2d")?.putImageData(new ImageData(new Uint8ClampedArray(data), width, height), 0, 0);
  return canvas;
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
  const texture = configureRoadTexture(new THREE.Texture(asCanvas(fallback)), colorSpace);
  texture.flipY = false;
  texture.needsUpdate = true;
  roadPictures.push(() => void roadImageLoader.loadAsync(url).then((image) => {
    // A picture of another size cannot take the place of one already handed over.
    texture.dispose();
    texture.image = image;
    texture.needsUpdate = true;
  }, () => undefined));
  texture.userData.sourceUrl = url;
  return texture;
}

function makeFallbackRoadTextureSet(material: string): RoadTextureSet {
  const color = new THREE.Color(roadSurfaceColor(material)).getRGB({ r: 0, g: 0, b: 0 }, THREE.SRGBColorSpace);
  const albedo = new Uint8Array(64 * 64 * 4);
  const normal = new Uint8Array(64 * 64 * 4);
  const roughness = new Uint8Array(64 * 64 * 4);
  const specular = new Uint8Array(64 * 64 * 4);
  const seed = roadTextureSeed(material);
  const rough = material === "asphalt" ? 171 : material.startsWith("road_marking") ? 190 : 215;
  const spec = material.startsWith("road_marking") ? 80 : material === "asphalt" ? 18 : 35;
  for (let y = 0; y < 64; y += 1) {
    for (let x = 0; x < 64; x += 1) {
      const offset = (y * 64 + x) * 4;
      const mixed = Math.imul((x * 73856093) ^ (y * 19349663) ^ seed, 0x45d9f3b);
      const grain = ((mixed ^ (mixed >>> 16)) & 15) - 7;
      albedo[offset] = Math.max(0, Math.min(255, Math.round(color.r * 255 + grain)));
      albedo[offset + 1] = Math.max(0, Math.min(255, Math.round(color.g * 255 + grain)));
      albedo[offset + 2] = Math.max(0, Math.min(255, Math.round(color.b * 255 + grain)));
      albedo[offset + 3] = 255;

      normal[offset] = 128 + (grain > 0 ? 2 : -2);
      normal[offset + 1] = 128;
      normal[offset + 2] = 255;
      normal[offset + 3] = 255;

      roughness[offset] = roughness[offset + 1] = roughness[offset + 2] =
        Math.max(0, Math.min(255, rough + grain));
      roughness[offset + 3] = 255;

      specular[offset] = specular[offset + 1] = specular[offset + 2] =
        Math.max(0, Math.min(255, spec - grain));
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
  return drawnFirstAs(weathered(new THREE.MeshPhysicalMaterial({
    map: textures.albedo,
    normalMap: textures.normal,
    normalScale: new THREE.Vector2(0.6, 0.6),
    roughnessMap: textures.roughness,
    roughness: 0.9,
    metalness: 0,
    specularIntensity: 1,
    specularIntensityMap: textures.specular
  }), "asphalt"), new THREE.MeshLambertMaterial({ color: new THREE.Color(0.12, 0.116, 0.108) }));
}

/** Until they are here there is nothing in the road where they belong. */
function loadLids(): void {
  const nothing = () => makeDataTexture(new Uint8Array(64 * 64 * 4));
  const sheets = [loadRoadTexture(lidsUrl, THREE.SRGBColorSpace, nothing()), loadRoadTexture(lidReliefsUrl, THREE.NoColorSpace, nothing())] as const;
  setLids(...sheets);
}

let surfaceNoise: Promise<void> | null = null;

function makeTraceMaterial(trace: Trace): THREE.MeshStandardMaterial {
  return weathered(new THREE.MeshStandardMaterial({
    roughness: 0.9,
    transparent: true,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -1
  }), trace);
}

function lineOf(part: VisualPart): Float64Array | null {
  try {
    return materializeWirePattern(part.info, part.samples);
  } catch (error) {
    console.error(`[wire] pattern asset unavailable for ${part.info.partKey}: ${String(error)}`);
    return null;
  }
}

export class WireScene {
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(48, 1, 0.05, 2000);
  private readonly renderer = new THREE.WebGLRenderer({ antialias: false });
  private readonly cameraTarget = new THREE.Vector3(...FIRST_VIEW.at);
  private readonly rig: CameraRig;
  private readonly keysDown = new Set<string>();
  private looksCloser = false;
  private readonly content = new THREE.Group();
  private readonly backbone = new THREE.Group();
  private readonly guide = new THREE.Group();
  private readonly snapPreview = new THREE.Group();
  private readonly road = new THREE.Group();
  private readonly roadTogether = new Together(this.road);
  private readonly traces = new THREE.Group();
  private readonly tracesTogether = new Together(this.traces);
  private readonly roadMaterials = new Map<string, THREE.Material>();
  private readonly stock: THREE.Group;
  private modelsReady = false;
  private houseShaders: { plain: Promise<void>; own: Promise<void> } | null = null;
  private readonly roadPreview = new THREE.Group();
  private readonly roadEditHandles = new THREE.Group();
  private readonly snapPreviewRing = guideDots([0, 0, 0], {
    color: GUIDE_COLORS.hold, sizePx: [26, 40], sizeM: 1.2, ring: true, order: 60
  });
  private readonly groundGrid = new THREE.Group();
  private readonly ground = new THREE.Group();
  private readonly fences = new THREE.Group();
  private readonly fencesTogether = new Together(this.fences);
  private readonly fittings = new THREE.Group();
  private readonly sight = new Sight();
  private readonly outlook = { sight: this.sight, coarser: new Coarser() };
  private readonly fittingsTogether = new Together(this.fittings, this.outlook);
  /** To look through all there is for what has changed would take longer, the larger the town. */
  private readonly regrouped = new Set<Together>();
  /** Whether shapes for further away are made; they come after all that is seen first. */
  private coarsening = false;
  private readonly fenceBlockMaterial = weathered(
    new THREE.MeshStandardMaterial({ color: 0xa5a49e, roughness: 0.95 }), "block");
  private readonly fenceMeshMaterial = drawnFirstAs(weathered(new THREE.MeshStandardMaterial({
    color: 0xa9aeab, roughness: 0.5, metalness: 0.3, transparent: true, depthWrite: false
  }), "wire_mesh"), new THREE.MeshLambertMaterial({ color: 0xa9aeab, transparent: true, opacity: 0.1, depthWrite: false }));
  private drawnFences: FenceData[] | null = null;
  private drawnHouses: readonly HouseLot[] = [];
  private stoodWith: ReadonlySet<string> | null = null;
  private housesCome = 0;
  private coveredHouses: ReadonlySet<string> = new Set();
  private readonly signs = new THREE.Group();
  private drawnSigns: SignData[] = [];
  private fenceDrawn = new Map<FenceData, THREE.Mesh[]>();
  private readonly wallMaterial = weathered(
    new THREE.MeshStandardMaterial({ color: 0xa3a29a, roughness: 0.95 }), "concrete");
  private readonly groundMaterial = drawnFirstAs(
    weathered(new THREE.MeshStandardMaterial({ roughness: 1 }), "grass"),
    new THREE.MeshLambertMaterial({ color: new THREE.Color(0.115, 0.122, 0.055) }));
  private readonly gridMaterial = new THREE.LineBasicMaterial({
    color: 0xdfe6d8, transparent: true, opacity: 0.09, depthWrite: false
  });
  private bareAround: string | null = null;
  private readonly bareGround = new THREE.Mesh(new THREE.BufferGeometry(), this.groundMaterial);
  private readonly groundRing = guideLine(new Float32Array((GROUND_RING_POINTS + 1) * 3), {
    color: GUIDE_COLORS.hold, widthPx: 2.5, order: 61
  });
  private groundTiles: GroundTileData[] | null = null;
  private bareGrid: THREE.LineSegments | null = null;
  private groundDrawn = new Map<GroundTileData, { meshes: THREE.Mesh[]; grid: THREE.LineSegments }>();
  private readonly litter = new Litter(undefined, this.sight);
  private readonly houses = new Houses((file, level) => this.loadHouse(file, level), undefined, this.sight);
  private readonly plainly: Promise<void>;
  private refined: Promise<void> = Promise.resolve();
  private modelStock = new THREE.Group();
  private signModels: SignModels = new Map();
  private services = new ServiceLines();
  private readonly ownPoles = new OwnPoles(this.houses.solid, (file, level) => this.loadHouse(file, level));
  private stays = new StayWires(null);
  private slopes = new ServiceParts(new Map());
  private drawnSlopes: ViewerSnapshot["kerbSlopes"] | null = null;
  private drawnStays: ViewerSnapshot["stays"] | null = null;
  private drawnServices: ViewerSnapshot["services"] | null = null;
  private readonly daylight: Daylight;
  private weather: WeatherName | null = null;
  private panini = false;
  /** Who goes through the town, and where the view was before. */
  private walk: { walker: Walker; aboveM: number; down: number } | null = null;
  private readonly lens = new Lens();
  private flight: Flight | null = null;
  /** Where the wheel was led to when it set off a walk. */
  private landsAt: THREE.Vector3 | null = null;
  private leaving = { amount: 0, ms: 0 };
  private mouseLetGo = false;
  private disposed = false;
  private readonly unsubscribe: () => void;
  private frame = 0;
  private resizeObserver: ResizeObserver | null = null;
  private detachInput: (() => void) | null = null;
  private snapshot: ViewerSnapshot | null = null;
  private lastFrameTime: number | null = null;
  private heldPickTargets: PickTargets | null = null;
  private readonly backboneLines = new GuideSegments({ color: GUIDE_COLORS.laid, widthPx: 2.5, opacity: 0.85, order: 20 });
  private readonly backboneMarks = new GuideMarks({ color: GUIDE_COLORS.laid, sizePx: [7, 14], sizeM: 0.7, order: 22 });
  private readonly drawnEdges = new Map<string, [SupportNodeInfo, SupportNodeInfo]>();
  private readonly drawnNodes = new Map<string, SupportNodeInfo>();
  private readonly footByNode = new WeakMap<SupportNodeInfo, THREE.Vector3>();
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
  private brokenLines: ViewerSnapshot["roadside"]["brokenLines"] | null = null;
  private patches: ViewerSnapshot["roadside"]["patches"] | null = null;
  private roadDrawn = new Map<RoadMeshData | RoadWearData, readonly THREE.Mesh[]>();
  private roadPiers: RoadPierData[] | null = null;
  private piersDrawn = new Map<RoadPierData, { feet: string; mesh: THREE.Mesh }>();
  private cameraFov: number | null = null;
  private readonly drawnWires = new Map<string, VisualPart>();
  private readonly wireCells = new WireCells();
  private readonly modelObjects = new Map<string, {
    modelKey: string;
    version: string;
  }>();
  private readonly modelBatches = new Map<string, ModelBatch>();
  private readonly pendingModelKeys = new Set<string>();
  private readonly modeledPoles = new Map<string, Set<string>>();
  private drawnPoles: ViewerSnapshot["poles"] | null = null;
  private synced: {
    changes: SceneChanges;
    parts: ViewerSnapshot["parts"];
    models: ViewerSnapshot["models"];
    revision: number;
  } | null = null;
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
    private readonly onWalk?: (style: WalkStyle | null) => void,
    private readonly onHousesCome?: (coming: number) => void
  ) {
    Together.numbered = this.renderer.extensions.has("WEBGL_multi_draw");
    this.backbone.add(this.backboneLines.object, this.backboneMarks.object);
    this.scene.add(this.backbone);
    this.scene.add(this.content);
    this.content.add(this.wireCells.group, this.fittingsTogether.group);
    this.scene.add(this.guide);
    this.scene.add(this.snapPreview);
    this.scene.add(this.roadTogether.group, this.tracesTogether.group);
    this.stock = this.makeStock();
    this.scene.add(this.litter.group, this.houses.group, this.ownPoles.group, this.services.group, this.stays.group);
    this.scene.add(this.roadPreview);
    this.scene.add(this.roadEditHandles);
    this.snapPreview.add(this.snapPreviewRing);
    this.snapPreview.visible = false;
    this.daylight = new Daylight(this.renderer, this.scene, this.camera);

    this.bareGround.position.z = BARE_GROUND_Z;
    this.bareGround.receiveShadow = true;
    this.scene.add(this.bareGround);
    this.scene.add(this.groundGrid);
    this.scene.add(this.ground);
    this.scene.add(this.fencesTogether.group);
    this.scene.add(this.signs);
    this.groundRing.visible = false;
    this.scene.add(this.groundRing);

    this.camera.up.set(0, 0, 1);
    this.camera.position.set(...FIRST_VIEW.eye);
    this.rig = new CameraRig(this.camera, this.cameraTarget, (x, y) => this.groundAccess?.heightAt(x, y) ?? 0);
    this.unsubscribe = this.store.value.subscribe((snapshot) => this.applySnapshot(snapshot));
    this.plainly = this.prepare();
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
      anchor: THREE.Vector3 | null;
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
      if (event.button > 2) return;
      this.renderer.domElement.focus();
      this.clearSnapPreview();
      if (document.pointerLockElement === canvas) return;
      if (this.walk !== null && event.pointerType === "mouse") this.holdMouse();
      if (this.walk === null && event.pointerType === "mouse" && event.button === 0) {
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
      const mode = event.button === 2 || (event.button === 1 && event.shiftKey)
        ? "pan"
        : event.button === 1 && event.ctrlKey ? "dolly" : "orbit";
      pointerDown = {
        x: event.clientX,
        y: event.clientY,
        startX: event.clientX,
        startY: event.clientY,
        button: event.button,
        mode,
        moved: false,
        anchor: this.anchorAt(event.clientX, event.clientY)
      };
      event.preventDefault();
      this.renderer.domElement.setPointerCapture(event.pointerId);
    };
    const onPointerMove = (event: PointerEvent) => {
      if (document.pointerLockElement === canvas) {
        // Now and then a browser reports a leap across the screen that no hand made.
        if (this.walk === null || Math.hypot(event.movementX, event.movementY) > MOUSE_LEAP_PX) return;
        const perPx = MOUSE_TURN_PER_PX / this.lens.times;
        this.walk.walker.look(-event.movementX * perPx, -event.movementY * perPx);
        return;
      }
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
          const anchor = this.walk === null ? this.anchorAt(pinch.centerX, pinch.centerY) : null;
          this.zoom(-Math.log(next.distance / pinch.distance), anchor);
          if (this.walk === null) this.rig.grab(anchor, this.goalRay(next.centerX, next.centerY),
            next.centerX - pinch.centerX, next.centerY - pinch.centerY, canvas.clientHeight);
        }
        pinch = next;
        event.preventDefault();
        return;
      }
      if (pointerDown === null) {
        if (event.pointerType === "mouse" && this.walk === null) {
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
      if (this.walk !== null) {
        const perPx = THREE.MathUtils.degToRad(this.camera.fov) / canvas.clientHeight;
        this.walk.walker.look(dx * perPx, dy * perPx);
        event.preventDefault();
        return;
      }
      canvas.style.cursor = pointerDown.mode === "orbit" ? "move" : "grabbing";
      if (pointerDown.mode === "orbit") this.rig.orbit(dx / this.lens.times, dy / this.lens.times, pointerDown.anchor);
      if (pointerDown.mode === "pan") {
        this.rig.grab(pointerDown.anchor, this.goalRay(event.clientX, event.clientY), dx, dy, canvas.clientHeight);
      }
      if (pointerDown.mode === "dolly") this.zoom(dy * 0.01, pointerDown.anchor);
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
      canvas.style.cursor = "";
      if (finished?.button === 2 && !finished.moved && this.walk === null) this.onContextAction();
      activePointers.delete(event.pointerId);
      pinch = activePointers.size >= 2 ? currentPinch() : null;
      if (finished !== null && event.button === 0 && !finished.moved && this.walk === null) {
        this.addGroundPoint(event);
        if (this.snapshot?.activeTool === "ground") this.groundAccess?.endStroke();
      }
      pointerDown = null;
      roadHandleDrag = null;
    };
    const onPointerCancel = () => {
      canvas.style.cursor = "";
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
      if (this.walk !== null) return;
      // The right button drags the view, so its click is told on the way up.
      if (event.button !== 2 || (event as PointerEvent).pointerType === "touch") this.onContextAction();
    };
    let wheel: { x: number; y: number; ms: number; anchor: THREE.Vector3 | null } | null = null;
    const onWheel = (event: WheelEvent) => {
      event.preventDefault();
      if (this.walk !== null) {
        this.zoom(wheelZoom(event), null);
        return;
      }
      const [x, y, now] = [event.clientX, event.clientY, performance.now()];
      // A wheel turns many times a second, and what it has hold of stays under the pointer.
      if (wheel === null || Math.hypot(wheel.x - x, wheel.y - y) > 2 || now - wheel.ms > 400) wheel = { x, y, ms: now, anchor: this.anchorAt(x, y) };
      wheel.ms = now;
      this.zoom(wheelZoom(event), wheel.anchor);
    };
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.ctrlKey || event.metaKey || event.altKey || event.isComposing || takesKey(event.target, event.code)) return;
      // Beside the view it goes on to the next button, as on any page.
      if (event.code === "Tab" && (this.walk !== null || canvas.matches(":hover") || document.activeElement === canvas)) {
        event.preventDefault();
        this.looksCloser = true;
        return;
      }
      if (event.code === "KeyM" && this.walk !== null && !event.repeat) {
        event.preventDefault();
        if (document.pointerLockElement === canvas) this.letMouseGo();
        else this.holdMouse();
        return;
      }
      if (!(event.code in MOVE_KEYS)) return;
      event.preventDefault();
      this.keysDown.add(event.code);
    };
    const onKeyUp = (event: KeyboardEvent) => {
      this.keysDown.delete(event.code);
      if (event.code === "Tab") this.looksCloser = false;
    };
    const releaseKeys = () => {
      this.keysDown.clear();
      this.looksCloser = false;
    };
    // The browser takes the Esc that lets go of the mouse for itself. It lets go by itself too where another window comes up.
    const onMouseHeld = () => {
      if (document.pointerLockElement === canvas || this.walk === null) return;
      if (this.mouseLetGo) this.mouseLetGo = false;
      else setTimeout(() => {
        if (this.walk !== null && document.hasFocus() && document.pointerLockElement !== canvas) this.onWalk?.(null);
      }, 50);
    };
    const onRestored = () => {
      if (this.weather !== null) this.daylight.setWeather(WEATHERS[this.weather]);
      this.houses.drawAgain();
      this.ownPoles.drawAgain();
    };
    canvas.addEventListener("pointerdown", onPointerDown);
    canvas.addEventListener("pointermove", onPointerMove);
    canvas.addEventListener("pointerleave", onPointerCancel);
    canvas.addEventListener("pointerup", onPointerUp);
    canvas.addEventListener("pointercancel", onPointerCancel);
    canvas.addEventListener("contextmenu", onContextMenu);
    canvas.addEventListener("wheel", onWheel, { passive: false });
    // After the listener of three.js, which makes the card ready first.
    canvas.addEventListener("webglcontextrestored", onRestored);
    document.addEventListener("pointerlockchange", onMouseHeld);
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    window.addEventListener("blur", releaseKeys);
    this.detachInput = () => {
      document.removeEventListener("pointerlockchange", onMouseHeld);
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      window.removeEventListener("blur", releaseKeys);
      canvas.removeEventListener("pointerdown", onPointerDown);
      canvas.removeEventListener("pointermove", onPointerMove);
      canvas.removeEventListener("pointerleave", onPointerCancel);
      canvas.removeEventListener("pointerup", onPointerUp);
      canvas.removeEventListener("pointercancel", onPointerCancel);
      canvas.removeEventListener("contextmenu", onContextMenu);
      canvas.removeEventListener("wheel", onWheel);
      canvas.removeEventListener("webglcontextrestored", onRestored);
    };
    this.resizeObserver = new ResizeObserver(() => this.resize(host));
    this.resizeObserver.observe(host);
    this.resize(host);
    this.litter.update(this.camera.position);
    void this.plainly.then(() => {
      if (!this.disposed) this.frame = requestAnimationFrame(this.animate);
    });
  }

  /** The models come after the view, and what was already laid without them is drawn again. */
  async useModels(signModels: SignModels, serviceModels: ServiceModels, slopeModels: KerbSlopeModels): Promise<void> {
    this.modelStock = this.makeModelStock(signModels);
    const [held] = [...serviceModels.values()].flat();
    if (held !== undefined) this.modelStock.add(samplesTogether([new THREE.Mesh(held, partCoat())]));
    for (const [shape, coat] of slopeModels.coats) this.modelStock.add(new THREE.InstancedMesh(shape, coat, 1));
    await this.plainly;
    if (this.disposed) return;
    await this.daylight.translatePlainly(this.modelStock).catch(() => undefined);
    // The renderer waits for ever on the shader of a material disposed of meanwhile.
    if (this.disposed) return;
    this.services.dispose();
    this.stays.dispose();
    this.services.group.removeFromParent();
    this.stays.group.removeFromParent();
    this.signModels = signModels;
    this.services = new ServiceLines(serviceModels, this.outlook);
    const bead = modelAssetCache.loadedModel("strain_bead");
    this.stays = new StayWires(bead === null ? null : readStayBead(bead.source));
    this.slopes.dispose();
    this.slopes.group.removeFromParent();
    this.slopes = drawnSlopes(slopeModels);
    this.drawnSlopes = null;
    this.scene.add(this.services.group, this.stays.group, this.slopes.group);
    this.drawnSigns = [];
    this.drawnServices = null;
    this.stoodWith = null;
    this.drawnStays = null;
    this.modelsReady = true;
    if (this.snapshot !== null) this.applySnapshot(this.snapshot);
  }

  /** Where making a shader stops the view, what is still to be seen goes before how it looks. */
  makeShadersAfter(standing: Promise<void>): void {
    this.daylight.makeShadersAfter(standing);
  }

  /** The pictures of the roads weigh more than all else together, and what refines the view can wait for the rest. */
  loadTheRest(): void {
    loadLids();
    for (const load of roadPictures.splice(0)) load();
    this.refined = this.refine();
  }

  /** What was drawn plainly gets its own look, the heaviest shaders last. */
  private async refine(): Promise<void> {
    await this.plainly;
    await (surfaceNoise ??= makeSurfaceNoise().then(setSurfaceNoise));
    const translate = async (things: THREE.Object3D) => {
      if (!this.disposed) await this.daylight.translate(things).catch(() => undefined);
    };
    await Promise.all([this.stock, this.scene, this.modelStock].map(translate));
    this.daylight.allTranslated();
    if (!this.disposed) await this.daylight.darkenCorners().catch(() => undefined);
    await translate(samplesTogether(TRACES.map((trace) => new THREE.Mesh(new THREE.PlaneGeometry(), this.roadMaterial(trace)))));
    if (!this.disposed) this.scene.add(this.tracesTogether.group);
    this.coarsening = true;
    await this.coarsen();
  }

  private async coarsen(): Promise<void> {
    const shapes = [...this.fittings.children.map((mesh) => (mesh as THREE.Mesh).geometry), ...this.services.shapes];
    if (!await this.outlook.coarser.make(shapes) || this.disposed) return;
    this.fittingsTogether.pack();
    this.regrouped.add(this.fittingsTogether);
    this.services.regroup();
  }

  /** What the first view is drawn with. It needs neither a place on the page nor anything of the world. */
  private async prepare(): Promise<void> {
    this.scene.remove(this.tracesTogether.group);
    this.daylight.translateLight(this.shadowStock());
    await Promise.all([this.scene, this.stock].map((things) => this.daylight.translatePlainly(things).catch(() => undefined)));
  }

  /** One of each thing a street can hold, so that drawing the first of its kind does not stop the view. */
  private makeStock(): THREE.Group {
    const stock = new THREE.Group();
    const shape = new THREE.PlaneGeometry();
    const flat = ["asphalt", "road_marking", "curb", "concrete", "paving"].map((name) => this.roadMaterial(name));
    stock.add(new THREE.Mesh(shape, this.wallMaterial), new THREE.Mesh(shape, this.groundMaterial));
    stock.add(samplesTogether([...flat, this.fenceBlockMaterial, this.fenceMeshMaterial].map((material) => new THREE.Mesh(shape, material))));
    stock.add(...this.houses.plain.samples(), ...this.litter.samples());
    stock.add(this.wireCells.sample());
    return stock;
  }

  /** One of each way things stand in the light; the browser keeps only so many shaders for the next visit. */
  private shadowStock(): THREE.Group {
    const stock = new THREE.Group();
    const shape = new THREE.PlaneGeometry();
    const front = new THREE.MeshStandardMaterial();
    const both = new THREE.MeshStandardMaterial({ side: THREE.DoubleSide });
    const cut = new THREE.MeshStandardMaterial({ side: THREE.DoubleSide, map: new THREE.Texture(), alphaToCoverage: true });
    const printed = new THREE.MeshStandardMaterial({ map: new THREE.Texture() });
    const coloured = [both, cut, printed.clone()].map((material) => new THREE.InstancedMesh(shape, material, 1));
    for (const mesh of coloured) mesh.setColorAt(0, new THREE.Color());
    stock.add(new THREE.Mesh(shape, front), new THREE.InstancedMesh(shape, printed, 1), ...coloured,
      samplesTogether([...[front, both, cut].map((material) => new THREE.Mesh(shape, material)), this.houses.plants.sample(shape)]));
    stock.add(this.wireCells.sample());
    stock.traverse((thing) => {
      thing.castShadow = true;
      thing.frustumCulled = false;
    });
    return stock;
  }

  /** The shaders of built houses take many times as long as all others, and many a page shows none. */
  private loadHouse: FetchHouse = async (file, level) => {
    this.houseShaders ??= this.translateHouses();
    const [house] = await Promise.all([fetchHouse(file, level), level === "mesh" || level === "plant" || level === "sparse" ? this.houseShaders.own : this.houseShaders.plain]);
    return house;
  };

  private translateHouses(): { plain: Promise<void>; own: Promise<void> } {
    const { solid, fine, clear, plants } = this.houses;
    const shape = new THREE.PlaneGeometry();
    const large = new THREE.Group().add(...[solid, clear].map((material) => new THREE.Mesh(shape, material)));
    const all = new THREE.Group().add(large, new THREE.Mesh(shape, fine), samplesTogether([plants.sample(shape)]));
    const plain = this.plainly.then(() => this.disposed ? undefined : this.daylight.translateLatePlainly(large)).catch(() => undefined);
    const own = Promise.all([plain, this.refined, loadHousePictures()])
      .then(() => this.disposed ? undefined : this.daylight.translate(all)).catch(() => undefined);
    return { plain, own };
  }

  private makeModelStock(signModels: SignModels): THREE.Group {
    const stock = new THREE.Group();
    const fitted = new Map<THREE.Material | THREE.Material[], THREE.BufferGeometry>();
    for (const asset of modelAssetCache.loadedModels()) {
      for (const { geometry, material } of this.modelMeshSources(asset)) fitted.set(material, geometry);
    }
    stock.add(samplesTogether([...fitted].map(([material, geometry]) => new THREE.InstancedMesh(geometry, material, 1))));
    for (const { geometry, material } of [...signModels.values()].flat()) {
      const mesh = new THREE.InstancedMesh(geometry, material, 1);
      if (isPrinted(material as THREE.Material)) mesh.setColorAt(0, new THREE.Color());
      stock.add(mesh);
    }
    return stock;
  }

  dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.frame);
    this.resizeObserver?.disconnect();
    this.detachInput?.();
    this.unsubscribe();
    this.wireCells.dispose();
    for (const batch of this.modelBatches.values()) this.disposeModelBatch(batch);
    for (const item of this.poleMeshes.values()) this.disposePoleObject(item);
    this.drawnWires.clear();
    this.modelObjects.clear();
    this.modelBatches.clear();
    this.poleMeshes.clear();
    this.backboneLines.dispose();
    this.backboneMarks.dispose();
    this.disposeGroup(this.guide);
    this.disposeGroup(this.snapPreview);
    for (const together of [this.roadTogether, this.tracesTogether, this.fencesTogether, this.fittingsTogether]) together.dispose();
    this.disposeGroup(this.road);
    this.disposeGroup(this.traces);
    this.disposeGroup(this.roadPreview);
    this.disposeGroup(this.roadEditHandles);
    this.disposeGroup(this.ground);
    this.disposeGroup(this.fences);
    this.disposeGroup(this.signs);
    this.disposeGroup(this.groundGrid);
    this.bareGround.geometry.dispose();
    this.disposeGroup(this.groundRing);
    for (const material of this.roadMaterials.values()) material.dispose();
    this.litter.dispose();
    this.ownPoles.dispose();
    this.houses.dispose();
    this.services.dispose();
    this.stays.dispose();
    this.slopes.dispose();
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
    setViewScale(this.camera, height, this.renderer.getPixelRatio());
  }

  private addGroundPoint(event: PointerEvent): void {
    const backboneHit = this.snapshot?.activeTool === "wire" && !this.picksRoadside()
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
      this.rig.lookAt(new THREE.Vector3(...hit));
      return;
    }
    this.onGroundClick(hit);
  }

  // From afar, depth cannot tell a gutter from the ground a few millimetres
  // below it unless the near plane moves out as well.
  private keepDepthFine(): void {
    const { x, y, z } = this.camera.position;
    const near = nearFor(z - (this.groundAccess?.heightAt(x, y) ?? 0));
    if (Math.abs(near - this.camera.near) < this.camera.near * 0.1) return;
    this.camera.near = near;
    this.camera.updateProjectionMatrix();
  }

  private picksRoadside(): boolean {
    if (this.snapshot?.activeTool === "wire") return this.snapshot.wireOperation === "along-road";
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
    const positions: number[] = [];
    for (let index = 0; index <= GROUND_RING_POINTS; index += 1) {
      const angle = (index / GROUND_RING_POINTS) * Math.PI * 2;
      const x = centre[0] + Math.cos(angle) * this.snapshot.ground.radiusM;
      const y = centre[1] + Math.sin(angle) * this.snapshot.ground.radiusM;
      positions.push(x, y, (this.groundAccess?.heightAt(x, y) ?? 0) + 0.05);
    }
    moveGuideLine(this.groundRing, positions);
  }

  private pointerFromClient(clientX: number, clientY: number): THREE.Vector2 {
    const bounds = this.renderer.domElement.getBoundingClientRect();
    const seen = new THREE.Vector2(
      ((clientX - bounds.left) / bounds.width) * 2 - 1,
      -((clientY - bounds.top) / bounds.height) * 2 + 1
    );
    return this.panini ? toDrawn(seen, tanToEdge(this.camera)) : seen;
  }

  private goalRay(clientX: number, clientY: number): THREE.Ray {
    const ray = new THREE.Raycaster();
    ray.setFromCamera(this.pointerFromClient(clientX, clientY), this.rig.goal);
    return ray.ray;
  }

  /** What the pointer has hold of when it moves the view: a pole, whatever else is drawn there, or the ground. */
  private anchorAt(clientX: number, clientY: number): THREE.Vector3 | null {
    const { origin, direction } = this.goalRay(clientX, clientY);
    const from = Math.max(this.rig.goal.position.distanceTo(this.cameraTarget), this.rig.aboveGround());
    const hit = this.groundAccess?.pick(origin.toArray(), direction.toArray(), 0) ?? null;
    const level = new THREE.Vector3();
    const ground = hit !== null
      ? new THREE.Vector3(...hit)
      : new THREE.Ray(origin, direction).intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), level);
    const seen = this.pointerFromClient(clientX, clientY);
    const drawn = this.daylight.drawnAt(seen.x, seen.y);
    // A leaf or a wall right at the lens would have the view move by as little as it is away.
    let anchor = drawn !== null && origin.distanceTo(drawn) > HOLDS_FROM_M ? drawn : ground;
    let nearest = anchor === null ? Infinity : origin.distanceTo(anchor);
    const perPx = 2 * Math.tan(THREE.MathUtils.degToRad(this.rig.goal.fov) / 2) /
      Math.max(1, this.renderer.domElement.clientHeight);
    const onRay = new THREE.Vector3();
    const onPole = new THREE.Vector3();
    const ray = new THREE.Ray(origin, direction);
    if (this.snapshot !== null) {
      for (const [base, top] of this.pickTargets(this.snapshot.supportNodes, this.snapshot.poles).axisByPoleId.values()) {
        const apart = Math.sqrt(ray.distanceSqToSegment(base, top, onRay, onPole));
        const away = origin.distanceTo(onRay);
        if (away >= nearest || away < HOLDS_FROM_M || apart > perPx * away * POLE_HOLD_PX) continue;
        nearest = away;
        anchor = onPole.clone();
      }
    }
    // Near the horizon the ground is too far off to turn about.
    return anchor !== null && nearest <= Math.max(60, from * 4) ? anchor : null;
  }

  private keyMoves(): KeyMoves {
    const moves: KeyMoves = {
      right: 0, ahead: 0, turn: 0, fast: this.keysDown.has("ShiftLeft") || this.keysDown.has("ShiftRight")
    };
    if (this.snapshot?.walkAhead === true) moves.ahead += 1;
    for (const code of this.keysDown) {
      const [right, ahead, turn] = MOVE_KEYS[code];
      // With one hand on the arrows a walker has to be able to turn.
      const turns = this.walk !== null && code.startsWith("Arrow");
      moves.right += turns ? 0 : right;
      moves.ahead += ahead;
      moves.turn += (turns ? right : turn) / this.lens.times;
    }
    return moves;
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

  /** Where the path is shown: at the foot of a pole, or on the ground below a point in mid-air. */
  private footOf(node: SupportNodeInfo): THREE.Vector3 {
    let foot = this.footByNode.get(node);
    if (foot === undefined) {
      foot = new THREE.Vector3(node.x, node.y, node.kind === MIDAIR_NODE ? this.groundHeight(node.x, node.y) : node.z);
      this.footByNode.set(node, foot);
    }
    return foot;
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
      const screenPoint = this.projectToCanvas(this.footOf(node), bounds);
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
      const screenA = this.projectToCanvas(this.footOf(nodeA), bounds);
      const screenB = this.projectToCanvas(this.footOf(nodeB), bounds);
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

  /** Steeply from above there is no way it looks, and all around counts. */
  viewFromAbove(): HouseView {
    const { x, y } = this.camera.getWorldDirection(new THREE.Vector3());
    const level = Math.hypot(x, y);
    return {
      at: [this.camera.position.x, this.camera.position.y],
      toward: level < STEEP ? [1, 0] : [x / level, y / level],
      wide: level < STEEP ? Math.PI : Math.min(Math.PI, Math.atan(tanToEdge(this.camera)) + 0.1)
    };
  }

  private projectToCanvas(point: THREE.Vector3, bounds: DOMRect): THREE.Vector2 | null {
    const projected = point.clone().project(this.camera);
    if (projected.z < -1 || projected.z > 1) return null;
    const drawn = new THREE.Vector2(projected.x, projected.y);
    const at = this.panini ? toSeen(drawn, tanToEdge(this.camera)) : drawn;
    return new THREE.Vector2(((at.x + 1) * 0.5) * bounds.width, ((1 - at.y) * 0.5) * bounds.height);
  }

  /** Lets someone walk from the middle of the view, or takes the view back up to where it was, above them. */
  private setWalking(style: WalkStyle | null): void {
    if (style === (this.walk?.walker.style ?? null)) return;
    if (style === null) {
      const { walker, aboveM, down } = this.walk!;
      const at = walker.at;
      this.walk = null;
      if (document.pointerLockElement === this.renderer.domElement) document.exitPointerLock();
      const over = at.clone().addScaledVector(walker.facing, -aboveM / Math.tan(down)).add(new THREE.Vector3(0, 0, aboveM));
      this.flight = new Flight(this.camera, this.cameraTarget, () => this.rig.place(over, at));
      return;
    }
    const walker = new Walker(style, () => ({
      roads: this.snapshot?.road.scene.centerlineSegments ?? [],
      lots: this.snapshot?.houses.lots ?? [],
      groundAt: (x, y) => this.groundAccess?.heightAt(x, y) ?? 0,
      footingOf: (lot) => this.houses.footingOf(lot)
    }));
    if (this.walk !== null) {
      walker.follow(this.walk.walker);
      this.walk = { ...this.walk, walker };
      return;
    }
    this.clearSnapPreview();
    const looking = this.camera.getWorldDirection(new THREE.Vector3());
    if (this.landsAt === null) walker.start(this.cameraTarget, looking);
    else walker.startAt(this.landsAt, looking);
    this.landsAt = null;
    this.leaving.amount = 0;
    this.walk = {
      walker, aboveM: Math.max(OVER_M, this.rig.aboveGround()),
      down: THREE.MathUtils.clamp(Math.asin(-looking.z), OVER_DOWN.least, OVER_DOWN.most)
    };
    this.flight = new Flight(this.camera, this.cameraTarget, () =>
      walker.update({ right: 0, ahead: 0, turn: 0, fast: false }, 0, this.camera, this.cameraTarget));
    if (window.matchMedia("(hover: hover) and (pointer: fine)").matches) this.holdMouse();
  }

  /** Nearer, as far as onto the road and into a walk, and out of that again. */
  private zoom(amount: number, anchor: THREE.Vector3 | null): void {
    if (this.walk !== null) {
      const now = performance.now();
      const before = now - this.leaving.ms < LEAVES_WITHIN_MS ? this.leaving.amount : 0;
      this.leaving = { amount: Math.max(0, before + amount), ms: now };
      if (this.leaving.amount > LEAVES_AT) this.onWalk?.(null);
      return;
    }
    this.rig.zoom(amount, anchor);
    if (amount >= 0 || anchor === null || this.snapshot === null || this.snapshot.pathPoints.length > 0) return;
    const { position } = this.rig.goal;
    if (position.z - anchor.z > LANDS_M.eye || position.distanceTo(anchor) > LANDS_M.ahead) return;
    const road = roadNear(this.snapshot.road.scene.centerlineSegments, anchor, LANDS_M.road);
    if (road === null || Math.abs(road - anchor.z) > LANDS_M.off) return;
    this.landsAt = anchor.clone();
    this.onWalk?.("steady");
    this.landsAt = null;
  }

  private letMouseGo(): void {
    this.mouseLetGo = true;
    document.exitPointerLock();
  }

  /** From here on the mouse turns the head, until Esc lets go of it. */
  private holdMouse(): void {
    const canvas = this.renderer.domElement;
    if (document.pointerLockElement === canvas) return;
    canvas.focus();
    // Older browsers return nothing, and any may refuse: then dragging is left.
    Promise.resolve(canvas.requestPointerLock()).catch(() => undefined);
  }

  private animate = (time: number): void => {
    if (this.lastFrameTime !== null) {
      this.onFrame(time - this.lastFrameTime);
    }
    const seconds = this.lastFrameTime === null ? 0 : Math.min(0.1, (time - this.lastFrameTime) / 1000);
    this.lastFrameTime = time;
    const fov = this.lens.angle(this.cameraFov!, this.looksCloser, seconds);
    if (fov !== this.camera.fov) {
      this.camera.fov = fov;
      this.camera.updateProjectionMatrix();
    }
    this.flight?.land(this.camera, this.cameraTarget);
    if (this.walk !== null) {
      this.walk.walker.update(this.keyMoves(), seconds, this.camera, this.cameraTarget, this.cameraFov!);
    } else {
      if (this.keysDown.size > 0) this.rig.walk(this.keyMoves(), seconds);
      this.rig.update(seconds);
    }
    if (this.flight?.fly(this.camera, this.cameraTarget, seconds) === false) this.flight = null;
    this.keepDepthFine();
    this.followEye();
    const { x, y, z } = this.camera.position;
    this.sight.follow(this.camera, Math.max(0, z - this.groundHeight(x, y)));
    this.houses.see(this.camera.position);
    this.wireCells.see(this.camera.position);
    for (const together of this.regrouped) {
      if (together.update() && together !== this.tracesTogether) this.daylight.stir();
    }
    this.regrouped.clear();
    this.daylight.render(this.cameraTarget);
    this.frame = requestAnimationFrame(this.animate);
  };

  private readonly following: ReadonlyArray<{ apartMs: number; lastMs: number; follow: (eye: THREE.Vector3) => void }> = [
    { apartMs: 180, lastMs: 0, follow: (eye) => this.houses.update(eye, 0) },
    { apartMs: 250, lastMs: 0, follow: () => this.standWithHouses() },
    { apartMs: 250, lastMs: 0, follow: (eye) => this.litter.update(eye, LITTER_LASTS_MS) },
    { apartMs: 0, lastMs: 0, follow: (eye) => this.wireCells.drawMore(eye) },
    { apartMs: 0, lastMs: 0, follow: (eye) => this.services.drawMore(eye) },
    { apartMs: 200, lastMs: 0, follow: (eye) => this.services.update(eye) },
    { apartMs: 200, lastMs: 0, follow: (eye) => this.stays.update(eye) },
    { apartMs: 200, lastMs: 0, follow: (eye) => this.slopes.update(eye) }
  ];

  /**
   * Each lays out anew what is near the eye. At every frame that takes longer than to draw the view, and all
   * of them in one frame would make it stutter, so each waits a while and then for its turn.
   */
  private followEye(): void {
    const from = performance.now();
    for (const one of [...this.following].sort((a, b) => a.lastMs + a.apartMs - b.lastMs - b.apartMs)) {
      if (from - one.lastMs < one.apartMs) continue;
      one.lastMs = from;
      one.follow(this.camera.position);
      if (performance.now() - from > FOLLOWING_LASTS_MS) return;
    }
  }

  private standWithHouses(): void {
    const { standing, coming } = this.houses;
    if (this.stoodWith !== standing) {
      this.stoodWith = standing;
      this.services.standWith(standing);
      this.ownPoles.standWith(standing);
    }
    if (this.housesCome === coming) return;
    this.housesCome = coming;
    this.onHousesCome?.(coming);
  }

  private applySnapshot(snapshot: ViewerSnapshot): void {
    this.snapshot = snapshot;
    this.content.visible = this.modelsReady;
    this.backbone.visible = snapshot.showBackboneOverlay;
    this.guide.visible = snapshot.showPreview;
    this.groundGrid.visible = snapshot.showGroundGrid;

    if (this.cameraFov !== snapshot.cameraFov) {
      this.cameraFov = snapshot.cameraFov;
      this.camera.fov = snapshot.cameraFov;
      this.camera.updateProjectionMatrix();
    }

    if (this.panini !== snapshot.panini) {
      this.panini = snapshot.panini;
      this.daylight.setPanini(snapshot.panini);
    }

    this.setWalking(snapshot.walking);

    if (this.weather !== snapshot.weather) {
      this.weather = snapshot.weather;
      this.daylight.setWeather(WEATHERS[snapshot.weather]);
    }

    const wiresChanged = this.wireContentSourcesChanged(snapshot) && this.syncContent(snapshot);
    if (wiresChanged) {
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

    const { lots, covered } = snapshot.houses;
    if (this.drawnHouses !== lots || this.coveredHouses !== covered) {
      this.drawnHouses = lots;
      this.coveredHouses = covered;
      this.houses.sync(lots, covered);
    }
    this.standWithHouses();
    if (this.drawnServices !== snapshot.services) {
      this.drawnServices = snapshot.services;
      this.services.sync(snapshot.services);
      this.ownPoles.sync(snapshot.services.poles);
    }
    if (wiresChanged) this.daylight.stir();
    if (this.drawnStays !== snapshot.stays) {
      this.drawnStays = snapshot.stays;
      this.stays.sync(snapshot.stays);
    }
    if (this.drawnSlopes !== snapshot.kerbSlopes) {
      this.drawnSlopes = snapshot.kerbSlopes;
      this.slopes.sync(snapshot.kerbSlopes.map(slopePart));
      this.litter.setCovered(coveredBy(snapshot.kerbSlopes));
      this.daylight.stir();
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
      this.roadMarkingMeshes !== snapshot.road.scene.markingMeshes ||
      this.brokenLines !== snapshot.roadside.brokenLines ||
      this.patches !== snapshot.roadside.patches;
    this.patches = snapshot.roadside.patches;
    this.brokenLines = snapshot.roadside.brokenLines;
    this.roadSurfaceMeshes = snapshot.road.scene.surfaceMeshes;
    this.roadMarkingMeshes = snapshot.road.scene.markingMeshes;
    return changed;
  }

  private sceneRoadOverlaySignature(snapshot: ViewerSnapshot): string {
    const arrayKey = (values?: MeshNumbers | Uint32Array) => {
      if (values === undefined || values.length === 0) return "0:0";
      const samples = Math.min(16, values.length);
      let hash = 2166136261;
      for (let i = 0; i < samples; i += 1) {
        const index = Math.floor((i * (values.length - 1)) / Math.max(1, samples - 1));
        hash = Math.imul(hash ^ Math.round(Number(values[index]) * 1000000), 16777619);
      }
      return `${values.length}:${hash >>> 0}`;
    };
    const meshKey = (mesh: { ownerSegmentId: number; material: string; vertices: MeshNumbers; indices: Uint32Array; normals?: MeshNumbers; uv0?: MeshNumbers }) =>
      `${mesh.ownerSegmentId}:${mesh.material}:${arrayKey(mesh.vertices)}:${arrayKey(mesh.indices)}:${arrayKey(mesh.normals)}:${arrayKey(mesh.uv0)}`;
    return [
      ...snapshot.road.previewMeshes.map(meshKey),
      `guide:${snapshot.road.previewState}:` +
        (snapshot.road.previewRequest === null
          ? ""
          : JSON.stringify(snapshot.road.previewRequest)),
      `delete-hover:${snapshot.road.hoveredDeleteSegmentId}`,
      `stretch:${snapshot.activeTool}:${arrayKey(snapshot.roadside.stretch ?? undefined)}`,
      `lane-hover:${snapshot.road.hoveredLaneSegmentId}:${snapshot.road.hoveredLaneId}`,
      `lane-range:${snapshot.road.laneCorridorId}:${snapshot.road.laneEditStage}:` +
        `${snapshot.road.laneTransitionStartSegmentId}:${snapshot.road.laneTransitionStartT}:` +
        `${snapshot.road.laneTransitionCompleteSegmentId}:${snapshot.road.laneTransitionCompleteT}`,
      `edit:${snapshot.activeTool}:${snapshot.road.operation}:${snapshot.road.selectedEditSegmentId}:` +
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
    this.regrouped.add(this.fencesTogether);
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
    this.regrouped.add(this.roadTogether).add(this.tracesTogether);
    const drawn = new Map<RoadMeshData | RoadWearData, readonly THREE.Mesh[]>();
    const draw = (data: RoadMeshData | RoadWearData, make: () => THREE.Mesh | THREE.Mesh[], group = this.road) => {
      const kept = this.roadDrawn.get(data);
      const meshes = kept ?? [make()].flat();
      if (kept === undefined && meshes.length > 0) group.add(...meshes);
      drawn.set(data, meshes);
    };
    for (const data of snapshot.road.scene.surfaceMeshes) {
      draw(data, () => {
        const mesh = new THREE.Mesh(makeRoadMeshGeometry(data), this.roadMaterial(data.material));
        mesh.receiveShadow = true;
        mesh.castShadow = true;
        return mesh;
      });
    }
    const instead = new Map(snapshot.roadside.brokenLines.flatMap(({ whole, broken }) =>
      whole.map((data, index) => [data, index === 0 ? broken : []] as const)));
    for (const data of snapshot.road.scene.markingMeshes.flatMap((whole) => instead.get(whole) ?? [whole])) {
      draw(data, () => {
        const mesh = new THREE.Mesh(makeRoadMeshGeometry(data), this.roadMaterial(data.material, true));
        mesh.receiveShadow = true;
        return mesh;
      });
    }
    this.litter.setRoads(snapshot.road.scene.wearMeshes);
    for (const data of snapshot.road.scene.wearMeshes) draw(data, () => this.makeTraces(data, 0), this.traces);
    for (const data of snapshot.roadside.patches) draw(data, () => this.makeTraces(data, TRACES.length), this.traces);
    const gone = new THREE.Group();
    for (const [data, meshes] of this.roadDrawn) {
      if (!drawn.has(data) && meshes.length > 0) gone.add(...meshes);
    }
    this.disposeGroup(gone);
    this.roadDrawn = drawn;
    const conditions = new Map(snapshot.road.scene.conditions.map((item) => [item.segmentId, item]));
    for (const [data, meshes] of drawn) for (const { geometry } of meshes) keepAs(geometry, conditions.get(data.ownerSegmentId));
  }

  /** Lids lie in what was dug, and all of it under whatever else can be seen through. */
  private makeTraces(data: RoadWearData, above: number): THREE.Mesh[] {
    return [...makeTraceGeometries(data)].map(([trace, geometry]) => {
      const mesh = new THREE.Mesh(geometry, this.roadMaterial(trace));
      mesh.receiveShadow = true;
      mesh.renderOrder = above + TRACES.indexOf(trace) - 2 * TRACES.length;
      return mesh;
    });
  }

  /** One for all meshes of a kind: a change of material costs more than a mesh. */
  private roadMaterial(name: string, onTop = false): THREE.Material {
    const key = `${name} ${onTop}`;
    let material = this.roadMaterials.get(key);
    if (material === undefined) {
      const trace = TRACES.find((one) => one === name);
      material = trace === undefined ? makeRoadSurfaceMaterial(name) : makeTraceMaterial(trace);
      if (onTop) {
        material.polygonOffset = true;
        material.polygonOffsetFactor = -2;
      }
      material.userData.shared = true;
      this.roadMaterials.set(key, material);
    }
    return material;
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
        const mesh = new THREE.Mesh(makeRoadMeshGeometry(pierMesh(pier, feetM)), this.roadMaterial(pier.material));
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
            color: GUIDE_COLORS.remove,
            emissive: 0x7a1808,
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
      const line = guideLine(stretch, {
        color: snapshot.activeTool === "wire" ? GUIDE_COLORS.draft : GUIDE_COLORS.hold, widthPx: 4, order: 80
      });
      line.position.z = 0.05;
      this.roadPreview.add(line);
    }
    if (snapshot.road.operation === "add-lane" &&
        snapshot.road.laneEditStage !== "select") {
      const corridor = snapshot.road.scene.corridors.find(
        (item) => item.id === snapshot.road.laneCorridorId
      );
      if (corridor !== undefined) {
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
            this.roadPreview.add(guideLine(
              [...pointAt(overlapStart).toArray(), ...pointAt(overlapEnd).toArray()],
              { color: GUIDE_COLORS.draft, widthPx: 5, order: 80 }
            ));
          }
          segmentBegin = segmentEnd;
        }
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
      const { previewRequest, scene: { roadLayoutTemplates } } = snapshot.road;
      const onGround = previewRequest.startFollowsGround === true && previewRequest.endFollowsGround === true;
      const [left, right] = roadGuideEdges(
        previewRequest, roadGuideHalfWidth(roadLayoutTemplates, previewRequest.roadLayoutTemplateId)
      ).map((edge) => edge.map(([x, y, z]) =>
        new THREE.Vector3(x, y, 0.08 + ((onGround ? this.groundAccess?.heightAt(x, y) : null) ?? z))));
      if (left.length > 1) {
        this.roadPreview.add(guideBand(left, right, GUIDE_COLORS.draft, 44));
        for (const edge of [left, right]) {
          this.roadPreview.add(guideLine(edge.flatMap((point) => point.toArray()), { color: GUIDE_COLORS.draft, order: 45 }));
        }
        const middle = (index: number) => left[index].clone().lerp(right[index], 0.5).toArray();
        this.roadPreview.add(guideDots([...middle(0), ...middle(left.length - 1)],
          { color: GUIDE_COLORS.draft, sizePx: DRAFT_DOT_PX, order: 48 }));
      }
    }
    for (const lane of snapshot.road.scene.lanePaths) {
      const hovered = lane.segmentId === snapshot.road.hoveredLaneSegmentId &&
        lane.laneId === snapshot.road.hoveredLaneId;
      if (!hovered) continue;
      if (lane.points.length < 6) continue;
      const line = guideLine(lane.points, { color: GUIDE_COLORS.draft, widthPx: 5, order: 80 });
      line.position.z = 0.08;
      this.roadPreview.add(line);
    }
    const handles = this.roadHandles().map((_, index) => this.roadEditHandlePosition(index).toArray());
    const area = snapshot.road.selectedArea !== null;
    if (snapshot.activeTool === "road" && handles.length > 0 && (area || (snapshot.road.operation === "edit" && snapshot.road.selectedEditSegmentId !== 0))) {
      const ends = area ? handles : [handles[0], handles[handles.length - 1]];
      const between = area ? [] : handles.slice(1, -1);
      this.roadEditHandles.add(guideDots(ends.flat(), { color: GUIDE_COLORS.hold, sizePx: [18, 24], order: 70 }));
      if (between.length > 0) {
        this.roadEditHandles.add(guideDots(between.flat(), { color: GUIDE_COLORS.draft, sizePx: [16, 20], order: 70 }));
      }
    }
  }

  private syncContent(snapshot: ViewerSnapshot): boolean {
    const syncStart = performance.now();
    const { parts, models } = this.contentChanges(snapshot);
    let changed = false;
    let rebuilt = 0;
    let removed = 0;
    for (const [key, part] of parts) {
      if (part === null || part.samples.length < 6) {
        this.wireCells.drop(key);
        if (this.drawnWires.delete(key)) removed += 1;
        changed = true;
        continue;
      }
      this.wireCells.put(key, {
        at: [part.samples[0], part.samples[1]],
        line: () => lineOf(part),
        radiusM: THREE.MathUtils.clamp(part.info.wireRadius, 0.003, 0.08),
        ...colorFromRgba(part.info.colorRgba)
      });
      this.drawnWires.set(key, part);
      rebuilt += 1;
      changed = true;
    }
    this.wireCells.update(this.camera.position);

    let modelUpdated = 0;
    let modelRebuilt = 0;
    let modelRemoved = 0;
    let polesChanged = this.drawnPoles !== snapshot.poles || this.poleSupportRender !== snapshot.solidSupportRender;
    const touched = new Set<string>();
    for (const [key, model] of models) {
      const previous = this.modelObjects.get(key);
      const shown = model !== null && !HIDDEN_SUPPORT_DETAIL_MODEL_KEYS.has(model.modelKey);
      if (this.notePoleModel(key, shown)) polesChanged = true;
      if (!shown) {
        if (previous === undefined) continue;
        this.takeModel(previous.modelKey, key);
        touched.add(previous.modelKey);
        this.modelObjects.delete(key);
        modelRemoved += 1;
        continue;
      }
      if (previous !== undefined && previous.modelKey === model.modelKey) {
        if (previous.version === model.contentVersion) continue;
        modelUpdated += 1;
      } else {
        if (modelAssetCache.loadedModel(model.modelKey) === null) {
          this.awaitModel(model.modelKey);
          continue;
        }
        if (previous !== undefined) {
          this.takeModel(previous.modelKey, key);
          touched.add(previous.modelKey);
        }
        modelRebuilt += 1;
      }
      this.modelObjects.set(key, { modelKey: model.modelKey, version: model.contentVersion });
      this.putModel(model);
      touched.add(model.modelKey);
    }
    for (const modelKey of touched) this.settleModelBatch(modelKey);
    if (touched.size > 0) changed = true;

    if (polesChanged && this.syncPolePrimitives(snapshot)) changed = true;
    this.contentSyncStats = {
      syncMs: performance.now() - syncStart,
      total: snapshot.parts.length,
      reused: snapshot.parts.length - rebuilt,
      rebuilt,
      removed,
      modelTotal: this.modelObjects.size,
      modelReused: this.modelObjects.size - modelUpdated - modelRebuilt,
      modelUpdated,
      modelRebuilt,
      modelRemoved
    };
    return changed;
  }

  /** As the bridge tells it where that follows on what is drawn, or else by going through all there is. */
  private contentChanges(snapshot: ViewerSnapshot): Pick<ChangedSince, "parts" | "models"> {
    const { sceneChanges: changes, parts, models } = snapshot;
    const before = this.synced;
    const told = before !== null && before.changes === changes && before.parts === parts && before.models === models
      ? changes?.since(before.revision) ?? null : null;
    this.synced = changes === undefined ? null
      : { changes, parts, models, revision: told?.revision ?? snapshot.sceneRevision };
    if (told !== null) return told;
    const changedParts = new Map<string, VisualPart | null>([...this.drawnWires.keys()].map((key) => [key, null]));
    for (const part of parts) {
      // A part the core did not rebuild arrives as the object it drew before.
      if (this.drawnWires.get(part.info.partKey) === part) changedParts.delete(part.info.partKey);
      else changedParts.set(part.info.partKey, part);
    }
    const changedModels = new Map<string, VisualModelInstanceInfo | null>([...this.modelObjects.keys()].map((key) => [key, null]));
    for (const model of models) changedModels.set(model.stableKey, model);
    return { parts: changedParts, models: changedModels };
  }

  private awaitModel(modelKey: string): void {
    if (this.pendingModelKeys.has(modelKey)) return;
    this.pendingModelKeys.add(modelKey);
    void modelAssetCache.loadModel(modelKey).then(() => {
      this.pendingModelKeys.delete(modelKey);
      this.synced = null;
      if (this.snapshot !== null) this.syncContent(this.snapshot);
    }).catch((error: unknown) => {
      this.pendingModelKeys.delete(modelKey);
      console.error(`[wire] model asset unavailable: ${modelKey}: ${String(error)}`);
    });
  }

  /** Whether the pole has now come to have models of its own, or no longer has any. */
  private notePoleModel(stableKey: string, shown: boolean): boolean {
    if (!stableKey.startsWith("pole:")) return false;
    const separator = stableKey.indexOf(":", 5);
    if (separator <= 5) return false;
    const poleId = stableKey.slice(5, separator);
    let models = this.modeledPoles.get(poleId);
    if (!shown) {
      if (models === undefined || !models.delete(stableKey) || models.size > 0) return false;
      this.modeledPoles.delete(poleId);
      return true;
    }
    const first = models === undefined;
    if (models === undefined) this.modeledPoles.set(poleId, models = new Set());
    models.add(stableKey);
    return first;
  }

  private syncPolePrimitives(snapshot: ViewerSnapshot): boolean {
    let changed = false;
    const nextPoleKeys = new Set<string>();
    // An untouched pole is reused by identity, which says nothing about how it
    // is drawn, so the option is answered for the pass rather than per pole.
    const poleRenderChanged = this.poleSupportRender !== snapshot.solidSupportRender;
    this.poleSupportRender = snapshot.solidSupportRender;
    this.drawnPoles = snapshot.poles;
    for (const pole of snapshot.poles) {
      if (this.modeledPoles.has(pole.id)) continue;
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
    return changed;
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
      this.fittings.add(mesh);
      return mesh;
    });
    if (this.coarsening) void this.coarsen();
    return { meshes, capacity, meshSources, slots: new Map(), free: [], used: 0 };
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

  private putModel(model: VisualModelInstanceInfo): void {
    const asset = modelAssetCache.loadedModel(model.modelKey)!;
    let batch = this.modelBatches.get(model.modelKey);
    if (batch === undefined) this.modelBatches.set(model.modelKey, batch = this.makeModelBatch(asset, 1));
    let slot = batch.slots.get(model.stableKey) ?? batch.free.pop();
    if (slot === undefined) {
      if (batch.used === batch.capacity) this.modelBatches.set(model.modelKey, batch = this.grownModelBatch(batch, asset));
      slot = batch.used;
      batch.used += 1;
    }
    batch.slots.set(model.stableKey, slot);
    this.writeModelMatrix(batch, slot, model);
  }

  private takeModel(modelKey: string, stableKey: string): void {
    const batch = this.modelBatches.get(modelKey)!;
    const slot = batch.slots.get(stableKey)!;
    batch.slots.delete(stableKey);
    batch.free.push(slot);
    this.writeModelMatrix(batch, slot, null);
  }

  private grownModelBatch(batch: ModelBatch, asset: LoadedModelAsset): ModelBatch {
    const grown = { ...batch, ...this.makeModelBatch(asset, batch.capacity), slots: batch.slots, free: batch.free, used: batch.used };
    batch.meshes.forEach((mesh, index) => (grown.meshes[index].instanceMatrix.array as Float32Array).set(mesh.instanceMatrix.array));
    this.disposeModelBatch(batch);
    return grown;
  }

  private settleModelBatch(modelKey: string): void {
    this.regrouped.add(this.fittingsTogether);
    const batch = this.modelBatches.get(modelKey)!;
    if (batch.slots.size === 0) {
      this.disposeModelBatch(batch);
      this.modelBatches.delete(modelKey);
      return;
    }
    for (const mesh of batch.meshes) {
      mesh.count = batch.used;
      mesh.instanceMatrix.needsUpdate = true;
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
    this.regrouped.add(this.fittingsTogether);
    for (const mesh of batch.meshes) {
      this.fittings.remove(mesh);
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
    const heightM = snapshot.poleTemplates.find((item) => item.id === preview.request?.poleTypeId)?.defaultHeight ?? 0;
    const [from, to] = preview.request.points;
    this.guide.add(
      guideLine([...lifted(from), ...lifted(to)], { color: GUIDE_COLORS.draft, widthPx: 4, order: 45 }),
      guideLine([...lifted(from), ...lifted(from, heightM), ...lifted(to, heightM), ...lifted(to)],
        { color: GUIDE_COLORS.draft, widthPx: 2.5, opacity: 0.85, order: 45 }),
      guideDots(lifted(to), { color: GUIDE_COLORS.draft, sizePx: DRAFT_DOT_PX, order: 48 })
    );
  }

  private buildPathGuide(snapshot: ViewerSnapshot): void {
    if (snapshot.pathPoints.length === 0) return;
    const points = snapshot.pathPoints.map((point) => lifted(point));
    if (points.length > 1) {
      this.guide.add(guideLine(points.flat(), { color: GUIDE_COLORS.draft, widthPx: 4, order: 40 }));
    }
    const snapped = points.filter((_, index) => snapshot.pathPointSpecs[index] !== null);
    const loose = points.filter((_, index) => snapshot.pathPointSpecs[index] === null);
    if (loose.length > 0) {
      this.guide.add(guideDots(loose.flat(), { color: GUIDE_COLORS.draft, sizePx: DRAFT_DOT_PX, order: 47 }));
    }
    if (snapped.length > 0) {
      this.guide.add(guideDots(snapped.flat(), { color: GUIDE_COLORS.hold, sizePx: [18, 26], order: 47 }));
    }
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
    const liveEdges = new Set<string>();
    for (const edge of snapshot.backboneEdges) {
      const nodeA = nodeById.get(edge.nodeAId);
      const nodeB = nodeById.get(edge.nodeBId);
      if (nodeA === undefined || nodeB === undefined) continue;
      const key = `${edge.nodeAId}|${edge.nodeBId}`;
      liveEdges.add(key);
      const drawn = this.drawnEdges.get(key);
      if (drawn !== undefined && drawn[0] === nodeA && drawn[1] === nodeB) continue;
      this.backboneLines.put(key, this.footOf(nodeA), this.footOf(nodeB));
      this.drawnEdges.set(key, [nodeA, nodeB]);
    }
    for (const key of [...this.drawnEdges.keys()]) {
      if (liveEdges.has(key)) continue;
      this.backboneLines.drop(key);
      this.drawnEdges.delete(key);
    }
    for (const [id, node] of nodeById) {
      if (this.drawnNodes.get(id) === node) continue;
      this.backboneMarks.put(id, this.footOf(node));
      this.drawnNodes.set(id, node);
    }
    for (const id of [...this.drawnNodes.keys()]) {
      if (nodeById.has(id)) continue;
      this.backboneMarks.drop(id);
      this.drawnNodes.delete(id);
    }
  }

  private disposeGroup(group: THREE.Group): void {
    for (const child of [...group.children]) {
      child.traverse((object) => {
        if (!(object instanceof THREE.Mesh || object instanceof THREE.Line || object instanceof THREE.Points)) {
          return;
        }
        object.geometry.dispose();
        const materials = Array.isArray(object.material)
          ? object.material
          : [object.material];
        for (const material of materials) {
          if (material.userData.shared !== true) material.dispose();
        }
      });
      group.remove(child);
    }
  }
}

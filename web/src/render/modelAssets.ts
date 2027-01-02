import * as THREE from "three";
import { materializeFixedWiring } from "./fixedWiring";
import { shareMaterials } from "./sharedMaterials";
import { drawnFirstAs } from "./standIns";
import { weathered, type Surface } from "./weathering";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";

import type {
  ModelAssemblyBootstrapInput,
  ModelAssemblyPartInput,
  ModelSocketInput,
  ModelTransformInput
} from "../model";
import beltUrl from "../assets/belt.glb?url";
import cableArmUrl from "../assets/cable_arm.glb?url";
import lowVoltageSpoolUrl from "../assets/low_voltage_spool.glb?url";
import messengerClampUrl from "../assets/messenger_clamp.glb?url";
import shaftBracketUrl from "../assets/shaft_bracket.glb?url";
import lowVoltageTapUrl from "../assets/low_voltage_tap.glb?url";
import cableLashingUrl from "../assets/cable_lashing.glb?url";
import armTiesUrl from "../assets/arm_ties.glb?url";
import crossarmHvUrl from "../assets/crossarm_hv_1p7m.glb?url";
import hvInsulatorUrl from "../assets/hv_phase_1_disc_3.glb?url";
import poleBodyUrl from "../assets/pole_body_tapered_12m_visible10m.glb?url";
import beadUrl from "../assets/strain_bead.glb?url";
import peakUrl from "../assets/ground_peak.glb?url";
import messengerBranchUrl from "../assets/messenger_branch.glb?url";
import branchConnectorUrl from "../assets/branch_connector.glb?url";
import outletBindingUrl from "../assets/outlet_binding.glb?url";
import poleFittingsUrl from "../assets/pole_fittings.glb?url";

type MountRule = "center" | "bottom" | "origin" | "pole-ground";

export interface ModelAssetAdapter {
  modelKey: string;
  url: string;
  mountRule: MountRule;
  rootNode?: string;
  visibleLengthM?: number;
  radialReferenceM?: number;
  radialTopM?: number;
}

export interface LoadedModelAsset {
  kind: string;
  modelKey: string;
  source: THREE.Group;
  bounds: THREE.Box3;
  size: THREE.Vector3;
  mountAnchor: THREE.Vector3;
  radialReferenceM: number | null;
  radialTopM: number | null;
  sockets: ModelSocketInput[];
  descriptorVersion: number;
  adapter: ModelAssetAdapter;
}

// What a pole may carry. The pattern root in Blender says which space on the
// pole it takes and how many poles have it, so a new device needs no entry here.
export interface PoleDevice {
  asset: LoadedModelAsset;
  space: string;
  share: number;
}

export type LoadedModelAssets = Readonly<Record<ModelAssetKind, LoadedModelAsset>> & {
  readonly poleDevices: readonly PoleDevice[];
  readonly closures: readonly LoadedModelAsset[];
};

// Every closure exported from Blender is one of the kinds a splice may get, so
// a new one needs no entry here.
const closureUrls = Object.entries(import.meta.glob<string>(
  ["../assets/optical_splice.glb", "../assets/optical_closure_*.glb"], { query: "?url", import: "default", eager: true }
)).map(([path, url]) => ({ modelKey: path.replace(/^.*\/|\.glb$/g, ""), url }));

type SceneLoader = (url: string) => Promise<THREE.Group>;

export const polePrimitive = {
  totalLengthM: 12.0,
  visibleHeightM: 10.0,
  topDiameterM: 0.190,
  taperRatio: 75.0
} as const;
export const poleRadiusAtDistanceFromTop = (distanceM: number): number =>
  (polePrimitive.topDiameterM + distanceM / polePrimitive.taperRatio) * 0.5;

// Every pattern on the pole is authored against this one height, so where a
// device hangs is decided in Blender.
const POLE_PATTERN_HEIGHT_M = 7.17;

// How far beside the pole an arm is bolted, and the pole its ties are drawn for:
// both as in tools/blender/arm_ties.py.
const ARM_OUT_M = 0.14;
const TIES_RADIUS_M = 0.1;

export const modelAssetAdapters = {
  strainBead: { modelKey: "strain_bead", url: beadUrl, mountRule: "origin" },
  groundPeak: { modelKey: "ground_peak", url: peakUrl, mountRule: "origin" },
  belt: {
    modelKey: "pole_belt",
    url: beltUrl,
    mountRule: "center",
    // The authored lower-end radius is only the radial reference; the belt is
    // anchored at its own center and scaled to the actual placement height.
    radialReferenceM: poleRadiusAtDistanceFromTop(polePrimitive.totalLengthM)
  },
  cableArm: { modelKey: "cable_arm", url: cableArmUrl, mountRule: "origin" },
  lowVoltageSpool: { modelKey: "low_voltage_spool", url: lowVoltageSpoolUrl, mountRule: "origin" },
  messengerClamp: { modelKey: "messenger_clamp", url: messengerClampUrl, mountRule: "origin" },
  shaftBracket: { modelKey: "shaft_bracket", url: shaftBracketUrl, mountRule: "origin" },
  lowVoltageTap: { modelKey: "low_voltage_tap", url: lowVoltageTapUrl, mountRule: "origin" },
  cableLashing: { modelKey: "cable_lashing", url: cableLashingUrl, mountRule: "origin" },
  armTies: { modelKey: "arm_ties", url: armTiesUrl, mountRule: "origin" },
  crossarmHv: {
    modelKey: "hv_crossarm",
    url: crossarmHvUrl,
    mountRule: "center"
  },
  hvInsulator: {
    modelKey: "hv_insulator",
    url: hvInsulatorUrl,
    mountRule: "bottom"
  },
  poleBody: {
    modelKey: "pole_body",
    url: poleBodyUrl,
    mountRule: "pole-ground",
    // tools/blender/create_japan_distribution_pole_primitive.py POLE settings.
    visibleLengthM: polePrimitive.visibleHeightM,
    radialReferenceM: poleRadiusAtDistanceFromTop(polePrimitive.visibleHeightM),
    radialTopM: poleRadiusAtDistanceFromTop(0.0)
  },
  messengerBranch: { modelKey: "messenger_branch", url: messengerBranchUrl, mountRule: "origin" },
  branchConnector: { modelKey: "branch_connector", url: branchConnectorUrl, mountRule: "origin" },
  outletBinding: { modelKey: "outlet_binding", url: outletBindingUrl, mountRule: "origin" },
  leadSupportH01: {
    modelKey: "lead_support_h_01",
    url: poleFittingsUrl,
    rootNode: "lead_support_h_01_ROOT",
    mountRule: "origin"
  },
  poleTransformer20kvaProxy: {
    modelKey: "pole_transformer_20kva_proxy",
    url: "primitive:pole_transformer_20kva_proxy",
    mountRule: "center"
  },
  transformerIntermediateInsulatorProxy: {
    modelKey: "transformer_intermediate_insulator_proxy",
    url: "primitive:transformer_intermediate_insulator_proxy",
    mountRule: "center"
  },
  transformerSupportBracketProxy: {
    modelKey: "transformer_support_bracket_proxy",
    url: "primitive:transformer_support_bracket_proxy",
    mountRule: "center"
  },
  pc6CutoutProxy: {
    modelKey: "pc6_cutout_proxy",
    url: "primitive:pc6_cutout_proxy",
    mountRule: "center"
  },
  tma13CutoutMountProxy: {
    modelKey: "tma13_cutout_mount_proxy",
    url: "primitive:tma13_cutout_mount_proxy",
    mountRule: "center"
  },
  arresterGlB6gProxy: {
    modelKey: "arrester_gl_b6g_proxy",
    url: "primitive:arrester_gl_b6g_proxy",
    mountRule: "center"
  },
  hvTriplexTermination60Proxy: {
    modelKey: "hv_triplex_termination_60_proxy",
    url: "primitive:hv_triplex_termination_60_proxy",
    mountRule: "center"
  },
  aerialOpticalClosureRca3aoProxy: {
    modelKey: "aerial_optical_closure_rca3ao_proxy",
    url: "primitive:aerial_optical_closure_rca3ao_proxy",
    mountRule: "center"
  }
} as const satisfies Record<string, ModelAssetAdapter>;

// The table is the whole registration: a new asset is one entry, and both
// names follow from it, so it cannot be registered by halves.
export type ModelAssetKind = keyof typeof modelAssetAdapters;
export type ModelKey = (typeof modelAssetAdapters)[ModelAssetKind]["modelKey"];

const kindByModelKey = new Map<ModelKey, ModelAssetKind>(
  Object.entries(modelAssetAdapters).map(([kind, adapter]) => [adapter.modelKey, kind as ModelAssetKind])
);

function mountAnchor(bounds: THREE.Box3, size: THREE.Vector3, rule: MountRule): THREE.Vector3 {
  const center = bounds.getCenter(new THREE.Vector3());
  if (rule === "center") return center;
  if (rule === "origin") return new THREE.Vector3(0, 0, 0);
  if (rule === "bottom") return new THREE.Vector3(center.x, bounds.min.y, center.z);
  const buriedRatio =
    (polePrimitive.totalLengthM - polePrimitive.visibleHeightM) / polePrimitive.totalLengthM;
  return new THREE.Vector3(0, bounds.min.y + size.y * buriedRatio, 0);
}

// The authored Empty's local +X is the direction the external wire leaves.
// connect_ is where a wire enters or leaves the pattern; lead_ is a point a
// wire is carried through on its way elsewhere. Parts and the pattern root may
// share either prefix, so only a marker without geometry counts.
const SOCKET_PREFIXES = ["connect_", "lead_", "bend_connect_", "route_"] as const;

function extractSockets(source: THREE.Group): ModelSocketInput[] {
  const out: ModelSocketInput[] = [];
  source.updateMatrixWorld(true);
  const rotation = new THREE.Matrix4();
  const position = new THREE.Vector3();
  const direction = new THREE.Vector3();
  // source is unparented here, so its matrixWorld is the part-local frame: the
  // marker's matrixWorld already carries the Y-up to Z-up turn source applies.
  source.traverse((node) => {
    const authored = node.userData.wire_socket;
    const name = authored ?? node.name;
    if (typeof name !== "string") throw new Error("wire_socket must be a socket name");
    if (authored === undefined && !SOCKET_PREFIXES.some((prefix) => name.startsWith(prefix))) return;
    if ((node as THREE.Mesh).isMesh || name.endsWith("_ROOT")) return;
    if (out.some((socket) => socket.name === name)) throw new Error(`Duplicate model socket: ${name}`);
    position.setFromMatrixPosition(node.matrixWorld);
    direction.set(1, 0, 0).applyMatrix4(rotation.extractRotation(node.matrixWorld)).normalize();
    // Browsers differ in the last digits of a sine, and a saved fitting would count as changed.
    direction.set(...(direction.toArray().map((value) => Math.round(value * 1e9) / 1e9) as [number, number, number]));
    out.push({
      name,
      positionX: position.x, positionY: position.y, positionZ: position.z,
      directionX: direction.x, directionY: direction.y, directionZ: direction.z,
      ...(node.userData.cable_radius_m === undefined ? {} : {
        cableRadiusM: node.userData.cable_radius_m as number, cableRgba: node.userData.cable_rgba as number
      })
    });
  });
  return out.sort((a, b) => a.name.localeCompare(b.name));
}

function fnv1a(text: string): number {
  let hash = 2166136261;
  for (const value of new TextEncoder().encode(text)) {
    hash ^= value;
    hash = Math.imul(hash, 16777619);
  }
  return hash >>> 0;
}

function descriptorVersion(
  kind: string,
  bounds: THREE.Box3,
  anchor: THREE.Vector3,
  radialReferenceM: number | null,
  radialTopM: number | null,
  sockets: ModelSocketInput[],
  adapter: ModelAssetAdapter
): number {
  const versionParts: Array<string | number> = [
    kind,
    bounds.min.x,
    bounds.min.y,
    bounds.min.z,
    bounds.max.x,
    bounds.max.y,
    bounds.max.z,
    anchor.x,
    anchor.y,
    anchor.z
  ];
  for (const socket of sockets) {
    versionParts.push(
      socket.name,
      socket.positionX, socket.positionY, socket.positionZ,
      socket.directionX, socket.directionY, socket.directionZ,
      socket.cableRadiusM ?? 0, socket.cableRgba ?? 0
    );
  }
  if (radialReferenceM !== null) versionParts.push(radialReferenceM);
  if (radialTopM !== null) versionParts.push(radialTopM);
  if (adapter.visibleLengthM !== undefined) versionParts.push(adapter.visibleLengthM);
  return fnv1a(versionParts.join(":")) || 1;
}

function material(color: number, metalness = 0.12, roughness = 0.72): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({ color, metalness, roughness });
}

function addMesh(
  group: THREE.Group,
  geometry: THREE.BufferGeometry,
  color: number,
  position: [number, number, number] = [0, 0, 0],
  rotation: [number, number, number] = [0, 0, 0],
  metalness = 0.12,
  roughness = 0.72
): THREE.Mesh {
  const mesh = new THREE.Mesh(geometry, material(color, metalness, roughness));
  mesh.position.set(...position);
  mesh.rotation.set(...rotation);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  group.add(mesh);
  return mesh;
}

function makePoleTransformer20kvaProxy(): THREE.Group {
  const group = new THREE.Group();
  const zinc = 0x8f9698;
  addMesh(group, new THREE.CylinderGeometry(0.200, 0.200, 0.550, 12), zinc, [0, 0, 0], [Math.PI / 2, 0, 0]);
  addMesh(group, new THREE.CylinderGeometry(0.215, 0.215, 0.030, 12), 0xa8adb0, [0, 0, 0.290], [Math.PI / 2, 0, 0], 0.22);
  addMesh(group, new THREE.CylinderGeometry(0.215, 0.215, 0.030, 12), 0x777f82, [0, 0, -0.290], [Math.PI / 2, 0, 0], 0.22);
  return group;
}

function makeTransformerIntermediateInsulatorProxy(): THREE.Group {
  const group = new THREE.Group();
  const porcelain = 0xd9d8cf;
  const metal = 0x858b8e;
  addMesh(group, new THREE.CylinderGeometry(0.045, 0.045, 0.220, 8), porcelain, [0, 0, 0], [0, 0, Math.PI / 2]);
  addMesh(group, new THREE.CylinderGeometry(0.052, 0.052, 0.020, 8), porcelain, [-0.045, 0, 0], [0, 0, Math.PI / 2]);
  addMesh(group, new THREE.CylinderGeometry(0.052, 0.052, 0.020, 8), porcelain, [0.045, 0, 0], [0, 0, Math.PI / 2]);
  addMesh(group, new THREE.CylinderGeometry(0.012, 0.012, 0.070, 8), metal, [-0.145, 0, 0], [0, 0, Math.PI / 2], 0.48);
  addMesh(group, new THREE.CylinderGeometry(0.012, 0.012, 0.070, 8), metal, [0.145, 0, 0], [0, 0, Math.PI / 2], 0.48);
  return group;
}

function makeTransformerSupportBracketProxy(): THREE.Group {
  const group = new THREE.Group();
  const zinc = 0x969d9f;
  addMesh(group, new THREE.BoxGeometry(0.700, 0.040, 0.045), zinc, [0, 0, 0], [0, 0, 0], 0.35);
  addMesh(group, new THREE.BoxGeometry(0.045, 0.260, 0.035), zinc, [0.245, -0.110, -0.020], [0, 0, 0], 0.35);
  addMesh(group, new THREE.BoxGeometry(0.045, 0.260, 0.035), zinc, [-0.245, -0.110, -0.020], [0, 0, 0], 0.35);
  return group;
}

function makePc6CutoutProxy(): THREE.Group {
  const group = new THREE.Group();
  const porcelain = 0xd9d8cf;
  const metal = 0x8e9699;
  addMesh(group, new THREE.BoxGeometry(0.250, 0.090, 0.094, 2, 1, 1), porcelain);
  addMesh(group, new THREE.CylinderGeometry(0.014, 0.014, 0.060, 8), metal, [-0.167, 0, 0], [0, 0, Math.PI / 2], 0.45);
  addMesh(group, new THREE.CylinderGeometry(0.014, 0.014, 0.060, 8), metal, [0.167, 0, 0], [0, 0, Math.PI / 2], 0.45);
  addMesh(group, new THREE.BoxGeometry(0.032, 0.072, 0.030), metal, [-0.187, 0, 0], [0, 0, 0], 0.45);
  addMesh(group, new THREE.BoxGeometry(0.032, 0.072, 0.030), metal, [0.187, 0, 0], [0, 0, 0], 0.45);
  return group;
}

function makeTma13CutoutMountProxy(): THREE.Group {
  const group = new THREE.Group();
  const zinc = 0x9aa0a1;
  addMesh(group, new THREE.BoxGeometry(0.135, 0.032, 0.010), zinc, [0, 0, 0.052], [0, 0, 0], 0.35);
  addMesh(group, new THREE.BoxGeometry(0.010, 0.032, 0.115), zinc, [-0.048, 0, 0], [0, 0, 0], 0.35);
  addMesh(group, new THREE.BoxGeometry(0.010, 0.032, 0.115), zinc, [0.048, 0, 0], [0, 0, 0], 0.35);
  addMesh(group, new THREE.CylinderGeometry(0.005, 0.005, 0.150, 8), zinc, [0, 0, -0.010], [0, 0, Math.PI / 2], 0.45);
  return group;
}

function makeArresterGlB6gProxy(): THREE.Group {
  const group = new THREE.Group();
  const porcelain = 0xdeddd4;
  const metal = 0x858b8e;
  addMesh(group, new THREE.CylinderGeometry(0.036, 0.036, 0.190, 8), porcelain, [0, 0, 0], [Math.PI / 2, 0, 0]);
  addMesh(group, new THREE.CylinderGeometry(0.041, 0.041, 0.018, 8), porcelain, [0, 0, 0.052], [Math.PI / 2, 0, 0]);
  addMesh(group, new THREE.CylinderGeometry(0.041, 0.041, 0.018, 8), porcelain, [0, 0, -0.052], [Math.PI / 2, 0, 0]);
  addMesh(group, new THREE.CylinderGeometry(0.010, 0.010, 0.020, 8), metal, [0, 0, 0.115], [Math.PI / 2, 0, 0], 0.48);
  addMesh(group, new THREE.CylinderGeometry(0.010, 0.010, 0.020, 8), metal, [0, 0, -0.115], [Math.PI / 2, 0, 0], 0.48);
  return group;
}

function makeHvTriplexTermination60Proxy(): THREE.Group {
  const group = new THREE.Group();
  const porcelain = 0xd9d8cf;
  const metal = 0x878d90;
  for (const y of [-0.200, 0, 0.200]) {
    addMesh(group, new THREE.CylinderGeometry(0.0475, 0.034, 0.398, 8), porcelain, [-0.091, y, 0], [0, 0, Math.PI / 2]);
    addMesh(group, new THREE.CylinderGeometry(0.010, 0.010, 0.182, 8), metal, [0.199, y, 0], [0, 0, Math.PI / 2], 0.48);
    addMesh(group, new THREE.BoxGeometry(0.023, 0.023, 0.023), metal, [-0.250, y, 0], [0, 0, 0], 0.48);
  }
  addMesh(group, new THREE.BoxGeometry(0.040, 0.130, 0.035), metal, [-0.245, 0, -0.052], [0, 0, 0], 0.48);
  return group;
}

function makeAerialOpticalClosureRca3aoProxy(): THREE.Group {
  const group = new THREE.Group();
  const body = 0x3e464a;
  const strap = 0x8a9294;
  addMesh(group, new THREE.BoxGeometry(0.730, 0.150, 0.200, 4, 1, 1), body, [0, 0, 0], [0, 0, 0], 0.06, 0.82);
  addMesh(group, new THREE.BoxGeometry(0.018, 0.180, 0.220), strap, [-0.225, 0, 0], [0, 0, 0], 0.35);
  addMesh(group, new THREE.BoxGeometry(0.018, 0.180, 0.220), strap, [0.225, 0, 0], [0, 0, 0], 0.35);
  return group;
}

function assetFromScene(kind: string, adapter: ModelAssetAdapter, scene: THREE.Group): LoadedModelAsset {
  let rawSource: THREE.Group;
  if (adapter.rootNode !== undefined) {
    const roots: THREE.Object3D[] = [];
    scene.traverse((node) => { if (node.name === adapter.rootNode) roots.push(node); });
    if (roots.length !== 1) throw new Error(`GLB requires one pattern root: ${adapter.rootNode}`);
    // Root TRS belongs to the side-by-side display in Blender. Descendant
    // transforms remain untouched and are shared by meshes and sockets.
    const root = roots[0].clone(true);
    root.position.set(0, 0, 0);
    root.quaternion.identity();
    root.scale.set(1, 1, 1);
    rawSource = new THREE.Group();
    rawSource.add(root);
  } else {
    rawSource = scene.clone(true);
  }
  materializeFixedWiring(rawSource);
  shareMaterials(rawSource);
  rawSource.updateMatrixWorld(true);
  const bounds = new THREE.Box3().setFromObject(rawSource, true);
  if (bounds.isEmpty()) throw new Error(`GLB has no visible bounds: ${kind}`);
  const size = bounds.getSize(new THREE.Vector3());
  const anchor = mountAnchor(bounds, size, adapter.mountRule);
  const radialReferenceM = adapter.radialReferenceM ?? null;
  const radialTopM = adapter.radialTopM ?? null;

  // Local adapter normalization only: glTF Y-up becomes Core-local Z-up,
  // and the declared mount anchor becomes the assembly-local origin.
  rawSource.position.sub(anchor);
  const source = new THREE.Group();
  source.rotation.x = Math.PI / 2;
  source.add(rawSource);
  source.updateMatrixWorld(true);
  const sockets = extractSockets(source);

  return {
    kind,
    modelKey: adapter.modelKey,
    source,
    bounds,
    size,
    mountAnchor: anchor,
    radialReferenceM,
    radialTopM,
    sockets,
    descriptorVersion: descriptorVersion(
      kind, bounds, anchor, radialReferenceM, radialTopM, sockets, adapter
    ),
    adapter
  };
}

export class ModelAssetCache {
  private readonly promises = new Map<ModelAssetKind, Promise<LoadedModelAsset>>();
  private readonly loaded = new Map<ModelAssetKind, LoadedModelAsset>();
  private readonly loads = new Map<ModelAssetKind, number>();
  private readonly scenes = new Map<string, Promise<THREE.Group>>();
  private readonly authored = new Map<string, LoadedModelAsset>();
  private devicesPending: Promise<readonly PoleDevice[]> | undefined;
  private closuresPending: Promise<readonly LoadedModelAsset[]> | undefined;

  constructor(private readonly loadScene: SceneLoader = loadGltfScene) {
    this.registerPrimitiveSource("poleTransformer20kvaProxy", makePoleTransformer20kvaProxy());
    this.registerPrimitiveSource("transformerIntermediateInsulatorProxy", makeTransformerIntermediateInsulatorProxy());
    this.registerPrimitiveSource("transformerSupportBracketProxy", makeTransformerSupportBracketProxy());
    this.registerPrimitiveSource("pc6CutoutProxy", makePc6CutoutProxy());
    this.registerPrimitiveSource("tma13CutoutMountProxy", makeTma13CutoutMountProxy());
    this.registerPrimitiveSource("arresterGlB6gProxy", makeArresterGlB6gProxy());
    this.registerPrimitiveSource("hvTriplexTermination60Proxy", makeHvTriplexTermination60Proxy());
    this.registerPrimitiveSource("aerialOpticalClosureRca3aoProxy", makeAerialOpticalClosureRca3aoProxy());
  }

  private registerPrimitiveSource(kind: ModelAssetKind, source: THREE.Group): void {
    const adapter: ModelAssetAdapter = modelAssetAdapters[kind];
    source.updateMatrixWorld(true);
    const bounds = new THREE.Box3().setFromObject(source, true);
    const size = bounds.getSize(new THREE.Vector3());
    const anchor = mountAnchor(bounds, size, adapter.mountRule);
    source.position.sub(anchor);
    source.updateMatrixWorld(true);
    const asset: LoadedModelAsset = {
      kind,
      modelKey: adapter.modelKey,
      source,
      bounds,
      size,
      mountAnchor: anchor,
      radialReferenceM: null,
      radialTopM: null,
      sockets: [],
      descriptorVersion: descriptorVersion(kind, bounds, anchor, null, null, [], adapter),
      adapter
    };
    this.loaded.set(kind, asset);
  }

  load(kind: ModelAssetKind): Promise<LoadedModelAsset> {
    const loaded = this.loaded.get(kind);
    if (loaded !== undefined) return Promise.resolve(loaded);
    const cached = this.promises.get(kind);
    if (cached !== undefined) return cached;
    const adapter: ModelAssetAdapter = modelAssetAdapters[kind];
    this.loads.set(kind, (this.loads.get(kind) ?? 0) + 1);
    const pending = this.scene(adapter.url).then((scene) => {
      const asset = assetFromScene(kind, adapter, scene);
      this.loaded.set(kind, asset);
      return asset;
    });
    this.promises.set(kind, pending);
    return pending;
  }

  loadPoleDevices(): Promise<readonly PoleDevice[]> {
    this.devicesPending ??= this.scene(poleFittingsUrl).then((scene) => {
      const devices: PoleDevice[] = [];
      scene.traverse((node) => {
        const { pole_space: space, pole_share: share } = node.userData;
        if (space === undefined && share === undefined) return;
        if (typeof space !== "string" || space === "" || typeof share !== "number" || !(share > 0 && share <= 1)) {
          throw new Error(`${node.name} needs both pole_space and a pole_share up to 1`);
        }
        const modelKey = node.name.replace(/_ROOT$/, "");
        const asset = assetFromScene(
          modelKey, { modelKey, url: poleFittingsUrl, rootNode: node.name, mountRule: "origin" }, scene
        );
        this.authored.set(modelKey, asset);
        devices.push({ asset, space, share });
      });
      return devices;
    });
    return this.devicesPending;
  }

  loadClosures(): Promise<readonly LoadedModelAsset[]> {
    this.closuresPending ??= Promise.all(closureUrls.map(async ({ modelKey, url }) => {
      const asset = assetFromScene(modelKey, { modelKey, url, mountRule: "origin" }, await this.scene(url));
      this.authored.set(modelKey, asset);
      return asset;
    }));
    return this.closuresPending;
  }

  async loadModel(modelKey: string): Promise<LoadedModelAsset> {
    const kind = kindByModelKey.get(modelKey as ModelKey);
    if (kind !== undefined) return this.load(kind);
    await this.loadPoleDevices();
    if (!this.authored.has(modelKey)) await this.loadClosures();
    const asset = this.authored.get(modelKey);
    if (asset === undefined) throw new Error(`Unknown model key: ${modelKey}`);
    return asset;
  }

  loadedModel(modelKey: string): LoadedModelAsset | null {
    const kind = kindByModelKey.get(modelKey as ModelKey);
    return (kind === undefined ? this.authored.get(modelKey) : this.loaded.get(kind)) ?? null;
  }

  loadedModels(): LoadedModelAsset[] {
    return [...this.loaded.values(), ...this.authored.values()];
  }

  private scene(url: string): Promise<THREE.Group> {
    let pending = this.scenes.get(url);
    if (pending === undefined) {
      pending = this.loadScene(url);
      this.scenes.set(url, pending);
    }
    return pending;
  }

  loadCount(kind: ModelAssetKind): number {
    return this.loads.get(kind) ?? 0;
  }
}

export function cloneSharedAsset(asset: LoadedModelAsset): THREE.Group {
  return asset.source.clone(true);
}

const identityTransform = (): ModelTransformInput => ({
  positionX: 0,
  positionY: 0,
  positionZ: 0,
  rotationX: 0,
  rotationY: 0,
  rotationZ: 0,
  scaleX: 1,
  scaleY: 1,
  scaleZ: 1
});

function part(
  asset: LoadedModelAsset,
  partId: number,
  fitMode: number,
  localTransform = identityTransform(),
  wireSocket: ModelSocketInput | ModelSocketInput[] | null = null
): ModelAssemblyPartInput {
  return {
    partId,
    modelKey: asset.modelKey,
    descriptorName: asset.kind,
    descriptorVersion: asset.descriptorVersion,
    fitMode,
    localTransform,
    sockets: wireSocket === null ? [] : Array.isArray(wireSocket) ? wireSocket : [wireSocket]
  };
}

function socketNamed(asset: LoadedModelAsset, name: string): ModelSocketInput {
  const socket = asset.sockets.find((candidate) => candidate.name === name);
  if (socket === undefined) throw new Error(`${asset.modelKey} has no ${name} socket`);
  return socket;
}

// Saves and the per-pole draws both hold on to the id, so it follows from the
// name: a position in the list would shift whenever another device is added.
const POLE_DEVICE_ID_BASE = 0x10000;
export function poleDeviceAssemblyId(modelKey: string): number {
  return POLE_DEVICE_ID_BASE + fnv1a(modelKey) % (0xffffffff - POLE_DEVICE_ID_BASE);
}

export function buildDefaultModelBootstrap(
  assets: LoadedModelAssets
): ModelAssemblyBootstrapInput {
  const pole = assets.poleBody;
  const crossarm = assets.crossarmHv;
  const belt = assets.belt;
  const insulator = assets.hvInsulator;
  const leadSupport = assets.leadSupportH01;
  const poleVisibleLength = pole.adapter.visibleLengthM;
  if (poleVisibleLength === undefined || !Number.isFinite(poleVisibleLength) || poleVisibleLength <= 0) {
    throw new Error("Pole adapter requires a positive configured visible length");
  }
  const poleGroundRadius = pole.radialReferenceM;
  const poleTopRadius = pole.radialTopM;
  if (poleGroundRadius === null || poleTopRadius === null ||
      !Number.isFinite(poleGroundRadius) || !Number.isFinite(poleTopRadius) ||
      poleGroundRadius <= 0 || poleTopRadius <= 0 || poleTopRadius > poleGroundRadius) {
    throw new Error("Pole adapter requires a valid measured radial profile");
  }
  const unitPoleHeight = 4;
  // The peak GLB has its authored vertical size on the standard 12.35 m pole.
  const peakScale = 1 / 12.35;
  // The steel top takes over from the concrete at a height drawn in Blender.
  // Core tapers the whole pole at the rate the concrete has below it.
  const concreteHeight = 1 + socketNamed(assets.groundPeak, "pole_body_end").positionZ * peakScale;
  const radiusTopM = poleGroundRadius + (poleTopRadius - poleGroundRadius) / concreteHeight;
  const poleTransform = identityTransform();
  poleTransform.scaleZ = concreteHeight / poleVisibleLength;
  const beltInnerRadius = belt.radialReferenceM;
  if (beltInnerRadius === null || !Number.isFinite(beltInnerRadius) || beltInnerRadius <= 0) {
    throw new Error("Belt adapter requires a positive measured inner radius");
  }
  const beltTransform = identityTransform();
  // Normalize the authored belt cross-section before Core applies the
  // height-dependent pole radius. This keeps belts on tapered poles instead of
  // preserving the source model's lower-pole radius.
  beltTransform.scaleX = 1 / beltInnerRadius;
  beltTransform.scaleY = 1 / beltInnerRadius;
  const crossarmTransform = identityTransform();
  crossarmTransform.rotationZ = 90;
  crossarmTransform.positionX = ARM_OUT_M;
  const tiesTransform = identityTransform();
  tiesTransform.scaleX = tiesTransform.scaleY = 1 / TIES_RADIUS_M;
  const leadSupportTransform = identityTransform();
  leadSupportTransform.positionX = ARM_OUT_M;
  const endpointMountSocket: ModelSocketInput = {
    name: "endpoint_mount",
    positionX: 0,
    positionY: 0,
    positionZ: crossarm.size.y * 0.5,
    directionX: 0,
    directionY: 0,
    directionZ: 1
  };

  const hvWireSocket: ModelSocketInput = {
    name: "wire",
    positionX: 0,
    positionY: 0,
    positionZ: insulator.size.y,
    directionX: 1,
    directionY: 0,
    directionZ: 0
  };

  const patternTransform = identityTransform();
  patternTransform.positionZ = POLE_PATTERN_HEIGHT_M;

  const peakTransform = identityTransform();
  peakTransform.positionZ = 1;
  peakTransform.scaleZ = peakScale;
  const poleAssemblyId = 9201;
  const hvRowAssemblyId = 9202;
  const hvEndpointAssemblyId = 9203;
  const communicationEndpointAssemblyId = 9204;
  const lowVoltageEndpointAssemblyId = 9206;
  const cableRowAssemblyId = 9207;
  const tapAssemblyId = 9209;
  const outletBindingAssemblyId = 9210;
  const supportBranchAssemblyId = 9211;
  const lowVoltageTapAssemblyId = 9214;
  const communicationTapAssemblyId = 9215;
  return {
    assemblies: [
      { id: 9212, parts: [part(assets.strainBead, 1, 0, identityTransform(), assets.strainBead.sockets)], wireSocket: null },
      {
        // One of these is put up at each splice.
        id: 9213,
        parts: assets.closures.map((asset, index) => part(asset, index + 1, 0, identityTransform(), asset.sockets)),
        wireSocket: null
      },
      {
        id: supportBranchAssemblyId,
        parts: [part(assets.messengerBranch, 1, 0, identityTransform(), assets.messengerBranch.sockets)],
        wireSocket: { partId: 1, socketName: "drop" }
      },
      {
        id: tapAssemblyId,
        parts: [part(assets.branchConnector, 1, 0, identityTransform(), assets.branchConnector.sockets)],
        wireSocket: { partId: 1, socketName: "drop" }
      },
      ...[
        { id: lowVoltageTapAssemblyId, asset: assets.lowVoltageTap },
        { id: communicationTapAssemblyId, asset: assets.cableLashing }
      ].map(({ id, asset }) => ({
        id,
        parts: [part(asset, 1, 0, identityTransform(), asset.sockets)],
        wireSocket: { partId: 1, socketName: "drop" }
      })),
      {
        id: outletBindingAssemblyId,
        parts: [part(assets.outletBinding, 1, 0, identityTransform(), assets.outletBinding.sockets)],
        wireSocket: null
      },
      {
        id: poleAssemblyId,
        parts: [
          part(pole, 1, unitPoleHeight, poleTransform),
          part(assets.groundPeak, 2, unitPoleHeight, peakTransform, assets.groundPeak.sockets)
        ],
        wireSocket: null
      },
      {
        id: hvRowAssemblyId,
        parts: [
          part(crossarm, 1, 3, crossarmTransform, endpointMountSocket),
          part(assets.armTies, 2, 2, tiesTransform),
          part(leadSupport, 3, 0, leadSupportTransform, leadSupport.sockets)
        ],
        wireSocket: null,
        endpointMountSocket: { partId: 1, socketName: "endpoint_mount" }
      },
      {
        id: hvEndpointAssemblyId,
        parts: [part(insulator, 1, 0, identityTransform(), hvWireSocket)],
        wireSocket: { partId: 1, socketName: "wire" }
      },
      {
        id: communicationEndpointAssemblyId,
        parts: [part(assets.messengerClamp, 1, 0, identityTransform(), socketNamed(assets.messengerClamp, "wire"))],
        wireSocket: { partId: 1, socketName: "wire" }
      },
      {
        id: lowVoltageEndpointAssemblyId,
        parts: [part(assets.lowVoltageSpool, 1, 0, identityTransform(), socketNamed(assets.lowVoltageSpool, "wire"))],
        wireSocket: { partId: 1, socketName: "wire" }
      },
      {
        id: cableRowAssemblyId,
        parts: [
          part(assets.cableArm, 1, 5, identityTransform(), socketNamed(assets.cableArm, "endpoint_mount")),
          part(belt, 2, 2, beltTransform),
          part(assets.shaftBracket, 3, 6, identityTransform(), socketNamed(assets.shaftBracket, "endpoint_mount"))
        ],
        wireSocket: null,
        endpointMountSocket: { partId: 1, socketName: "endpoint_mount" }
      },
      ...assets.poleDevices.map(({ asset, space, share }) => ({
        id: poleDeviceAssemblyId(asset.modelKey),
        parts: [part(asset, 1, 0, patternTransform, asset.sockets)],
        wireSocket: null,
        poleSpace: space,
        poleShare: share
      }))
    ],
    poleAssignments: [1, 2].map(poleTypeId => ({
      poleTypeId, assemblyId: poleAssemblyId,
      radiusBaseM: poleGroundRadius, radiusTopM
    })),
    bundleAssignments: [
      {
        bundleTemplateId: 101,
        rowAssemblyId: hvRowAssemblyId,
        endpointAssemblyId: hvEndpointAssemblyId,
        tapAssemblyId, inlineAssemblyId: 9212
      },
      {
        bundleTemplateId: 102,
        rowAssemblyId: cableRowAssemblyId,
        endpointAssemblyId: lowVoltageEndpointAssemblyId,
        tapAssemblyId: lowVoltageTapAssemblyId,
        outletBindingAssemblyId,
        supportBranchAssemblyId
      },
      {
        bundleTemplateId: 104,
        tapAssemblyId: communicationTapAssemblyId,
        supportBranchAssemblyId,
        rowAssemblyId: cableRowAssemblyId,
        endpointAssemblyId: communicationEndpointAssemblyId
      },
      {
        bundleTemplateId: 105, inlineAssemblyId: 9213,
        tapAssemblyId: communicationTapAssemblyId,
        supportBranchAssemblyId,
        rowAssemblyId: cableRowAssemblyId,
        endpointAssemblyId: communicationEndpointAssemblyId
      }
    ]
  };
}

export async function loadModelAssets(
  cache: ModelAssetCache = modelAssetCache
): Promise<LoadedModelAssets> {
  const kinds = Object.keys(modelAssetAdapters) as ModelAssetKind[];
  const [poleDevices, closures, ...loaded] = await Promise.all([
    cache.loadPoleDevices(), cache.loadClosures(), ...kinds.map((kind) => cache.load(kind))
  ]);
  return {
    ...Object.fromEntries(kinds.map((kind, index) => [kind, loaded[index]])) as Record<ModelAssetKind, LoadedModelAsset>,
    poleDevices,
    closures
  };
}

export async function loadDefaultModelBootstrap(): Promise<ModelAssemblyBootstrapInput> {
  return buildDefaultModelBootstrap(await loadModelAssets());
}

// Authored colours stand for clean parts; what they are made of decides how they age.
// The first poles, arms and insulators all came with a concrete material: the
// insulators drawn since carry its numbered copy, and arms are zinc-dipped steel.
const AGEING: ReadonlyArray<[RegExp, Surface]> = [
  [/^(porcelain|mat_concrete.*\.\d+$)/, "porcelain"],
  [/^mat_concrete/, "galvanized"],
  [/^galv/, "galvanized"],
  [/^(巻看板|看板|通学路|町名札)/, "sign"],
  [/^(paint|変圧器|箱|クロージャ|スピーカー)/, "painted"]
];

const ARM_MATERIAL = "mat_concrete_warm_gray";

const FINISH: Partial<Record<Surface, { roughness: number; metalness: number }>> = {
  pole: { roughness: 0.9, metalness: 0 },
  galvanized: { roughness: 0.45, metalness: 0.25 },
  porcelain: { roughness: 0.25, metalness: 0 },
  capped_porcelain: { roughness: 0.3, metalness: 0 }
};

/** Zinc of middling age. The models have these parts white, and their shaders give them their colour. */
const plainZinc = () => new THREE.MeshLambertMaterial({ color: new THREE.Color(0.31, 0.32, 0.32) });

// The square steel every arm is cut from.
function isArm(geometry: THREE.BufferGeometry): boolean {
  geometry.computeBoundingBox();
  const { min, max } = geometry.boundingBox!;
  return max.x - min.x > 0.8 && [max.y, -min.y, max.z, -min.z].every((half) => Math.abs(half - 0.04) < 0.001);
}

function ageParts(scene: THREE.Group, url: string): void {
  const whole: Surface | undefined = url === poleBodyUrl ? "pole" : url === hvInsulatorUrl ? "capped_porcelain" : undefined;
  const seen = new Set<THREE.Material>();
  let arm: THREE.MeshStandardMaterial | undefined;
  scene.traverse((node) => {
    if (!(node instanceof THREE.Mesh)) return;
    if (whole === "pole") {
      // Its surface is told from the height above the origin, which was authored halfway up.
      node.updateMatrix();
      node.geometry.applyMatrix4(node.matrix);
      node.matrix.identity().decompose(node.position, node.quaternion, node.scale);
    }
    if (node.material instanceof THREE.MeshStandardMaterial && node.material.name === ARM_MATERIAL && isArm(node.geometry)) {
      node.material = arm ??= drawnFirstAs(Object.assign(weathered(node.material.clone(), "arm"), { map: null }, FINISH.galvanized), plainZinc());
      return;
    }
    for (const material of [node.material].flat() as THREE.Material[]) {
      if (seen.has(material) || !(material instanceof THREE.MeshStandardMaterial)) continue;
      seen.add(material);
      const surface = whole ?? AGEING.find(([name]) => name.test(material.name))?.[1];
      if (surface === undefined) continue;
      weathered(material, surface);
      if (surface === "galvanized") drawnFirstAs(material, plainZinc());
      if (material.name.startsWith("mat_concrete")) {
        if (surface !== "pole") material.map = null;
        Object.assign(material, FINISH[surface]);
      }
    }
  });
}

export async function loadGltfScene(url: string): Promise<THREE.Group> {
  const gltf = await new GLTFLoader().loadAsync(url);
  ageParts(gltf.scene, url);
  return gltf.scene;
}

export const modelAssetCache = new ModelAssetCache();

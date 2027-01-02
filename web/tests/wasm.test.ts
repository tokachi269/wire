import fs from "node:fs/promises";
import { fileURLToPath } from "node:url";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { loadWireModule, type RoadStateHandle, type WireStateHandle } from "../src/bridge/wasm";

const savedBytes = (state: { saveStateBytes(): Uint8Array }): Uint8Array =>
  new Uint8Array(state.saveStateBytes());

const savedText = (bytes: Uint8Array): string => new TextDecoder().decode(bytes);

const sameBytes = (a: Uint8Array, b: Uint8Array): boolean =>
  a.length === b.length && a.every((value, index) => value === b[index]);
import { WireBridge, type SceneData } from "../src/bridge/wire";
import type { RoadClass, RoadSectionInput } from "../src/road_templates";
import {
  composeRoadSection,
  LANE_LINE,
  roadSectionLines,
  ROAD_SIDES,
  ROAD_TEMPLATE_PRESETS,
  presetsNotIn,
  roadSectionParts,
  seedRoadSections,
  type RoadCarriagewayKey,
  type RoadSideKey
} from "../src/road_templates";
import { CommitFailureCategory, type BundlePlacement, type ModelAssemblyBootstrapInput, type ModelTransformInput } from "../src/model";
import {
  buildDefaultModelBootstrap,
  loadModelAssets,
  ModelAssetCache,
  modelAssetAdapters
} from "../src/render/modelAssets";
import { missingBackboneEntryCells } from "./backbone_semantics_contract";
import {
  SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS,
  SUPPORT_DETAIL_SCENE_COUNTS,
  SUPPORT_DETAIL_SCENE_EXPECTED_MODEL_KEYS,
  SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS,
  SUPPORT_DETAIL_SCENE_POINTS
} from "./supportDetailScene";
import { decodeVisualParts, visualSceneOf } from "../src/bridge/visual_scene";

const SUPPORT_DETAIL_MODEL_KEY_SET = new Set<string>(SUPPORT_DETAIL_SCENE_EXPECTED_MODEL_KEYS);

function visualParts(state: WireStateHandle) {
  const scene = visualSceneOf(state);
  const samples = new Float64Array(scene.samples);
  return scene.parts.map((info) => ({
    info,
    samples: samples.subarray(info.sampleOffset, info.sampleOffset + info.sampleCount * 3)
  }));
}

function detailSceneSignature(scene: SceneData): string {
  const records = scene.parts
    .filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable
    )
    .map((part) => [
      "part",
      part.info.partKey,
      part.info.supplementalKind,
      part.info.wireRadius,
      part.info.materialStyle,
      part.info.colorRgba,
      Array.from(part.samples).map((value) => value.toPrecision(17)).join(",")
    ].join(":"));
  records.push(...scene.models
    .filter((model) => SUPPORT_DETAIL_MODEL_KEY_SET.has(model.modelKey) || model.stableKey.startsWith("pole-decoration:"))
    .map((model) => [
      "model",
      model.stableKey,
      model.modelKey,
      model.positionX.toPrecision(17),
      model.positionY.toPrecision(17),
      model.positionZ.toPrecision(17),
      model.rotationX.toPrecision(17),
      model.rotationY.toPrecision(17),
      model.rotationZ.toPrecision(17),
      model.scaleX.toPrecision(17),
      model.scaleY.toPrecision(17),
      model.scaleZ.toPrecision(17)
    ].join(":")));
  return records.sort().join("\n");
}

const identityTransform = (): ModelTransformInput => ({
  positionX: 0, positionY: 0, positionZ: 0,
  rotationX: 0, rotationY: 0, rotationZ: 0,
  scaleX: 1, scaleY: 1, scaleZ: 1
});

// For what is asked of every pole, whichever ones the draw would leave bare.
function dressEveryPoleAlike(world: Pick<WireBridge, "variationSettings" | "updateVariationSettings">): void {
  expect(world.updateVariationSettings({ ...world.variationSettings(), enabled: false }).ok).toBe(true);
}

function modelBootstrap(): ModelAssemblyBootstrapInput {
  return {
    assemblies: [{
      id: 9901,
      parts: [{
        partId: 1, modelKey: "pole_body", descriptorName: "pole", descriptorVersion: 1,
        fitMode: 1, localTransform: identityTransform(), sockets: []
      }],
      wireSocket: null
    }, {
      id: 9902,
      parts: [{
        partId: 1, modelKey: "hv_crossarm", descriptorName: "crossarm", descriptorVersion: 1,
        fitMode: 0, localTransform: identityTransform(), sockets: [{
          name: "endpoint_mount",
          positionX: 0, positionY: 0, positionZ: 0.12,
          directionX: 0, directionY: 0, directionZ: 1
        }]
      }, {
        partId: 2, modelKey: "pole_belt", descriptorName: "belt", descriptorVersion: 1,
        fitMode: 2, localTransform: identityTransform(), sockets: []
      }],
      wireSocket: null,
      endpointMountSocket: { partId: 1, socketName: "endpoint_mount" }
    }, {
      id: 9903,
      parts: [{
        partId: 1, modelKey: "hv_insulator", descriptorName: "insulator", descriptorVersion: 1,
        fitMode: 0, localTransform: identityTransform(), sockets: [{
          name: "wire",
          positionX: 0, positionY: 0, positionZ: 0.18,
          directionX: 1, directionY: 0, directionZ: 0
        }]
      }],
      wireSocket: { partId: 1, socketName: "wire" }
    }, {
      id: 9904,
      parts: [{
        partId: 1, modelKey: "communication_clamp", descriptorName: "clamp", descriptorVersion: 1,
        fitMode: 0, localTransform: identityTransform(), sockets: [{
          name: "wire",
          positionX: 0, positionY: 0.3, positionZ: 0,
          directionX: 0, directionY: 1, directionZ: 0
        }]
      }],
      wireSocket: { partId: 1, socketName: "wire" }
    }, {
      id: 9905,
      poleSpace: "front",
      poleShare: 1,
      parts: [{
        partId: 1, modelKey: "pole_decoration_x", descriptorName: "poleDecorationX", descriptorVersion: 1,
        fitMode: 0,
        localTransform: {
          positionX: 0.62, positionY: 0.42, positionZ: 7.7,
          rotationX: 0, rotationY: 0, rotationZ: 0,
          scaleX: 1, scaleY: 1, scaleZ: 1
        },
        sockets: [{
          name: "connect_hv_0",
          positionX: -0.6, positionY: -0.18, positionZ: 0.38,
          directionX: -1, directionY: 0, directionZ: 0
        }, {
          name: "connect_hv_1",
          positionX: -0.6, positionY: 0.18, positionZ: 0.38,
          directionX: -1, directionY: 0, directionZ: 0
        }, {
          name: "connect_lv_0",
          positionX: 0.16, positionY: -0.16, positionZ: -0.30,
          directionX: 0, directionY: -1, directionZ: -0.2
        }, {
          name: "connect_lv_1",
          positionX: 0.20, positionY: 0, positionZ: -0.32,
          directionX: 0, directionY: -1, directionZ: -0.2
        }, {
          name: "connect_lv_2",
          positionX: 0.16, positionY: 0.16, positionZ: -0.30,
          directionX: 0, directionY: -1, directionZ: -0.2
        }]
      }],
      wireSocket: null
    }],
    poleAssignments: [
      { poleTypeId: 1, assemblyId: 9901, radiusBaseM: 0.16, radiusTopM: 0.10 },
      { poleTypeId: 2, assemblyId: 9901, radiusBaseM: 0.16, radiusTopM: 0.10 }
    ],
    bundleAssignments: [
      { bundleTemplateId: 101, rowAssemblyId: 9902, endpointAssemblyId: 9903 },
      { bundleTemplateId: 104, rowAssemblyId: 0, endpointAssemblyId: 9904 }
    ]
  };
}

async function productionLikeModelBootstrap(): Promise<ModelAssemblyBootstrapInput> {
  const load = async (url: string) => {
    // Fittings bring their own sockets, so these have to be the real ones.
    const fitting = /[^/]+$/.exec(url)![0];
    const placeholder = ["pole_fittings.glb", "crossarm_hv_1p7m.glb", "hv_phase_1_disc_3.glb", "belt.glb"].includes(fitting) ||
      fitting.startsWith("pole_body_");
    if (!placeholder) {
      vi.stubGlobal("self", globalThis);
      vi.stubGlobal("createImageBitmap", async () => ({ width: 1, height: 1, close() {} }));
      const bytes = await fs.readFile(fileURLToPath(new URL("../src/assets/" + fitting, import.meta.url)));
      return (await new GLTFLoader().parseAsync(
        bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), ""
      )).scene;
    }
    const geometry = new THREE.BoxGeometry(0.1, 0.2, 0.4);
    const source = new THREE.Group();
    for (const [name, space] of [["device_ROOT", "front"], [modelAssetAdapters.leadSupportH01.rootNode, undefined]]) {
      const root = new THREE.Group();
      root.name = name!;
      if (space !== undefined) root.userData = { pole_space: space, pole_share: 0.7 };
      root.add(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial()));
      source.add(root);
    }
    return source;
  };
  const cache = new ModelAssetCache(load);
  return buildDefaultModelBootstrap(await loadModelAssets(cache));
}

function defaultBundlePlacements(): BundlePlacement[] {
  return [
    { id: 1, bundleTemplateId: 101, count: 3, explicit: true, height: 9.2, offset: -0.2, spacing: 0.45 },
    { id: 2, bundleTemplateId: 102, count: 1, explicit: true, height: 7.7, offset: 0, spacing: 0.2 },
    { id: 3, bundleTemplateId: 102, count: 1, explicit: true, height: 7.35, offset: 0, spacing: 0.2 },
    { id: 4, bundleTemplateId: 102, count: 1, explicit: true, height: 7.0, offset: 0, spacing: 0.2 },
    { id: 5, bundleTemplateId: 104, count: 1, explicit: true, height: 5.5, offset: 0, spacing: 0.2 },
    { id: 6, bundleTemplateId: 105, count: 1, explicit: true, height: 5.3, offset: 0, spacing: 0.2 }
  ];
}

function hvBundlePlacement(): BundlePlacement[] {
  return [defaultBundlePlacements()[0]];
}

async function createRestorableSupportDetailBridge(): Promise<WireBridge> {
  const bridge = await WireBridge.create();
  expect(bridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
  const placements = defaultBundlePlacements();
  const base = bridge.generate(
    new Float64Array([0, 0, 0, 12, 0, 0, 12, 8, 0]),
    placements,
    0,
    2,
    0,
    0,
    []
  );
  expect(base.ok, base.error).toBe(true);
  expect(bridge.scene().models.some((model) => model.stableKey.startsWith("pole-decoration:"))).toBe(true);
  return bridge;
}

function uniqueRounded(values: number[]): number[] {
  return [...new Set(values.map((value) => Math.round(value * 1000) / 1000))];
}

function hvEdgeBodies(state: WireStateHandle) {
  return visualParts(state).filter((part) =>
    part.info.kind === 0 && part.info.bundleTemplateId === 101
  );
}

function startPoint(part: ReturnType<typeof visualParts>[number]): [number, number, number] {
  return [part.samples[0], part.samples[1], part.samples[2]];
}

function endPoint(part: ReturnType<typeof visualParts>[number]): [number, number, number] {
  const offset = part.samples.length - 3;
  return [part.samples[offset], part.samples[offset + 1], part.samples[offset + 2]];
}

function distance(a: [number, number, number], b: [number, number, number]): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function samplePoint(samples: Float64Array, index: number): [number, number, number] {
  const offset = index * 3;
  return [samples[offset], samples[offset + 1], samples[offset + 2]];
}

function pointLineDistance(
  point: [number, number, number],
  start: [number, number, number],
  end: [number, number, number]
): number {
  const line = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
  const rel = [point[0] - start[0], point[1] - start[1], point[2] - start[2]];
  const len2 = line[0] * line[0] + line[1] * line[1] + line[2] * line[2];
  const t = len2 > 0
    ? Math.max(0, Math.min(1, (rel[0] * line[0] + rel[1] * line[1] + rel[2] * line[2]) / len2))
    : 0;
  return Math.hypot(
    point[0] - (start[0] + line[0] * t),
    point[1] - (start[1] + line[1] * t),
    point[2] - (start[2] + line[2] * t)
  );
}

function assertSeparatedPoints(points: Array<[number, number, number]>, minDistance: number) {
  for (let index = 0; index < points.length; index += 1) {
    for (let other = index + 1; other < points.length; other += 1) {
      expect(distance(points[index], points[other])).toBeGreaterThan(minDistance);
    }
  }
}

function assertStraightHvSpacing(parts: ReturnType<typeof visualParts>) {
  expect(parts).toHaveLength(3);
  const sorted = [...parts].sort((a, b) => a.info.laneIndex - b.info.laneIndex);
  expect(sorted.map((part) => part.info.laneIndex)).toEqual([0, 1, 2]);
  expect(new Set(sorted.map((part) => part.info.partKey)).size).toBe(3);
  expect(new Set(sorted.map((part) => part.info.sourceSpanId)).size).toBe(3);
  expect(sorted.map((part) => Number(startPoint(part)[1].toFixed(3)))).toEqual([-0.65, -0.2, 0.25]);
  expect(sorted.map((part) => Number(endPoint(part)[1].toFixed(3)))).toEqual([-0.65, -0.2, 0.25]);
  expect(Number((startPoint(sorted[1])[1] - startPoint(sorted[0])[1]).toFixed(3))).toBe(0.45);
  expect(Number((startPoint(sorted[2])[1] - startPoint(sorted[1])[1]).toFixed(3))).toBe(0.45);
  expect(Number((endPoint(sorted[1])[1] - endPoint(sorted[0])[1]).toFixed(3))).toBe(0.45);
  expect(Number((endPoint(sorted[2])[1] - endPoint(sorted[1])[1]).toFixed(3))).toBe(0.45);
}

function modelPosition(model: { positionX: number; positionY: number; positionZ: number }): [number, number, number] {
  return [model.positionX, model.positionY, model.positionZ];
}

function assertThreeYSpacing(points: Array<[number, number, number]>, spacing: number) {
  expect(points).toHaveLength(3);
  const ys = points.map((point) => Number(point[1].toFixed(3))).sort((a, b) => a - b);
  expect(Number((ys[1] - ys[0]).toFixed(3))).toBe(spacing);
  expect(Number((ys[2] - ys[1]).toFixed(3))).toBe(spacing);
}

function assertModelHvInsulatorsSeparatedByPole(state: WireStateHandle) {
  const ports = new Map<string, { ownerPoleId: string }>();
  for (let index = 0; index < state.portCount(); index += 1) {
    const port = state.port(index);
    ports.set(port.id, { ownerPoleId: port.ownerPoleId });
  }
  const groups = new Map<string, Array<[number, number, number]>>();
  for (const model of visualSceneOf(state).models) {
    if (model.modelKey !== "hv_insulator") continue;
    const match = /^port:([^:]+):/.exec(model.stableKey);
    expect(match, model.stableKey).not.toBeNull();
    const port = ports.get(match![1]);
    expect(port, model.stableKey).toBeDefined();
    const group = groups.get(port!.ownerPoleId) ?? [];
    group.push(modelPosition(model));
    groups.set(port!.ownerPoleId, group);
  }
  expect(groups.size).toBeGreaterThan(0);
  for (const points of groups.values()) {
    expect(points.length % 3).toBe(0);
    assertSeparatedPoints(points, 0.05);
  }
}

function expectBootstrapInsulatorSocketsOnStraightHvEndpoints(
  hvParts: ReturnType<typeof visualParts>,
  grips: ReturnType<typeof visualParts>,
  models: ReturnType<typeof visualSceneOf>["models"]
) {
  const sortedParts = [...hvParts].sort((a, b) => a.info.laneIndex - b.info.laneIndex);
  const crossarms = models
    .filter((model) => model.modelKey === "hv_crossarm")
    .sort((a, b) => a.positionX - b.positionX);
  expect(crossarms).toHaveLength(2);
  const assertPole = (poleX: number, partsPoint: typeof startPoint) => {
    const crossarm = crossarms.find((model) => Math.abs(model.positionX - poleX) < 1e-6);
    expect(crossarm).toBeDefined();
    const insulators = models
      .filter((model) => model.modelKey === "hv_insulator" && Math.abs(model.positionX - poleX) < 1e-6)
      .sort((a, b) => a.positionY - b.positionY);
    expect(insulators).toHaveLength(3);
    for (let index = 0; index < sortedParts.length; index += 1) {
      const endpoint = partsPoint(sortedParts[index]);
      const insulator = insulators[index];
      const grip = grips.find(part => part.info.sourceSpanId === sortedParts[index].info.sourceSpanId &&
        distance(endPoint(part), endpoint) < 1e-7);
      expect(grip).toBeDefined();
      expect(distance(startPoint(grip!), [insulator.positionX, insulator.positionY, insulator.positionZ + 0.18]))
        .toBeLessThan(1e-7);
      expect(Number((insulator.positionZ - crossarm!.positionZ).toFixed(6))).toBe(0.12);
      expect(distance(modelPosition(insulator), modelPosition(crossarm!))).toBeGreaterThan(0.05);
    }
  };
  assertPole(0, startPoint);
  assertPole(12, endPoint);
}

function projectionLaneOrder(
  group: ReturnType<typeof visualParts>,
  point: (part: ReturnType<typeof visualParts>[number]) => [number, number, number]
): number[] {
  const sorted = [...group].sort((a, b) => a.info.laneIndex - b.info.laneIndex);
  const centerStart = startPoint(sorted[1]);
  const centerEnd = endPoint(sorted[1]);
  const dx = centerEnd[0] - centerStart[0];
  const dy = centerEnd[1] - centerStart[1];
  const length = Math.hypot(dx, dy);
  expect(length).toBeGreaterThan(1e-9);
  const lateral: [number, number, number] = [-dy / length, dx / length, 0];
  return sorted
    .map((part) => ({
      lane: part.info.laneIndex,
      projection: point(part)[0] * lateral[0] + point(part)[1] * lateral[1]
    }))
    .sort((a, b) => a.projection - b.projection)
    .map((item) => item.lane);
}

function assertHvSeparatedByEdge(state: WireStateHandle) {
  const groups = new Map<string, ReturnType<typeof visualParts>>();
  for (const part of hvEdgeBodies(state)) {
    const existing = groups.get(part.info.sourceEdgeId) ?? [];
    existing.push(part);
    groups.set(part.info.sourceEdgeId, existing);
  }
  expect(groups.size).toBeGreaterThan(0);
  for (const group of groups.values()) {
    expect(group).toHaveLength(3);
    expect(new Set(group.map((part) => part.info.laneIndex))).toEqual(new Set([0, 1, 2]));
    expect(new Set(group.map((part) => part.info.partKey)).size).toBe(3);
    expect(new Set(group.map((part) => part.info.sourceSpanId)).size).toBe(3);
    assertSeparatedPoints(group.map(startPoint), 0.1);
    assertSeparatedPoints(group.map(endPoint), 0.1);
    expect(projectionLaneOrder(group, startPoint)).toEqual(projectionLaneOrder(group, endPoint));
  }
}

function assertNonFlaggedSpanLayoutsAtPortHeight(state: WireStateHandle) {
  const ports = new Map<string, { z: number }>();
  for (let index = 0; index < state.portCount(); index += 1) {
    const port = state.port(index);
    ports.set(port.id, { z: port.z });
  }
  const templates = new Map<number, { enableBranchDownOffset: boolean; branchEndpointOffset: number }>();
  for (let index = 0; index < state.bundleTemplateCount(); index += 1) {
    const template = state.bundleTemplate(index);
    templates.set(template.id, {
      enableBranchDownOffset: template.enableBranchDownOffset,
      branchEndpointOffset: template.branchEndpointOffset
    });
  }
  for (let index = 0; index < state.spanCount(); index += 1) {
    const span = state.span(index);
    const part = visualParts(state).find((candidate) =>
      candidate.info.kind === 0 && candidate.info.sourceSpanId === span.id
    );
    if (part === undefined) continue;
    const template = templates.get(part.info.bundleTemplateId);
    const branchDownEnabled =
      template !== undefined &&
      template.enableBranchDownOffset &&
      template.branchEndpointOffset < -1e-9;
    if (branchDownEnabled) continue;
    const layout = state.spanLayout(span.id);
    expect(layout.ok, layout.error).toBe(true);
    expect(layout.start).not.toBeNull();
    expect(layout.end).not.toBeNull();
    for (const endpoint of [layout.start!, layout.end!]) {
      const port = ports.get(endpoint.portId);
      expect(port, span.id).toBeDefined();
      expect(endpoint.defaultLowerRequired, span.id).toBe(false);
      expect(endpoint.lowerRequired, span.id).toBe(false);
      expect(endpoint.branchDownOffset, span.id).toBeLessThanOrEqual(1e-9);
      expect(Number(endpoint.supportZ.toFixed(6)), span.id).toBe(Number(endpoint.endpointZ.toFixed(6)));
    }
  }
}

function scenePartSnapshot(state: WireStateHandle) {
  return new Map(visualParts(state).map((part) => [
    part.info.partKey,
    {
      version: part.info.sourceVersion,
      samples: [...part.samples]
    }
  ]));
}

function sameSamples(a: number[], b: number[]): boolean {
  return a.length === b.length && a.every((value, index) => Math.abs(value - b[index]) <= 1e-9);
}

function expectSamplesChangedOnlyWithVersionChange(
  before: ReturnType<typeof scenePartSnapshot>,
  after: ReturnType<typeof scenePartSnapshot>
) {
  for (const [key, previous] of before) {
    const next = after.get(key);
    if (next === undefined || sameSamples(previous.samples, next.samples)) continue;
    expect(next.version, key).not.toBe(previous.version);
  }
}

describe("wire wasm smoke", () => {
  let state: WireStateHandle;
  let createState: () => WireStateHandle;
  let wasmBuildSourceHash = "";
  let wasmBuildVersion = "";

  beforeAll(async () => {
    const module = await loadWireModule();
    createState = () => new module.WireState();
    wasmBuildSourceHash = module.wireBuildSourceHash();
    wasmBuildVersion = module.wireBuildVersion();
    state = new module.WireState();
  });

  it("loads the generated wasm module", () => {
    expect(createState).toBeTypeOf("function");
    expect(wasmBuildSourceHash).toMatch(/^(unknown|[0-9a-f]{12})$/);
    expect(wasmBuildVersion).toMatch(/^(unknown|\d+\.\d+\.\d+)$/);
    const loaded = createState();
    expect(loaded.poleCount()).toBe(0);
    loaded.delete();
  });

  it("persists, inspects, applies, extends, and reloads a route bundle variation", () => {
    const runState = createState();
    const rules = [{
      bundleTemplateId: 102,
      minInstances: 1,
      maxInstances: 1,
      conductorCount: 1,
      heightMin: 7.1,
      heightMax: 7.1,
      lateralAbsMin: 0.25,
      lateralAbsMax: 0.25
    }];
    const previewFirst = runState.previewBundleVariation(
      new Float64Array([0, 0, 0, 12, 0, 0]), rules, 12345, -1,
      0, 1, 0, 0, []
    );
    expect(previewFirst.ok, previewFirst.error).toBe(true);
    expect(runState.poleCount()).toBe(0);
    const first = runState.generateBundleVariation(
      new Float64Array([0, 0, 0, 12, 0, 0]), rules, 12345, -1,
      0, 1, 0, 0, []
    );
    expect(first.ok, first.error).toBe(true);
    expect(first.variationId).toMatch(/^\d+$/);
    expect(first.generatedBundleIds).toHaveLength(1);
    expect(first.generatedSpanCount).toBe(previewFirst.generatedSpanCount);

    const inspected = runState.backboneBundleVariationForBundle(first.generatedBundleIds![0]);
    expect(inspected).toMatchObject({
      ok: true,
      found: true,
      variationId: first.variationId,
      routeSeed: 12345,
      preferredSideSign: -1,
      poleTypeId: 1
    });
    expect(inspected.rules).toEqual(rules);
    const initialBundleId = inspected.instances![0].bundleId;
    const portsForBundle = (bundleId: string) => {
      const portIds = new Set(
        Array.from({ length: runState.spanCount() }, (_, index) => runState.span(index))
          .filter((span) => span.bundleId === bundleId)
          .flatMap((span) => [span.portAId, span.portBId])
      );
      return Array.from({ length: runState.portCount() }, (_, index) => runState.port(index))
        .filter((port) => portIds.has(port.id));
    };
    const initialPorts = portsForBundle(initialBundleId);

    const beforeExtendPreview = savedBytes(runState);
    const previewSecond = runState.previewExtendBundleVariation(
      first.variationId!,
      new Float64Array([12, 0, 0, 24, 3, 0]),
      0, 1, 0, 0,
      [{ pointIndex: 0, supportKind: 0, nodeId: first.generatedNodeIds![1] }]
    );
    expect(previewSecond.ok, previewSecond.error).toBe(true);
    expect(sameBytes(savedBytes(runState), beforeExtendPreview)).toBe(true);
    const second = runState.extendBundleVariation(
      first.variationId!,
      new Float64Array([12, 0, 0, 24, 3, 0]),
      0, 1, 0, 0,
      [{ pointIndex: 0, supportKind: 0, nodeId: first.generatedNodeIds![1] }]
    );
    expect(second.ok, second.error).toBe(true);
    expect(second.generatedSpanCount).toBe(previewSecond.generatedSpanCount);
    expect(second.variationId).toBe(first.variationId);

    const changedRules = [{
      ...rules[0],
      heightMin: 7.5,
      heightMax: 7.5,
      lateralAbsMin: 0.45,
      lateralAbsMax: 0.45
    }];
    const applied = runState.applyBackboneBundleVariation(
      first.variationId!, changedRules, 12345, -1, 1
    );
    expect(applied.ok, applied.error).toBe(true);
    const changed = runState.backboneBundleVariation(first.variationId!);
    expect(changed.rules).toEqual(changedRules);
    expect(changed.instances![0].bundleId).toBe(initialBundleId);
    const changedPorts = portsForBundle(initialBundleId);
    expect(Math.max(...changedPorts.map((port) => port.z)))
      .toBeGreaterThan(Math.max(...initialPorts.map((port) => port.z)) + 0.3);
    expect(Math.max(...changedPorts.map((port) => Math.abs(port.y))))
      .toBeGreaterThan(Math.max(...initialPorts.map((port) => Math.abs(port.y))) + 0.1);

    const beforeFailure = savedBytes(runState);
    const rejected = runState.applyBackboneBundleVariation(
      first.variationId!, [{ ...rules[0], minInstances: 2, maxInstances: 1 }],
      99999, -1, 1
    );
    expect(rejected.ok).toBe(false);
    expect(sameBytes(savedBytes(runState), beforeFailure)).toBe(true);
    expect(runState.backboneBundleVariation(first.variationId!).routeSeed).toBe(12345);

    const saved = savedBytes(runState);
    const loaded = createState();
    expect(loaded.loadStateBytes(saved).ok).toBe(true);
    expect(loaded.backboneBundleVariation(first.variationId!)).toMatchObject({
      ok: true,
      found: true,
      routeSeed: 12345,
      rules: changedRules
    });
    const loadedRules = [{
      ...changedRules[0], heightMin: 7.7, heightMax: 7.7
    }];
    const loadedApply = loaded.applyBackboneBundleVariation(
      first.variationId!, loadedRules, 12345, -1, 1
    );
    expect(loadedApply.ok, loadedApply.error).toBe(true);
    expect(loaded.backboneBundleVariation(first.variationId!).rules)
      .toEqual(loadedRules);
    loaded.delete();
    runState.delete();
  });

  it("keeps same-seed route variation placement keys scoped by exact Bundle identity", () => {
    const runState = createState();
    const rules = [{
      bundleTemplateId: 104, minInstances: 1, maxInstances: 1,
      conductorCount: 1, heightMin: 5.2, heightMax: 5.2,
      lateralAbsMin: 0.25, lateralAbsMax: 0.25
    }];
    const first = runState.generateBundleVariation(
      new Float64Array([0, 0, 0, 12, 0, 0]), rules, 88601, -1,
      0, 2, 0, 0, []
    );
    const second = runState.generateBundleVariation(
      new Float64Array([0, 20, 0, 12, 20, 0]), rules, 88601, -1,
      0, 2, 0, 0, []
    );
    expect(first.ok, first.error).toBe(true);
    expect(second.ok, second.error).toBe(true);
    const firstInfo = runState.backboneBundleVariation(first.variationId!);
    const secondBefore = runState.backboneBundleVariation(second.variationId!);
    expect(firstInfo.instances![0].placementKey)
      .toBe(secondBefore.instances![0].placementKey);
    expect(firstInfo.instances![0].bundleId)
      .not.toBe(secondBefore.instances![0].bundleId);

    const changed = [{ ...rules[0], heightMin: 5.7, heightMax: 5.7 }];
    const applied = runState.applyBackboneBundleVariation(
      first.variationId!, changed, 88601, -1, 2
    );
    expect(applied.ok, applied.error).toBe(true);
    expect(runState.backboneBundleVariation(second.variationId!))
      .toEqual(secondBefore);
    runState.delete();
  });

  it("resolves variation branch picks from live instances and excludes zero-count rules", () => {
    const runState = createState();
    const rules = [{
      bundleTemplateId: 104, minInstances: 1, maxInstances: 1,
      conductorCount: 1, heightMin: 5.2, heightMax: 5.2,
      lateralAbsMin: 0.25, lateralAbsMax: 0.25
    }, {
      bundleTemplateId: 101, minInstances: 0, maxInstances: 0,
      conductorCount: 3, heightMin: 9.2, heightMax: 9.2,
      lateralAbsMin: 0.2, lateralAbsMax: 0.2
    }];
    const generated = runState.generateBundleVariation(
      new Float64Array([0, 0, 0, 12, 0, 0]), rules, 88801, -1,
      0, 2, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const edge = runState.backboneEdge(0);
    const nodes = Array.from(
      { length: runState.supportNodeCount() },
      (_, index) => runState.supportNode(index)
    );
    const nodeA = nodes.find((node) => node.id === edge.nodeAId)!;
    const nodeB = nodes.find((node) => node.id === edge.nodeBId)!;
    const pick = {
      hitKind: 2,
      hitId: "0",
      hitX: (nodeA.x + nodeB.x) * 0.5,
      hitY: (nodeA.y + nodeB.y) * 0.5,
      hitZ: (nodeA.z + nodeB.z) * 0.5,
      hasSegmentEndpoints: true,
      segmentNodeAId: edge.nodeAId,
      segmentNodeBId: edge.nodeBId,
      segmentEndpointAX: nodeA.x,
      segmentEndpointAY: nodeA.y,
      segmentEndpointAZ: nodeA.z,
      segmentEndpointBX: nodeB.x,
      segmentEndpointBY: nodeB.y,
      segmentEndpointBZ: nodeB.z
    };
    const resolved = runState.resolveBundleVariationBranchPick(
      pick, generated.variationId!
    );
    expect(resolved.ok, resolved.error).toBe(true);
    expect(resolved.supportKind).toBe(1);
    runState.delete();
  });

  it("routes variation interval branch picks through the Core-owned live scope", async () => {
    const bridge = await WireBridge.create();
    const rules = [{
      bundleTemplateId: 104, minInstances: 1, maxInstances: 1,
      conductorCount: 1, heightMin: 5.2, heightMax: 5.2,
      lateralAbsMin: 0.25, lateralAbsMax: 0.25
    }, {
      bundleTemplateId: 101, minInstances: 0, maxInstances: 0,
      conductorCount: 3, heightMin: 9.2, heightMax: 9.2,
      lateralAbsMin: 0.2, lateralAbsMax: 0.2
    }];
    const first = bridge.generateWireInterval({
      points: [[0, 0, 0], [12, 0, 0]],
      pointSpecs: [null, null],
      bundlePlacements: [],
      intervalM: 0,
      poleTypeId: 2,
      directionMode: 0,
      maxTiltDeg: 0,
      variationRules: rules,
      routeSeed: 88802,
      preferredSideSign: -1
    });
    expect(first.ok, first.error).toBe(true);
    const scene = bridge.scene();
    const edge = scene.backboneEdges[0];
    const nodeA = scene.supportNodes.find((node) => node.id === edge.nodeAId)!;
    const nodeB = scene.supportNodes.find((node) => node.id === edge.nodeBId)!;
    const midpoint: [number, number, number] = [
      (nodeA.x + nodeB.x) * 0.5,
      (nodeA.y + nodeB.y) * 0.5,
      (nodeA.z + nodeB.z) * 0.5
    ];
    const before = savedBytes(bridge);
    const preview = bridge.previewWireInterval({
      points: [[0, 8, 0], midpoint],
      pointSpecs: [null, null],
      targetPick: {
        hitKind: 2,
        hitId: "0",
        hitX: midpoint[0], hitY: midpoint[1], hitZ: midpoint[2],
        hasSegmentEndpoints: true,
        segmentNodeAId: edge.nodeAId,
        segmentNodeBId: edge.nodeBId,
        segmentEndpointAX: nodeA.x,
        segmentEndpointAY: nodeA.y,
        segmentEndpointAZ: nodeA.z,
        segmentEndpointBX: nodeB.x,
        segmentEndpointBY: nodeB.y,
        segmentEndpointBZ: nodeB.z
      },
      bundlePlacements: [],
      intervalM: 0,
      poleTypeId: 2,
      directionMode: 0,
      maxTiltDeg: 0,
      variationId: first.variationId
    });
    expect(preview.ok, preview.error).toBe(true);
    expect(sameBytes(savedBytes(bridge), before)).toBe(true);
  });

  it("does not invent a variation scope for a manually generated Bundle", () => {
    const runState = createState();
    const generated = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      [{ id: 1, bundleTemplateId: 102, count: 1, explicit: true,
        height: 7.4, offset: -0.25, spacing: 0.2 }],
      0, 1, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    expect(runState.backboneBundleVariationForBundle(generated.generatedBundleIds![0]))
      .toMatchObject({ ok: true, found: false });
    runState.delete();
  });

  it("keeps surviving placement identity through a 2 to 4 to 2 density cycle", () => {
    const runState = createState();
    const rule = (count: number) => [{
      bundleTemplateId: 104,
      minInstances: count,
      maxInstances: count,
      conductorCount: 1,
      heightMin: 5.0,
      heightMax: 6.0,
      lateralAbsMin: 0.15,
      lateralAbsMax: 0.9,
    }];
    const generated = runState.generateBundleVariation(
      new Float64Array([0, 0, 0, 16, 0, 0]), rule(2), 884422, -1,
      0, 2, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const initial = runState.backboneBundleVariation(generated.variationId!);
    expect(initial.instances).toHaveLength(2);
    const initialByKey = new Map(initial.instances!.map((item) =>
      [item.placementKey, item.bundleId]
    ));

    const denser = runState.applyBackboneBundleVariation(
      generated.variationId!, rule(4), 884422, -1, 2
    );
    expect(denser.ok, denser.error).toBe(true);
    const four = runState.backboneBundleVariation(generated.variationId!);
    expect(four.instances).toHaveLength(4);
    for (const [key, bundleId] of initialByKey) {
      expect(four.instances!.find((item) => item.placementKey === key)?.bundleId).toBe(bundleId);
    }

    const sparser = runState.applyBackboneBundleVariation(
      generated.variationId!, rule(2), 884422, -1, 2
    );
    expect(sparser.ok, sparser.error).toBe(true);
    const final = runState.backboneBundleVariation(generated.variationId!);
    expect(final.instances).toHaveLength(2);
    expect(new Map(final.instances!.map((item) => [item.placementKey, item.bundleId])))
      .toEqual(initialByKey);

    const rerolled = runState.applyBackboneBundleVariation(
      generated.variationId!, rule(2), 884423, -1, 2
    );
    expect(rerolled.ok, rerolled.error).toBe(true);
    const rerolledInfo = runState.backboneBundleVariation(generated.variationId!);
    expect(rerolledInfo.routeSeed).toBe(884423);
    expect(rerolledInfo.instances!.map((item) => item.placementKey))
      .not.toEqual(initial.instances!.map((item) => item.placementKey));
    runState.delete();
  });

  it("rejects initial zero to one variation Apply without changing descriptor or topology", () => {
    const runState = createState();
    const initialRules = [
      {
        bundleTemplateId: 102, minInstances: 1, maxInstances: 1,
        conductorCount: 1, heightMin: 7.2, heightMax: 7.2,
        lateralAbsMin: 0.25, lateralAbsMax: 0.25
      },
      {
        bundleTemplateId: 105, minInstances: 0, maxInstances: 0,
        conductorCount: 1, heightMin: 5.1, heightMax: 5.1,
        lateralAbsMin: 0.25, lateralAbsMax: 0.25
      }
    ];
    const generated = runState.generateBundleVariation(
      new Float64Array([0, 0, 0, 12, 0, 0]), initialRules, 7001, -1,
      0, 1, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const before = savedBytes(runState);
    const requested = [initialRules[0], { ...initialRules[1], minInstances: 1, maxInstances: 1 }];

    const rejected = runState.applyBackboneBundleVariation(
      generated.variationId!, requested, 7001, -1, 1
    );

    expect(rejected.ok).toBe(false);
    expect(rejected.error).toContain("zero-instance variation");
    expect(sameBytes(savedBytes(runState), before)).toBe(true);
    expect(runState.backboneBundleVariation(generated.variationId!).rules).toEqual(initialRules);
    runState.delete();
  });

  it("keeps non-Auto final viewer samples on the resolved sag parabola", () => {
    const runState = createState();
    expect(runState.updateVariationSettings({ ...runState.variationSettings(), enabled: false }).ok).toBe(true);
    const bundleTemplate = Array.from({ length: runState.bundleTemplateCount() }, (_, index) =>
      runState.bundleTemplate(index)
    ).find((template) => template.id === 102);
    expect(bundleTemplate).toBeDefined();
    const cableTemplate = Array.from({ length: runState.cableTemplateCount() }, (_, index) =>
      runState.cableTemplate(index)
    ).find((template) => template.id === bundleTemplate!.cableTemplateId);
    expect(cableTemplate).toBeDefined();
    const updated = runState.updateCableTemplate({
      ...cableTemplate!,
      sagFactor: 0.025,
      continuityPolicy: 1,
      supplementalEnabled: false
    }, []);
    expect(updated.ok, updated.error).toBe(true);

    const generated = runState.generatePlacements(
      new Float64Array([0, 0, 0, 20, 0, 0]),
      [{ id: 1, bundleTemplateId: 102, count: 1, explicit: true,
         height: 7.7, offset: 0, spacing: 0.2 }],
      0, 1, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const bodies = visualParts(runState).filter((part) =>
      part.info.kind === 0 && part.info.bundleTemplateId === 102
    );
    expect(bodies).toHaveLength(1);
    const body = bodies[0];
    const pointCount = body.samples.length / 3;
    expect(pointCount).toBeGreaterThan(2);
    const start = startPoint(body);
    const end = endPoint(body);
    expect(end[0] - start[0]).toBe(20);
    expect(end[2]).toBe(start[2]);
    const anchorU = 1 / (pointCount - 1);
    const anchorChordZ = start[2] + (end[2] - start[2]) * anchorU;
    const resolvedSag = (anchorChordZ - body.samples[5]) /
      (4 * anchorU * (1 - anchorU));
    expect(resolvedSag).toBeCloseTo(0.5, 9);
    for (let index = 0; index < pointCount; index += 1) {
      const u = index / (pointCount - 1);
      const chordZ = start[2] + (end[2] - start[2]) * u;
      const expectedZ = chordZ - resolvedSag * 4 * u * (1 - u);
      expect(Math.abs(body.samples[index * 3 + 2] - expectedZ),
        `viewer sample ${index} at u=${u}`).toBeLessThanOrEqual(1e-12);
    }
    runState.delete();
  });

  it("returns machine-readable edit error kinds from wasm operations", () => {
    const runState = createState();
    const validation = runState.generatePlacements(
      new Float64Array([Number.NaN, 0, 0, 12, 0, 0]),
      hvBundlePlacement(),
      0,
      2,
      0,
      0,
      []
    );
    expect(validation.ok).toBe(false);
    expect(validation.failureCategory).toBe(CommitFailureCategory.InvalidInput);
    expect(validation.reasonCode).toBe("invalid_input");

    const unsupported = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      [],
      0,
      2,
      0,
      0,
      []
    );
    expect(unsupported.ok).toBe(false);
    expect(unsupported.failureCategory).toBe(CommitFailureCategory.NotImplemented);
    expect(unsupported.reasonCode).toBe("not_implemented");
    runState.delete();
  });

  it("previews one wire interval through the commit generator without mutating state", () => {
    const runState = createState();
    expect(runState.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const points = new Float64Array([0, 0, 0, 20, 4, 0]);
    const placements = hvBundlePlacement();
    const before = savedBytes(runState);

    const preview = runState.previewPlacements(points, placements, 0, 1, 0, 12, []);
    expect(preview.ok, preview.error).toBe(true);
    expect(preview.generatedPoleIds).toHaveLength(2);
    expect(preview.generatedSpanIds).toHaveLength(3);
    expect(decodeVisualParts(preview).length).toBeGreaterThan(0);
    expect(preview.poles).toHaveLength(2);
    expect(sameBytes(savedBytes(runState), before)).toBe(true);
    expect(runState.poleCount()).toBe(0);

    const generated = runState.generatePlacements(points, placements, 0, 1, 0, 12, []);
    expect(generated.ok, generated.error).toBe(true);
    expect(generated.generatedPoleIds).toEqual(preview.generatedPoleIds);
    expect(generated.generatedSpanIds).toEqual(preview.generatedSpanIds);
    const committedParts = visualParts(runState);
    const previewSamples = new Float64Array(preview.samples);
    const previewByKey = new Map(decodeVisualParts(preview).map((part) => [
      part.partKey,
      [...previewSamples.subarray(part.sampleOffset, part.sampleOffset + part.sampleCount * 3)]
    ]));
    for (const part of committedParts) {
      expect(previewByKey.get(part.info.partKey)).toEqual([...part.samples]);
    }
    runState.delete();
  });

  it("continues previewing and committing wire intervals after two committed corners", () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);

    let placements = defaultBundlePlacements();
    const first = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0]), placements, 0, 2, 0, 12, []
    );
    expect(first.ok, first.error).toBe(true);
    expect(first.generatedPoleIds).toHaveLength(2);
    expect(first.generatedBundleIds).toBeDefined();
    expect(first.generatedPoleIds).toBeDefined();
    placements = placements.map((placement, index) => ({
      ...placement,
      generatedBundleId: first.generatedBundleIds![index]
    }));

    const secondStart = first.generatedPoleIds!.at(-1)!;
    const second = runState.generatePlacements(
      new Float64Array([12, 0, 0, 12, 10, 0]), placements, 0, 2, 0, 12,
      [{ pointIndex: 0, supportKind: 0, nodeId: secondStart }]
    );
    expect(second.ok, second.error).toBe(true);
    expect(second.generatedPoleIds).toHaveLength(1);
    expect(second.generatedPoleIds).toBeDefined();

    const beforeThird = savedBytes(runState);
    const thirdStart = second.generatedPoleIds!.at(-1)!;
    const third = runState.previewPlacements(
      new Float64Array([12, 10, 0, 0, 10, 0]), placements, 0, 2, 0, 12,
      [{ pointIndex: 0, supportKind: 0, nodeId: thirdStart }]
    );
    expect(third.ok, third.error).toBe(true);
    expect(sameBytes(savedBytes(runState), beforeThird)).toBe(true);

    const thirdCommitted = runState.generatePlacements(
      new Float64Array([12, 10, 0, 0, 10, 0]), placements, 0, 2, 0, 12,
      [{ pointIndex: 0, supportKind: 0, nodeId: thirdStart }]
    );
    expect(thirdCommitted.ok, thirdCommitted.error).toBe(true);
    expect(thirdCommitted.generatedPoleIds).toHaveLength(1);
    expect(thirdCommitted.generatedPoleIds).toBeDefined();

    const fourthStart = thirdCommitted.generatedPoleIds!.at(-1)!;
    const fourth = runState.generatePlacements(
      new Float64Array([0, 10, 0, 0, 20, 0]), placements, 0, 2, 0, 12,
      [{ pointIndex: 0, supportKind: 0, nodeId: fourthStart }]
    );
    expect(fourth.ok, fourth.error).toBe(true);
    expect(fourth.generatedPoleIds).toHaveLength(1);
    expect(fourth.generatedPoleIds).toBeDefined();

    const beforeFifth = savedBytes(runState);
    const fifthStart = fourth.generatedPoleIds!.at(-1)!;
    const fifth = runState.previewPlacements(
      new Float64Array([0, 20, 0, 10, 20, 0]), placements, 0, 2, 0, 12,
      [{ pointIndex: 0, supportKind: 0, nodeId: fifthStart }]
    );
    expect(fifth.ok, fifth.error).toBe(true);
    expect(sameBytes(savedBytes(runState), beforeFifth)).toBe(true);
    runState.delete();
  });

  it("creates twelve independent model-aware wire routes without stale session state", () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);

    for (let routeIndex = 0; routeIndex < 12; routeIndex += 1) {
      const originX = routeIndex * 30;
      let placements = defaultBundlePlacements();
      const first = runState.generatePlacements(
        new Float64Array([originX, 0, 0, originX + 12, 0, 0]),
        placements,
        0,
        2,
        0,
        12,
        []
      );
      expect(first.ok, `route ${routeIndex} first: ${first.error}`).toBe(true);
      expect(first.generatedPoleIds, `route ${routeIndex} first poles`).toHaveLength(2);
      expect(first.generatedBundleIds, `route ${routeIndex} bundle ids`).toBeDefined();
      placements = placements.map((placement, index) => ({
        ...placement,
        generatedBundleId: first.generatedBundleIds![index]
      }));

      const secondStart = first.generatedPoleIds!.at(-1)!;
      const beforePreview = savedBytes(runState);
      const secondPoints = new Float64Array([
        originX + 12, 0, 0,
        originX + 12, 10, 0
      ]);
      const nodeSpecs = [{ pointIndex: 0, supportKind: 0, nodeId: secondStart }];
      const preview = runState.previewPlacements(
        secondPoints, placements, 0, 2, 0, 12, nodeSpecs
      );
      expect(preview.ok, `route ${routeIndex} preview: ${preview.error}`).toBe(true);
      expect(sameBytes(savedBytes(runState), beforePreview), `route ${routeIndex} preview atomicity`).toBe(true);

      const second = runState.generatePlacements(
        secondPoints, placements, 0, 2, 0, 12, nodeSpecs
      );
      expect(second.ok, `route ${routeIndex} second: ${second.error}`).toBe(true);
      expect(second.generatedPoleIds, `route ${routeIndex} second poles`).toHaveLength(1);
    }

    expect(runState.poleCount()).toBe(36);
    expect(visualSceneOf(runState).models.length).toBeGreaterThan(36);
    runState.delete();
  });

  it("bootstraps one straight communication fixture per Port", () => {
    const modelState = createState();
    const configured = modelState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const generated = modelState.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [104], 0, 2, [0], 0, 7, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const models = visualSceneOf(modelState).models;
    expect(models.filter((model) => model.modelKey === "pole_body")).toHaveLength(2);
    expect(models.filter((model) => model.modelKey === "communication_clamp")).toHaveLength(2);
    expect(new Set(models.map((model) => model.stableKey)).size).toBe(models.length);
    modelState.delete();
  });

  it("keeps the current state unchanged when model bootstrap configure or load fails", () => {
    const target = createState();
    const generated = target.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [102], 0, 1, [0], 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const before = savedBytes(target);

    const invalid = modelBootstrap();
    invalid.bundleAssignments[0].endpointAssemblyId = 9999;
    const configured = target.configureModelAssemblies(invalid);
    expect(configured.ok).toBe(false);
    expect(sameBytes(savedBytes(target), before)).toBe(true);

    const source = createState();
    const sourceConfigured = source.configureModelAssemblies(modelBootstrap());
    expect(sourceConfigured.ok, sourceConfigured.error).toBe(true);
    const sourceGenerated = source.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [101], 0, 1, [0], 0, 0, []
    );
    expect(sourceGenerated.ok, sourceGenerated.error).toBe(true);

    const loaded = target.loadStateBytesWithModels(savedBytes(source), invalid, false);
    expect(loaded.ok).toBe(false);
    expect(sameBytes(savedBytes(target), before)).toBe(true);

    source.delete();
    target.delete();
  });

  it("hands over numbers that outlive the next growth of its memory", () => {
    const wire = createState();
    const scene = wire.visualSceneUpdate();
    const lists = wire.sceneListChanges();
    const given = [scene.partFields, scene.modelFields, scene.samples, lists.poles.fields, lists.nodes.fields, lists.edges.fields];
    expect(given.map(({ buffer, byteLength }) => buffer.byteLength === byteLength)).toEqual(given.map(() => true));
  });

  it("undoes and redoes one wire edit at a time across settings, tilt and placement", () => {
    const wire = createState();
    try {
      const place = (y: number) => wire.generate(
        new Float64Array([0, y, 0, 30, y, 0, 60, y, 0]), [101], 0, 1, [0], 0, 0, []
      );
      const first = place(0);
      expect(first.ok, first.error).toBe(true);
      const versions = [savedBytes(wire)];
      wire.visualSceneUpdate();
      expect(place(50).ok).toBe(true);
      versions.push(savedBytes(wire));
      const second = wire.visualSceneUpdate();
      expect(second.whole).toBe(false);
      expect(second.partCount).toBeGreaterThan(0);
      expect(wire.undoLastEdit().ok).toBe(true);
      const inverse = wire.visualSceneUpdate();
      expect(inverse.whole).toBe(false);
      expect(inverse.removedCount).toBe(second.partCount);
      expect(wire.poleCount()).toBe(3);
      expect(wire.redoLastEdit().ok).toBe(true);
      expect(wire.visualSceneUpdate().partCount).toBe(second.partCount);
      expect(wire.poleCount()).toBe(6);
      expect(wire.applyPoleTilt([first.generatedPoleIds![0]], 1).ok).toBe(true);
      versions.push(savedBytes(wire));
      expect(sameBytes(versions[1], versions[2])).toBe(false);
      expect(wire.updateLayoutSettings({ ...wire.layoutSettings(), cornerThresholdDeg: 55 }).ok).toBe(true);
      versions.push(savedBytes(wire));
      for (const expected of versions.slice(0, -1).reverse()) {
        expect(wire.undoLastEdit().ok).toBe(true);
        expect(sameBytes(savedBytes(wire), expected)).toBe(true);
      }
      expect(wire.layoutSettings().cornerThresholdDeg).toBe(70);
      wire.beginPreviewEdit();
      expect(wire.updateLayoutSettings({ ...wire.layoutSettings(), cornerThresholdDeg: 45 }).ok).toBe(true);
      wire.cancelPreviewEdit();
      expect(wire.applyPoleTilt(["99999999"], 1).ok).toBe(false);
      for (const expected of versions.slice(1)) {
        expect(wire.redoLastEdit().ok).toBe(true);
        expect(sameBytes(savedBytes(wire), expected)).toBe(true);
      }
      expect(wire.undoLastEdit().ok).toBe(true);
      expect(wire.updateLayoutSettings({ ...wire.layoutSettings(), cornerThresholdDeg: 51 }).ok).toBe(true);
      expect(wire.redoLastEdit().ok).toBe(false);
      expect(wire.loadStateBytes(versions[0]).ok).toBe(true);
      expect(wire.undoDepth()).toBe(0);
    } finally {
      wire.delete();
    }
  });

  it("keeps the scene lists in step with the world across edits, undo and redo", async () => {
    const bridge = await WireBridge.create();
    const reader = await WireBridge.create();
    try {
      const lists = (from: WireBridge) => {
        const { poles, supportNodes, backboneEdges } = from.scene();
        const sorted = (items: unknown[]) => items.map((item) => JSON.stringify(item)).sort();
        return { poles: sorted(poles), nodes: sorted(supportNodes), edges: sorted(backboneEdges) };
      };
      const expectSame = () => {
        expect(reader.loadStateBytes(savedBytes(bridge)).ok).toBe(true);
        const kept = lists(bridge);
        expect(kept).toEqual(lists(reader));
        return kept.poles.length;
      };
      const place = (y: number) => bridge.generate(new Float64Array([0, y, 0, 30, y, 0, 60, y, 0]),
        defaultBundlePlacements().slice(0, 1));
      expect(place(0).ok).toBe(true);
      expect(expectSame()).toBe(3);
      expect(place(50).ok).toBe(true);
      expect(expectSame()).toBe(6);
      expect(bridge.undoLastEdit().ok).toBe(true);
      expect(expectSame()).toBe(3);
      expect(bridge.redoLastEdit().ok).toBe(true);
      expect(expectSame()).toBe(6);
    } finally {
      bridge.dispose();
      reader.dispose();
    }
  });

  it("resolves default Bundle placement through Core", () => {
    const placement = state.resolveDefaultBundlePlacement(101, 1, 3);
    expect(placement.ok, placement.error).toBe(true);
    expect(placement.height).toBeCloseTo(11.15, 6);
    expect(placement.offset).toBeCloseTo(0.0, 6);
    expect(placement.spacing).toBeCloseTo(0.45, 6);
  });

  afterAll(() => {
    state.delete();
  });

  it("generates a finite two-point route", () => {
    const result = state.generate(new Float64Array([0, 0, 0, 20, 0, 0]), [102], 0, 1, [0], 0, 0, []);

    expect(result.ok, result.error).toBe(true);
    expect(result.generatedPoleCount).toBe(2);
    expect(result.generatedSpanCount).toBeGreaterThan(0);
    const parts = visualParts(state);
    expect(parts.length).toBeGreaterThan(0);
    expect(new Set(parts.map((part) => part.info.partKey)).size).toBe(parts.length);
    expect(parts.filter((part) => part.info.supplementalKind === 1)).toHaveLength(
      result.generatedSpanCount
    );

    for (const { info, samples } of parts) {
      expect(samples).toBeInstanceOf(Float64Array);
      expect(samples.length).toBe(info.sampleCount * 3);
      expect([...samples].every(Number.isFinite)).toBe(true);
    }
  });

  it("keeps duplicate-template source bundle identity for a mid-edge branch", () => {
    const branchState = createState();
    const placements = [{
      id: 1, bundleTemplateId: 105, count: 1, explicit: true,
      height: 5.3, offset: 0, spacing: 0.2
    }, {
      id: 2, bundleTemplateId: 105, count: 1, explicit: true,
      height: 5.8, offset: 0.25, spacing: 0.2
    }];
    const base = branchState.generatePlacements(
      new Float64Array([0, 0, 0, 20, 0, 0]), placements, 0, 2, 0, 0, []
    );
    expect(base.ok, base.error).toBe(true);
    expect(base.generatedBundleIds).toHaveLength(2);

    expect(branchState.backboneEdgeCount()).toBe(1);
    const edge = branchState.backboneEdge(0);
    const nodes = Array.from(
      { length: branchState.supportNodeCount() },
      (_, index) => branchState.supportNode(index)
    );
    const nodeA = nodes.find((node) => node.id === edge.nodeAId)!;
    const nodeB = nodes.find((node) => node.id === edge.nodeBId)!;
    const resolved = branchState.resolveBranchPick({
      hitKind: 2,
      hitId: "0",
      hitX: 10,
      hitY: 0,
      hitZ: 0,
      hasSegmentEndpoints: true,
      segmentNodeAId: edge.nodeAId,
      segmentNodeBId: edge.nodeBId,
      segmentEndpointAX: nodeA.x,
      segmentEndpointAY: nodeA.y,
      segmentEndpointAZ: nodeA.z,
      segmentEndpointBX: nodeB.x,
      segmentEndpointBY: nodeB.y,
      segmentEndpointBZ: nodeB.z
    }, [105]);
    expect(resolved.ok, resolved.error).toBe(true);

    const branch = branchState.generatePlacements(
      new Float64Array([
        resolved.positionX, resolved.positionY, resolved.positionZ,
        10, 8, 0
      ]),
      placements.map((placement, index) => ({
        ...placement,
        generatedBundleId: base.generatedBundleIds![index]
      })),
      0, 2, 0, 0,
      [{ pointIndex: 0, supportKind: resolved.supportKind, nodeId: resolved.nodeId }]
    );
    expect(branch.ok, branch.error).toBe(true);
    expect(branch.generatedSpanCount).toBe(2);
    branchState.delete();
  });

  it("bootstraps straight HV assemblies and returns model instances in the scene payload", () => {
    const modelState = createState();
    const bootstrap = modelBootstrap();
    const configured = modelState.configureModelAssemblies(bootstrap);
    expect(configured.ok, configured.error).toBe(true);
    const generated = modelState.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [101], 0, 1, [0], 0, 7, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const models = visualSceneOf(modelState).models;
    expect(models.filter((model) => model.modelKey === "pole_body")).toHaveLength(2);
    expect(models.filter((model) => model.modelKey === "hv_crossarm")).toHaveLength(2);
    expect(models.filter((model) => model.modelKey === "pole_belt")).toHaveLength(2);
    expect(models.filter((model) => model.modelKey === "hv_insulator")).toHaveLength(6);
    expect(new Set(models.map((model) => model.stableKey)).size).toBe(models.length);
    expect(models.every((model) => [
      model.positionX, model.positionY, model.positionZ,
      model.rotationX, model.rotationY, model.rotationZ,
      model.scaleX, model.scaleY, model.scaleZ
    ].every(Number.isFinite))).toBe(true);

    const saved = savedBytes(modelState);
    const loadedState = createState();
    const loaded = loadedState.loadStateBytesWithModels(saved, bootstrap, false);
    expect(loaded.ok, loaded.error).toBe(true);
    expect(visualSceneOf(loadedState).models).toEqual(models);
    modelState.delete();
    loadedState.delete();
  });

  it("does not expose obsolete HV row-step connectors in the web scene", () => {
    const modelState = createState();
    const configured = modelState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const generated = modelState.generate(
      new Float64Array([0, 0, 0, 10, 0, 0, 5, 8.660254037844386, 0]),
      [101], 0, 1, [0], 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const obsoleteConnectors = visualParts(modelState).filter((part) =>
      part.info.kind === 5 || part.info.partKey.startsWith("support-arm:")
    );
    expect(obsoleteConnectors).toHaveLength(0);
    expect(visualSceneOf(modelState).models.some((model) => model.modelKey === "hv_insulator")).toBe(true);
    modelState.delete();
  });

  it("spreads two pole decorations across poles and keeps each pole on its own", async () => {
    const bootstrap = modelBootstrap();
    const base = bootstrap.assemblies.find((assembly) => assembly.id === 9905)!;
    // A second variation one metre higher, so a pole's instance and the wires
    // that end on it can be told apart by height alone.
    base.poleShare = 0.5;
    bootstrap.assemblies.push({
      ...base,
      id: 9906,
      parts: base.parts.map((part) => ({
        ...part,
        modelKey: "pole_decoration_y",
        localTransform: { ...part.localTransform, positionZ: part.localTransform.positionZ + 1 }
      }))
    });

    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(bootstrap).ok).toBe(true);
    const generated = bridge.generate(
      new Float64Array(Array.from({ length: 16 }, (_, i) => [26 * i, 0, 0]).flat()),
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const scene = bridge.scene();
    const decorations = scene.models.filter((model) => model.stableKey.startsWith("pole-decoration:"));
    expect(decorations.length).toBeGreaterThan(1);
    expect(new Set(decorations.map((model) => model.modelKey)))
      .toEqual(new Set(["pole_decoration_x", "pole_decoration_y"]));

    const leads = scene.parts.filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable);
    expect(leads.length).toBeGreaterThan(0);
    // The wires are built in another translation unit. If it picked its own
    // assembly, a wire would end a metre off the sockets of what stands there.
    const socketHeights = base.parts[0].sockets.map((socket) => socket.positionZ);
    for (const lead of leads) {
      const [x, y, z] = lead.samples.slice(-3);
      const near = (model: (typeof decorations)[number]) => Math.hypot(model.positionX - x, model.positionY - y);
      const device = decorations.reduce((a, b) => (near(b) < near(a) ? b : a));
      expect(Math.min(...socketHeights.map((height) => Math.abs(device.positionZ + height - z)))).toBeLessThan(1e-6);
    }
  });

  it("turns the pole decoration to the same yaw as the row fittings on that pole", async () => {
    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    dressEveryPoleAlike(bridge);
    const generated = bridge.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const models = bridge.scene().models;
    const poleOf = (stableKey: string) => stableKey.split(":")[1];
    const rowYaws = new Map<string, number[]>();
    const poleYaws = new Map<string, number>();
    for (const model of models) {
      if (model.stableKey.startsWith("row:")) {
        const yaws = rowYaws.get(poleOf(model.stableKey)) ?? [];
        yaws.push(model.rotationZ);
        rowYaws.set(poleOf(model.stableKey), yaws);
      } else if (model.stableKey.startsWith("pole:")) {
        poleYaws.set(poleOf(model.stableKey), model.rotationZ);
      }
    }
    const decorations = models.filter((model) => model.stableKey.startsWith("pole-decoration:"));
    expect(decorations.length).toBeGreaterThan(0);
    const same = (a: number, b: number) => Math.abs(((a - b) % 360 + 540) % 360 - 180) < 1e-6;
    for (const decoration of decorations) {
      const yaws = rowYaws.get(poleOf(decoration.stableKey)) ?? [];
      // A quarter off the row it taps: the fitting faces away from the pole,
      // while the row frame faces along the wires.
      expect(yaws.some((yaw) => same(yaw - 90, decoration.rotationZ)), decoration.stableKey).toBe(true);
    }
    // The corner pole points along neither leg, so a fitting that followed the
    // pole instead of a row would sit at an angle no row fitting uses.
    expect(decorations.some((decoration) =>
      !same(poleYaws.get(poleOf(decoration.stableKey))! - 90, decoration.rotationZ)
    )).toBe(true);
  });

  it("carries the high voltage drop through the lead support on the row", async () => {
    const bootstrap = modelBootstrap();
    const row = bootstrap.assemblies.find((assembly) => assembly.id === 9902)!;
    // Socket at the part origin, so the instance the scene reports is the
    // point the wire has to touch.
    row.parts.push({
      partId: 3, modelKey: "lead_support_h_01",
      descriptorName: "leadSupport", descriptorVersion: 1,
      fitMode: 0,
      localTransform: {
        positionX: 0.30, positionY: -0.55, positionZ: -0.08,
        rotationX: 0, rotationY: 0, rotationZ: 0, scaleX: 1, scaleY: 1, scaleZ: 1
      },
      sockets: [{
        name: "lead_hv_0",
        positionX: 0, positionY: 0, positionZ: 0,
        directionX: 1, directionY: 0, directionZ: 0
      }]
    });

    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(bootstrap).ok).toBe(true);
    const generated = bridge.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const scene = bridge.scene();

    const supports = scene.models
      .filter((model) => model.modelKey === "lead_support_h_01")
      .map((model) => [model.positionX, model.positionY, model.positionZ] as [number, number, number]);
    expect(supports.length).toBeGreaterThan(0);

    const taps = scene.parts.filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable &&
      part.info.bundleTemplateId === 101
    );
    for (const tap of taps) {
      const samples = Array.from({ length: tap.info.sampleCount }, (_, i) => samplePoint(tap.samples, i));
      const touches = supports.some((point) => samples.some((p) => distance(p, point) < 1e-9));
      expect(touches).toBe(tap.info.laneIndex === 0);
    }
  });

  it("derives pole decoration model and local curves in the core visual output", async () => {
    const rawState = createState();
    expect(rawState.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const rawGenerated = rawState.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(rawGenerated.ok, rawGenerated.error).toBe(true);
    expect(visualSceneOf(rawState).models.some((model) =>
      SUPPORT_DETAIL_MODEL_KEY_SET.has(model.modelKey)
    )).toBe(true);
    expect(visualParts(rawState).some((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable
    )).toBe(true);
    rawState.delete();

    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const generated = bridge.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const beforeSceneState = savedBytes(bridge);
    const scene = bridge.scene();
    expect(sameBytes(savedBytes(bridge), beforeSceneState)).toBe(true);
    const models = scene.models;
    expect(models.some((model) => model.modelKey === SUPPORT_DETAIL_SCENE_EXPECTED_MODEL_KEYS[0])).toBe(true);
    expect(models.filter((model) => model.modelKey === "pc6_cutout_proxy")).toHaveLength(0);
    expect(models.filter((model) => model.modelKey === "arrester_gl_b6g_proxy")).toHaveLength(0);
    expect(models.filter((model) => model.modelKey === "hv_triplex_termination_60_proxy")).toHaveLength(0);
    expect(models.filter((model) => model.modelKey === "aerial_optical_closure_rca3ao_proxy")).toHaveLength(0);
    expect(models.some((model) =>
      model.modelKey === "detail_transformer_box" || model.modelKey === "detail_inline_device"
    )).toBe(false);
    const decorations = models.filter((model) => model.modelKey === SUPPORT_DETAIL_SCENE_EXPECTED_MODEL_KEYS[0]);
    expect(decorations.length).toBeGreaterThan(0);
    expect(decorations.every((model) => model.stableKey.startsWith("pole-decoration:"))).toBe(true);
    expect(decorations.every((model) =>
      model.scaleX === 1 && model.scaleY === 1 && model.scaleZ === 1
    )).toBe(true);

    const detailParts = scene.parts;
    expect(detailParts.filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable
    ).length).toBeGreaterThanOrEqual(7);
    expect(detailParts.filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.inlineCable
    )).toHaveLength(0);
    for (const node of scene.supportNodes) {
      const taps = detailParts.filter((p) => p.info.sourceNodeId === node.id &&
        p.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable);
      expect(taps.filter((p) => p.info.bundleTemplateId === 101).map((p) => p.info.laneIndex).sort())
        .toEqual([0, 1]);
      expect(taps.filter((p) => p.info.bundleTemplateId === 102)).toHaveLength(1);
      for (const tap of taps) {
        const body = detailParts.find((p) => p.info.kind === 0 && p.info.sourceSpanId === tap.info.sourceSpanId)!;
        const start = samplePoint(tap.samples, 0);
        const gaps = Array.from({ length: body.info.sampleCount - 1 }, (_, i) =>
          pointLineDistance(start, samplePoint(body.samples, i), samplePoint(body.samples, i + 1)));
        expect(Math.min(...gaps)).toBeLessThan(1e-9);
        expect(Math.min(distance(start, samplePoint(body.samples, 0)),
          distance(start, samplePoint(body.samples, body.info.sampleCount - 1)))).toBeGreaterThan(0.1);
      }
    }
    const hvTapCables = detailParts.filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable &&
      part.info.bundleTemplateId === 101
    );
    expect(hvTapCables.length).toBeGreaterThanOrEqual(2);
    expect(hvTapCables.every((part) => Math.floor(part.samples.length / 3) >= 5)).toBe(true);
    const hvEdgeAppearance = scene.parts.find((part) =>
      part.info.kind === 0 && part.info.bundleTemplateId === 101
    )?.info;
    expect(hvEdgeAppearance).toBeDefined();
    const hvLocalCables = hvTapCables;
    expect(hvLocalCables).not.toHaveLength(0);
    expect(hvLocalCables.every((part) =>
      part.info.wireRadius === hvEdgeAppearance!.wireRadius &&
      part.info.materialStyle === hvEdgeAppearance!.materialStyle &&
      part.info.colorRgba === hvEdgeAppearance!.colorRgba
    )).toBe(true);
    const lvLeads = detailParts.filter((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable &&
      part.info.bundleTemplateId === 102
    );
    expect(lvLeads.length).toBeGreaterThanOrEqual(3);
    expect(lvLeads.every((part) => Math.floor(part.samples.length / 3) >= 5)).toBe(true);
    const lvEdgeAppearance = scene.parts.find((part) =>
      part.info.kind === 0 && part.info.bundleTemplateId === 102
    )?.info;
    expect(lvEdgeAppearance).toBeDefined();
    expect(lvLeads.every((part) =>
      part.info.wireRadius === lvEdgeAppearance!.wireRadius &&
      part.info.materialStyle === lvEdgeAppearance!.materialStyle &&
      part.info.colorRgba === lvEdgeAppearance!.colorRgba
    )).toBe(true);
    const repeatedBridge = await WireBridge.create();
    expect(repeatedBridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const repeated = repeatedBridge.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(repeated.ok, repeated.error).toBe(true);
    expect(detailSceneSignature(repeatedBridge.scene())).toBe(detailSceneSignature(scene));

    const restorableBridge = await createRestorableSupportDetailBridge();
    const restorableSaved = savedBytes(restorableBridge);
    const restorableSignature = detailSceneSignature(restorableBridge.scene());
    const restoredBridge = await WireBridge.create();
    expect(restoredBridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const loaded = restoredBridge.loadStateBytes(restorableSaved);
    expect(loaded.ok, loaded.error).toBe(true);
    expect(detailSceneSignature(restoredBridge.scene())).toBe(restorableSignature);
  });

  it("does not attach support equipment detail to an optical-only scene fixture", async () => {
    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const generated = bridge.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      [105], 0, 1,
      [0], 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const scene = bridge.scene();
    expect(scene.models.filter((model) =>
      SUPPORT_DETAIL_MODEL_KEY_SET.has(model.modelKey)
    )).toHaveLength(0);
    expect(scene.parts.some((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable
    )).toBe(false);
  });

  it("leaves off a device while one of the lines it ties to is missing", async () => {
    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const generated = bridge.generate(
      SUPPORT_DETAIL_SCENE_POINTS,
      [101], 0, 1,
      [0], 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const scene = bridge.scene();
    expect(scene.models.some((model) => model.modelKey === SUPPORT_DETAIL_SCENE_EXPECTED_MODEL_KEYS[0])).toBe(false);
    expect(scene.parts.some((part) =>
      part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable
    )).toBe(false);
  });

  it("seats branch sockets on the drawn conductors and binds only a shared outlet", async () => {
    const config = modelBootstrap();
    const fittings = await productionLikeModelBootstrap();
    const tap = fittings.assemblies.find((a) => a.id === 9209)!;
    const binding = fittings.assemblies.find((a) => a.id === 9210)!;
    config.assemblies.push(tap, binding);
    config.bundleAssignments[0].tapAssemblyId = tap.id;
    config.bundleAssignments.push({ bundleTemplateId: 102, rowAssemblyId: 0, endpointAssemblyId: 0,
      outletBindingAssemblyId: binding.id });
    const device = config.assemblies.find((a) => a.id === 9905)!.parts[0];
    for (const s of device.sockets.filter((s) => s.name.startsWith("connect_lv_"))) {
      Object.assign(s, { positionX: 0, positionY: -0.5, positionZ: 0, directionX: 0, directionY: 0, directionZ: 1 });
    }
    const drop = tap.parts[0].sockets.find((s) => s.name === "drop")!;
    for (const count of [1, 3]) {
      const bridge = await WireBridge.create();
      expect(bridge.configureModelAssemblies(config).ok).toBe(true);
      dressEveryPoleAlike(bridge);
      const made = bridge.generate(new Float64Array([0, 0, 0, 20, 0, 0, 25, 18, 0]),
        defaultBundlePlacements().slice(0, count + 1));
      expect(made.ok, made.error).toBe(true);
      const scene = bridge.scene();
      for (const node of scene.supportNodes) {
        const leads = scene.parts.filter((p) => p.info.sourceNodeId === node.id && p.info.supplementalKind === 3);
        const fixtures = scene.models.filter((m) => m.stableKey.startsWith(`lead:${node.id}:`));
        const connectors = fixtures.filter((m) => m.modelKey === "branch_connector");
        expect(connectors).toHaveLength(2);
        for (const m of connectors) {
          const rad = THREE.MathUtils.degToRad;
          const rot = new THREE.Euler(rad(m.rotationX), rad(m.rotationY), rad(m.rotationZ), "ZYX");
          const center = new THREE.Vector3(m.positionX, m.positionY, m.positionZ);
          const end = new THREE.Vector3(drop.positionX, drop.positionY, drop.positionZ).applyEuler(rot).add(center);
          // The branch sets out inside the conductor and leaves through the fitting.
          const lead = leads.find((p) => end.distanceTo(new THREE.Vector3(...samplePoint(p.samples, 1))) < 1e-7)!;
          expect(lead).toBeDefined();
          const body = scene.parts.find((p) => p.info.kind === 0 && p.info.sourceSpanId === lead.info.sourceSpanId)!;
          const gap = Math.min(...Array.from({ length: body.info.sampleCount - 1 }, (_, i) =>
            pointLineDistance([m.positionX, m.positionY, m.positionZ], samplePoint(body.samples, i),
              samplePoint(body.samples, i + 1))));
          expect(gap).toBeLessThan(1e-8);
          const grip = scene.parts.find(p => p.info.supplementalKind === 5 &&
            p.info.sourceSpanId === lead.info.sourceSpanId && p.info.sourceNodeId === node.id);
          if (grip) {
            const eye = new THREE.Vector3(...samplePoint(grip.samples, 0));
            const seat = new THREE.Vector3(...samplePoint(grip.samples, grip.info.sampleCount - 1));
            expect(center.clone().sub(seat).dot(seat.clone().sub(eye).normalize())).toBeGreaterThan(0.30);
          }
        }
        const ties = fixtures.filter((m) => m.modelKey === "outlet_binding");
        expect(ties).toHaveLength(count === 1 ? 0 : 1);
        for (const m of ties) {
          for (const lead of leads.filter((p) => p.info.bundleTemplateId === 102)) {
            const n = lead.info.sampleCount;
            expect(pointLineDistance([m.positionX, m.positionY, m.positionZ], samplePoint(lead.samples, n - 1),
              samplePoint(lead.samples, n - 2))).toBeLessThan(1e-8);
          }
        }
      }
      const saved = savedBytes(bridge);
      expect(bridge.loadStateBytes(saved).ok).toBe(true);
      const fixtures = (s: SceneData) => s.models.filter((m) => m.stableKey.startsWith("lead:"))
        .sort((a, b) => a.stableKey.localeCompare(b.stableKey));
      expect(fixtures(bridge.scene())).toEqual(fixtures(scene));
      bridge.dispose();
    }
  });

  it("routes three independent LV carriers from a common outlet around the pole", async () => {
    const bootstrap = modelBootstrap();
    const part = bootstrap.assemblies.find((a) => a.id === 9905)!.parts[0];
    // Upright outlet on the side of the shaft opposite the available terminal span.
    for (const socket of part.sockets.filter((s) => s.name.startsWith("connect_lv_"))) {
      Object.assign(socket, { positionX: -0.62, positionY: -0.20, positionZ: 0,
        directionX: 0, directionY: 0, directionZ: 1 });
    }
    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(bootstrap).ok).toBe(true);
    dressEveryPoleAlike(bridge);
    const generated = bridge.generate(new Float64Array([0, 0, 0, 20, 0, 0, 40, 0, 0]),
      defaultBundlePlacements().slice(0, 4));
    expect(generated.ok, generated.error).toBe(true);
    const scene = bridge.scene();
    let obstructed = false;
    for (const pole of scene.poles) {
      const node = scene.supportNodes.find((n) => n.poleId === pole.id)!;
      const leads = scene.parts.filter((p) => p.info.sourceNodeId === node.id && p.info.bundleTemplateId === 102 &&
        p.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable);
      expect(new Set(leads.map((p) => p.info.sourceBundleId)).size).toBe(3);
      expect(leads).toHaveLength(3);
      const outlet = samplePoint(leads[0].samples, leads[0].info.sampleCount - 1);
      for (const lead of leads) {
        const tap = samplePoint(lead.samples, 0);
        const exit = samplePoint(lead.samples, lead.info.sampleCount - 2);
        obstructed ||= pointLineDistance([pole.positionX, pole.positionY, 0],
          [exit[0], exit[1], 0], [tap[0], tap[1], 0]) < 0.1;
        expect(samplePoint(lead.samples, lead.info.sampleCount - 1)).toEqual(outlet);
        expect(pointLineDistance([outlet[0], outlet[1], outlet[2] + 0.01], outlet, exit)).toBeLessThan(1e-9);
        for (let i = 1; i < lead.info.sampleCount; ++i) {
          const a = samplePoint(lead.samples, i - 1);
          const b = samplePoint(lead.samples, i);
          const gap = pointLineDistance([pole.positionX, pole.positionY, 0], [a[0], a[1], 0], [b[0], b[1], 0]);
          expect(gap - lead.info.wireRadius).toBeGreaterThan(0.1);
        }
      }
    }
    expect(obstructed, "fixture includes a carrier on the far side of the shaft").toBe(true);
  });

  it("refreshes decoration parts and sockets when restoring an updated assembly", async () => {
    const beforeBootstrap = modelBootstrap();
    const beforeAssembly = beforeBootstrap.assemblies.find((entry) => entry.id === 9905)!;
    beforeAssembly.parts.push({
      ...structuredClone(beforeAssembly.parts[0]), partId: 2, modelKey: "retired_decoration_part", sockets: []
    });
    const before = await WireBridge.create();
    expect(before.configureModelAssemblies(beforeBootstrap).ok).toBe(true);
    expect(before.generate(SUPPORT_DETAIL_SCENE_POINTS, [101, 102], 0, 1, [3, 1], 0, 8, []).ok).toBe(true);
    const source = before.scene();
    const sourcePorts = before.allPorts();
    const sourceSpans = before.allSpans();
    const saved = savedBytes(before);
    const afterBootstrap = modelBootstrap();
    const afterPart = afterBootstrap.assemblies.find((entry) => entry.id === 9905)!.parts[0];
    afterPart.localTransform.positionX += 0.17;
    const restored = await WireBridge.create();
    expect(restored.configureModelAssemblies(afterBootstrap).ok).toBe(true);
    const loaded = restored.loadStateBytes(saved);
    expect(loaded.ok, loaded.error).toBe(true);
    const scene = restored.scene();
    expect(scene.models.some((model) => model.modelKey === "retired_decoration_part")).toBe(false);
    expect(restored.allPorts()).toEqual(sourcePorts);
    expect(restored.allSpans()).toEqual(sourceSpans);
    expect(scene.models.filter((model) => !model.stableKey.startsWith("pole-decoration:")))
      .toEqual(source.models.filter((model) => !model.stableKey.startsWith("pole-decoration:")));
    const decorations = scene.models.filter((model) => model.stableKey.startsWith("pole-decoration:"));
    expect(decorations).toHaveLength(scene.poles.length);
    for (const model of decorations) {
      const previous = source.models.find((entry) => entry.stableKey === model.stableKey)!;
      const rotation = new THREE.Euler(
        THREE.MathUtils.degToRad(model.rotationX), THREE.MathUtils.degToRad(model.rotationY),
        THREE.MathUtils.degToRad(model.rotationZ), "ZYX"
      );
      const displacement = new THREE.Vector3(0.17, 0, 0).applyEuler(rotation);
      expect(new THREE.Vector3(model.positionX - previous.positionX,
        model.positionY - previous.positionY, model.positionZ - previous.positionZ)
        .distanceTo(displacement)).toBeLessThan(1e-9);
      const nodeId = scene.supportNodes.find((node) => node.poleId === model.stableKey.split(":")[1])!.id;
      const curves = scene.parts.filter((part) => part.info.sourceNodeId === nodeId &&
        part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable);
      expect(curves.length).toBeGreaterThan(0);
      for (const curve of curves) {
        const old = source.parts.find((part) => part.info.partKey === curve.info.partKey)!;
        expect(new THREE.Vector3().fromArray(curve.samples, curve.samples.length - 3)
          .sub(new THREE.Vector3().fromArray(old.samples, old.samples.length - 3))
          .distanceTo(displacement)).toBeLessThan(1e-9);
        expect(Array.from(curve.samples.subarray(0, 3))).toEqual(Array.from(old.samples.subarray(0, 3)));
      }
    }
    before.dispose();
    restored.dispose();
  });

  it("upgrades an older saved row assembly during restore", () => {
    const oldState = createState();
    const oldBootstrap = modelBootstrap();
    expect(oldState.configureModelAssemblies(oldBootstrap).ok).toBe(true);
    expect(oldState.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [101], 0, 1, [0], 0, 0, []
    ).ok).toBe(true);
    const oldModels = visualSceneOf(oldState).models;

    const upgraded = modelBootstrap();
    const row = upgraded.assemblies.find((assembly) => assembly.id === 9902)!;
    row.parts[0].localTransform.positionX = 0.17;
    row.parts[0].sockets[0].positionZ = 0.04;
    row.endpointMountSocket = { partId: 1, socketName: "endpoint_mount" };

    const restored = createState();
    const loaded = restored.loadStateBytesWithModels(savedBytes(oldState), upgraded, false);
    expect(loaded.ok, loaded.error).toBe(true);
    const newModels = visualSceneOf(restored).models;
    expect(new Set(newModels.map((model) => model.stableKey)))
      .toEqual(new Set(oldModels.map((model) => model.stableKey)));
    const oldCrossarm = oldModels.find((model) => model.modelKey === "hv_crossarm")!;
    const newCrossarm = newModels.find((model) => model.stableKey === oldCrossarm.stableKey)!;
    expect(newCrossarm.contentVersion).not.toBe(oldCrossarm.contentVersion);
    expect(Math.hypot(
      newCrossarm.positionX - oldCrossarm.positionX,
      newCrossarm.positionY - oldCrossarm.positionY,
      newCrossarm.positionZ - oldCrossarm.positionZ
    )).toBeGreaterThan(0.17);
    const oldInsulator = oldModels.find((model) => model.modelKey === "hv_insulator")!;
    const newInsulator = newModels.find((model) => model.stableKey === oldInsulator.stableKey)!;
    expect(newInsulator.contentVersion).not.toBe(oldInsulator.contentVersion);
    expect(Math.hypot(
      newInsulator.positionX - oldInsulator.positionX,
      newInsulator.positionY - oldInsulator.positionY,
      newInsulator.positionZ - oldInsulator.positionZ
    )).toBeGreaterThan(0.05);
    oldState.delete();
    restored.delete();
  });

  it("applies generation-time tilt when a max tilt is requested", () => {
    const tilted = createState();
    const generated = tilted.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [102], 0, 1, [0], 0, 9.5, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const poles = Array.from({ length: tilted.poleCount() }, (_, index) => tilted.pole(index));
    expect(poles.length).toBeGreaterThan(0);
    expect(
      poles.some((pole) => Math.abs(pole.rotationX) > 0.01 || Math.abs(pole.rotationY) > 0.01)
    ).toBe(true);
    tilted.delete();

    const flat = createState();
    const plain = flat.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]), [102], 0, 1, [0], 0, 0, []
    );
    expect(plain.ok, plain.error).toBe(true);
    const plainPoles = Array.from({ length: flat.poleCount() }, (_, index) => flat.pole(index));
    expect(
      plainPoles.every(
        (pole) => Math.abs(pole.rotationX) < 1e-9 && Math.abs(pole.rotationY) < 1e-9
      )
    ).toBe(true);
    flat.delete();
  });

  it.each([
    ["straight", [0, 0, 0, 12, 0, 0]],
    ["corner", Array.from(SUPPORT_DETAIL_SCENE_POINTS)],
    ["reverse", [12, 0, 0, 0, 0, 0]]
  ])("keeps decoration datums and sockets on the tilted pole axis: %s", async (_name, points) => {
    const bridge = await WireBridge.create();
    const bootstrap = modelBootstrap();
    const assembly = bootstrap.assemblies.find((entry) => entry.id === 9905)!;
    expect(bridge.configureModelAssemblies(bootstrap).ok).toBe(true);
    const generated = bridge.generate(
      new Float64Array(points),
      SUPPORT_DETAIL_SCENE_BUNDLE_TEMPLATE_IDS, 0, 1,
      SUPPORT_DETAIL_SCENE_COUNTS, 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);

    const poleIds = bridge.scene().poles.map((pole) => pole.id);
    const tilted = bridge.applyPoleTilt(poleIds, 9.5);
    expect(tilted.ok, tilted.error).toBe(true);

    const scene = bridge.scene();
    const decorations = scene.models.filter((model) =>
      model.modelKey === SUPPORT_DETAIL_SCENE_EXPECTED_MODEL_KEYS[0]
    );
    expect(decorations).toHaveLength(scene.poles.length);
    const local = assembly.parts[0].localTransform;
    for (const decoration of decorations) {
      const poleId = decoration.stableKey.split(":")[1];
      const owner = scene.poles.find((pole) => pole.id === poleId)!;
      const rotation = (model: { rotationX: number; rotationY: number; rotationZ: number }) => new THREE.Euler(
        ...[model.rotationX, model.rotationY, model.rotationZ].map(THREE.MathUtils.degToRad) as [number, number, number],
        "ZYX"
      );
      const poleUp = new THREE.Vector3(0, 0, 1).applyEuler(rotation(owner));
      const modelRotation = rotation(decoration);
      expect(new THREE.Vector3(0, 0, 1).applyEuler(modelRotation).distanceTo(poleUp),
        `pole ${poleId}: decoration changed the physical pole axis`).toBeLessThan(1e-9);

      // The point opposite the part's horizontal offset is the authored pole
      // axis datum. Turning the assembly must leave that datum on the pole.
      const datum = new THREE.Vector3(-local.positionX, -local.positionY, 0)
        .applyEuler(modelRotation)
        .add(new THREE.Vector3(decoration.positionX, decoration.positionY, decoration.positionZ));
      const expected = new THREE.Vector3(owner.positionX, owner.positionY, owner.positionZ)
        .addScaledVector(poleUp, local.positionZ);
      const drift = datum.clone().sub(expected);
      const along = drift.dot(poleUp);
      expect(drift.addScaledVector(poleUp, -along).length(),
        `pole ${poleId}: mount datum left the pole axis`).toBeLessThan(1e-9);
      expect(Math.abs(along)).toBeLessThan(0.25);

      const nodeId = scene.supportNodes.find((node) => node.poleId === poleId)!.id;
      const cables = scene.parts.filter((part) => part.info.sourceNodeId === nodeId &&
        part.info.supplementalKind === SUPPORT_DETAIL_SCENE_EXPECTED_SUPPLEMENTAL_KINDS.localCable);
      expect(cables.length).toBeGreaterThan(0);
      for (const cable of cables) {
        // The section identity carries the assembly and socket ordinal. A
        // corner can have two edge endpoints with the same carrier lane index.
        const section = cable.info.partKey.split(":s:")[1].split(":");
        expect(Number(section[2])).toBe(assembly.id);
        const socket = assembly.parts[0].sockets[Number(section[3]) - 1];
        expect(socket).toBeDefined();
        const endpoint = new THREE.Vector3(socket.positionX, socket.positionY, socket.positionZ)
          .applyEuler(modelRotation)
          .add(new THREE.Vector3(decoration.positionX, decoration.positionY, decoration.positionZ));
        const last = new THREE.Vector3().fromArray(cable.samples, cable.samples.length - 3);
        expect(last.distanceTo(endpoint), `pole ${poleId}: cable missed its rendered socket`).toBeLessThan(1e-9);
      }
    }
    bridge.dispose();
  });

  it("exposes a shared run id for through edge bodies", () => {
    const runState = createState();
    const result = runState.generate(
      new Float64Array([0, 0, 0, 20, 0, 0, 20, 10, 0]), [102], 0, 1, [0], 0, 0, []
    );
    expect(result.ok, result.error).toBe(true);

    const edgeBodies = visualParts(runState).map((part) => part.info)
      .filter((part) => part.kind === 0 && part.bundleTemplateId === 102 && part.laneIndex === 0);

    expect(edgeBodies).toHaveLength(2);
    expect(edgeBodies[0].runId).toBeGreaterThan(0);
    expect(edgeBodies[1].runId).toBe(edgeBodies[0].runId);
    runState.delete();
  });

  it("generates the viewer default bundle selection together", () => {
    const result = state.generate(
      new Float64Array([0, 10, 0, 20, 10, 0]),
      [102, 101, 104, 105],
      0,
      2,
      [0, 0, 0, 0],
      0,
      0,
      []
    );

    expect(result.ok, result.error).toBe(true);
    expect(result.generatedSpanCount).toBeGreaterThanOrEqual(4);
  });

  it("separates fresh straight HV phases by the requested lane spacing", () => {
    const runState = createState();
    const result = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      hvBundlePlacement(),
      0,
      2,
      0,
      0,
      []
    );
    expect(result.ok, result.error).toBe(true);
    expect(result.generatedSpanCount).toBe(3);
    assertStraightHvSpacing(hvEdgeBodies(runState));
    runState.delete();
  });

  it("separates model-aware fresh straight HV endpoint fixtures and curve endpoints", () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const result = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      hvBundlePlacement(),
      0,
      2,
      0,
      0,
      []
    );
    expect(result.ok, result.error).toBe(true);
    const hvParts = hvEdgeBodies(runState);
    assertStraightHvSpacing(hvParts);
    const models = visualSceneOf(runState).models;
    const insulators = models.filter((model) => model.modelKey === "hv_insulator");
    expect(insulators).toHaveLength(6);
    assertThreeYSpacing(insulators.slice(0, 3).map(modelPosition), 0.45);
    assertThreeYSpacing(insulators.slice(3, 6).map(modelPosition), 0.45);
    assertThreeYSpacing(hvParts.map(startPoint), 0.45);
    assertThreeYSpacing(hvParts.map(endPoint), 0.45);
    expectBootstrapInsulatorSocketsOnStraightHvEndpoints(hvParts, visualParts(runState).filter(p => p.info.supplementalKind === 5), models);
    runState.delete();
  });

  it("separates fresh viewer default HV phases before any branch completion", () => {
    const runState = createState();
    const result = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      defaultBundlePlacements(),
      0,
      2,
      0,
      0,
      []
    );
    expect(result.ok, result.error).toBe(true);
    expect(result.generatedSpanCount).toBe(8);
    assertStraightHvSpacing(hvEdgeBodies(runState));
    assertHvSeparatedByEdge(runState);
    runState.delete();
  });

  it("keeps every HV edge separated when completing a T and cross with viewer default placements", () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const placements = defaultBundlePlacements();
    const base = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0, 12, 8, 0]),
      placements,
      0,
      2,
      0,
      0,
      []
    );
    expect(base.ok, base.error).toBe(true);
    expect(base.generatedSpanCount).toBe(16);
    assertHvSeparatedByEdge(runState);
    assertModelHvInsulatorsSeparatedByPole(runState);
    const baseHvSpanIds = new Set(hvEdgeBodies(runState).map((part) => part.info.sourceSpanId));
    const baseSnapshot = scenePartSnapshot(runState);

    const poleB = runState.pole(1);
    const bd = runState.generatePlacements(
      new Float64Array([poleB.positionX, poleB.positionY, poleB.positionZ, 12, -8, 0]),
      placements,
      0,
      1,
      0,
      0,
      [{ pointIndex: 0, supportKind: 0, nodeId: poleB.id }]
    );
    expect(bd.ok, bd.error).toBe(true);
    expect(bd.generatedSpanCount).toBe(8);
    const afterBdHvParts = hvEdgeBodies(runState);
    expect(afterBdHvParts).toHaveLength(9);
    const bdHvParts = afterBdHvParts.filter((part) => !baseHvSpanIds.has(part.info.sourceSpanId));
    expect(bdHvParts).toHaveLength(3);
    expect(uniqueRounded(bdHvParts.map((part) => part.info.laneIndex))).toHaveLength(3);
    assertHvSeparatedByEdge(runState);
    assertModelHvInsulatorsSeparatedByPole(runState);
    const bdHvSpanIds = new Set(afterBdHvParts.map((part) => part.info.sourceSpanId));
    const bdSnapshot = scenePartSnapshot(runState);
    expectSamplesChangedOnlyWithVersionChange(baseSnapshot, bdSnapshot);

    const eb = runState.generatePlacements(
      new Float64Array([20, 0, 0, poleB.positionX, poleB.positionY, poleB.positionZ]),
      placements,
      0,
      1,
      0,
      0,
      [{ pointIndex: 1, supportKind: 0, nodeId: poleB.id }]
    );
    expect(eb.ok, eb.error).toBe(true);
    expect(eb.generatedSpanCount).toBe(8);
    const completedHvParts = hvEdgeBodies(runState);
    expect(completedHvParts).toHaveLength(12);
    const ebHvParts = completedHvParts.filter((part) => !bdHvSpanIds.has(part.info.sourceSpanId));
    expect(ebHvParts).toHaveLength(3);
    expect(uniqueRounded(ebHvParts.map((part) => part.info.laneIndex))).toHaveLength(3);
    assertHvSeparatedByEdge(runState);
    assertModelHvInsulatorsSeparatedByPole(runState);
    expectSamplesChangedOnlyWithVersionChange(bdSnapshot, scenePartSnapshot(runState));
    runState.delete();
  });

  it("restores a model-aware T branch with viewer default placements", () => {
    const runState = createState();
    const bootstrap = modelBootstrap();
    const configured = runState.configureModelAssemblies(bootstrap);
    expect(configured.ok, configured.error).toBe(true);
    const hvTemplate = runState.bundleTemplate(0);
    expect(hvTemplate.id).toBe(101);
    expect(hvTemplate.enableBranchDownOffset).toBe(true);
    expect(hvTemplate.branchEndpointOffset).toBe(-0.55);
    const placements = defaultBundlePlacements();
    const base = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0, 12, 8, 0]),
      placements,
      0,
      2,
      0,
      12,
      []
    );
    expect(base.ok, base.error).toBe(true);

    const poleB = runState.pole(1);
    const branch = runState.generatePlacements(
      new Float64Array([-5, 4, 0, poleB.positionX, poleB.positionY, poleB.positionZ]),
      placements,
      0,
      2,
      0,
      12,
      [{ pointIndex: 1, supportKind: 0, nodeId: poleB.id }]
    );
    expect(branch.ok, branch.error).toBe(true);
    expect(branch.generatedSpanCount).toBe(8);

    const restored = createState();
    const loaded = restored.loadStateBytesWithModels(savedBytes(runState), bootstrap, false);
    expect(loaded.ok, loaded.error).toBe(true);
    expect(visualSceneOf(restored).models.some((model) => model.modelKey === "hv_crossarm")).toBe(true);
    expect(visualSceneOf(restored).models.some((model) => model.modelKey === "hv_insulator")).toBe(true);
    assertHvSeparatedByEdge(restored);
    assertModelHvInsulatorsSeparatedByPole(restored);
    assertNonFlaggedSpanLayoutsAtPortHeight(restored);
    runState.delete();
    restored.delete();
  });

  it("keeps a repro T branch HV support slot at the requested port height", () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const placements = defaultBundlePlacements();
    const base = runState.generatePlacements(
      new Float64Array([
        17.397, 23.190, 0,
        10.065, -2.878, 0,
        23.238, -21.868, 0
      ]),
      placements,
      0,
      2,
      0,
      12,
      []
    );
    expect(base.ok, base.error).toBe(true);
    const baseHvSpanIds = new Set(hvEdgeBodies(runState).map((part) => part.info.sourceSpanId));

    const poleB = runState.pole(1);
    const branch = runState.generatePlacements(
      new Float64Array([
        -5.477, 4.187, 0,
        poleB.positionX, poleB.positionY, poleB.positionZ
      ]),
      placements,
      0,
      2,
      0,
      12,
      [{ pointIndex: 1, supportKind: 0, nodeId: poleB.id }]
    );
    expect(branch.ok, branch.error).toBe(true);
    expect(branch.generatedSpanCount).toBe(8);
    const afterBranchHvParts = hvEdgeBodies(runState);
    expect(afterBranchHvParts).toHaveLength(9);
    const newBranchHvParts = afterBranchHvParts.filter((part) => !baseHvSpanIds.has(part.info.sourceSpanId));
    expect(newBranchHvParts).toHaveLength(3);
    expect(uniqueRounded(newBranchHvParts.map((part) => part.info.laneIndex))).toEqual([0, 1, 2]);

    const bHvPorts = Array.from({ length: runState.portCount() }, (_, index) => runState.port(index))
      .filter((port) => port.ownerPoleId === poleB.id && port.category === 0);
    expect(bHvPorts).toHaveLength(12);

    const bHvRows = visualSceneOf(runState).models
      .filter((model) => model.modelKey === "hv_crossarm" && model.stableKey.startsWith(`row:${poleB.id}:`));
    expect(bHvRows).toHaveLength(2);
    expect(Math.abs(bHvRows[0].positionZ - bHvRows[1].positionZ)).toBeGreaterThan(0.1);
    assertHvSeparatedByEdge(runState);
    assertModelHvInsulatorsSeparatedByPole(runState);
    assertNonFlaggedSpanLayoutsAtPortHeight(runState);
    runState.delete();
  });

  it("keeps production-bootstrap non-branch-down edge endpoints at port height on reverse T branch", async () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(await productionLikeModelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const placements = defaultBundlePlacements();
    const base = runState.generatePlacements(
      new Float64Array([
        17.397, 23.190, 0,
        10.065, -2.878, 0,
        23.238, -21.868, 0
      ]),
      placements,
      0,
      1,
      0,
      12,
      []
    );
    expect(base.ok, base.error).toBe(true);

    const poleB = runState.pole(1);
    const branch = runState.generatePlacements(
      new Float64Array([
        -5.477, 4.187, 0,
        poleB.positionX, poleB.positionY, poleB.positionZ
      ]),
      placements,
      0,
      1,
      0,
      12,
      [{ pointIndex: 1, supportKind: 0, nodeId: poleB.id }]
    );
    expect(branch.ok, branch.error).toBe(true);
    expect(branch.generatedSpanCount).toBe(8);
    assertHvSeparatedByEdge(runState);
    assertNonFlaggedSpanLayoutsAtPortHeight(runState);
    runState.delete();
  });

  it("uses branch-down template flags, not HV category, on the production viewer pole type", async () => {
    const runState = createState();
    const configured = runState.configureModelAssemblies(await productionLikeModelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const hvTemplate = runState.bundleTemplate(0);
    const lvTemplate = runState.bundleTemplate(1);
    expect(hvTemplate.id).toBe(101);
    expect(lvTemplate.id).toBe(102);
    expect(runState.updateBundleTemplate({
      ...hvTemplate,
      enableBranchDownOffset: false,
      branchEndpointOffset: -0.275
    }).ok).toBe(true);
    expect(runState.updateBundleTemplate({
      ...lvTemplate,
      enableBranchDownOffset: true,
      branchEndpointOffset: -0.325
    }).ok).toBe(true);
    const placements = [
      defaultBundlePlacements()[0],
      defaultBundlePlacements()[1]
    ];
    const base = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0, 12, 8, 0]),
      placements,
      0,
      2,
      0,
      12,
      []
    );
    expect(base.ok, base.error).toBe(true);
    const baseHvSpanIds = new Set(hvEdgeBodies(runState).map((part) => part.info.sourceSpanId));
    const poleB = runState.pole(1);
    const branch = runState.generatePlacements(
      new Float64Array([-5, 4, 0, poleB.positionX, poleB.positionY, poleB.positionZ]),
      placements,
      0,
      2,
      0,
      12,
      [{ pointIndex: 1, supportKind: 0, nodeId: poleB.id }]
    );
    expect(branch.ok, branch.error).toBe(true);
    expect(branch.generatedSpanCount).toBe(4);
    const newHvParts = hvEdgeBodies(runState)
      .filter((part) => !baseHvSpanIds.has(part.info.sourceSpanId));
    expect(newHvParts).toHaveLength(3);
    for (let index = 0; index < runState.spanCount(); index += 1) {
      const span = runState.span(index);
      const part = visualParts(runState).find((candidate) =>
        candidate.info.kind === 0 && candidate.info.sourceSpanId === span.id
      );
      if (part === undefined) continue;
      const layout = runState.spanLayout(span.id);
      expect(layout.ok, layout.error).toBe(true);
      const endpoints = [layout.start!, layout.end!];
      if (part.info.bundleTemplateId === 101) {
        for (const endpoint of endpoints) {
          expect(endpoint.defaultLowerRequired, span.id).toBe(false);
          expect(endpoint.lowerRequired, span.id).toBe(false);
          expect(endpoint.branchDownOffset, span.id).toBeLessThanOrEqual(1e-9);
        }
      } else if (part.info.bundleTemplateId === 102 && endpoints.some((endpoint) => endpoint.defaultLowerRequired)) {
        expect(endpoints.some((endpoint) => endpoint.branchDownOffset > 0.1)).toBe(true);
      }
    }
    assertHvSeparatedByEdge(runState);
    runState.delete();
  });

  it("preserves edited placement when loading with models and rejects invalid updates atomically", async () => {
    const state = createState();
    try {
      const config = await productionLikeModelBootstrap();
      const hv = config.bundleAssignments.find(a => a.bundleTemplateId === 101)!;
      hv.inlineMinSpanM = 30;
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      expect(state.generatePlacements(new Float64Array([0, 0, 0, 18, 0, 0]), hvBundlePlacement(), 0, 1, 0, 0, []).ok).toBe(true);
      const beads = () => visualSceneOf(state).models.filter(m => m.modelKey === "strain_bead");
      expect(beads()).toHaveLength(0);
      const saved = savedBytes(state);
      hv.inlineMinSpanM = 4;
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      expect(beads()).toHaveLength(1);
      expect(state.loadStateBytesWithModels(saved, config, false).ok).toBe(true);
      expect(beads()).toHaveLength(0);
      const before = savedBytes(state);
      for (const invalid of [-1, NaN, Infinity]) {
        hv.tapInsetM = invalid;
        expect(state.configureModelAssemblies(config).ok).toBe(false);
        expect(sameBytes(savedBytes(state), before)).toBe(true);
      }
    } finally {
      state.delete();
    }
  });

  it.each([1, 2])("cuts the ground wire and optical cable at the authored sockets on pole type %i and preserves the messenger", async (poleTypeId) => {
    const state = createState();
    try {
      const config = await productionLikeModelBootstrap();
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      dressEveryPoleAlike(state);
      const rows = [
        { id: 1, bundleTemplateId: 101, count: 3, explicit: true, height: 11.15, offset: 0, spacing: 0.62 },
        { id: 2, bundleTemplateId: 105, count: 1, explicit: true, height: 7.4, offset: -0.22, spacing: 0.2 }
      ];
      expect(state.generatePlacements(new Float64Array([0, 0, 0, 18, 0, 0, 8, 5, 0]), rows, 0, poleTypeId, 0, 0, []).ok).toBe(true);
      const verify = () => {
        const parts = visualParts(state);
        const models = visualSceneOf(state).models;
        expect(new Set(parts.map(p => p.info.partKey)).size).toBe(parts.length);
        for (const kind of ["bead", "closure"]) {
          const fittings = config.assemblies.find(a => a.id === (kind === "bead" ? 9212 : 9213))!.parts;
          const modelsOnLine = models.filter(m => fittings.some(f => f.modelKey === m.modelKey));
          expect(modelsOnLine).toHaveLength(2);
          for (const m of modelsOnLine) {
            const center = new THREE.Vector3(m.positionX, m.positionY, m.positionZ);
            const rad = THREE.MathUtils.degToRad;
            const rotation = new THREE.Euler(rad(m.rotationX), rad(m.rotationY), rad(m.rotationZ), "ZYX");
            const line = parts.filter(p => kind === "bead" ? p.info.supplementalKind === 4 :
              p.info.bundleTemplateId === 105 && p.info.kind === 0);
            const sockets = fittings.find(f => f.modelKey === m.modelKey)!.sockets.filter(s => ["line_in", "line_out"].includes(s.name));
            expect(sockets).toHaveLength(2);
            const members = kind === "bead" ? 1 :
              Array.from({ length: state.bundleTemplateCount() }, (_, i) => state.bundleTemplate(i))
                .find(t => t.id === 105)!.spanVisualAssembly.visualMemberCount;
            const connected = sockets.flatMap(socket => {
              const world = new THREE.Vector3(socket.positionX, socket.positionY, socket.positionZ).applyEuler(rotation).add(center);
              const match = line.filter(p => [startPoint(p), endPoint(p)].some(end =>
                world.distanceTo(new THREE.Vector3(...end)) < 1e-6));
              expect(match).toHaveLength(members);
              return match;
            });
            expect(new Set(connected.map(part => part.info.sourceSpanId)).size).toBe(1);
            if (kind === "closure") {
              // The messenger (1) stays continuous. The winding (2) stops at the enclosure.
              const support = parts.filter(p => p.info.supplementalKind === 1 &&
                p.info.sourceSpanId === connected[0].info.sourceSpanId);
              expect(support).toHaveLength(1);
              const [messenger] = support;
              const axis = new THREE.Vector3(1, 0, 0).applyEuler(rotation);
              const projection = (point: number[]) => new THREE.Vector3(...point).sub(center).dot(axis);
              expect(projection(startPoint(messenger)) * projection(endPoint(messenger))).toBeLessThan(0);
              const gap = Math.min(...Array.from({ length: messenger.info.sampleCount - 1 }, (_, i) =>
                pointLineDistance([center.x, center.y, center.z], samplePoint(messenger.samples, i), samplePoint(messenger.samples, i + 1))));
              expect(gap).toBeGreaterThan(messenger.info.wireRadius + connected[0].info.wireRadius);
            }
          }
        }
        const jumpers = parts.filter(p => p.info.bundleTemplateId === 101 && p.info.kind === 3);
        expect(jumpers).toHaveLength(3);
        const bodies = parts.filter(p => p.info.bundleTemplateId === 101 && p.info.kind === 0);
        // The visible thick body stops at the thin grip, including the unpaired route ends.
        const grips = parts.filter(p => p.info.supplementalKind === 5);
        const ends = bodies.flatMap(p => [true, false].map(start => {
          const point = start ? startPoint(p) : endPoint(p);
          const next = samplePoint(p.samples, start ? 1 : p.info.sampleCount - 2);
          expect(grips.some(g => g.info.sourceSpanId === p.info.sourceSpanId && distance(endPoint(g), point) < 1e-7))
            .toBe(true);
          return { point, away: new THREE.Vector3(...next).sub(new THREE.Vector3(...point)).normalize() };
        }));
        for (const jumper of jumpers) {
          for (const start of [true, false]) {
            const seat = start ? startPoint(jumper) : endPoint(jumper);
            const body = ends.find(end => distance(end.point, seat) < 1e-7)!;
            const next = samplePoint(jumper.samples, start ? 1 : jumper.info.sampleCount - 2);
            const away = new THREE.Vector3(...next).sub(new THREE.Vector3(...seat)).normalize();
            expect(away.dot(body.away)).toBeLessThan(-0.999);
            expect(parts.some(p => p.info.supplementalKind === 5 &&
              distance(endPoint(p), seat) < 1e-7 && p.info.wireRadius < bodies[0].info.wireRadius)).toBe(true);
          }
        }
        return parts.filter(p => p.info.supplementalKind === 4 || p.info.supplementalKind === 5)
          .map(p => [p.info.partKey, Array.from(p.samples)]);
      };
      const initial = verify();
      expect(state.loadStateBytes(savedBytes(state)).ok).toBe(true);
      expect(verify()).toEqual(initial);
      const shapes = () => visualParts(state).filter(p => p.info.kind === 3).map(p => [...p.samples]);
      const bodies = () => visualParts(state).filter(p => p.info.bundleTemplateId === 101 && p.info.kind === 0)
        .map(p => [...p.samples]);
      const jumpers = shapes(), main = bodies();
      const cable = Array.from({ length: state.cableTemplateCount() }, (_, i) => state.cableTemplate(i))
        .find(c => c.name === "HV_BARE")!;
      for (const edit of [{ bendStiffness: cable.bendStiffness * 0.5 }, { connectionSlack: 0 }]) {
        const update = state.updateCableTemplate({ ...cable, ...edit }, []);
        expect(update.ok, update.error).toBe(true);
        expect(shapes()).not.toEqual(jumpers);
        if ("connectionSlack" in edit) expect(bodies()).toEqual(main);
        const edited = shapes();
        expect(state.loadStateBytes(savedBytes(state)).ok).toBe(true);
        expect(shapes()).toEqual(edited);
      }
    } finally {
      state.delete();
    }
  });

  it("restores a saved communication profile at its own height with the current pole top", async () => {
    const saved = createState(), restored = createState();
    try {
      const config = await productionLikeModelBootstrap();
      const older = structuredClone(config);
      // Older saves assigned the same fittings but carried no placement distances.
      const { bundleTemplateId, rowAssemblyId, endpointAssemblyId, inlineAssemblyId, tapAssemblyId } =
        older.bundleAssignments.find(row => row.bundleTemplateId === 101)!;
      older.bundleAssignments = [{ bundleTemplateId, rowAssemblyId, endpointAssemblyId, inlineAssemblyId, tapAssemblyId }];
      const comm = older.poleAssignments.find(p => p.poleTypeId === 2)!;
      const body = structuredClone(older.assemblies.find(a => a.id === comm.assemblyId)!.parts[0]);
      body.fitMode = 1;
      body.localTransform.scaleZ = 11.35 / 10;
      comm.assemblyId = 9205;
      older.assemblies.push({ id: comm.assemblyId, parts: [body], wireSocket: null });
      const profile = Array.from({ length: saved.poleTemplateCount() }, (_, i) => saved.poleTemplate(i))
        .find(p => p.id === 2)!;
      expect(saved.updatePoleTemplate({ ...profile, defaultHeight: 11.35 }).ok).toBe(true);
      expect(saved.configureModelAssemblies(older).ok).toBe(true);
      expect(saved.generate(new Float64Array([0, 0, 0, 20, 0, 0]), [101], 0, 2, [0], 0, 0, []).ok).toBe(true);
      expect(visualSceneOf(saved).models.some(m => m.modelKey === "ground_peak")).toBe(false);
      const result = restored.loadStateBytesWithModels(savedBytes(saved), config, false);
      expect(result.ok, result.error).toBe(true);
      const peaks = visualSceneOf(restored).models.filter(m => m.modelKey === "ground_peak");
      expect(peaks).toHaveLength(2);
      // Each pole is cut near, not at, the length its type calls for.
      const tops = [restored.pole(0).height, restored.pole(1).height];
      for (const top of tops) expect(Math.abs(top - 11.35)).toBeLessThan(0.5);
      for (const peak of peaks) expect(tops.some(top => Math.abs(peak.positionZ - top) < 1e-8)).toBe(true);
      expect(visualSceneOf(restored).models.some(m => m.modelKey === "strain_bead")).toBe(true);
    } finally {
      saved.delete();
      restored.delete();
    }
  });

  it("removes only the bead when the ground wire has no inline assembly", async () => {
    const config = await productionLikeModelBootstrap();
    const state = createState();
    try {
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      const rows = [{ id: 1, bundleTemplateId: 101, count: 3, explicit: true, height: 11.15, offset: 0, spacing: 0.62 }];
      expect(state.generatePlacements(new Float64Array([0, 0, 0, 18, 0, 0, 8, 5, 0]), rows, 0, 1, 0, 0, []).ok).toBe(true);
      const conductors = () => visualParts(state).filter(p => p.info.bundleTemplateId === 101 &&
        (p.info.kind === 0 || p.info.kind === 3 || p.info.supplementalKind === 5)).map(p => [p.info.partKey, ...p.samples]);
      const before = conductors();
      expect(visualSceneOf(state).models.filter(m => m.modelKey === "strain_bead")).toHaveLength(2);
      config.bundleAssignments.find(row => row.bundleTemplateId === 101)!.inlineAssemblyId = 0;
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      expect(visualSceneOf(state).models.some(m => m.modelKey === "strain_bead")).toBe(false);
      expect(visualParts(state).filter(p => p.info.supplementalKind === 4)).toHaveLength(2);
      expect(conductors()).toEqual(before);
    } finally {
      state.delete();
    }
  });

  it("reconciles a carrier enclosure on a branch edit and on history restore", async () => {
    const state = createState();
    try {
      const config = await productionLikeModelBootstrap();
      // A tap is scattered along the line, so leave room for wherever it lands.
      config.bundleAssignments.find(b => b.bundleTemplateId === 105)!.inlineClearanceM = 2.5;
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      const rows = [{ id: 1, bundleTemplateId: 105, count: 1, explicit: true, height: 7.4, offset: -0.22, spacing: 0.2 }];
      expect(state.generatePlacements(new Float64Array([0, 0, 0, 21, 0, 0]), rows, 0, 1, 0, 0, []).ok).toBe(true);
      const closures = config.assemblies.find(a => a.id === 9213)!.parts.map(part => part.modelKey);
      const onHost = () => visualSceneOf(state).models.filter(m => closures.includes(m.modelKey) && Math.abs(m.positionY) < 1);
      expect(onHost()).toHaveLength(1);
      const spliceX = onHost()[0].positionX;
      const original = savedBytes(state);
      const edge = state.backboneEdge(0), a = state.supportNode(0), b = state.supportNode(1);
      for (const x of [spliceX, spliceX + 9.5]) {
        const pick = state.resolveBranchPick({
          hitKind: 2, hitId: "0", hitX: x, hitY: 0, hitZ: 0, hasSegmentEndpoints: true,
          segmentNodeAId: edge.nodeAId, segmentNodeBId: edge.nodeBId,
          segmentEndpointAX: a.x, segmentEndpointAY: a.y, segmentEndpointAZ: a.z,
          segmentEndpointBX: b.x, segmentEndpointBY: b.y, segmentEndpointBZ: b.z
        }, [105]);
        expect(pick.ok, pick.error).toBe(true);
        const drawn = state.generatePlacements(new Float64Array([pick.positionX, pick.positionY, pick.positionZ,
          x, 12, 0]), rows, 0, 1, 0, 0, [{ pointIndex: 0, supportKind: pick.supportKind, nodeId: pick.nodeId }]);
        expect(drawn.ok, drawn.error).toBe(true);
        expect(onHost()).toHaveLength(0);
        expect(state.loadStateBytes(savedBytes(state)).ok).toBe(true);
        expect(onHost()).toHaveLength(0);
      }
      expect(state.loadStateBytes(original).ok).toBe(true);
      expect(onHost()).toHaveLength(1);
    } finally {
      state.delete();
    }
  });

  it("seats the branch messenger in the clamp and routes the cable through a separate takeoff", async () => {
    const state = createState();
    try {
      const config = await productionLikeModelBootstrap();
      expect(state.configureModelAssemblies(config).ok).toBe(true);
      const rows = defaultBundlePlacements().filter((p) => p.bundleTemplateId === 102).slice(0, 1);
      expect(state.generatePlacements(new Float64Array([0, 0, 0, 21, 0, 0]), rows, 0, 1, 0, 0, []).ok).toBe(true);
      const original = visualParts(state).find((p) => p.info.supplementalKind === 1)!;
      const edge = state.backboneEdge(0), a = state.supportNode(0), b = state.supportNode(1);
      const pick = state.resolveBranchPick({
        hitKind: 2, hitId: "0", hitX: 8, hitY: 0, hitZ: 0, hasSegmentEndpoints: true,
        segmentNodeAId: edge.nodeAId, segmentNodeBId: edge.nodeBId,
        segmentEndpointAX: a.x, segmentEndpointAY: a.y, segmentEndpointAZ: a.z,
        segmentEndpointBX: b.x, segmentEndpointBY: b.y, segmentEndpointBZ: b.z
      }, [102]);
      expect(pick.ok, pick.error).toBe(true);
      const branch = state.generatePlacements(new Float64Array([pick.positionX, pick.positionY, pick.positionZ,
        12, 10, 0]), rows, 0, 1, 0, 0, [{ pointIndex: 0, supportKind: pick.supportKind, nodeId: pick.nodeId }]);
      expect(branch.ok, branch.error).toBe(true);
      const fitting = () => visualSceneOf(state).models.filter((m) => m.modelKey === "messenger_branch");
      const assembly = config.assemblies.find((a) => a.parts[0].modelKey === "messenger_branch")!;
      const drop = assembly.parts[0].sockets.find((s) => s.name === "drop")!;
      const verify = () => {
        const parts = visualParts(state);
        const carrier = parts.find((p) => p.info.sourceSpanId === original.info.sourceSpanId &&
          p.info.supplementalKind === 1)!;
        const lead = parts.find((p) => p.info.kind === 2)!;
        const support = parts.find((p) => p.info.supplementalKind === 1 && p.info.sourceSpanId === lead.info.sourceSpanId)!;
        const distanceTo = (position: [number, number, number], path: typeof carrier) => Math.min(
          ...Array.from({ length: path.info.sampleCount - 1 }, (_, i) =>
            pointLineDistance(position, samplePoint(path.samples, i), samplePoint(path.samples, i + 1))));
        const models = fitting();
        expect(models).toHaveLength(1);
        const m = models[0];
        const center: [number, number, number] = [m.positionX, m.positionY, m.positionZ];
        expect(distanceTo(center, carrier)).toBeLessThan(1e-7);
        const rad = THREE.MathUtils.degToRad;
        const socket = new THREE.Vector3(drop.positionX, drop.positionY, drop.positionZ)
          .applyEuler(new THREE.Euler(rad(m.rotationX), rad(m.rotationY), rad(m.rotationZ), "ZYX"))
          .add(new THREE.Vector3(...center));
        expect(socket.distanceTo(new THREE.Vector3(...startPoint(support)))).toBeLessThan(1e-7);
        const main = parts.find((p) => p.info.kind === 0 && p.info.sourceSpanId === carrier.info.sourceSpanId)!;
        expect(distanceTo(startPoint(lead), main)).toBeLessThan(1e-7);
        expect(distance(startPoint(lead), center)).toBeGreaterThan(0.15);
        return m;
      };
      const beforeEdit = verify();
      // A projected endpoint follows the edited carrier. Only the pole end
      // uses the branch placement's height and lateral settings.
      const edits = [original.info.sourceBundleId, visualParts(state).find((p) => p.info.kind === 2)!.info.sourceBundleId];
      for (const [i, bundleId] of edits.entries()) {
        const edit = state.updateBackboneBundlePlacement(bundleId, {
          ...rows[0], explicit: true, height: 8.9 + i * 0.3, offset: -0.35, spacing: 0.2
        });
        expect(edit.ok, edit.error).toBe(true);
        const live = verify();
        const routes = () => visualParts(state).filter((p) => p.info.kind === 2 || p.info.supplementalKind === 1)
          .map((p) => Array.from(p.samples));
        const edited = routes();
        expect(state.loadStateBytes(savedBytes(state)).ok).toBe(true);
        expect(verify()).toEqual(live);
        expect(routes()).toEqual(edited);
      }
      const before = verify();
      expect(before.positionZ).not.toBeCloseTo(beforeEdit.positionZ, 3);
      expect(state.updateGeometrySettings({ ...state.geometrySettings(), sagEnabled: false }).ok).toBe(true);
      const after = verify();
      expect(after.positionZ).not.toBeCloseTo(before.positionZ, 3);
      expect(state.loadStateBytes(savedBytes(state)).ok).toBe(true);
      expect(verify()).toEqual(after);
      const template = Array.from({length: state.bundleTemplateCount()}, (_, i) => state.bundleTemplate(i))
        .find((t) => t.id === 102)!;
      expect(state.updateBundleTemplate({ ...template, spanVisualAssembly: {
        ...template.spanVisualAssembly, helixEnabled: true, endpointTrim: 0 } }).ok).toBe(true);
      const wrapped = verify();
      const branchWrap = visualParts(state).find((p) => p.info.supplementalKind === 2 &&
        p.info.sourceSpanId !== original.info.sourceSpanId)!;
      expect(distance(startPoint(branchWrap), [wrapped.positionX, wrapped.positionY, wrapped.positionZ]))
        .toBeGreaterThan(0.20);
      expect(state.updateBundleTemplate({ ...template, spanVisualAssembly: {
        ...template.spanVisualAssembly, supportPathEnabled: false } }).ok).toBe(true);
      expect(fitting()).toHaveLength(0);
    } finally {
      state.delete();
    }
  });

  it("keeps HV when resolving a pole snap through the UI hit payload and excludes HV for midair branch", () => {
    const coveredEntries = new Set<string>();
    const runState = createState();
    const configured = runState.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const placements = defaultBundlePlacements();
    const selectedBundleTemplateIds = [101, 102, 104, 105];
    const base = runState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0, 12, 8, 0]),
      placements,
      0,
      2,
      0,
      9.5,
      []
    );
    expect(base.ok, base.error).toBe(true);
    const poleB = runState.pole(1);
    const beforePoleHvSpanIds = new Set(hvEdgeBodies(runState).map((part) => part.info.sourceSpanId));

    const poleBNode = Array.from({ length: runState.supportNodeCount() }, (_, index) => runState.supportNode(index))
      .find((node) => node.poleId === poleB.id);
    expect(poleBNode).toBeDefined();
    const poleBEdge = Array.from({ length: runState.backboneEdgeCount() }, (_, index) => runState.backboneEdge(index))
      .find((edge) => edge.nodeAId === poleBNode!.id || edge.nodeBId === poleBNode!.id);
    expect(poleBEdge).toBeDefined();
    const otherNodeId = poleBEdge!.nodeAId === poleBNode!.id ? poleBEdge!.nodeBId : poleBEdge!.nodeAId;
    const otherNode = Array.from({ length: runState.supportNodeCount() }, (_, index) => runState.supportNode(index))
      .find((node) => node.id === otherNodeId);
    expect(otherNode).toBeDefined();
    const resolvedPole = runState.resolveBranchPick({
      hitKind: 2,
      hitId: "0",
      hitX: poleB.positionX + 0.12,
      hitY: poleB.positionY - 0.10,
      hitZ: 9.2,
      hasSegmentEndpoints: true,
      segmentNodeAId: poleBNode!.id,
      segmentNodeBId: otherNode!.id,
      segmentEndpointAX: poleBNode!.x,
      segmentEndpointAY: poleBNode!.y,
      segmentEndpointAZ: poleBNode!.z,
      segmentEndpointBX: otherNode!.x,
      segmentEndpointBY: otherNode!.y,
      segmentEndpointBZ: otherNode!.z
    }, selectedBundleTemplateIds);
    expect(resolvedPole.ok, resolvedPole.error).toBe(true);
    expect(resolvedPole.supportKind).toBe(0);
    expect(resolvedPole.nodeId).toBe(poleBNode!.id);
    expect(Array.from({ length: runState.supportNodeCount() }, (_, index) => runState.supportNode(index).id))
      .toContain(resolvedPole.nodeId);

    const poleBranch = runState.generatePlacements(
      new Float64Array([
        -5, 4, 0,
        resolvedPole.positionX, resolvedPole.positionY, resolvedPole.positionZ
      ]),
      placements,
      0,
      2,
      0,
      9.5,
      [{ pointIndex: 1, supportKind: resolvedPole.supportKind, nodeId: resolvedPole.nodeId }]
    );
    expect(poleBranch.ok, poleBranch.error).toBe(true);
    const newPoleHvParts = hvEdgeBodies(runState)
      .filter((part) => !beforePoleHvSpanIds.has(part.info.sourceSpanId));
    expect(newPoleHvParts).toHaveLength(3);
    expect(uniqueRounded(newPoleHvParts.map((part) => part.info.laneIndex))).toEqual([0, 1, 2]);
    coveredEntries.add("BOS:add_one_edge:S1");

    const midairState = createState();
    const midairConfigured = midairState.configureModelAssemblies(modelBootstrap());
    expect(midairConfigured.ok, midairConfigured.error).toBe(true);
    const midairBase = midairState.generatePlacements(
      new Float64Array([0, 0, 0, 12, 0, 0, 12, 8, 0]),
      placements,
      0,
      2,
      0,
      9.5,
      []
    );
    expect(midairBase.ok, midairBase.error).toBe(true);
    const edge = midairState.backboneEdge(0);
    const nodeA = midairState.supportNode(0);
    const nodeB = midairState.supportNode(1);
    const beforeMidairHvSpanIds = new Set(hvEdgeBodies(midairState).map((part) => part.info.sourceSpanId));
    const resolvedMidair = midairState.resolveBranchPick({
      hitKind: 2,
      hitId: "0",
      hitX: (nodeA.x + nodeB.x) * 0.5,
      hitY: (nodeA.y + nodeB.y) * 0.5,
      hitZ: (nodeA.z + nodeB.z) * 0.5,
      hasSegmentEndpoints: true,
      segmentNodeAId: edge.nodeAId,
      segmentNodeBId: edge.nodeBId,
      segmentEndpointAX: nodeA.x,
      segmentEndpointAY: nodeA.y,
      segmentEndpointAZ: nodeA.z,
      segmentEndpointBX: nodeB.x,
      segmentEndpointBY: nodeB.y,
      segmentEndpointBZ: nodeB.z
    }, selectedBundleTemplateIds);
    expect(resolvedMidair.ok, resolvedMidair.error).toBe(true);
    const midairBranch = midairState.generatePlacements(
      new Float64Array([
        resolvedMidair.positionX, resolvedMidair.positionY, resolvedMidair.positionZ,
        6, 5, 0
      ]),
      placements,
      0,
      2,
      0,
      9.5,
      [{ pointIndex: 0, supportKind: resolvedMidair.supportKind, nodeId: resolvedMidair.nodeId }]
    );
    expect(midairBranch.ok, midairBranch.error).toBe(true);
    const newMidairHvParts = hvEdgeBodies(midairState)
      .filter((part) => !beforeMidairHvSpanIds.has(part.info.sourceSpanId));
    expect(newMidairHvParts).toHaveLength(0);
    coveredEntries.add("BOS:add_one_edge:SM");
    expect(missingBackboneEntryCells("wasm_adapter", coveredEntries)).toEqual([]);
    midairState.delete();
    runState.delete();
  });

  it("roundtrips visual parts through authoritative save and load", () => {
    const savedState = createState();
    const generated = savedState.generate(
      new Float64Array([0, 0, 0, 20, 0, 0, 20, 10, 0]), [102], 0, 1, [0], 0, 0, []
    );
    expect(generated.ok, generated.error).toBe(true);
    const expected = visualParts(savedState).map((part) => ({
      info: part.info,
      samples: [...part.samples]
    }));

    const text = savedBytes(savedState);
    expect(savedText(text).startsWith("wire_state_b3\n")).toBe(true);
    const loadedState = createState();
    const loaded = loadedState.loadStateBytes(text);
    expect(loaded.ok, loaded.error).toBe(true);
    const actual = visualParts(loadedState);
    expect(actual).toHaveLength(expected.length);
    for (let index = 0; index < expected.length; index += 1) {
      expect(actual[index].info).toEqual(expected[index].info);
      expect([...actual[index].samples]).toEqual(expected[index].samples);
    }
    savedState.delete();
    loadedState.delete();
  });
  it("returns sagged visual samples when sag is enabled", () => {
    const geometry = state.geometrySettings();
    const update = state.updateGeometrySettings({
      ...geometry,
      sagEnabled: true,
      sagFactor: Math.max(geometry.sagFactor, 0.03)
    });
    expect(update.ok, update.error).toBe(true);

    const result = state.generate(new Float64Array([0, 20, 0, 40, 20, 0]), [102], 0, 1, [0], 0, 0, []);
    expect(result.ok, result.error).toBe(true);

    let maxDrop = 0;
    for (const { samples } of visualParts(state)) {
      if (samples.length < 9) continue;
      const startZ = samples[2];
      const endZ = samples[samples.length - 1];
      let minZ = Number.POSITIVE_INFINITY;
      for (let sample = 2; sample < samples.length; sample += 3) {
        minZ = Math.min(minZ, samples[sample]);
      }
      maxDrop = Math.max(maxDrop, (startZ + endZ) / 2 - minZ);
    }

    expect(maxDrop).toBeGreaterThan(0.1);
  });


  it("returns an explicit error for a one-point route", () => {
    const result = state.generate(new Float64Array([0, 0, 0]), [102], 0, 1, [0], 0, 0, []);

    expect(result.ok).toBe(false);
    expect(result.error.length).toBeGreaterThan(0);
  });

  it("updates reshape settings and regenerates layout edits", () => {
    const layoutState = createState();
    const bundleTemplates = Array.from(
      { length: layoutState.bundleTemplateCount() },
      (_, index) => layoutState.bundleTemplate(index)
    );
    const lowVoltage = bundleTemplates.find(
      (template) => template.name === "DEFAULT_SINGLE" && template.fixedCount
    );
    expect(lowVoltage).toBeDefined();

    const generated = layoutState.generate(
      new Float64Array([0, 30, 0, 20, 30, 0, 20, 40, 0]),
      [lowVoltage!.id],
      0,
      1,
      [0],
      0,
      0,
      []
    );
    expect(generated.ok, generated.error).toBe(true);

    const geometry = layoutState.geometrySettings();
    const reshape = layoutState.updateGeometrySettings({
      ...geometry,
      sagFactor: geometry.sagFactor + 0.005
    });
    expect(reshape.ok, reshape.error).toBe(true);
    expect(visualParts(layoutState).length).toBeGreaterThan(0);

    const layout = layoutState.layoutSettings();
    const regenerate = layoutState.updateLayoutSettings({
      ...layout,
      cornerThresholdDeg: layout.cornerThresholdDeg - 1
    });
    expect(regenerate.ok, regenerate.error).toBe(true);
    expect(visualParts(layoutState).length).toBeGreaterThan(0);
    layoutState.delete();
  });

  it("applies pole category height edits to ports and curve endpoints", () => {
    const placementState = createState();
    const templates = Array.from(
      { length: placementState.poleTemplateCount() },
      (_, index) => placementState.poleTemplate(index)
    );
    const original = templates.find((template) => template.name === "CommunicationPole");
    expect(original).toBeDefined();
    const generated = placementState.generate(
      new Float64Array([0, 0, 0, 20, 0, 0]),
      [101],
      0,
      original!.id,
      [0],
      0,
      0,
      []
    );
    expect(generated.ok, generated.error).toBe(true);

    const portsBefore = Array.from(
      { length: placementState.portCount() },
      (_, index) => placementState.port(index)
    ).filter((port) => port.category === 0);
    expect(portsBefore.length).toBeGreaterThan(0);
    const partsBefore = visualParts(placementState).map((part) => new Float64Array(part.samples));

    const edited = structuredClone(original!);
    for (const band of edited.portBands.filter((candidate) => candidate.category === 0)) {
      band.heightCenter += 1;
      band.heightMin += 1;
      band.heightMax += 1;
    }

    const update = placementState.updatePoleTemplate(edited);
    expect(update.ok, update.error).toBe(true);

    const portsAfter = Array.from(
      { length: placementState.portCount() },
      (_, index) => placementState.port(index)
    ).filter((port) => port.category === 0);
    expect(portsAfter).toHaveLength(portsBefore.length);
    for (const before of portsBefore) {
      const after = portsAfter.find((candidate) => candidate.id === before.id);
      expect(after?.z).toBeCloseTo(before.z + 1, 8);
    }

    const partsAfter = visualParts(placementState).map((part) => new Float64Array(part.samples));
    expect(partsAfter).toHaveLength(partsBefore.length);
    expect(
      partsAfter.some((samples, index) =>
        Math.abs(samples[2] - partsBefore[index][2] - 1) < 1e-8 ||
        Math.abs(
          samples[samples.length - 1] -
          partsBefore[index][partsBefore[index].length - 1] -
          1
        ) < 1e-8
      )
    ).toBe(true);
    placementState.delete();
  });

});

describe("road wasm smoke", () => {
  let state: RoadStateHandle;
  let createRoadState: () => RoadStateHandle;
  // A road state with nothing registered, which is what Core now constructs.
  let createEmptyRoadState: () => RoadStateHandle;
  // A road state starts with no cross section, so these tests register the
  // product catalogue the way a new workspace does and draw with the ID Core
  // handed back. Clearing discards the sections too, so it re-registers them.
  let sectionId = 0;
  const seedRoad = (road: RoadStateHandle): void => {
    const seeded = seedRoadSections((section) => road.addRoadLayoutTemplate(section));
    if (!seeded.ok) throw new Error(seeded.error);
    sectionId = seeded.sections.initialId;
  };
  const clearRoad = (road: RoadStateHandle): void => {
    road.clear();
    seedRoad(road);
  };

  beforeAll(async () => {
    const module = await loadWireModule();
    createEmptyRoadState = () => new module.RoadState();
    createRoadState = () => {
      const road = createEmptyRoadState();
      seedRoad(road);
      return road;
    };
    state = createRoadState();
  });

  afterAll(() => {
    state.delete();
  });

  it("preserves road draw elevations through the wasm scene", () => {
    const road = createRoadState();
    try {
      const drawn = road.addSegment({
        roadLayoutTemplateId: sectionId,
        kind: "line",
        startX: 0,
        startY: 0,
        endX: 30,
        endY: 0,
        handleAX: 10,
        handleAY: 0,
        handleBX: 20,
        handleBY: 0,
        startNodeId: 0,
        startSegmentId: 0,
        startSegmentDistanceM: 0,
        startElevationM: 3,
        endElevationM: 9,
        connectToFirstNode: false
      });
      expect(drawn.ok, drawn.error).toBe(true);

      const scene = road.scene();
      expect(scene.nodes.map((node) => node.z).sort((a, b) => a - b))
        .toEqual([3, 9]);
      expect(scene.centerlineSegments).toHaveLength(1);
      expect(scene.centerlineSegments[0]).toEqual(expect.objectContaining({
        startZ: 3,
        endZ: 9
      }));
    } finally {
      road.delete();
    }
  });

  it("previews a continued curve as a curve, matching what it commits", () => {
    const road = createRoadState();
    try {
      const first = road.addSegment({
      roadLayoutTemplateId: sectionId,
        kind: "bezier",
        startX: 0,
        startY: 0,
        endX: 40,
        endY: 0,
        handleAX: 40 / 3,
        handleAY: 0,
        handleBX: (40 * 2) / 3,
        handleBY: 0,
        startNodeId: 0,
        startSegmentId: 0,
        startSegmentDistanceM: 0,
        connectToFirstNode: false
      });
      expect(first.ok, first.error).toBe(true);
      const corridorId = road.scene().corridors[0].id;
      const endNodeId = first.endNodeId ?? 0;

      // The chord the viewer reports for the pending interval.
      const pending = {
        roadLayoutTemplateId: sectionId,
        kind: "bezier" as const,
        startX: 40,
        startY: 0,
        endX: 70,
        endY: 22,
        handleAX: 50,
        handleAY: 22 / 3,
        handleBX: 60,
        handleBY: (22 * 2) / 3,
        startNodeId: endNodeId,
        startSegmentId: 0,
        startSegmentDistanceM: 0,
        extensionCorridorId: corridorId,
        connectToFirstNode: false
      };

      const preview = road.previewInterval(pending);
      const chordHandleAX = 40 + (70 - 40) / 3;
      const chordHandleAY = 0 + 22 / 3;
      // A straight guide would sit exactly on the chord.
      expect(
        Math.hypot(preview.handleAX - chordHandleAX, preview.handleAY - chordHandleAY)
      ).toBeGreaterThan(0.5);

      const committed = road.addSegment({
        ...pending,
        handleAX: preview.handleAX,
        handleAY: preview.handleAY,
        handleBX: preview.handleBX,
        handleBY: preview.handleBY
      });
      expect(committed.ok, committed.error).toBe(true);
      const editable = road
        .scene()
        .editableSegments.find((segment) => segment.id === committed.segmentId);
      expect(editable).toBeDefined();
      // The guide and the committed road are the same four control points.
      expect(editable?.points).toHaveLength(4);
      expect(Math.abs((editable?.points[1].x ?? 0) - preview.handleAX)).toBeLessThan(1e-6);
      expect(Math.abs((editable?.points[1].y ?? 0) - preview.handleAY)).toBeLessThan(1e-6);
      expect(Math.abs((editable?.points[2].x ?? 0) - preview.handleBX)).toBeLessThan(1e-6);
      expect(Math.abs((editable?.points[2].y ?? 0) - preview.handleBY)).toBeLessThan(1e-6);
    } finally {
      road.delete();
    }
  });

  it("starts with no cross section until the product registers its own", () => {
    const road = createEmptyRoadState();
    try {
      expect(road.scene().roadLayoutTemplateCount).toBe(0);
      const drawn = road.addSegment({
        roadLayoutTemplateId: 1,
        kind: "line",
        startX: 0,
        startY: 0,
        endX: 24,
        endY: 0,
        handleAX: 8,
        handleAY: 0,
        handleBX: 16,
        handleBY: 0,
        startNodeId: 0,
        startSegmentId: 0,
        startSegmentDistanceM: 0,
        extensionCorridorId: 0,
        connectToFirstNode: false
      });
      expect(drawn.ok).toBe(false);
      expect(drawn.error).toContain("section template");

      const seeded = seedRoadSections((section) => road.addRoadLayoutTemplate(section));
      expect(seeded.ok).toBe(true);
      if (!seeded.ok) return;
      const registered = road.scene().roadLayoutTemplates;
      expect(registered).toHaveLength(ROAD_TEMPLATE_PRESETS.length);
      // Every ID came back from Core; none of them is chosen by the catalogue.
      const ids = registered.map((template) => template.id);
      expect(new Set(ids).size).toBe(ids.length);
      expect(Object.keys(seeded.sections.labels).map(Number).sort()).toEqual(
        [...ids].sort()
      );
      expect(ids).toContain(seeded.sections.initialId);
      expect(seeded.sections.labels[seeded.sections.initialId]).toBe(
        ROAD_TEMPLATE_PRESETS.find((preset) => preset.initial)?.label
      );
    } finally {
      road.delete();
    }
  });

  it("carries each registered section's own measurements into core", () => {
    const road = createRoadState();
    try {
      const registered = road.scene().roadLayoutTemplates;
      const shape = (
        strips: ReadonlyArray<{ function: string; widthM: number }>
      ) => strips.map((strip) => `${strip.function}:${strip.widthM}`).join("|");
      for (const preset of ROAD_TEMPLATE_PRESETS) {
        const match = registered.find(
          (template) => shape(template.strips) === shape(preset.section.strips)
        );
        expect(match, `no core section matches ${preset.key}`).toBeDefined();
        expect(match!.laneCount).toBe(preset.section.laneBands.length);
        expect(match!.lanes.map((lane) => lane.id)).toEqual(
          preset.section.laneBands.map((lane) => lane.id)
        );
        expect(match!.boundaries.map((boundary) => boundary.id)).toEqual(
          preset.section.boundaries.map((boundary) => boundary.id)
        );
      }
    } finally {
      road.delete();
    }
  });

  it("offers a workspace the sections it was seeded without", () => {
    const road = createEmptyRoadState();
    try {
      const missing = () => presetsNotIn(road.scene().roadLayoutTemplates).map(({ key }) => key);
      for (const { key, section } of ROAD_TEMPLATE_PRESETS) {
        if (key !== "ramp" && key !== "motorway-two-lane") road.addRoadLayoutTemplate(section);
      }
      expect(missing()).toEqual(["motorway-two-lane", "ramp"]);
      road.addRoadLayoutTemplate(ROAD_TEMPLATE_PRESETS.find(({ key }) => key === "ramp")!.section);
      expect(missing()).toEqual(["motorway-two-lane"]);
    } finally {
      road.delete();
    }
  });

  it("builds every pair of road sides and reads the parts back", () => {
    const road = createEmptyRoadState();
    try {
      const carriageways: RoadCarriagewayKey[] = [
        "path", "alley", "narrow-street", "local-street", "one-way-street", "two-lane", "three-lane", "median-two-lane", "four-lane", "median-four-lane", "six-lane",
        "motorway-two-lane", "ramp"
      ];
      const parts = carriageways.flatMap((carriageway) =>
        ROAD_SIDES.flatMap((left) =>
          ROAD_SIDES.map((right) => ({ carriageway, left: left.key, right: right.key }))
        )
      );
      for (const choice of parts) {
        const added = road.addRoadLayoutTemplate(composeRoadSection(choice));
        expect(added.ok, `${JSON.stringify(choice)}: ${added.error}`).toBe(true);
      }
      expect(road.scene().roadLayoutTemplates.map((template) => roadSectionParts(template)))
        .toEqual(parts);
    } finally {
      road.delete();
    }
  });

  it("falls towards a gutter when only one side has one", () => {
    const falls = (left: RoadSideKey, right: RoadSideKey) =>
      composeRoadSection({ carriageway: "alley", left, right }).strips
        .filter((strip) => strip.function === "carriageway")
        .map((strip) => Math.sign(strip.crossSlope));
    expect(falls("gutter", "none")).toEqual([1]);
    expect(falls("none", "gutter")).toEqual([-1]);
    expect(falls("sidewalk", "none")).toEqual([1]);
    expect(composeRoadSection({ carriageway: "ramp", left: "shoulder", right: "none" }).strips
      .every((strip) => strip.crossSlope < 0)).toBe(true);
  });

  it("paints each line for the lanes it lies between", () => {
    const kinds = (parts: Parameters<typeof composeRoadSection>[0]) =>
      composeRoadSection(parts).boundaries
        .filter((boundary) => boundary.role === "lane_divider")
        .map(({ marking }) => {
          if (marking === undefined) return "none";
          const { dashM, pairGapM } = marking.paint;
          return `${marking.role} ${dashM > 0 ? "dashed" : pairGapM > 0 ? "pair" : "solid"}`;
        });
    const walkways = { left: "sidewalk", right: "sidewalk" } as const;
    expect(kinds({ carriageway: "local-street", left: "gutter", right: "gutter" })).toEqual(["none"]);
    expect(kinds({ carriageway: "two-lane", ...walkways })).toEqual(["center_line dashed"]);
    expect(kinds({ carriageway: "three-lane", ...walkways }))
      .toEqual(["center_line solid", "lane_separator dashed"]);
    expect(kinds({ carriageway: "four-lane", ...walkways }))
      .toEqual(["lane_separator dashed", "center_line pair", "lane_separator dashed"]);

    const section = composeRoadSection({ carriageway: "four-lane", ...walkways });
    const mirrored = section.laneBands.map((lane) =>
      ({ ...lane, direction: lane.direction === 0 ? 1 as const : 0 as const }));
    const wanted = { between: true, outer: true };
    expect(roadSectionLines({ ...section, lanes: mirrored }, wanted))
      .toEqual(roadSectionLines({ ...section, lanes: section.laneBands }, wanted));
  });

  it("raises a walkway kerb 15 cm and leaves a street gutter at 10 cm", () => {
    const faceOf = (left: "sidewalk" | "gutter") => {
      const profile = composeRoadSection({ carriageway: "two-lane", left, right: "none" })
        .boundaries.find((boundary) => boundary.role === "curb")!.profile;
      const heights = profile.map((point) => point.heightM);
      return Math.max(...heights) - Math.min(...heights);
    };
    expect(faceOf("sidewalk")).toBeCloseTo(0.15, 9);
    expect(faceOf("gutter")).toBeCloseTo(0.1, 9);
  });

  it("repaints edge lines only when the switch changes", () => {
    const road = createEmptyRoadState();
    try {
      const added = road.addRoadLayoutTemplate(composeRoadSection({
        carriageway: "local-street", left: "gutter", right: "none"
      }, {
        roadClass: "local", sidewalkWidthM: 0, laneWidthM: 2, medianWidthM: 0,
        hasCenterLine: false, hasOuterLines: true
      }));
      expect(added.ok, added.error).toBe(true);
      const id = added.roadLayoutTemplateId!;
      expect(road.addSegment({
        roadLayoutTemplateId: id, kind: "line",
        startX: 0, startY: 0, endX: 40, endY: 0,
        handleAX: 10, handleAY: 0, handleBX: 30, handleBY: 0,
        startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0,
        extensionCorridorId: 0, connectToFirstNode: false
      }).ok).toBe(true);
      // The road runs along x, so each edge line keeps to its own side of y = 0.
      const lines = () => new Set(road.scene().markingMeshes.flatMap((mesh) =>
        Array.from(mesh.vertices).filter((_, index) => index % 3 === 1).map(Math.sign))).size;
      const edit = (roadClass: string, laneWidthM: number, outer?: boolean) =>
        road.updateRoadLayoutTemplate({
          id, roadClass: roadClass as RoadClass, laneWidthM, sidewalkWidthM: 0, medianWidthM: 0,
          alignmentOffsetFromLeftM: laneWidthM,
          lines: outer === undefined ? undefined : [
            ...roadSectionLines(road.scene().roadLayoutTemplates[0], { between: false, outer: true })
          ].map(([boundaryId, marking]) => ({ boundaryId, marking: outer ? marking : null }))
        });
      expect(lines()).toBe(1);
      expect(edit("collector", 2.5).ok).toBe(true);
      expect(lines()).toBe(1);
      expect(road.scene().roadLayoutTemplates[0].roadClass).toBe("collector");
      expect(edit("collector", 2.5, false).ok).toBe(true);
      expect(lines()).toBe(0);
      expect(edit("collector", 2.5, true).ok).toBe(true);
      expect(lines()).toBe(2);
      expect(edit("railway", 2.5, true).ok).toBe(false);
    } finally {
      road.delete();
    }
  });

  it("registers shouldered opposing four and six lane road presets", () => {
    const road = createRoadState();
    try {
      const templates = road.scene().roadLayoutTemplates;
      const fourPreset = ROAD_TEMPLATE_PRESETS.find((preset) => preset.key === "shouldered-four-lane");
      const sixPreset = ROAD_TEMPLATE_PRESETS.find((preset) => preset.key === "shouldered-six-lane");
      expect(fourPreset).toBeDefined();
      expect(sixPreset).toBeDefined();

      const findPresetTemplate = (preset: NonNullable<typeof fourPreset>) =>
        templates.find((template) =>
          template.laneCount === preset.section.laneBands.length &&
          template.strips.map((strip) => `${strip.function}:${strip.widthM}`).join("|") ===
            preset.section.strips.map((strip) => `${strip.function}:${strip.widthM}`).join("|")
        );

      const four = findPresetTemplate(fourPreset!);
      const six = findPresetTemplate(sixPreset!);
      expect(four).toBeDefined();
      expect(six).toBeDefined();
      expect(four!.lanes.map((lane) => lane.direction)).toEqual([1, 1, 0, 0]);
      expect(six!.lanes.map((lane) => lane.direction)).toEqual([1, 1, 1, 0, 0, 0]);
      expect(four!.strips.filter((strip) => strip.function === "shoulder").map((strip) => strip.widthM))
        .toEqual([0.75, 0.75]);
      expect(six!.strips.filter((strip) => strip.function === "shoulder").map((strip) => strip.widthM))
        .toEqual([0.75, 0.75]);
    } finally {
      road.delete();
    }
  });

  it("keeps saved sections when a workspace is loaded back", () => {
    const road = createRoadState();
    const reopened = createEmptyRoadState();
    try {
      const drawn = road.addSegment({
        roadLayoutTemplateId: sectionId,
        kind: "line",
        startX: 0,
        startY: 0,
        endX: 40,
        endY: 0,
        handleAX: 40 / 3,
        handleAY: 0,
        handleBX: 80 / 3,
        handleBY: 0,
        startNodeId: 0,
        startSegmentId: 0,
        startSegmentDistanceM: 0,
        extensionCorridorId: 0,
        connectToFirstNode: false
      });
      expect(drawn.ok, drawn.error).toBe(true);
      const saved = road.saveState();
      const before = road.scene().roadLayoutTemplates;

      const loaded = reopened.loadState(saved);
      expect(loaded.ok, loaded.error).toBe(true);
      const after = reopened.scene().roadLayoutTemplates;
      // Loading uses what the archive holds. It neither adds the catalogue
      // again nor refreshes the saved measurements from it.
      expect(after).toHaveLength(before.length);
      expect(after).toEqual(before);
      expect(reopened.saveState()).toBe(saved);
    } finally {
      reopened.delete();
      road.delete();
    }
  });

  it("registers each preset with the alignment offset the preset asked for", () => {
    const road = createRoadState();
    try {
      const registered = road.scene().roadLayoutTemplates;
      expect(registered.length).toBe(ROAD_TEMPLATE_PRESETS.length);
      // The presets are registered in order, so the ID Core handed back for the
      // Nth registration belongs to the Nth preset.
      registered.forEach((template, index) => {
        const preset = ROAD_TEMPLATE_PRESETS[index];
        expect(
          template.alignmentOffsetFromLeftM,
          `${preset.label} lost its alignment offset`
        ).toBeCloseTo(preset.section.alignmentOffsetFromLeftM, 12);
      });
      // A section with no sidewalk on one side is still centred on its own
      // width, which is what these presets mean; Core does not re-derive it.
      const noLeftSidewalk = registered[2];
      expect(noLeftSidewalk.alignmentOffsetFromLeftM).toBeCloseTo(4.0, 12);
    } finally {
      road.delete();
    }
  });

  it("rejects a section that does not say where its alignment runs", () => {
    const road = createEmptyRoadState();
    try {
      const { alignmentOffsetFromLeftM, ...withoutOffset } =
        ROAD_TEMPLATE_PRESETS[0].section;
      expect(alignmentOffsetFromLeftM).toBeGreaterThan(0);
      const added = road.addRoadLayoutTemplate(
        withoutOffset as unknown as RoadSectionInput
      );
      expect(added.ok).toBe(false);
      expect(road.scene().roadLayoutTemplateCount).toBe(0);
    } finally {
      road.delete();
    }
  });

  it("edits one shared section without touching roads on another", () => {
    const road = createRoadState();
    try {
      const other = road
        .scene()
        .roadLayoutTemplates.find((template) => template.id !== sectionId);
      expect(other).toBeDefined();
      const draw = (templateId: number, y: number) =>
        road.addSegment({
          roadLayoutTemplateId: templateId,
          kind: "line",
          startX: 0,
          startY: y,
          endX: 40,
          endY: y,
          handleAX: 40 / 3,
          handleAY: y,
          handleBX: 80 / 3,
          handleBY: y,
          startNodeId: 0,
          startSegmentId: 0,
          startSegmentDistanceM: 0,
          extensionCorridorId: 0,
          connectToFirstNode: false
        });
      expect(draw(sectionId, 0).ok).toBe(true);
      expect(draw(other!.id, 200).ok).toBe(true);
      const templateOf = (templateId: number) =>
        road.scene().roadLayoutTemplates.find((template) => template.id === templateId)!;
      const widthOf = (templateId: number) => templateOf(templateId).laneWidthM;
      const otherBefore = widthOf(other!.id);
      const otherOffsetBefore = templateOf(other!.id).alignmentOffsetFromLeftM;

      // Widening the strips moves the section's outer ends, so the caller says
      // where the alignment should end up. This one keeps the road centred:
      // 2.5 + 3.5 + 3.5 + 2.5 = 12m wide, with the curbs coming out of the
      // walkways rather than adding to them.
      const edited = road.updateRoadLayoutTemplate({
        id: sectionId,
        sidewalkWidthM: 2.5,
        laneWidthM: 3.5,
        medianWidthM: 2,
        alignmentOffsetFromLeftM: 6.0
      });
      expect(edited.ok, edited.error).toBe(true);
      expect(widthOf(sectionId)).toBeCloseTo(3.5, 9);
      expect(templateOf(sectionId).alignmentOffsetFromLeftM).toBeCloseTo(6.0, 9);
      expect(widthOf(other!.id)).toBe(otherBefore);
      expect(templateOf(other!.id).alignmentOffsetFromLeftM).toBe(otherOffsetBefore);
    } finally {
      road.delete();
    }
  });

  it("builds the Japanese two-lane surface from a clicked line", () => {
    const added = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 24,
      endY: 0,
      handleAX: 8,
      handleAY: 0,
      handleBX: 16,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      connectToFirstNode: false
    });

    expect(added.ok, added.error).toBe(true);
    const scene = state.scene();
    expect(scene.segmentCount).toBe(1);
    expect(scene.corridorCount).toBe(1);
    expect(scene.corridors).toHaveLength(1);
    expect(scene.corridors[0].segments).toEqual([
      expect.objectContaining({ segmentId: added.segmentId, reversed: false })
    ]);
    expect(new Set(scene.surfaceMeshes.map((mesh) => mesh.material))).toEqual(
      new Set(["asphalt", "sidewalk", "curb"])
    );
    expect(scene.surfaceMeshes[0].vertices.length).toBeGreaterThan(0);
    expect(scene.surfaceMeshes[0].indices.length).toBeGreaterThan(0);
    expect(scene.surfaceMeshes[0].normals.length).toBe(scene.surfaceMeshes[0].vertices.length);
    expect(scene.surfaceMeshes[0].uv0.length).toBe(
      Math.floor(scene.surfaceMeshes[0].vertices.length / 3) * 2
    );
    expect(scene.surfaceMeshes[0].materialGroups).toEqual([
      expect.objectContaining({ material: scene.surfaceMeshes[0].material, indexStart: 0 })
    ]);
    expect(scene.markingMeshes.length).toBeGreaterThan(0);
    expect(scene.markingMeshes[0].normals.length).toBe(scene.markingMeshes[0].vertices.length);
    expect(scene.markingMeshes[0].uv0.length).toBe(
      Math.floor(scene.markingMeshes[0].vertices.length / 3) * 2
    );
    expect(scene.nodes.length).toBe(2);
    expect(scene.centerlineSegments.length).toBe(1);

    const restored = createRoadState();
    const loaded = restored.loadState(state.saveState());
    expect(loaded.ok, loaded.error).toBe(true);
    expect(restored.scene().segmentCount).toBe(1);
    restored.delete();
  });

  it("exposes stable lane paths and commits an outer lane", () => {
    clearRoad(state);
    const added = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 60,
      endY: 0,
      handleAX: 20,
      handleAY: 0,
      handleBX: 40,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(added.ok, added.error).toBe(true);

    const initial = state.scene();
    expect(initial.lanePaths).toEqual(expect.arrayContaining([
      expect.objectContaining({
        segmentId: added.segmentId,
        laneId: 1000,
        direction: 1,
        startRoadLayoutTemplateId: 1,
        endRoadLayoutTemplateId: 1
      }),
      expect.objectContaining({
        segmentId: added.segmentId,
        laneId: 1100,
        direction: 0,
        startRoadLayoutTemplateId: 1,
        endRoadLayoutTemplateId: 1
      })
    ]));
    for (const lane of initial.lanePaths) {
      expect(lane.points.length).toBeGreaterThanOrEqual(6);
      expect(lane.points.every(Number.isFinite)).toBe(true);
    }

    const request = {
      corridorId: added.corridorId!,
      direction: 0 as const,
      side: "left" as const,
      startSegmentId: added.segmentId!,
      startT: 0.25,
      completeSegmentId: added.segmentId!,
      completeT: 0.5,
      laneWidthM: 3,
      divider: LANE_LINE
    };
    expect(state.scene().transitionCount).toBe(0);

    const committed = state.addLane(request);
    expect(committed.ok, committed.error).toBe(true);
    expect(committed.laneId).toBeGreaterThan(0);
    const after = state.scene();
    expect(after.transitionCount).toBe(1);
    expect(after.lanePaths.some((lane) =>
      lane.segmentId === added.segmentId && lane.laneId === committed.laneId
    )).toBe(true);

    const split = state.splitSegmentAtDistance({ segmentId: added.segmentId!, segmentDistanceM: 40 });
    expect(split.ok, split.error).toBe(true);
    const parts = state.scene().corridors[0].segments.map((segment) => segment.segmentId);
    const end = { ...request, startSegmentId: parts[1], completeSegmentId: parts[1] };
    const ended = state.endLane(end);
    expect(ended.ok, ended.error).toBe(true);
    expect(ended.laneId).toBe(committed.laneId);
    expect(state.scene().transitionCount).toBe(2);
    expect(state.endLane(end).ok).toBe(false);
  });

  it("rejects an Add Lane taper across segment boundaries", () => {
    clearRoad(state);
    const first = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 60,
      endY: 0,
      handleAX: 20,
      handleAY: 0,
      handleBX: 40,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: 0,
      connectToFirstNode: false
    });
    expect(first.ok, first.error).toBe(true);
    const second = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 60,
      startY: 0,
      endX: 120,
      endY: 0,
      handleAX: 80,
      handleAY: 0,
      handleBX: 100,
      handleBY: 0,
      startNodeId: first.endNodeId!,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: first.corridorId!,
      connectToFirstNode: false
    });
    expect(second.ok, second.error).toBe(true);

    const before = state.scene();
    const committed = state.addLane({
      corridorId: first.corridorId!,
      direction: 0,
      side: "left",
      startSegmentId: first.segmentId!,
      startT: 0.5,
      completeSegmentId: second.segmentId!,
      completeT: 0.5,
      laneWidthM: 3,
      divider: LANE_LINE
    });
    expect(committed.ok).toBe(false);
    expect(committed.failureCategory).toBe(3);
    expect(committed.reasonCode)
      .toBe("road_add_lane_taper_crosses_segment_boundary");
    expect(committed.error).toContain("taper must stay within one road segment");
    const scene = state.scene();
    expect(scene.segmentCount).toBe(before.segmentCount);
    expect(scene.transitionCount).toBe(before.transitionCount);
    expect(scene.corridors[0].segments).toHaveLength(before.corridors[0].segments.length);
  });


  it("extends a degree-one corridor by adding a local segment", () => {
    clearRoad(state);
    const first = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 20,
      endY: 0,
      handleAX: 20 / 3,
      handleAY: 0,
      handleBX: 40 / 3,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: 0,
      connectToFirstNode: false
    });
    expect(first.ok, first.error).toBe(true);
    expect(first.segmentId).toBeGreaterThan(0);
    expect(first.endNodeId).toBeGreaterThan(0);

    const extended = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 20.2,
      startY: 0,
      endX: 32,
      endY: 16,
      handleAX: 24,
      handleAY: 16 / 3,
      handleBX: 28,
      handleBY: 32 / 3,
      startNodeId: first.endNodeId!,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: first.corridorId!,
      connectToFirstNode: false
    });
    expect(extended.ok, extended.error).toBe(true);
    expect(extended.segmentId).not.toBe(first.segmentId);
    expect(extended.endNodeId).not.toBe(first.endNodeId);
    expect(extended.corridorId).toBe(first.corridorId);
    const scene = state.scene();
    expect(scene.segmentCount).toBe(2);
    expect(scene.corridorCount).toBe(1);
    expect(scene.nodes).toHaveLength(3);
    expect(new Set(scene.centerlineSegments.map((segment) => segment.id))).toEqual(
      new Set([first.segmentId!, extended.segmentId!])
    );
    const editedExtension = scene.editableSegments.find(
      (segment) => segment.id === extended.segmentId
    );
    expect(editedExtension).toMatchObject({
      kind: "line",
      nodeAId: first.endNodeId,
      nodeBId: extended.endNodeId
    });
    expect(editedExtension?.points).toHaveLength(4);
    expect(editedExtension?.points[0]).toEqual({ x: 20, y: 0 });
    expect(editedExtension?.points[3]).toEqual({ x: 32, y: 16 });
    expect(scene.corridors[0]).toMatchObject({
      id: first.corridorId,
      segments: [
        { segmentId: first.segmentId, reversed: false },
        { segmentId: extended.segmentId, reversed: false }
      ]
    });
    const endpoint = scene.nodes.find((node) => node.id === extended.endNodeId);
    expect(endpoint).toMatchObject({
      x: 32,
      y: 16,
      extensionCorridorId: first.corridorId
    });
  });

  it("exposes local split through the wasm boundary", () => {
    clearRoad(state);
    const added = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 60,
      endY: 0,
      handleAX: 20,
      handleAY: 0,
      handleBX: 40,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: 0,
      connectToFirstNode: false
    });
    expect(added.ok, added.error).toBe(true);

    const split = state.splitSegmentAtDistance({
      segmentId: added.segmentId!,
      segmentDistanceM: 20
    });
    expect(split.ok, split.error).toBe(true);
    let scene = state.scene();
    expect(scene.segmentCount).toBe(2);
    expect(scene.corridorCount).toBe(1);
    expect(scene.corridors[0].segments).toHaveLength(2);

  });

  it("exposes exact segment ownership and standard deletion through wasm", () => {
    clearRoad(state);
    const first = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 20,
      endY: 0,
      handleAX: 20 / 3,
      handleAY: 0,
      handleBX: 40 / 3,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: 0,
      connectToFirstNode: false
    });
    expect(first.ok, first.error).toBe(true);
    const middle = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 20,
      startY: 0,
      endX: 40,
      endY: 0,
      handleAX: 80 / 3,
      handleAY: 0,
      handleBX: 100 / 3,
      handleBY: 0,
      startNodeId: first.endNodeId!,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: first.corridorId!,
      connectToFirstNode: false
    });
    expect(middle.ok, middle.error).toBe(true);
    const last = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 40,
      startY: 0,
      endX: 60,
      endY: 0,
      handleAX: 140 / 3,
      handleAY: 0,
      handleBX: 160 / 3,
      handleBY: 0,
      startNodeId: middle.endNodeId!,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: first.corridorId!,
      connectToFirstNode: false
    });
    expect(last.ok, last.error).toBe(true);

    const before = state.scene();
    expect(before.surfaceMeshes.some(
      (mesh) => mesh.ownerSegmentId === middle.segmentId
    )).toBe(true);
    expect(before.markingMeshes.some(
      (mesh) => mesh.ownerSegmentId === middle.segmentId
    )).toBe(true);

    const deleted = state.deleteSegment(middle.segmentId!);
    expect(deleted.ok, deleted.error).toBe(true);
    const after = state.scene();
    expect(after.segmentCount).toBe(2);
    expect(after.corridorCount).toBe(2);
    expect(after.centerlineSegments.map((segment) => segment.id)).toEqual(
      expect.arrayContaining([first.segmentId!, last.segmentId!])
    );
    expect(after.centerlineSegments.some(
      (segment) => segment.id === middle.segmentId
    )).toBe(false);
    expect(after.surfaceMeshes.some(
      (mesh) => mesh.ownerSegmentId === middle.segmentId
    )).toBe(false);
    expect(after.markingMeshes.some(
      (mesh) => mesh.ownerSegmentId === middle.segmentId
    )).toBe(false);
  });

  it("keeps one continuous multi-span drawing as one deletion unit through wasm", () => {
    clearRoad(state);
    const added = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 20,
      endY: 0,
      handleAX: 20 / 3,
      handleAY: 0,
      handleBX: 40 / 3,
      handleBY: 0,
      spans: [
        {
          kind: "line",
          startX: 0,
          startY: 0,
          endX: 20,
          endY: 0,
          handleAX: 20 / 3,
          handleAY: 0,
          handleBX: 40 / 3,
          handleBY: 0
        },
        {
          kind: "line",
          startX: 20,
          startY: 0,
          endX: 34,
          endY: 12,
          handleAX: 74 / 3,
          handleAY: 4,
          handleBX: 88 / 3,
          handleBY: 8
        }
      ],
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: 0,
      connectToFirstNode: false
    });
    expect(added.ok, added.error).toBe(true);

    const before = state.scene();
    expect(before.segmentCount).toBe(1);
    expect(before.centerlineSegments.length).toBeGreaterThan(1);
    expect(before.centerlineSegments.every(
      (segment) => segment.id === added.segmentId
    )).toBe(true);
    expect(before.surfaceMeshes.length).toBeGreaterThan(0);
    expect(before.surfaceMeshes.every(
      (mesh) => mesh.ownerSegmentId === added.segmentId
    )).toBe(true);
    expect(before.markingMeshes.length).toBeGreaterThan(0);
    expect(before.markingMeshes.every(
      (mesh) => mesh.ownerSegmentId === added.segmentId
    )).toBe(true);

    const deleted = state.deleteSegment(added.segmentId!);
    expect(deleted.ok, deleted.error).toBe(true);
    const after = state.scene();
    expect(after.segmentCount).toBe(0);
    expect(after.surfaceMeshes).toHaveLength(0);
    expect(after.markingMeshes).toHaveLength(0);
  });

  it("previews and commits endpoint movement through the node operation", () => {
    clearRoad(state);
    const added = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 30,
      endY: 0,
      handleAX: 10,
      handleAY: 0,
      handleBX: 20,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      extensionCorridorId: 0,
      connectToFirstNode: false
    });
    expect(added.ok, added.error).toBe(true);
    const before = state.scene();
    const editable = before.editableSegments.find(
      (segment) => segment.id === added.segmentId
    );
    expect(editable).toBeDefined();

    const preview = state.previewMoveNode({
      nodeId: editable!.nodeBId,
      x: 30,
      y: 8
    });
    expect(preview.ok, preview.error).toBe(true);
    expect(preview.meshes.length).toBeGreaterThan(0);
    const unmoved = state.scene();
    expect(unmoved.surfaceMeshes.length).toBe(before.surfaceMeshes.length);
    unmoved.surfaceMeshes.forEach((mesh, index) => expect(mesh).toBe(before.surfaceMeshes[index]));
    expect(state.scene().nodes.find((node) => node.id === editable!.nodeBId))
      .toMatchObject({ x: 30, y: 0 });

    const moved = state.moveNode({
      nodeId: editable!.nodeBId,
      x: 30,
      y: 8
    });
    expect(moved.ok, moved.error).toBe(true);
    expect(state.scene().nodes.find((node) => node.id === editable!.nodeBId))
      .toMatchObject({ x: 30, y: 8 });
  });

  it("keeps the final cross section perpendicular to an angled road", () => {
    clearRoad(state);
    const added = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 24,
      endY: 12,
      handleAX: 8,
      handleAY: 4,
      handleBX: 16,
      handleBY: 8,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(added.ok, added.error).toBe(true);
    const vertices = state.scene().surfaceMeshes[0].vertices;
    const rowCount = 2;
    const rowWidth = vertices.length / 3 / rowCount;
    const first = (rowCount - 1) * rowWidth * 3;
    const last = first + (rowWidth - 1) * 3;
    const crossX = vertices[last] - vertices[first];
    const crossY = vertices[last + 1] - vertices[first + 1];
    const tangentLength = Math.hypot(24, 12);
    const dot = crossX * 24 / tangentLength + crossY * 12 / tangentLength;
    expect(Math.abs(dot)).toBeLessThan(1e-5);
  });

  it("derives a curved degree-two connector without junction markings", () => {
    clearRoad(state);
    const base = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line", startX: 0, startY: 0, endX: 20, endY: 0,
      handleAX: 6, handleAY: 0, handleBX: 14, handleBY: 0,
      startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0, connectToFirstNode: false
    });
    expect(base.ok, base.error).toBe(true);
    const endpoint = state.scene().nodes.find((node) => Math.abs(node.x - 20) < 1e-6 && Math.abs(node.y) < 1e-6);
    expect(endpoint).toBeDefined();
    const corner = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line", startX: 20, startY: 0, endX: 20, endY: 24,
      handleAX: 20, handleAY: 8, handleBX: 20, handleBY: 16,
      startNodeId: endpoint!.id, startSegmentId: 0, startSegmentDistanceM: 0, connectToFirstNode: false
    });
    expect(corner.ok, corner.error).toBe(true);
    const scene = state.scene();
    expect(scene.junctionCount).toBe(0);
    expect(scene.markingMeshes.length).toBeGreaterThanOrEqual(2);
    expect(scene.markingMeshes.some((mesh) => mesh.material === "road_marking_stop")).toBe(false);
    expect(scene.markingMeshes.some((mesh) => mesh.material === "road_marking_crosswalk")).toBe(false);
    expect(scene.surfaceMeshes.filter((mesh) => mesh.material === "asphalt").length).toBeGreaterThan(2);
    expect(scene.surfaceMeshes.filter((mesh) => mesh.material === "sidewalk").length).toBeGreaterThan(2);
    expect(scene.surfaceMeshes.filter((mesh) => mesh.material === "curb").length).toBeGreaterThan(2);
  });

  it("splits a straight segment when a branch starts from a centerline snap", () => {
    clearRoad(state);
    const base = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0,
      startY: 0,
      endX: 40,
      endY: 0,
      handleAX: 13,
      handleAY: 0,
      handleBX: 27,
      handleBY: 0,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(base.ok, base.error).toBe(true);
    const baseSegmentId = state.scene().centerlineSegments[0].id;
    const branch = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 20,
      startY: 0,
      endX: 32,
      endY: 24,
      handleAX: 24,
      handleAY: 8,
      handleBX: 28,
      handleBY: 16,
      startNodeId: 0,
      startSegmentId: baseSegmentId,
      startSegmentDistanceM: 20,
      connectToFirstNode: false
    });
    expect(branch.ok, branch.error).toBe(true);
    const scene = state.scene();
    expect(scene.segmentCount).toBe(3);
    expect(scene.nodes.length).toBe(4);
    expect(scene.connectionGateCount).toBe(3);
    expect(scene.junctionCount).toBe(1);
    expect(scene.centerlineSegments.every((segment) =>
      scene.editableSegments.some((editable) => editable.id === segment.id)
    )).toBe(true);
    expect(scene.surfaceMeshes.filter((mesh) => mesh.material === "asphalt").length).toBeGreaterThan(3);
    expect(scene.surfaceMeshes.filter((mesh) => mesh.material === "sidewalk").length).toBeGreaterThan(3);
    expect(scene.surfaceMeshes.filter((mesh) => mesh.material === "curb").length).toBeGreaterThan(3);
    expect(scene.markingMeshes.length).toBeGreaterThanOrEqual(9);
  });

  it("keeps a zero-radius T local when the existing road uses 4m", () => {
    clearRoad(state);
    const base = state.addSegment({
      roadLayoutTemplateId: sectionId,
      junctionCornerRadiusM: 4,
      kind: "line",
      startX: -40, startY: 0, endX: 40, endY: 0,
      handleAX: -13, handleAY: 0, handleBX: 13, handleBY: 0,
      startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(base.ok, base.error).toBe(true);
    const baseSegmentId = state.scene().centerlineSegments[0].id;
    const branch = state.addSegment({
      roadLayoutTemplateId: sectionId,
      junctionCornerRadiusM: 0,
      kind: "line",
      startX: 0, startY: 0, endX: 0, endY: 40,
      handleAX: 0, handleAY: 13, handleBX: 0, handleBY: 27,
      startNodeId: 0, startSegmentId: baseSegmentId,
      startSegmentDistanceM: 40, connectToFirstNode: false
    });
    expect(branch.ok, branch.error).toBe(true);
    const scene = state.scene();
    const crosswalks = scene.markingMeshes.filter(
      (mesh) => mesh.material === "road_marking_crosswalk"
    );
    expect(crosswalks.length).toBeGreaterThan(0);
    const farthestCoordinate = Math.max(...crosswalks.flatMap((mesh) =>
      Array.from(mesh.vertices).filter((_value, index) => index % 3 !== 2).map(Math.abs)
    ));
    expect(farthestCoordinate).toBeLessThanOrEqual(10);
  });

  it("splits a straight segment when a branch ends at a centerline snap", () => {
    clearRoad(state);
    const base = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0, startY: 0, endX: 40, endY: 0,
      handleAX: 13, handleAY: 0, handleBX: 27, handleBY: 0,
      startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(base.ok, base.error).toBe(true);
    const baseSegmentId = state.scene().centerlineSegments[0].id;
    const branch = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 20, startY: 24, endX: 20, endY: 0,
      handleAX: 20, handleAY: 16, handleBX: 20, handleBY: 8,
      startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0,
      endNodeId: 0, endSegmentId: baseSegmentId, endSegmentDistanceM: 20,
      connectToFirstNode: false
    });
    expect(branch.ok, branch.error).toBe(true);
    const scene = state.scene();
    expect(scene.segmentCount).toBe(3);
    expect(scene.nodes.length).toBe(4);
    expect(scene.connectionGateCount).toBe(3);
    expect(scene.junctionCount).toBe(1);
  });

  it("connects two existing roads in one atomic interval", () => {
    clearRoad(state);
    const lower = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: -20, startY: 0, endX: 20, endY: 0,
      handleAX: -7, handleAY: 0, handleBX: 7, handleBY: 0,
      startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    const upper = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: -20, startY: 40, endX: 20, endY: 40,
      handleAX: -7, handleAY: 40, handleBX: 7, handleBY: 40,
      startNodeId: 0, startSegmentId: 0, startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(lower.ok && upper.ok).toBe(true);
    const [lowerId, upperId] = state.scene().editableSegments.map((item) => item.id);
    const preview = state.previewSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0, startY: 0, endX: 0, endY: 40,
      handleAX: 0, handleAY: 13, handleBX: 0, handleBY: 27,
      startNodeId: 0, startSegmentId: lowerId, startSegmentDistanceM: 20,
      endNodeId: 0, endSegmentId: upperId, endSegmentDistanceM: 20,
      connectToFirstNode: false
    });
    expect(preview.ok, preview.error).toBe(true);
    expect(preview.meshes.length).toBeGreaterThan(0);
    const connected = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: 0, startY: 0, endX: 0, endY: 40,
      handleAX: 0, handleAY: 13, handleBX: 0, handleBY: 27,
      startNodeId: 0, startSegmentId: lowerId, startSegmentDistanceM: 20,
      endNodeId: 0, endSegmentId: upperId, endSegmentDistanceM: 20,
      connectToFirstNode: false
    });
    expect(connected.ok, connected.error).toBe(true);
    const scene = state.scene();
    expect(scene.segmentCount).toBe(5);
    expect(scene.junctionCount).toBe(2);
    expect(scene.corridorCount).toBe(3);
  });

  it("splits a Bezier segment at the explicit centerline distance", () => {
    clearRoad(state);
    const base = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "bezier",
      startX: 0,
      startY: 0,
      endX: 80,
      endY: 0,
      handleAX: 20,
      handleAY: 10,
      handleBX: 60,
      handleBY: 10,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      connectToFirstNode: false
    });
    expect(base.ok, base.error).toBe(true);
    const centerlines = state.scene().centerlineSegments;
    const total = centerlines.at(-1)!.endSegmentDistanceM;
    const target = centerlines.reduce((best, segment) =>
      Math.abs(segment.startSegmentDistanceM - total * 0.5) < Math.abs(best.startSegmentDistanceM - total * 0.5)
        ? segment
        : best
    );
    const branch = state.addSegment({
      roadLayoutTemplateId: sectionId,
      kind: "line",
      startX: target.startX,
      startY: target.startY,
      endX: target.startX,
      endY: target.startY + 30,
      handleAX: target.startX,
      handleAY: target.startY + 10,
      handleBX: target.startX,
      handleBY: target.startY + 20,
      startNodeId: 0,
      startSegmentId: target.id,
      startSegmentDistanceM: target.startSegmentDistanceM,
      connectToFirstNode: false
    });
    expect(branch.ok, branch.error).toBe(true);
    expect(state.scene().segmentCount).toBe(3);
    expect(state.scene().junctionCount).toBe(1);
  });
});

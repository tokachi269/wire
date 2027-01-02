import { SceneChanges } from "../src/bridge/sceneChanges";
import { describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import {
  POLE_RENDER_SIDES,
  SampledWireCurve,
  WireScene,
  WIRE_RADIAL_SEGMENTS,
  backboneNodeHitId,
  defaultRoadMaterialTextureDefinition,
  distanceToScreenSegmentPx,
  makeSampledTubeGeometry,
  makeRoadSurfaceMaterial,
  makeRoadMeshGeometry,
  roadSurfaceColor,
  makeBackbonePick,
  poleAxisEndpoints,
  setPoleRotation
} from "../src/render/scene";
import { modelAssetCache } from "../src/render/modelAssets";
import { WireCells } from "../src/render/wireCells";
import { wirePatternAssetCache } from "../src/render/wirePatternAssets";
import { createViewerSnapshot } from "../src/store/viewer";
import { WireBridge } from "../src/bridge/wire";
import { roadGuideHalfWidth, roadGuidePoints } from "../src/road";
import type {
  BundlePlacement,
  ModelAssemblyBootstrapInput,
  ModelTransformInput,
  PoleInfo,
  SupportNodeInfo
} from "../src/model";

function rotateCoreXyz(value: THREE.Vector3, xDeg: number, yDeg: number, zDeg: number): THREE.Vector3 {
  const radians = [xDeg, yDeg, zDeg].map(THREE.MathUtils.degToRad);
  const [x, y, z] = radians;
  return value.clone()
    .applyAxisAngle(new THREE.Vector3(1, 0, 0), x)
    .applyAxisAngle(new THREE.Vector3(0, 1, 0), y)
    .applyAxisAngle(new THREE.Vector3(0, 0, 1), z);
}

describe("pole rendering", () => {
  it("uses the same X then Y then Z tilt composition as core port placement", () => {
    const rotation = { x: 3.4379, y: 1.75989, z: -57.805 };
    const pole = new THREE.Object3D();
    setPoleRotation(pole, rotation.x, rotation.y, rotation.z);

    const renderedTop = new THREE.Vector3(0, 0, 10).applyEuler(pole.rotation);
    const coreTop = rotateCoreXyz(new THREE.Vector3(0, 0, 10), rotation.x, rotation.y, rotation.z);

    expect(renderedTop.distanceTo(coreTop)).toBeLessThan(1e-12);
  });

  it("keeps the pole round while using triangular wire tubes", () => {
    expect(POLE_RENDER_SIDES).toBe(16);
    expect(WIRE_RADIAL_SEGMENTS).toBe(3);
  });
});

describe("sampled wire curve", () => {
  it("evaluates by arc distance across an uneven sample table", () => {
    const curve = new SampledWireCurve([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(5, 0, 0),
      new THREE.Vector3(5, 5, 0)
    ]);

    expect(curve.getPoint(0.5).toArray()).toEqual([5, 0, 0]);
    expect(curve.getPoint(0.75).toArray()).toEqual([5, 2.5, 0]);
  });

  it("builds one tube ring per core sample without resampling", () => {
    const samples = new Float64Array([
      0, 0, 0,
      1, 0, 0,
      2, 1, 0,
      3, 1, 1
    ]);
    const geometry = makeSampledTubeGeometry(samples, 0.02);
    expect(geometry.getAttribute("position").count).toBe(4 * WIRE_RADIAL_SEGMENTS);
    expect(geometry.getAttribute("normal").count).toBe(4 * WIRE_RADIAL_SEGMENTS);
    expect(geometry.getIndex()?.count).toBe(3 * WIRE_RADIAL_SEGMENTS * 6);
  });
});

/** As much of the scene as draws wires, fittings and poles. */
function contentScene(): any {
  return Object.assign(Object.create(WireScene.prototype), {
    content: new THREE.Group(),
    fittings: new THREE.Group(),
    wireShapes: new Map(),
    wireCells: new WireCells(),
    camera: new THREE.PerspectiveCamera(),
    modelObjects: new Map(),
    modelBatches: new Map(),
    regrouped: new Set(),
    pendingModelKeys: new Set(),
    poleMeshes: new Map(),
    modeledPoles: new Map(),
    synced: null
  });
}

describe("road rendering", () => {
  it("keeps authoritative road content stable across transient pointer updates", () => {
    const scene = Object.create(WireScene.prototype) as any;
    const snapshot = createViewerSnapshot();
    snapshot.road.scene.surfaceMeshes = [{
      ownerSegmentId: 7,
      material: "asphalt",
      uvMapping: "along_profile",
      vertices: new Float64Array([0, 0, 0, 1, 0, 0, 0, 1, 0]),
      indices: new Uint32Array([0, 1, 2]),
      normals: new Float64Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
      uv0: new Float64Array([0, 0, 0.25, 0, 0, 1]),
      materialGroups: [{ material: "asphalt", indexStart: 0, indexCount: 3 }]
    }];
    expect(scene.roadContentSourcesChanged(snapshot)).toBe(true);
    const firstOverlay = scene.sceneRoadOverlaySignature(snapshot);
    for (let index = 1; index <= 100; ++index) {
      snapshot.road.previewState = "guide";
      snapshot.road.laneTransitionCompleteT = index / 100;
      snapshot.road.hoveredDeleteSegmentId = index % 2 === 0 ? 7 : 0;
      expect(scene.roadContentSourcesChanged(snapshot)).toBe(false);
    }
    expect(scene.sceneRoadOverlaySignature(snapshot)).not.toBe(firstOverlay);
  });

  it("draws only the road meshes that core made again", () => {
    const scene = Object.create(WireScene.prototype) as any;
    scene.road = new THREE.Group();
    scene.roadDrawn = new Map();
    scene.roadMaterials = new Map();
    scene.litter = { setRoads: () => {} };
    scene.regrouped = new Set();
    const mesh = (ownerSegmentId: number, x: number) => ({
      ownerSegmentId,
      material: "asphalt",
      uvMapping: "world" as const,
      vertices: new Float64Array([x, 0, 0, x + 1, 0, 0, x, 1, 0]),
      indices: new Uint32Array([0, 1, 2]),
      normals: new Float64Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
      uv0: new Float64Array([0, 0, 1, 0, 0, 1]),
      materialGroups: []
    });
    const snapshot = createViewerSnapshot();
    snapshot.road.scene.surfaceMeshes = [mesh(1, 0), mesh(2, 10)];
    scene.syncRoadContent(snapshot);
    const [kept, replaced] = [...scene.road.children] as THREE.Mesh[];
    const dispose = vi.spyOn(replaced.geometry, "dispose");
    snapshot.road.scene.surfaceMeshes = [snapshot.road.scene.surfaceMeshes[0], mesh(2, 20)];
    scene.syncRoadContent(snapshot);
    expect(scene.road.children).toHaveLength(2);
    expect(scene.road.children).toContain(kept);
    expect(scene.road.children).not.toContain(replaced);
    expect(dispose).toHaveBeenCalledOnce();
  });

  it("does not rescan wire content for pointer-only snapshot updates", () => {
    const scene = Object.create(WireScene.prototype) as any;
    const snapshot = createViewerSnapshot();
    expect(scene.wireContentSourcesChanged(snapshot)).toBe(true);
    for (let index = 1; index <= 100; ++index) {
      snapshot.road.laneTransitionCompleteT = index / 100;
      expect(scene.wireContentSourcesChanged(snapshot)).toBe(false);
    }
    snapshot.parts = [...snapshot.parts];
    expect(scene.wireContentSourcesChanged(snapshot)).toBe(true);
  });

  it("uses core material keys instead of deriving materials from vertex height", () => {
    const geometry = makeRoadMeshGeometry({
      vertices: new Float64Array([
        0, 0, 0.15,
        1, 0, 0,
        0, 1, 0.15
      ]),
      indices: new Uint32Array([0, 1, 2])
    });
    expect(geometry.getAttribute("color")).toBeUndefined();
    expect(roadSurfaceColor("sidewalk")).not.toBe(roadSurfaceColor("asphalt"));
    expect(roadSurfaceColor("curb")).not.toBe(roadSurfaceColor("asphalt"));
  });

  it("uses image texture placeholders for authored material channels", () => {
    expect(defaultRoadMaterialTextureDefinition.albedoUrl).toMatch(/Asphalt025A_2K_Color\.webp/);
    expect(defaultRoadMaterialTextureDefinition.normalUrl).toMatch(/Asphalt025A_2K_NormalGL\.jpg/);
    expect(defaultRoadMaterialTextureDefinition.roughnessUrl).toMatch(/Asphalt025A_2K_Roughness\.webp/);
    expect(defaultRoadMaterialTextureDefinition.specularUrl).toMatch(/Asphalt025A_2K-JPG_Specular\.png/);

    const material = makeRoadSurfaceMaterial("asphalt");
    expect(material.map).toBeInstanceOf(THREE.Texture);
    expect(material.normalMap).toBeInstanceOf(THREE.Texture);
    expect(material.roughnessMap).toBeInstanceOf(THREE.Texture);
    expect(material.specularIntensityMap).toBeInstanceOf(THREE.Texture);
    expect(material.map).not.toBeInstanceOf(THREE.DataTexture);
    expect(material.map?.wrapS).toBe(THREE.RepeatWrapping);
    expect(material.map?.wrapT).toBe(THREE.RepeatWrapping);
    material.dispose();
  });

  it("keeps non-asphalt road materials untextured", () => {
    const sidewalk = makeRoadSurfaceMaterial("sidewalk");
    const crosswalk = makeRoadSurfaceMaterial("road_marking_crosswalk");
    expect(sidewalk.map).toBeNull();
    expect(sidewalk.color.getHex()).toBe(roadSurfaceColor("sidewalk"));
    expect(crosswalk.map).toBeNull();
    expect(crosswalk.color.getHex()).toBe(roadSurfaceColor("road_marking_crosswalk"));
    sidewalk.dispose();
    crosswalk.dispose();
  });

  it("builds a local width guide from the same cubic request used for commit", () => {
    const points = roadGuidePoints({
      kind: "bezier",
      startX: 0,
      startY: 0,
      endX: 9,
      endY: 0,
      handleAX: 3,
      handleAY: 4,
      handleBX: 6,
      handleBY: 4,
      startNodeId: 0,
      startSegmentId: 0,
      startSegmentDistanceM: 0,
      connectToFirstNode: false,
      roadLayoutTemplateId: 7
    }, 8);
    expect(points).toHaveLength(9);
    expect(points[0]).toEqual([0, 0, 0]);
    expect(points.at(-1)).toEqual([9, 0, 0]);
    expect(points[4][1]).toBeGreaterThan(0);
    expect(roadGuideHalfWidth([{
      id: 7,
      strips: [
        { id: 1, function: "sidewalk", widthM: 2 },
        { id: 2, function: "carriageway", widthM: 7 },
        { id: 3, function: "sidewalk", widthM: 2 }
      ],
      roadClass: "collector",
      alignmentOffsetFromLeftM: 5,
      sidewalkWidthM: 2,
      laneWidthM: 3.5,
      medianWidthM: 0,
      laneCount: 2,
      hasCenterLine: true,
      hasOuterLines: false,
      lanes: [],
      boundaries: []
    }], 7)).toBe(5.5);
  });

  it("picks road surface width instead of requiring centerline clicks", () => {
    const scene = Object.create(WireScene.prototype) as any;
    scene.snapshot = createViewerSnapshot();
    scene.snapshot.road.scene.centerlineSegments = [{
      id: 12,
      startX: 0,
      startY: 0,
      endX: 100,
      endY: 0,
      startSegmentDistanceM: 0,
      endSegmentDistanceM: 100,
      pickHalfWidthM: 5
    }];
    scene.snapshot.road.scene.nodes = [];
    scene.renderer = {
      domElement: {
        getBoundingClientRect: () => ({ left: 0, top: 0, width: 1000, height: 1000 })
      }
    };
    scene.projectToCanvas = (point: THREE.Vector3) =>
      new THREE.Vector2(point.x * 10, -point.y * 10);

    const hit = scene.pickRoadPoint(200, -40);
    expect(hit).not.toBeNull();
    expect(hit?.snap.segmentId).toBe(12);
    expect(hit?.snap.segmentDistanceM).toBeCloseTo(20);
  });
});

describe("backbone pick payload", () => {
  it("uses the support node id for pole snap picks instead of the pole id", () => {
    const node: SupportNodeInfo = {
      id: "node-10",
      kind: 0,
      poleId: "pole-2",
      x: 1,
      y: 2,
      z: 3
    };
    const pick = makeBackbonePick([node.x, node.y, node.z], 1, backboneNodeHitId(node));
    expect(pick.hitKind).toBe(1);
    expect(pick.hitId).toBe("node-10");
  });

  it("snaps pole-body screen hits to the support node instead of falling through to midair", () => {
    const pole: PoleInfo = {
      id: "pole-2",
      poleTypeId: 1,
      height: 100,
      positionX: 0,
      positionY: 0,
      positionZ: 0,
      rotationX: 0,
      rotationY: 0,
      rotationZ: 0,
      scaleX: 1,
      scaleY: 1,
      scaleZ: 1
    };
    const node: SupportNodeInfo = {
      id: "node-10",
      kind: 0,
      poleId: pole.id,
      x: 0,
      y: 0,
      z: 0
    };
    const [axisBase, axisTop] = poleAxisEndpoints(pole);
    expect(axisBase.toArray()).toEqual([0, 0, 0]);
    expect(axisTop.toArray()).toEqual([0, 0, 100]);
    expect(distanceToScreenSegmentPx(
      new THREE.Vector2(0, -92),
      new THREE.Vector2(axisBase.x, -axisBase.z),
      new THREE.Vector2(axisTop.x, -axisTop.z)
    )).toBe(0);

    const scene = Object.create(WireScene.prototype) as any;
    scene.snapshot = {
      ...createViewerSnapshot(),
      showBackboneOverlay: true,
      poles: [pole],
      supportNodes: [node],
      backboneEdges: []
    };
    scene.footByNode = new WeakMap();
    scene.renderer = {
      domElement: {
        getBoundingClientRect: () => ({ left: 0, top: 0, width: 200, height: 200 })
      }
    };
    scene.projectToCanvas = (point: THREE.Vector3) => new THREE.Vector2(point.x, -point.z);

    const hit = scene.pickBackbonePoint(0, -92);
    expect(hit).not.toBeNull();
    expect(hit.pick.hitKind).toBe(1);
    expect(hit.pick.hitId).toBe(node.id);
  });

  it("draws and picks a path at the foot of its poles, wherever the ground lies", () => {
    const at = (id: string, x: number, z: number, poleId: string): SupportNodeInfo =>
      ({ id, kind: poleId === "" ? 1 : 0, poleId, x, y: 0, z });
    const scene = Object.create(WireScene.prototype) as any;
    const drawn = new Map<string, number[]>();
    scene.drawnEdges = new Map();
    scene.drawnNodes = new Map();
    scene.footByNode = new WeakMap();
    scene.backboneLines = {
      put: (key: string, a: THREE.Vector3, b: THREE.Vector3) => drawn.set(key, [a.z, b.z]), drop: () => undefined
    };
    scene.backboneMarks = { put: (key: string, point: THREE.Vector3) => drawn.set(key, [point.z]), drop: () => undefined };
    scene.groundAccess = { heightAt: () => 11.5 };
    scene.snapshot = {
      ...createViewerSnapshot(),
      showBackboneOverlay: true,
      supportNodes: [at("pole", 0, 12, "p"), at("branch", 40, 19, "")],
      backboneEdges: [{ nodeAId: "pole", nodeBId: "branch" }]
    };
    scene.syncBackboneOverlay(scene.snapshot);
    expect(Object.fromEntries(drawn)).toEqual({ "pole|branch": [12, 11.5], pole: [12], branch: [11.5] });

    scene.renderer = {
      domElement: { getBoundingClientRect: () => ({ left: 0, top: 0, width: 200, height: 200 }) }
    };
    scene.projectToCanvas = (point: THREE.Vector3) => new THREE.Vector2(point.x * 10, -point.z * 10);
    expect(scene.pickBackbonePoint(0, -120).pick.hitId).toBe("pole");
    expect(scene.pickBackbonePoint(400, -115).pick.hitId).toBe("branch");
    expect(scene.pickBackbonePoint(200, -117).pick.hitKind).toBe(2);
    expect(scene.pickBackbonePoint(200, 0)).toBeNull();
  });
});

describe("scene part reuse", () => {
  it("rebuilds only the part the core redrew", () => {
    const patternSpy = vi.spyOn(wirePatternAssetCache, "variants").mockReturnValue([{
      points: [0, 1, 2, 3, 4].map((x) => new THREE.Vector3(x, 0, 0)), length: 4
    }]);
    const scene = contentScene();
    const snapshot = createViewerSnapshot();
    snapshot.parts = [{
      info: {
        partKey: "edge:1:lane:0",
        sourceVersion: "10",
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
        bundleTemplateId: 102,
        laneIndex: 0,
        runId: 1,
        sampleCount: 2,
        resolvedHelixRadius: 0,
        fittingCount: 0,
        tiedToMessenger: false
      },
      samples: new Float64Array([0, 0, 0, 10, 0, 0])
    }, {
      info: {
        partKey: "edge:2:lane:0",
        sourceVersion: "20",
        sampleOffset: 6,
        kind: 0,
        supplementalKind: 0,
        wireRadius: 0.02,
        materialStyle: 0,
        colorRgba: 0xffffffff,
        sourceNodeId: "0",
        sourceEdgeId: "2",
        sourceSpanId: "4",
        sourceBundleId: "3",
        bundleTemplateId: 102,
        laneIndex: 0,
        runId: 2,
        sampleCount: 2,
        resolvedHelixRadius: 0,
        fittingCount: 0,
        tiedToMessenger: false
      },
      samples: new Float64Array([0, 1, 0, 10, 1, 0])
    }];

    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.contentSyncStats).toMatchObject({
      total: 2, reused: 0, rebuilt: 2, removed: 0,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    const first = scene.wireShapes.get("edge:1:lane:0").geometry;
    const second = scene.wireShapes.get("edge:2:lane:0").geometry;
    snapshot.logs.push("unrelated store update");
    expect(scene.syncContent(snapshot)).toBe(false);
    expect(scene.contentSyncStats).toMatchObject({
      total: 2, reused: 2, rebuilt: 0, removed: 0,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    expect(scene.wireShapes.get("edge:1:lane:0").geometry).toBe(first);

    // A redrawn part comes back as a new object; the rest keep theirs.
    snapshot.parts[0] = {
      info: { ...snapshot.parts[0].info, sourceVersion: "11" },
      samples: new Float64Array([0, 2, 0, 10, 2, 0])
    };
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.contentSyncStats).toMatchObject({
      total: 2, reused: 1, rebuilt: 1, removed: 0,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    expect(scene.wireShapes.get("edge:1:lane:0").geometry).toBe(first);
    expect(scene.wireShapes.get("edge:2:lane:0").geometry).toBe(second);
    first.computeBoundingBox();
    const center = new THREE.Vector3();
    first.boundingBox!.getCenter(center);
    expect(center.y).toBeCloseTo(2, 2);

    snapshot.parts[0] = {
      info: snapshot.parts[0].info,
      samples: new Float64Array([0, 3, 0, 10, 3, 0])
    };
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.wireShapes.get("edge:1:lane:0").geometry).toBe(first);
    first.computeBoundingBox();
    first.boundingBox!.getCenter(center);
    expect(center.y).toBeCloseTo(3, 2);

    snapshot.parts.splice(1, 1);
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.contentSyncStats).toMatchObject({
      total: 1, reused: 1, rebuilt: 0, removed: 1,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    patternSpy.mockRestore();
  });

  it("renders supplemental parts from core color without a support material override", () => {
    const patternSpy = vi.spyOn(wirePatternAssetCache, "variants").mockReturnValue([{
      points: [0, 1, 2, 3, 4].map((x) => new THREE.Vector3(x, 0, 0)), length: 4
    }]);
    const scene = contentScene();
    const snapshot = createViewerSnapshot();
    const part = (partKey: string, supplementalKind: number, colorRgba: number, y: number) => ({
      info: {
        partKey,
        sourceVersion: "1",
        sampleOffset: 0,
        kind: supplementalKind === 0 ? 0 : 3,
        supplementalKind,
        wireRadius: 0.02,
        materialStyle: 0,
        colorRgba,
        sourceNodeId: "0",
        sourceEdgeId: "1",
        sourceSpanId: partKey,
        sourceBundleId: "3",
        bundleTemplateId: 101,
        laneIndex: 0,
        runId: 1,
        sampleCount: 2,
        resolvedHelixRadius: 0,
        fittingCount: 0,
        tiedToMessenger: false
      },
      samples: new Float64Array([0, y, 0, 10, y, 0])
    });
    snapshot.parts = [
      part("main", 0, 0xffffffff, 0),
      part("support-a", 1, 0xffffffff, 1),
      part("support-b", 1, 0x112233ff, 2)
    ];

    expect(scene.syncContent(snapshot)).toBe(true);
    const drawnAt = (y: number): number[] => {
      for (const { geometry } of scene.wireCells.group.children as THREE.Mesh[]) {
        const at = geometry.getAttribute("position");
        for (let index = 0; index < at.count; index += 1) {
          if (Math.abs(at.getY(index) - y) < 0.1) {
            const color = geometry.getAttribute("color");
            return [color.getX(index), color.getY(index), color.getZ(index), color.getW(index)];
          }
        }
      }
      throw new Error(`nothing is drawn at ${y}`);
    };
    expect(Math.max(...drawnAt(0).slice(0, 3))).toBeLessThan(0.2);
    expect(drawnAt(0)[3]).toBe(1);
    expect(drawnAt(1)).toEqual(drawnAt(0));
    expect(drawnAt(2)).not.toEqual(drawnAt(1));

    snapshot.parts[1] = {
      info: { ...snapshot.parts[1].info, sourceVersion: "2" },
      samples: snapshot.parts[1].samples
    };
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(drawnAt(1)).toEqual(drawnAt(0));
    expect(drawnAt(2)).not.toEqual(drawnAt(1));
    patternSpy.mockRestore();
  });
});

function defaultHvPlacement(): BundlePlacement[] {
  return [{
    id: 1,
    bundleTemplateId: 101,
    count: 3,
    explicit: true,
    height: 9.2,
    offset: -0.2,
    spacing: 0.45
  }];
}

const identityTransform = (): ModelTransformInput => ({
  positionX: 0, positionY: 0, positionZ: 0,
  rotationX: 0, rotationY: 0, rotationZ: 0,
  scaleX: 1, scaleY: 1, scaleZ: 1
});

function modelBootstrap(): ModelAssemblyBootstrapInput {
  return {
    assemblies: [{
      id: 9901,
      parts: [{ partId: 1, modelKey: "pole_body", descriptorName: "pole", descriptorVersion: 1,
        fitMode: 1, localTransform: identityTransform(), sockets: [] }],
      wireSocket: null
    }, {
      id: 9902,
      parts: [{
        partId: 1, modelKey: "hv_crossarm", descriptorName: "crossarm", descriptorVersion: 1,
        fitMode: 0, localTransform: identityTransform(),
        sockets: [{ name: "endpoint_mount", positionX: 0, positionY: 0, positionZ: 0.04,
          directionX: 0, directionY: 0, directionZ: 1 }]
      }],
      wireSocket: null,
      endpointMountSocket: { partId: 1, socketName: "endpoint_mount" }
    }, {
      id: 9903,
      parts: [{
        partId: 1, modelKey: "hv_insulator", descriptorName: "insulator", descriptorVersion: 1,
        fitMode: 0, localTransform: identityTransform(),
        sockets: [{ name: "wire", positionX: 0, positionY: 0, positionZ: -0.25,
          directionX: 1, directionY: 0, directionZ: 0 }]
      }],
      wireSocket: { partId: 1, socketName: "wire" }
    }],
    poleAssignments: [{ poleTypeId: 1, assemblyId: 9901, radiusBaseM: 0.16, radiusTopM: 0.10 }],
    bundleAssignments: [{ bundleTemplateId: 101, rowAssemblyId: 9902, endpointAssemblyId: 9903 }]
  };
}

describe("scene geometry from wasm", () => {
  it("creates three distinct model-aware HV meshes on first sync from a bridge snapshot", async () => {
    const patternSpy = vi.spyOn(wirePatternAssetCache, "variants").mockReturnValue([{
      points: [0, 1, 2, 3, 4].map((x) => new THREE.Vector3(x, 0, 0)), length: 4
    }]);
    const bridge = await WireBridge.create();
    const configured = bridge.configureModelAssemblies(modelBootstrap());
    expect(configured.ok, configured.error).toBe(true);
    const generated = bridge.generate(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      defaultHvPlacement(),
      0,
      1,
      0,
      0,
      []
    );
    expect(generated.ok, generated.error).toBe(true);

    const bridgeScene = bridge.scene();
    const snapshot = createViewerSnapshot();
    snapshot.parts = bridgeScene.parts;
    snapshot.models = bridgeScene.models;

    const scene = contentScene();

    expect(scene.syncContent(snapshot)).toBe(true);
    const hvKeys = snapshot.parts
      .filter((part) => part.info.kind === 0 && part.info.bundleTemplateId === 101)
      .map((part) => part.info.partKey);
    expect(hvKeys).toHaveLength(3);
    expect(new Set(hvKeys).size).toBe(3);

    const centers = hvKeys.map((key) => {
      const geometry = scene.wireShapes.get(key).geometry as THREE.BufferGeometry;
      geometry.computeBoundingBox();
      const center = new THREE.Vector3();
      geometry.boundingBox!.getCenter(center);
      return center;
    });
    const centerYs = centers.map((center) => center.y).sort((a, b) => a - b);
    expect(centerYs[0]).toBeCloseTo(-0.65, 2);
    expect(centerYs[1]).toBeCloseTo(-0.20, 2);
    expect(centerYs[2]).toBeCloseTo(0.25, 2);
    expect(centerYs[1] - centerYs[0]).toBeCloseTo(0.45, 2);
    expect(centerYs[2] - centerYs[1]).toBeCloseTo(0.45, 2);
    const insulatorYs = snapshot.models
      .filter((model) => model.modelKey === "hv_insulator" && !model.stableKey.includes(":intermediate-insulator:"))
      .map((model) => model.positionY.toFixed(3));
    expect(new Set(insulatorYs)).toEqual(new Set(["-0.650", "-0.200", "0.250"]));
    patternSpy.mockRestore();
    bridge.dispose();
  });
});

describe("drawing only what changed", () => {
  const box = new THREE.Group();
  box.add(new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial()));
  const shown = (scene: any) => {
    const fittings = new Map<string, number[]>();
    for (const [modelKey, batch] of scene.modelBatches) {
      const [mesh] = batch.meshes as THREE.InstancedMesh[];
      for (const [key, slot] of batch.slots) {
        fittings.set(`${modelKey}/${key}`, [...mesh.instanceMatrix.array.slice(slot * 16, slot * 16 + 16)]);
      }
      const free = Array.from({ length: batch.used }, (_, slot) => mesh.instanceMatrix.array[slot * 16 + 15] * mesh.instanceMatrix.array[slot * 16 + 10]);
      expect(free.filter((size) => size !== 0)).toHaveLength(batch.slots.size);
      expect(mesh.count).toBe(batch.used);
    }
    return {
      wires: new Map([...scene.wireShapes].map(([key, { drawn }]: any) => [key, drawn] as const).sort()),
      fittings: new Map([...fittings].sort()),
      poles: [...scene.poleMeshes.keys()].sort(),
      modeled: [...scene.modeledPoles.keys()].sort()
    };
  };

  it("shows the same as drawing all there is, after each edit and after several at once", async () => {
    const pattern = vi.spyOn(wirePatternAssetCache, "variants").mockReturnValue([{
      points: [0, 1, 2, 3, 4].map((x) => new THREE.Vector3(x, 0, 0)), length: 4
    }]);
    const loaded = vi.spyOn(modelAssetCache, "loadedModel")
      .mockImplementation((modelKey: string) => ({ modelKey, source: box }) as any);
    const bridge = await WireBridge.create();
    expect(bridge.configureModelAssemblies(modelBootstrap()).ok).toBe(true);
    const [followed, late] = [contentScene(), contentScene()];
    const snapshot = createViewerSnapshot();
    const draw = (scene: any) => scene.syncContent(snapshot);
    const line = (y: number, length: number) => {
      bridge.pushUndoSnapshot();
      return bridge.generate(new Float64Array([0, y, 0, length, y, 0]), defaultHvPlacement(), 0, 1, 0, 0, []);
    };
    const edits = [
      () => line(0, 90), () => line(30, 300), () => line(60, 60),
      () => bridge.undoLastEdit(), () => bridge.undoLastEdit(), () => bridge.redoLastEdit(), () => line(90, 400),
      () => bridge.updateGeometrySettings({ ...bridge.geometrySettings(), curveSamples: 9 }),
      () => bridge.undoLastEdit(), () => bridge.undoLastEdit()
    ];
    const whole = vi.spyOn(SceneChanges.prototype, "since");
    edits.forEach((edit, index) => {
      expect(edit().ok).toBe(true);
      const { parts, models, poles, sceneRevision, changes } = bridge.scene();
      Object.assign(snapshot, { parts, models, poles, sceneRevision, sceneChanges: changes });
      draw(followed);
      const fresh = contentScene();
      draw(fresh);
      expect(shown(followed)).toEqual(shown(fresh));
      if (index % 3 !== 2) return;
      draw(late);
      expect(shown(late)).toEqual(shown(fresh));
    });
    expect(whole.mock.results.filter(({ value }) => value !== null).length).toBeGreaterThan(5);
    for (const spy of [pattern, loaded, whole]) spy.mockRestore();
    bridge.dispose();
  });
});

describe("scene model reuse", () => {
  it("reuses the model batch for the same stable key and updates only its Core transform", () => {
    const source = new THREE.Group();
    source.add(new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial()));
    const bounds = new THREE.Box3(new THREE.Vector3(-0.5, -0.5, -0.5), new THREE.Vector3(0.5, 0.5, 0.5));
    (modelAssetCache as any).loaded.set("poleBody", {
      kind: "poleBody",
      modelKey: "pole_body",
      source,
      bounds,
      size: new THREE.Vector3(1, 1, 1),
      mountAnchor: new THREE.Vector3(),
      descriptorVersion: 1,
      adapter: { modelKey: "pole_body", url: "test", mountRule: "center" }
    });

    const scene = contentScene();
    const snapshot = createViewerSnapshot();
    snapshot.models = [{
      stableKey: "pole:1:9201:1",
      modelKey: "pole_body",
      contentVersion: "10",
      positionX: 1,
      positionY: 2,
      positionZ: 3,
      rotationX: 4,
      rotationY: 5,
      rotationZ: 6,
      scaleX: 1,
      scaleY: 1,
      scaleZ: 1
    }];

    expect(scene.syncContent(snapshot)).toBe(true);
    const firstBatch = scene.modelBatches.get("pole_body")!;
    expect(firstBatch.meshes).toHaveLength(1);
    const firstMesh = firstBatch.meshes[0] as THREE.InstancedMesh;
    const matrix = new THREE.Matrix4();
    firstMesh.getMatrixAt(0, matrix);
    expect(new THREE.Vector3().setFromMatrixPosition(matrix).toArray()).toEqual([1, 2, 3]);

    expect(scene.syncContent(snapshot)).toBe(false);
    expect(scene.modelBatches.get("pole_body")!.meshes[0]).toBe(firstMesh);

    snapshot.models[0] = {
      ...snapshot.models[0],
      contentVersion: "11",
      positionX: 8
    };
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.modelBatches.get("pole_body")!.meshes[0]).toBe(firstMesh);
    firstMesh.getMatrixAt(0, matrix);
    expect(new THREE.Vector3().setFromMatrixPosition(matrix).x).toBe(8);
    expect(scene.contentSyncStats.modelUpdated).toBe(1);

    snapshot.models = [];
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.modelObjects.size).toBe(0);
    expect(scene.modelBatches.size).toBe(0);
    expect(scene.contentSyncStats.modelRemoved).toBe(1);
    (modelAssetCache as any).loaded.delete("poleBody");
  });

  it("batches models with the same modelKey into one InstancedMesh without changing sync stats", () => {
    const source = new THREE.Group();
    source.add(new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial()));
    const bounds = new THREE.Box3(new THREE.Vector3(-0.5, -0.5, -0.5), new THREE.Vector3(0.5, 0.5, 0.5));
    (modelAssetCache as any).loaded.set("poleBody", {
      kind: "poleBody",
      modelKey: "pole_body",
      source,
      bounds,
      size: new THREE.Vector3(1, 1, 1),
      mountAnchor: new THREE.Vector3(),
      descriptorVersion: 1,
      adapter: { modelKey: "pole_body", url: "test", mountRule: "center" }
    });

    const scene = contentScene();
    const model = (stableKey: string, x: number) => ({
      stableKey,
      modelKey: "pole_body",
      contentVersion: "1",
      positionX: x,
      positionY: 0,
      positionZ: 0,
      rotationX: 0,
      rotationY: 0,
      rotationZ: 0,
      scaleX: 1,
      scaleY: 1,
      scaleZ: 1
    });
    const snapshot = createViewerSnapshot();
    snapshot.models = [model("pole:1:9201:1", 1), model("pole:2:9201:1", 2)];

    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.fittings.children).toHaveLength(1);
    expect(scene.fittings.children[0]).toBeInstanceOf(THREE.InstancedMesh);
    expect(scene.modelBatches.get("pole_body")!.used).toBe(2);
    expect((scene.fittings.children[0] as THREE.InstancedMesh).count).toBe(2);
    expect(scene.contentSyncStats).toMatchObject({
      total: 0, reused: 0, rebuilt: 0, removed: 0,
      modelTotal: 2, modelReused: 0, modelUpdated: 0, modelRebuilt: 2, modelRemoved: 0
    });

    expect(scene.syncContent(snapshot)).toBe(false);
    expect(scene.contentSyncStats).toMatchObject({
      total: 0, reused: 0, rebuilt: 0, removed: 0,
      modelTotal: 2, modelReused: 2, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    (modelAssetCache as any).loaded.delete("poleBody");
  });

  it("draws pole decoration drop wires and keeps the retired proxies out", () => {
    const patternSpy = vi.spyOn(wirePatternAssetCache, "variants").mockReturnValue([{
      points: [0, 1, 2, 3, 4].map((x) => new THREE.Vector3(x, 0, 0)), length: 4
    }]);
    const scene = contentScene();
    const snapshot = createViewerSnapshot();
    snapshot.parts = [{
      info: {
        partKey: "pole-decoration-lead:1",
        sourceVersion: "1",
        sampleOffset: 0,
        kind: 3,
        supplementalKind: 3,
        wireRadius: 0.02,
        materialStyle: 0,
        colorRgba: 0xffffffff,
        sourceNodeId: "1",
        sourceEdgeId: "1",
        sourceSpanId: "1",
        sourceBundleId: "1",
        bundleTemplateId: 101,
        laneIndex: 0,
        runId: 1,
        sampleCount: 2,
        resolvedHelixRadius: 0,
        fittingCount: 0,
        tiedToMessenger: false
      },
      samples: new Float64Array([0, 0, 0, 1, 0, 0])
    }];
    snapshot.models = [{
      stableKey: "pole-decoration:1:9208:1",
      modelKey: "pole_transformer_20kva_proxy",
      contentVersion: "1",
      positionX: 1,
      positionY: 2,
      positionZ: 3,
      rotationX: 0,
      rotationY: 0,
      rotationZ: 45,
      scaleX: 0.5,
      scaleY: 0.4,
      scaleZ: 0.8
    }];

    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.wireShapes.size).toBe(1);
    expect(scene.wireCells.group.children).toHaveLength(1);
    expect(scene.fittings.children).toHaveLength(0);
    expect(scene.pendingModelKeys.size).toBe(0);
    expect(scene.modelObjects.size).toBe(0);
    expect(scene.modelBatches.size).toBe(0);
    expect(scene.contentSyncStats).toMatchObject({
      total: 1, reused: 0, rebuilt: 1, removed: 0,
      modelTotal: 0, modelReused: 0, modelUpdated: 0, modelRebuilt: 0, modelRemoved: 0
    });
    patternSpy.mockRestore();
  });

  it("says the scene changed when wires are redrawn and the poles stand still", async () => {
    const bridge = await WireBridge.create();
    const generated = bridge.generate(
      new Float64Array([0, 0, 0, 12, 0, 0]),
      defaultHvPlacement(),
      0,
      1,
      0,
      0,
      []
    );
    expect(generated.ok, generated.error).toBe(true);

    const before = bridge.scene();
    const settings = bridge.geometrySettings();
    const applied = bridge.updateGeometrySettings({
      ...settings,
      curveSamples: settings.curveSamples + 6
    });
    expect(applied.ok, applied.error).toBe(true);
    const after = bridge.scene();

    expect(after.parts).toBe(before.parts);
    expect(after.poles).toBe(before.poles);
    expect(after.sceneRevision).not.toBe(before.sceneRevision);
  });

  it("redraws a reused pole when the support render option is toggled", () => {
    const pole: PoleInfo = {
      id: "pole-9",
      poleTypeId: 1,
      height: 9,
      positionX: 0,
      positionY: 0,
      positionZ: 0,
      rotationX: 0,
      rotationY: 0,
      rotationZ: 0,
      scaleX: 1,
      scaleY: 1,
      scaleZ: 1
    };
    const scene = contentScene();
    const snapshot = createViewerSnapshot();
    snapshot.poles = [pole];
    snapshot.solidSupportRender = true;

    expect(scene.syncContent(snapshot)).toBe(true);
    const solid = scene.poleMeshes.get("pole-9").object as THREE.Mesh;
    expect((solid.material as THREE.MeshStandardMaterial).wireframe).toBe(false);

    // The same pole object comes back: only the option changed.
    snapshot.solidSupportRender = false;
    expect(scene.syncContent(snapshot)).toBe(true);
    const wire = scene.poleMeshes.get("pole-9").object as THREE.Mesh;
    expect((wire.material as THREE.MeshStandardMaterial).wireframe).toBe(true);
  });

  it("clears the old batch when an instance moves to another model", () => {
    const asset = (kind: string, modelKey: string) => {
      const source = new THREE.Group();
      source.add(new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial()));
      (modelAssetCache as any).loaded.set(kind, {
        kind,
        modelKey,
        source,
        bounds: new THREE.Box3(new THREE.Vector3(-0.5, -0.5, -0.5), new THREE.Vector3(0.5, 0.5, 0.5)),
        size: new THREE.Vector3(1, 1, 1),
        mountAnchor: new THREE.Vector3(),
        descriptorVersion: 1,
        adapter: { modelKey, url: "test", mountRule: "center" }
      });
    };
    asset("poleBody", "pole_body");
    asset("strainBead", "strain_bead");

    const scene = contentScene();
    const model = (stableKey: string, modelKey: string, x: number) => ({
      stableKey,
      modelKey,
      contentVersion: "1",
      positionX: x,
      positionY: 0,
      positionZ: 0,
      rotationX: 0,
      rotationY: 0,
      rotationZ: 0,
      scaleX: 1,
      scaleY: 1,
      scaleZ: 1
    });
    const snapshot = createViewerSnapshot();
    snapshot.models = [model("fit:1", "pole_body", 1), model("fit:2", "pole_body", 2)];
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.modelBatches.get("pole_body")!.used).toBe(2);

    // The same fitting now draws another model: its old slot has to go.
    snapshot.models = [model("fit:1", "strain_bead", 1), model("fit:2", "pole_body", 2)];
    expect(scene.syncContent(snapshot)).toBe(true);
    expect(scene.modelBatches.get("pole_body")!.slots.has("fit:1")).toBe(false);
    expect(scene.modelBatches.get("pole_body")!.slots.has("fit:2")).toBe(true);
    expect(scene.modelBatches.get("strain_bead")!.slots.has("fit:1")).toBe(true);

    (modelAssetCache as any).loaded.delete("poleBody");
    (modelAssetCache as any).loaded.delete("strainBead");
  });
});

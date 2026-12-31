import fs from "node:fs/promises";
import { fileURLToPath } from "node:url";

import { afterEach, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { bendSmoothly, materializeFixedWiring } from "../src/render/fixedWiring";
import {
  buildDefaultModelBootstrap,
  cloneSharedAsset,
  loadModelAssets,
  ModelAssetCache,
  modelAssetAdapters,
  poleDeviceAssemblyId
} from "../src/render/modelAssets";

afterEach(() => vi.unstubAllGlobals());

function fixtureScene(): THREE.Group {
  const source = new THREE.Group();
  const root = new THREE.Group();
  root.name = modelAssetAdapters.leadSupportH01.rootNode;
  root.add(new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.2, 0.4), new THREE.MeshStandardMaterial()));
  source.add(root);
  for (const name of ["pole_body_end", "endpoint_mount", "wire"]) {
    const socket = new THREE.Object3D();
    socket.userData.wire_socket = name;
    socket.position.set(0.02, name === "pole_body_end" ? -1.235 : 0.05, 0);
    source.add(socket);
  }
  return source;
}

async function readFittings(filename = "pole_fittings.glb"): Promise<THREE.Group> {
  // Node has no image decoder; geometry, materials and their shared identities
  // are real GLB data. This test does not verify texture appearance.
  vi.stubGlobal("self", globalThis);
  vi.stubGlobal("createImageBitmap", async () => ({ width: 1, height: 1, close() {} }));
  const bytes = await fs.readFile(fileURLToPath(new URL(`../src/assets/${filename}`, import.meta.url)));
  return (await new GLTFLoader().parseAsync(
    bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), ""
  )).scene;
}

describe("model asset cache", () => {
  it("registers catalog support-detail proxies with fixed dimensions and no GLB load", async () => {
    const load = vi.fn(async () => {
      throw new Error("catalog support-detail proxies must not request GLB assets");
    });
    const cache = new ModelAssetCache(load);
    const [transformer, intermediateInsulator, supportBracket, pc6, mount, arrester, triplex, optical] = await Promise.all([
      cache.load("poleTransformer20kvaProxy"),
      cache.load("transformerIntermediateInsulatorProxy"),
      cache.load("transformerSupportBracketProxy"),
      cache.load("pc6CutoutProxy"),
      cache.load("tma13CutoutMountProxy"),
      cache.load("arresterGlB6gProxy"),
      cache.load("hvTriplexTermination60Proxy"),
      cache.load("aerialOpticalClosureRca3aoProxy")
    ]);

    expect(load).not.toHaveBeenCalled();
    expect(transformer.size.x).toBeCloseTo(0.430, 3);
    expect(transformer.size.y).toBeCloseTo(0.430, 3);
    expect(transformer.size.z).toBeCloseTo(0.610, 3);
    expect(intermediateInsulator.size.x).toBeCloseTo(0.360, 3);
    expect(intermediateInsulator.size.y).toBeCloseTo(0.104, 3);
    expect(intermediateInsulator.size.z).toBeCloseTo(0.104, 3);
    expect(supportBracket.size.x).toBeCloseTo(0.700, 3);
    expect(supportBracket.size.y).toBeCloseTo(0.260, 3);
    expect(supportBracket.size.z).toBeCloseTo(0.060, 3);
    expect(pc6.size.x).toBeCloseTo(0.406, 3);
    expect(pc6.size.y).toBeCloseTo(0.090, 3);
    expect(pc6.size.z).toBeCloseTo(0.094, 3);
    expect(mount.size.x).toBeCloseTo(0.150, 3);
    expect(mount.size.y).toBeCloseTo(0.032, 3);
    expect(mount.size.z).toBeCloseTo(0.115, 3);
    expect(arrester.size.x).toBeCloseTo(0.082, 3);
    expect(arrester.size.y).toBeCloseTo(0.082, 3);
    expect(arrester.size.z).toBeCloseTo(0.250, 3);
    expect(triplex.size.x).toBeCloseTo(0.580, 3);
    expect(triplex.size.y).toBeCloseTo(0.495, 3);
    expect(triplex.size.z).toBeLessThanOrEqual(0.130);
    expect(optical.size.x).toBeCloseTo(0.730, 3);
    expect(optical.size.y).toBeCloseTo(0.180, 3);
    expect(optical.size.z).toBeCloseTo(0.220, 3);
  });

  it("loads one source and shares geometry and material across clones", async () => {
    const geometry = new THREE.BoxGeometry(1, 12, 1);
    geometry.translate(0, 4, 0);
    const material = new THREE.MeshStandardMaterial();
    const source = new THREE.Group();
    source.add(new THREE.Mesh(geometry, material));
    const load = vi.fn(async () => source);
    const cache = new ModelAssetCache(load);

    const [first, second] = await Promise.all([cache.load("poleBody"), cache.load("poleBody")]);
    expect(first).toBe(second);
    expect(load).toHaveBeenCalledOnce();
    expect(cache.loadCount("poleBody")).toBe(1);

    const cloneA = cloneSharedAsset(first);
    const cloneB = cloneSharedAsset(first);
    let meshA: THREE.Mesh | null = null;
    let meshB: THREE.Mesh | null = null;
    cloneA.traverse((object) => { if (object instanceof THREE.Mesh) meshA = object; });
    cloneB.traverse((object) => { if (object instanceof THREE.Mesh) meshB = object; });
    expect(meshA).not.toBeNull();
    expect(meshB).not.toBeNull();
    expect(meshA!.geometry).toBe(meshB!.geometry);
    expect(meshA!.material).toBe(meshB!.material);
    expect(first.mountAnchor.y).toBeCloseTo(0, 12);
    expect(first.mountAnchor.x).toBeCloseTo(0, 12);
    expect(first.mountAnchor.z).toBeCloseTo(0, 12);
    expect(first.size.y * (10 / 12)).toBeCloseTo(10, 12);
  });

  it("builds HV, LV, and communication assemblies from measured local assets", async () => {
    const load = vi.fn(async () => {
      return fixtureScene();
    });
    const cache = new ModelAssetCache(load);
    const assets = await loadModelAssets(cache);
    const { poleBody: pole, crossarmHv: crossarm, belt } = assets;
    expect(cache.loadCount("poleBody")).toBe(1);
    expect(cache.loadCount("crossarmHv")).toBe(1);
    expect(cache.loadCount("belt")).toBe(1);
    expect(cache.loadCount("hvInsulator")).toBe(1);
    const bootstrap = buildDefaultModelBootstrap(assets);

    // The steel top starts at nine tenths of the pole, and the concrete below
    // it still tapers to its own measured top there.
    expect(bootstrap.poleAssignments.map((assignment) => assignment.poleTypeId)).toEqual([1, 2]);
    for (const { assemblyId, radiusBaseM, radiusTopM } of bootstrap.poleAssignments) {
      expect(assemblyId).toBe(9201);
      expect(radiusBaseM).toBe(pole.radialReferenceM);
      expect(radiusBaseM + (radiusTopM - radiusBaseM) * 0.9).toBeCloseTo(pole.radialTopM!, 12);
    }
    const distributionPole = bootstrap.assemblies.find((assembly) => assembly.id === 9201)!;
    expect(distributionPole.parts.map((p) => p.modelKey)).toEqual(["pole_body", "ground_peak"]);
    expect(distributionPole.parts[0].localTransform.scaleZ * pole.adapter.visibleLengthM!).toBeCloseTo(0.9, 12);
    expect(bootstrap.bundleAssignments).toContainEqual({
      bundleTemplateId: 102,
      rowAssemblyId: 9207,
      endpointAssemblyId: 9206,
      tapAssemblyId: 9214,
      outletBindingAssemblyId: 9210,
      supportBranchAssemblyId: 9211
    });
    expect(bootstrap.bundleAssignments).toContainEqual({
      bundleTemplateId: 104,
      tapAssemblyId: 9215,
      rowAssemblyId: 9207,
      endpointAssemblyId: 9204,
      supportBranchAssemblyId: 9211
    });
    expect(bootstrap.bundleAssignments).toContainEqual({
      bundleTemplateId: 105,
      inlineAssemblyId: 9213,
      tapAssemblyId: 9215,
      supportBranchAssemblyId: 9211,
      rowAssemblyId: 9207,
      endpointAssemblyId: 9204
    });
    const communication = bootstrap.assemblies.find((assembly) => assembly.id === 9204)!;
    expect(communication.parts.map((part) => part.modelKey)).toEqual(["messenger_clamp"]);
    const cableRow = bootstrap.assemblies.find((assembly) => assembly.id === 9207)!;
    expect(cableRow.parts.map((part) => [part.modelKey, part.fitMode])).toEqual([
      ["cable_arm", 5], ["pole_belt", 2], ["shaft_bracket", 6]
    ]);
    expect(cableRow.endpointMountSocket).toEqual({ partId: 1, socketName: "endpoint_mount" });
    expect(cableRow.parts[0].sockets[0].positionZ).toBeCloseTo(0.05, 12);
    const beltPart = cableRow.parts[1];
    expect(pole.radialReferenceM).not.toBeNull();
    expect(pole.radialTopM).not.toBeNull();
    expect(pole.radialReferenceM).toBeCloseTo((0.190 + 10 / 75) * 0.5, 12);
    expect(pole.radialTopM).toBeCloseTo(0.190 * 0.5, 12);
    expect(distributionPole.parts[0].localTransform.scaleX).toBe(1);
    expect(distributionPole.parts[0].localTransform.scaleY).toBe(1);
    expect(belt.radialReferenceM).not.toBeNull();
    expect(belt.radialReferenceM).toBeCloseTo((0.190 + 12 / 75) * 0.5, 12);
    expect(belt.mountAnchor.y).toBeCloseTo(belt.bounds.getCenter(new THREE.Vector3()).y, 12);
    expect(beltPart.localTransform.scaleX).toBeCloseTo(1 / belt.radialReferenceM!, 12);
    expect(beltPart.localTransform.scaleY).toBeCloseTo(1 / belt.radialReferenceM!, 12);
    expect(beltPart.localTransform.scaleZ).toBe(1);
    expect(communication.wireSocket).toEqual({ partId: 1, socketName: "wire" });
    const highVoltage = bootstrap.assemblies.find((assembly) => assembly.id === 9202)!;
    const highVoltageArm = highVoltage.parts.find((part) => part.modelKey === "hv_crossarm")!;
    expect(highVoltage.parts.map((part) => [part.modelKey, part.fitMode])).toEqual([
      ["hv_crossarm", 3], ["arm_ties", 2], ["lead_support_h_01", 0]
    ]);
    expect(highVoltageArm.fitMode).toBe(3);
    expect(highVoltageArm.localTransform.positionX).toBeCloseTo(0.14, 12);
    expect(highVoltage.endpointMountSocket).toEqual({ partId: 1, socketName: "endpoint_mount" });
    expect(highVoltageArm.sockets[0].positionZ).toBeCloseTo(crossarm.size.y * 0.5, 12);
    // The lead support hangs off the row, not the pole, so its height comes
    // from the row Core places and never from a number baked into the model.
    const leadSupport = highVoltage.parts.find((part) => part.modelKey === "lead_support_h_01")!;
    expect(leadSupport.fitMode).toBe(0);
    expect(leadSupport.localTransform.positionZ).toBe(0);
    const lowVoltage = bootstrap.assemblies.find((assembly) => assembly.id === 9206)!;
    expect(lowVoltage.parts.map((part) => part.modelKey)).toEqual(["low_voltage_spool"]);
    expect(lowVoltage.parts[0].fitMode).toBe(0);
    expect(lowVoltage.parts[0].sockets[0].positionZ).toBeCloseTo(0.05, 12);
    expect(lowVoltage.wireSocket).toEqual({ partId: 1, socketName: "wire" });
    const splices = bootstrap.assemblies.find((assembly) => assembly.id === 9213)!;
    expect(new Set(splices.parts.map((part) => part.modelKey)).size).toBe(4);
  });
  it("gives a fixed wire the points and the section it was authored with", async () => {
    const line = new THREE.LineSegments(new THREE.BufferGeometry()
      .setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0, 1, 0, 0, 2, 0.001, 0], 3))
      .setIndex([0, 1, 1, 2]));
    line.userData = { wire_radius_m: 0.01, wire_sides: 5 };
    const root = new THREE.Group().add(line);
    materializeFixedWiring(root);
    const tube = root.children[0].children[0] as THREE.Mesh;
    expect(tube.geometry.getAttribute("position").count).toBe(3 * 5);
  });

  it("bends a fixed wire without kinks, through every authored point", () => {
    const authored = [0, 0, 0, 1, 0, 0, 1, 1, 0, 2, 1, 1];
    const smooth = bendSmoothly(new Float64Array(authored));
    const points = Array.from({ length: smooth.length / 3 }, (_, i) => new THREE.Vector3(...smooth.slice(i * 3, i * 3 + 3)));
    for (let i = 0; i < authored.length; i += 3) {
      const at = new THREE.Vector3(authored[i], authored[i + 1], authored[i + 2]);
      expect(Math.min(...points.map((point) => point.distanceTo(at)))).toBeLessThan(1e-6);
    }
    for (let i = 1; i + 1 < points.length; i += 1) {
      const turn = points[i].clone().sub(points[i - 1]).angleTo(points[i + 1].clone().sub(points[i]));
      expect(turn).toBeLessThan(0.6);
    }
  });
  it("tells each connection the cable that ends there", async () => {
    const scene = await readFittings();
    const cache = new ModelAssetCache(async () => scene);
    const devices = await cache.loadPoleDevices();
    expect(devices.length).toBeGreaterThan(20);
    for (const { asset } of devices) {
      // These end in a bushing or a sheath, with no wire of their own to carry on.
      if (/^(switch_m_|transformer_m_01)/.test(asset.modelKey)) continue;
      for (const socket of asset.sockets.filter(({ name }) => name.startsWith("connect_"))) {
        expect(socket.cableRadiusM, `${asset.modelKey} ${socket.name}`).toBeGreaterThan(0.003);
        expect(socket.cableRgba, `${asset.modelKey} ${socket.name}`).toBeGreaterThan(0);
      }
    }
  });
  it("turns each connection so the outside cable runs straight on into the device's own", async () => {
    const scene = await readFittings();
    scene.updateMatrixWorld(true);
    const out = (node: THREE.Object3D) =>
      new THREE.Vector3(1, 0, 0).transformDirection(node.matrixWorld);
    const ends: { at: THREE.Vector3; into: THREE.Vector3 }[] = [];
    const connections: { node: THREE.Object3D; authored: THREE.Vector3 }[] = [];
    scene.traverse((node) => {
      if (node instanceof THREE.LineSegments && node.userData.wire_radius_m > 0) {
        const points = node.geometry.getAttribute("position");
        const index = node.geometry.getIndex()!;
        const uses = new Map<number, number[]>();
        for (let i = 0; i < index.count; i += 2) {
          const [a, b] = [index.getX(i), index.getX(i + 1)];
          uses.set(a, [...uses.get(a) ?? [], b]);
          uses.set(b, [...uses.get(b) ?? [], a]);
        }
        const point = (i: number) => new THREE.Vector3().fromBufferAttribute(points, i).applyMatrix4(node.matrixWorld);
        for (const [vertex, next] of uses) {
          if (next.length === 1) ends.push({ at: point(vertex), into: point(next[0]).sub(point(vertex)).normalize() });
        }
      } else if (/^connect_/.test(String(node.userData.wire_socket ?? node.name)) && !(node as THREE.Mesh).isMesh) {
        connections.push({ node, authored: out(node) });
      }
    });
    materializeFixedWiring(scene);
    scene.updateMatrixWorld(true);
    let checked = 0;
    for (const { node, authored } of connections) {
      const at = node.getWorldPosition(new THREE.Vector3());
      const end = ends.reduce((best, next) => next.at.distanceTo(at) < best.at.distanceTo(at) ? next : best);
      if (end.at.distanceTo(at) > 0.03) continue;
      const onward = end.into.clone().negate();
      // On top of an insulator both cables rise from one clamp; neither runs on into the other.
      if (authored.angleTo(onward) > Math.PI / 3) {
        expect(out(node).angleTo(authored), node.name).toBeLessThan(0.01);
        continue;
      }
      checked += 1;
      expect(out(node).angleTo(onward), node.name).toBeLessThan(0.18);
    }
    expect(checked).toBeGreaterThan(40);
  });
  it.each([
    ["transformer_m_01", "pole_fittings.glb"],
    ["strain_bead", "strain_bead.glb"]
  ] as const)("renders authored fixed-wire edges on %s", async (modelKey, filename) => {
    const scene = await readFittings(filename);
    const asset = await new ModelAssetCache(async () => scene).loadModel(modelKey);
    const pattern = asset.adapter.rootNode ? scene.getObjectByName(asset.adapter.rootNode)! : scene;
    const authored: THREE.LineSegments[] = [];
    pattern.traverse((node) => {
      if (node instanceof THREE.LineSegments && node.userData.wire_radius_m > 0) authored.push(node);
    });
    expect(authored.length).toBeGreaterThan(0);
    const wires: THREE.Object3D[] = [];
    asset.source.traverse((node) => { if (node.userData.wire_radius_m !== undefined) wires.push(node); });
    expect(wires.length).toBe(authored.length);
    for (const wire of wires) {
      expect(wire).toBeInstanceOf(THREE.Group);
      expect(wire.children.length).toBeGreaterThan(0);
      for (const run of wire.children) {
        expect(run).toBeInstanceOf(THREE.Mesh);
        expect((run as THREE.Mesh).geometry.getIndex()!.count).toBeGreaterThan(0);
      }
    }
  });
  it.each([
    "optical_splice", "optical_closure_large", "optical_closure_slim", "optical_closure_pale"
  ])("exports the cable entries of %s at both authored sockets", async (name) => {
    const scene = await readFittings(`${name}.glb`);
    scene.updateMatrixWorld(true);
    const bodies: THREE.Box3[] = [];
    const sockets = new Map<string, THREE.Vector3>();
    scene.traverse((node) => {
      if (node instanceof THREE.Mesh || node instanceof THREE.LineSegments) {
        bodies.push(new THREE.Box3().setFromObject(node, true));
      }
      if (node.userData.wire_socket) sockets.set(node.userData.wire_socket, node.getWorldPosition(new THREE.Vector3()));
    });
    for (const name of ["line_in", "line_out"]) {
      expect(sockets.has(name), name).toBe(true);
      expect(Math.min(...bodies.map(box => box.distanceToPoint(sockets.get(name)!))), name).toBeLessThan(0.001);
    }
  });
  it.each([["low_voltage_spool", "wire"], ["messenger_clamp", "wire"], ["cable_arm", "endpoint_mount"]])(
    "stands %s on the face it is bolted to", async (name, socketName) => {
      const asset = await new ModelAssetCache(async () => readFittings(`${name}.glb`)).loadModel(name);
      const socket = asset.sockets.find((candidate) => candidate.name === socketName)!;
      const box = new THREE.Box3().setFromObject(asset.source, true);
      if (name === "cable_arm") expect(socket.positionZ).toBeCloseTo(box.max.z, 4);
      else expect(socket.positionZ).toBeGreaterThan(0.03);
    });
  it("connects both ground-wire sockets to the bead's authored wire edges", async () => {
    const scene = await readFittings("strain_bead.glb");
    scene.updateMatrixWorld(true);
    const edges: THREE.Line3[] = [];
    const sockets = new Map<string, THREE.Vector3>();
    scene.traverse((node) => {
      if (node.userData.wire_socket) sockets.set(node.userData.wire_socket, node.getWorldPosition(new THREE.Vector3()));
      if (!(node instanceof THREE.LineSegments) || !(node.userData.wire_radius_m > 0)) return;
      const positions = node.geometry.getAttribute("position");
      const index = node.geometry.getIndex();
      const at = (i: number) => node.localToWorld(
        new THREE.Vector3().fromBufferAttribute(positions, index ? index.getX(i) : i));
      const count = index?.count ?? positions.count;
      for (let i = 0; i < count; i += 2) edges.push(new THREE.Line3(at(i), at(i + 1)));
    });
    const closest = new THREE.Vector3();
    for (const name of ["line_in", "line_out"]) {
      const socket = sockets.get(name);
      expect(socket, name).toBeDefined();
      expect(edges.some((e) =>
        e.closestPointToPoint(socket!, true, closest).distanceTo(socket!) < 1e-5), name).toBe(true);
    }
  });
  it("reads the transformer's wire sockets out of the shipped GLB", async () => {
    const cache = new ModelAssetCache(async (url) => {
      return url.endsWith("pole_fittings.glb") ? readFittings() : fixtureScene();
    });
    const assets = await loadModelAssets(cache);
    const transformer = (await cache.loadModel("transformer_m_01"));

    const connectors = transformer.sockets.filter((s) => s.name.startsWith("connect_"));
    expect(connectors.map((s) => s.name)).toEqual([
      "connect_hv_0", "connect_hv_1", "connect_lv_0", "connect_lv_1", "connect_lv_2"
    ]);
    const gltf = await readFittings();
    gltf.updateMatrixWorld(true);
    const root = gltf.getObjectByName("transformer_m_01_ROOT")!;
    const inverse = root.matrixWorld.clone().invert();
    const markers = new Map<string, THREE.Object3D>();
    root.traverse((o) => { if (o.userData.wire_socket) markers.set(o.userData.wire_socket, o); });
    for (const name of connectors.flatMap((s) => [s.name, "bend_" + s.name])) {
      const marker = markers.get(name)!;
      const local = inverse.clone().multiply(marker.matrixWorld);
      const p = new THREE.Vector3().setFromMatrixPosition(local);
      const dir = new THREE.Vector3(1, 0, 0).transformDirection(local);
      const socket = transformer.sockets.find((s) => s.name === name)!;
      expect(new THREE.Vector3(socket.positionX, socket.positionY, socket.positionZ)
        .distanceTo(new THREE.Vector3(p.x, -p.z, p.y))).toBeLessThan(1e-8);
      expect(new THREE.Vector3(socket.directionX, socket.directionY, socket.directionZ)
        .distanceTo(new THREE.Vector3(dir.x, -dir.z, dir.y))).toBeLessThan(1e-8);
    }
    // mountRule "origin" keeps the authored datum, so Core sees these unshifted.
    expect(transformer.mountAnchor.length()).toBeCloseTo(0, 12);

    const bootstrap = buildDefaultModelBootstrap(assets);
    const assembly = bootstrap.assemblies.find((entry) => entry.id === poleDeviceAssemblyId("transformer_m_01"))!;
    const tank = assembly.parts.find((part) => part.modelKey === transformer.modelKey)!;
    expect(tank.sockets).toEqual(transformer.sockets);
    // curve_parts.cpp drops a socket whose part is not kRigid.
    expect(tank.fitMode).toBe(0);
    expect(assembly.parts).toHaveLength(1);
    expect(tank.localTransform.positionX).toBe(0);
    const left = transformer.source.getObjectByName("support_left") as THREE.Mesh;
    const right = transformer.source.getObjectByName("support_right") as THREE.Mesh;
    expect(left.geometry).toBe(right.geometry);
    expect(left.material).toBe(right.material);
    const armBounds = new THREE.Box3().setFromObject(left);
    // The arms keep their 1.5 m length but hang further out on the line side.
    expect(armBounds.min.x).toBeCloseTo(-0.116385, 6);
    expect(armBounds.max.x).toBeCloseTo(1.383615, 6);
    expect(armBounds.max.z).toBeCloseTo(0, 6);
    const insulator = transformer.source.getObjectByName("arm_insulator")!;
    expect(new THREE.Box3().setFromObject(insulator).min.z).toBeCloseTo(0, 6);
  });

  it("offers every pattern that names a pole space, and puts only the number on every pole", async () => {
    const source = await readFittings();
    const authored: string[] = [];
    source.traverse((node) => { if (node.userData.pole_space !== undefined) authored.push(node.name); });
    const cache = new ModelAssetCache(async (url) => url.endsWith("pole_fittings.glb") ? source : fixtureScene());
    const { assemblies } = buildDefaultModelBootstrap(await loadModelAssets(cache));
    const devices = assemblies.filter((assembly) => assembly.poleSpace !== undefined);
    expect(devices.map(({ parts }) => `${parts[0].modelKey}_ROOT`).sort()).toEqual(authored.sort());
    expect(new Set(assemblies.map(({ id }) => id)).size).toBe(assemblies.length);
    const shares = new Map<string, number>();
    for (const { poleSpace, poleShare } of devices) {
      shares.set(poleSpace!, (shares.get(poleSpace!) ?? 0) + poleShare!);
    }
    for (const [space, share] of shares) {
      if (space === "number") expect(share).toBe(1);
      else expect(share, space).toBeLessThan(1);
    }
  });

  it("spends few triangles on a device, its wires included", async () => {
    const source = await readFittings();
    const cache = new ModelAssetCache(async (url) => url.endsWith("pole_fittings.glb") ? source : fixtureScene());
    for (const { asset } of await cache.loadPoleDevices()) {
      let triangles = 0;
      asset.source.traverse((node) => {
        if (node instanceof THREE.Mesh) triangles += node.geometry.getIndex()!.count / 3;
      });
      expect(triangles, asset.modelKey).toBeLessThan(6000);
    }
  });

  it("carries the lead support sockets on the row pattern", async () => {
    const cache = new ModelAssetCache(async (url) => {
      return url.endsWith("pole_fittings.glb") ? readFittings() : fixtureScene();
    });
    const assets = await loadModelAssets(cache);
    const support = assets.leadSupportH01;

    expect(support.sockets.map((socket) => socket.name)).toEqual(["lead_hv_0", "lead_hv_1"]);
    const [lead0, lead1] = support.sockets;
    // Row-local: x runs along the route, y along the crossarm, z from the row.
    expect(lead0.positionX).toBeCloseTo(-0.2174, 5);
    expect(lead0.positionY).toBeCloseTo(-0.822568, 5);
    expect(lead0.positionZ).toBeCloseTo(-0.08, 5);
    expect(lead1.positionX).toBeCloseTo(0.2783, 5);
    expect(lead1.positionY).toBeCloseTo(-0.822568, 5);
    expect(lead1.positionZ).toBeCloseTo(-0.08, 5);
    // Same part, same mesh: the support insulators reuse the authored one.
    const bodies = ["lead_support_insulator_0", "lead_support_insulator_1"].map(
      (name) => support.source.getObjectByName(name) as THREE.Mesh
    );
    expect(bodies[0].geometry).toBe(bodies[1].geometry);
  });

  it("keeps authored child edits and sockets while excluding the root display transform", async () => {
    // The authored socket position is asserted elsewhere. This reads it back
    // so that moving a socket in Blender does not fail the edit logic too.
    const authored = await new ModelAssetCache(async () => await readFittings())
      .loadModel("transformer_m_01");
    const before = authored.sockets.find((entry) => entry.name === "connect_lv_0")!;

    const source = await readFittings();
    const root = source.getObjectByName("transformer_m_01_ROOT")!;
    root.position.set(12, 5, -3);
    root.rotation.set(0.4, -0.7, 1.2);
    root.scale.set(2, 2, 2);
    const tank = root.getObjectByName("transformer_m_01")!;
    tank.position.x += 0.15;
    root.getObjectByName("connect_hv_0")!.name = "External HV connector";
    const asset = await new ModelAssetCache(async () => source).loadModel("transformer_m_01");
    expect(asset.sockets.some((entry) => entry.name === "connect_hv_0")).toBe(true);
    // The HV sockets hang off the lead support hardware, so only the low
    // voltage ones follow a tank edit.
    const socket = asset.sockets.find((entry) => entry.name === "connect_lv_0")!;
    expect(socket.positionX).toBeCloseTo(before.positionX + 0.15, 6);
    const arm = asset.source.getObjectByName("support_left")!;
    const position = new THREE.Vector3().setFromMatrixPosition(arm.matrixWorld);
    expect(position.x).toBeCloseTo(0.633615, 6);
    expect(root.position.x).toBe(12);
    expect(root.scale.x).toBe(2);
  });

  it("rejects a missing pattern root instead of loading the whole display", async () => {
    const cache = new ModelAssetCache(async () => new THREE.Group());
    await expect(cache.load("leadSupportH01")).rejects.toThrow("pattern root");
  });
});

import fs from "node:fs/promises";
import { fileURLToPath } from "node:url";

import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";

import type { VisualPartInfo } from "../src/model";
import {
  extractLooseEdgeChain,
  materializeWirePattern,
  planWirePatternPieces,
  wirePatternFamilies,
  wirePatternFamily,
  WirePatternAssetCache
} from "../src/render/wirePatternAssets";

async function shippedPatterns(): Promise<WirePatternAssetCache> {
  const bytes = await fs.readFile(fileURLToPath(new URL("../src/assets/wire_patterns.glb", import.meta.url)));
  const data = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
  const cache = new WirePatternAssetCache("", async () => (await new GLTFLoader().parseAsync(data, "")).scene);
  expect(await cache.loadAll()).toEqual([]);
  return cache;
}

function chain(points: number[][], indices: number[]): THREE.LineSegments {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(points.flat(), 3));
  geometry.setIndex(indices);
  return new THREE.LineSegments(geometry);
}

function toPoints(samples: Float64Array): THREE.Vector3[] {
  return Array.from({ length: samples.length / 3 }, (_, index) => new THREE.Vector3().fromArray(samples, index * 3));
}

function part(overrides: Partial<VisualPartInfo> = {}): VisualPartInfo {
  return {
    partKey: "0:0:1:2:3:4:5:0",
    sourceVersion: "99",
    sampleOffset: 0,
    kind: 0,
    supplementalKind: 0,
    wireRadius: 0.01,
    materialStyle: 0,
    colorRgba: 0xffffffff,
    sourceNodeId: "1",
    sourceEdgeId: "2",
    sourceSpanId: "3",
    sourceBundleId: "4",
    bundleTemplateId: 5,
    laneIndex: 0,
    runId: 0,
    sampleCount: 3,
    resolvedHelixRadius: 0,
    fittingCount: 0,
    tiedToMessenger: true,
    ...overrides
  };
}

const helixPart = { supplementalKind: 2, resolvedHelixRadius: 0.2 };

describe("wire pattern assets", () => {
  it("reports invalid assets without rejecting application startup", async () => {
    await expect(new WirePatternAssetCache("invalid.glb", async () => new THREE.Group()).loadAll())
      .resolves.toEqual(["no cable pattern"]);
  });

  it("reads one chain along X with Blender's up as up", () => {
    const asset = extractLooseEdgeChain(chain([[2, 0, 0], [0, 0, 0], [1, 0.3, -0.2]], [1, 2, 2, 0]));
    expect(asset.points.map((point) => point.toArray())).toEqual([[0, -0, 0], [1, 0.2, 0.3], [2, -0, 0]]
      .map((point) => point.map((value) => expect.closeTo(value, 6))));
    expect(asset.length).toBe(2);
  });

  it("refuses branches, separate chains and a wire that turns back", () => {
    expect(() => extractLooseEdgeChain(chain([[0, 0, 0], [1, 0, 0], [2, 0, 0], [2, 1, 0]], [0, 1, 1, 2, 1, 3]))).toThrow();
    expect(() => extractLooseEdgeChain(chain([[0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]], [0, 1, 2, 3]))).toThrow();
    expect(() => extractLooseEdgeChain(chain([[0, 0, 0], [2, 0, 0], [1, 1, 0], [3, 0, 0]], [0, 1, 1, 2, 2, 3]))).toThrow();
  });

  it("ships several patterns per family whose ends meet in any order", async () => {
    const cache = await shippedPatterns();
    for (const family of wirePatternFamilies) {
      const variants = cache.variants(family);
      expect(variants.length, family).toBeGreaterThan(2);
      for (const { points } of variants) {
        for (const end of [points[0], points[points.length - 1]]) {
          // A mirrored piece has to start where the one before it ended.
          expect(end.y).toBeCloseTo(0, 6);
          expect(end.z).toBeCloseTo(variants[0].points[0].z, 6);
        }
      }
    }
  });

  it("leaves connections and every wire under tension as the core drew them", () => {
    expect(wirePatternFamily(part())).toBe("cable");
    expect(wirePatternFamily(part({ tiedToMessenger: false }))).toBeNull();
    expect(wirePatternFamily(part({ kind: 1 }))).toBeNull();
    expect(wirePatternFamily(part({ kind: 3, supplementalKind: 1 }))).toBeNull();
    expect(wirePatternFamily(part({ kind: 3, ...helixPart }))).toBe("helix");
    expect(wirePatternFamily(part({ kind: 3, supplementalKind: 6, tiedToMessenger: false }))).toBeNull();
    const curve = new Float64Array([0, 0, 0, 10, 0, 0]);
    expect(materializeWirePattern(part({ tiedToMessenger: false }), curve)).toBe(curve);
  });

  it("covers the run and draws the same pieces for the same part", () => {
    const pieces = planWirePatternPieces(30, 8, 4, "part");
    expect(pieces.map((piece) => piece.start)).toEqual([0, 8, 16, 24]);
    expect(planWirePatternPieces(30, 8, 4, "part")).toEqual(pieces);
    expect(planWirePatternPieces(0.4, 8, 4, "part")).toHaveLength(1);
    const many = Array.from({ length: 80 }, (_, index) => planWirePatternPieces(8, 8, 4, `part:${index}`)[0]);
    expect(new Set(many.map((piece) => `${piece.pattern}:${piece.mirrored}`)).size).toBe(8);
  });

  it("strays a little from the core curve and still meets both ends", async () => {
    const cache = await shippedPatterns();
    const curve = new Float64Array(Array.from({ length: 41 }, (_, index) => {
      const t = index / 40;
      return [26 * t, 0, -2 * t * (1 - t)];
    }).flat());
    const wire = toPoints(materializeWirePattern(part(), curve, cache));
    expect(wire[0].distanceTo(new THREE.Vector3(0, 0, 0))).toBeLessThan(1e-9);
    expect(wire.at(-1)!.distanceTo(new THREE.Vector3(26, 0, 0))).toBeLessThan(1e-9);
    const strayed = Math.max(...wire.map((point) => Math.abs(point.y)));
    expect(strayed).toBeGreaterThan(0.005);
    expect(strayed).toBeLessThan(0.05);
  });

  it("winds irregularly around the cable at an authored distance", async () => {
    const cache = await shippedPatterns();
    const wire = toPoints(materializeWirePattern(part(helixPart), new Float64Array([0, 0, 0, 32, 0, 0]), cache));
    const reach = wire.map((point) => Math.hypot(point.y, point.z));
    expect(Math.max(...reach)).toBeGreaterThan(2 * reach.reduce((sum, value) => sum + value, 0) / reach.length);
    expect(Math.max(...reach)).toBeLessThan(0.2);
  });

  it("hangs a trunk in rings that pass under it and over its messenger", () => {
    const rings = toPoints(materializeWirePattern(
      part({ kind: 3, supplementalKind: 6, resolvedHelixRadius: 0.03, tiedToMessenger: false }),
      new Float64Array([0, 0, 0, 20, 0, 0])));
    expect(rings.every((point, index) => index === 0 || point.x >= rings[index - 1].x)).toBe(true);
    expect(Math.min(...rings.map((point) => point.z))).toBeCloseTo(-0.03, 6);
    const tops = rings.filter((point, index) => index > 0 && index + 1 < rings.length &&
      point.z > rings[index - 1].z && point.z >= rings[index + 1].z);
    expect(tops.length).toBeGreaterThan(36);
    expect(tops.length).toBeLessThan(52);
    expect(new Set(tops.map((point) => point.z.toFixed(4))).size).toBeGreaterThan(20);
    const between = tops.slice(1).map((point, index) => point.x - tops[index].x);
    expect(Math.min(...between), "a turn was squeezed in at the end").toBeGreaterThan(0.2);
  });

  it("bends only where the pattern was drawn", async () => {
    const cache = await shippedPatterns();
    const drawn = new Set(cache.variants("cable").flatMap(({ points }) => points.map(({ x }) => x.toFixed(4))));
    const straight = new Float64Array(Array.from({ length: 33 }, (_, index) => [index / 4, 0, 0]).flat());
    const wire = toPoints(materializeWirePattern(part(), straight, cache));
    expect(wire.filter((point) => !drawn.has(point.x.toFixed(4)))).toEqual([]);
  });

  it("draws the same wire with fewer points for a larger tolerance", async () => {
    const cache = await shippedPatterns();
    const curve = new Float64Array([0, 0, 0, 13, 0, -0.5, 26, 0, 0]);
    const counts = [0.003, 0.01, 0.03, 1].map((tolerance) =>
      materializeWirePattern(part(helixPart), curve, cache, tolerance).length / 3);
    for (let index = 1; index < counts.length; index += 1) expect(counts[index]).toBeLessThan(counts[index - 1]);
    expect(counts.at(-1)).toBeLessThanOrEqual(3);
  });
});

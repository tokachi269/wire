import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { makeSampledTubeGeometry, WIRE_RADIAL_SEGMENTS } from "../src/render/sampledTube";

const RADIUS = 0.012;

function polyline(points: [number, number, number][]): Float64Array {
  return Float64Array.from(points.flat());
}

function inwardFacingTriangles(geometry: THREE.BufferGeometry): number {
  const position = geometry.getAttribute("position");
  const normal = geometry.getAttribute("normal");
  const index = geometry.getIndex()!;
  const point = (slot: number) => new THREE.Vector3().fromBufferAttribute(position, index.getX(slot));
  const outward = (slot: number) => new THREE.Vector3().fromBufferAttribute(normal, index.getX(slot));
  let inward = 0;
  for (let slot = 0; slot + 2 < index.count; slot += 3) {
    const [a, b, c] = [point(slot), point(slot + 1), point(slot + 2)];
    const face = b.sub(a).cross(c.sub(a));
    if (face.lengthSq() < 1e-20) continue;
    const reference = outward(slot).add(outward(slot + 1)).add(outward(slot + 2));
    if (face.dot(reference) < 0) inward += 1;
  }
  return inward;
}

function ringAt(geometry: THREE.BufferGeometry, pointIndex: number): THREE.Vector3[] {
  const position = geometry.getAttribute("position");
  const row = pointIndex * WIRE_RADIAL_SEGMENTS;
  return Array.from({ length: WIRE_RADIAL_SEGMENTS }, (_unused, slot) =>
    new THREE.Vector3().fromBufferAttribute(position, row + slot));
}

function ringDistance(a: THREE.Vector3[], b: THREE.Vector3[]): number {
  return Math.max(...a.map((point) => Math.min(...b.map((other) => point.distanceTo(other)))));
}

describe("sampled tube", () => {
  it("winds every triangle so the outside faces out", () => {
    // Back faces are culled, so inward winding shows the inside of the wire.
    const geometry = makeSampledTubeGeometry(polyline([
      [0, 0, 10], [4, 0.2, 9.4], [8, 0.3, 9.2], [12, 0.2, 9.4], [16, 0, 10]
    ]), RADIUS);
    expect(inwardFacingTriangles(geometry)).toBe(0);
  });

  it("keeps the ring facing forward where the curve doubles back", () => {
    const geometry = makeSampledTubeGeometry(polyline([
      [0, 0, 9], [1, 0, 9], [1.2, 0, 9.3], [1, 0, 9.6], [0, 0, 9.6]
    ]), RADIUS);
    expect(inwardFacingTriangles(geometry)).toBe(0);
  });

  it("gives two parts that meet the same ring, whichever way each was sampled", () => {
    // Curve parts are meshed one at a time and often run nose to nose into the
    // point they share, so the ring there cannot depend on the way round.
    // One curve cut in two: it runs straight through the point they share, so
    // the two parts reach it along the same line from opposite sides.
    const join: [number, number, number] = [6, 0, 9.2];
    const forward = makeSampledTubeGeometry(polyline([[0, 1, 10.4], [3, 0, 9.6], join]), RADIUS);
    const backward = makeSampledTubeGeometry(polyline([[12, 1, 8.4], [9, 0, 8.8], join]), RADIUS);
    const reversed = makeSampledTubeGeometry(polyline([join, [9, 0, 8.8], [12, 1, 8.4]]), RADIUS);

    expect(ringDistance(ringAt(forward, 2), ringAt(backward, 2))).toBeLessThan(1e-9);
    expect(ringDistance(ringAt(backward, 2), ringAt(reversed, 0))).toBeLessThan(1e-9);
  });

  it("holds a steady ring down a wire that hangs straight", () => {
    const geometry = makeSampledTubeGeometry(polyline([
      [2, 1, 9], [2, 1, 8], [2, 1, 7], [2, 1, 6]
    ]), RADIUS);
    expect(inwardFacingTriangles(geometry)).toBe(0);
    expect(ringDistance(ringAt(geometry, 0).map((p) => p.setZ(0)), ringAt(geometry, 3).map((p) => p.setZ(0))))
      .toBeLessThan(1e-9);
  });
});

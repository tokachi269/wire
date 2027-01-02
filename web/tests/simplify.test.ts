import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { simplified } from "../src/render/simplify";

const surfaceOf = (geometry: THREE.BufferGeometry) => ({
  positions: geometry.attributes.position.array, normals: geometry.attributes.normal.array, indices: geometry.index!.array
});

const areaOf = (positions: ArrayLike<number>, indices: ArrayLike<number>) => {
  const corner = (at: number) => new THREE.Vector3().fromArray(positions as number[], indices[at] * 3);
  let area = 0;
  for (let at = 0; at < indices.length; at += 3) area += new THREE.Triangle(corner(at), corner(at + 1), corner(at + 2)).getArea();
  return area;
};

describe("a surface with fewer triangles", () => {
  it("is as flat as before where it was flat", () => {
    const geometry = new THREE.BoxGeometry(1, 2, 3, 6, 6, 6);
    const left = simplified(surfaceOf(geometry), 0.001);
    expect(left.length / 3).toBe(12);
    expect(areaOf(geometry.attributes.position.array, left)).toBeCloseTo(22, 6);
  });

  it("stays within what it may be off", () => {
    const geometry = new THREE.SphereGeometry(1, 48, 32);
    for (const [offM, part] of [[0.01, 0.8], [0.05, 0.4]]) {
      const left = simplified(surfaceOf(geometry), offM);
      expect(left.length).toBeLessThan(part * geometry.index!.count);
      const { array } = geometry.attributes.position;
      const corner = (at: number) => new THREE.Vector3().fromArray(array, left[at] * 3);
      for (let at = 0; at < left.length; at += 3) {
        const middle = corner(at).add(corner(at + 1)).add(corner(at + 2)).divideScalar(3);
        expect(1 - middle.length()).toBeLessThan(3 * offM);
      }
    }
  });

  it("leaves a thing that is smaller than that, and no ribbon of it", () => {
    const rod = new THREE.CylinderGeometry(0.01, 0.01, 1, 16);
    const left = simplified(surfaceOf(rod), 0.1);
    expect(left.length).toBeGreaterThan(0);
    expect(left.length).toBeLessThan(rod.index!.count);
    const { array } = rod.attributes.position;
    const size = new THREE.Box3().setFromPoints(Array.from(left, (vertex) => new THREE.Vector3().fromArray(array, vertex * 3))).getSize(new THREE.Vector3());
    expect(Math.min(size.x, size.z)).toBeGreaterThan(0.01);
    expect(size.y).toBeCloseTo(1, 6);
  });

  it("keeps the rim of a sheet", () => {
    const sheet = new THREE.PlaneGeometry(2, 1, 8, 8);
    const left = simplified(surfaceOf(sheet), 0.001);
    expect(left.length / 3).toBe(2);
    expect(areaOf(sheet.attributes.position.array, left)).toBeCloseTo(2, 6);
  });

  it.each([
    ["a pole", new THREE.CylinderGeometry(0.1, 0.19, 12, 48, 24)],
    ["a box", new THREE.BoxGeometry(0.1, 0.06, 0.4, 3, 3, 3)],
    ["a ring", new THREE.TorusGeometry(0.1, 0.02, 8, 24)],
    ["a cap", new THREE.CylinderGeometry(0.02, 0.06, 0.05, 12)]
  ])("does not light %s from behind", (_, geometry) => {
    const { position, normal } = geometry.attributes;
    for (const offM of [0.005, 0.02, 0.08]) {
      const left = simplified(surfaceOf(geometry), offM);
      for (let at = 0; at < left.length; at += 3) {
        const [a, b, c] = [0, 1, 2].map((corner) => new THREE.Vector3().fromBufferAttribute(position, left[at + corner]));
        const facing = b.sub(a).cross(c.sub(a)).normalize();
        for (const vertex of left.subarray(at, at + 3)) expect(facing.dot(new THREE.Vector3().fromBufferAttribute(normal, vertex))).toBeGreaterThan(0);
      }
    }
  });
});

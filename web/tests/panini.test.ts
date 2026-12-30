import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { tanToEdge, toDrawn, toSeen } from "../src/render/panini";

describe("Panini projection", () => {
  const points = [[0, 0], [0.4, -0.7], [-0.95, 0.9], [1, 1]].map(([x, y]) => new THREE.Vector2(x, y));

  it.each([[20, 1.6], [48, 1.6], [75, 2.4], [110, 1.6]])("goes there and back at %s degrees", (fov, aspect) => {
    const edge = tanToEdge(new THREE.PerspectiveCamera(fov, aspect));
    for (const point of points) expect(toSeen(toDrawn(point, edge), edge).distanceTo(point)).toBeLessThan(1e-9);
  });

  it("shows nothing that was not drawn, and keeps the corners", () => {
    const edge = tanToEdge(new THREE.PerspectiveCamera(75, 1.6));
    for (let x = -1; x <= 1; x += 0.1) {
      const drawn = toDrawn(new THREE.Vector2(x, 1), edge);
      expect(Math.max(Math.abs(drawn.x), Math.abs(drawn.y))).toBeLessThanOrEqual(1 + 1e-9);
    }
    expect(toDrawn(new THREE.Vector2(1, -1), edge).distanceTo(new THREE.Vector2(1, -1))).toBeLessThan(1e-9);
  });

  it("draws a round thing at the side rounder than the camera does", () => {
    const camera = new THREE.PerspectiveCamera(75, 1.6);
    const edge = tanToEdge(camera);
    const bearing = Math.atan(edge) * 0.8;
    const wide = (bend: (drawn: THREE.Vector2) => THREE.Vector2) => {
      const at = (turn: number, rise: number) => {
        const across = Math.tan(bearing + turn);
        const up = rise * Math.hypot(1, across);
        return bend(new THREE.Vector2(across / edge, up * camera.aspect / edge));
      };
      const [left, right, low, high] = [at(-0.01, 0), at(0.01, 0), at(0, -0.01), at(0, 0.01)];
      return (right.x - left.x) * camera.aspect / (high.y - low.y);
    };
    const plain = wide((drawn) => drawn);
    expect(plain).toBeGreaterThan(1.3);
    expect(wide((drawn) => toSeen(drawn, edge)) - 1).toBeLessThan((plain - 1) * 0.5);
  });
});

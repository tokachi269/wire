import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { shadowSquares, SHADOW_MAP_PX } from "../src/render/shadowMap";

function cameraAt(eye: [number, number, number], at: [number, number, number]): THREE.PerspectiveCamera {
  const camera = new THREE.PerspectiveCamera(48, 1.6, 0.05, 2000);
  camera.up.set(0, 0, 1);
  camera.position.set(...eye);
  camera.lookAt(...at);
  camera.updateMatrixWorld();
  return camera;
}

/** Where a point of the screen shows the ground. */
function groundAt(camera: THREE.PerspectiveCamera, x: number, y: number): THREE.Vector3 {
  const way = new THREE.Vector3(x, y, 0.5).unproject(camera).sub(camera.position);
  return camera.position.clone().addScaledVector(way, -camera.position.z / way.z);
}

describe("shadow maps", () => {
  const views: Array<[string, THREE.PerspectiveCamera]> = [
    ["from the street", cameraAt([0, 0, 1.6], [30, 40, 1])],
    ["from a roof, far off the middle", cameraAt([0, 0, 9], [0, 300, 0])],
    ["down on a corner", cameraAt([10, 5, 40], [30, 25, 0])],
    ["from high above", cameraAt([0, 0, 260], [5, 1, 0])],
    ["over the town", cameraAt([-150, -150, 120], [0, 0, 0])]
  ];

  it.each(views)("cover the nearest ground %s", (_, camera) => {
    const [fine, coarse] = shadowSquares(camera, 0);
    for (const x of [-1, 0, 1]) {
      const near = groundAt(camera, x, -1);
      for (const { centre, halfM } of [fine, coarse]) expect(near.distanceTo(centre)).toBeLessThan(halfM * 1.02);
    }
    expect(coarse.halfM).toBeGreaterThanOrEqual(3.9 * fine.halfM);
  });

  it("are as fine as the view is near", () => {
    const halves = views.map(([, camera]) => shadowSquares(camera, 0)[0].halfM);
    expect(halves[0]).toBe(48);
    expect(halves[3]).toBeGreaterThan(200);
    expect(2 * halves[0] / SHADOW_MAP_PX).toBeLessThan(0.05);
  });

  it("are kept from creeping by less than a texel", () => {
    const places = [0, 0.01, 0.02].map((x) => shadowSquares(cameraAt([x, 0, 1.6], [x + 30, 40, 1]), 0)[0].centre.toArray().join());
    expect(new Set(places).size).toBeLessThanOrEqual(2);
  });

  it("are read in a loop, which takes a fraction of the time to make a shader of", () => {
    const chunk = THREE.ShaderChunk.shadowmap_pars_fragment;
    const own = chunk.slice(chunk.indexOf("defined( SHADOWMAP_TYPE_PCF )"), chunk.indexOf("SHADOWMAP_TYPE_PCF_SOFT"));
    expect(own).toContain("read < reads");
    expect(own.match(/texture2DCompare|textureLod/g)).toHaveLength(1);
  });

  it("are both read where the sun shines", () => {
    const chunk = THREE.ShaderChunk.lights_fragment_begin;
    expect(chunk).toContain("directionalShadowMap[1]");
    expect(chunk.match(/#if/g)!.length).toBe(chunk.match(/#endif/g)!.length);
  });
});

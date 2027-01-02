import * as THREE from "three";
import { afterEach, describe, expect, it } from "vitest";
import { Sight } from "../src/render/sight";
import { Together } from "../src/render/together";
import { placed, type Drawn } from "./drawnTogether";

/** The same numbers in every run. */
function numbers(seed: number): (from: number, to: number) => number {
  let state = seed;
  return (from, to) => {
    state = (state * 1103515245 + 12345) % 2147483648;
    return from + (to - from) * state / 2147483648;
  };
}

const camera = (fov: number, aspect: number) => new THREE.PerspectiveCamera(fov, aspect, 0.1, 5000);

describe("what is in sight", () => {
  it.each([["a wide screen", 48, 16 / 9], ["a phone", 48, 0.45], ["a wide lens", 90, 1.8]])("misses nothing that is seen, however the eye goes on from there: %s", (_, fov, aspect) => {
    const any = numbers(7);
    const sight = new Sight();
    const eye = camera(fov, aspect);
    let [kept, seen, hidden] = [0, 0, 0];
    for (let step = 0; step < 400; step += 1) {
      eye.position.add(new THREE.Vector3(any(-2, 2), any(-2, 2), any(-0.5, 0.5)));
      eye.rotateOnWorldAxis(new THREE.Vector3(any(-1, 1), any(-1, 1), any(-1, 1)).normalize(), any(0, 0.12));
      eye.updateMatrixWorld();
      if (!sight.follow(eye, 2)) kept += 1;
      const view = new THREE.Frustum().setFromProjectionMatrix(eye.projectionMatrix.clone().multiply(eye.matrixWorldInverse));
      for (let thing = 0; thing < 60; thing += 1) {
        const at = new THREE.Vector3(any(-90, 90), any(-90, 90), any(-90, 90)).add(eye.position);
        const ball = new THREE.Sphere(at, any(0.05, 3));
        const held = sight.sees(at.x, at.y, at.z, ball.radius);
        if (view.intersectsSphere(ball)) expect(held).toBe(true);
        if (held) seen += 1;
        else hidden += 1;
      }
    }
    expect(kept).toBeGreaterThan(50);
    expect(hidden).toBeGreaterThan(seen);
  });
});

describe("copies drawn together", () => {
  afterEach(() => {
    Together.numbered = true;
  });

  it.each([true, false])("are drawn where they are in sight, and cast a shadow from anywhere (numbered: %s)", (numbered) => {
    Together.numbered = numbered;
    const sight = new Sight();
    const eye = camera(48, 1);
    const look = (x: number) => {
      eye.lookAt(x, 0, 0);
      eye.updateMatrixWorld();
      return sight.follow(eye, 0);
    };
    const poles = new THREE.InstancedMesh(new THREE.BoxGeometry(2, 2, 2), new THREE.MeshStandardMaterial(), 5);
    [40, -40, 60, -60, 0].forEach((x, index) =>
      poles.setMatrixAt(index, new THREE.Matrix4().makeScale(...(index === 4 ? [0, 0, 0] : [1, 1, 1]) as [number, number, number]).setPosition(x, 0, 0)));
    const sources = new THREE.Group().add(poles);
    const together = new Together(sources, sight);
    look(1);
    together.update();
    const batch = together.group.children[0] as Drawn;
    const places = () => placed(batch).map(({ min, max }) => (min.x + max.x) / 2).sort((a, b) => a - b);
    expect(places()).toEqual([40, 60]);
    (batch.onBeforeShadow as () => void)();
    expect(places()).toEqual([-60, -40, 0, 40, 60]);
    (batch.onAfterShadow as () => void)();
    expect(look(-1)).toBe(true);
    together.lookAgain();
    expect(places()).toEqual([-60, -40]);
    expect(together.update()).toBe(false);
    expect(Array.from({ length: 4 }, (_, index) => {
      const matrix = new THREE.Matrix4();
      poles.getMatrixAt(index, matrix);
      return matrix.elements[12];
    })).toEqual([40, -40, 60, -60]);
  });
});

import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { Litter } from "../src/render/litter";
import type { RoadWearData } from "../src/road";

const LEFT_VERGE = 7;

/** A strip for weeds beside a road, 16 m long. */
function strip(x: number): RoadWearData {
  const rows = [0, 8, 16].map((along) => [[x + along, 0.4, 0], [x + along, 0, 0]]);
  const count = rows.length * 2;
  return {
    vertices: new Float64Array(rows.flat(2)),
    uv0: new Float64Array([0, 8, 16].flatMap((along) => [along, 0, along, 1])),
    marks: new Float64Array(Array.from({ length: count }, () => [0, 0, LEFT_VERGE, 0]).flat())
  } as unknown as RoadWearData;
}

describe("litter", () => {
  const places = (litter: Litter) => (litter.group.children as THREE.InstancedMesh[]).flatMap((mesh) =>
    Array.from({ length: mesh.count }, (_, index) => mesh.instanceMatrix.array[index * 16 + 12]));
  const laidAt = (camera: number, wear: RoadWearData[]) => {
    const litter = new Litter();
    litter.setRoads(wear);
    litter.update(new THREE.Vector3(camera, 0, 2));
    return places(litter);
  };

  it("lies along the roads near the camera, and is the same after coming back", () => {
    const wear = Array.from({ length: 12 }, (_, road) => strip(road * 40));
    const litter = new Litter();
    litter.setRoads(wear);
    litter.update(new THREE.Vector3(0, 0, 2));
    const first = places(litter);
    expect(first.length).toBeGreaterThan(0);
    expect(Math.max(...first)).toBeLessThan(70);
    litter.update(new THREE.Vector3(400, 0, 2));
    expect(Math.min(...places(litter))).toBeGreaterThan(330);
    expect(places(litter)).toEqual(laidAt(400, wear));
    litter.update(new THREE.Vector3(0, 0, 2));
    expect(places(litter)).toEqual(first);
  });

  it("follows the roads that come and go", () => {
    const litter = new Litter();
    const [near, other] = [strip(0), strip(20)];
    litter.setRoads([near]);
    litter.update(new THREE.Vector3(0, 0, 2));
    litter.setRoads([other]);
    litter.update(new THREE.Vector3(0, 0, 2));
    expect(places(litter)).toEqual(laidAt(0, [other]));
  });
});

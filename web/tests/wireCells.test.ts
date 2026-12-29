import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { makeSampledTubeGeometry } from "../src/render/sampledTube";
import { WireCells, type HeldWire } from "../src/render/wireCells";

function wire(x: number, points = 3, radiusM = 0.01): HeldWire {
  const samples = Float64Array.from({ length: points * 3 }, (_, index) => index % 3 === 0 ? x + index : 0);
  return { geometry: makeSampledTubeGeometry(samples, radiusM), color: new THREE.Color(0.1, 0.2, 0.3), opacity: 1, radiusM };
}

const meshes = (cells: WireCells): THREE.Mesh[] => [...cells.group.children] as THREE.Mesh[];
const corners = (cells: WireCells): number =>
  meshes(cells).reduce((sum, { geometry }) => sum + geometry.getIndex()!.count, 0);

describe("WireCells", () => {
  it("draws neighbours as one and keeps every corner on its own wire", () => {
    const cells = new WireCells();
    const held = [wire(1), wire(5, 4, 0.03), wire(9, 2)];
    held.forEach((one, index) => cells.put(String(index), one));
    cells.update();

    expect(meshes(cells)).toHaveLength(1);
    const { geometry } = meshes(cells)[0];
    const at = geometry.getAttribute("position");
    const radius = geometry.getAttribute("wireRadiusM");
    const drawn = [...geometry.getIndex()!.array].map((index) => [at.getX(index), at.getY(index), at.getZ(index)]);
    const wanted = held.flatMap((one) => {
      const own = one.geometry.getAttribute("position");
      return [...one.geometry.getIndex()!.array].map((index) => [own.getX(index), own.getY(index), own.getZ(index)]);
    });
    expect(drawn).toEqual(wanted);
    expect(radius.getX(0)).toBeCloseTo(0.01);
    expect(radius.getX(held[0].geometry.getAttribute("position").count)).toBeCloseTo(0.03);
  });

  it("draws again only the square an edit touched", () => {
    const cells = new WireCells();
    cells.put("near", wire(1));
    cells.put("far", wire(500));
    cells.update();
    const [near, far] = meshes(cells);

    cells.put("near", wire(2));
    cells.update();
    expect(meshes(cells)).toContain(far);
    expect(meshes(cells)).not.toContain(near);
  });

  it("follows a wire into another square and forgets one that is gone", () => {
    const cells = new WireCells();
    cells.put("a", wire(1));
    cells.put("b", wire(3));
    cells.update();
    const whole = corners(cells);

    cells.put("a", wire(500));
    cells.update();
    expect(meshes(cells)).toHaveLength(2);
    expect(corners(cells)).toBe(whole);

    cells.drop("a");
    cells.drop("never drawn");
    cells.update();
    expect(meshes(cells)).toHaveLength(1);
    cells.drop("b");
    cells.update();
    expect(meshes(cells)).toHaveLength(0);
  });
});

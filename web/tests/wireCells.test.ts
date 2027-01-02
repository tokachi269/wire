import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { makeSampledTubeGeometry } from "../src/render/sampledTube";
import { pointsWithin, WireCells, type HeldWire } from "../src/render/wireCells";

function wire(x: number, points = 3, radiusM = 0.01): HeldWire & { geometry: THREE.BufferGeometry } {
  const samples = Float64Array.from({ length: points * 3 }, (_, index) => index % 3 === 0 ? x + index : 0);
  return { at: [x, 0], line: () => samples, geometry: makeSampledTubeGeometry(samples, radiusM), color: new THREE.Color(0.1, 0.2, 0.3), opacity: 1, radiusM };
}

const meshes = (cells: WireCells): THREE.Mesh[] => [...cells.group.children] as THREE.Mesh[];
const shown = ({ index, drawRange: { start, count } }: THREE.BufferGeometry): number[] =>
  Array.from(index!.array.slice(start, start + count));
const corners = (cells: WireCells): number =>
  meshes(cells).reduce((sum, { geometry }) => sum + shown(geometry).length, 0);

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
    const drawn = shown(geometry).map((index) => [at.getX(index), at.getY(index), at.getZ(index)]);
    const wanted = held.flatMap((one) => {
      const own = one.geometry.getAttribute("position");
      return [...one.geometry.getIndex()!.array].map((index) => [own.getX(index), own.getY(index), own.getZ(index)]);
    });
    expect(drawn).toEqual(wanted);
    expect(radius.getX(0)).toBeCloseTo(0.01);
    expect(radius.getX(held[0].geometry.getAttribute("position").count)).toBeCloseTo(0.03);
  });

  it("keeps the colour and the way each face looks when it packs them", () => {
    const cells = new WireCells();
    const held = [wire(1), { ...wire(5), color: new THREE.Color(0x0a0b0c), opacity: 0.5 }];
    held.forEach((one, index) => cells.put(String(index), one));
    cells.update();

    const { geometry } = meshes(cells)[0];
    const paint = geometry.getAttribute("color");
    const normal = geometry.getAttribute("normal") as THREE.BufferAttribute;
    const drawn = new THREE.Vector3();
    const wanted = new THREE.Vector3();
    let first = 0;
    for (const { geometry: own, color, opacity } of held) {
      const from = own.getAttribute("normal") as THREE.BufferAttribute;
      for (let index = 0; index < from.count; index += 1) {
        drawn.fromBufferAttribute(normal, first + index);
        expect(drawn.distanceTo(wanted.fromBufferAttribute(from, index))).toBeLessThan(0.01);
        expect(paint.getX(first + index)).toBeCloseTo(color.r, 4);
        expect(paint.getZ(first + index)).toBeCloseTo(color.b, 4);
        expect(paint.getW(first + index)).toBeCloseTo(opacity, 4);
      }
      first += from.count;
    }
    expect(first).toBe(paint.count);
  });

  it("reaches every corner of a square with more of them than sixteen bits count", () => {
    const cells = new WireCells();
    cells.put("long", wire(1, 20000));
    cells.put("next", wire(2, 3000));
    cells.update();
    let last = 0;
    for (const index of meshes(cells)[0].geometry.getIndex()!.array as Iterable<number>) last = Math.max(last, index);
    expect(last).toBe(68999);
  });

  it("draws fewer points from afar, and all of them again close by", () => {
    const cells = new WireCells();
    // Sags 0.5 m over 30 m, with a cable wound round it 1 cm off.
    const samples = Float64Array.from({ length: 601 * 3 }, (_, at) => {
      const [along, axis] = [Math.floor(at / 3) / 600, at % 3];
      const turn = along * 200;
      return axis === 0 ? along * 30 : axis === 1 ? 0.01 * Math.cos(turn) : 8 - 2 * along * (1 - along) + 0.01 * Math.sin(turn);
    });
    cells.put("wound", { ...wire(0), line: () => samples });
    cells.update();
    const whole = corners(cells);
    const from = (awayM: number) => {
      cells.see(new THREE.Vector3(15, -awayM, 8));
      return corners(cells);
    };
    expect(from(20)).toBe(whole);
    const middle = from(80);
    const far = from(400);
    expect(middle).toBeLessThan(whole / 10);
    expect(far).toBeLessThan(middle);
    expect(far).toBeGreaterThan(2 * 18);
    expect(from(20)).toBe(whole);
    expect(meshes(cells)).toHaveLength(1);
  });

  it("holds few points for what is far, and all of them once the eye is near", () => {
    const cells = new WireCells();
    const eye = new THREE.Vector3(0, 0, 2);
    for (const [key, x] of [["near", 1], ["far", 1000]] as const) cells.put(key, wire(x, 200));
    const held = () => {
      for (let frame = 0; frame < 4; frame += 1) {
        cells.drawMore(eye);
        cells.see(eye);
      }
      return meshes(cells).sort((a, b) => a.geometry.boundingSphere!.center.x - b.geometry.boundingSphere!.center.x)
        .map(({ geometry }) => geometry.getAttribute("position").count);
    };
    cells.update(eye);
    const first = held();
    expect(first[1]).toBeLessThan(first[0] / 20);
    eye.x = 1000;
    expect(held()).toEqual([...first].reverse());
    // Going to and fro over the limit makes nothing anew.
    const now = meshes(cells);
    for (const x of [800, 820, 800]) {
      eye.x = x;
      held();
    }
    expect(meshes(cells).every((mesh) => now.includes(mesh))).toBe(true);
  });

  it("lets points go only once the eye is slow, and brings them at any speed", () => {
    const cells = new WireCells();
    const eye = new THREE.Vector3(0, 0, 2);
    cells.put("one", wire(1, 200));
    cells.update(eye);
    const held = () => meshes(cells)[0].geometry.getAttribute("position").count;
    const whole = held();
    const to = (x: number, stepM: number) => {
      while (eye.x !== x) {
        eye.x += Math.sign(x - eye.x) * Math.min(stepM, Math.abs(x - eye.x));
        cells.drawMore(eye);
        cells.see(eye);
      }
    };
    to(400, 5);
    expect(held()).toBe(whole);
    to(402, 0.02);
    expect(held()).toBeLessThan(whole / 10);
    to(0, 5);
    expect(held()).toBe(whole);
  });

  it("keeps the ends and stays within the distance it is given", () => {
    const line = Float64Array.from({ length: 101 * 3 }, (_, at) => at % 3 === 0 ? at / 3 : at % 3 === 2 ? Math.sin(at / 30) : 0);
    for (const offM of [0.01, 0.1, 5]) {
      const kept = pointsWithin(line, offM);
      expect([kept[0], kept.at(-1)]).toEqual([0, 100]);
      let part = 0;
      for (let at = 0; at <= 100; at += 1) {
        if (at > kept[part + 1]) part += 1;
        const [a, b] = [kept[part], kept[part + 1]];
        const straight = line[a * 3 + 2] + (line[b * 3 + 2] - line[a * 3 + 2]) * (at - a) / (b - a);
        expect(Math.abs(line[at * 3 + 2] - straight)).toBeLessThan(offM * 1.5);
      }
    }
    expect(pointsWithin(line, 5)).toEqual([0, 100]);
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

  it("draws new squares far away over the next frames, nearest first, and changed ones at once", () => {
    const cells = new WireCells();
    const eye = new THREE.Vector3();
    const made: string[] = [];
    for (const [key, x] of [["farthest", 900], ["near", 1], ["far", 500]] as const) {
      const whole = wire(x);
      cells.put(key, { ...whole, line: () => { made.push(key); return whole.line(); } });
    }
    cells.update(eye);
    expect(made).toEqual(["near"]);
    for (let frame = 0; frame < 3; frame += 1) cells.drawMore(eye);
    expect(made).toEqual(["near", "far", "farthest"]);
    expect(meshes(cells)).toHaveLength(3);

    cells.put("far", wire(501));
    const before = meshes(cells);
    cells.update(eye);
    expect(meshes(cells).filter((mesh) => !before.includes(mesh))).toHaveLength(1);
    expect(meshes(cells)).toHaveLength(3);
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

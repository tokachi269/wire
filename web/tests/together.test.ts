import * as THREE from "three";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { Together, type Drawings } from "../src/render/together";
import { placed, type Drawn } from "./drawnTogether";

describe("meshes drawn together", () => {
  const stone = new THREE.MeshStandardMaterial();
  const wood = new THREE.MeshStandardMaterial();
  let sources: THREE.Group;
  let together: Together;
  beforeEach(() => {
    sources = new THREE.Group();
    together = new Together(sources);
  });

  const box = (size: number, material = stone) => new THREE.Mesh(new THREE.BoxGeometry(size, size, size), material);
  const many = (size: number, places: number[], room = places.length) => {
    const mesh = new THREE.InstancedMesh(new THREE.BoxGeometry(size, size, size), stone, room);
    places.forEach((x, index) => mesh.setMatrixAt(index, new THREE.Matrix4().makeTranslation(x, 0, 0)));
    mesh.count = places.length;
    return mesh;
  };
  const batches = () => together.group.children as Drawn[];
  const along = (batch: Drawn) => placed(batch).map(({ min, max }) => [min.x, max.x].map((x) => Math.round(x * 100) / 100));

  it("take one call for each material, and stay where they are", () => {
    const moved = box(2);
    moved.position.x = 10;
    sources.add(moved, many(4, [20, 30], 8), box(6, wood));
    expect(together.update()).toBe(true);
    expect(batches().map(({ material }) => material)).toEqual([stone, wood]);
    expect(along(batches()[0])).toEqual([[9, 11], [18, 22], [28, 32]]);
    expect(along(batches()[1])).toEqual([[-3, 3]]);
    expect(together.update()).toBe(false);
  });

  it("follow what is added, changed and taken away", () => {
    const first = many(2, [0, 10], 4);
    const second = box(4);
    sources.add(first, second);
    together.update();
    first.setMatrixAt(1, new THREE.Matrix4().makeTranslation(50, 0, 0));
    first.instanceMatrix.needsUpdate = true;
    expect(together.update()).toBe(true);
    expect(along(batches()[0])).toEqual([[-1, 1], [49, 51], [-2, 2]]);
    for (const size of [6, 8, 10]) sources.add(box(size));
    sources.remove(second);
    together.update();
    const everywhere = () => batches().flatMap(along).sort(([a], [b]) => b - a);
    expect(everywhere()).toEqual([[49, 51], [-1, 1], [-3, 3], [-4, 4], [-5, 5]]);
    const grown = first.geometry.getAttribute("position");
    for (let at = 0; at < grown.count; at += 1) grown.setX(at, grown.getX(at) * 2);
    grown.needsUpdate = true;
    together.update();
    expect(everywhere()[1]).toEqual([-2, 2]);
    sources.clear();
    together.update();
    expect(batches()).toEqual([]);
  });

  it("send nothing again for what comes back into view", () => {
    const meshes = Array.from({ length: 8 }, (_, size) => box(size + 1));
    sources.add(...meshes);
    together.update();
    const taken = vi.spyOn(THREE.BufferAttribute.prototype, "addUpdateRange");
    for (const gone of meshes) {
      gone.visible = false;
      together.update();
      expect(batches().flatMap(along)).toHaveLength(7);
      gone.visible = true;
      together.update();
      expect(batches().flatMap(along)).toHaveLength(8);
    }
    expect(taken).not.toHaveBeenCalled();
    taken.mockRestore();
  });

  it.each([true, false])("keep no room for a shape that is thrown away (numbered: %s)", (numbered) => {
    Together.numbered = numbered;
    sources.add(box(1), box(2));
    together.update();
    const room = () => batches().reduce((sum, { geometry }) => sum + geometry.getAttribute("position").count, 0);
    const first = room();
    for (let turn = 0; turn < 20; turn += 1) {
      const old = sources.children[0] as THREE.Mesh;
      sources.remove(old);
      old.geometry.dispose();
      together.update();
      sources.add(box(turn + 3));
      together.update();
    }
    Together.numbered = true;
    expect(room()).toBe(first);
    expect(batches().flatMap(along)).toHaveLength(2);
  });

  it("need hardly more room for what comes in the place of something else", () => {
    sources.add(box(1), box(2), box(3));
    together.update();
    const room = () => batches().reduce((sum, { geometry }) => sum + geometry.getAttribute("position").count, 0);
    const first = room();
    for (let turn = 0; turn < 200; turn += 1) {
      sources.remove(sources.children[turn % 3]);
      sources.add(box(turn + 1));
      together.update();
    }
    expect(room()).toBeLessThan(6 * first);
    expect(batches().flatMap(along)).toHaveLength(3);
  });

  it("send nothing again for what comes later, in a few calls only", () => {
    const sent = new Set<THREE.BufferGeometry>();
    for (let count = 1; count <= 300; count += 1) {
      const before = new Map(batches().map(({ geometry }) => [geometry, geometry.getAttribute("position").array]));
      sources.add(box(count));
      together.update();
      for (const { geometry } of batches()) {
        sent.add(geometry);
        if (before.has(geometry)) expect(geometry.getAttribute("position").array).toBe(before.get(geometry));
      }
    }
    expect(batches().flatMap(along)).toHaveLength(300);
    expect(sent.size).toBe(batches().length);
    expect(batches().length).toBeLessThan(12);
  });

  it("cast other shadows than what is seen", () => {
    const mesh = many(2, [0, 10, 20]);
    mesh.userData.drawings = {
      seen: { from: 0, parts: [[6, 30, 1]] }, shaded: { from: 1, parts: [[0, 6, 2], [6, 6, 1]] }
    } satisfies Drawings;
    sources.add(mesh);
    together.update();
    const [batch] = batches();
    const now = () => Array.from({ length: batch._multiDrawCount }, (_, draw) =>
      [batch._multiDrawStarts[draw] / 4, batch._multiDrawCounts[draw], batch._multiDrawInstances[draw], (batch._indirectTexture.image.data as unknown as Uint32Array)[draw]]);
    expect(now()).toEqual([[6, 30, 1, 0]]);
    batch.onBeforeShadow(...([] as unknown as Parameters<THREE.Object3D["onBeforeShadow"]>));
    expect(now()).toEqual([[0, 6, 2, 1], [6, 6, 1, 1]]);
    batch.onAfterShadow(...([] as unknown as Parameters<THREE.Object3D["onAfterShadow"]>));
    expect(now()).toEqual([[6, 30, 1, 0]]);
  });

  // Three.js works a material out anew at every draw where these are not what it looks for.
  it("leave their material as it is from draw to draw", () => {
    sources.add(box(2), many(2, [5]));
    together.update();
    expect(batches()[0]).toMatchObject({ isBatchedMesh: true, colorTexture: null });
    expect(batches()[0].customDepthMaterial).toBeDefined();
  });

  it("leave out what is hidden or has no copy", () => {
    const hidden = box(2);
    hidden.visible = false;
    sources.add(hidden, many(2, [], 4));
    together.update();
    expect(batches()).toEqual([]);
  });

  describe("where a draw has no number", () => {
    beforeEach(() => { Together.numbered = false; });
    afterEach(() => { Together.numbered = true; });
    const draws = (batch: Drawn) => [...batch._multiDrawStarts].map((start, draw) => [start / 4, batch._multiDrawCounts[draw], batch._multiDrawInstances[draw]]);

    it("share a call with what lies beside them, each where its own number says", () => {
      const moved = box(2);
      moved.position.x = 10;
      const twin = new THREE.Mesh(moved.geometry, stone);
      twin.position.x = 60;
      sources.add(moved, box(4), many(2, [20, 30]), twin);
      expect(together.update()).toBe(true);
      expect(together.update()).toBe(false);
      const [batch] = batches();
      expect(draws(batch)).toEqual([[0, 72, 1], [72, 36, 2], [108, 36, 1]]);
      expect(along(batch)).toEqual([[-2, 2], [9, 11], [19, 21], [29, 31], [59, 61]]);
    });

    it("keep their numbers apart while others come and go", () => {
      sources.add(box(2), box(4), box(6));
      together.update();
      for (let turn = 0; turn < 50; turn += 1) {
        sources.remove(sources.children[turn % 3]);
        const next = box(2);
        next.position.x = 10 * (turn + 1);
        sources.add(next);
        together.update();
      }
      expect(batches().flatMap(along).sort(([a], [b]) => a - b)).toEqual(sources.children.map(({ position: { x } }) => [x - 1, x + 1]).sort(([a], [b]) => a - b));
    });

    it("cast other shadows than what is seen", () => {
      const mesh = many(2, [0, 10, 20]);
      mesh.userData.drawings = {
        seen: { from: 0, parts: [[6, 30, 1]] }, shaded: { from: 1, parts: [[0, 6, 2], [6, 6, 1]] }
      } satisfies Drawings;
      sources.add(mesh, box(4));
      together.update();
      const [batch] = batches();
      expect(draws(batch)).toEqual([[6, 66, 1]]);
      batch.onBeforeShadow(...([] as unknown as Parameters<THREE.Object3D["onBeforeShadow"]>));
      expect(draws(batch)).toEqual([[0, 6, 2], [6, 6, 1], [36, 36, 1]]);
      expect(along(batch)).toEqual([[-2, 2], [9, 9], [11, 11], [21, 21]]);
    });
  });
});

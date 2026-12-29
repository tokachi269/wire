import { readFile } from "node:fs/promises";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { describe, expect, it } from "vitest";
import { buildSigns, placeSigns, readRoadSigns } from "../src/render/roadSigns";
import type { SignData } from "../src/roadside";

const sign = (change: Partial<SignData> = {}): SignData => ({
  at: [10, 20, 1], toward: [0, 1], outward: [-1, 0], poleRadiusM: 0, seed: 3, ...change
});
const boardOf = (places: ReturnType<typeof placeSigns>) =>
  (places.get("stop_board") ?? places.get("stop_board_old")!)[0].place;
const point = (place: THREE.Matrix4, x: number, y: number, z: number) =>
  new THREE.Vector3(x, y, z).applyMatrix4(place);

describe("stop sign models", () => {
  it("turn the board to the traffic", () => {
    const board = boardOf(placeSigns([sign()]));
    expect(point(board, 1, 0, 0).sub(point(board, 0, 0, 0)).distanceTo(new THREE.Vector3(0, 1, 0))).toBeLessThan(0.12);
  });

  it("lean each by its own, some plainly, and never into the plot", () => {
    const tops = Array.from({ length: 400 }, (_, seed) => sign({ seed })).map((item) => {
      const places = placeSigns([item]);
      const post = point(places.get("sign_post")![0].place, 0, 0, 2.6);
      expect(point(boardOf(places), 0, 0, 2.3).distanceTo(point(places.get("sign_post")![0].place, 0, 0, 2.3))).toBeLessThan(1e-6);
      return post.sub(new THREE.Vector3(10, 20, 3.6));
    });
    // The plot lies towards -x.
    for (const top of tops) expect(top.x).toBeGreaterThan(-1e-6);
    const off = tops.map((top) => Math.hypot(top.x, top.y)).sort((a, b) => a - b);
    expect(off[200]).toBeLessThan(0.06);
    expect(off[380]).toBeGreaterThan(0.1);
    expect(off[399]).toBeLessThan(0.18);
  });

  it("clear the pole they hang on, held by two bands", () => {
    const places = placeSigns([sign({ poleRadiusM: 0.17 })]);
    expect(places.has("sign_post")).toBe(false);
    expect(places.get("sign_band")).toHaveLength(2);
    expect(point(boardOf(places), 0.03025, 0, 0).distanceTo(new THREE.Vector3(10, 20, 1))).toBeCloseTo(0.17);
  });

  it("are older, paler and without STOP where little is renewed", () => {
    const many = Array.from({ length: 400 }, (_, seed) => sign({ seed }));
    const of = (upkeep: number, now = 2025) => {
      const places = placeSigns(many, { developed: 1978, now, upkeep, green: 0.5 });
      const old = places.get("stop_board_old") ?? [];
      const boards = [...old, ...(places.get("stop_board") ?? [])];
      return { old: old.length, faded: boards.reduce((sum, { faded }) => sum + faded, 0) / boards.length };
    };
    expect(of(0).old).toBeGreaterThan(of(1).old);
    expect(of(0).faded).toBeGreaterThan(of(1).faded);
    expect(of(0.5).old).toBeGreaterThan(100);
    expect(of(0.5).old).toBeLessThan(300);
    expect(of(0.5, 2010).old).toBe(400);
  });

  it("have every model that is placed, standing upright", async () => {
    const bytes = await readFile(new URL("../src/assets/road/road_signs.glb", import.meta.url));
    const json = JSON.parse(bytes.subarray(20, 20 + bytes.readUInt32LE(12)).toString());
    // Images need a browser.
    for (const material of json.materials) delete material.pbrMetallicRoughness.baseColorTexture;
    delete json.images;
    delete json.textures;
    const text = Buffer.from(JSON.stringify(json).padEnd(Math.ceil(JSON.stringify(json).length / 4) * 4));
    const head = Buffer.alloc(20);
    bytes.copy(head, 0, 0, 20);
    head.writeUInt32LE(text.length, 12);
    const rest = bytes.subarray(20 + bytes.readUInt32LE(12));
    head.writeUInt32LE(20 + text.length + rest.length, 8);
    const whole = Buffer.concat([head, text, rest]);
    const gltf = await new GLTFLoader().parseAsync(
      whole.buffer.slice(whole.byteOffset, whole.byteOffset + whole.byteLength) as ArrayBuffer, "");
    const models = readRoadSigns(gltf.scene);
    const many = Array.from({ length: 40 }, (_, seed) =>
      sign({ seed, poleRadiusM: seed % 4 === 0 ? 0.17 : 0 }));
    for (const model of placeSigns(many).keys()) expect(models.has(model), model).toBe(true);
    expect(buildSigns(many, models).length).toBeGreaterThan(5);
    const box = new THREE.Box3().setFromBufferAttribute(
      models.get("sign_post")![0].geometry.getAttribute("position") as THREE.BufferAttribute);
    expect([box.min.z, box.max.z].map((value) => Number(value.toFixed(2)) + 0)).toEqual([0, 2.6]);
  });
});

import { readFile } from "node:fs/promises";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { describe, expect, it } from "vitest";
import { buildSigns, placeSigns, readRoadSigns } from "../src/render/roadSigns";
import { SIGN_USES, type SignData } from "../src/roadside";

const sign = (change: Partial<SignData> = {}): SignData => ({
  at: [10, 20, 1], use: "stop", toward: [0, 1], outward: [-1, 0], poleRadiusM: 0, onPlot: false, seed: 3, glasses: [], ...change
});
const seeds = (count: number, change: Partial<SignData> = {}) => Array.from({ length: count }, (_, seed) => sign({ seed, ...change }));
const FACES = /^(stop_board|speed_30|no_parking|no_entry|one_way|school|both_ways|care|crossing)/;
const facesOf = (places: ReturnType<typeof placeSigns>) => [...places].filter(([name]) => FACES.test(name)).flatMap(([name, all]) => all.map((one) => ({ name, ...one })));
const stopOf = (places: ReturnType<typeof placeSigns>) => facesOf(places).find(({ name }) => name.startsWith("stop_board"))!.place;
const point = (place: THREE.Matrix4, x: number, y: number, z: number) =>
  new THREE.Vector3(x, y, z).applyMatrix4(place);

describe("road sign models", () => {
  it("turn the board to the traffic", () => {
    const board = stopOf(placeSigns([sign()]));
    expect(point(board, 1, 0, 0).sub(point(board, 0, 0, 0)).distanceTo(new THREE.Vector3(0, 1, 0))).toBeLessThan(0.12);
  });

  it("lean each by its own, some plainly, and never into the plot", () => {
    const straight = seeds(400).flatMap((item) => {
      const posts = placeSigns([item]).get("sign_post") ?? [];
      return posts.length === 1 ? [point(posts[0].place, 0, 0, 2.6)] : [];
    });
    expect(straight.length).toBeGreaterThan(280);
    // The plot lies towards -x.
    for (const top of straight) expect(top.x).toBeGreaterThan(10 - 1e-6);
    const off = straight.map((top) => Math.hypot(top.x - 10, top.y - 20)).sort((a, b) => a - b);
    expect(off[Math.floor(off.length / 2)]).toBeLessThan(0.06);
    expect(off.at(-1)).toBeGreaterThan(0.1);
    expect(off.at(-1)).toBeLessThan(0.2);
  });

  it("stand on posts bent aside or folded at the foot now and then, with the boards still on them", () => {
    let aside = 0;
    let folded = 0;
    for (const item of seeds(400)) {
      const places = placeSigns([item]);
      const board = point(stopOf(places), 0, 0, 0);
      if (places.has("sign_post_offset")) {
        aside += 1;
        expect(board.x).toBeLessThan(10 - 0.04);
      } else if (places.get("sign_post")!.length === 2) {
        folded += 1;
        expect(Math.hypot(board.x - 10, board.y - 20)).toBeGreaterThan(0.12);
      }
    }
    expect(aside).toBeGreaterThan(30);
    expect(aside).toBeLessThan(110);
    expect(folded).toBeGreaterThan(4);
    expect(folded).toBeLessThan(40);
  });

  it("show the concrete some posts were set in, behind the kerb only", () => {
    const poured = seeds(200, { onPlot: true }).flatMap((item) => placeSigns([item]).get("footing") ?? []);
    expect(poured.length).toBeGreaterThan(80);
    expect(poured.length).toBeLessThan(140);
    // The plot lies towards -x, and the post has to come out of the block.
    for (const { place } of poured) {
      const x = [-0.18, 0.18].map((half) => point(place, half, 0, 0).x - 10);
      expect(Math.max(...x)).toBeLessThan(0.07);
      expect(Math.max(...x)).toBeGreaterThan(0.03);
      expect(Math.min(...x)).toBeLessThan(-0.2);
    }
    expect(placeSigns(seeds(100)).has("footing")).toBe(false);
    expect(placeSigns(seeds(100, { onPlot: true, poleRadiusM: 0.17 })).has("footing")).toBe(false);
  });

  it("hang clear of the pole that carries them", () => {
    for (const item of seeds(60, { poleRadiusM: 0.17 })) {
      const places = placeSigns([item]);
      expect([...places.keys()].filter((name) => name.includes("post"))).toEqual([]);
      expect(places.get("sign_band")!.length).toBeGreaterThanOrEqual(2);
      expect(point(stopOf(places), 0.03025, 0, 0).y).toBeGreaterThan(20.17);
    }
  });

  it("put the boards that share a post one above another, none low enough to hit", () => {
    const high = { stop: 0.352, speed: 0.3, no: 0.3, one: 0.175, school: 0.318, both: 0.065 };
    const height = (name: string) => high[name.split("_")[0] as keyof typeof high];
    for (const seed of Array.from({ length: 120 }, (_, index) => index)) {
      const shared = [sign({ seed, poleRadiusM: 0.17 }), sign({ seed: seed + 500, use: "street", toward: [0, -1], poleRadiusM: 0.17 })];
      const boards = facesOf(placeSigns(shared))
        .map(({ name, place }) => ({ middle: point(place, 0, 0, 0).z - 1, half: height(name) })).sort((a, b) => a.middle - b.middle);
      expect(boards[0].middle - boards[0].half).toBeGreaterThan(1.79);
      boards.slice(1).forEach((board, index) =>
        expect(board.middle - board.half).toBeGreaterThan(boards[index].middle + boards[index].half - 1e-6));
    }
  });

  it("tell each use with its own boards", () => {
    const named = (use: SignData["use"]) =>
      new Set(facesOf(placeSigns(seeds(300, { use }))).map(({ name }) => name.replace(/_(bent|old)/g, "")));
    expect(named("stop")).toEqual(new Set(["stop_board", "no_parking"]));
    expect(named("street")).toEqual(new Set(["no_parking", "speed_30", "school"]));
    expect(named("main_road")).toEqual(new Set(["no_parking", "both_ways", "school"]));
    expect(named("no_entry_left")).toEqual(new Set(["no_entry"]));
    // The arrow points along the way out, to the right of who looks across the road.
    const arrow = facesOf(placeSigns([sign({ use: "one_way", toward: [0, -1], outward: [-1, 0] })]))[0];
    expect(arrow.name).toBe("one_way_right");
    expect(point(arrow.place, 0, 1, 0).sub(point(arrow.place, 0, 0, 0)).y).toBeGreaterThan(0.8);
  });

  it("turn each glass the way it has to face", () => {
    const wayOf = (place: THREE.Matrix4) => point(place, 1, 0, 0).sub(point(place, 0, 0, 0)).setZ(0).normalize();
    for (const angles of [[0.9], [0.9, 2.4]]) {
      for (const item of seeds(100, { use: "mirror_ahead", glasses: angles })) {
        const heads = placeSigns([item]).get("mirror")!;
        expect(heads).toHaveLength(angles.length);
        for (const { place } of heads) expect(point(place, 0, 0, -0.42).z - 1).toBeGreaterThan(1.85);
        for (const angle of angles) {
          const wanted = new THREE.Vector3(Math.cos(angle), Math.sin(angle), 0);
          expect(Math.min(...heads.map(({ place }) => wayOf(place).angleTo(wanted)))).toBeLessThan(0.1);
        }
        if (heads.length < 2) continue;
        expect(point(heads[0].place, 0, 0, 0).distanceTo(point(heads[1].place, 0, 0, 0))).toBeGreaterThan(2 * 0.422 * heads[0].place.getMaxScaleOnAxis());
      }
    }
  });

  it("are older, paler and without STOP where little is renewed", () => {
    const of = (upkeep: number, now = 2025) => {
      const boards = facesOf(placeSigns(seeds(400), { developed: 1978, now, upkeep, green: 0.5 })).filter(({ name }) => name.startsWith("stop"));
      return { old: boards.filter(({ name }) => name.includes("old")).length, faded: boards.reduce((sum, { faded }) => sum + faded, 0) / boards.length };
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
    const many = SIGN_USES.flatMap((use) => seeds(150).map((item) => ({ ...item, at: [item.seed * 5, 20, 1] as [number, number, number], use, onPlot: item.seed % 2 === 0, poleRadiusM: item.seed % 4 === 0 ? 0.17 : 0 })));
    for (const model of placeSigns(many).keys()) expect(models.has(model), model).toBe(true);
    expect(buildSigns(many, models).length).toBeGreaterThan(5);
    const box = new THREE.Box3().setFromBufferAttribute(
      models.get("sign_post")![0].geometry.getAttribute("position") as THREE.BufferAttribute);
    expect([box.min.z, box.max.z].map((value) => Number(value.toFixed(2)) + 0)).toEqual([0, 2.6]);
  });
});

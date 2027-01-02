import * as THREE from "three";
import { readFile } from "node:fs/promises";
import path from "node:path";
import { get } from "svelte/store";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import type { HouseLot } from "../src/houses";
import { readHouseFile } from "../src/render/houseMesh";
import { OwnPoles } from "../src/render/ownPoles";
import { ServiceLines } from "../src/render/serviceLines";
import { placed, type Drawn } from "./drawnTogether";
import { THIN_LAYER } from "../src/render/thinWire";
import { SERVICE_RULES } from "../src/service_lines";
import { ViewerStore } from "../src/store/viewer";

/** Two storeys, ten metres square, with its door to the south. */
function house(key: string, x: number, y: number, groundM = 0): HouseLot {
  const square = (half: number): Array<[number, number]> =>
    [[x - half, y - half], [x + half, y - half], [x + half, y + half], [x - half, y + half]];
  return {
    key, mesh: `${key} mesh`, ring: square(6), groundM,
    service: {
      entries: [{ point: [x, y - 5.08, 5.65], heading: -Math.PI / 2, arc: Math.PI, run: [[x, y - 5.08, 5.65], [x + 2, y - 5.03, 5.65]] }],
      walls: square(5), top: 8.65
    }
  };
}

const thin = new THREE.Layers();
thin.set(THIN_LAYER);

describe("lines from the poles to the houses", () => {
  let bridge: WireBridge;
  let store: ViewerStore;
  let actions: ViewerActions;

  beforeEach(async () => {
    vi.useFakeTimers();
    bridge = await WireBridge.create({ wasmBinary: await readFile(path.resolve("src/wasm-generated/wire_web_core.wasm")) });
    store = new ViewerStore();
    actions = new ViewerActions(bridge, store);
    actions.initialize();
    store.update((current) => ({ ...current, activeTool: "wire" }));
  });
  afterEach(() => {
    actions.dispose();
    bridge.dispose();
    vi.useRealTimers();
  });

  const now = () => get(store.value);
  const settle = () => vi.advanceTimersByTime(1);
  const lay = (...line: Array<[number, number]>) => {
    for (const [x, y] of line) actions.addViewportPoint([x, y, 0]);
    actions.cancelDrawSession();
    settle();
  };
  const stand = (...lots: HouseLot[]) => {
    store.update((current) => ({ ...current, houses: { ...current.houses, built: true, lots } }));
    settle();
  };
  const kinds = (key: string) => now().services.lines.filter((line) => line.key === key).map(({ kind }) => kind);

  it("come with whichever of poles and houses is there last", () => {
    stand(house("a/0", 15, 14));
    expect(now().services).toMatchObject({ lines: [], parts: [], without: ["a/0"] });
    lay([0, 0], [30, 0]);
    expect(now().services.without).toEqual([]);
    expect(kinds("a/0")).toEqual(expect.arrayContaining(["power", "lead", "communication", "communication_lead", "conduit"]));
    stand();
    expect(now().services).toEqual({ lines: [], parts: [], poles: [], without: [] });
    stand(house("a/1", 15, 14));
    expect(kinds("a/1")).toContain("power");
  });

  it("go and come back with the wires, and are no edit of their own", () => {
    stand(house("a/0", 15, 14));
    lay([0, 0], [30, 0]);
    const drawn = now().services.lines;
    expect(drawn.length).toBeGreaterThan(0);
    actions.undoActiveTool();
    settle();
    expect(now().poles).toHaveLength(0);
    expect(now().services).toMatchObject({ lines: [], without: ["a/0"] });
    actions.redoWireEdit();
    settle();
    expect(now().services.lines).toEqual(drawn);
  });

  it("stand on the height of the lot", () => {
    lay([0, 0], [30, 0]);
    stand(house("a/0", 15, 14, 1));
    const power = now().services.lines.find(({ kind }) => kind === "power")!;
    expect(power.points[power.points.length - 1]).toBeCloseTo(6.65, 6);
    expect(now().services.lines.find(({ kind }) => kind === "conduit")!.points[2]).toBeCloseTo(6.65, 6);
  });

  it("are the same ones where nothing moved", () => {
    lay([0, 0], [30, 0]);
    stand(house("a/0", 15, 14));
    const before = now().services.lines;
    stand(house("a/0", 15, 14), house("a/1", 29, 14));
    expect(now().services.lines.filter(({ key }) => key === "a/0").every((line) => before.includes(line))).toBe(true);
    expect(kinds("a/1")).toContain("power");
  });

  it("are drawn as they are, and taken away again", () => {
    lay([0, 0], [30, 0]);
    stand(house("a/0", 15, 14));
    const box = new THREE.BoxGeometry(0.1, 0.1, 0.1);
    box.setAttribute("color", new THREE.BufferAttribute(new Float32Array(box.getAttribute("position").count * 3), 3));
    const drawing = new ServiceLines(new Map([["line_hook", [box]]]));
    const meshes = () => {
      let count = 0;
      drawing.group.traverse((item) => { count += Number("isMesh" in item); });
      return count;
    };
    const parts = () => {
      let held: THREE.Mesh | undefined;
      drawing.group.traverse((item) => { if (item instanceof THREE.Mesh && item.castShadow && !item.layers.test(thin)) held = item; });
      return held;
    };
    drawing.sync(now().services);
    drawing.update(new THREE.Vector3(15, 5, 2));
    expect(meshes()).toBeGreaterThan(2);
    const hook = now().services.parts.filter(({ kind }) => kind === "line_hook").at(-1)!;
    const at = new THREE.Vector3(...hook.pose);
    expect(placed(parts() as Drawn).some((bounds) => bounds.distanceToPoint(at) < 1e-5)).toBe(true);
    drawing.update(new THREE.Vector3(500, 5, 2));
    expect(parts()).toBeUndefined();
    drawing.update(new THREE.Vector3(15, 5, 2));
    expect(parts()).toBeDefined();
    const whole = meshes();
    drawing.standWith(new Set());
    drawing.update(new THREE.Vector3(15, 5, 2));
    expect([meshes(), parts()]).toEqual([0, undefined]);
    drawing.sync({ ...now().services });
    expect(meshes()).toBe(0);
    drawing.standWith(new Set(["a/0"]));
    drawing.update(new THREE.Vector3(15, 5, 2));
    expect(meshes()).toBe(whole);
    drawing.sync({ lines: [], parts: [] });
    expect(meshes()).toBe(0);
    drawing.dispose();
  });

  /** Too low for a line over the road, with places for a small pole beside its door. */
  const low = (key: string, x: number): HouseLot => {
    const lot = house(key, x, 14, 1);
    const service = lot.service!;
    service.entries.forEach((entry) => { entry.point[2] = 2.8; });
    return { ...lot, service: { ...service, top: 5.8, stands: {
      mesh: "small", high: 5.55, radius: 0.06, mouth: [0.1, 5.35], at: [[x - 5, 8.4, 0], [x + 5, 8.4, Math.PI / 2]]
    } } };
  };

  it("come to a small pole on the lot where they reach no wall", () => {
    lay([0, 0], [30, 0]);
    stand(low("a/0", 10), house("a/1", 24, 14, 1));
    const { poles, lines, without } = now().services;
    expect(without).toEqual([]);
    expect(poles).toHaveLength(1);
    expect(poles[0]).toMatchObject({ key: "a/0", mesh: "small" });
    const [x, y, z] = poles[0].at;
    expect([[5, 8.4, 1], [15, 8.4, 1]]).toContainEqual([x, y, z]);
    const power = lines.find(({ key, kind }) => key === "a/0" && kind === "power")!.points;
    expect(Math.hypot(power.at(-3)! - x, power.at(-2)! - y)).toBeCloseTo(0.11, 6);
    expect(power.at(-1)).toBeCloseTo(6.55, 6);
    actions.undoActiveTool();
    settle();
    expect(now().services).toMatchObject({ poles: [], without: ["a/0", "a/1"] });
  });

  it("have their small poles drawn where they stand", async () => {
    vi.useRealTimers();
    // One face of three corners, on the way to x.
    const head = JSON.stringify({ origin: [0, 0], scale: 0.001, kinds: ["metal"], groups: { big: [3, 3] } }).padEnd(120);
    const data = new ArrayBuffer(4 + head.length + 3 * 24 + 12);
    new DataView(data).setUint32(0, head.length, true);
    new Uint8Array(data, 4).set(new TextEncoder().encode(head));
    new Int16Array(data, 4 + head.length, 12).set([1000, 0, 0, 0, 1000, 0, 5000, 0, 2000, 0, 0, 0]);
    new Uint32Array(data, 4 + head.length + 3 * 24, 3).set([0, 1, 2]);
    expect(readHouseFile(data, 0).groups.big.positions[0]).toBeCloseTo(1, 6);
    const drawing = new OwnPoles(new THREE.MeshStandardMaterial(), () => Promise.resolve(data));
    const pole = { key: "a/0", mesh: "small", at: [10, 20, 3] as [number, number, number], turn: Math.PI / 2 };
    drawing.sync([pole, { ...pole, key: "b/0", at: [50, 20, 3] }]);
    await vi.waitFor(() => expect(drawing.group.children).toHaveLength(2));
    const box = new THREE.Box3().setFromObject(drawing.group.children[0]);
    expect(box.min.toArray().map((value) => Math.round(value * 10))).toEqual([100, 210, 30]);
    const [, kept] = drawing.group.children;
    drawing.sync([{ ...pole, key: "b/0", at: [50, 20, 3] }]);
    expect(drawing.group.children).toEqual([kept]);
    drawing.standWith(new Set());
    expect(drawing.group.children).toEqual([]);
    drawing.standWith(new Set(["b/0"]));
    expect(drawing.group.children).toHaveLength(1);
    const again = drawing.group.children[0];
    drawing.drawAgain();
    expect(drawing.group.children).toHaveLength(1);
    expect(drawing.group.children[0]).not.toBe(again);
    expect(drawing.group.children[0]).not.toBe(kept);
    drawing.sync([]);
    expect(drawing.group.children).toEqual([]);
    drawing.dispose();
  });

  it("refuse numbers that end too early", () => {
    expect(() => bridge.serviceLines([0, -1, 0, 1, 5], SERVICE_RULES)).toThrow();
  });
});

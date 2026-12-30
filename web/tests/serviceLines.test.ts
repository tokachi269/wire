import * as THREE from "three";
import { readFile } from "node:fs/promises";
import path from "node:path";
import { get } from "svelte/store";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import type { HouseLot } from "../src/houses";
import { ServiceLines } from "../src/render/serviceLines";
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
    expect(now().services).toEqual({ lines: [], parts: [], without: [] });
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
    const box3 = new THREE.Box3().setFromObject(parts()!);
    expect(box3.distanceToPoint(new THREE.Vector3(...hook.pose))).toBeLessThan(1e-5);
    drawing.update(new THREE.Vector3(500, 5, 2));
    expect(parts()).toBeUndefined();
    drawing.update(new THREE.Vector3(15, 5, 2));
    expect(parts()).toBeDefined();
    drawing.sync({ lines: [], parts: [] });
    expect(meshes()).toBe(0);
    drawing.dispose();
  });

  it("refuse numbers that end too early", () => {
    expect(() => bridge.serviceLines([0, -1, 0, 1, 5], SERVICE_RULES)).toThrow();
  });
});

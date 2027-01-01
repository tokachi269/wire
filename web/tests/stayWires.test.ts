import * as THREE from "three";
import { readFile } from "node:fs/promises";
import path from "node:path";
import { get } from "svelte/store";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ViewerActions } from "../src/actions/viewer";
import { WireBridge } from "../src/bridge/wire";
import { roadAreas, type HouseLot } from "../src/houses";
import { readStayBead, StayWires } from "../src/render/stayWires";
import { stayObstacles, type StayWire } from "../src/stay_wires";
import { ViewerStore } from "../src/store/viewer";
import { placed, type Drawn } from "./drawnTogether";

const square = (x: number, y: number, half: number): Array<[number, number]> =>
  [[x - half, y - half], [x + half, y - half], [x + half, y + half], [x - half, y + half]];
const house = (key: string, x: number, y: number, half: number): HouseLot => ({
  key, mesh: `${key} mesh`, ring: square(x, y, half + 1), groundM: 0,
  service: { entries: [], walls: square(x, y, half), top: 8.65 }
});

describe("stays of the poles", () => {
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

  const stays = () => get(store.value).stays;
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

  it("hold the ends of a line against its pull, with or without houses", () => {
    lay([0, 0], [30, 0], [60, 0]);
    expect(stays()).toHaveLength(2);
    for (const { top, foot } of stays()) {
      expect(Math.sign(foot[0] - top[0])).toBe(top[0] < 30 ? -1 : 1);
      expect(top[2]).toBeGreaterThan(6);
      expect(foot[2]).toBeCloseTo(0, 6);
    }
  });

  it("go and come back with the wires, and are no edit of their own", () => {
    lay([0, 0], [30, 0]);
    const before = stays();
    actions.undoActiveTool();
    settle();
    expect(stays()).toEqual([]);
    actions.redoWireEdit();
    settle();
    expect(stays()).toEqual(before);
    const { sceneRevision } = get(store.value);
    stand(house("a/0", 30, 60, 5));
    expect(get(store.value).sceneRevision).toBe(sceneRevision);
  });

  it("make way for a house, and come back when it is gone", () => {
    lay([0, 0], [30, 0]);
    const before = stays();
    stand(house("a/0", 40, 0, 9));
    expect(stays().map(({ poleId }) => poleId)).toEqual([before[0].poleId]);
    stand();
    expect(stays()).toEqual(before);
  });

  it("wait until every house stands", () => {
    lay([0, 0], [30, 0]);
    const before = stays();
    store.update((current) => ({ ...current, houses: { ...current.houses, working: { built: 1, of: 2 } } }));
    stand(house("a/0", 40, 0, 9));
    expect(stays()).toBe(before);
    store.update((current) => ({ ...current, houses: { ...current.houses, working: null } }));
    settle();
    expect(stays()).toHaveLength(1);
  });
});

describe("where a stay may not stand", () => {
  const roads = JSON.stringify({
    segments: [{ id: 1, nodes: [1, 2] }],
    edges: [
      { segment: 1, side: "left", points: [[0, 2, 1], [20, 2, 3]], along: [0, 20] },
      { segment: 1, side: "right", points: [[0, -2, 1], [20, -2, 3]], along: [0, 20] }
    ],
    corners: [
      { from: [1, "end", "left"], points: [[20, 2, 3], [22, 4, 3]] },
      { from: [1, "end", "right"], points: [[22, -4, 3], [20, -2, 3]] }
    ]
  });

  it("is on the roads and in their junctions", () => {
    expect(roadAreas(roads)).toEqual([
      [[0, 2, 1], [20, 2, 3], [20, -2, 3], [0, -2, 1]],
      [[20, -2, 3], [22, -4, 3], [22, 4, 3], [20, 2, 3]]
    ]);
    expect(stayObstacles(roads, [], []).map(({ overM }) => overM)).toEqual([5.5, 7.5]);
  });

  it("is where a car stands behind an opening, on the side of the lots", () => {
    const [, , left, right] = stayObstacles(roads, [], [[1, "left", 4, 7], [1, "right", 4, 7]]);
    const reach = (outline: typeof left.outline) => outline.map(([x, y]) => [x, y].map((at) => Math.round(at * 100) / 100));
    expect(reach(left.outline)).toEqual([[4, 1], [7, 1], [7, 7.5], [4, 7.5]]);
    expect(reach(right.outline)).toEqual([[4, -1], [7, -1], [7, -7.5], [4, -7.5]]);
  });

  it("is on the line round a lot, but not inside it", () => {
    const [ring, walls] = stayObstacles(roads, [house("a/0", 10, 20, 5)], []).slice(2);
    expect(ring).toMatchObject({ overM: 2, hollow: true });
    expect(walls).toMatchObject({ overM: 8.65 });
    expect(walls.hollow).toBeUndefined();
  });
});

describe("the drawn stay", () => {
  const stay: StayWire = { poleId: 7, top: [0, 0, 8], foot: [4, 0, 0] };
  const bead = () => {
    const source = new THREE.Group();
    source.add(new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.07, 0.07), new THREE.MeshStandardMaterial()));
    return readStayBead(source);
  };
  const boxOf = (drawing: StayWires) => new THREE.Box3().setFromObject(drawing.group);

  it("reaches from the pole into the ground, with its bead high above", () => {
    const drawing = new StayWires(bead());
    drawing.sync([stay]);
    expect(boxOf(drawing).max.z).toBeCloseTo(8, 1);
    expect(boxOf(drawing).min.z).toBeLessThan(0);
    const before = drawing.group.children[1].children.length;
    drawing.update(new THREE.Vector3(0, -5, 2));
    const beads = drawing.group.children[1].children;
    expect([before, beads.length]).toEqual([0, 1]);
    const middle = placed(beads[0] as Drawn)[0].getCenter(new THREE.Vector3());
    expect(middle.distanceTo(new THREE.Vector3(1.6, 0, 4.8))).toBeLessThan(0.01);
    drawing.sync([]);
    expect(boxOf(drawing).isEmpty()).toBe(true);
    drawing.dispose();
  });
});

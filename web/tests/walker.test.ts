import * as THREE from "three";
import { describe, expect, it } from "vitest";
import type { HouseLot } from "../src/houses";
import { Footing, mapFooting } from "../src/render/footing";
import { handSway, roadNear, Walker, type WalkedTown } from "../src/render/walker";
import type { RoadCenterlineSegmentData } from "../src/road";
import type { WalkStyle } from "../src/store/viewer";

const road = (from: [number, number, number], to: [number, number, number]): RoadCenterlineSegmentData => ({
  id: 1, startX: from[0], startY: from[1], startZ: from[2], endX: to[0], endY: to[1], endZ: to[2],
  startSegmentDistanceM: 0, endSegmentDistanceM: 1, pickHalfWidthM: 2
});
const lot = (x0: number, y0: number, x1: number, y1: number): HouseLot =>
  ({ key: "a", mesh: null, groundM: 0, ring: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]] });
/** Upright faces from one place to the next, from `lowM` to `highM` over the ground. */
const fence = (places: Array<[number, number]>, lowM = 0, highM = 2) => ({
  positions: new Float32Array(places.flatMap(([x, y]) => [x, y, lowM, x, y, highM])),
  indices: new Uint32Array(places.slice(1).flatMap((_, index) => [0, 1, 2, 1, 2, 3].map((corner) => index * 2 + corner)))
});
const still = { right: 0, ahead: 0, turn: 0, fast: false };
const ahead = { ...still, ahead: 1 };

function walk(town: Partial<WalkedTown>, style: WalkStyle = "steady", at = [0, 0, 0], looking = [1, 0, 0]) {
  const whole: WalkedTown = { roads: [], lots: [], groundAt: () => 0, footingOf: () => null, ...town };
  const camera = new THREE.PerspectiveCamera(48, 1.5, 0.05, 2000);
  camera.up.set(0, 0, 1);
  const target = new THREE.Vector3();
  const walker = new Walker(style, () => whole);
  walker.start(new THREE.Vector3().fromArray(at), new THREE.Vector3().fromArray(looking));
  const go = (seconds: number, moves = ahead, perS = 60) => {
    const seen: THREE.Matrix4[] = [];
    for (let frame = 0; frame < seconds * perS; frame += 1) {
      walker.update(moves, 1 / perS, camera, target);
      camera.updateMatrixWorld(true);
      seen.push(camera.matrixWorld.clone());
    }
    return seen;
  };
  return { walker, camera, target, go, whole };
}
const rollOf = (place: THREE.Matrix4) => Math.asin(new THREE.Vector3().setFromMatrixColumn(place, 0).z);

describe("someone who walks", () => {
  it.each([[[1, 0.2, -0.5], 1], [[-1, 0.2, -0.5], -1]])("starts on the nearest road, along it the way the view looked (%j)", (looking, way) => {
    const { walker, camera, go } = walk({ roads: [road([-50, 8, 1], [50, 8, 1]), road([-50, 40, 0], [50, 40, 0])] }, "steady", [3, 0, 0], looking);
    expect(walker.at.toArray()).toEqual([3, 8, 1]);
    go(0.1, still);
    expect(camera.getWorldDirection(new THREE.Vector3()).x * way).toBeCloseTo(1);
    expect(camera.position.z).toBeCloseTo(2.45);
  });

  it("does not start with its face to a wall where the street goes on behind", () => {
    const { camera, go } = walk({ roads: [road([-50, 0, 0], [0, 0, 0])], lots: [lot(1, -9, 20, 9)] }, "steady", [-2, 0, 0]);
    go(0.1, still);
    expect(camera.getWorldDirection(new THREE.Vector3()).x).toBeCloseTo(-1);
  });

  it("goes as far whatever the frame rate", () => {
    const ends = [20, 60, 144].map((perS) => {
      const one = walk({});
      one.go(10, ahead, perS);
      return one.walker.at.x;
    });
    for (const end of ends) expect(end).toBeCloseTo(ends[1], 0);
    expect(ends[1]).toBeGreaterThan(38);
  });

  it("keeps out of a plot, and slides along its edge", () => {
    const { walker, go } = walk({ lots: [lot(-50, 2, 50, 20)] }, "steady", [0, 0, 0], [1, 1, 0]);
    go(6);
    expect(walker.at.y).toBeLessThanOrEqual(2);
    expect(walker.at.y).toBeGreaterThan(1.8);
    expect(walker.at.x).toBeGreaterThan(8);
  });

  it.each<[string, Array<ReturnType<typeof fence>>, [number, number], boolean]>([
    ["through a gate", [fence([[-50, 2], [-0.6, 2]]), fence([[0.6, 2], [50, 2]])], [0, 1], true],
    ["not through a gap that is too narrow", [fence([[-50, 2], [-0.2, 2]]), fence([[0.2, 2], [50, 2]])], [0, 1], false],
    ["not through a fence", [fence([[-50, 2], [50, 2]])], [0, 1], false],
    ["along a fence, and in where it ends", [fence([[-50, 2], [6, 2]])], [1, 1], true],
    ["over a kerb and under a roof", [fence([[-50, 2], [50, 2]], 0, 0.3), fence([[-50, 3], [50, 3]], 2.1, 3)], [0, 1], true]
  ])("goes onto a plot %s", (_, faces, looking, enters) => {
    const place = lot(-50, 1.9, 50, 60);
    const footing = new Footing(place.ring, 0.2, mapFooting(place.ring, 0.2, faces));
    for (const [moves, perS] of [[ahead, 60], [{ ...ahead, fast: true }, 12]] as const) {
      const { walker, go } = walk({ lots: [place], footingOf: () => footing }, "steady", [0, 0, 0], [...looking, 0]);
      go(4, moves, perS);
      expect([perS, walker.at.y > 3]).toEqual([perS, enters]);
      expect(walker.at.z).toBeCloseTo(enters ? 0.2 : 0, 2);
      if (!enters) expect(walker.at.y).toBeGreaterThan(1.5);
    }
  });

  it("does not shake where it slides along a fence", () => {
    const place = lot(-50, -50, 50, 50);
    const footing = new Footing(place.ring, 0, mapFooting(place.ring, 0, [fence([[-40, -18], [40, 22]])]));
    const { walker, go } = walk({ lots: [place], footingOf: () => footing }, "steady", [0, 0, 0], [0.2, 1, 0]);
    go(1);
    const offs: number[] = [];
    for (let frame = 0; frame < 60; frame += 1) {
      go(1 / 60);
      offs.push((walker.at.y - 2 - walker.at.x / 2) / Math.hypot(1, 0.5));
    }
    expect(walker.at.x).toBeGreaterThan(2);
    expect(Math.max(...offs) - Math.min(...offs)).toBeLessThan(0.06);
  });

  it("stops in a corner between plots", () => {
    const { walker, go } = walk({ lots: [lot(-50, 2, 50, 20), lot(3, -20, 20, 2)] }, "steady", [0, 0, 0], [1, 1, 0]);
    go(6);
    expect(walker.at.x).toBeLessThanOrEqual(3);
    expect(walker.at.y).toBeLessThanOrEqual(2);
  });

  it("gets off a plot that came to lie where it stands", () => {
    const { walker, go, whole } = walk({});
    whole.lots = [lot(-2, -2, 2, 2)];
    go(3);
    expect(walker.at.x).toBeGreaterThan(5);
  });

  it("climbs with its road, and not onto the one that crosses above", () => {
    const { walker, go } = walk({
      roads: [road([0, 0, 0], [20, 0, 2]), road([20, 0, 2], [60, 0, 2]), road([25, -30, 8], [25, 30, 8])], groundAt: () => -1
    });
    go(12);
    expect(walker.at.x).toBeGreaterThan(25);
    expect(walker.at.z).toBeCloseTo(2, 1);
  });

  it("does not shake when it is to be easy to look about", () => {
    const { go } = walk({});
    for (const place of go(4)) {
      expect(rollOf(place)).toBeCloseTo(0, 6);
      expect(place.elements[14]).toBeCloseTo(1.45, 6);
    }
  });

  it("looks where it is told to at once, and no further up than one can", () => {
    const { walker, camera, go } = walk({});
    walker.look(0.5, 9);
    go(1 / 60, still);
    const looking = camera.getWorldDirection(new THREE.Vector3());
    expect(Math.atan2(looking.y, looking.x)).toBeCloseTo(0.5);
    expect(looking.z).toBeLessThan(1);
  });

  it("goes faster through a wide lens where it is to be easy, and by hand as people do", () => {
    const far = (style: WalkStyle, fov: number) => {
      const one = walk({}, style);
      one.camera.fov = fov;
      one.go(5);
      return one.walker.at.x;
    };
    expect(far("steady", 80) / far("steady", 48)).toBeCloseTo(1.88, 1);
    expect(far("steady", 20)).toBeCloseTo(far("steady", 48));
    expect(far("handheld", 80)).toBeCloseTo(far("handheld", 48));
  });

  it.each([
    ["with its face as it was", [0, 1, 0], [0.1, -1, -1], [0, 1, 0], [0.1, -1]],
    ["along the road, not at a wall", [0, 1, 0], [0.1, 1, -1], [0, 1, 0], [1, 0]],
    ["on the road, where somebody lives there", [0, 4, 0], [0.1, -1, -1], [0, 0, 0], [0.1, -1]]
  ])("stands where it was led to %s", (_name, at, looking, stands, facing) => {
    const { walker } = walk({ roads: [road([-50, 0, 0], [50, 0, 0])], lots: [lot(-9, 3, 9, 20)] });
    walker.startAt(new THREE.Vector3().fromArray(at), new THREE.Vector3().fromArray(looking));
    expect(walker.at.toArray()).toEqual(stands);
    expect(Math.atan2(walker.facing.y, walker.facing.x)).toBeCloseTo(Math.atan2(facing[1], facing[0]));
  });

  it("finds a road only within reach", () => {
    const roads = [road([-50, 0, 2], [50, 0, 2]), road([-50, 5, 7], [50, 5, 7])];
    expect(roadNear(roads, new THREE.Vector3(0, 1, 0), 8)).toBe(2);
    expect(roadNear(roads, new THREE.Vector3(0, 20, 0), 8)).toBeNull();
  });

  it("goes on from the same place in the other style", () => {
    const first = walk({});
    first.go(3);
    const second = new Walker("handheld", () => first.whole);
    second.follow(first.walker);
    expect(second.at).toEqual(first.walker.at);
  });
});

describe("a camera held by hand", () => {
  const spread = (values: number[]) => Math.max(...values) - Math.min(...values);

  it("goes up and down with each step and leans, by no more than a hand lets it", () => {
    const places = walk({}, "handheld").go(20).slice(300);
    const heights = places.map((place) => place.elements[14]);
    expect(spread(heights)).toBeGreaterThan(0.01);
    expect(spread(heights)).toBeLessThan(0.04);
    const rolls = places.map(rollOf);
    expect(spread(rolls)).toBeGreaterThan(THREE.MathUtils.degToRad(0.2));
    expect(Math.max(...rolls.map(Math.abs))).toBeLessThan(THREE.MathUtils.degToRad(0.8));
  });

  it("takes about two steps a second", () => {
    const heights = walk({}, "handheld").go(25).slice(300).map((place) => place.elements[14]);
    const smooth = heights.map((_, index) => heights.slice(Math.max(0, index - 4), index + 5).reduce((sum, value) => sum + value, 0));
    const peaks = smooth.filter((value, index) => value > smooth[index - 1] && value >= smooth[index + 1]).length;
    expect(peaks / 20).toBeGreaterThan(1.6);
    expect(peaks / 20).toBeLessThan(2.3);
  });

  it("follows a turn softly, and never past where it is to look", () => {
    for (const perS of [30, 144]) {
      const { walker, go } = walk({}, "handheld");
      go(1, still, perS);
      walker.look(1, 0);
      const turned = go(1, still, perS).map((place) => Math.atan2(-place.elements[9], -place.elements[8]));
      expect(turned[0]).toBeLessThan(0.2);
      expect(Math.max(...turned)).toBeLessThan(1.02);
      expect(turned.at(-1)).toBeCloseTo(1, 1);
    }
  });

  it("does not jump from one step to the next", () => {
    const at = (strides: number) => handSway(0, strides, 1);
    for (let step = 1; step < 60; step += 1) {
      const [before, after] = [at(step / 2 - 1e-5), at(step / 2 + 1e-5)];
      for (const way of ["right", "up", "yaw", "pitch", "roll"] as const) expect(after[way]).toBeCloseTo(before[way], 5);
    }
  });

  it("is never quite still, and never does the same again", () => {
    const standing = walk({}, "handheld").go(5, still).map(rollOf);
    expect(spread(standing)).toBeGreaterThan(1e-3);
    const steps = Array.from({ length: 40 }, (_, step) => handSway(step * 0.54, step * 0.5, 1).up);
    expect(new Set(steps.map((value) => value.toFixed(4))).size).toBeGreaterThan(25);
  });
});

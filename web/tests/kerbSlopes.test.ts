import { readFileSync } from "node:fs";
import * as THREE from "three";
import { beforeAll, describe, expect, it } from "vitest";
import { RoadActions } from "../src/actions/road_actions";
import { ViewerActionContext } from "../src/actions/context";
import { KerbSlopeActions } from "../src/actions/kerb_slope_actions";
import { WireBridge } from "../src/bridge/wire";
import type { HouseOpening } from "../src/houses";
import { coveredBy, isSloped, keepingKerbs, kerbSlopes, slopesBefore } from "../src/kerb_slopes";
import { slopePart } from "../src/render/kerbSlopeParts";
import { placeOf } from "../src/render/serviceParts";
import { DRIVEWAY } from "../src/road_templates";
import { ViewerStore } from "../src/store/viewer";

const openings = (road: number, count = 40): HouseOpening[] => (["left", "right"] as const).flatMap((side) =>
  Array.from({ length: count }, (_, index) => [road, side, 6 + index * 5, 9 + index * 5, "car"] as HouseOpening));

describe("slopes against a kerb", () => {
  let ctx: ViewerActionContext;
  let bridge: WireBridge;
  let road: number;
  let all: HouseOpening[];
  const steps = (asked: number[]) => bridge.kerbSteps(asked);
  const edge = (side: string) => (JSON.parse(bridge.blockLines()) as {
    edges: Array<{ segment: number; side: string; points: number[][] }>;
  }).edges.find((one) => one.segment === road && one.side === side)!.points;

  beforeAll(async () => {
    bridge = await WireBridge.create();
    ctx = new ViewerActionContext(bridge, new ViewerStore());
    const roads = new RoadActions(ctx);
    roads.layStreets({ outline: [[-150, -150], [150, -150], [150, 150], [-150, 150]], beyondM: 0 }, 4);
    const lines = JSON.parse(bridge.blockLines()) as { segments: Array<{ id: number; width: number }>; edges: Array<{ segment: number; along: number[] }> };
    const long = new Map(lines.edges.map(({ segment, along }) => [segment, along[along.length - 1]]));
    road = lines.segments.filter(({ width }) => width < 7).sort((a, b) => long.get(b.id)! - long.get(a.id)!)[0].id;
    all = openings(road, Math.floor((long.get(road)! - 12) / 5));
  });

  it("are laid at some ways in, never at a door", () => {
    const many = openings(3, 300);
    const share = many.filter(isSloped).length / many.length;
    expect(share).toBeGreaterThan(0.2);
    expect(share).toBeLessThan(0.5);
    expect(many.map((item) => [...item.slice(0, 4), "people"] as unknown as HouseOpening).some(isSloped)).toBe(false);
    expect(new Set(many.filter(isSloped).flatMap((item) => slopesBefore(item).map(({ kind }) => kind.replace(/_.*/, "")))))
      .toEqual(new Set(["rubber", "iron", "ironleft", "ironright", "concrete", "plate"]));
  });

  it("are never of plate before a newer house, whose year goes on with its opening", () => {
    const built = (year: number) => openings(3, 300).map((item) => [...item.slice(0, 4), "car", false, year] as unknown as HouseOpening).filter(isSloped);
    const kinds = (items: HouseOpening[]) => new Set(items.flatMap((item) => slopesBefore(item).map(({ kind }) => kind.replace(/_.*/, ""))));
    expect(kinds(built(1987))).toContain("plate");
    expect(kinds(built(1988))).not.toContain("plate");
    expect(kinds(keepingKerbs(built(2015)))).not.toContain("plate");
  });

  it("keep within the opening, side by side", () => {
    const wide = { rubber: 1, iron: 0.375, concrete: 0.444, plate: 0.91 } as Record<string, number>;
    const halfOf = ({ kind }: { kind: string }) => wide[kind.replace(/_.*/, "")] / 2;
    for (const item of openings(5, 400)) {
      const row = slopesBefore(item).filter(({ kind }) => !kind.includes("left") && !kind.includes("right")).sort((a, b) => a.onM - b.onM);
      expect(row.length).toBeGreaterThan(0);
      for (let index = 1; index < row.length; index += 1)
        expect(row[index].onM - halfOf(row[index])).toBeGreaterThan(row[index - 1].onM + halfOf(row[index - 1]) - 0.06);
      for (const piece of row) expect(Math.abs(piece.onM) + halfOf(piece)).toBeLessThan(1.62);
    }
  });

  it("are laid with more or less care", () => {
    const laid = openings(7, 400).filter(isSloped).map(slopesBefore);
    const turned = laid.map((row) => Math.max(...row.map(({ turnRad }) => Math.abs(turnRad)))).sort((a, b) => a - b);
    expect(turned[Math.floor(turned.length / 2)]).toBeLessThan(0.02);
    expect(turned[turned.length - 1]).toBeGreaterThan(0.015);
    expect(new Set(laid.map((row) => row.map(({ kind, onM }) => `${kind} ${onM.toFixed(2)}`).join())).size).toBeGreaterThan(laid.length * 0.9);
  });

  it("leave the kerb as it was, and lower the others", () => {
    const heights = () => (["left", "right"] as const).map((side) => edge(side).map(([, , z]) => z));
    const before = heights();
    expect(bridge.setHouseOpenings(keepingKerbs(all.filter(isSloped)), DRIVEWAY).ok).toBe(true);
    expect(heights()).toEqual(before);
    bridge.setHouseOpenings(keepingKerbs(all), DRIVEWAY);
    expect(heights()).not.toEqual(before);
  });

  it("reach from the top of the kerb down to the road, turned into it", () => {
    bridge.setHouseOpenings(keepingKerbs(all), DRIVEWAY);
    const laid = kerbSlopes(all.filter(isSloped), steps);
    expect(laid.length).toBeGreaterThan(10);
    const lines = ["left", "right"].map(edge).flatMap((points) =>
      points.slice(1).map((to, index) => new THREE.Line3(new THREE.Vector3(...points[index]), new THREE.Vector3(...to))));
    for (const slope of laid) {
      const at = new THREE.Vector3(...slope.at);
      const nearest = Math.min(...lines.map((line) => line.closestPointToPoint(at, true, new THREE.Vector3()).distanceTo(at)));
      expect(nearest).toBeLessThan(0.13);
      expect(slope.dropM).toBeGreaterThan(0.06);
      expect(slope.dropM).toBeLessThan(0.13);
      const { pose, scale } = slopePart(slope);
      const top = new THREE.Vector3(0, 0, 0.1 * scale![2]).applyMatrix4(placeOf(pose));
      expect(Math.abs(slope.at[2] - top.z - 0.006)).toBeLessThan(0.002);
      const toe = new THREE.Vector3(0.4, 0, 0).applyMatrix4(placeOf(pose));
      const way = new THREE.Vector2(toe.x - slope.at[0], toe.y - slope.at[1]);
      expect(way.dot(new THREE.Vector2(...slope.inward))).toBeGreaterThan(0.38);
    }
  });

  it("lie along a hill as the gutter does", () => {
    const grade = 0.08;
    const fall = 0.09;
    const onHill = (asked: number[]) => Float64Array.from({ length: (asked.length / 5) * 6 }, (_, at) => {
      const [, side, distanceM, onM, reachM] = asked.slice(Math.floor(at / 6) * 5);
      const x = distanceM + onM;
      return [x, side ? 3 : -3, 10 + x * grade, 0, side ? -1 : 1, 0.1 - reachM * fall][at % 6];
    });
    for (const side of ["left", "right"] as const) {
      const laid = kerbSlopes(openings(9, 60).filter((item) => item[1] === side && isSloped(item)), onHill);
      expect(laid.length).toBeGreaterThan(20);
      for (const slope of laid) {
        const place = placeOf(slopePart({ ...slope, turnRad: 0, offM: 0 }).pose);
        for (const y of [-0.3, 0.3]) {
          for (const inM of [0.03, 0.35]) {
            const at = new THREE.Vector3(inM, y, 0).applyMatrix4(place);
            expect(Math.abs(at.z - (9.9 + at.x * grade + (3 - Math.abs(at.y)) * fall))).toBeLessThan(0.004);
          }
        }
      }
    }
  });

  it("say what lies under them", () => {
    const laid = kerbSlopes(all.filter(isSloped), steps);
    const under = coveredBy(laid);
    for (const { at: [x, y], inward: [inX, inY] } of laid) {
      expect(under(x + inX * 0.2, y + inY * 0.2)).toBe(true);
      expect(under(x - inX * 0.2, y - inY * 0.2)).toBe(false);
      expect(under(x + inX * 0.8, y + inY * 0.8)).toBe(false);
    }
  });

  it("put the round ends of iron ones outside", () => {
    const longM = all[all.length - 1][3];
    const anywhere = (["left", "right"] as const).flatMap((side) =>
      Array.from({ length: Math.floor(longM - 10) }, (_, index) => [road, side, 6 + index, 9 + index, "car"] as HouseOpening));
    const iron = anywhere.filter(isSloped).filter((item) => slopesBefore(item).some(({ kind }) => kind.startsWith("iron")));
    expect(new Set(iron.map(([, side]) => side)).size).toBe(2);
    for (const item of iron) {
      const laid = kerbSlopes([item], steps);
      if (!laid.some(({ kind }) => kind.startsWith("ironleft"))) continue;
      const middle = laid.reduce((sum, { at }) => sum.add(new THREE.Vector3(...at)), new THREE.Vector3()).divideScalar(laid.length);
      for (const slope of laid.filter(({ kind }) => kind.startsWith("ironleft"))) {
        const left = new THREE.Vector3(0, 1, 0).transformDirection(placeOf(slopePart(slope).pose));
        expect(new THREE.Vector3(...slope.at).sub(middle).dot(left)).toBeGreaterThan(0);
      }
    }
  });

  it("go with their road, and with the houses", async () => {
    const actions = new KerbSlopeActions(ctx);
    const settled = () => new Promise((resolve) => setTimeout(resolve, 5));
    const give = (waysIn: HouseOpening[]) => ctx.store.update((now) => ({ ...now, houses: { ...now.houses, waysIn } }));
    const slopes = () => ctx.readSnapshot().kerbSlopes;
    give(all);
    await settled();
    const first = slopes();
    expect(first.length).toBeGreaterThan(10);
    ctx.store.update((now) => ({ ...now, road: { ...now.road, scene: { ...now.road.scene, surfaceMeshes: [...now.road.scene.surfaceMeshes] } } }));
    await settled();
    expect(slopes()).toBe(first);
    bridge.roadDeleteSegment(road);
    ctx.store.update((now) => ({ ...now, road: { ...now.road, scene: bridge.roadScene() } }));
    await settled();
    expect(slopes()).toEqual([]);
    give([]);
    await settled();
    expect(slopes()).toEqual([]);
    actions.dispose();
  });
});

it("has a shape for everything that is laid", () => {
  const glb = readFileSync("src/assets/road/kerb_slopes.glb");
  const { nodes } = JSON.parse(glb.subarray(20, 20 + glb.readUInt32LE(12)).toString()) as { nodes: Array<{ name: string }> };
  const made = new Set(nodes.map(({ name }) => name));
  for (const item of openings(2, 300)) for (const { kind } of slopesBefore(item)) expect(made.has(kind), kind).toBe(true);
});

import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { CameraRig, Lens, nearFor, wheelZoom } from "../src/render/cameraRig";
import { Flight } from "../src/render/flight";

const flat = () => 0;
const hill = (x: number) => Math.max(0, x) * 0.2;

function rig(position = [24, -30, 20], target = [16, 0, 0], ground: (x: number, y: number) => number = flat) {
  const camera = new THREE.PerspectiveCamera(48, 1.5, 0.05, 2000);
  camera.up.set(0, 0, 1);
  camera.position.fromArray(position);
  const looksAt = new THREE.Vector3().fromArray(target);
  camera.lookAt(looksAt);
  return { camera, looksAt, rig: new CameraRig(camera, looksAt, ground) };
}

/** Where a point lies in the settled view, from -1 to 1. */
const seen = (one: CameraRig, point: THREE.Vector3) => point.clone().project(one.goal);
const under = (one: CameraRig, x: number, y: number): THREE.Ray => {
  const caster = new THREE.Raycaster();
  caster.setFromCamera(new THREE.Vector2(x, y), one.goal);
  return caster.ray;
};
const onGround = (ray: THREE.Ray) =>
  ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), new THREE.Vector3())!;

describe("camera", () => {
  it.each([-0.4, 0.2, 0.6])("keeps what the wheel points at under the pointer (%f)", (amount) => {
    const { rig: one } = rig();
    const anchor = onGround(under(one, 0.5, -0.3));
    for (let step = 0; step < 6; step += 1) one.zoom(amount, anchor);
    const at = seen(one, anchor);
    expect(at.x).toBeCloseTo(0.5, 5);
    expect(at.y).toBeCloseTo(-0.3, 5);
  });

  it("stops short of what it nears", () => {
    const { rig: one } = rig();
    for (let step = 0; step < 100; step += 1) one.zoom(-0.3, new THREE.Vector3(16, 0, 6));
    expect(one.goal.position.distanceTo(new THREE.Vector3(16, 0, 6))).toBeCloseTo(1.5);
    for (let step = 0; step < 100; step += 1) one.zoom(0.3, new THREE.Vector3(16, 0, 6));
    expect(one.goal.position.z).toBeLessThan(1700);
  });

  it("holds the ground that is dragged under the pointer", () => {
    const { rig: one } = rig();
    const anchor = onGround(under(one, 0.1, -0.2));
    const height = one.goal.position.z;
    one.grab(anchor, under(one, -0.5, 0.1), -300, 100, 800);
    const at = seen(one, anchor);
    expect([at.x, at.y]).toEqual([expect.closeTo(-0.5, 5), expect.closeTo(0.1, 5)]);
    expect(one.goal.position.z).toBeCloseTo(height);
  });

  it("does not leap away when the sky is dragged", () => {
    const { rig: one } = rig([0, 0, 1.7], [0, 20, 3]);
    const from = one.goal.position.clone();
    one.grab(null, under(one, 0, 0.8), 10, 10, 800);
    one.grab(new THREE.Vector3(0, 15, 0), under(one, 0, 0.1), 10, 10, 800);
    expect(one.goal.position.distanceTo(from)).toBeLessThan(2);
  });

  it("turns about what the pointer is on", () => {
    const { rig: one } = rig();
    const anchor = new THREE.Vector3(10, 4, 0);
    const away = one.goal.position.distanceTo(anchor);
    const before = seen(one, anchor);
    one.orbit(120, -30, anchor);
    expect(one.goal.position.distanceTo(anchor)).toBeCloseTo(away);
    const after = seen(one, anchor);
    expect(after.x).toBeCloseTo(before.x, 1);
    expect(after.y).toBeCloseTo(before.y, 1);
  });

  it("stays above the ground, and there turns only its head", () => {
    const { rig: one } = rig([0, -10, 1.7], [0, 0, 1.2]);
    const anchor = new THREE.Vector3(0, 0, 0);
    for (let step = 0; step < 40; step += 1) one.orbit(0, -10, anchor);
    expect(one.goal.position.z).toBeGreaterThanOrEqual(1);
    expect(one.goal.position.y).toBeLessThan(-8);
    const looking = one.goal.getWorldDirection(new THREE.Vector3());
    expect(looking.z).toBeGreaterThan(0.9);
    const down = rig([0, -10, 30], [0, 0, 0]).rig;
    for (let step = 0; step < 100; step += 1) down.zoom(-0.3, new THREE.Vector3(0, 0, 0));
    expect(down.goal.position.z).toBeGreaterThanOrEqual(1);
  });

  it.each([
    ["the ground", new THREE.Vector3(0, 300, 0)],
    ["nothing", null]
  ])("still comes nearer once it has swung up from the street (%s)", (_name, anchor) => {
    const { rig: one } = rig([0, 0, 1.7], [0, 2, 1.5]);
    for (let step = 0; step < 12; step += 1) one.orbit(0, 15, new THREE.Vector3(0, 300, 0));
    const before = one.goal.position.clone();
    expect(before.z).toBeGreaterThan(100);
    one.zoom(-0.3, anchor);
    expect(one.goal.position.distanceTo(before)).toBeGreaterThan(20);
  });

  it("comes down from the farthest view in a few turns of the wheel, and by small steps near the ground", () => {
    const { rig: one } = rig([0, 0, 1600], [0, 1, 0]);
    const ground = new THREE.Vector3(0, 0, 0);
    const notch = wheelZoom({ deltaY: -100, deltaMode: 0, ctrlKey: false });
    let turns = 0;
    for (; one.goal.position.length() > 20; turns += 1) one.zoom(notch, ground);
    expect(turns).toBeLessThan(15);
    const before = one.goal.position.length();
    one.zoom(notch, ground);
    expect(one.goal.position.length() / before).toBeGreaterThan(0.8);
  });

  it("goes as far across the picture whatever the lens", () => {
    const moved = (fov: number) => {
      const { camera, rig: one } = rig([0, 0, 60], [60, 0, 0]);
      camera.fov = fov;
      one.update(0.1);
      one.walk({ right: 0, ahead: 1, turn: 0, fast: false }, 1);
      return one.goal.position.x / Math.tan(THREE.MathUtils.degToRad(fov) / 2);
    };
    expect(moved(100)).toBeCloseTo(moved(48));
    expect(moved(20)).toBeCloseTo(moved(48));
  });

  it("tells a road from the ground 5 cm below it from wherever both are seen", () => {
    for (const above of [1.5, 10, 60, 300, 1500]) {
      const near = nearFor(above);
      const away = above * 2;
      expect((away * away) / (near * 2 ** 24)).toBeLessThan(0.05);
    }
    expect(nearFor(1.45)).toBe(0.05);
  });

  it("brings things closer for as long as it is asked to", () => {
    const lens = new Lens();
    const see = (closer: boolean) => {
      let fov = 0;
      for (let frame = 0; frame < 60; frame += 1) fov = lens.angle(48, closer, 1 / 60);
      return fov;
    };
    const wide = (fov: number) => Math.tan(THREE.MathUtils.degToRad(fov) / 2);
    expect(wide(48) / wide(see(true))).toBeCloseTo(3, 1);
    expect(see(false)).toBe(48);
  });

  it.each([[[0, -60, 60], [0, 0, 1.5]], [[0, 0, 1.5], [0, -60, 60]]])("flies without a leap, and keeps high until it is above the place (%j)", (from, to) => {
    const { camera, looksAt } = rig(from, [0, 20, 0]);
    const end = new THREE.Vector3().fromArray(to);
    const settle = () => {
      camera.position.copy(end);
      camera.lookAt(looksAt);
    };
    const flight = new Flight(camera, looksAt, settle);
    let before = new THREE.Vector3().fromArray(from);
    for (let frame = 0; frame < 200; frame += 1) {
      flight.land(camera, looksAt);
      settle();
      const flying = flight.fly(camera, looksAt, 1 / 60);
      expect(camera.position.distanceTo(before)).toBeLessThan(4);
      // Above the straight way between the two.
      expect(camera.position.z).toBeGreaterThanOrEqual(1.5 + (-camera.position.y / 60) * 58.5 - 1e-6);
      before = camera.position.clone();
      if (!flying) break;
    }
    expect(camera.position.toArray()).toEqual(to);
  });

  it("walks along the ground, and faster from afar", () => {
    const { rig: one } = rig([0, 0, 1.7], [10, 0, 1.7], hill);
    one.walk({ right: 0, ahead: 1, turn: 0, fast: false }, 1);
    const walked = one.goal.position.x;
    expect(walked).toBeGreaterThan(3);
    expect(one.goal.position.z - hill(walked)).toBeCloseTo(1.7);
    const high = rig([0, 0, 200], [10, 0, 0]).rig;
    high.walk({ right: 0, ahead: 1, turn: 0, fast: false }, 1);
    expect(high.goal.position.x).toBeGreaterThan(walked * 10);
    high.walk({ right: 1, ahead: 0, turn: 0, fast: false }, 1);
    expect(high.goal.position.y).toBeLessThan(-50);
  });

  it("settles where it is going, and stays where something else puts it", () => {
    const { rig: one, camera, looksAt } = rig();
    one.zoom(-0.5, null);
    expect(one.update(1 / 60)).toBe(true);
    for (let frame = 0; frame < 120; frame += 1) one.update(1 / 60);
    expect(one.update(1 / 60)).toBe(false);
    expect(camera.position.distanceTo(one.goal.position)).toBeLessThan(1e-2);
    camera.position.set(1, 2, 30);
    looksAt.set(5, 5, 0);
    one.update(1 / 60);
    expect(camera.position.toArray()).toEqual([1, 2, 30]);
  });

  it("reads a wheel, a touchpad and a pinch alike", () => {
    const notch = wheelZoom({ deltaY: 100, deltaMode: 0, ctrlKey: false });
    expect(wheelZoom({ deltaY: 3, deltaMode: 1, ctrlKey: false })).toBeCloseTo(notch, 1);
    // As Firefox has it.
    let asked = false;
    expect(wheelZoom({ get deltaMode() { asked = true; return 1; }, get deltaY() { return asked ? 3 : 48; }, ctrlKey: false })).toBeCloseTo(notch, 1);
    expect(wheelZoom({ deltaY: -100, deltaMode: 0, ctrlKey: false })).toBeCloseTo(-notch);
    expect(wheelZoom({ deltaY: 4, deltaMode: 0, ctrlKey: true })).toBeGreaterThan(notch * 0.2);
    expect(wheelZoom({ deltaY: 9000, deltaMode: 0, ctrlKey: false })).toBeLessThan(0.6);
  });
});

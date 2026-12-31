import * as THREE from "three";
import { expect, it } from "vitest";
import { StandIns } from "../src/render/standIns";

const thing = () => new THREE.Mesh(new THREE.PlaneGeometry(), new THREE.MeshStandardMaterial());

it("draws plainly what is not ready, and what comes late even after all others are", async () => {
  const [early, never, late] = [thing(), thing(), thing()];
  const scene = new THREE.Scene().add(early, never, late);
  const standIns = new StandIns();
  const own = [early, never, late].map(({ material }) => material);
  const drawn = () => standIns.during(scene, () => [early, never, late].map(({ material }, index) => material === own[index]));

  await standIns.readyAfter(Promise.resolve(), early);
  expect(drawn()).toEqual([true, false, false]);
  standIns.setLate(late);
  standIns.allReady();
  expect(drawn()).toEqual([true, true, false]);
  await standIns.readyAfter(Promise.resolve(), late);
  expect(drawn()).toEqual([true, true, true]);
  expect([early, never, late].map(({ material }) => material)).toEqual(own);
});

it("keeps drawing plainly what joined a scene while the shaders of the scene were made", async () => {
  const [street, house] = [thing(), thing()];
  const scene = new THREE.Scene().add(street);
  const standIns = new StandIns();
  const own = [street.material, house.material];
  let done!: () => void;
  const made = standIns.readyAfter(new Promise<void>((resolve) => { done = resolve; }), scene);
  standIns.setLate(house);
  scene.add(house);
  done();
  await made;
  standIns.allReady();
  expect(standIns.during(scene, () => [street, house].map(({ material }, index) => material === own[index]))).toEqual([true, false]);
});

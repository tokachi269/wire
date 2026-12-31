import * as THREE from "three";
import { expect, it } from "vitest";
import { StandIns } from "../src/render/standIns";

const thing = () => new THREE.Mesh(new THREE.PlaneGeometry(), new THREE.MeshStandardMaterial());

it("draws plainly what is not ready, and what comes late even after all others are", () => {
  const [early, never, late] = [thing(), thing(), thing()];
  const scene = new THREE.Scene().add(early, never, late);
  const standIns = new StandIns();
  const own = [early, never, late].map(({ material }) => material);
  const drawn = () => standIns.during(scene, () => [early, never, late].map(({ material }, index) => material === own[index]));

  standIns.setReady(early);
  expect(drawn()).toEqual([true, false, false]);
  standIns.setLate(late);
  standIns.allReady();
  expect(drawn()).toEqual([true, true, false]);
  standIns.setReady(late);
  expect(drawn()).toEqual([true, true, true]);
  expect([early, never, late].map(({ material }) => material)).toEqual(own);
});

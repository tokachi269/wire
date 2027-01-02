import * as THREE from "three";
import { expect, it, vi } from "vitest";
import { oneForEachShader, ShaderLine } from "../src/render/shaderLine";

it("makes one shader at a time with the view between, and goes on after one that fails", async () => {
  const log: string[] = [];
  const line = new ShaderLine(async () => { log.push("frame"); }, async () => { log.push("made"); });
  const first = line.add(() => { log.push("a"); });
  const broken = line.add(() => { throw new Error("no shader"); });
  const last = line.add(() => { log.push("c"); });
  await expect(broken).rejects.toThrow("no shader");
  await Promise.all([first, last]);
  expect(log).toEqual(["frame", "a", "made", "frame", "frame", "c", "made"]);
});

it("is held back until other work is done, also where that fails", async () => {
  const line = new ShaderLine(async () => undefined, async () => undefined);
  let fail = () => {};
  line.after(new Promise((_, reject) => { fail = () => reject(new Error("gone")); }));
  const make = vi.fn();
  const made = line.add(make);
  await new Promise((resolve) => setTimeout(resolve, 20));
  expect(make).not.toHaveBeenCalled();
  fail();
  await made;
  expect(make).toHaveBeenCalledOnce();
});

it("waits while the view moves, but not for ever", async () => {
  vi.useFakeTimers({ toFake: ["performance", "setTimeout"] });
  try {
    const line = new ShaderLine(() => new Promise((resolve) => setTimeout(() => { line.moved(); resolve(0); }, 16)), async () => undefined);
    line.moved();
    const make = vi.fn();
    void line.add(make);
    await vi.advanceTimersByTimeAsync(3000);
    expect(make).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(3000);
    expect(make).toHaveBeenCalledOnce();
  } finally {
    vi.useRealTimers();
  }
});

it("goes on as soon as the view rests", async () => {
  vi.useFakeTimers({ toFake: ["performance", "setTimeout"] });
  try {
    const line = new ShaderLine(() => new Promise((resolve) => setTimeout(resolve, 16)), async () => undefined);
    line.moved();
    const make = vi.fn();
    void line.add(make);
    await vi.advanceTimersByTimeAsync(200);
    expect(make).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(200);
    expect(make).toHaveBeenCalledOnce();
  } finally {
    vi.useRealTimers();
  }
});

it("asks once for what is drawn the same way, and by its material for what is not", () => {
  const shape = new THREE.PlaneGeometry();
  const [stone, tin] = [new THREE.MeshStandardMaterial(), new THREE.MeshStandardMaterial()];
  const coloured = new THREE.InstancedMesh(shape, stone, 1);
  coloured.setColorAt(0, new THREE.Color());
  const one = new THREE.Mesh(shape, stone);
  const many = new THREE.InstancedMesh(shape, stone, 2);
  const both = new THREE.Mesh(shape, [stone, tin]);
  both.receiveShadow = true;
  const found = oneForEachShader(new THREE.Group().add(one, new THREE.Mesh(shape, stone), many, coloured, both));
  expect(found.get(stone)).toEqual([one, many, coloured, both]);
  expect(found.get(tin)).toEqual([both]);
});

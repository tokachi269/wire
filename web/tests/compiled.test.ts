import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { compiled } from "../src/render/compiled";

describe("waiting for shaders", () => {
  it("lasts until every one is ready, and not for a material that is gone", async () => {
    const [slow, gone] = [new THREE.MeshStandardMaterial(), new THREE.MeshStandardMaterial()];
    const programs = new Map<unknown, { currentProgram?: { isReady(): boolean } }>();
    let asked = 0;
    programs.set(slow, { currentProgram: { isReady: () => (asked += 1) > 3 } });
    programs.set(gone, { currentProgram: { isReady: () => false } });
    const renderer = { compile: () => new Set([gone, slow]), properties: { get: (material: unknown) => programs.get(material) } };
    let done = false;
    const ready = compiled(renderer as never, new THREE.Group(), new THREE.Camera()).then(() => { done = true; });
    await new Promise((resolve) => setTimeout(resolve, 60));
    expect([done, asked > 3]).toEqual([false, true]);
    programs.set(gone, {});
    await ready;
    expect(done).toBe(true);
  });
});

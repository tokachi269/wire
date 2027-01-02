import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { shareMaterials } from "../src/render/sharedMaterials";
import { Together } from "../src/render/together";
import { weathered } from "../src/render/weathering";

describe("materials of models", () => {
  const paint = (look: THREE.MeshStandardMaterialParameters = {}) => new THREE.MeshStandardMaterial({ color: 0x474b4e, roughness: 0.58, ...look });
  const model = (...materials: THREE.Material[]) =>
    new THREE.Group().add(...materials.map((material) => new THREE.Mesh(new THREE.BoxGeometry(), material)));
  const shared = (...materials: THREE.Material[]) => {
    const made = model(...materials);
    shareMaterials(made);
    return made.children.map((mesh) => (mesh as THREE.Mesh).material);
  };

  it("are one where they look the same, from one model to the next", () => {
    const [first] = shared(paint());
    const [second, third] = shared(paint(), paint({ name: "another" }));
    expect(second).toBe(first);
    expect(third).toBe(first);
  });

  it.each<[string, () => THREE.Material]>([
    ["colour", () => paint({ color: 0x525659 })],
    ["roughness", () => paint({ roughness: 0.6 })],
    ["metalness", () => paint({ metalness: 0.3 })],
    ["side", () => paint({ side: THREE.DoubleSide })],
    ["clearness", () => paint({ transparent: true, opacity: 0.5 })],
    ["glow", () => paint({ emissive: 0x222222 })],
    ["picture", () => paint({ map: new THREE.Texture() })],
    ["way of ageing", () => weathered(paint(), "painted")],
    ["shader of its own", () => Object.assign(paint(), { onBeforeCompile: () => undefined })]
  ])("stay apart where they differ in %s", (_what, other) => {
    const [one, two] = shared(paint(), other());
    expect(two).not.toBe(one);
  });

  it("have parts of several models drawn in one call, whether those came with places for a picture or not", () => {
    const first = model(paint());
    const second = model(paint());
    (second.children[0] as THREE.Mesh).geometry.deleteAttribute("uv");
    for (const one of [first, second]) shareMaterials(one);
    const together = new Together(new THREE.Group().add(...first.children, ...second.children));
    together.update();
    expect(together.group.children).toHaveLength(1);
  });

  it("leave a shape as it is for those that show a picture on it", () => {
    const shape = new THREE.BoxGeometry();
    const pictured = new THREE.Mesh(shape, paint({ map: new THREE.Texture() }));
    const plain = new THREE.Mesh(shape, paint());
    shareMaterials(new THREE.Group().add(plain, pictured));
    expect(pictured.geometry.hasAttribute("uv")).toBe(true);
    expect(plain.geometry.hasAttribute("uv")).toBe(false);
    expect(plain.geometry.getAttribute("position")).toBe(shape.getAttribute("position"));
  });
});

import * as THREE from "three";

const known = new Map<string, THREE.Material>();
const bare = new WeakMap<THREE.BufferGeometry, THREE.BufferGeometry>();

/** The same without what only pictures need, which would keep apart what is otherwise alike. */
function withoutUv(geometry: THREE.BufferGeometry): THREE.BufferGeometry {
  if (!geometry.hasAttribute("uv")) return geometry;
  let own = bare.get(geometry);
  if (own === undefined) {
    own = new THREE.BufferGeometry();
    for (const [name, attribute] of Object.entries(geometry.attributes)) if (name !== "uv") own.setAttribute(name, attribute);
    own.setIndex(geometry.index);
    own.setDrawRange(geometry.drawRange.start, geometry.drawRange.count);
    own.userData = geometry.userData;
    bare.set(geometry, own);
  }
  return own;
}

/** What tells one from another; nothing for those with a picture or a shader that has no name. */
function looks(material: THREE.Material): string | null {
  if (material.type !== "MeshStandardMaterial") return null;
  const { color, roughness, metalness, emissive, emissiveIntensity, envMapIntensity, flatShading, wireframe } = material as THREE.MeshStandardMaterial;
  if (Object.values(material).some((value) => value instanceof THREE.Texture)) return null;
  const named = Object.hasOwn(material, "customProgramCacheKey");
  if (!named && Object.hasOwn(material, "onBeforeCompile")) return null;
  const { side, shadowSide, transparent, opacity, alphaTest, alphaToCoverage, depthWrite, depthTest, vertexColors, visible } = material;
  return [
    named ? material.customProgramCacheKey() : "", color.getHexString(THREE.LinearSRGBColorSpace), emissive.getHexString(),
    roughness.toFixed(4), metalness.toFixed(4), emissiveIntensity, envMapIntensity, flatShading, wireframe,
    side, shadowSide, transparent, opacity, alphaTest, alphaToCoverage, depthWrite, depthTest, vertexColors, visible
  ].join();
}

/**
 * Every model brings its own materials, most of them the same few paints and zinc, and what is
 * drawn together is what shares one. Nobody may change or dispose of a shared one.
 */
export function shareMaterials(model: THREE.Object3D): void {
  model.traverse((node) => {
    const mesh = node as THREE.Mesh;
    if (!mesh.isMesh || Array.isArray(mesh.material)) return;
    const look = looks(mesh.material);
    if (look === null) return;
    const same = known.get(look);
    if (same === undefined) known.set(look, mesh.material);
    else mesh.material = same;
    mesh.geometry = withoutUv(mesh.geometry);
  });
}

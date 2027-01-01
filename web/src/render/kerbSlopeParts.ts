import * as THREE from "three";
import kerbSlopesUrl from "../assets/road/kerb_slopes.glb?url";
import type { KerbSlope } from "../kerb_slopes";
import { loadGltfScene } from "./modelAssets";
import { ServiceParts, type PlacedPart } from "./serviceParts";
import { drawnFirstAs } from "./standIns";
import { weathered } from "./weathering";

const SEEN_M = 90;
/** As high as tools/blender/kerb_slopes.py makes them. */
const MADE_HIGH_M = 0.1;
/** The lip of the kerb stays clear. */
const BELOW_KERB_M = 0.006;

export interface KerbSlopeModels {
  shapes: Map<string, THREE.BufferGeometry[]>;
  coats: Map<THREE.BufferGeometry, THREE.Material>;
}

export function readKerbSlopes(scene: THREE.Object3D): KerbSlopeModels {
  const models: KerbSlopeModels = { shapes: new Map(), coats: new Map() };
  const seen = new Set<THREE.Material>();
  scene.updateMatrixWorld(true);
  scene.traverse((node) => {
    if (!(node instanceof THREE.Mesh)) return;
    const shape = (node.geometry as THREE.BufferGeometry).applyMatrix4(node.matrixWorld).rotateX(Math.PI / 2);
    const coat = node.material as THREE.MeshStandardMaterial;
    if (!seen.has(coat)) {
      seen.add(coat);
      if (coat.map !== null) coat.map.anisotropy = 8;
      weathered(coat, "slope");
      drawnFirstAs(coat, new THREE.MeshLambertMaterial({ map: coat.map, side: coat.side }));
    }
    models.shapes.set(node.name, [shape]);
    models.coats.set(shape, coat);
  });
  return models;
}

export async function loadKerbSlopes(): Promise<KerbSlopeModels> {
  try {
    return readKerbSlopes(await loadGltfScene(kerbSlopesUrl));
  } catch (error) {
    console.warn("[road] kerb slopes unavailable:", error);
    return { shapes: new Map(), coats: new Map() };
  }
}

export const drawnSlopes = ({ shapes, coats }: KerbSlopeModels): ServiceParts => new ServiceParts(shapes, SEEN_M, coats);

export function slopePart({ key, kind, at: [x, y, z], inward, dropM, offM, turnRad, rise, lean }: KerbSlope): PlacedPart {
  const way = new THREE.Vector2(...inward).rotateAround(new THREE.Vector2(), turnRad);
  const out = new THREE.Vector3(way.x, way.y, lean).normalize();
  const up = out.clone().cross(new THREE.Vector3(-way.y, way.x, rise)).normalize();
  return {
    key, kind, scale: [1, 1, (dropM - BELOW_KERB_M) / MADE_HIGH_M],
    pose: new Float64Array([x + inward[0] * offM, y + inward[1] * offM, z - dropM, ...out, up.x, up.y, up.z])
  };
}

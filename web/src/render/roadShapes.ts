import * as THREE from "three";
import type { RoadRunShapeInput, RoadSurfaceStyle } from "../road_templates";
import { loadGltfScene } from "./modelAssets";
import roadShapesUrl from "../assets/road/road_shapes.glb?url";

/** The shapes a scene holds, with z up again and uv0 counted from the first corner. */
export function readRoadShapes(scene: THREE.Object3D): RoadRunShapeInput[] {
  const shapes: RoadRunShapeInput[] = [];
  scene.updateMatrixWorld(true);
  scene.traverse((node) => {
    const { road_surface: surface, length_m: lengthM, rounding_m: roundingM, contour } = node.userData;
    if (!(node instanceof THREE.Mesh) || typeof surface !== "string") return;
    const geometry = node.geometry as THREE.BufferGeometry;
    const position = geometry.getAttribute("position");
    const normal = geometry.getAttribute("normal");
    const uv = geometry.getAttribute("uv");
    const upright = (at: THREE.BufferAttribute | THREE.InterleavedBufferAttribute): number[] =>
      Array.from({ length: at.count }, (_, index) => [at.getX(index), -at.getZ(index), at.getY(index)]).flat();
    shapes.push({
      name: node.name,
      material: surface as RoadSurfaceStyle,
      lengthM,
      roundingM,
      contour: (JSON.parse(contour) as number[][]).map(([lateralM, heightM]) => ({ lateralM, heightM })),
      vertices: upright(position),
      normals: upright(normal),
      uv0: Array.from({ length: uv.count }, (_, index) => [uv.getX(index), 1 - uv.getY(index)]).flat(),
      indices: Array.from(geometry.index!.array)
    });
  });
  return shapes;
}

/** Without them the road keeps its swept faces. */
export async function loadRoadShapes(): Promise<RoadRunShapeInput[]> {
  try {
    return readRoadShapes(await loadGltfScene(roadShapesUrl));
  } catch (error) {
    console.warn("[road] shapes unavailable:", error);
    return [];
  }
}

import * as THREE from "three";

const ASKED_AGAIN_MS = 10;

interface Program { isReady(): boolean }

/** As compileAsync() of three.js, which waits for ever where a material has been disposed of meanwhile. */
export async function compiled(
  renderer: Pick<THREE.WebGLRenderer, "compile" | "properties">, things: THREE.Object3D, camera: THREE.Camera, litBy: THREE.Scene | null = null
): Promise<void> {
  const waiting = new Set(renderer.compile(things, camera, litBy) as unknown as Set<THREE.Material>);
  for (;;) {
    for (const material of waiting) {
      const program = (renderer.properties.get(material) as { currentProgram?: Program }).currentProgram;
      if (program === undefined || program.isReady()) waiting.delete(material);
    }
    if (waiting.size === 0) return;
    await new Promise((resolve) => setTimeout(resolve, ASKED_AGAIN_MS));
  }
}

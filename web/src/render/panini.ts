import * as THREE from "three";
import { FullScreenQuad, Pass } from "three/examples/jsm/postprocessing/Pass.js";

// The view goes onto a cylinder and from there, seen from its far side, onto
// the picture. Both ways the whole point is scaled by one factor, which depends
// only on how far to the side it lies.
const stretchOf = (tanAcross: number): number => (1 + Math.hypot(1, tanAcross)) / 2;

/** Tangent of the angle to the side edges of the picture. */
export function tanToEdge(camera: THREE.PerspectiveCamera): number {
  return Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2) * camera.aspect;
}

/** From where a point is seen to where the camera drew it, both from -1 to 1. */
export function toDrawn(seen: THREE.Vector2, tanEdge: number): THREE.Vector2 {
  const edge = stretchOf(tanEdge);
  const across = (seen.x * tanEdge) / edge;
  const stretch = 4 / (4 - across * across);
  return new THREE.Vector2(seen.x * stretch / edge, seen.y * stretch / edge);
}

/** The other way round. */
export function toSeen(drawn: THREE.Vector2, tanEdge: number): THREE.Vector2 {
  return drawn.clone().multiplyScalar(stretchOf(tanEdge) / stretchOf(drawn.x * tanEdge));
}

/** Bends the finished picture, so that what is at its sides is no wider than it looks. */
export class PaniniPass extends Pass {
  private readonly quad: FullScreenQuad;
  private readonly material = new THREE.ShaderMaterial({
    uniforms: { tDrawn: { value: null as THREE.Texture | null }, uTanEdge: { value: 1 } },
    vertexShader: "varying vec2 vAt; void main() { vAt = uv * 2.0 - 1.0; gl_Position = vec4(position.xy, 0.0, 1.0); }",
    fragmentShader: /* glsl */ `
      uniform sampler2D tDrawn;
      uniform float uTanEdge;
      varying vec2 vAt;
      // The middle is drawn larger than it was, and plain filtering would blur it.
      vec3 sharp(vec2 uv) {
        vec2 size = vec2(textureSize(tDrawn, 0));
        vec2 at = uv * size - 0.5;
        vec2 f = fract(at);
        vec2 cell = floor(at) + 0.5;
        vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
        vec2 w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
        vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));
        vec2 w3 = f * f * (-0.5 + 0.5 * f);
        vec2 middle = w1 + w2;
        vec2 a = (cell - 1.0) / size;
        vec2 b = (cell + w2 / middle) / size;
        vec2 c = (cell + 2.0) / size;
        vec4 sum = vec4(0.0);
        sum += vec4(texture2D(tDrawn, vec2(b.x, a.y)).rgb, 1.0) * middle.x * w0.y;
        sum += vec4(texture2D(tDrawn, vec2(a.x, b.y)).rgb, 1.0) * w0.x * middle.y;
        sum += vec4(texture2D(tDrawn, b).rgb, 1.0) * middle.x * middle.y;
        sum += vec4(texture2D(tDrawn, vec2(c.x, b.y)).rgb, 1.0) * w3.x * middle.y;
        sum += vec4(texture2D(tDrawn, vec2(b.x, c.y)).rgb, 1.0) * middle.x * w3.y;
        return clamp(sum.rgb / sum.a, 0.0, 1.0);
      }
      void main() {
        float edge = 0.5 * (1.0 + sqrt(1.0 + uTanEdge * uTanEdge));
        float across = vAt.x * uTanEdge / edge;
        vec2 drawn = vAt * 4.0 / ((4.0 - across * across) * edge);
        gl_FragColor = vec4(sharp(0.5 + 0.5 * drawn), 1.0);
      }`,
    depthTest: false,
    depthWrite: false,
    toneMapped: false
  });

  constructor(private readonly camera: THREE.PerspectiveCamera) {
    super();
    this.quad = new FullScreenQuad(this.material);
  }

  render(renderer: THREE.WebGLRenderer, written: THREE.WebGLRenderTarget, drawn: THREE.WebGLRenderTarget): void {
    this.material.uniforms.tDrawn.value = drawn.texture;
    this.material.uniforms.uTanEdge.value = tanToEdge(this.camera);
    renderer.setRenderTarget(this.renderToScreen ? null : written);
    this.quad.render(renderer);
  }

  dispose(): void {
    this.material.dispose();
    this.quad.dispose();
  }
}

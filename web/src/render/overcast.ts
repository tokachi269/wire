import * as THREE from "three";
import { EffectComposer } from "three/examples/jsm/postprocessing/EffectComposer.js";
import { GTAOPass } from "three/examples/jsm/postprocessing/GTAOPass.js";
import { OutputPass } from "three/examples/jsm/postprocessing/OutputPass.js";
import { RenderPass } from "three/examples/jsm/postprocessing/RenderPass.js";
import { THIN_LAYER } from "./thinWire";
import { NOISE_GLSL } from "./weathering";

const HAZE = new THREE.Color(0.68, 0.735, 0.81);
// Light mist: about two and a half kilometres can be seen.
const HAZE_PER_M = 0.0015;

// Air scatters blue first, so things turn blue with distance before they fade.
THREE.ShaderChunk.fog_fragment = /* glsl */ `
#ifdef USE_FOG
  vec3 throughAir = exp(-fogDensity * vFogDepth * vec3(0.82, 1.0, 1.24));
  gl_FragColor.rgb = mix(fogColor, gl_FragColor.rgb, throughAir);
#endif`;
const SKY_CUBE_PX = 1024;
const SHADOW_HALF_M = 48;
const SHADOW_MAP_PX = 2048;
const SUN_FROM = new THREE.Vector3(-14, -20, 60);

const skyVertex = /* glsl */ `
varying vec3 vDirection;
void main() {
  vDirection = position;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}`;

const skyFragment = /* glsl */ `
varying vec3 vDirection;
uniform vec3 uHaze;
${NOISE_GLSL}
float ridge(float bearing, float waves, float seed) {
  vec2 round = vec2(cos(bearing), sin(bearing)) * waves + seed;
  return layeredNoise(round);
}
void main() {
  vec3 direction = normalize(vDirection);
  float up = max(direction.z, 0.0);
  // Seen as a flat sheet of cloud, so that it crowds together far away.
  vec2 sheet = direction.xy / (up + 0.18);
  vec2 drift = vec2(layeredNoise(sheet * 0.7 + 3.1), layeredNoise(sheet * 0.7 + 17.7)) - 0.5;
  float broad = layeredNoise(sheet * 0.55 + drift * 1.3 + 41.0);
  float billow = layeredNoise(sheet * 1.7 + drift * 2.2 + 9.0);
  float thin = smoothstep(0.3, 0.72, broad * 0.62 + billow * 0.38);
  vec3 cloud = mix(vec3(0.82, 0.865, 0.925), vec3(1.12, 1.14, 1.16), thin);
  // An overcast sky is brightest overhead (CIE), less so where haze lifts the edge.
  cloud *= mix(0.86, 1.06, up);
  vec3 sky = mix(uHaze, cloud, smoothstep(0.0, 0.32, up));
  float bearing = atan(direction.y, direction.x);
  float far = 0.022 + 0.055 * ridge(bearing, 2.2, 5.0);
  float near = 0.004 + 0.045 * ridge(bearing, 3.4, 23.0);
  // Mist lies at the foot of the hills.
  float lifted = smoothstep(0.0, 0.045, direction.z);
  sky = mix(sky, mix(uHaze, vec3(0.50, 0.59, 0.71), 0.55 + 0.25 * lifted),
            smoothstep(-0.0012, 0.0012, far - direction.z));
  sky = mix(sky, mix(uHaze, vec3(0.36, 0.45, 0.56), 0.62 + 0.28 * lifted),
            smoothstep(-0.0012, 0.0012, near - direction.z));
  vec3 land = vec3(0.13, 0.135, 0.11);
  gl_FragColor = vec4(mix(land, sky, smoothstep(-0.12, -0.03, direction.z)), 1.0);
}`;

/** The light of a bright overcast day: a sky, its light on things, and the dark it leaves in corners. */
export class Overcast {
  private readonly sun = new THREE.DirectionalLight(0xfffaf2, 0.7);
  private readonly skyTarget = new THREE.WebGLCubeRenderTarget(SKY_CUBE_PX, {
    type: THREE.HalfFloatType, generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter
  });
  private readonly environment: THREE.WebGLRenderTarget;
  private readonly composer: EffectComposer;
  private readonly corners: GTAOPass;

  constructor(
    private readonly renderer: THREE.WebGLRenderer,
    scene: THREE.Scene,
    camera: THREE.PerspectiveCamera
  ) {
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.NeutralToneMapping;
    renderer.toneMappingExposure = 0.92;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;

    const sky = new THREE.Scene();
    const dome = new THREE.Mesh(
      new THREE.SphereGeometry(10, 48, 32),
      new THREE.ShaderMaterial({
        vertexShader: skyVertex,
        fragmentShader: skyFragment,
        uniforms: { uHaze: { value: HAZE } },
        side: THREE.BackSide,
        depthWrite: false,
        toneMapped: false
      })
    );
    sky.add(dome);
    new THREE.CubeCamera(0.1, 100, this.skyTarget).update(renderer, sky);
    const prefilter = new THREE.PMREMGenerator(renderer);
    this.environment = prefilter.fromScene(sky, 0, 0.1, 100);
    prefilter.dispose();
    dome.geometry.dispose();
    dome.material.dispose();

    scene.background = this.skyTarget.texture;
    scene.environment = this.environment.texture;
    scene.environmentIntensity = 1.12;
    scene.fog = new THREE.FogExp2(HAZE, HAZE_PER_M);

    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(SHADOW_MAP_PX, SHADOW_MAP_PX);
    this.sun.shadow.radius = 7;
    this.sun.shadow.normalBias = 0.05;
    this.sun.shadow.bias = -0.0004;
    const reach = this.sun.shadow.camera;
    reach.near = 1;
    reach.far = 160;
    reach.left = reach.bottom = -SHADOW_HALF_M;
    reach.right = reach.top = SHADOW_HALF_M;
    scene.add(this.sun, this.sun.target);

    this.composer = new EffectComposer(renderer, new THREE.WebGLRenderTarget(1, 1, {
      type: THREE.HalfFloatType, samples: 4
    }));
    this.corners = new GTAOPass(scene, camera, 1, 1);
    this.corners.updateGtaoMaterial({ radius: 1.1, distanceExponent: 1.4, thickness: 1.2, scale: 1.25, samples: 16 });
    this.corners.updatePdMaterial({ lumaPhi: 10, depthPhi: 2, normalPhi: 3, radius: 5, rings: 2, samples: 12 });
    const darkenCorners = this.corners.render.bind(this.corners);
    this.corners.render = (...pass) => {
      camera.layers.disable(THIN_LAYER);
      darkenCorners(...pass);
      camera.layers.enable(THIN_LAYER);
    };
    camera.layers.enable(THIN_LAYER);
    this.composer.addPass(new RenderPass(scene, camera));
    this.composer.addPass(this.corners);
    this.composer.addPass(new OutputPass());
  }

  setSize(width: number, height: number): void {
    this.composer.setPixelRatio(this.renderer.getPixelRatio());
    this.composer.setSize(width, height);
  }

  render(lookingAt: THREE.Vector3): void {
    // Whole texels only, or the edges of shadows crawl while the view moves.
    const step = (2 * SHADOW_HALF_M) / SHADOW_MAP_PX * 16;
    this.sun.target.position.set(
      Math.round(lookingAt.x / step) * step,
      Math.round(lookingAt.y / step) * step,
      Math.round(lookingAt.z / step) * step
    );
    this.sun.position.copy(this.sun.target.position).add(SUN_FROM);
    this.composer.render();
  }

  dispose(): void {
    for (const pass of this.composer.passes) pass.dispose();
    this.composer.dispose();
    this.skyTarget.dispose();
    this.environment.dispose();
    this.sun.dispose();
  }
}

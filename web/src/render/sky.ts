import * as THREE from "three";
import { EffectComposer } from "three/examples/jsm/postprocessing/EffectComposer.js";
import { GTAOPass } from "three/examples/jsm/postprocessing/GTAOPass.js";
import { OutputPass } from "three/examples/jsm/postprocessing/OutputPass.js";
import { PaniniPass } from "./panini";
import { FullScreenQuad, Pass } from "three/examples/jsm/postprocessing/Pass.js";
import { RenderPass } from "three/examples/jsm/postprocessing/RenderPass.js";
import { clearSky, dustPerKm, type Light, type Weather } from "../daylight";
import { SHADOW_MAP_PX, shadowSquares, type ShadowSquare } from "./shadowMap";
import { oneForEachShader, ShaderLine } from "./shaderLine";
import { compiled } from "./compiled";
import { setPlainSkylight, StandIns } from "./standIns";
import { THIN_LAYER } from "./thinWire";
import { NOISE_GLSL, NOISE_LAYERS } from "./weathering";

// Under a whole deck of cloud, a little hazy: eight kilometres can be seen.
const CLOUDED_HAZE = new THREE.Color(0.68, 0.735, 0.81);
const CLOUDED_HAZE_PER_M = 0.0005;
const CLOUDED_SUN = new THREE.Color(0xfffaf2).multiplyScalar(0.7);
const CLOUDED_SUN_FROM = new THREE.Vector3(-14, -20, 60).normalize();
// What falls on level ground, once the camera has set its exposure.
const CLOUDED_LEVEL = 4.3;
const FAIR_LEVEL = 6.0;
// Cameras take sunlight as white, nearly, which leaves shade and sky blue.
const BALANCED = 0.72;
// They deepen its blue as well.
const DEEPENED = 1.3;
// Shade in a street is lit by sunny walls and ground as well as by the sky.
const THROWN_BACK = 0.45;
const THROWN_BACK_BY = new THREE.Color(1.22, 1.1, 0.96);
// Walls and ground alike, for want of a direction.
const PLAIN_SEES_OF_SKY = 0.95;
// Dusk is let go dark: a camera only makes up for so much.
const LEAST_LIGHT = 0.16;
const FAR_HILLS_KM = 16;
const NEAR_HILLS_KM = 8;
const SKY_COLUMNS = 96;
const SKY_ROWS = 40;

// Air scatters blue first, so things turn blue with distance before they fade.
THREE.ShaderChunk.fog_fragment = /* glsl */ `
#ifdef USE_FOG
  vec3 throughAir = exp(-fogDensity * vFogDepth * vec3(0.82, 1.0, 1.24));
  gl_FragColor.rgb = mix(fogColor, gl_FragColor.rgb, throughAir);
#endif`;
const SKY_CUBE_PX = 1024;
const SURROUNDINGS_PX = 256;
// Of the fine map and of the coarse one, while things come or move and when all is still.
const SHADOWS_LAST_MS = { stirred: [250, 1000], still: [3000, 9000] };
const STIRRED_MS = 1500;
/** A view that swings round leaves its maps behind at every frame, and to draw them takes as long as the view. */
const SHADOWS_APART_MS = [120, 400];

const skyVertex = /* glsl */ `
varying vec3 vDirection;
void main() {
  vDirection = position;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}`;

const skyFragment = /* glsl */ `
varying vec3 vDirection;
uniform vec3 uHaze;
uniform sampler2D uClear;
uniform vec3 uSun;
uniform vec3 uGround;
uniform float uCloud;
uniform float uVeiled;
uniform float uCloudLight;
uniform float uDisc;
uniform vec3 uThrownBack;
uniform vec2 uHillsLeft;
${NOISE_GLSL}
void main() {
  vec3 direction = normalize(vDirection);
  float up = max(direction.z, 0.0);
  // Seen as a flat sheet of cloud, so that it crowds together far away.
  vec2 sheet = direction.xy / (up + 0.18);
  // Heaps have a hard edge above and spread toward the horizon, where they are seen from the side.
  vec2 field = direction.xy / (up + 0.30);
  float bearing = atan(direction.y, direction.x);
  vec2 round = vec2(cos(bearing), sin(bearing));
  vec2 drift = vec2(0.0);
  float broad = 0.0, billow = 0.0, heaps = 0.0, far = 0.022, near = 0.004;
  // Written out one after the other, Direct3D translates the noise nine times. It must not know how often this runs.
  int noises = uNoiseLayers > 0 ? 9 : 0;
  for (int noise = 0; noise < noises; noise++) {
    vec2 where = noise == 0 ? sheet * 0.7 + 3.1
      : noise == 1 ? sheet * 0.7 + 17.7
      : noise == 2 ? sheet * 0.55 + drift * 1.3 + 41.0
      : noise == 3 ? sheet * 1.7 + drift * 2.2 + 9.0
      : noise == 4 ? field * 1.15 + 23.0
      : noise == 5 ? field * 3.9 + drift + 57.0
      : noise == 6 ? field * 11.0 + drift * 2.0 + 5.0
      : noise == 7 ? round * 2.2 + 5.0 : round * 3.4 + 23.0;
    float found = layeredNoise(where);
    if (noise == 0) drift.x = found - 0.5;
    else if (noise == 1) drift.y = found - 0.5;
    else if (noise == 2) broad = found;
    else if (noise == 3) billow = found;
    else if (noise < 7) heaps += found * (noise == 4 ? 0.60 : noise == 5 ? 0.27 : 0.13);
    else if (noise == 7) far += 0.055 * found;
    else near += 0.045 * found;
  }
  float thin = smoothstep(0.3, 0.72, broad * 0.62 + billow * 0.38);
  vec3 cloud = mix(vec3(0.82, 0.865, 0.925), vec3(1.12, 1.14, 1.16), thin);
  // An overcast sky is brightest overhead (CIE), less so where haze lifts the edge.
  cloud *= mix(0.86, 1.06, up);
  vec2 clearAt = vec2(bearing / 6.2831853, sqrt(up) * (1.0 - 1.0 / ${SKY_ROWS}.0) + 0.5 / ${SKY_ROWS}.0);
  vec3 clear = texture2D(uClear, clearAt).rgb;
  vec3 low = mix(texture2D(uClear, vec2(clearAt.x, 1.0 / ${SKY_ROWS}.0)).rgb, uHaze, uVeiled);
  float body = broad * 0.62 + billow * 0.38;
  float least = mix(0.72, 0.30, uCloud);
  float covered = smoothstep(least, least + 0.07, heaps);
  float wisps = 0.35 * smoothstep(0.50, 0.75, body) * uCloud;
  // Fair weather clouds are white where thick, and let the sky through at their edges.
  vec3 heap = mix(vec3(1.0), vec3(0.62, 0.67, 0.76), smoothstep(least + 0.08, least + 0.26, heaps)) * uCloudLight;
  float glare = max(dot(direction, uSun), 0.0);
  heap *= 1.0 + 0.35 * pow(glare, 12.0);
  // The lens spreads the sun well past its half degree.
  float away = acos(min(glare, 1.0));
  clear += uDisc * (1.0 - 0.9 * covered) * vec3(1.0, 0.99, 0.96)
    * (30.0 * smoothstep(0.0062, 0.0046, away) + 2.2 * exp(-away * 60.0) + 0.35 * exp(-away * 9.0));
  vec3 fair = mix(clear, heap, max(0.94 * covered, wisps) * smoothstep(0.01, 0.16, up));
  vec3 sky = mix(fair, mix(uHaze, cloud, smoothstep(0.0, 0.32, up)), uVeiled);
  // Mist lies at the foot of the hills.
  float lifted = smoothstep(0.0, 0.045, direction.z);
  sky = mix(sky, low * mix(vec3(1.0), vec3(0.735, 0.803, 0.877), (0.55 + 0.25 * lifted) * uHillsLeft.x),
            smoothstep(-0.0012, 0.0012, far - direction.z));
  sky = mix(sky, low * mix(vec3(1.0), vec3(0.529, 0.612, 0.691), (0.62 + 0.28 * lifted) * uHillsLeft.y),
            smoothstep(-0.0012, 0.0012, near - direction.z));
  sky = mix(sky, dot(sky, vec3(0.2126, 0.7152, 0.0722)) * uThrownBack, ${THROWN_BACK} * (1.0 - uDisc));
  // Broken up by less than one step of the screen, or the smooth sky shows bands.
  sky *= 1.0 + 0.012 * (hash21(gl_FragCoord.xy) - 0.5);
  gl_FragColor = vec4(mix(uGround, sky, smoothstep(-0.12, -0.03, direction.z)), 1.0);
}`;

/** The clear part of the sky, by bearing and by the square root of the rise. */
function clearSkyTexture(seen: (direction: [number, number, number]) => Light, scale: THREE.Color): THREE.DataTexture {
  const texels = new Uint16Array(SKY_COLUMNS * SKY_ROWS * 4);
  for (let row = 0; row < SKY_ROWS; row += 1) {
    const rise = (row / (SKY_ROWS - 1)) ** 2;
    const flat = Math.sqrt(1 - rise * rise);
    for (let column = 0; column < SKY_COLUMNS; column += 1) {
      const bearing = (2 * Math.PI * (column + 0.5)) / SKY_COLUMNS;
      const light = new THREE.Color(...seen([Math.cos(bearing) * flat, Math.sin(bearing) * flat, rise])).multiply(scale);
      const grey = 0.2126 * light.r + 0.7152 * light.g + 0.0722 * light.b;
      const at = (row * SKY_COLUMNS + column) * 4;
      [light.r, light.g, light.b].forEach((value, channel) => {
        texels[at + channel] = THREE.DataUtils.toHalfFloat(Math.max(0, grey + (value - grey) * DEEPENED));
      });
      texels[at + 3] = THREE.DataUtils.toHalfFloat(1);
    }
  }
  const texture = new THREE.DataTexture(texels, SKY_COLUMNS, SKY_ROWS, THREE.RGBAFormat, THREE.HalfFloatType);
  texture.wrapS = THREE.RepeatWrapping;
  texture.minFilter = texture.magFilter = THREE.LinearFilter;
  texture.needsUpdate = true;
  return texture;
}

/** Hands on the depth that is drawn already, so that the corners do not draw every thing again. */
class DepthPass extends Pass {
  constructor(private readonly corners: GTAOPass) {
    super();
    this.needsSwap = false;
  }

  render(_renderer: THREE.WebGLRenderer, _written: THREE.WebGLRenderTarget, drawn: THREE.WebGLRenderTarget): void {
    // The two targets change places from frame to frame.
    for (const { uniforms } of [this.corners.gtaoMaterial, this.corners.pdMaterial]) uniforms.tDepth.value = drawn.depthTexture;
  }
}

/**
 * Draws thin things once the corners are dark, or the dark behind a wire would lie over it. The dark is laid
 * over the picture in the same go: each go copies the whole picture once more, which on a fine screen or
 * a phone takes as long as much of the town.
 */
class ThinPass extends Pass {
  private readonly dark: THREE.Mesh;

  constructor(
    private readonly scene: THREE.Scene,
    private readonly camera: THREE.Camera,
    private readonly corners: GTAOPass
  ) {
    super();
    this.needsSwap = false;
    this.dark = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), corners.blendMaterial);
    this.dark.layers.set(THIN_LAYER);
    this.dark.frustumCulled = false;
    this.dark.renderOrder = -Infinity;
  }

  render(renderer: THREE.WebGLRenderer, _written: THREE.WebGLRenderTarget, drawn: THREE.WebGLRenderTarget): void {
    const { scene, camera } = this;
    const { background } = scene;
    const { autoClear } = renderer;
    const { mask } = camera.layers;
    if (this.corners.enabled) scene.add(this.dark);
    renderer.autoClear = false;
    renderer.setRenderTarget(drawn);
    // Where things lie is asked of what stands behind the wires.
    drawn.resolveDepthBuffer = false;
    scene.background = null;
    camera.layers.set(THIN_LAYER);
    // Everything has been put in its place for the picture that this is drawn over.
    scene.matrixWorldAutoUpdate = false;
    renderer.render(scene, camera);
    scene.matrixWorldAutoUpdate = true;
    camera.layers.mask = mask;
    scene.background = background;
    drawn.resolveDepthBuffer = true;
    renderer.autoClear = autoClear;
    scene.remove(this.dark);
  }

  dispose(): void {
    this.dark.geometry.dispose();
  }
}

/** Reads how far away one point of the picture is that was drawn last. */
class DepthProbe {
  private readonly point = new THREE.ShaderMaterial({
    uniforms: { uDepth: { value: null }, uAt: { value: new THREE.Vector2() } },
    vertexShader: "void main() { gl_Position = vec4(position.xy, 0.0, 1.0); }",
    fragmentShader: `uniform highp sampler2D uDepth; uniform vec2 uAt;
      void main() {
        vec3 parts = fract(texture2D(uDepth, uAt).r * 0.9999999 * vec3(1.0, 256.0, 65536.0));
        gl_FragColor = vec4(floor(parts * 256.0) / 255.0, 1.0);
      }`,
    depthTest: false,
    depthWrite: false
  });
  private readonly quad = new FullScreenQuad(this.point);
  private readonly target = new THREE.WebGLRenderTarget(1, 1, { depthBuffer: false });
  private readonly read = new Uint8Array(4);

  constructor(private readonly renderer: THREE.WebGLRenderer) {}

  /** From 0 to 1, of which 1 is the sky. */
  at(depth: THREE.Texture, x: number, y: number): number {
    this.point.uniforms.uDepth.value = depth;
    this.point.uniforms.uAt.value.set(x * 0.5 + 0.5, y * 0.5 + 0.5);
    const before = this.renderer.getRenderTarget();
    this.renderer.setRenderTarget(this.target);
    this.quad.render(this.renderer);
    this.renderer.readRenderTargetPixels(this.target, 0, 0, 1, 1, this.read);
    this.renderer.setRenderTarget(before);
    return (this.read[0] + this.read[1] / 256 + this.read[2] / 65536) / 256;
  }

  dispose(): void {
    this.point.dispose();
    this.quad.dispose();
    this.target.dispose();
  }
}

/**
 * A depth belongs to the middle of its point of the picture. Taken for another place in it, level ground
 * seemed shut in wherever the corners looked less than a point away: a dark band across the view from above.
 */
export function onPoints(corners: string): string {
  const swap = (source: string, from: string, to: string) => {
    if (!source.includes(from)) throw new Error(`The corner shader of three.js has no "${from}"`);
    return source.replaceAll(from, to);
  };
  let source = swap(corners, "float getDepth(const vec2 uv)",
    "vec2 onPoint(const vec2 uv) {\n\tvec2 size = vec2(textureSize(tDepth, 0));\n\treturn (floor(uv * size) + 0.5) / size;\n}\n\nfloat getDepth(const vec2 uv)");
  source = swap(source, "sampleClipPos.xy / sampleClipPos.w * 0.5 + 0.5;", "onPoint(sampleClipPos.xy / sampleClipPos.w * 0.5 + 0.5);");
  source = swap(source, "float depth = getDepth(vUv.xy);", "vec2 at = onPoint(vUv);\n\tfloat depth = getDepth(at);");
  source = swap(source, "getViewPosition(vUv, depth)", "getViewPosition(at, depth)");
  source = swap(source, "getViewNormal(vUv)", "getViewNormal(at)");
  return swap(source, "if (abs(viewDelta.z) < thickness)", "if (abs(viewDelta.z) < thickness && dot(viewDelta, viewDelta) > 1e-6)");
}

/** Of the points of the picture along each side, those the corners are darkened with. */
const CORNER_SHARE = 0.5;

/** What three.js blurs a picture of the surroundings with; it offers no way to have that prepared ahead. */
function blurOf(prefilter: THREE.PMREMGenerator): THREE.Mesh {
  const own = prefilter as unknown as {
    _setSize(px: number): void; _allocateTargets(): THREE.WebGLRenderTarget; _blurMaterial: THREE.Material;
  };
  own._setSize(SURROUNDINGS_PX);
  own._allocateTargets().dispose();
  return new THREE.Mesh(new THREE.PlaneGeometry(), own._blurMaterial);
}

/** When the card has done all it was asked for up to now. */
async function cardDone(gl: WebGL2RenderingContext): Promise<void> {
  const mark = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
  if (mark === null) return;
  gl.flush();
  while (!gl.isContextLost() && gl.getSyncParameter(mark, gl.SYNC_STATUS) !== gl.SIGNALED) await new Promise((resolve) => setTimeout(resolve, 15));
  gl.deleteSync(mark);
}

/** The light of one day: a sky, its light on things, and the dark it leaves in corners. */
export class Daylight {
  private readonly sun = new THREE.DirectionalLight();
  // Lights nothing: it carries the coarse shadow map of the sun.
  private readonly farSun = new THREE.DirectionalLight(0xffffff, 0);
  private readonly sunFrom = new THREE.Vector3();
  private readonly fog = new THREE.FogExp2(0xffffff, 0);
  private readonly skyTarget = new THREE.WebGLCubeRenderTarget(SKY_CUBE_PX, {
    type: THREE.HalfFloatType, generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter
  });
  private environment: THREE.WebGLRenderTarget | null = null;
  /** Which of several weathers chosen one after the other is the last. */
  private turn = 0;
  private asked: Promise<unknown> = Promise.resolve();
  private readonly composer: EffectComposer;
  private readonly corners: GTAOPass;
  private readonly output = new OutputPass();
  private readonly panini: PaniniPass;
  private readonly standIns = new StandIns();
  /** Nothing where shaders are made beside all else. */
  private readonly line: ShaderLine | null;
  private readonly seenFrom = new THREE.Matrix4();
  private readonly shaded = [0, 1].map(() => ({ from: new THREE.Vector3(Infinity, 0, 0), ms: -Infinity }));
  private stirredMs = 0;
  private shapes = 0;
  private readonly probe: DepthProbe;

  constructor(
    private readonly renderer: THREE.WebGLRenderer,
    private readonly scene: THREE.Scene,
    private readonly camera: THREE.PerspectiveCamera
  ) {
    this.probe = new DepthProbe(renderer);
    this.line = renderer.extensions.has("KHR_parallel_shader_compile") ? null
      : new ShaderLine(() => new Promise(requestAnimationFrame), () => cardDone(renderer.getContext() as WebGL2RenderingContext));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.NeutralToneMapping;
    renderer.toneMappingExposure = 0.92;
    renderer.shadowMap.enabled = true;
    // Once a frame, not once for every pass that draws the scene.
    renderer.shadowMap.autoUpdate = false;
    renderer.shadowMap.type = THREE.PCFShadowMap;

    scene.background = this.fog.color;
    scene.fog = this.fog;
    for (const light of [this.sun, this.farSun]) {
      light.castShadow = true;
      light.shadow.mapSize.set(SHADOW_MAP_PX, SHADOW_MAP_PX);
      light.shadow.autoUpdate = false;
      light.layers.enable(THIN_LAYER);
      scene.add(light, light.target);
      // A shadow is cast by what the camera sees, and this camera sees thin things only in their own pass.
      const { shadow } = light;
      const place = shadow.updateMatrices.bind(shadow);
      shadow.updateMatrices = (of) => {
        place(of);
        camera.layers.enable(THIN_LAYER);
      };
    }
    scene.onAfterRender = () => camera.layers.disable(THIN_LAYER);

    this.composer = new EffectComposer(renderer, new THREE.WebGLRenderTarget(1, 1, {
      type: THREE.HalfFloatType, samples: 4, depthTexture: new THREE.DepthTexture(1, 1)
    }));
    this.corners = new GTAOPass(scene, camera, 1, 1);
    const { gtaoMaterial } = this.corners;
    gtaoMaterial.fragmentShader = onPoints(gtaoMaterial.fragmentShader);
    this.corners.output = GTAOPass.OUTPUT.Off;
    this.corners.needsSwap = false;
    this.corners.blendMaterial.vertexShader = "varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }";
    this.corners.blendMaterial.uniforms.tDiffuse.value = this.corners.pdRenderTarget.texture;
    // Among the opaque things, which are drawn first.
    this.corners.blendMaterial.transparent = false;
    this.corners.setGBuffer(this.composer.readBuffer.depthTexture!);
    this.corners.updateGtaoMaterial({ radius: 1.1, distanceExponent: 1.4, thickness: 1.2, scale: 1.25, samples: 16 });
    this.corners.updatePdMaterial({ lumaPhi: 10, depthPhi: 2, normalPhi: 3, radius: 5, rings: 2, samples: 12 });
    this.composer.addPass(new RenderPass(scene, camera));
    this.composer.addPass(new DepthPass(this.corners));
    this.corners.enabled = false;
    this.composer.addPass(this.corners);
    this.composer.addPass(new ThinPass(scene, camera, this.corners));
    // With nothing after it, both targets would only take turns, each as large as the other.
    this.output.needsSwap = false;
    this.composer.addPass(this.output);
    this.panini = new PaniniPass(camera);
    this.panini.enabled = false;
    this.composer.addPass(this.panini);
  }

  setWeather(weather: Weather): void {
    const air = clearSky(weather);
    const veiled = THREE.MathUtils.smoothstep(weather.cloud, 0.5, 1);
    const level = THREE.MathUtils.lerp(FAIR_LEVEL, CLOUDED_LEVEL, veiled);
    const green = air.beam[1] * Math.max(0, air.sun[2]) + air.skylight[1];
    const white = air.beam.map((light, channel) => light * Math.max(0, air.sun[2]) + 0.3 * air.skylight[channel] + 1e-4);
    const scale = new THREE.Color(...white.map((light) => (white[1] / light) ** BALANCED))
      .multiplyScalar(level / Math.max(green, LEAST_LIGHT));

    const beam = new THREE.Color(...air.beam).multiply(scale).lerp(CLOUDED_SUN, veiled);
    this.sun.intensity = Math.max(beam.r, beam.g, beam.b, 1e-6);
    this.sun.color.copy(beam).multiplyScalar(1 / this.sun.intensity);
    this.sunFrom.set(...air.sun).lerp(CLOUDED_SUN_FROM, veiled).normalize();
    setPlainSkylight(new THREE.Color(...air.skylight).multiply(scale)
      .lerp(new THREE.Color().setScalar(CLOUDED_LEVEL), veiled).multiplyScalar(PLAIN_SEES_OF_SKY).multiply(THROWN_BACK_BY));
    this.sun.shadow.radius = THREE.MathUtils.lerp(1.5, 7, veiled);
    this.farSun.shadow.radius = THREE.MathUtils.lerp(1, 2, veiled);

    this.fog.color.setRGB(...air.horizon).multiply(scale).lerp(CLOUDED_HAZE, veiled);
    const clearPerM = dustPerKm(weather.humidity)[1] / 1000;
    this.fog.density = clearPerM * (CLOUDED_HAZE_PER_M / clearPerM) ** veiled;

    void this.paint(weather, air, scale, level, veiled, clearPerM);
  }

  /** The picture of the sky takes longest of all lights to prepare, and until then the haze stands for it. */
  private async paint(
    weather: Weather, air: ReturnType<typeof clearSky>, scale: THREE.Color, level: number, veiled: number, clearPerM: number
  ): Promise<void> {
    const turn = ++this.turn;
    await new Promise((resolve) => setTimeout(resolve));
    if (turn !== this.turn) return;
    const clear = clearSkyTexture(air.seen, scale);
    const material = new THREE.ShaderMaterial({
      vertexShader: skyVertex,
      fragmentShader: skyFragment,
      uniforms: {
        uNoiseLayers: { value: NOISE_LAYERS },
        uHaze: { value: this.fog.color },
        uClear: { value: clear },
        uSun: { value: new THREE.Vector3(...air.sun) },
        uGround: { value: new THREE.Color(0.145, 0.139, 0.127).multiplyScalar(level / CLOUDED_LEVEL) },
        uCloud: { value: weather.cloud },
        uVeiled: { value: veiled },
        uCloudLight: { value: level / Math.PI },
        uDisc: { value: 0 },
        uThrownBack: { value: THROWN_BACK_BY },
        uHillsLeft: { value: [FAR_HILLS_KM, NEAR_HILLS_KM].map((km) =>
          THREE.MathUtils.lerp(Math.min(1, 3 * Math.exp(-clearPerM * 1000 * km)), 1, veiled)) }
      },
      side: THREE.BackSide,
      depthWrite: false,
      toneMapped: false
    });
    const dome = new THREE.Mesh(new THREE.SphereGeometry(10, 48, 32), material);
    const sky = new THREE.Scene();
    sky.add(dome);
    const prefilter = new THREE.PMREMGenerator(this.renderer);
    const blur = blurOf(prefilter);
    const needed = new THREE.Scene().add(new THREE.Mesh(dome.geometry, material), blur);
    const compile = () => {
      this.renderer.setRenderTarget(this.skyTarget);
      const ready = compiled(this.renderer, needed, this.camera);
      this.renderer.setRenderTarget(null);
      return ready;
    };
    await (this.line === null ? compile() : this.line.add(compile)).catch(() => undefined);
    // Each first use of a shader stands in line behind all that the card was asked to prepare.
    for (let asked; this.line === null && asked !== this.asked;) await (asked = this.asked);
    if (turn === this.turn) {
      this.environment?.dispose();
      this.environment = prefilter.fromScene(sky, 0, 0.1, 100, { size: SURROUNDINGS_PX });
      this.scene.environment = this.environment.texture;
      this.scene.environmentIntensity = THREE.MathUtils.lerp(1, 1.12, veiled);
      // The sun itself is a light of its own, so only the picture of the sky shows it.
      material.uniforms.uDisc.value = 1;
      new THREE.CubeCamera(0.1, 100, this.skyTarget).update(this.renderer, sky);
      this.scene.background = this.skyTarget.texture;
    }
    prefilter.dispose();
    dome.geometry.dispose();
    material.dispose();
    clear.dispose();
  }

  setPanini(on: boolean): void {
    this.panini.enabled = this.output.needsSwap = on;
  }

  setSize(width: number, height: number): void {
    this.composer.setPixelRatio(this.renderer.getPixelRatio());
    this.composer.setSize(width, height);
    // The dark of a corner has no edges of its own that as many points would show.
    this.corners.setSize(Math.ceil(width * CORNER_SHARE), Math.ceil(height * CORNER_SHARE));
  }

  /** Has the shaders of these things translated all at once and off the main thread. */
  async translate(things: THREE.Object3D, litBy: THREE.Scene = this.scene): Promise<void> {
    if (this.line !== null) return this.translateInLine(this.line, things, litBy);
    // A shader is made for the target it draws to.
    this.renderer.setRenderTarget(this.composer.readBuffer);
    const ready = compiled(this.renderer, things, this.camera, litBy);
    this.renderer.setRenderTarget(null);
    this.wait(ready);
    await this.standIns.readyAfter(ready, things);
  }

  makeShadersAfter(other: Promise<unknown>): void {
    this.line?.after(other);
  }

  private async translateInLine(line: ShaderLine, things: THREE.Object3D, litBy: THREE.Scene): Promise<void> {
    await Promise.all([...oneForEachShader(things)].map(async ([material, ways]) => {
      const made = Promise.all(ways.map((thing) => line.add(() => {
        this.renderer.setRenderTarget(this.composer.readBuffer);
        this.renderer.compile(thing, this.camera, litBy);
        this.renderer.setRenderTarget(null);
      })));
      await this.standIns.readyAfter(made, new THREE.Mesh(undefined, material));
    }));
  }

  /** Has what these things are drawn with until their own shaders are ready. */
  async translatePlainly(things: THREE.Object3D): Promise<void> {
    this.renderer.setRenderTarget(this.composer.readBuffer);
    const ready = this.standIns.during(things, () => compiled(this.renderer, things, this.camera, this.scene));
    this.renderer.setRenderTarget(null);
    this.wait(ready);
    await ready;
  }

  private wait(ready: Promise<unknown>): void {
    this.asked = Promise.allSettled([this.asked, ready]);
  }

  /** As above, for what comes after the rest of the view. */
  translateLatePlainly(things: THREE.Object3D): Promise<void> {
    this.standIns.setLate(things);
    return this.translatePlainly(things);
  }

  allTranslated(): void {
    this.standIns.allReady();
    // Its shader is made here, or the first press would wait for it.
    this.drawnAt(0, 0);
  }

  /**
   * Has the light shaders of the shadows and the passes made while no other waits in the queue:
   * these cannot be asked for ahead, and each stops the view behind all that were asked before it.
   */
  translateLight(things: THREE.Object3D): void {
    const plain = new THREE.MeshBasicMaterial({ colorWrite: false, depthWrite: false });
    this.scene.add(things);
    this.scene.overrideMaterial = plain;
    // A shader is made for a number of lights, and shadows are drawn before anything has counted them.
    this.renderer.compile(new THREE.Group(), this.camera, this.scene);
    for (const { shadow } of [this.sun, this.farSun]) shadow.needsUpdate = true;
    this.renderer.shadowMap.needsUpdate = true;
    this.composer.render();
    this.scene.overrideMaterial = null;
    this.scene.remove(things);
    plain.dispose();
  }

  async darkenCorners(): Promise<void> {
    const { gtaoMaterial, pdMaterial, blendMaterial } = this.corners;
    const quad = new THREE.PlaneGeometry(2, 2);
    const passes = new THREE.Scene();
    for (const material of [gtaoMaterial, pdMaterial]) passes.add(new THREE.Mesh(quad, material));
    await Promise.all([this.translate(passes, passes), this.translate(new THREE.Mesh(quad, blendMaterial))]);
    quad.dispose();
    this.corners.enabled = true;
  }

  render(lookingAt: THREE.Vector3): void {
    this.camera.updateMatrixWorld();
    if (this.line !== null && !this.seenFrom.equals(this.camera.matrixWorld)) {
      this.seenFrom.copy(this.camera.matrixWorld);
      this.line.moved();
    }
    // Houses come by themselves, each with shapes the card has not seen.
    const { geometries } = this.renderer.info.memory;
    if (geometries !== this.shapes) this.stir();
    this.shapes = geometries;
    const [fine, coarse] = shadowSquares(this.camera, lookingAt.z);
    // One in a frame: each draws the whole town.
    if (!this.shade(this.sun, fine, 0)) this.shade(this.farSun, coarse, 1);
    this.standIns.during(this.scene, () => this.composer.render());
  }

  /** Where that lies which is drawn at a point of the picture, each from -1 to 1; nothing for the sky. */
  drawnAt(x: number, y: number): THREE.Vector3 | null {
    const depth = this.corners.gtaoMaterial.uniforms.tDepth.value as THREE.Texture | null;
    if (depth === null || this.stirredMs === 0) return null;
    const far = this.probe.at(depth, x, y);
    return far >= 0.99999 ? null : new THREE.Vector3(x, y, far * 2 - 1).unproject(this.camera);
  }

  /** Tells that what casts shadows has changed. */
  stir(): void {
    this.stirredMs = performance.now();
  }

  private shade(light: THREE.DirectionalLight, { centre, halfM }: ShadowSquare, which: 0 | 1): boolean {
    const fromM = 40 + 1.5 * halfM;
    const now = performance.now();
    const last = this.shaded[which];
    const from = centre.clone().addScaledVector(this.sunFrom, fromM);
    const lasts = SHADOWS_LAST_MS[now - this.stirredMs < STIRRED_MS ? "stirred" : "still"][which];
    if (now - last.ms <= (last.from.equals(from) ? lasts : SHADOWS_APART_MS[which])) return false;
    light.target.position.copy(centre);
    light.position.copy(from);
    light.target.updateMatrixWorld();
    const { shadow } = light;
    const reach = shadow.camera;
    if (reach.right !== halfM) {
      reach.near = 1;
      reach.far = 2.5 * fromM;
      reach.left = reach.bottom = -halfM;
      reach.right = reach.top = halfM;
      reach.updateProjectionMatrix();
      const texelM = 2 * halfM / SHADOW_MAP_PX;
      shadow.normalBias = Math.min(1.9 * texelM, 0.3);
      shadow.bias = -1.3 * texelM / reach.far;
    }
    shadow.needsUpdate = true;
    this.renderer.shadowMap.needsUpdate = true;
    last.ms = now;
    last.from.copy(from);
    return true;
  }

  dispose(): void {
    this.turn += 1;
    for (const pass of this.composer.passes) pass.dispose();
    this.composer.dispose();
    this.probe.dispose();
    this.skyTarget.dispose();
    this.environment?.dispose();
    this.sun.dispose();
    this.farSun.dispose();
  }
}

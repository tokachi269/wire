import * as THREE from "three";
import { Line2 } from "three/examples/jsm/lines/Line2.js";
import { LineGeometry } from "three/examples/jsm/lines/LineGeometry.js";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import { LineSegments2 } from "three/examples/jsm/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/examples/jsm/lines/LineSegmentsGeometry.js";
import { THIN_LAYER } from "./thinWire";

/** What is being drawn, what the pointer has hold of, what goes, and what is already there. */
export const GUIDE_COLORS = { draft: 0x5fe0ff, hold: 0xffb52e, remove: 0xff4a2b, laid: 0x4fbcd6 } as const;

// Pale roads and dark ground both swallow a line that has no edge of its own.
const CASING = 0x0b1a22;
const CASING_PX = 1.5;

export interface LineLook {
  color: number;
  widthPx?: number;
  opacity?: number;
  order?: number;
}

function lineMaterial(color: number, linewidth: number, opacity: number): LineMaterial {
  return new LineMaterial({ color, linewidth, opacity, transparent: true, depthTest: false, depthWrite: false });
}

function materialPair({ color, widthPx = 3, opacity = 1 }: LineLook): [LineMaterial, LineMaterial] {
  return [lineMaterial(CASING, widthPx + 2 * CASING_PX, 0.5 * opacity), lineMaterial(color, widthPx, opacity)];
}

function overlay<T extends THREE.Object3D>(object: T, order: number): T {
  object.renderOrder = order;
  object.frustumCulled = false;
  object.layers.set(THIN_LAYER);
  return object;
}

/** A line as wide on screen from afar as from near by. */
export function guideLine(positions: ArrayLike<number>, look: LineLook): THREE.Group {
  const group = new THREE.Group();
  materialPair(look).forEach((material, index) => {
    const geometry = new LineGeometry();
    geometry.setPositions(Float32Array.from(positions));
    group.add(overlay(new Line2(geometry, material), (look.order ?? 40) + index));
  });
  return group;
}

/** Moves a line made by `guideLine` that keeps its number of points. */
export function moveGuideLine(line: THREE.Group, positions: ArrayLike<number>): void {
  for (const child of line.children) {
    const start = (child as Line2).geometry.getAttribute("instanceStart") as THREE.InterleavedBufferAttribute;
    const array = start.data.array;
    for (let segment = 0; segment * 6 < array.length; segment += 1) {
      for (let axis = 0; axis < 6; axis += 1) array[segment * 6 + axis] = positions[segment * 3 + axis];
    }
    start.data.needsUpdate = true;
  }
}

export interface DotLook {
  color: number;
  /** Across, and no larger or smaller than this wherever it is seen from. */
  sizePx: [number, number];
  sizeM?: number;
  /** An open ring rather than a filled dot. */
  ring?: boolean;
  order?: number;
}

function dotMaterial(look: DotLook): THREE.ShaderMaterial {
  return new THREE.ShaderMaterial({
    uniforms: {
      uColor: { value: new THREE.Color(look.color) },
      uCasing: { value: new THREE.Color(CASING) },
      uSizePx: { value: new THREE.Vector2(...look.sizePx) },
      uSizeM: { value: look.sizeM ?? 1 },
      uRing: { value: look.ring === true ? 1 : 0 },
      uHeightPx: { value: 1 },
      uPixelRatio: { value: 1 }
    },
    vertexShader: `
      uniform vec2 uSizePx;
      uniform float uSizeM, uHeightPx, uPixelRatio;
      varying float vSizePx;
      void main() {
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        vSizePx = clamp(uSizeM * projectionMatrix[1][1] * 0.5 * uHeightPx / max(0.01, gl_Position.w), uSizePx.x, uSizePx.y);
        gl_PointSize = vSizePx * uPixelRatio;
      }`,
    fragmentShader: `
      uniform vec3 uColor, uCasing;
      uniform float uRing;
      varying float vSizePx;
      void main() {
        float fromEdge = (0.5 - length(gl_PointCoord - 0.5)) * vSizePx;
        float rim = ${CASING_PX.toFixed(1)};
        float cover = smoothstep(0.0, 1.0, fromEdge);
        float inside = smoothstep(rim - 0.5, rim + 0.5, fromEdge);
        vec3 color = mix(uCasing, mix(uColor, vec3(1.0), (1.0 - uRing) * (1.0 - smoothstep(rim + 1.5, rim + 2.5, fromEdge))), inside);
        float hole = uRing * smoothstep(rim + 3.0, rim + 4.0, fromEdge);
        color = mix(color, uCasing, hole);
        cover *= mix(mix(0.6, 1.0, inside), 0.0, uRing * smoothstep(2.0 * rim + 3.0, 2.0 * rim + 4.0, fromEdge));
        if (cover < 0.01) discard;
        gl_FragColor = vec4(color, cover);
      }`,
    transparent: true, depthTest: false, depthWrite: false
  });
}

const drawingSize = new THREE.Vector2();

function dots(geometry: THREE.BufferGeometry, look: DotLook): THREE.Points {
  const material = dotMaterial(look);
  const points = overlay(new THREE.Points(geometry, material), look.order ?? 50);
  points.onBeforeRender = (renderer) => {
    material.uniforms.uHeightPx.value = renderer.getSize(drawingSize).y;
    material.uniforms.uPixelRatio.value = renderer.getPixelRatio();
    material.uniformsNeedUpdate = true;
  };
  return points;
}

/** Marks that stay large enough to see and to aim at. */
export function guideDots(positions: ArrayLike<number>, look: DotLook): THREE.Points {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(Float32Array.from(positions), 3));
  return dots(geometry, look);
}

/** The ground between two edges, tinted. */
export function guideBand(left: THREE.Vector3[], right: THREE.Vector3[], color: number, order: number): THREE.Mesh {
  const positions: number[] = [];
  const indices: number[] = [];
  left.forEach((point, index) => {
    positions.push(...point.toArray(), ...right[index].toArray());
    const at = index * 2;
    if (index > 0) indices.push(at - 2, at - 1, at, at, at - 1, at + 1);
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  return overlay(new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({
    color, transparent: true, opacity: 0.32, depthTest: false, depthWrite: false, side: THREE.DoubleSide
  })), order);
}

/** Holds things in one buffer by key, the last one filling the place of one that goes. */
class Slots {
  readonly keys: string[] = [];
  private readonly at = new Map<string, number>();
  data: Float32Array;

  constructor(private readonly each: number) {
    this.data = new Float32Array(each * 64);
  }

  /** The place written to, and whether the buffer had to grow. */
  put(key: string, values: ArrayLike<number>): { slot: number; grew: boolean } {
    let slot = this.at.get(key);
    let grew = false;
    if (slot === undefined) {
      slot = this.keys.length;
      this.keys.push(key);
      this.at.set(key, slot);
      if (this.keys.length * this.each > this.data.length) {
        const next = new Float32Array(this.data.length * 2);
        next.set(this.data);
        this.data = next;
        grew = true;
      }
    }
    this.data.set(values, slot * this.each);
    return { slot, grew };
  }

  drop(key: string): number | null {
    const slot = this.at.get(key);
    if (slot === undefined) return null;
    const last = this.keys.length - 1;
    const moved = this.keys[last];
    this.data.copyWithin(slot * this.each, last * this.each, (last + 1) * this.each);
    this.keys[slot] = moved;
    this.at.set(moved, slot);
    this.keys.pop();
    this.at.delete(key);
    return slot;
  }
}

/** Many separate lines drawn at once, each changed without touching the rest. */
export class GuideSegments {
  readonly object = new THREE.Group();
  private readonly slots = new Slots(6);
  private geometry = new LineSegmentsGeometry();

  constructor(look: LineLook) {
    materialPair(look).forEach((material, index) => {
      this.object.add(overlay(new LineSegments2(this.geometry, material), (look.order ?? 20) + index));
    });
    this.rebuild();
  }

  get count(): number {
    return this.slots.keys.length;
  }

  put(key: string, a: THREE.Vector3, b: THREE.Vector3): void {
    const { slot, grew } = this.slots.put(key, [a.x, a.y, a.z, b.x, b.y, b.z]);
    if (grew) this.rebuild();
    else this.touch(slot);
  }

  drop(key: string): void {
    const slot = this.slots.drop(key);
    if (slot !== null) this.touch(slot);
  }

  dispose(): void {
    this.geometry.dispose();
    for (const child of this.object.children) ((child as LineSegments2).material as LineMaterial).dispose();
    this.object.clear();
  }

  private rebuild(): void {
    this.geometry.dispose();
    this.geometry = new LineSegmentsGeometry();
    this.geometry.setPositions(this.slots.data);
    this.geometry.instanceCount = this.count;
    for (const child of this.object.children) (child as LineSegments2).geometry = this.geometry;
    this.object.visible = this.count > 0;
  }

  private touch(slot: number): void {
    const { data } = this.geometry.getAttribute("instanceStart") as THREE.InterleavedBufferAttribute;
    data.addUpdateRange(slot * 6, 6);
    data.needsUpdate = true;
    this.geometry.instanceCount = this.count;
    this.object.visible = this.count > 0;
  }
}

/** Many marks drawn at once, each changed without touching the rest. */
export class GuideMarks {
  readonly object: THREE.Points;
  private readonly slots = new Slots(3);

  constructor(look: DotLook) {
    this.object = dots(new THREE.BufferGeometry(), look);
    this.rebuild();
  }

  get count(): number {
    return this.slots.keys.length;
  }

  put(key: string, at: THREE.Vector3): void {
    const { slot, grew } = this.slots.put(key, [at.x, at.y, at.z]);
    if (grew) this.rebuild();
    else this.touch(slot);
  }

  drop(key: string): void {
    const slot = this.slots.drop(key);
    if (slot !== null) this.touch(slot);
  }

  dispose(): void {
    this.object.geometry.dispose();
    (this.object.material as THREE.Material).dispose();
  }

  private rebuild(): void {
    this.object.geometry.dispose();
    this.object.geometry = new THREE.BufferGeometry();
    this.object.geometry.setAttribute("position", new THREE.BufferAttribute(this.slots.data, 3));
    this.object.geometry.setDrawRange(0, this.count);
  }

  private touch(slot: number): void {
    const position = this.object.geometry.getAttribute("position") as THREE.BufferAttribute;
    position.addUpdateRange(slot * 3, 3);
    position.needsUpdate = true;
    this.object.geometry.setDrawRange(0, this.count);
  }
}

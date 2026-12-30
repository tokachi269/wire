import * as THREE from "three";
import { hash, tuft } from "./litter";

type Point = [number, number, number];

// The generator's plants have one face for every real leaf. Here a face stands
// for a few, so that a street of gardens can still be drawn.
const LEAVES_PER_FACE = { near: 2, far: 9 };
export type PlantDetail = keyof typeof LEAVES_PER_FACE;

class Growth {
  private readonly points: number[] = [];
  private readonly normals: number[] = [];
  private readonly colors: number[] = [];
  private rolled = 0;

  constructor(private readonly topic: number, private readonly perFace: number) {}

  between(from: number, to: number): number {
    return from + (to - from) * hash(this.rolled++, this.topic, 77);
  }

  leaves(centre: Point, radii: Point, count: number, size: number, color: number): void {
    const tone = new THREE.Color();
    const out = new THREE.Vector3();
    const along = new THREE.Vector3();
    const across = new THREE.Vector3();
    for (let index = 0; index < count / this.perFace; index += 1) {
      const turned = this.between(0, 2 * Math.PI);
      const up = this.between(-1, 1);
      const flat = Math.sqrt(1 - up * up);
      out.set(flat * Math.cos(turned), flat * Math.sin(turned), up);
      const deep = Math.sqrt(this.between(0.45, 1)) * (1 + 0.22 * Math.sin(5 * turned + 3 * up) * Math.sin(4 * up + turned));
      const at = [0, 1, 2].map((axis) => centre[axis] + radii[axis] * out.getComponent(axis) * deep);
      along.set(this.between(-1, 1), this.between(-1, 1), this.between(-1, 1)).addScaledVector(out, 0.5).normalize();
      across.set(this.between(-1, 1), this.between(-1, 1), this.between(-1, 1)).cross(along).normalize();
      const long = size * Math.sqrt(this.perFace) * this.between(0.55, 0.95);
      // Darker inside and below, where little light comes in.
      tone.set(color).multiplyScalar(this.between(0.6, 1.4) * (0.45 + 0.4 * deep + 0.2 * up));
      const corner = (u: number, v: number) => {
        this.points.push(...[0, 1, 2].map((axis) => at[axis] + long * (u * 0.42 * across.getComponent(axis) + v * along.getComponent(axis))));
        // Lit as the bush they make up, so that it does not glitter.
        this.normals.push(out.x, out.y, out.z + 0.35);
        this.colors.push(tone.r, tone.g, tone.b);
      };
      for (const [u, v] of [[0, -1], [1, -0.1], [0, 1], [0, -1], [0, 1], [-1, -0.1]]) corner(u, v);
    }
  }

  stem(line: Point[], radii: number[], color: number, sides = 5): void {
    const tone = new THREE.Color(color);
    const ring = (at: number, side: number): Point => {
      const angle = (2 * Math.PI * side) / sides;
      return [line[at][0] + radii[at] * Math.cos(angle), line[at][1] + radii[at] * Math.sin(angle), line[at][2]];
    };
    for (let at = 0; at + 1 < line.length; at += 1) {
      for (let side = 0; side < sides; side += 1) {
        const middle = (2 * Math.PI * (side + 0.5)) / sides;
        for (const [step, turn] of [[0, 0], [0, 1], [1, 1], [0, 0], [1, 1], [1, 0]]) {
          this.points.push(...ring(at + step, side + turn));
          this.normals.push(Math.cos(middle), Math.sin(middle), 0);
          this.colors.push(tone.r, tone.g, tone.b);
        }
      }
    }
  }

  finish(): THREE.BufferGeometry {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(this.points, 3));
    geometry.setAttribute("normal", new THREE.Float32BufferAttribute(this.normals, 3));
    geometry.setAttribute("color", new THREE.Float32BufferAttribute(this.colors, 3));
    geometry.normalizeNormals();
    return geometry;
  }
}

/** Shapes and sizes follow plants() of the generator's blender_street.py. */
const GROWN: Record<string, (grow: Growth) => void> = {
  shrub: (grow) => {
    for (let part = 0; part < 7; part += 1) {
      grow.leaves([grow.between(-0.25, 0.25), grow.between(-0.25, 0.25), grow.between(0.3, 0.75)], [0.32, 0.32, 0.3], 750, 0.035, 0x4f6338);
    }
  },
  ball: (grow) => grow.leaves([0, 0, 0.42], [0.42, 0.42, 0.4], 5200, 0.026, 0x47592f),
  hedge: (grow) => {
    for (let part = 0; part < 5; part += 1) {
      grow.leaves([grow.between(-0.1, 0.1), 0, grow.between(0.35, 1.25)], [0.3, 0.24, 0.3], 620, 0.038, 0x465a30);
    }
  },
  loose: (grow) => {
    for (let part = 0; part < 16; part += 1) {
      const turned = grow.between(0, 6.3);
      const tall = grow.between(0.6, 1.25);
      const lean = grow.between(0.15, 0.5);
      const at = (t: number): Point => [lean * t * Math.cos(turned), lean * t * Math.sin(turned), tall * t];
      grow.stem([at(0), at(1)], [0.006, 0.004], 0x5d4f3e, 3);
      for (const t of [0.45, 0.7, 0.95]) grow.leaves(at(t), [0.13, 0.13, 0.16], 70, 0.045, 0x5e6f3a);
    }
  },
  tree: (grow) => {
    grow.stem([[0, 0, 0], [0.05, 0.02, 0.9], [0.02, 0.1, 1.9], [0.1, 0.06, 2.8]], [0.075, 0.06, 0.045, 0.02], 0x6a5c4c, 7);
    for (let part = 0; part < 15; part += 1) {
      const turned = grow.between(0, 6.3);
      const z = grow.between(1.35, 3.2);
      const wide = 0.75 * (1 - Math.abs(z - 2.1) / 2.2);
      const at: Point = [wide * Math.cos(turned), wide * Math.sin(turned), z];
      grow.stem([[0.03, 0.05, z - 0.5], at], [0.013, 0.008], 0x6a5c4c, 3);
      grow.leaves(at, [0.45, 0.45, 0.33], 620, 0.042, 0x43562f);
    }
  },
  slender: (grow) => {
    for (let part = 0; part < 4; part += 1) {
      const turned = grow.between(0, 6.3);
      const lean = grow.between(0.2, 0.55);
      const at = (t: number): Point => [lean * t * t * Math.cos(turned), lean * t * t * Math.sin(turned), 3.1 * t];
      grow.stem([0, 0.3, 0.6, 0.85, 1].map(at), [0.028, 0.024, 0.018, 0.012, 0.006], 0x8a8071);
      for (const t of [0.42, 0.52, 0.62, 0.72, 0.82, 0.92, 1]) {
        const [x, y, z] = at(t);
        grow.leaves([x + grow.between(-0.22, 0.22), y + grow.between(-0.22, 0.22), z], [0.3, 0.3, 0.2], 150, 0.042, 0x6f8a45);
      }
    }
  },
  conifer: (grow) => cone(grow, 0x4c6340),
  broad: (grow) => {
    grow.stem([[0, 0, 0], [0.06, 0.03, 1.2], [0, 0.1, 2.4], [0.12, 0.04, 4]], [0.13, 0.11, 0.08, 0.03], 0x5f5346, 9);
    for (let part = 0; part < 26; part += 1) {
      const turned = grow.between(0, 6.3);
      const z = grow.between(1.9, 4.9);
      const wide = 1.5 * (1 - Math.abs(z - 3.2) / 2.6);
      const at: Point = [wide * Math.cos(turned), wide * Math.sin(turned), z];
      grow.stem([[0.03, 0.06, z - 0.9], at], [0.035, 0.012], 0x5f5346, 4);
      grow.leaves(at, [0.62, 0.62, 0.42], 820, 0.055, 0x3d5030);
    }
  },
  flower: (grow) => {
    grow.leaves([0, 0, 0.36], [0.36, 0.36, 0.34], 2600, 0.026, 0x4d5f33);
    grow.leaves([0, 0, 0.4], [0.38, 0.38, 0.35], 260, 0.02, 0xc97a8f);
  },
  pot: (grow) => potted(grow, 0x7d4f38, 0.13),
  "flower pot": (grow) => {
    potted(grow, 0xc9c5bb, 0.15);
    grow.leaves([0, 0, 0.485], [0.2, 0.2, 0.17], 90, 0.022, 0xc4627a);
  },
  "tall pot": (grow) => {
    const top = 0.304;
    grow.stem([[0, 0, 0], [0, 0, 0.272], [0, 0, 0.312]], [0.115, 0.16, 0.17], 0x4a4a48, 14);
    grow.stem([[0, 0, top], [0, 0.02, top + 0.9]], [0.012, 0.012], 0x6a5c4c, 4);
    grow.leaves([0, 0, top + 0.75], [0.26, 0.26, 0.38], 700, 0.045, 0x52683a);
  },
  "golden conifer": (grow) => cone(grow, 0x84803a)
};

function cone(grow: Growth, green: number): void {
  grow.stem([[0, 0, 0], [0, 0, 0.5]], [0.05, 0.05], 0x6a5c4c);
  for (let part = 0; part < 11; part += 1) {
    const wide = 0.46 * (1 - (part / 11) ** 1.7) + 0.05;
    grow.leaves([0, 0, 0.25 + 0.21 * part], [wide, wide, 0.22], 560, 0.03, green);
  }
}

function potted(grow: Growth, clay: number, size: number): void {
  grow.stem([[0, 0, 0], [0, 0, size * 1.7], [0, 0, size * 1.95]], [size * 0.72, size, size * 1.08], clay, 14);
  grow.leaves([0, 0, size * 1.9 + 0.14], [0.19, 0.19, 0.2], 520, 0.034, 0x5b7040);
}

export function plantShape(kind: string, detail: PlantDetail): THREE.BufferGeometry {
  if (kind === "weed") {
    const weed = tuft(14, (index) => ({
      lean: 0.2 + 0.7 * hash(index, 1, 78), tall: 0.25 + 0.75 * hash(index, 2, 78), half: 0.028, droop: 0.4 * hash(index, 3, 78)
    }));
    const green = new THREE.Color(0x6c7a42);
    const colors = weed.getAttribute("color");
    for (let index = 0; index < colors.count; index += 1) {
      colors.setXYZ(index, colors.getX(index) * green.r, colors.getY(index) * green.g, colors.getZ(index) * green.b);
    }
    return weed.scale(0.15, 0.15, 0.15);
  }
  const grow = new Growth(Object.keys(GROWN).indexOf(kind) + 1, LEAVES_PER_FACE[detail]);
  (GROWN[kind] ?? GROWN.shrub)(grow);
  return grow.finish();
}

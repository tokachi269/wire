import * as THREE from "three";
import { depthIn, type HouseLot } from "../houses";
import type { RoadCenterlineSegmentData } from "../road";
import type { WalkStyle } from "../store/viewer";
import type { KeyMoves } from "./cameraRig";

const EYE_M = 1.55;
const TURN_PER_PX = 0.003;
const KEY_TURN_PER_S = 1.5;
const STEEPEST_RAD = 1.35;
const SPEED_M_S: Record<WalkStyle, number> = { steady: 2.6, handheld: 1.3 };
const FAST: Record<WalkStyle, number> = { steady: 3, handheld: 1.8 };
// Of the way still to go, how much is left after a second.
const GAIN_PER_S: Record<WalkStyle, number> = { steady: 12, handheld: 3.5 };
const CLIMB_PER_S = 7;
// What lies this far off is looked through again after as many metres.
const NEAR_M = 40;
// A walkway lies beside what the width of a road is measured over.
const BESIDE_M = 4;
const STEP_UP_M = 1.5;
/** How far ahead lies what the shadows and the near plane are made for. */
const LOOKS_M = 12;

/** What a walker has under their feet and cannot pass. */
export interface WalkedTown {
  roads: readonly RoadCenterlineSegmentData[];
  lots: readonly HouseLot[];
  groundAt: (x: number, y: number) => number;
}

export interface Sway {
  /** Metres to the right and up, and radians. */
  right: number;
  up: number;
  yaw: number;
  pitch: number;
  roll: number;
}

// Sines that never come round together pass for chance, and do not depend on the frame rate.
const drift = (seconds: number, salt: number): number =>
  (Math.sin(seconds * 0.37 + salt * 1.7) + 0.7 * Math.sin(seconds * 0.83 + salt * 2.9) +
    0.45 * Math.sin(seconds * 1.91 + salt * 4.3) + 0.25 * Math.sin(seconds * 4.37 + salt * 6.1)) / 2.4;

/**
 * How a hand moves the camera it holds. `strides` counts pairs of steps; `gait` is 0 standing and 1 walking.
 * The body goes up and down and from side to side by about 5 cm at a natural pace;
 * arms take some of it off and turn the rest into tilt.
 */
export function handSway(seconds: number, strides: number, gait: number): Sway {
  const stride = strides * 2 * Math.PI;
  const step = stride * 2;
  // No two steps are alike.
  const force = gait * (1 + 0.3 * drift(seconds * 1.3, 11));
  return {
    right: force * 0.02 * Math.sin(stride) + 0.012 * drift(seconds, 1),
    up: force * (0.019 * Math.cos(step) - 0.005 * Math.cos(2 * step + 0.8)) + 0.006 * drift(seconds, 2),
    yaw: force * 0.007 * Math.sin(stride + 0.6) + 0.016 * drift(seconds, 3),
    pitch: force * (0.005 * Math.cos(step + 0.9) + 0.0022 * Math.cos(2 * step)) + 0.011 * drift(seconds, 4),
    // Nobody holds a camera quite level.
    roll: force * 0.013 * Math.sin(stride - 0.4) + 0.028 * drift(seconds * 0.6, 5)
  };
}

const along = ({ startX, startY, endX, endY }: RoadCenterlineSegmentData, x: number, y: number) => {
  const [dx, dy] = [endX - startX, endY - startY];
  const part = THREE.MathUtils.clamp(((x - startX) * dx + (y - startY) * dy) / Math.max(1e-9, dx * dx + dy * dy), 0, 1);
  return { part, x: startX + dx * part, y: startY + dy * part, offM: Math.hypot(startX + dx * part - x, startY + dy * part - y) };
};

/** Takes the camera along at eye height. Plots are not entered; the road, and land nobody lives on, are free. */
export class Walker {
  private readonly foot = new THREE.Vector3();
  private readonly speed = new THREE.Vector2();
  private yaw = 0;
  private pitch = 0;
  private readonly shown = { yaw: 0, pitch: 0 };
  private seconds = 0;
  private strides = 0;
  private gait = 0;
  private near: { at: THREE.Vector2; town: WalkedTown; roads: RoadCenterlineSegmentData[]; lots: HouseLot[] } | null = null;

  constructor(readonly style: WalkStyle, private readonly town: () => WalkedTown) {}

  /** Onto the road nearest to `at`, along it in the way that `looking` is nearest to. */
  start(at: THREE.Vector3, looking: THREE.Vector3): void {
    const { roads, groundAt } = this.town();
    let nearest: { x: number; y: number; z: number; way: [number, number]; offM: number } | null = null;
    for (const road of roads) {
      const { part, x, y, offM } = along(road, at.x, at.y);
      if (nearest !== null && offM >= nearest.offM) continue;
      nearest = { x, y, z: road.startZ + (road.endZ - road.startZ) * part, offM, way: [road.endX - road.startX, road.endY - road.startY] };
    }
    if (nearest === null) {
      this.foot.set(at.x, at.y, groundAt(at.x, at.y));
      this.yaw = Math.atan2(looking.y, looking.x);
    } else {
      this.foot.set(nearest.x, nearest.y, nearest.z);
      const [x, y] = nearest.way;
      this.yaw = x * looking.x + y * looking.y < 0 ? Math.atan2(-y, -x) : Math.atan2(y, x);
    }
    this.pitch = 0;
    this.keepPlace();
  }

  /** Where another walker stands, as its other style goes on from there. */
  follow(other: Walker): void {
    this.foot.copy(other.foot);
    [this.yaw, this.pitch] = [other.yaw, other.pitch];
    this.keepPlace();
  }

  get at(): THREE.Vector3 {
    return this.foot.clone();
  }

  look(dx: number, dy: number): void {
    this.yaw += dx * TURN_PER_PX;
    this.pitch = THREE.MathUtils.clamp(this.pitch + dy * TURN_PER_PX, -STEEPEST_RAD, STEEPEST_RAD);
  }

  update(moves: KeyMoves, seconds: number, camera: THREE.PerspectiveCamera, target: THREE.Vector3): void {
    const gain = (perS: number) => 1 - Math.exp(-perS * seconds);
    this.yaw -= moves.turn * KEY_TURN_PER_S * seconds;
    const wanted = new THREE.Vector2(moves.ahead, -moves.right).rotateAround(new THREE.Vector2(), this.yaw);
    if (wanted.lengthSq() > 1) wanted.normalize();
    wanted.multiplyScalar(SPEED_M_S[this.style] * (moves.fast ? FAST[this.style] : 1));
    this.speed.lerp(wanted, gain(GAIN_PER_S[this.style]));
    const [fromX, fromY] = [this.foot.x, this.foot.y];
    this.step(this.speed.x * seconds, this.speed.y * seconds);
    const wentM = Math.hypot(this.foot.x - fromX, this.foot.y - fromY);
    this.foot.z += (this.heightAt(this.foot.x, this.foot.y, this.foot.z) - this.foot.z) * gain(CLIMB_PER_S);

    const turnPerS = this.style === "steady" ? 18 : 7;
    this.shown.yaw += (this.yaw - this.shown.yaw) * gain(turnPerS);
    this.shown.pitch += (this.pitch - this.shown.pitch) * gain(turnPerS);
    const sway: Sway = this.style === "steady" ? { right: 0, up: 0, yaw: 0, pitch: 0, roll: 0 } : this.swayed(seconds, wentM);
    const yaw = this.shown.yaw + sway.yaw;
    const pitch = this.shown.pitch + sway.pitch;
    const looking = new THREE.Vector3(Math.cos(yaw) * Math.cos(pitch), Math.sin(yaw) * Math.cos(pitch), Math.sin(pitch));
    camera.position.set(
      this.foot.x + Math.sin(yaw) * sway.right, this.foot.y - Math.cos(yaw) * sway.right, this.foot.z + EYE_M + sway.up
    );
    target.copy(camera.position).addScaledVector(looking, LOOKS_M);
    camera.lookAt(target);
    camera.rotateZ(sway.roll);
  }

  private swayed(seconds: number, wentM: number): Sway {
    this.seconds += seconds;
    const pace = seconds > 0 ? wentM / seconds : 0;
    this.gait += (Math.min(1.5, pace / SPEED_M_S.handheld) - this.gait) * (1 - Math.exp(-5 * seconds));
    // Who goes faster takes longer steps as well as more of them.
    this.strides += wentM / (1.38 * Math.sqrt(Math.max(0.5, pace / SPEED_M_S.handheld)));
    return handSway(this.seconds, this.strides, this.gait);
  }

  private keepPlace(): void {
    this.speed.set(0, 0);
    [this.shown.yaw, this.shown.pitch] = [this.yaw, this.pitch];
  }

  // Along the edge of a plot where that is in the way.
  private step(x: number, y: number): void {
    if (x === 0 && y === 0) return;
    const wall = this.wallAt(this.foot.x + x, this.foot.y + y);
    if (wall === null) {
      this.foot.x += x;
      this.foot.y += y;
      return;
    }
    const part = x * wall[0] + y * wall[1];
    if (this.wallAt(this.foot.x + wall[0] * part, this.foot.y + wall[1] * part) !== null) return;
    this.foot.x += wall[0] * part;
    this.foot.y += wall[1] * part;
  }

  /** The way the edge runs that is crossed to stand there. */
  private wallAt(x: number, y: number): [number, number] | null {
    for (const { ring } of this.around(x, y).lots) {
      if (depthIn(ring, x, y) === 0) continue;
      let wall: [number, number] = [0, 0];
      let least = Infinity;
      ring.forEach(([ax, ay], index) => {
        const [bx, by] = ring[(index + 1) % ring.length];
        const long = Math.hypot(bx - ax, by - ay);
        if (long < 1e-6) return;
        const way: [number, number] = [(bx - ax) / long, (by - ay) / long];
        const part = THREE.MathUtils.clamp((x - ax) * way[0] + (y - ay) * way[1], 0, long);
        const offM = Math.hypot(ax + way[0] * part - x, ay + way[1] * part - y);
        if (offM < least) [least, wall] = [offM, way];
      });
      // Who already stands on a plot that came to lie here can leave it.
      return depthIn(ring, this.foot.x, this.foot.y) > 0 ? null : wall;
    }
    return null;
  }

  /** One road may cross above another, so that within reach of the foot is taken. */
  private heightAt(x: number, y: number, z: number): number {
    const around = this.around(x, y);
    let nearest = Infinity;
    let height = around.town.groundAt(x, y);
    for (const road of around.roads) {
      const { part, offM } = along(road, x, y);
      const here = road.startZ + (road.endZ - road.startZ) * part;
      if (offM >= nearest || offM > road.pickHalfWidthM + BESIDE_M || Math.abs(here - z) > STEP_UP_M) continue;
      nearest = offM;
      height = here;
    }
    return height;
  }

  // A town has far more of both than can be looked through on each frame.
  private around(x: number, y: number): NonNullable<Walker["near"]> {
    const town = this.town();
    if (this.near !== null && this.near.town.roads === town.roads && this.near.town.lots === town.lots &&
        Math.hypot(this.near.at.x - x, this.near.at.y - y) < NEAR_M / 2) return this.near;
    this.near = {
      at: new THREE.Vector2(x, y),
      town,
      roads: town.roads.filter((road) => along(road, x, y).offM < NEAR_M),
      lots: town.lots.filter(({ ring }) => Math.hypot(ring[0][0] - x, ring[0][1] - y) < 2 * NEAR_M)
    };
    return this.near;
  }
}

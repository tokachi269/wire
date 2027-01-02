import * as THREE from "three";
import { depthIn, type HouseLot } from "../houses";
import type { RoadCenterlineSegmentData } from "../road";
import type { WalkStyle } from "../store/viewer";
import type { Footing } from "./footing";
import { widthOf, type KeyMoves } from "./cameraRig";

const EYE_M: Record<WalkStyle, number> = { steady: 1.45, handheld: 1.4 };
const KEY_TURN_PER_S = 1.5;
const STEEPEST_RAD = 1.35;
const SPEED_M_S: Record<WalkStyle, number> = { steady: 4, handheld: 1.7 };
const FAST: Record<WalkStyle, number> = { steady: 2.5, handheld: 2 };
// Of the way still to go, how much is left after a second.
const GAIN_PER_S: Record<WalkStyle, number> = { steady: 12, handheld: 4 };
const CLIMB_PER_S = 7;
// How fast a hand brings the camera round to where it is to look.
const HAND_PER_S = 16;
const STRIDE_M = 1.72;
/** How much faster it goes at most where the lens is wide and the way looks short. */
const MOST_WIDE = 2;
const BLOCKED_M = 8;
// What lies this far off is looked through again after as many metres.
const NEAR_M = 40;
// A walkway lies beside what the width of a road is measured over.
const BESIDE_M = 4;
const STEP_UP_M = 1.5;
/** What is this near is in the way. */
const BODY_M = 0.3;
const FEELS_M = 0.1;
/** How far ahead lies what the shadows and the near plane are made for. */
const LOOKS_M = 12;

/** What a walker has under their feet and cannot pass. */
export interface WalkedTown {
  roads: readonly RoadCenterlineSegmentData[];
  lots: readonly HouseLot[];
  groundAt: (x: number, y: number) => number;
  /** Null where it is not known what stands on the lot, which is not entered then. */
  footingOf: (lot: string) => Footing | null;
}

export interface Sway {
  /** Metres to the right and up, and radians. */
  right: number;
  up: number;
  yaw: number;
  pitch: number;
  roll: number;
}

/** Chance by number: the same for the same `at`, between -1 and 1. */
const chanceOf = (at: number, salt: number): number => {
  let mixed = Math.imul(at ^ (salt * 7919), 0x9e3779b1);
  mixed = Math.imul(mixed ^ (mixed >>> 15), 0x85ebca6b);
  return ((mixed ^ (mixed >>> 13)) >>> 0) / 0x7fffffff - 1;
};
const between = (at: number, salt: number): number => {
  const from = Math.floor(at);
  return THREE.MathUtils.lerp(chanceOf(from, salt), chanceOf(from + 1, salt), THREE.MathUtils.smootherstep(at - from, 0, 1));
};
const drift = (seconds: number, salt: number): number =>
  (between(seconds * 0.31, salt) + 0.5 * between(seconds * 0.83, salt + 20) + 0.22 * between(seconds * 2.1, salt + 40)) / 1.72;

/**
 * What is left of walking in the picture of a phone that steadies it: turning is nearly all taken out,
 * but nothing can take out that the lens itself is carried up and down and from side to side.
 * `strides` counts pairs of steps; `gait` is 0 standing and 1 walking.
 */
export function handSway(seconds: number, strides: number, gait: number): Sway {
  const steps = strides * 2;
  const step = Math.floor(steps);
  const part = steps - step;
  // No two steps are alike, and the two feet are not either.
  const force = (salt: number) => 1 + 0.3 * between(steps, salt) + (salt % 2) * 0.12 * Math.cos(step * Math.PI);
  const rise = Math.sin(Math.PI * part) ** 2;
  const side = Math.sin(Math.PI * steps);
  // A heel that comes down is felt in the hand for a moment.
  const jolt = (1 + 0.6 * chanceOf(step, 5)) * Math.exp(-9 * part) * Math.sin(6 * Math.PI * part);
  return {
    right: gait * 0.007 * force(2) * side + 0.006 * drift(seconds, 11),
    up: gait * (0.014 * (force(1) * rise - 0.5) - 0.0012 * jolt) + 0.004 * drift(seconds, 12),
    yaw: gait * 0.0012 * force(4) * side + 0.006 * drift(seconds, 13),
    pitch: gait * (0.0009 * (force(3) * rise - 0.5) + 0.0009 * jolt) + 0.004 * drift(seconds, 14),
    roll: gait * 0.0016 * force(6) * side + 0.006 * drift(seconds * 0.7, 15)
  };
}

const along = ({ startX, startY, endX, endY }: RoadCenterlineSegmentData, x: number, y: number) => {
  const [dx, dy] = [endX - startX, endY - startY];
  const part = THREE.MathUtils.clamp(((x - startX) * dx + (y - startY) * dy) / Math.max(1e-9, dx * dx + dy * dy), 0, 1);
  return { part, x: startX + dx * part, y: startY + dy * part, offM: Math.hypot(startX + dx * part - x, startY + dy * part - y) };
};

/** The height of the road that is no further off than `withinM`, where there is one. */
export function roadNear(roads: readonly RoadCenterlineSegmentData[], at: THREE.Vector3, withinM: number): number | null {
  let [nearest, height] = [withinM, null as number | null];
  for (const road of roads) {
    const { part, offM } = along(road, at.x, at.y);
    if (offM <= nearest) [nearest, height] = [offM, road.startZ + (road.endZ - road.startZ) * part];
  }
  return height;
}

/** Takes the camera along at eye height, round what stands in the way. */
export class Walker {
  private readonly foot = new THREE.Vector3();
  private readonly speed = new THREE.Vector2();
  private yaw = 0;
  private pitch = 0;
  private readonly shown = { yaw: 0, pitch: 0, yawPerS: 0, pitchPerS: 0 };
  private eyeM: number;
  private seconds = 0;
  private strides = 0;
  private gait = 0;
  private near: { at: THREE.Vector2; town: WalkedTown; roads: RoadCenterlineSegmentData[]; lots: HouseLot[] } | null = null;

  constructor(readonly style: WalkStyle, private readonly town: () => WalkedTown) {
    this.eyeM = EYE_M[style];
  }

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
      // Not with the face to a wall where the street goes on behind.
      if (this.openAhead(this.yaw) < BLOCKED_M && this.openAhead(this.yaw + Math.PI) > 2 * BLOCKED_M) this.yaw += Math.PI;
    }
    this.pitch = 0;
    this.keepPlace();
  }

  /** Right there, with the face as it was; on the road beside it where somebody lives, and along it rather than at a wall. */
  startAt(at: THREE.Vector3, looking: THREE.Vector3): void {
    this.start(at, looking);
    if (this.around(at.x, at.y).lots.every(({ ring }) => depthIn(ring, at.x, at.y) === 0)) this.foot.copy(at);
    const yaw = Math.atan2(looking.y, looking.x);
    if (this.openAhead(yaw) >= BLOCKED_M) this.yaw = yaw;
    this.keepPlace();
  }

  private openAhead(yaw: number): number {
    for (let m = 1; m <= 3 * BLOCKED_M; m += 1) {
      if (this.wayOut(this.foot.x + m * Math.cos(yaw), this.foot.y + m * Math.sin(yaw)) !== null) return m;
    }
    return Infinity;
  }

  /** Where another walker stands, as its other style goes on from there. */
  follow(other: Walker): void {
    this.foot.copy(other.foot);
    [this.yaw, this.pitch, this.eyeM] = [other.yaw, other.pitch, other.eyeM];
    this.keepPlace();
  }

  get at(): THREE.Vector3 {
    return this.foot.clone();
  }

  get facing(): THREE.Vector3 {
    return new THREE.Vector3(Math.cos(this.yaw), Math.sin(this.yaw), 0);
  }

  /** Radians to the left and up. */
  look(left: number, up: number): void {
    this.yaw += left;
    this.pitch = THREE.MathUtils.clamp(this.pitch + up, -STEEPEST_RAD, STEEPEST_RAD);
  }

  /** `fov` is that of the lens with nothing brought closer. */
  update(moves: KeyMoves, seconds: number, camera: THREE.PerspectiveCamera, target: THREE.Vector3, fov = camera.fov): void {
    const gain = (perS: number) => 1 - Math.exp(-perS * seconds);
    this.yaw -= moves.turn * KEY_TURN_PER_S * seconds;
    const wanted = new THREE.Vector2(moves.ahead, -moves.right).rotateAround(new THREE.Vector2(), this.yaw);
    if (wanted.lengthSq() > 1) wanted.normalize();
    const wide = this.style === "steady" ? THREE.MathUtils.clamp(widthOf(fov), 1, MOST_WIDE) : 1;
    wanted.multiplyScalar(SPEED_M_S[this.style] * wide * (moves.fast ? FAST[this.style] : 1));
    this.eyeM += (EYE_M[this.style] - this.eyeM) * gain(CLIMB_PER_S);
    this.speed.lerp(wanted, gain(GAIN_PER_S[this.style]));
    const [fromX, fromY] = [this.foot.x, this.foot.y];
    this.step(this.speed.x * seconds, this.speed.y * seconds);
    const wentM = Math.hypot(this.foot.x - fromX, this.foot.y - fromY);
    this.foot.z += (this.heightAt(this.foot.x, this.foot.y, this.foot.z) - this.foot.z) * gain(CLIMB_PER_S);

    this.turnHead(seconds);
    const sway: Sway = this.style === "steady" ? { right: 0, up: 0, yaw: 0, pitch: 0, roll: 0 } : this.swayed(seconds, wentM);
    const yaw = this.shown.yaw + sway.yaw;
    const pitch = this.shown.pitch + sway.pitch;
    const looking = new THREE.Vector3(Math.cos(yaw) * Math.cos(pitch), Math.sin(yaw) * Math.cos(pitch), Math.sin(pitch));
    camera.position.set(
      this.foot.x + Math.sin(yaw) * sway.right, this.foot.y - Math.cos(yaw) * sway.right, this.foot.z + this.eyeM + sway.up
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
    this.strides += wentM / (STRIDE_M * Math.sqrt(Math.max(0.5, pace / SPEED_M_S.handheld)));
    return handSway(this.seconds, this.strides, this.gait);
  }

  private keepPlace(): void {
    this.speed.set(0, 0);
    Object.assign(this.shown, { yaw: this.yaw, pitch: this.pitch, yawPerS: 0, pitchPerS: 0 });
  }

  // A hand starts and stops a turn softly and never goes past; for who only wants to look about any lag is in the way.
  private turnHead(seconds: number): void {
    const { shown } = this;
    if (this.style === "steady") {
      [shown.yaw, shown.pitch] = [this.yaw, this.pitch];
      return;
    }
    const left = Math.exp(-HAND_PER_S * seconds);
    const follow = (at: number, perS: number, to: number): [number, number] => {
      const off = at - to;
      const pull = perS + HAND_PER_S * off;
      return [to + (off + pull * seconds) * left, (perS - HAND_PER_S * pull * seconds) * left];
    };
    [shown.yaw, shown.yawPerS] = follow(shown.yaw, shown.yawPerS, this.yaw);
    [shown.pitch, shown.pitchPerS] = follow(shown.pitch, shown.pitchPerS, this.pitch);
  }

  // Along whatever is in the way.
  private step(x: number, y: number): void {
    // Who goes fast would be past a fence between two frames.
    const parts = Math.ceil(Math.hypot(x, y) / (0.5 * BODY_M));
    for (let part = 0; part < parts; part += 1) this.stepOnce(x / parts, y / parts);
  }

  private stepOnce(x: number, y: number): void {
    // Who already stands where something came to be can leave it.
    if (this.wayOut(this.foot.x, this.foot.y) !== null) {
      this.foot.x += x;
      this.foot.y += y;
      return;
    }
    const to = new THREE.Vector2(this.foot.x + x, this.foot.y + y);
    for (let push = 0; push < 4; push += 1) {
      const out = this.wayOut(to.x, to.y);
      if (out === null) {
        this.foot.x = to.x;
        this.foot.y = to.y;
        return;
      }
      to.x += out[0];
      to.y += out[1];
    }
  }

  /** From a place where nobody can stand to one where they can, as the nearest thing there has it. */
  private wayOut(x: number, y: number): [number, number] | null {
    for (const { key, ring } of this.around(x, y).lots) {
      const footing = this.town().footingOf(key);
      if (footing !== null) {
        const lacksM = BODY_M - footing.at(x, y);
        if (lacksM <= 1e-6) continue;
        const [dx, dy] = [footing.at(x + FEELS_M, y) - footing.at(x - FEELS_M, y), footing.at(x, y + FEELS_M) - footing.at(x, y - FEELS_M)];
        const steep = Math.hypot(dx, dy);
        return steep < 1e-6 ? [0, 0] : [dx / steep * (lacksM + 1e-3), dy / steep * (lacksM + 1e-3)];
      }
      if (depthIn(ring, x, y) === 0) continue;
      let out: [number, number] = [0, 0];
      let least = Infinity;
      ring.forEach(([ax, ay], index) => {
        const [bx, by] = ring[(index + 1) % ring.length];
        const long = Math.hypot(bx - ax, by - ay);
        if (long < 1e-6) return;
        const part = THREE.MathUtils.clamp(((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / long ** 2, 0, 1);
        const [offX, offY] = [ax + (bx - ax) * part - x, ay + (by - ay) * part - y];
        const offM = Math.hypot(offX, offY);
        if (offM < least) [least, out] = [offM, offM < 1e-9 ? [0, 0] : [offX * (1 + 1e-4 / offM), offY * (1 + 1e-4 / offM)]];
      });
      return out;
    }
    return null;
  }

  /** One road may cross above another, so that within reach of the foot is taken. */
  private heightAt(x: number, y: number, z: number): number {
    const around = this.around(x, y);
    let nearest = Infinity;
    let height = around.town.groundAt(x, y);
    for (const { key } of around.lots) {
      const footing = this.town().footingOf(key);
      if (footing?.within(x, y)) return footing.groundM;
    }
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

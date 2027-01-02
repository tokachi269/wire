import * as THREE from "three";

// All chosen by hand.
const TURN_PER_PX = 0.005;
const ZOOM_PER_WHEEL_PX = 0.0019;
// From high above a town there is a long way down and little to aim at, so a turn of the wheel goes further.
const ZOOMS_MORE = { fromM: 40, toM: 400, times: 2.6 } as const;
const NEAREST_M = 1.5;
const FARTHEST_M = 1600;
const EYE_M = 1;
const KEY_TURN_PER_S = 1.4;
// Of the way still to go, how much is left after a second.
const SETTLE_PER_S = 16;
// A ray flatter than this meets the ground too far off to hold on to.
const FLATTEST_GRAB = 0.12;
const STEEPEST = 0.995;
/** The lens that keys are as fast as said for; through a wider one the same way looks shorter. */
const PLAIN_FOV = 48;
/** How much nearer things come for whoever looks closer. */
const CLOSER = 3;
const CLOSER_PER_S = 14;
// Of the height above the ground. Nothing stands nearer, save what the view is right beside.
const NEAR_PART = 0.02;
const LEAST_NEAR_M = 0.05;

/** Where the page opens. The houses of the published page come in the order this sees them. */
export const FIRST_VIEW = { eye: [24, -30, 20], at: [16, 0, 5] } as const;

const UP = new THREE.Vector3(0, 0, 1);

export interface KeyMoves {
  /** Each from -1 to 1. */
  right: number;
  ahead: number;
  turn: number;
  fast: boolean;
}

export function wheelZoom(event: Pick<WheelEvent, "deltaY" | "deltaMode" | "ctrlKey">): number {
  // Firefox tells of lines only whoever asks for the unit first, and of half as many pixels as others to the rest.
  const { deltaMode } = event;
  const px = event.deltaY * (deltaMode === 1 ? 33 : deltaMode === 2 ? 400 : 1);
  // A pinch on a touchpad arrives as a wheel with control held, in small steps.
  return THREE.MathUtils.clamp(event.ctrlKey ? px * 6 : px, -300, 300) * ZOOM_PER_WHEEL_PX;
}

const zoomsAt = (awayM: number): number => {
  const { fromM, toM, times } = ZOOMS_MORE;
  return 1 + (times - 1) * THREE.MathUtils.clamp(Math.log(awayM / fromM) / Math.log(toM / fromM), 0, 1);
};

const tangent = (fov: number) => Math.tan(THREE.MathUtils.degToRad(fov) / 2);

/** How much wider the lens sees than the plain one. */
export const widthOf = (fov: number): number => tangent(fov) / tangent(PLAIN_FOV);

/**
 * From where on the camera sees. Not by how far off it looks: that left too little depth to tell a road
 * from the ground below it, or cut off what lies at the feet.
 */
export const nearFor = (aboveGroundM: number): number => Math.max(LEAST_NEAR_M, NEAR_PART * aboveGroundM);

/** Brings things closer for as long as it is asked to. */
export class Lens {
  times = 1;

  /** The angle that shows what `fov` does to the naked eye. */
  angle(fov: number, closer: boolean, seconds: number): number {
    this.times *= ((closer ? CLOSER : 1) / this.times) ** (1 - Math.exp(-CLOSER_PER_S * seconds));
    if (Math.abs(this.times - 1) < 1e-3) this.times = 1;
    return this.times === 1 ? fov : THREE.MathUtils.radToDeg(2 * Math.atan(tangent(fov) / this.times));
  }
}

/**
 * Where the view is going, which the camera follows a moment behind. What a
 * drag or the wheel has hold of stays under the pointer.
 */
export class CameraRig {
  /** The camera as it will be once it has settled. */
  readonly goal: THREE.PerspectiveCamera;
  private readonly goalTarget: THREE.Vector3;
  private readonly held = { position: new THREE.Vector3(), target: new THREE.Vector3() };

  constructor(
    private readonly camera: THREE.PerspectiveCamera,
    private readonly target: THREE.Vector3,
    private readonly groundAt: (x: number, y: number) => number
  ) {
    this.goal = camera.clone();
    this.goalTarget = target.clone();
    this.place(camera.position, target);
  }

  /** Straight there, with no way between. */
  place(position: THREE.Vector3, target: THREE.Vector3): void {
    this.goal.position.copy(position);
    this.goalTarget.copy(target);
    this.camera.position.copy(position);
    this.target.copy(target);
    this.aim();
    this.camera.lookAt(this.target);
    this.keepHeld();
  }

  lookAt(target: THREE.Vector3): void {
    this.goalTarget.copy(target);
    this.aim();
  }

  orbit(dx: number, dy: number, anchor: THREE.Vector3 | null): void {
    const about = anchor ?? this.goalTarget;
    const position = this.goal.position.clone().sub(about).applyAxisAngle(UP, -dx * TURN_PER_PX);
    const looking = this.looking().applyAxisAngle(UP, -dx * TURN_PER_PX);
    const right = looking.clone().cross(UP).normalize();
    const pitched = looking.clone().applyAxisAngle(right, -dy * TURN_PER_PX);
    if (Math.abs(pitched.z) < STEEPEST) {
      const swung = position.clone().applyAxisAngle(right, -dy * TURN_PER_PX);
      looking.copy(pitched);
      // Down at the ground only the head turns, so that the wires can be looked up at.
      const above = about.z + swung.z - this.groundAt(about.x + swung.x, about.y + swung.y);
      if (above >= EYE_M || swung.z > position.z) position.copy(swung);
    }
    position.add(about);
    this.go(position, looking, this.depthTo(about, position, looking));
  }

  zoom(amount: number, anchor: THREE.Vector3 | null): void {
    const looking = this.looking();
    // With nothing to hold on to it goes on ahead, by more the higher it is.
    const about = anchor ?? this.goal.position.clone().addScaledVector(looking,
      Math.max(this.goal.position.distanceTo(this.goalTarget), this.aboveGround()));
    const from = this.goal.position.clone().sub(about);
    const now = from.length();
    if (!(now > 0)) return;
    const next = THREE.MathUtils.clamp(now * Math.exp(amount * zoomsAt(now)), Math.min(now, NEAREST_M), Math.max(now, FARTHEST_M));
    const position = from.multiplyScalar(next / now).add(about);
    this.go(position, looking, this.depthTo(about, position, looking));
  }

  /** Brings what was held at `anchor` under the ray the pointer now makes. */
  grab(anchor: THREE.Vector3 | null, ray: THREE.Ray, dx: number, dy: number, viewportHeightPx: number): void {
    const { position } = this.goal;
    const shift = new THREE.Vector3();
    const held = anchor === null || ray.direction.z > -FLATTEST_GRAB || position.z <= anchor.z
      ? null
      : ray.intersectPlane(new THREE.Plane(UP, -anchor.z), new THREE.Vector3());
    if (anchor !== null && held !== null) {
      shift.copy(anchor).sub(held);
    } else {
      const depth = position.distanceTo(anchor ?? this.goalTarget);
      const perPx = 2 * Math.tan(THREE.MathUtils.degToRad(this.goal.fov) / 2) * depth / viewportHeightPx;
      const { right, ahead } = this.level();
      shift.addScaledVector(right, -dx * perPx).addScaledVector(ahead, dy * perPx);
    }
    this.slide(shift, anchor);
  }

  walk(moves: KeyMoves, seconds: number): void {
    if (moves.turn !== 0) this.orbit(moves.turn * KEY_TURN_PER_S * seconds / TURN_PER_PX, 0, null);
    if (moves.right === 0 && moves.ahead === 0) return;
    const { right, ahead } = this.level();
    const perSecond = THREE.MathUtils.clamp(this.goal.position.distanceTo(this.goalTarget) * 0.7, 4, 400) *
      widthOf(this.goal.fov) * (moves.fast ? 3 : 1);
    this.slide(right.multiplyScalar(moves.right).addScaledVector(ahead, moves.ahead)
      .normalize().multiplyScalar(perSecond * seconds));
  }

  /** Whether the camera is still on its way. */
  update(seconds: number): boolean {
    if (!this.held.position.equals(this.camera.position) || !this.held.target.equals(this.target)) {
      // Something else has set the camera, and that is where it is to stay.
      this.goal.position.copy(this.camera.position);
      this.goalTarget.copy(this.target);
    }
    const left = this.camera.position.distanceTo(this.goal.position) + this.target.distanceTo(this.goalTarget);
    const step = left < 1e-3 ? 1 : 1 - Math.exp(-SETTLE_PER_S * Math.min(seconds, 0.1));
    this.camera.position.lerp(this.goal.position, step);
    this.target.lerp(this.goalTarget, step);
    this.camera.lookAt(this.target);
    this.aim();
    this.keepHeld();
    return left >= 1e-3;
  }

  private keepHeld(): void {
    this.held.position.copy(this.camera.position);
    this.held.target.copy(this.target);
  }

  private looking(): THREE.Vector3 {
    return this.goalTarget.clone().sub(this.goal.position).normalize();
  }

  private level(): { right: THREE.Vector3; ahead: THREE.Vector3 } {
    const right = this.looking().cross(UP).normalize();
    return { right, ahead: UP.clone().cross(right) };
  }

  // Along the ground, up and down with it.
  private slide(shift: THREE.Vector3, held: THREE.Vector3 | null = null): void {
    const { x, y } = this.goal.position;
    shift.z = this.groundAt(x + shift.x, y + shift.y) - this.groundAt(x, y);
    const looking = this.looking();
    const position = this.goal.position.clone().add(shift);
    this.go(position, looking, held === null ? this.goal.position.distanceTo(this.goalTarget) : this.depthTo(held, position, looking));
  }

  /** As far off as what was last held, or the next turn of the wheel would hardly move a view that has swung away. */
  private depthTo(held: THREE.Vector3, position: THREE.Vector3, looking: THREE.Vector3): number {
    return Math.max(NEAREST_M, held.clone().sub(position).dot(looking));
  }

  aboveGround(): number {
    const { x, y, z } = this.goal.position;
    return z - this.groundAt(x, y);
  }

  private go(position: THREE.Vector3, looking: THREE.Vector3, depth: number): void {
    if (![position.x, position.y, position.z, looking.x, looking.y, looking.z].every(Number.isFinite)) return;
    position.z = Math.max(position.z, this.groundAt(position.x, position.y) + EYE_M);
    this.goal.position.copy(position);
    this.goalTarget.copy(position).addScaledVector(looking, depth);
    this.aim();
  }

  private aim(): void {
    this.goal.fov = this.camera.fov;
    this.goal.aspect = this.camera.aspect;
    this.goal.near = this.camera.near;
    this.goal.up.copy(UP);
    this.goal.updateProjectionMatrix();
    this.goal.lookAt(this.goalTarget);
    this.goal.updateMatrixWorld(true);
  }
}

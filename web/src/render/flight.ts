import * as THREE from "three";

interface Pose { position: THREE.Vector3; turn: THREE.Quaternion; target: THREE.Vector3 }

/** How much of the way the level part is given, when going down it comes first and when going up last. */
const LEVEL_PART = 0.75;
const ease = (part: number) => THREE.MathUtils.smootherstep(part, 0, 1);

/** Takes the view to where something else has it by then, which goes on meanwhile. */
export class Flight {
  private readonly from: Pose;
  private readonly to: Pose;
  private gone = 0;
  private readonly lastsS: number;

  constructor(camera: THREE.Camera, target: THREE.Vector3, settle: () => void) {
    this.from = poseOf(camera, target);
    settle();
    this.to = poseOf(camera, target);
    this.lastsS = THREE.MathUtils.clamp(0.5 + 0.25 * Math.log(1 + this.from.position.distanceTo(this.to.position) / 10), 0.5, 1.6);
  }

  /** Puts the view to where it is bound for, as what decides on that left it. */
  land(camera: THREE.Camera, target: THREE.Vector3): void {
    camera.position.copy(this.to.position);
    camera.quaternion.copy(this.to.turn);
    target.copy(this.to.target);
  }

  /** Whether it is still on its way. */
  fly(camera: THREE.Camera, target: THREE.Vector3, seconds: number): boolean {
    Object.assign(this.to, poseOf(camera, target));
    this.gone += seconds / this.lastsS;
    if (this.gone >= 1) return false;
    const { from, to } = this;
    const down = to.position.z < from.position.z;
    // Steeply past the roofs, which the straight way would lead through.
    const level = ease(down ? this.gone / LEVEL_PART : (this.gone - 1 + LEVEL_PART) / LEVEL_PART);
    const all = ease(this.gone);
    camera.position.lerpVectors(from.position, to.position, level).setZ(THREE.MathUtils.lerp(from.position.z, to.position.z, all));
    camera.quaternion.slerpQuaternions(from.turn, to.turn, all);
    target.lerpVectors(from.target, to.target, all);
    return true;
  }
}

const poseOf = (camera: THREE.Camera, target: THREE.Vector3): Pose =>
  ({ position: camera.position.clone(), turn: camera.quaternion.clone(), target: target.clone() });

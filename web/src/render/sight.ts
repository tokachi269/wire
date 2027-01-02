import * as THREE from "three";

// How far the eye may turn and go before what it can see is looked for again. To see less at the edge than
// there is would show at once, so that much more all round is taken to be seen.
const TURN_RAD = 0.2;
const STEP_M = 4;
const STEP_OF_HEIGHT = 0.15;
// Where the lens sees this much of the way round already, everything counts as seen.
const WIDEST_RAD = 1.4;

/** What can be seen from about here, with room to turn and go on a little. */
export class Sight {
  private readonly eye = new THREE.Vector3(Infinity, 0, 0);
  private readonly turn = new THREE.Quaternion();
  private readonly lens = new THREE.Vector2();
  private readonly at = new THREE.Vector3();
  private readonly facing = new THREE.Quaternion();
  private stepM = 0;
  /** Inwards, through the eye: the left and right edge of the view, then the lower and upper one. */
  private readonly sides = [0, 1, 2, 3].map(() => new THREE.Vector3());
  private all = true;

  /** Takes the view of this camera, unless it is still within what was taken last. Says whether it did. */
  follow(camera: THREE.PerspectiveCamera, overGroundM: number): boolean {
    camera.getWorldPosition(this.at);
    camera.getWorldQuaternion(this.facing);
    const up = Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2);
    const across = up * camera.aspect;
    if (this.at.distanceTo(this.eye) <= this.stepM && this.facing.angleTo(this.turn) <= TURN_RAD &&
      up <= this.lens.y * 1.001 && across <= this.lens.x * 1.001) return false;
    this.eye.copy(this.at);
    this.turn.copy(this.facing);
    this.lens.set(across, up);
    this.stepM = Math.max(STEP_M, STEP_OF_HEIGHT * overGroundM);
    // A turn of the edge moves the corners of the view by less than the edge itself.
    const corner = Math.hypot(1, across, up);
    const [wide, high] = [across, up].map((edge) => Math.atan(edge) + Math.asin(Math.min(1, Math.sin(TURN_RAD) * corner / Math.hypot(1, edge))));
    this.all = Math.max(wide, high) > WIDEST_RAD;
    this.sides[0].set(Math.cos(wide), 0, -Math.sin(wide));
    this.sides[1].set(-Math.cos(wide), 0, -Math.sin(wide));
    this.sides[2].set(0, Math.cos(high), -Math.sin(high));
    this.sides[3].set(0, -Math.cos(high), -Math.sin(high));
    for (const side of this.sides) side.applyQuaternion(this.turn);
    return true;
  }

  sees(x: number, y: number, z: number, radiusM: number): boolean {
    if (this.all) return true;
    const [dx, dy, dz] = [x - this.eye.x, y - this.eye.y, z - this.eye.z];
    const least = -radiusM - this.stepM;
    for (const side of this.sides) if (dx * side.x + dy * side.y + dz * side.z < least) return false;
    return true;
  }
}

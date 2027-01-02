import * as THREE from "three";

// How far the eye may turn and go before what it can see is looked for again. To see less at the edge than
// there is would show at once, so that much more all round is taken to be seen.
const TURN_RAD = 0.2;
const STEP_M = 4;
const STEP_OF_HEIGHT = 0.15;
// Where the lens sees this much of the way round already, everything counts as seen.
const WIDEST_RAD = 1.4;
// From here on a lens that brings things closer shows more of them.
const CLOSER = 0.8;

/** What can be seen from about here, with room to turn and go on a little. */
export class Sight {
  private readonly eye = new THREE.Vector3(Infinity, 0, 0);
  private readonly turn = new THREE.Quaternion();
  private readonly lens = new THREE.Vector2();
  private readonly at = new THREE.Vector3();
  private readonly facing = new THREE.Quaternion();
  private readonly heard = new Set<() => void>();
  private stepM = 0;
  /** Inwards, through the eye: the left and right edge of the view, then the lower and upper one. */
  private readonly sides = [0, 1, 2, 3].map(() => new THREE.Vector3());
  /** The same as plain numbers: thousands are looked at in one frame. */
  private readonly planes = new Float64Array(12);
  private all = true;
  /** How often another view has been taken. */
  taken = 0;

  /** Calls it each time another view is taken, until what comes back is called. */
  hear(change: () => void): () => void {
    this.heard.add(change);
    return () => this.heard.delete(change);
  }

  /** How near the eye can have come to there before another view is taken. */
  awayM(x: number, y: number, z: number): number {
    const dx = x - this.eye.x;
    const dy = y - this.eye.y;
    const dz = z - this.eye.z;
    return Math.max(0, Math.sqrt(dx * dx + dy * dy + dz * dz) - this.stepM);
  }

  /** Takes the view of this camera, unless it is still within what was taken last. Says whether it did. */
  follow(camera: THREE.PerspectiveCamera, overGroundM: number): boolean {
    camera.getWorldPosition(this.at);
    camera.getWorldQuaternion(this.facing);
    const up = Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2);
    const across = up * camera.aspect;
    if (this.at.distanceTo(this.eye) <= this.stepM && this.facing.angleTo(this.turn) <= TURN_RAD &&
      up >= this.lens.y * CLOSER && up <= this.lens.y * 1.001 && across <= this.lens.x * 1.001) return false;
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
    this.sides.forEach((side, index) => side.applyQuaternion(this.turn).toArray(this.planes, index * 3));
    this.taken += 1;
    for (const change of this.heard) change();
    return true;
  }

  /**
   * For spheres, each as middle and reach: how near the eye can have come to them before another view is taken,
   * or less than nothing where it does not see them. In one go, as there are tens of thousands.
   */
  look(spheres: Float32Array, count: number, aways: Float32Array): void {
    const { planes, stepM, all } = this;
    const [ex, ey, ez] = this.eye.toArray();
    for (let index = 0; index < count; index += 1) {
      const at = index * 4;
      const dx = spheres[at] - ex;
      const dy = spheres[at + 1] - ey;
      const dz = spheres[at + 2] - ez;
      const room = spheres[at + 3] + stepM;
      const seen = all || (dx * planes[0] + dy * planes[1] + dz * planes[2] >= -room && dx * planes[3] + dy * planes[4] + dz * planes[5] >= -room &&
        dx * planes[6] + dy * planes[7] + dz * planes[8] >= -room && dx * planes[9] + dy * planes[10] + dz * planes[11] >= -room);
      aways[index] = seen ? Math.max(0, Math.sqrt(dx * dx + dy * dy + dz * dz) - room) : -1;
    }
  }

  sees(x: number, y: number, z: number, radiusM: number): boolean {
    if (this.all) return true;
    const dx = x - this.eye.x;
    const dy = y - this.eye.y;
    const dz = z - this.eye.z;
    const least = -radiusM - this.stepM;
    const { planes } = this;
    for (let side = 0; side < 12; side += 3) if (dx * planes[side] + dy * planes[side + 1] + dz * planes[side + 2] < least) return false;
    return true;
  }
}

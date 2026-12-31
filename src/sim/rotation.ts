import { CHANNEL, RAD, STRIDE } from './model.ts'

/** Integrate two independent measures of a backflip from the orientations
 * that go to Three.js. A small roll or yaw can make the projected angle
 * exceed a whole turn before the rotation about the lateral axis does. */
export class Rotation {
  angle = 0
  twist = 0
  private x = 0
  private y = 0
  private z = 0
  private w = 1
  private horizontal = 1
  private vertical = 0

  private sample(x: number, y: number, z: number, w: number, first: boolean) {
    const horizontal = w*w + z*z - x*x - y*y
    const vertical = 2 * (x*w + y*z)
    if (first) {
      this.angle = 0
      this.twist = 0
    } else {
      this.angle += Math.atan2(horizontal * this.vertical - vertical * this.horizontal,
        horizontal * this.horizontal + vertical * this.vertical)
      // Lateral twist of the relative quaternion q_new * inverse(q_old).
      // Choose the short arc even if consecutive quaternions change sign.
      const axis = x*this.w - w*this.x - y*this.z + z*this.y
      const scalar = x*this.x + y*this.y + z*this.z + w*this.w
      this.twist -= 2 * Math.atan2(scalar < 0 ? -axis : axis, Math.abs(scalar))
    }
    this.horizontal = horizontal
    this.vertical = vertical
    this.x = x
    this.y = y
    this.z = z
    this.w = w
  }

  /** Apply the axis permutation and float precision used by record(). */
  observe(q: Float64Array, body: number, first: boolean) {
    const i = (body + 1) * 4
    this.sample(Math.fround(q[i + 2]), Math.fround(q[i + 3]),
      Math.fround(q[i + 1]), Math.fround(q[i]), first)
  }

  reaches(radians: number) {
    return this.angle >= radians && this.twist >= radians
  }

  static verify(frames: Float32Array, body: number, start: number, end: number, turns: number, pitch: number) {
    const rotation = new Rotation()
    const offset = CHANNEL.pose + body * 7 + 3
    for (let t = start; t < end; t++) {
      const i = t * STRIDE + offset
      rotation.sample(frames[i], frames[i + 1], frames[i + 2], frames[i + 3], t === start)
    }
    return rotation.reaches(turns * 2 * Math.PI) && Math.abs(rotation.angle / RAD - pitch) <= .001
  }
}

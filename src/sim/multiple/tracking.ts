import { KD, KP } from '../controller.ts'
import { RAD } from '../model.ts'

const GAIN = [1250, 1400, 920, 1150, 435, 280, 290, 1200, 1200, 230]
const DAMPING = [34, 31, 17, 23, 11, 6, 7, 22, 22, 5.5]

/**
 * Track symmetric joints under piecewise constant angular acceleration.
 * Absorb feed-forward torque and desired velocity into the PD target.
 * No position or velocity of the robot is set by this interpolator.
 */
export class JointTrack {
  readonly target = new Array<number>(10)
  readonly kp = new Array<number>(10)
  readonly kd = new Array<number>(10)
  nominal = 0
  rate = 0

  read(rows: number[][], t: number, slope: number, stiffness: number, damping: number,
       feed: number, settle = 0, hold = false, ankleDamping = 1) {
    const end = rows.at(-1)!
    let low = 0, high = rows.length - 1
    while (high - low > 1) {
      const k = (low + high) >> 1
      if (rows[k][0] <= t) low = k
      else high = k
    }
    const a = rows[low], b = rows[high]
    const dt = (t - a[0]) * 0.001, f = dt / ((b[0] - a[0]) * 0.001)
    const n = a.length / 3 - 1
    const v0 = 2 + n
    const u0 = v0 + n + 1
    this.target.length = n
    this.nominal = a[1] + dt * (a[v0] + 0.5 * f * (b[v0] - a[v0]))
    this.rate = a[v0] + f * (b[v0] - a[v0])
    if (hold && t >= end[0]) {
      this.nominal = end[1]
      this.rate = 0
    }

    for (let j = 0; j < n; ++j) {
      const k = this.kp[j] = GAIN[j] * stiffness * (1 - settle) + (KP[j] ?? 0) * settle
      const d = this.kd[j] = DAMPING[j] * damping * (j === 2 ? ankleDamping : 1) * (1 - settle) + (KD[j] ?? 0) * settle
      const v = a[v0 + 1 + j], vn = b[v0 + 1 + j]
      let q = a[2 + j] + dt * (v + 0.5 * f * (vn - v))
      let rate = v + f * (vn - v)
      if (t > end[0] || (hold && t === end[0])) {
        rate = hold ? 0 : vn
        q = end[2 + j] + rate * (t - end[0]) * 0.001
      }
      const tau = a[u0 + j] * feed
      this.target[j] = (q + (tau + d * rate) / k) / RAD - (j === 2 ? slope : 0)
    }
    return this
  }
}

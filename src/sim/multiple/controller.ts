import { MotorBank, clamp, smooth, type Phase, type Sensors } from '../controller.ts'
import type { Surface } from '../ground.ts'
import { RAD } from '../model.ts'
import { stance } from '../references.ts'
import { program } from './program.ts'
import { JointTrack } from './tracking.ts'

// Math.atan2 can differ by a few ulps between V8 builds. Use the same
// pitch resolution for servo feedback on the desktop and in the verifier.
const measuredPitch = (s: Sensors) => Math.round(s.pitch * 1e10) / 1e10

export const FINAL_PUSH = [44, 26, 14, 8, 4]
export const FOLD_TIMES = [0, 17, 40, 62, 78]
export const FOLD_JOINTS = [0, 3, 4, 14, 15, 18, 16, 1, 2, 17]
const FINAL_JOINTS = [0, 3, 4, 14, 15, 18, 16]
const IMPACT = [0, 20, 45, 80, 128, 204, 300]
export const LEAD = 104
export const EARLY_LEAD = 179

export interface PushCorrection {
  lead: number
  switchAt: number
  depart: number
  brake: number
  bias: number[]
  impulse?: {edges: number[], torques: number[][]}
}

export type Pulse = [from: number, until: number, ankle: number, knee: number, hip: number, waist: number]
export type Tuck = [roll: number, shoulder: number, knee: number, yaw: number]

/** Bounded changes to motor references, in degrees and milliseconds. */
export class Trim {
  push = Array<number>(7).fill(0)
  yaw = 0
  stretch = 0
  open = Array<number>(14).fill(0)
  absorb = Array<number>(8).fill(0)
  release?: PushCorrection
  air = 0
  tuck?: Tuck
  fold?: number[]
  finish?: number[]
  pulses: Pulse[] = []
}

/** One takeoff and one impact. Tucking and opening are both free-flight phases. */
export class MultiController extends MotorBank {
  takeoff = -1
  touch = -1
  trim?: Trim
  readonly planAt: number
  readonly pushUntil: number
  private readonly track = new JointTrack()
  private readonly next = new JointTrack()
  private readonly rest: number[]
  private readonly slope: number
  readonly rotation: number
  private readonly motion: ReturnType<typeof program>

  private readonly support?: (solePitch: number) => void

  constructor(limits: Float64Array, ground: Surface, turns: 2 | 3 | 4, support?: (solePitch: number) => void) {
    super(limits)
    this.support = support
    this.rest = stance(ground)
    this.slope = ground.slope
    this.rotation = turns * 2 * Math.PI
    this.motion = program(ground, turns)
    const end = Math.floor(this.motion.launch.at(-1)![0])
    this.planAt = end - (turns === 4 ? EARLY_LEAD : LEAD)
    this.pushUntil = end + 86
  }

  private applyTorque(ctrl: Float64Array, joint: number, delta: number) {
    ctrl[joint] = clamp(ctrl[joint] + delta, this.limits[2 * joint], this.limits[2 * joint + 1])
  }

  // Torques in the sagittal plane have the same sign on both sides.
  // Hip roll/yaw and shoulder roll/yaw reverse on the other side.
  private bilateral(ctrl: Float64Array, joints: number[], torques: number[], k: number) {
    for (const [i, j] of joints.entries()) {
      const u = torques[joints.length * k + i]
      this.applyTorque(ctrl, j, u)
      const mirror = j < 6 ? j + 6 : j >= 15 ? j + 7 : 0
      if (mirror) this.applyTorque(ctrl, mirror, j === 1 || j === 2 || j === 16 || j === 17 ? -u : u)
    }
  }

  private legs(ctrl: Float64Array, hip: number, knee: number, ankle: number, waist: number) {
    for (const i of [0, 6]) {
      this.applyTorque(ctrl, i, hip)
      this.applyTorque(ctrl, i + 3, knee)
      this.applyTorque(ctrl, i + 4, ankle)
    }
    this.applyTorque(ctrl, 14, waist)
  }

  private push(t: number, s: Sensors, ctrl: Float64Array) {
    const {launch, brake} = this.motion
    const {target, kp, kd, nominal, rate} = this.track.read(launch, t, this.slope, 2, 1.35, 1)
    const correction = this.trim?.release
    if (correction) {
      // The ankle can unload a tick earlier or later. Separate the
      // loading and extension corrections so both moments can move.
      const left = launch.at(-1)![0] - t
      const phase = smooth((correction.lead - left) / 19) * smooth((left + 2) / 16)
      const mix = smooth((correction.switchAt - left) / 20)
      const {bias} = correction
      for (let j = 0; j < 7; j++) target[j] += phase * ((1 - mix) * bias[j] + mix * bias[j + 7])
    } else if (this.trim) {
      const left = launch.at(-1)![0] - t
      const weight = smooth((LEAD - left) / 23) * smooth((left - 2) / 24)
      for (let j = 0; j < 7; j++) target[j] += this.trim.push[j] * weight
    }
    const trim = 230 * (measuredPitch(s) - nominal) + 3 * (s.v[4] - rate)
    this.servo(s, ctrl, target, kp, kd, clamp(trim, -20, 20))
    // Start braking fast ankle extension as soon as the toes unload.
    if (correction && t >= correction.brake - 10) {
      if (t >= correction.brake) {
        ctrl[4] = this.limits[8]
        ctrl[10] = this.limits[20]
      } else if (t === correction.brake - 1) {
        ctrl[4] = ctrl[10] = clamp(ctrl[4] + correction.bias[14], this.limits[8], this.limits[9])
      }
    } else if (t > launch.at(-1)![0] - 12 && !s.contacts && s.q[11] > brake * RAD && s.v[10] > 10) {
      ctrl[4] = this.limits[8]
      ctrl[10] = this.limits[20]
    }
    // A short feed-forward correction on the two legs and waist controls
    // the last few milliseconds of the push. The same motor limits apply.
    if (correction?.impulse) {
      const {edges, torques} = correction.impulse
      const left = correction.depart - t
      if (left <= edges[0] && left > 0) {
        let i = 0
        while (left <= edges[i + 1]) i++
        const [hip, knee, ankle, waist] = torques[i]
        this.legs(ctrl, hip, knee, ankle, waist)
      }
    }
  }

  private fly(air: number, s: Sensors, ctrl: Float64Array): Phase {
    const {flight, stretch, yaw, knee, hip, drive} = this.motion
    const correction = this.trim?.stretch ?? 0
    const rescale = this.motion.settle !== undefined && correction !== 0
    const shift = (air - 182) / 401
    const clock = air - correction * smooth(shift)
    const warp = (x: number) => x + drive[2] - stretch * smooth((x - 208) / 340)
    const t = rescale ? warp(clock) : air + drive[2] - (stretch + correction) * smooth((air - 208) / 340)
    const sample = rescale ? warp(Math.floor(clock)) : t
    const {target, kp, kd} = this.track.read(flight, sample, 0, drive[0], drive[1], drive[3], 0, false, drive[4])
    if (rescale && shift > 0 && shift < 1) {
      // Interpolate adjacent 1 ms servo commands. Moving a feed-forward
      // discontinuity across a sample can otherwise lose a whole impulse.
      const k = Math.floor(clock)
      const next = this.next.read(flight, warp(k + 1), 0, drive[0], drive[1], drive[3], 0, false, drive[4])
      const speed = 1 - correction * 6 * shift * (1 - shift) / 401
      for (let j = 0; j < target.length; ++j) {
        target[j] += (clock - k) * (next.target[j] - target[j])
        kp[j] *= speed * speed
        kd[j] *= speed
      }
    }
    const tuck = smooth((t - 215) / 96) * smooth((624 - t) / 96)
    target[0] += hip * tuck
    target[1] += knee * tuck
    target[8] += (yaw + (this.trim?.yaw ?? 0)) * tuck
    if (this.trim?.tuck) {
      // Separate the shins from the forearms through successive folds.
      // Normalize by flight time so these windows move with the tuck.
      const [roll, shoulder, kneeBias, yawBias] = this.trim.tuck
      const z = clock * 837 / this.trim.air
      const window = (a: number, b: number, d: number) =>
        smooth((z - a + d) / d) * smooth((b + d - z) / d)
      target[7] += roll * (window(139, 258, 45) + window(416, 510, 27) + .72 * window(598, 686, 32))
      target[6] -= shoulder * window(324, 396, 28)
      const mid = window(264, 530, 50)
      target[1] += kneeBias * mid
      target[8] += yawBias * mid
    }
    const opening = this.trim?.air ? clock - this.trim.air + 837 : t
    if (this.trim && opening > 650) {
      const w = smooth((opening - 650) / 72), f = smooth((opening - 730) / 67)
      const delta = this.trim.open
      for (let j = 0; j < 7; j++) target[j] += w * ((1 - f) * delta[j + 7] + f * delta[j])
    }
    this.servo(s, ctrl, target, kp, kd, 0, kp[7], kd[7], kp[9], kd[9])
    if (this.trim?.fold && air < FOLD_TIMES.at(-1)!) {
      let k = 0
      while (air >= FOLD_TIMES[k + 1]) k++
      this.bilateral(ctrl, FOLD_JOINTS, this.trim.fold, k)
    }
    if (this.trim?.finish) {
      // The two sides mirror one another except at the waist. These
      // commands end before the anticipated contact sample.
      const left = this.trim.air + correction - air
      if (left <= FINAL_PUSH[0] && left > FINAL_PUSH.at(-1)!) {
        let k = 0
        while (left <= FINAL_PUSH[k + 1]) k++
        this.bilateral(ctrl, FINAL_JOINTS, this.trim.finish, k)
      }
    }
    return t < 35 ? 'launch' : t < 634 ? 'tuck' : 'open'
  }

  private land(age: number, s: Sensors, ctrl: Float64Array): Phase {
    const {gains, offsets, landing, settle} = this.motion
    const blend = settle ? smooth((age - settle[0]) / Math.max(1, settle[1])) : 0
    const gain = (i: number, j: number) => settle ? gains[i] + blend * (settle[j] - gains[i]) : gains[i]
    const stiffness = gain(0, 2), damping = gain(1, 3), delay = gains[2], feed = gain(3, 4)
    const wait = gains[4], vxGain = gain(5, 5), angleGain = gain(6, 6), rateGain = gain(7, 7)
    const t = age + (delay + (this.trim?.absorb[0] ?? 0)), end = landing.at(-1)![0]
    const relax = smooth((t - end) / 140)
    const {target, kp, kd, nominal, rate} = this.track.read(landing, t, this.slope, stiffness, damping, feed, relax, true)
    if (age < IMPACT.at(-1)!) {
      let i = 0
      while (age >= IMPACT[i + 1]) i++
      const f = (age - IMPACT[i]) / (IMPACT[i + 1] - IMPACT[i])
      for (let j = 0; j < 7; j++) target[j] += offsets[i][j] * (1 - f) + offsets[i + 1][j] * f
      if (this.trim && i < 5) {
        const a = this.trim.absorb
        const first = [1, .91, 0, 0, 0, 0], next = [0, 0, 1, .82, .54, 0]
        const w = first[i] * (1 - f) + first[i + 1] * f
        const v = next[i] * (1 - f) + next[i + 1] * f
        for (let j = 0; j < 4; ++j) target[j] += a[1 + j] * w + (j < 3 ? a[5 + j] * v : 0)
      }
    }
    if (t > end) {
      const rise = smooth((t - end - wait) / 710)
      for (let j = 0; j < 7; ++j) target[j] += (this.rest[j] - target[j]) * rise
    }
    const guard = 1 - clamp((-s.q[11] / RAD - 41) / 6, 0, 1)
    const correction = angleGain * (measuredPitch(s) + this.rotation - nominal) + rateGain * (s.v[4] - rate)
    const speed = clamp(62 * s.vx * smooth((age - 73) / 148), -13, 13)
      + smooth((age - 230) / 140) * clamp(48 * s.vx, -10, 10) * guard
    const balance = speed * (relax + (1 - relax) * vxGain) + clamp(correction, -15, 15) * (1 - relax)
    this.servo(s, ctrl, target, kp, kd, balance)

    if (this.trim) {
      for (const [a, b, ankle, knee, hip, waist] of this.trim.pulses) {
        if (age < a || age >= b) continue
        this.legs(ctrl, hip, knee, ankle, waist)
      }
    }

    if (settle) {
      // Gradually accommodate left/right sole tilt as the knees extend.
      if (age >= 840) {
        const w = smooth((age - 840) / 300)
        for (const j of [5, 11]) {
          const u = -(280 - 185 * w) * s.q[j + 7] - (6 - w) * s.v[j + 6]
          ctrl[j] = clamp(u, this.limits[2 * j], this.limits[2 * j + 1])
        }
      } else if (age >= 10 && s.contacts && s.footClearance > -.0006) this.support?.(s.solePitch)
    }
    if (t < end + wait) return 'absorb'
    const steady = age >= end + wait + 710 && s.contacts === 8 && Math.abs(s.vx) < 0.05 &&
      Math.abs(s.vz) < 0.035 && Math.abs(s.v[4]) < 0.1 && Math.abs(s.pitch + this.rotation - 4 * RAD) < 2 * RAD
    return steady ? 'stand' : 'recover'
  }

  update(t: number, s: Sensors, ctrl: Float64Array): Phase {
    if (t < 0) {
      this.servo(s, ctrl, this.rest)
      return 'ready'
    }
    if (this.takeoff < 0) {
      const end = this.motion.launch.at(-1)![0]
      const release = this.trim?.release
      const ready = release ? t >= release.depart && s.footClearance > 0 : t > end - 75 && s.footClearance > .003
      if (ready && !s.contacts && s.vz > 0) this.takeoff = t
      else {
        this.push(t, s, ctrl)
        return t < end - 195 ? 'load' : 'push'
      }
    }
    const air = t - this.takeoff
    if (this.touch < 0 && s.contacts && air >= 30 && s.vz < 0) this.touch = t
    return this.touch < 0 ? this.fly(air, s, ctrl) : this.land(t - this.touch, s, ctrl)
  }
}

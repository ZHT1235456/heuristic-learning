import { MotorBank, clamp, smooth, type Phase, type Sensors } from '../controller.ts'
import type { Ground } from '../ground.ts'
import { RAD } from '../model.ts'
import { stance } from '../references.ts'
import { program } from './program.ts'
import { JointTrack } from './tracking.ts'

// Math.atan2 can differ by a few ulps between V8 builds. Use the same
// pitch resolution for servo feedback on the desktop and in the verifier.
const measuredPitch = (s: Sensors) => Math.round(s.pitch * 1e10) / 1e10

const IMPACT = [0, 20, 45, 80, 128, 204, 300]

/** Bounded changes to motor references, in degrees and milliseconds. */
export class Trim {
  push = Array<number>(7).fill(0)
  yaw = 0
  stretch = 0
  open = Array<number>(14).fill(0)
  absorb = Array<number>(8).fill(0)
}

export const LEAD = 104

/** One takeoff and one impact. Tucking and opening are both free-flight phases. */
export class MultiController extends MotorBank {
  takeoff = -1
  touch = -1
  trim?: Trim
  readonly planAt: number
  private readonly track = new JointTrack()
  private readonly rest: number[]
  private readonly slope: number
  private readonly rotation: number
  private readonly motion: ReturnType<typeof program>

  constructor(limits: Float64Array, ground: Ground, turns: 2 | 3) {
    super(limits)
    this.rest = stance(ground)
    this.slope = ground.slope
    this.rotation = turns * 2 * Math.PI
    this.motion = program(ground, turns)
    this.planAt = Math.floor(this.motion.launch.at(-1)![0]) - LEAD
  }

  private push(t: number, s: Sensors, ctrl: Float64Array) {
    const {launch, brake} = this.motion
    const {target, kp, kd, nominal, rate} = this.track.read(launch, t, this.slope, 2, 1.35, 1)
    if (this.trim) {
      const left = launch.at(-1)![0] - t
      const weight = smooth((LEAD - left) / 23) * smooth((left - 2) / 24)
      for (let j = 0; j < 7; j++) target[j] += this.trim.push[j] * weight
    }
    const trim = 230 * (measuredPitch(s) - nominal) + 3 * (s.v[4] - rate)
    this.servo(s, ctrl, target, kp, kd, clamp(trim, -20, 20))
    // Start braking fast ankle extension as soon as the toes unload.
    if (t > launch.at(-1)![0] - 12 && !s.contacts && s.q[11] > brake * RAD && s.v[10] > 10) {
      ctrl[4] = this.limits[8]
      ctrl[10] = this.limits[20]
    }
  }

  private fly(air: number, s: Sensors, ctrl: Float64Array): Phase {
    const {flight, stretch, yaw, knee, hip, drive} = this.motion
    const t = air + drive[2] - (stretch + (this.trim?.stretch ?? 0)) * smooth((air - 208) / 340)
    const {target, kp, kd} = this.track.read(flight, t, 0, drive[0], drive[1], drive[3])
    const tuck = smooth((t - 215) / 96) * smooth((624 - t) / 96)
    target[0] += hip * tuck
    target[1] += knee * tuck
    target[8] += (yaw + (this.trim?.yaw ?? 0)) * tuck
    if (this.trim && t > 650) {
      const w = smooth((t - 650) / 72), f = smooth((t - 730) / 67)
      const delta = this.trim.open
      for (let j = 0; j < 7; j++) target[j] += w * ((1 - f) * delta[j + 7] + f * delta[j])
    }
    this.servo(s, ctrl, target, kp, kd, 0, kp[7], kd[7], kp[9], kd[9])
    return t < 35 ? 'launch' : t < 634 ? 'tuck' : 'open'
  }

  private land(age: number, s: Sensors, ctrl: Float64Array): Phase {
    const {gains, offsets, landing} = this.motion
    const [stiffness, damping, delay, feed, wait, vxGain, angleGain, rateGain] = gains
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
      if (t > end - 75 && !s.contacts && s.footClearance > 0.003 && s.vz > 0) this.takeoff = t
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

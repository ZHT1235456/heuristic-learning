import { JOINTS, RAD } from './model.ts'
import { REACH, TUCK, references, type Vector } from './references.ts'
import type { Surface } from './ground.ts'

export interface Extension {
  at: number
  width: number
  ankle: number
}

export type Phase = 'ready' | 'load' | 'push' | 'launch' | 'tuck' | 'open' | 'absorb' | 'recover' | 'stand'
export interface Sensors {
  q: Float64Array
  v: Float64Array
  pitch: number
  vx: number
  vz: number
  footClearance: number
  solePitch: number
  contacts: number
}

export const clamp = (x: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, x))
export function smooth(x: number) {
  const t = clamp(x, 0, 1)
  return t * t * (3 - 2 * t)
}

// Indices in the 7-value references above, in the G1 MJCF actuator order.
// The remaining roll, yaw and wrist axes track neutral with their own PD loops.
const AXIS = [
  0,-1,-1,1,2,-1, 0,-1,-1,1,2,-1, -1,-1,3,
  4,6,-1,5,-1,-1,-1, 4,6,-1,5,-1,-1,-1,
]
export const KP = [640, 695, 365, 410, 150, 85, 93]
export const KD = [20, 18, 7, 12, 6, 4, 4]
const DRIVE_KP = [370, 395, 220, 335, 115, 64, 84]
const DRIVE_KD = [12, 12, 5, 9, 5, 3.3, 4]
const AIR_KP = [380, 430, 180, 310, 95, 69, 90]
const AIR_KD = [12, 10, 5, 9, 4, 3, 3.5]

function blend(a: Vector, b: Vector, s: number) {
  return a.map((x, i) => x + (b[i] - x) * s)
}

function ramp(points: Vector[], t: number, step: number) {
  const u = clamp(t / step, 0, points.length - 1)
  const i = Math.min(Math.floor(u), points.length - 2)
  return blend(points[i], points[i + 1], u - i)
}

export function reference(target: Vector, motor: number) {
  return AXIS[motor] < 0 ? 0 : target[AXIS[motor]] * RAD * (motor === 23 ? -1 : 1)
}

/** The only writable simulation channel is ctrl, in MJCF actuator order. */
export class MotorBank {
  protected limits: Float64Array

  constructor(limits: Float64Array) {
    this.limits = limits.slice()
  }

  /** A copy for independently checking the recorded torque commands. */
  get ctrlRange() { return this.limits.slice() }

  protected servo(s: Pick<Sensors, 'q' | 'v'>, ctrl: Float64Array, target: Vector, kp: Vector = KP,
                  kd: Vector = KD, balance = 0, hipKp = 520, hipKd = 12, yawKp = 90, yawKd = 3.3) {
    for (let i = 0; i < JOINTS; i++) {
      const a = AXIS[i]
      const j = i < 12 ? i % 6 : i >= 22 ? i - 7 : i
      const k = a >= 0 ? kp[a] : j === 17 ? yawKp : j < 3 ? hipKp : j === 5 ? 280 : j <= 13 ? 400 : j <= 19 ? 90 : 25
      const d = a >= 0 ? kd[a] : j === 17 ? yawKd : j < 3 ? hipKd : j === 5 ? 6 : j <= 13 ? 8 : j <= 19 ? 3.3 : 1
      // The last optional channels mirror hip roll, hip yaw and shoulder yaw.
      const side = i < 12 && (j === 1 || j === 2) ? (target[6 + j] ?? 0) * (i < 6 ? RAD : -RAD) : 0
      const shoulder = j === 17 ? (target[9] ?? 0) * (i < 22 ? RAD : -RAD) : 0
      const error = reference(target, i) + side + shoulder - s.q[7 + i]
      const torque = k * error - d * s.v[6 + i] + (a === 2 ? balance : 0)
      ctrl[i] = clamp(torque, this.limits[i * 2], this.limits[i * 2 + 1])
    }
  }
}

export class FlipController extends MotorBank {
  takeoff = -1
  opening = -1
  touch = -1
  plan?: Extension
  readonly refs: ReturnType<typeof references>

  constructor(limits: Float64Array, ground: Surface, compensate = true) {
    super(limits)
    this.refs = references(ground, compensate)
    // Use a stricter knee cap than the ±139 N·m permitted by this MJCF.
    for (const knee of [3, 9]) {
      this.limits[knee * 2] = Math.max(this.limits[knee * 2], -120)
      this.limits[knee * 2 + 1] = Math.min(this.limits[knee * 2 + 1], 120)
    }
  }

  // The real run and the short forward predictions use identical motor control.
  airborne(s: Pick<Sensors, 'q' | 'v'>, ctrl: Float64Array, air: number, plan?: Extension): Phase {
    if (!plan || air < plan.at) {
      this.servo(s, ctrl, blend(REACH, TUCK, smooth((air - 18.7) / 204.9)), AIR_KP, AIR_KD)
      return air < 19 ? 'launch' : 'tuck'
    }
    const goal = this.refs.brace.slice()
    goal[2] += plan.ankle
    this.servo(s, ctrl, blend(TUCK, goal, smooth((air - plan.at) / plan.width)))
    return 'open'
  }

  update(t: number, s: Sensors, ctrl: Float64Array, predict: (air: number) => Extension): Phase {
    if (t < 0) {
      this.servo(s, ctrl, this.refs.rest)
      return 'ready'
    }
    const thrust = t - 605
    if (thrust < 0) {
      this.servo(s, ctrl, blend(this.refs.rest, this.refs.push[0], smooth(t / 565)))
      return 'load'
    }
    if (this.takeoff < 0) {
      if (thrust > 85 && !s.contacts && s.footClearance > 0.003 && s.vz > 0) {
        this.takeoff = t
      } else {
        this.servo(s, ctrl, ramp(this.refs.push, thrust, this.refs.interval), DRIVE_KP, DRIVE_KD)
        return 'push'
      }
    }

    const air = t - this.takeoff
    if (this.touch < 0 && s.contacts && air > 60 && s.vz < 0) this.touch = t
    if (this.touch >= 0) {
      // Slow the knee compression first. Restore stiffness and close the
      // ankle loop on measured forward speed as the soles take the load.
      const age = t - this.touch
      const harden = smooth((age - 75) / 140)
      let balance = clamp(60 * s.vx * harden, -13, 13)
      if (this.refs.compensate) {
        const guard = clamp((-s.q[11] / RAD - 41) / 6, 0, 1)
        balance += smooth((age - 230) / 140) * clamp(50 * s.vx, -10, 10) * (1 - guard)
      }
      const {landing, rest} = this.refs
      const target = age > 275 ? blend(landing[4], rest, smooth((age - 275) / 700)) : ramp(landing, age, 47.72)
      this.servo(s, ctrl, target, blend(DRIVE_KP, KP, harden), blend(DRIVE_KD, KD, harden), balance)
      if (age < 275) return 'absorb'
      const steady = age >= 975 && s.contacts === 8 && Math.abs(s.vx) < 0.05 &&
        Math.abs(s.vz) < 0.035 && Math.abs(s.v[4]) < 0.1 && Math.abs(s.pitch + 2 * Math.PI - 4 * RAD) < 2 * RAD
      return steady ? 'stand' : 'recover'
    }

    if (!this.plan && s.vz < 0) this.plan = predict(air)
    if (this.plan && air >= this.plan.at && this.opening < 0) this.opening = t
    return this.airborne(s, ctrl, air, this.plan)
  }
}

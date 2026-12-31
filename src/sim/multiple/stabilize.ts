import type { MjData } from '@mujoco/mujoco'
import type { Sensors } from '../controller.ts'
import { LEFT_FOOT, RAD } from '../model.ts'
import type { Pulse, Trim } from './controller.ts'
import type { Branch, Snapshot } from './rollout.ts'
import { impactProbe } from './search.ts'

const WIDTH = 3
export const SCRATCH_COUNT = 2 * WIDTH
const ARM = 3 * (LEFT_FOOT + 1)
const SCALES = [.028, .016, .13, 1.15, .81, .004, .0045, .019, .055, .04, .046, 3.8, 2.5]
const STRIDE = SCALES.length

// Reduced measurements from the nominal rollouts. No poses, controls
// or integration states are copied into the new simulation.
export function landingReference() {
  const values = new Float64Array(STRIDE * 950)
  return {
    record(age: number, s: Sensors, data: MjData) {
      if (age < 0 || age >= 950) return
      const com = data.subtree_com
      values.set([s.pitch, s.vx, s.vz, s.v[4], data.subtree_angmom[4], com[5], com[3] - data.xpos[ARM],
        s.q[11], s.q[7], s.q[10], s.q[21], s.v[10], s.v[9]], age * STRIDE)
    },
    read: () => values.slice(),
  }
}

interface Path {
  seed: number
  snap: Snapshot
  pulses: Pulse[]
  cost: number
}
interface Choice extends Path {
  arm: number
  ankle: number
  vx: number
  vz: number
}

function impulse(k: number, from: number, until: number, fine: boolean): Pulse {
  const d = impactProbe(k + (fine ? 5 : 1))
  if (from > 60 && k % 3 === 1) {
    const j = Math.floor(k / 3) % 10
    const u = [4, 9, 16, 23, 32, 53, 74, 20, 11, 29][j]
    const f = [.12, -.44, -.1, 0, -.58, -.9, -.6, -1.11, -.65, -.25][j]
    return [from, until, u, f * u, j >= 6 ? d[4] * 12 : 0, j >= 6 ? d[2] * 6 : 0]
  }
  const amplitude = [1, .22, 1.38, .52, 2.75, .6, 1.45, .2, 3, 1.65][k % 10]
  const gain = amplitude * (fine ? .6 : 1) * (from < 100 ? .8 : from < 250 ? .6 : .85)
  return [from, until, d[3] * 9 * gain, d[1] * 16 * gain, d[7] * 9 * gain, d[2] * 6 * gain]
}

function similar(a: Choice, b: Choice) {
  return Math.abs(a.ankle - b.ankle) < .0018 && Math.abs(a.vx - b.vx) < .003 &&
    Math.abs(a.vz - b.vz) < .006 && Math.abs(a.arm - b.arm) < .0008
}

/** Search short intervals of the impact transient while keeping several
 * distinct contact histories. Each candidate must maintain support and
 * respect the joint limits on every single step. Periodically check whether
 * ordinary standing feedback can already finish the whole motion. */
export function stabilize(b: Branch, contact: Snapshot, trim: Trim, pool: MjData[], ref: Float64Array, end: number, fine: boolean) {
  const {s, data} = b
  const com = data.subtree_com, body = data.xpos, momentum = data.subtree_angmom
  function loss(age: number) {
    const current = [s.pitch, s.vx, s.vz, s.v[4], momentum[4], com[5], com[3] - body[ARM],
      s.q[11], s.q[7], s.q[10], s.q[21], s.v[10], s.v[9]]
    let score = 0
    for (let i = 0; i < STRIDE; ++i) {
      const error = (current[i] - ref[age * STRIDE + i]) / SCALES[i]
      score += error * error
    }
    return score + Math.min(0, (s.q[11] / RAD + 48.8) * 2.7) ** 2
  }
  function restart(path: Path) {
    trim.pulses = path.pulses
    trim.absorb = impactProbe(path.seed)
    b.restore(path.snap, trim)
  }
  function run(path: Path, age: number, until: number) {
    restart(path)
    let sum = 0
    for (let t = age + 2; t <= until; t += 5) {
      if (!b.until(contact.time + t, true)) return
      sum += loss(t)
    }
    if (!b.until(contact.time + until, true)) return
    return sum * 1.5 / (until - age) + loss(until)
  }

  let beam: Path[] = [{seed: 0, snap: contact, cost: 0, pulses: []}]
  let visits = 0, bank = 0
  const limit = b.steps + 73_000
  for (let age = 0; age < 925 && b.steps < limit;) {
    const span = age < 75 ? 9 : age < 100 ? 6 : age < 340 ? 15 : age < 535 ? 8 : 23
    let until = age + Math.round((fine ? .82 : 1) * span)
    let farthest = age
    const choices: Choice[] = []
    for (const [index, parent] of beam.entries()) {
      for (let k = 0; k < (index ? 15 : 23); k++) {
        const seed = age ? parent.seed : k
        const action = k ? impulse(k - 1 + visits % 11, age, until, fine) : undefined
        const pulses = age && action ? parent.pulses.concat([action]) : parent.pulses
        const path = {seed, pulses, snap: parent.snap, cost: parent.cost}
        const error = run(path, age, until)
        if (error === undefined) {
          farthest = Math.max(farthest, b.time - contact.time)
          continue
        }
        const force = action ? action.slice(2).reduce((sum, v) => sum + v * v, 0) : 0
        const cost = error + parent.cost * .21 + force * .00004
        choices.push({...path, cost, arm: com[3] - body[ARM], ankle: s.q[11], vx: s.vx, vz: s.vz})
      }
    }
    // A contact transition may be shorter than the search interval.
    // Shorten it locally and include directed extension torques.
    for (let pass = 0; pass < 3 && !choices.length; ++pass) {
      if (pass === 1) until = age + Math.max(2, Math.ceil((farthest - age) * .7))
      if (pass === 2) until = age + Math.min(2, until - age)
      for (const parent of beam) {
        for (let k = 1; k <= 49; k++) {
          const v = impactProbe(k + pass * 18)
          const a = [2, 12, 25, 38, 51, 70, 100][k % 7]
          let action: Pulse
          if (k <= 14) action = [age, until, a, -a * (k <= 7 ? .35 : .82), 0, 0]
          else if (k <= 21) action = [age, until, 0, -a, 0, 0]
          else if (k <= 30) action = [age, until, v[3] * a, -a, v[2] * a, v[6] * a * .37]
          else if (k <= 35) action = [age, until, -a, -a * .4, 0, 0]
          else action = [age, until, v[3] * a, v[6] * a, v[2] * a * .74, v[1] * a * .57]
          const path = {...parent, pulses: parent.pulses.concat([action])}
          const error = run(path, age, until)
          if (error === undefined) continue
          choices.push({...path, cost: error + parent.cost * .21, arm: com[3] - body[ARM],
            ankle: s.q[11], vx: s.vx, vz: s.vz})
        }
      }
    }
    if (!choices.length) return false
    const selected: Choice[] = []
    for (const path of choices.sort((a, b) => a.cost - b.cost)) {
      if (selected.some(other => similar(path, other))) continue
      if (run(path, age, until) === undefined) continue
      // Alternate banks so that a sibling can still replay its parent.
      selected.push({...path, snap: b.snapshot(pool[bank + selected.length])})
      if (selected.length === WIDTH) break
    }
    if (!selected.length) return false
    beam = selected
    bank = WIDTH - bank
    visits++
    age = until
    if (age >= 360 && (visits % 7 === 0 || age > 720)) {
      for (const path of age > 500 ? beam : beam.slice(0, 1)) {
        restart(path)
        if (b.land(end, 4)) return true
      }
    }
  }
  return false
}

import type { MjData } from '@mujoco/mujoco'
import type { Pulse, Trim } from './controller.ts'
import type { Branch, Snapshot } from './rollout.ts'
import { impactProbe } from './search.ts'

const FORCE = [.3, 2, 1.36, .49, .8, 2.2, 3.8, 5.2]

/**
 * Search in the private integrator for a landing with uninterrupted
 * support. A brief torque change just before an unloading event often
 * avoids disturbing the rest of the absorption motion. Retry a longer
 * interval only when the shorter one could not delay the first failure.
 */
export function absorb(b: Branch, contact: Snapshot, trim: Trim, scratch: MjData, end: number) {
  trim.pulses = []
  let reach = 0, best = trim.absorb
  for (let k = 0; k < 16; k++) {
    trim.absorb = impactProbe(k)
    b.restore(contact, trim)
    if (b.land(end, 4)) return true
    const age = b.time - contact.time
    if (age > reach) {
      reach = age
      best = trim.absorb
    }
  }
  if (!reach) return false
  trim.absorb = best
  const limit = b.steps + 10_500
  for (let pass = 0; pass < 8 && b.steps < limit; pass++) {
    let chosen: Pulse | undefined
    for (const ahead of [5, 14, 32, 69]) {
      const stop = reach
      const from = Math.max(0, stop - ahead)
      b.restore(contact, trim)
      if (!b.until(contact.time + from, true)) return false
      const start = b.snapshot(scratch)
      for (let k = 1; k <= 36; k++) {
        const v = impactProbe(k), gain = FORCE[k % FORCE.length]
        const pulse: Pulse = [from, stop - 1 + k % 3,
          v[3] * gain * 1.6, v[6] * gain, v[1] * gain, v[2] * gain]
        trim.pulses.push(pulse)
        b.restore(start, trim)
        if (b.land(end, 4)) return true
        trim.pulses.pop()
        const age = b.time - contact.time
        if (age > reach) {
          reach = age
          chosen = pulse
        }
        if (reach - from > ahead + 70 || b.steps > limit) break
      }
      if (chosen || from === 0 || b.steps > limit) break
    }
    if (!chosen || (pass > 3 && reach > 1200)) break
    trim.pulses.push(chosen)
  }
  return false
}

function impulse(from: number, age: number, k: number, direction: number, side: number): Pulse {
  const torque = [2.7, 6, 12, 18, 28, 40, 60, 95][k % 8]
  const v = impactProbe(k + 1)
  if (direction) {
    const stop = age + [2, 8, 22, 46, 86][k % 5]
    return [from, stop, direction * torque, k < 8 ? 0 : k < 16 ? -.52 * torque : v[1] * torque * .7,
      k < 16 ? 0 : v[2] * torque * .56, k < 16 ? 0 : v[3] * torque * .27]
  }
  const stop = age + k % 4
  if (k < 8) return [from, stop, side * torque, -torque * .9, 0, 0]
  if (k < 16) return [from, stop, 0, -torque, 0, 0]
  return [from, stop, v[1] * torque, -torque * .67, v[3] * torque, v[2] * torque * .45]
}

/** When a small adjustment is insufficient, work backwards from the
 * first loss of support or ankle stop. Accept a change only if the entire
 * valid prefix grows. A successful trial still has to settle normally. */
export function protect(b: Branch, contact: Snapshot, trim: Trim, scratch: MjData, end: number) {
  const limit = b.steps + 15_000
  const failure = () => ({age: b.time - contact.time, direction: b.ankleDirection()})
  const seeds = []
  trim.pulses = []
  for (let k = 0; k < 15; k++) {
    trim.absorb = impactProbe(k)
    b.restore(contact, trim)
    if (b.land(end, 4)) return true
    seeds.push({...failure(), input: trim.absorb})
  }
  for (const seed of seeds.sort((a, b) => b.age - a.age).slice(0, 2)) {
    trim.absorb = seed.input
    trim.pulses = []
    let best = {age: seed.age, direction: seed.direction}
    for (let pass = 0; pass < 16 && b.steps < limit; ++pass) {
      const {age, direction} = best
      let chosen: Pulse | undefined
      for (const look of direction ? [12, 32, 55, 87] : [5, 14, 26, 52]) {
        const from = Math.max(0, age - look)
        b.restore(contact, trim)
        if (!b.until(contact.time + from, true)) return false
        const start = b.snapshot(scratch)
        const side = b.s.solePitch >= 0 ? 1 : -1
        for (let k = 0; k < 31; k++) {
          const pulse = impulse(from, age, k, direction, side)
          trim.pulses.push(pulse)
          b.restore(start, trim)
          if (b.land(end, 4)) return true
          trim.pulses.pop()
          if (b.time - contact.time > best.age) {
            best = failure()
            chosen = pulse
          }
          if (best.age > age + 75 || b.steps > limit) break
        }
        if (best.age > age + 8 || b.steps > limit || !from) break
      }
      if (!chosen || best.age > 1200) break
      trim.pulses.push(chosen)
    }
  }
  return false
}

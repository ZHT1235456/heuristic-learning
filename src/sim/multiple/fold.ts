import type { MjData } from '@mujoco/mujoco'
import { FOLD_JOINTS, FOLD_TIMES, type Trim } from './controller.ts'
import type { Launch } from './release.ts'
import type { Branch, Snapshot } from './rollout.ts'
import { dot, improve, type Fit } from './search.ts'
import { RAD } from '../model.ts'
import type { Objective } from './target.ts'

const SCALE = FOLD_TIMES.slice(1).flatMap(() => [4, 5, 3, 3, 2, 1.1, 1.6, 4, 5, 1.5])

/** A small shoulder-rate error at release can bring a wrist into a
 * shin well before the first turn. Fit four early torque intervals
 * against measured joint angles and rates before closing the tuck. */
export function alignFold(b: Branch, initial: Snapshot, ref: Objective, seed: Launch, scratch: MjData) {
  if (!ref.fold) return
  const goal = ref.fold
  const trim: Trim = {...seed.trim, air: Math.round(ref.air)}
  b.restore(initial, trim)
  if (!b.push()) return
  const start = b.snapshot(scratch)
  function sample(x: number[]): Fit | undefined {
    trim.fold = x
    b.restore(start, trim)
    if (!b.fly(FOLD_TIMES.at(-1)!)) return
    const s = b.s
    const error = [(s.pitch / RAD - goal[0]) / .28, (s.v[4] - goal[1]) / .28]
    for (const [i, j] of FOLD_JOINTS.entries()) {
      error.push((s.q[j + 7] - goal[2 * i + 2]) / RAD / .13, (s.v[j + 6] - goal[2 * i + 3]) / .089)
    }
    error.push(...x.map((v, j) => v / SCALE[j] * .17))
    return {x, error, cost: dot(error, error)}
  }
  let base = sample(SCALE.map(() => 0))
  if (!base) {
    // A shoulder can hit its pitch stop before the 78 ms measurement
    // while its own motor is already saturated. Ease the waist torque
    // through 62 ms to change the shoulders' motion relative to the
    // torso. Only a full, limit-respecting flight segment can seed the fit.
    const waist = FOLD_JOINTS.indexOf(14)
    for (const amount of [.35, .7, 1.2, 2.1, 3.5, 5, 7, 10, 14, 18]) {
      const x = SCALE.map(() => 0)
      for (let i = 0; i < FOLD_TIMES.length - 2; i++) x[i * FOLD_JOINTS.length + waist] = -amount
      base = sample(x)
      if (base) break
    }
    if (!base) return
  }
  let best = base
  for (const step of [.11, .031, .009, .001]) {
    const prev = best.cost
    improve(best, x => {
      const r = sample(x)
      if (r && r.cost < best.cost) best = r
      return r
    }, SCALE, step, .05, 1.7)
    if (best.cost < .036 || best.cost === prev) break
  }
  return {...seed, trim: {...seed.trim, fold: best.x}}
}

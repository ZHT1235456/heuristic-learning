import type { MjData } from '@mujoco/mujoco'
import { RAD } from '../model.ts'
import { FINAL_PUSH, type Trim } from './controller.ts'
import type { Branch, Snapshot } from './rollout.ts'
import { dot, improve, impactProbe, type Fit } from './search.ts'
import { stabilize } from './stabilize.ts'
import { BEFORE, residual, type Objective } from './target.ts'

const NORM = FINAL_PUSH.slice(1).flatMap(() => [5, 6, 2, 4, 2, 1.3, 1.6])
const GAIN = [4.5, 4.1, 3.8, 3.1, 3.1, 2.1, 1.4, 1.1, 1.25, 1.44, 1.48, 2, 1.35, 1.7]
// Body pitch (degrees), clearance (mm), moment arm (mm), sole inclination (degrees).
const BIASES = [
  [0, 0, 0, 0], [-.45, .45, .5, 0], [-.12, -.22, 1.25, .1],
  [.11, .7, -.85, -.12], [0, -.18, -1.6, .05], [-.18, .27, .1, -.15],
]

/** Resolve the last few milliseconds of flight at finer temporal
 * resolution. Only the torques are transferred to the main rollout.
 * All six impact targets start from the same airborne state. */
export function finish(b: Branch, initial: Snapshot, trim: Trim, ref: Objective, slope: number,
                       dx: number, opening: MjData, impact: MjData, pool: MjData[], end: number) {
  if (!ref.landing) return false
  trim.pulses = []
  trim.finish = undefined
  b.restore(initial, trim)
  const start = b.push(), duration = trim.air + trim.stretch
  if (!start || !b.fly(duration - FINAL_PUSH[0])) return false
  const late = b.snapshot(opening)
  const pelvis = Math.min(0, start.pelvis / RAD - ref.take[0] + .23)
  const torso = Math.min(0, start.torso / RAD - ref.take[0] - ref.take[1] + .23)

  function fit([pitch, lift, arm, sole]: number[], seed?: number[]) {
    function sample(x: number[]): Fit | undefined {
      trim.finish = x
      b.restore(late, trim)
      if (!b.fly(duration - BEFORE)) return
      const e = residual(b, ref, slope, dx)
      e[0] -= lift / .6
      e[1] -= arm / 1.5
      e[2] -= sole / .12
      e[3] -= (pelvis + pitch) / .49
      e[4] -= (torso + pitch) / .46
      const error = e.map((v, i) => v * (GAIN[i] ?? .85)).concat(x.map((v, i) => v * .046 / NORM[i]))
      return {x, error, cost: dot(error, error)}
    }
    const base = sample(seed ?? NORM.map(() => 0))
    if (!base) return
    let best = base
    for (const step of seed ? [.033, .009] : [.18, .047, .013, .0041]) {
      const old = best.cost
      improve(best, x => {
        const trial = sample(x)
        if (trial && trial.cost < best.cost) best = trial
        return trial
      }, NORM, step, .019, 1.84)
      if (old === best.cost && step < .014) break
    }
    return best.x
  }

  let seed: number[] | undefined
  let longest = 0, selected: number[] | undefined
  for (const bias of BIASES) {
    const torques = fit(bias, seed)
    if (!torques) continue
    seed ??= torques
    trim.finish = torques
    b.restore(late, trim)
    const hit = b.fly(1010, true)
    if (!hit || hit === true || Math.min(start.pelvis - hit.pelvis, start.torso - hit.torso) / RAD < 1440) continue
    const contact = b.snapshot(impact)
    for (let k = 0; k < 5; k++) {
      trim.absorb = impactProbe(k)
      b.restore(contact, trim)
      if (b.land(end, 4)) return true
      if (b.time - contact.time > longest) {
        longest = b.time - contact.time
        selected = torques
      }
    }
  }
  if (!selected) return false
  trim.finish = selected
  b.restore(late, trim)
  if (!b.fly(1010, true)) return false
  const contact = b.snapshot(impact)
  return stabilize(b, contact, trim, pool, ref.landing, end, false) ||
    stabilize(b, contact, trim, pool, ref.landing, end, true)
}

import type { Motion } from '../physics.ts'
import { CHANNEL as ch, LEFT_FOOT, RIGHT_FOOT, STRIDE, RAD } from '../model.ts'

export const AXES = [0, 3, 4, 14, 15, 18, 16]
export const BEFORE = 4

/** A few scalar targets from a run at the closest calibrated ground.
 * Only used for nearby, non-calibrated conditions. No pose is copied to
 * the new simulation, whose gravity, plane and contacts stay unchanged. */
export function objective(m: Motion) {
  const {frames, touchdown, liftoff, ground} = m
  const at = (t: number, index: number) => frames[t * STRIDE + index]
  let start = liftoff
  while (start < m.apex && at(start, ch.clearance) <= .003) start++
  const t = touchdown - BEFORE
  const left = ch.pose + LEFT_FOOT * 7
  const right = ch.pose + RIGHT_FOOT * 7
  const x = at(t, left + 3), y = at(t, left + 4), z = at(t, left + 5), w = at(t, left + 6)
  const foot = Math.atan2(2 * (z * y + x * w), 1 - 2 * (x * x + y * y)) / RAD + ground.slope
  const joint = (a: number, j: number) => at(a, ch.angle + j)
  return {
    air: touchdown - start,
    delay: start - liftoff,
    height: at(touchdown, ch.y) * Math.cos(ground.slope * RAD) - at(touchdown, ch.z) * Math.sin(ground.slope * RAD),
    momentum: at(start, ch.angularMomentum),
    pitch: at(start, ch.pitch) / RAD,
    vx: at(start, ch.forwardSpeed),
    before: {
      gap: at(t, ch.clearance), foot,
      dx: at(t, ch.z) - (at(t, left + 2) + at(t, right + 2)) * .5,
      pelvis: at(t, ch.pitch) / RAD,
      torso: at(t, ch.torsoPitch) / RAD,
      rate: at(t, ch.pitchSpeed),
      angles: AXES.map(j => joint(t, j) / RAD + (j === 4 ? ground.slope : 0)),
      speeds: AXES.map(j => (joint(t + 1, j) - joint(t - 1, j)) * 500),
    },
  }
}

export type Objective = ReturnType<typeof objective>

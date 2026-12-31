import type { Branch } from './rollout.ts'
import type { Motion } from '../physics.ts'
import type { Sensors } from '../controller.ts'
import type { Surface } from '../ground.ts'
import { CHANNEL as ch, LEFT_FOOT, RIGHT_FOOT, STRIDE, RAD } from '../model.ts'
import { FOLD_JOINTS, FOLD_TIMES } from './controller.ts'
import { weights } from './program.ts'
import { landingReference } from './stabilize.ts'

export const AXES = [0, 3, 4, 14, 15, 18, 16]
export const BEFORE = 4

// When measuring the short toe push, velocities obtained by differencing
// positions straddle the switch from extension to braking. Capture the
// actual solver velocities instead. Retain only the measurements used by
// the cost functions for launch, opening and impact.
export function captureRelease(duration: number) {
  const fold = new Float64Array(2 + 2 * FOLD_JOINTS.length)
  const width = AXES.length + 3
  const data = new Float64Array((duration + 1) * width)
  return {
    landing: landingReference(),
    fold,
    record(t: number, s: Sensors, air: number) {
      if (air === FOLD_TIMES.at(-1)) {
        fold[0] = s.pitch / RAD
        fold[1] = s.v[4]
        for (const [i, j] of FOLD_JOINTS.entries()) {
          fold[2 * i + 2] = s.q[7 + j]
          fold[2 * i + 3] = s.v[6 + j]
        }
      }
      const i = t * width
      data[i] = s.pitch / RAD
      data[i + 1] = s.q[7 + 14] / RAD
      data[i + 2] = s.v[4]
      for (let k = 0; k < AXES.length; ++k) data[i + 3 + k] = s.v[6 + AXES[k]]
    },
    read(t: number) {
      const i = t * width
      return {pitch: data[i], waist: data[i + 1], rate: data[i + 2],
        speeds: Array.from(data.subarray(i + 3, i + width))}
    },
  }
}

/** Observables at release and shortly before impact. These are used in
 * the cost function only. No state is written into the live simulation. */
export function objective(m: Motion, measured?: ReturnType<typeof captureRelease>) {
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
  const toe = measured?.read(liftoff)
  const launch = measured?.read(start)
  return {
    ...(measured ? {fold: measured.fold.slice(), landing: measured.landing.read()} : {}),
    ms: start,
    rate: launch?.rate ?? at(start, ch.pitchSpeed),
    take: [toe?.pitch ?? at(liftoff, ch.pitch) / RAD, toe?.waist ?? joint(liftoff, 14) / RAD],
    release: AXES.map(j => joint(start, j) / RAD),
    speeds: launch?.speeds ?? AXES.map(j => (joint(start + 1, j) - joint(start - 1, j)) * 500),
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
      speeds: measured?.read(t).speeds ?? AXES.map(j => (joint(t + 1, j) - joint(t - 1, j)) * 500),
    },
  }
}

export type Objective = ReturnType<typeof objective>

/** Use exactly the same weighting as for the motor references. This keeps
 * the objective continuous when two measured surfaces are equidistant. */
export function interpolateObjective(ground: Surface, samples: Objective[]): Objective {
  const w = weights(ground)
  const mean = (get: (s: Objective) => number) =>
    samples.reduce((sum, s, i) => sum + w[i] * get(s), 0)
  const vector = (get: (s: Objective) => number[]) => AXES.map((_, k) => mean(s => get(s)[k]))
  function interpolate(field: 'landing' | 'fold') {
    const first = samples[0][field]
    if (!first) return
    const output = new Float64Array(first.length)
    for (const [i, sample] of samples.entries()) {
      const values = sample[field]!
      for (let j = 0; j < output.length; ++j) output[j] += w[i] * values[j]
    }
    return output
  }
  return {
    ...(samples[0].landing ? {landing: interpolate('landing')} : {}),
    ...(samples[0].fold ? {fold: interpolate('fold')} : {}),
    ms: mean(s => s.ms), rate: mean(s => s.rate),
    take: [mean(s => s.take[0]), mean(s => s.take[1])],
    release: vector(s => s.release), speeds: vector(s => s.speeds),
    air: mean(s => s.air), delay: mean(s => s.delay), height: mean(s => s.height),
    momentum: mean(s => s.momentum), pitch: mean(s => s.pitch), vx: mean(s => s.vx),
    before: {
      gap: mean(s => s.before.gap), foot: mean(s => s.before.foot), dx: mean(s => s.before.dx),
      pelvis: mean(s => s.before.pelvis), torso: mean(s => s.before.torso), rate: mean(s => s.before.rate),
      angles: vector(s => s.before.angles), speeds: vector(s => s.before.speeds),
    },
  }
}

const ANGLES = [1.2, 1.4, 1.8, 1, 3, 3, 3]
const SPEEDS = [1.3, 1.5, 2, 1.5, 2, 3, 3]

export function residual(b: Branch, ref: Objective, slope: number, dx: number) {
  const {data, s} = b
  const left = LEFT_FOOT + 1, right = RIGHT_FOOT + 1
  const axes = data.xmat, body = data.xpos, target = ref.before
  const sole = Math.atan2(axes[9 * left + 2], axes[9 * left]) / RAD + slope
  const arm = data.subtree_com[3] - (body[3 * left] + body[3 * right]) * .5
  const error = [
    (s.footClearance - target.gap) / .0006, (arm - target.dx - dx) / .0015,
    (sole - target.foot) / .12, (s.pitch / RAD - target.pelvis) / .49,
    (b.torsoPitch() / RAD - target.torso) / .46, (s.v[4] - target.rate) / .9,
  ]
  for (const [i, j] of AXES.entries()) {
    error.push((s.q[7 + j] / RAD + (j === 4 ? slope : 0) - target.angles[i]) / ANGLES[i])
    error.push((s.v[6 + j] - target.speeds[i]) / SPEEDS[i])
  }
  return error
}

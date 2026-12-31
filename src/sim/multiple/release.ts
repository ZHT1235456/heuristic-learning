import { RAD } from '../model.ts'
import type { ContactPlane } from '../planner.ts'
import { Trim, type PushCorrection } from './controller.ts'
import type { Branch, Snapshot } from './rollout.ts'
import { dot, improve, type Fit } from './search.ts'
import { AXES, type Objective } from './target.ts'

// Units are degrees for two sets of seven joint references and N·m for
// the final ankle braking impulse. The force limits stay in MotorBank.
const PUSH = [1, 1, 1, .82, 1.55, 1.35, 1.5, 1, 1, 1, 1, 2, 2, 1.5, 46]
const ANGLE = [1.08, 1.4, .87, 1, 1, 2.4, 2.1]
const RATE = [1.4, 1.45, 2.2, .84, 1.4, 2.2, 2]

export interface Launch extends Fit {
  trim: Trim
  dt: number
  dh: number
  dv: number
}

type Schedule = 'arc' | 'phase' | 'early' | 'short' | 'long'

// The last extension can cross a contact boundary between two samples.
// Use the signed foot clearance on both sides, in addition to the actual
// takeoff angles and momentum. A delayed launch spends some rotation on
// the ground even when the rest of the trajectory is a good match.
function measure(b: Branch, start: Snapshot, ref: Objective, plane: ContactPlane, mode: Schedule,
                 scale: number[], x: number[], release: PushCorrection): Launch | undefined {
  const trim = new Trim()
  trim.release = release
  b.restore(start, trim)
  const takeoff = b.push(release.brake)
  if (!takeoff || b.time !== release.depart) return
  const {s, data} = b
  const h = plane.normal(data.subtree_com, 3) - ref.height
  const v = plane.normal(data.subtree_linvel, 3), g = 9.81 * plane.nz
  const dt = (v + Math.sqrt(Math.max(0, v * v + 2 * g * h))) * 1000 / g - ref.air
  const dh = data.subtree_angmom[4] - ref.momentum, dv = s.vx - ref.vx
  const dp = s.pitch / RAD - ref.pitch
  const pelvis = takeoff.pelvis / RAD - ref.take[0]
  const torso = takeoff.torso / RAD - ref.take[0] - ref.take[1]
  const phase = dh * 65 - dt * 1.66 + dp - .42 * pelvis - .58 * torso
  const angle = dh * 72 - dt * 1.61 + dp - .41 * pelvis - .59 * torso
  const error = mode === 'arc'
    ? [dv / .005, (dh + .006) / .006, dt / .39, dp / .42]
    : mode === 'phase'
    ? [dv / .0041, (dh + .003) / .022, dt / .88, (phase + .63) / .74, dp / .53]
    : mode === 'early'
    ? [dv / .005, (dh + .004) / .021, dt / .65, (angle + .2) / .72, dp / .46]
    : [dv / .0034, (dh + .004) / .01, dt / .392, (angle + .22) / .56, dp / .28]

  error.push((s.v[4] - ref.rate) / .6, pelvis / .83, ((takeoff.torso - takeoff.pelvis) / RAD - ref.take[1]) / .95)
  for (const [i, j] of AXES.entries()) {
    error.push((s.q[7 + j] / RAD - ref.release[i]) / ANGLE[i], (s.v[6 + j] - ref.speeds[i]) / RATE[i])
  }
  const extension = s.q[11] / RAD - ref.release[2] + (s.v[10] - ref.speeds[2]) * .25
  const {gap, previousGap, delay} = takeoff
  if (mode === 'short') {
    error.push(Math.max(0, extension + .03) * 15, Math.max(0, .004 - gap) / .009,
      Math.max(0, previousGap + .005) / .012, 3.2 * (delay - ref.delay))
  } else if (mode === 'long') {
    error.push(Math.max(0, extension + .045) * 12, Math.max(0, .012 - gap) / .012,
      Math.max(0, previousGap + .01) / .018, 1.4 * (delay - ref.delay))
  } else if (mode === 'early') {
    error.push(Math.max(0, extension - .015) * 16, 4.5 * (delay - ref.delay))
  } else {
    error.push(mode === 'phase' ? Math.max(0, extension - .055) * 12 : Math.max(0, extension + .075) * 11)
  }
  const damping = mode === 'short' ? .103 : mode === 'phase' ? .094 : mode === 'early' ? .14 : .18
  error.push(...x.map((v, i) => v * damping / scale[i]))
  const cost = dot(error, error)
  if (!Number.isFinite(cost)) return
  return {x, error, trim, cost, dt, dh, dv}
}

function rank(all: Launch[]) {
  const unique: Launch[] = []
  for (const r of all.sort((a, b) => a.cost - b.cost)) {
    if (unique.some(a => a.error.slice(0, 20).every((v, j) => Math.abs(v - r.error[j]) < .15))) continue
    unique.push(r)
    if (unique.length === 8) break
  }
  return unique
}

export interface Window {
  lead: number
  switchAt: number
  mode: 'arc' | 'phase' | 'early'
}

/** Search for a comparable ballistic arc and angular impulse, including
 * the toe release transient. All distances use the current contact plane. */
export function launches(b: Branch, initial: Snapshot, ref: Objective, plane: ContactPlane, window: Window) {
  const {lead, switchAt, mode} = window
  const early = mode === 'early', retime = mode !== 'arc'
  const all: Launch[] = []
  let best: Launch | undefined
  const depart = Math.round(ref.ms)
  function probe(x: number[]) {
    const release = {lead, switchAt, depart, brake: depart - Math.round(ref.delay), bias: x}
    const r = measure(b, initial, ref, plane, mode, PUSH, x, release)
    if (!r) return
    if (!best || r.cost < best.cost) best = r
    all.push(r)
    return r
  }

  const origin = probe(PUSH.map(() => 0))
  if (!origin || origin.cost > (early ? 2.6 : retime ? 3 : 2)) {
    const widths = early ? [.002, .018, .083, .185, .4, .55, .029, .014]
      : retime ? [.005, .087, .031, .27, .565] : [.01, .19, .061, .43]
    for (let j = 0; j < (early ? 72 : retime ? 43 : 31); j++) {
      const spread = widths[j % widths.length]
      probe(PUSH.map((v, i) => v * spread * (early ? Math.cos((i + 1.163) * (j + 24.7) * 2.718)
        : Math.sin((i + 1.37) * (j + 12.7) * 3.54))))
    }
  }
  if (retime) {
    // Explore distinct contact histories before refining the best one.
    const starts: Launch[] = []
    for (const x of all.slice().sort((a, b) => a.cost - b.cost).slice(0, 15)) {
      if (starts.some(q => q.error.slice(0, 8).every((v, j) => Math.abs(v - x.error[j]) < 2))) continue
      starts.push(x)
      if (starts.length === (early ? 3 : 2)) break
    }
    if (origin && starts.length < 3 && !starts.includes(origin)) starts.push(origin)
    const refine = (base: Launch, step: number) => {
      let local = base
      improve(base, x => {
        const v = probe(x)
        if (v && v.cost < local.cost) local = v
        return v
      }, PUSH, Math.abs(step), .055, .41, step < 0)
      return local
    }
    for (let seed of starts) {
      for (const step of early ? [.003, -.00024, .000022] : [.018, -.00087, .000018]) seed = refine(seed, step)
      if (best && best.cost < 2.8) break
    }
    const steps = early ? [.00058, -.000044, .0000035, -3.2e-7, 3.4e-8, -4e-9, 6e-10]
      : [.0041, -.00037, .00003, -2.1e-6, 2.5e-7, -2.5e-8, 4e-9, 1e-9]
    for (const step of steps) {
      if (!best || best.cost < .63) break
      refine(best, step)
    }
  } else {
    const radii = [.022, .006, .002, .00058, .00023, .000094, .000028, .000006, .0027, .00003, .000008, .000004]
    for (const [i, step] of radii.entries()) {
      if (!best) break
      improve(best, probe, PUSH, step, .037, .47, i % 2 === 1)
      if (best.cost < .095) break
    }
  }
  return rank(all)
}

// (interval, actuator group, signed scale in N·m). The finest intervals
// straddle the last four milliseconds of toe support. The directions
// account for motors which can already be saturated in extension.
const INPUTS = [
  [0, 1, 22], [0, 2, -8], [1, 1, 28], [1, 2, -5],
  [2, 0, -5], [2, 1, 20], [2, 2, -7], [2, 3, 8], [3, 1, 25], [3, 2, -13],
  [4, 0, 17], [4, 1, 24], [4, 2, -17], [5, 0, 20], [5, 1, 32], [5, 2, -20],
  [6, 0, 16], [6, 1, 34], [6, 2, -27], [7, 0, 11], [7, 1, 16], [7, 2, 14], [7, 3, 16],
]
const SCALE = INPUTS.map(row => Math.abs(row[2]))

/** Refine only the short ending of an already simulated launch.
 * Replaying the prefix once makes the denser torque search affordable. */
export function refineRelease(b: Branch, initial: Snapshot, ref: Objective, plane: ContactPlane,
                              seed: Launch, short: boolean, scratch: Snapshot['data']) {
  const base = seed.trim.release!
  const edges = (short ? [17, 14, 11, 8, 7, 6, 5, 4] : [27, 19, 15, 10, 7, 6, 5, 4])
    .map(t => t + Math.round(ref.delay) - 4)
  edges.push(0)
  b.restore(initial, seed.trim)
  if (!b.until(base.depart - edges[0])) return []
  const start = b.snapshot(scratch)
  const all: Launch[] = []
  let best: Launch | undefined
  function probe(x: number[]) {
    const torques = Array.from({length: 8}, () => [0, 0, 0, 0])
    INPUTS.forEach(([i, j, s], k) => { torques[i][j] = short ? x[k] * Math.sign(s) : x[k] })
    const release = {...base, impulse: {edges, torques}}
    const r = measure(b, start, ref, plane, short ? 'short' : 'long', SCALE, x, release)
    if (!r) return
    if (!best || r.cost < best.cost) best = r
    all.push(r)
    return r
  }
  function step(from: Launch, radius: number) {
    let local = from
    improve(from, x => {
      const result = probe(x)
      if (result && result.cost < local.cost) local = result
      return result
    }, SCALE, Math.abs(radius), .084, .76, radius < 0)
    return local
  }

  probe(SCALE.map(() => 0))
  const widths = short ? [.015, .055, .135, .32, .51, .005, .062, .09, .2, .23, .042, .0031]
    : [.025, .012, .07, .18, .005, .085]
  for (let j = 0; j < (short ? 108 : 22); j++) {
    const w = widths[j % widths.length]
    probe(SCALE.map((v, i) => v * w * (short
      ? Math.sin((i + 4.65) * (j + 5.19) * 13.33)
      : Math.cos((i + 3.88) * (j + 7.7) * 1.618))))
  }
  if (short) {
    const starts: Launch[] = []
    for (const q of all.slice().sort((a, b) => a.cost - b.cost)) {
      if (starts.some(x => q.error.slice(0, 8).every((v, j) => Math.abs(v - x.error[j]) < 1.35))) continue
      starts.push(q)
      if (starts.length === 4) break
    }
    for (let q of starts) {
      for (const r of [.0063, .00073, -.000148, .000014, .0000015]) q = step(q, r)
      if (best && best.cost < 1.1) break
    }
  }
  const radii = short ? [.00082, .00003, -.0000023, .00000043, -.000000054, .000000009, .0000000008]
    : [.017, -.006, .0016, -.0004, .000082, -.000012, .000002, -.0000003, .000043, .000003, -.00000017, .000000018]
  for (const r of radii) {
    if (!best || best.cost < (short ? .17 : .18)) break
    step(best, r)
  }
  return rank(all)
}

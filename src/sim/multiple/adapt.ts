import type { MainModule, MjData, MjModel } from '@mujoco/mujoco'
import { clamp, type Sensors } from '../controller.ts'
import type { Surface } from '../ground.ts'
import { RAD } from '../model.ts'
import type { ContactPlane } from '../planner.ts'
import { planFour } from './four.ts'
import { MultiController, Trim } from './controller.ts'
import { launches, refineRelease, type Launch, type Window } from './release.ts'
import { branch, type Branch } from './rollout.ts'
import { aim, impactProbe, launchProbe, refinePush } from './search.ts'
import { residual, BEFORE, type Objective } from './target.ts'

interface Candidate {
  trim: Trim
  score: number
  dx: number
}

/** Estimate time to the nominal COM height along the actual surface normal.
 * A slightly faster rotation can compensate for a shorter ballistic arc. */
function launchScore(b: Branch, ref: Objective, plane: ContactPlane, turns: number, delay: number) {
  const gravity = 9.81 * plane.nz
  const h = plane.normal(b.data.subtree_com, 3) - ref.height
  const v = plane.normal(b.data.subtree_linvel, 3)
  const dt = (v + Math.sqrt(Math.max(0, v * v + 2 * gravity * h))) * 1000 / gravity - ref.air
  const dh = b.data.subtree_angmom[4] - ref.momentum
  const dv = b.s.vx - ref.vx
  const tilt = b.s.pitch / RAD - ref.pitch
  const miss = dh * (turns === 2 ? 39 : 52) - dt * (turns === 2 ? 1.11 : 1.53) + tilt
  const ticks = Math.round(dt)
  const score = (dv / .007) ** 2 + (dt / 1.5) ** 2 + ((dt - ticks) / .36) ** 2 +
    (miss / .9) ** 2 + .47 * (delay - ref.delay) ** 2 + (tilt / .57) ** 2
  return {ticks, miss, score, dh, dv}
}

/** Replan near a calibrated ground, before the final push. All rollouts
 * use the real contact parameters. Only the motor trim is returned. */
export function adapt(mj: MainModule, model: MjModel, live: MjData, trial: MjData,
                      opening: MjData, impact: MjData, plane: ContactPlane,
                      ground: Surface, turns: 2 | 3 | 4, s: Sensors, ref: Objective, end: number,
                      support?: (solePitch: number) => void, push?: MjData, pool: MjData[] = []) {
  const ctr = new MultiController(model.actuator_ctrlrange, ground, turns, support)
  const b = branch(mj, model, trial, plane, ctr)
  const {pitch, vx, vz, contacts, footClearance, solePitch} = s
  const initial = {data: live, time: ctr.planAt, takeoff: -1, touch: -1,
    observation: {pitch, vx, vz, contacts, footClearance, solePitch}}
  if (turns === 4 && push) {
    return planFour(b, initial, plane, ref, model.body_subtreemass[1], end, push, opening, impact, pool)
  }
  const candidates: Candidate[] = []
  const mass = model.body_subtreemass[1]
  function evaluate(push: number[]) {
    const trim = new Trim()
    trim.push = push
    b.restore(initial, trim)
    const launch = b.push()
    if (!launch) return
    const {score, ticks, miss, dh, dv} = launchScore(b, ref, plane, turns, launch.delay)
    if (Math.abs(ticks) > 10 || !Number.isFinite(score)) return
    trim.stretch = ticks
    if (turns === 2) trim.yaw = clamp(-miss * 1.05, -6, 6)
    // Aim to preserve angular momentum about the ankle at impact.
    const dx = clamp(-(dh / mass + .6 * dv) / 4, -.004, .004)
    candidates.push({score, dx, trim})
  }
  function attempt({trim, dx}: Candidate, extra: boolean) {
    b.restore(initial, trim)
    const start = b.push()
    if (!start || !b.fly(610)) return
    const mid = b.snapshot(opening)
    // Interpolated flight times have fractional milliseconds. Rollouts
    // advance on integer ticks, so a small positive residual must not
    // delay opening by an entire step.
    const target = Math.round(ref.air) + trim.stretch - BEFORE
    const optimal = aim(offset => {
      trim.open = offset
      b.restore(mid, trim)
      if (!b.fly(target)) return
      return residual(b, ref, plane.slope, dx)
    })
    // A toe-first impact can rebound before the absorption controller
    // has time to react. Also test the sole angle *before* first contact.
    const approaches = [[1, 0], [.55, 0], [0, 0]]
    if (extra) approaches.push([1, 1.2], [1, -1.2], [1, .6], [1, -.6])
    for (const [scale, ankle] of approaches) {
      trim.open = optimal.map(x => x * scale)
      trim.open[2] += ankle
      b.restore(mid, trim)
      const last = b.fly(930, true)
      if (!last || last === true || Math.min(start.pelvis - last.pelvis, start.torso - last.torso) < turns * 2 * Math.PI) continue
      const contact = b.snapshot(impact)
      const probes = ankle ? 12 : extra ? 48 : 24
      for (let k = 0; k < probes; k++) {
        trim.absorb = impactProbe(k)
        b.restore(contact, trim)
        if (b.land(end, turns)) return trim
      }
    }
  }

  const rank = (a: Candidate, b: Candidate) => a.score - b.score
  for (let i = 0; i < 72; i++) evaluate(launchProbe(i))
  const initialSet = candidates.sort(rank).slice(0, 6)
  for (const candidate of initialSet) {
    const adjustment = attempt(candidate, false)
    if (adjustment) return adjustment
  }
  // If none of the coarse pushes is feasible, probe around the best
  // three and shrink the perturbations. Stop at a fixed computation budget.
  const tried = new Set(initialSet)
  for (let pass = 0; initialSet.length && pass < 4; pass++) {
    const centers = candidates.slice(0, 3)
    for (let i = 0; i < 48; ++i) {
      evaluate(refinePush(centers[i % centers.length].trim.push, pass * 48 + i))
    }
    candidates.sort(rank)
    for (const candidate of candidates.slice(0, pass < 3 ? 4 : 10)) {
      if (tried.has(candidate)) continue
      tried.add(candidate)
      const adjustment = attempt(candidate, true)
      if (adjustment) return adjustment
    }
  }

  // If the toes unload on a different tick, a single smooth correction
  // may leave an excessive velocity error. Reuse the two-stage push and
  // terminal torque fit from the four-turn solver. Both windows fit in
  // the original 104 ms planning interval. Keep the usual flight, pitch
  // and landing checks even for the more precise release.
  function checkRelease(group: Launch[]) {
    for (const {trim, dt, dh, dv, cost} of group.slice(0, 4)) {
      if (cost >= 100 || Math.abs(dt) > 10) continue
      trim.stretch = Math.round(dt)
      const dx = clamp(-(dh / mass + .6 * dv) / 4, -.008, .008)
      const result = attempt({trim, score: cost, dx}, true)
      if (result) return result
    }
  }
  const windows: Window[] = [
    {lead: 99, switchAt: 42, mode: 'arc'},
    {lead: 83, switchAt: 34, mode: 'phase'},
  ]
  for (const window of windows) {
    const group = launches(b, initial, ref, plane, window)
    if (!group.length) continue
    const direct = checkRelease(group)
    if (direct) return direct
    const fine = checkRelease(refineRelease(b, initial, ref, plane, group[0], true, opening))
    if (fine) return fine
  }
}

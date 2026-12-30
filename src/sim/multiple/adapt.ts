import type { MainModule, MjData, MjModel } from '@mujoco/mujoco'
import { clamp, type Sensors } from '../controller.ts'
import type { Ground } from '../ground.ts'
import { LEFT_FOOT, RAD, RIGHT_FOOT } from '../model.ts'
import type { ContactPlane } from '../planner.ts'
import { MultiController, Trim } from './controller.ts'
import { branch, type Branch } from './rollout.ts'
import { aim, impactProbe, launchProbe, refinePush } from './search.ts'
import { AXES, BEFORE, type Objective } from './target.ts'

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

const ANGLES = [1.2, 1.4, 1.8, 1, 3, 3, 3]
const SPEEDS = [1.3, 1.5, 2, 1.5, 2, 3, 3]

function residual(b: Branch, ref: Objective, slope: number, dx: number) {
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

/** Replan near a calibrated ground, before the final push. All rollouts
 * use the real contact parameters. Only the motor trim is returned. */
export function adapt(mj: MainModule, model: MjModel, live: MjData, trial: MjData,
                      opening: MjData, impact: MjData, plane: ContactPlane,
                      ground: Ground, turns: 2 | 3, s: Sensors, ref: Objective, end: number) {
  const ctr = new MultiController(model.actuator_ctrlrange, ground, turns)
  const b = branch(mj, model, trial, plane, ctr)
  const {pitch, vx, vz, contacts, footClearance} = s
  const initial = {data: live, time: ctr.planAt, takeoff: -1, touch: -1,
    observation: {pitch, vx, vz, contacts, footClearance}}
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
    const target = ref.air + trim.stretch - BEFORE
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
  if (!initialSet.length) return
  const tried = new Set(initialSet)
  for (let pass = 0; pass < 4; pass++) {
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
}

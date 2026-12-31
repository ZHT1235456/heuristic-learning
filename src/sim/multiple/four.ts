import type { MjData } from '@mujoco/mujoco'
import { clamp } from '../controller.ts'
import { RAD } from '../model.ts'
import type { ContactPlane } from '../planner.ts'
import { absorb, protect } from './absorb.ts'
import { EARLY_LEAD, Trim, type Tuck } from './controller.ts'
import { alignFold } from './fold.ts'
import { finish } from './finish.ts'
import type { Branch, Snapshot } from './rollout.ts'
import { dot, improve, impactProbe, projection, type Fit } from './search.ts'
import { BEFORE, residual, type Objective } from './target.ts'
import { launches, refineRelease, type Launch, type Window } from './release.ts'

const OPEN = [1, 1, 1, 1, 1.8, 2, 2, 1.3, 1.3, 1.3, 1.2, 2, 2, 2]
const SHAPES: Tuck[] = [
  [0, 0, 0, 0], [.29, .25, 0, 0], [.68, .67, 0, 0], [.83, .44, -1.35, 0],
  [.52, .45, -.65, 0], [.4, .14, -1.4, -.25], [.55, .5, 1.4, .3], [.85, .2, -2.7, 0],
]

// Fine, signed offsets avoid a different set of wrist / shin and waist
// constraints when the larger tuck corrections are infeasible.
const SMALL_TUCKS: Tuck[] = [
  [0, 0, 0, 0], [.03, .03, 0, 0], [-.12, 0, 0, 0], [-.08, .1, 0, 0],
  [-.15, .15, 0, 0], [.1, .1, -.4, 0], [-.06, -.05, 0, 0], [.04, -.13, 0, 0],
]

type Strategy = 'basic' | 'tight' | 'guided' | 'spread'

// Vary the start and blend times of the same two push corrections.
// Each pass uses the current terrain and the exact same feasibility tests.
const WINDOWS: Window[] = [
  {lead: 119, switchAt: 52, mode: 'arc'},
  {lead: 131, switchAt: 68, mode: 'phase'},
  {lead: 174, switchAt: 77, mode: 'early'},
  {lead: 107, switchAt: 46, mode: 'arc'},
  {lead: 157, switchAt: 96, mode: 'early'},
  {lead: 137, switchAt: 80, mode: 'early'},
]

interface Approach {
  trim: Trim
  score: number
  dx: number
}

function aimFeet(b: Branch, mid: Snapshot, approach: Approach, ref: Objective, slope: number,
                 mode: Strategy, takeoff: {pelvis: number, torso: number}) {
  const {trim, dx} = approach
  function evaluate(x: number[]): Fit | undefined {
    trim.open = x
    b.restore(mid, trim)
    if (!b.fly(trim.air + trim.stretch - BEFORE)) return
    const error = residual(b, ref, slope, dx)
    if (mode !== 'basic') {
      // Recover the angle spent on the ground when the toes stayed down
      // longer. Keep measuring the actual rotation at the contact boundary.
      error[3] -= Math.min(0, takeoff.pelvis / RAD - ref.take[0] + .3) / .49
      error[4] -= Math.min(0, takeoff.torso / RAD - ref.take[0] - ref.take[1] + .3) / .46
    }
    return {x, error, cost: dot(error, error)}
  }
  const base = evaluate(OPEN.map(() => 0))
  if (!base) return
  let best = base
  for (const step of [.176, .072, .019, .006]) {
    if (best.cost < .16) break
    const old = best.cost
    improve(best, x => {
      const f = evaluate(x)
      if (f && f.cost < best.cost) best = f
      return f
    }, OPEN, step, .063, 2.6)
    if (best.cost === old && step < .05) break
  }
  if (mode === 'basic') return {best}
  const shift = projection(best, evaluate, OPEN)
  // Signed changes in horizontal moment arm, sole height (mm) and
  // body pitch (degrees) just before first contact.
  const targets = [[-3, 0, 0], [3, 0, 0], [-1, 1, 0], [1, -.8, 0], [0, 1.6, 0], [0, 0, -.3]]
  if (mode === 'tight') targets.push([0, 0, -.5])
  const options = targets.map(([arm, height, pitch]) => {
    const error = best.error.slice()
    error[0] -= height / .6
    error[1] -= arm / 1.5
    error[3] -= pitch / .49
    error[4] -= pitch / .46
    return shift(error)
  })
  return {best, options: [best.x, ...options]}
}

/** Extra takeoff and impact planning for the narrow four-turn margins.
 * All branches are deterministic. Budget the number of integrated ticks,
 * allowing an in-progress candidate to finish the stability check. */
export function planFour(b: Branch, base: Snapshot, plane: ContactPlane, ref: Objective,
                         mass: number, end: number, push: MjData, opening: MjData,
                         impact: MjData, pool: MjData[]) {
  const deferred: {window: Window, launches: Launch[]}[] = []
  for (const [i, window] of WINDOWS.entries()) {
    const result = search(window, i < 3)
    if (result) return result
  }

  // A low takeoff error can still lead to a wrist/shin collision on
  // every tuck. Revisit these windows only if none of the ordinary
  // plans landed. Restore the original push before each flight search.
  for (const {window, launches} of deferred) {
    const result = search(window, false, launches)
    if (result) return result
  }

  function search(window: Window, coarse: boolean, retry?: Launch[]) {
    let limit = b.steps + 152_000
    b.restore(base, new Trim())
    if (!b.until(base.time + EARLY_LEAD - window.lead)) return
    const initial = b.snapshot(push)
    const launchesAtLead = retry ?? launches(b, initial, ref, plane, window)
    if (!launchesAtLead.length) return
    const air = Math.round(ref.air)
    const bucket: Approach[] = []
    const tried = new Set<Approach>()

    function prepare(r: Launch) {
      b.restore(initial, r.trim)
      const start = b.push()
      if (!start) return
      // The tuck window and the flight retiming both start after 80 ms.
      // Preserve the common prefix for evaluating the different shapes.
      if (!b.fly(80)) return
      return {start, checkpoint: b.snapshot(pool[1])}
    }

    function evaluate(r: Launch, tuck: Tuck, stretch: number, prepared: NonNullable<ReturnType<typeof prepare>>) {
      const trim = {...r.trim, stretch, tuck, air}
      const {start, checkpoint} = prepared
      b.restore(checkpoint, trim)
      if (!b.fly(air + stretch - BEFORE)) return
      const dx = -(r.dh / mass + .61 * r.dv) / 4
      const v = residual(b, ref, plane.slope, dx)
      const pitch = b.s.pitch / RAD - ref.before.pelvis
      const gap = (b.s.footClearance - ref.before.gap) * 1000
      const pelvis = start.pelvis / RAD - ref.take[0]
      const torso = start.torso / RAD - ref.take[0] - ref.take[1]
      const score = (pitch / .75) ** 2 + (gap / 3) ** 2 + (v[2] / 8) ** 2 + (v[1] / 5) ** 2 +
        .25 * r.cost + Math.max(0, -Math.min(pelvis, torso) - .21) ** 2 * 3
      const entry = {trim, dx, score}
      bucket.push(entry)
      return entry
    }

    function attempt(entry: Approach, mode: Strategy) {
      const {trim} = entry
      const checkpoint = air + trim.stretch - 191
      b.restore(initial, trim)
      const start = b.push()
      if (!start || !b.fly(checkpoint)) return
      const mid = b.snapshot(opening)
      const solution = aimFeet(b, mid, entry, ref, plane.slope, mode, start)
      if (!solution) return
      const fit = solution.best
      if (solution.options) {
        const finalists = []
        for (const open of solution.options) {
          trim.open = open
          b.restore(mid, trim)
          const hit = b.fly(1010, true)
          if (!hit || hit === true || Math.min(start.pelvis - hit.pelvis, start.torso - hit.torso) / RAD < 1440) continue
          const contact = b.snapshot(impact)
          let reach = 0
          for (let k = 0; k < 4; k++) {
            trim.absorb = impactProbe(k)
            b.restore(contact, trim)
            if (b.land(end, 4)) return trim
            reach = Math.max(reach, b.time - contact.time)
          }
          finalists.push({open, reach})
        }
        // Delay any expensive search until the best contact windows are known.
        const ranked = finalists.sort((a, b) => b.reach - a.reach).slice(0, mode === 'tight' ? 3 : 2)
        for (const {open} of ranked) {
          trim.pulses = []
          trim.open = open
          b.restore(mid, trim)
          if (!b.fly(1010, true)) continue
          const contact = b.snapshot(impact)
          const tryImpact = mode === 'tight' ? absorb : protect
          if (tryImpact(b, contact, trim, pool[0], end)) return trim
          if (b.steps > limit && mode === 'tight') break
        }
        if (mode === 'guided' && fit.cost < 12) {
          trim.open = fit.x
          if (finish(b, initial, trim, ref, plane.slope, entry.dx, opening, impact, pool, end)) return trim
        }
        return
      }
      for (const [scale, ankle] of [[1, 0], [0, 0], [.64, 0], [1, .6], [1, -.6], [1.12, 0]]) {
        trim.open = fit.x.map(v => v * scale)
        trim.open[2] += ankle
        b.restore(mid, trim)
        const hit = b.fly(1010, true)
        if (!hit || hit === true || Math.min(start.pelvis - hit.pelvis, start.torso - hit.torso) / RAD < 1440) continue
        const contact = b.snapshot(impact)
        if (scale === 1 && !ankle && fit.cost < 32) {
          if (absorb(b, contact, trim, pool[0], end)) return trim
          trim.pulses = []
          continue
        }
        for (let k = 0; k < 3; k++) {
          trim.absorb = impactProbe(k)
          b.restore(contact, trim)
          if (b.land(end, 4)) return trim
          if (b.steps > limit) return
        }
      }
    }

    function tryFlights(choices: Launch[], mode: Strategy) {
      const basic = mode === 'basic'
      const shapes = mode === 'tight' || mode === 'guided' ? SMALL_TUCKS : SHAPES
      bucket.length = 0
      tried.clear()
      for (const [n, r] of choices.entries()) {
        const prepared = prepare(r)
        if (!prepared) continue
        const delay = clamp(Math.round(r.dt), -7, 7)
        const delays = new Set(n ? [delay, 0] : [delay, delay + 1, delay - 1, 0])
        for (const dt of delays) {
          const size = n === 0 ? shapes.length : n < 3 ? 4 : 2
          for (let p = 0; p < size; ++p) {
            const entry = evaluate(r, shapes[p], dt, prepared)
            if (b.steps > limit) return
            if (basic && !n && dt === delay && !p && entry && entry.score < 4) break
          }
          if (!n && bucket.some(a => a.score < (basic ? 5.5 : 12))) break
        }
        bucket.sort((a, b) => a.score - b.score)
        let count = 0
        for (const candidate of bucket) {
          if (tried.has(candidate) || (candidate.score > (mode === 'spread' ? 125 : 75) && n < 3)) continue
          if (b.steps > limit) return
          const trim = attempt(candidate, mode)
          if (trim) return trim
          tried.add(candidate)
          if (!basic && tried.size >= (mode === 'tight' ? 2 : 1)) return
          if (++count >= (n === 0 ? 3 : 1)) break
        }
      }
    }
    if (retry) {
      limit = b.steps + 72_000
      return tryFlights(retry, 'guided')
    }

    const best = launchesAtLead[0]
    if (coarse && best.cost < 100) {
      const accepted = tryFlights(launchesAtLead, 'basic')
      if (accepted) return accepted
    }
    if (coarse && best.cost < 48) {
      limit = b.steps + 106_000
      const accepted = tryFlights(launchesAtLead, 'tight')
      if (accepted) return accepted
    }

    // First retime the joint references. If that missed a contact
    // transition, re-solve the last fraction of the push at finer resolution.
    if (window.mode === 'phase') return
    const endings = [true, false].map(short => refineRelease(b, initial, ref, plane, best, short, opening))
      .filter(group => group.length && group[0].cost < 125)
      .sort((a, b) => a[0].cost - b[0].cost)
    if (coarse) {
      for (const group of endings) {
        if (group[0].cost >= 58) continue
        limit = b.steps + 118_000
        const accepted = tryFlights(group, 'basic')
        if (accepted) return accepted
      }
      for (const group of endings) {
        limit = b.steps + 72_000
        const accepted = tryFlights([group[0]], 'spread')
        if (accepted) return accepted
      }
      if (window.mode === 'arc') return
    }
    // Reserve the smaller windows for the more expensive impact search.
    // Try the extra shoulder/hip alignment only on early push corrections.
    for (const group of endings) {
      const seed = group[0]
      if (seed.cost >= 58) continue
      limit = b.steps + 72_000
      const guided = tryFlights([seed], 'guided')
      if (guided) return guided
      if (!tried.size && group.length > 1) deferred.push({window, launches: group})
      if (window.mode !== 'early' || (bucket.length && coarse)) continue
      const aligned = alignFold(b, initial, ref, seed, opening)
      if (!aligned) continue
      limit = b.steps + 72_000
      const retry = tryFlights([aligned], 'guided')
      if (retry) return retry
    }
  }
}

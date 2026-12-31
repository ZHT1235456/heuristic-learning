import { clamp } from '../controller.ts'

// Deterministic low-discrepancy probes at several scales. The zero vector
// (the unmodified reference) is always tested first.
function coordinate(index: number, base: number) {
  let x = 0, weight = 1
  for (let i = index; i > 0; i = Math.floor(i / base)) {
    weight /= base
    x += weight * (i % base)
  }
  return 2 * x - 1
}

const PRIMES = [2, 3, 5, 7, 11, 13, 17, 19]

export function launchProbe(i: number) {
  const scale = i ? [.066, .2, .5, .012, .067, .2, .08, .5][(i - 1) % 8] : 0
  return PRIMES.slice(1).map((base, j) => j === 3 ? 0 : scale * coordinate(i, base))
}

export function refinePush(center: number[], i: number) {
  const scales = i < 96 ? [.04, .14, .3, .6, .04, .1, .5, 1.3] : [.009, .03, .12, .2, .02, .09, .25, .6]
  return center.map((v, j) => j === 3 ? 0 :
    clamp(v + scales[i % 8] * coordinate(i + 1, PRIMES[j + 1]), -3, 3))
}

export function impactProbe(i: number) {
  const scale = i ? [.55, .25, 1, 1.85][i % 4] : 0
  return [.92, .91, 1.22, 1.62, 1.24, 1.3, 1.4, 1.1].map((weight, j) =>
    weight * scale * coordinate(i, PRIMES[j]))
}

export function dot(x: number[], y: number[]) {
  let product = 0
  for (let i = 0; i < x.length; i++) product += x[i] * y[i]
  return product
}

// The diagonal damping makes JᵀJ + λI positive definite. Solve the resulting
// 14 by 14 linear system by elimination and back substitution.
function solve(a: number[][], b: number[]) {
  for (let i = 0; i < b.length; i++) {
    for (let j = i + 1; j < b.length; j++) {
      const f = a[j][i] / a[i][i]
      for (let k = i + 1; k < b.length; k++) a[j][k] -= f * a[i][k]
      b[j] -= f * b[i]
    }
  }
  for (let i = b.length - 1; i >= 0; i--) {
    for (let j = i + 1; j < b.length; j++) b[i] -= a[i][j] * b[j]
    b[i] /= a[i][i]
  }
  return b
}

const SCALE = [1, 1, 1, 1, 2, 2, 2, 1.4, 1.4, 1.4, 1.4, 2.1, 2.1, 2.1]

/** Two damped least-squares updates to aim the soles at the ground.
 * The columns of the Jacobian come from actual perturbed torque rollouts. */
export function aim(residual: (offset: number[]) => number[] | undefined) {
  const step = .21, lambda = .16
  let x = SCALE.map(() => 0)
  let guard = false
  for (let pass = 0; pass < 2; pass++) {
    let e = residual(x)
    if (!e && pass === 0) {
      // An earlier opening can carry the waist to its flexion stop. Back
      // off the first waist target before trying to linearize the motion.
      guard = true
      x[10] = .55
      e = residual(x)
    }
    if (!e || dot(e, e) < 1.96) break
    const columns = SCALE.map((weight, j) => {
      const probe = x.slice()
      probe[j] += step * weight
      const next = residual(probe) ?? e
      return next.map((v, i) => (v - e[i]) / step)
    })
    const matrix = columns.map((u, i) => columns.map((v, j) => dot(u, v) + (i === j ? lambda : 0)))
    const rhs = columns.map((c, j) => -dot(c, e) - lambda * x[j] / SCALE[j])
    const change = solve(matrix, rhs)
    x = x.map((v, j) => SCALE[j] * clamp(v / SCALE[j] + clamp(change[j], -3, 3), -5, 5))
    if (guard) x[10] = Math.max(.48, x[10])
  }
  return x
}

export interface Fit {
  x: number[]
  error: number[]
  cost: number
}

/** A small trust-region step. A perturbation that loses contact or
 * encounters a joint limit contributes no invented derivative. */
export function improve(center: Fit, probe: (x: number[]) => Fit | undefined,
                        scale: number[], step: number, ridge: number, trust: number, reverse = false) {
  const {x, error} = center
  const variables: number[] = [], jacobian: number[][] = []
  for (let j = 0; j < x.length; j++) {
    const h = scale[j] * step
    const next = x.slice()
    next[j] += h
    const plus = reverse ? undefined : probe(next.slice())
    next[j] -= 2 * h
    const minus = plus ? undefined : probe(next)
    if (!plus && !minus) continue
    const a = (plus ?? center).error, b = (minus ?? center).error
    jacobian.push(a.map((v, i) => (v - b[i]) / step))
    variables.push(j)
  }
  if (!variables.length) return
  const matrix = jacobian.map(a => jacobian.map(b => dot(a, b)))
  const rhs = jacobian.map(a => -dot(a, error))
  for (const damping of [ridge, ridge * 32]) {
    const delta = solve(matrix.map((r, k) => r.map((v, i) => v + (i === k ? damping : 0))), rhs.slice())
    const limit = Math.max(1, ...delta.map(v => Math.abs(v) / trust))
    const change = x.map(() => 0)
    variables.forEach((j, i) => { change[j] = scale[j] * delta[i] / limit })
    for (const amount of [1, .58, .24]) {
      const result = probe(x.map((v, i) => v + amount * change[i]))
      if (result && result.cost < center.cost * .5) return
    }
  }
}

/** Reuse an opening Jacobian to test small shifts of the impact target.
 * Only the fitted motor offsets leave this function. The caller must
 * check each candidate from the same free-flight checkpoint. */
export function projection(fit: Fit, sample: (x: number[]) => Fit | undefined, scale: number[]) {
  const columns: number[][] = [], axes: number[] = []
  const h = .019
  for (let j = 0; j < scale.length; ++j) {
    const x = fit.x.slice()
    x[j] += h * scale[j]
    const next = sample(x)
    if (!next) continue
    columns.push(next.error.map((q, i) => (q - fit.error[i]) / h))
    axes.push(j)
  }
  return (error: number[]) => {
    const matrix = columns.map((v, i) => columns.map((w, j) => dot(v, w) + (i === j ? .046 : 0)))
    const step = solve(matrix, columns.map(v => -dot(v, error)))
    const out = fit.x.slice()
    axes.forEach((j, i) => { out[j] += scale[j] * step[i] })
    return out
  }
}

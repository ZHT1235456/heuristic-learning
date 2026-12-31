import { RAD } from './model.ts'
import type { Surface } from './ground.ts'

// Symmetric motor references in degrees. The body has no position or orientation target.
// Hip pitch, knee, ankle pitch, waist pitch, shoulder pitch, elbow, shoulder roll.
export type Vector = readonly number[]
const REST = [-15, 22, -11, 0, 8, 66, 12]
const PUSH = [
  [-121.00,  124.00,  -40.00,    0.00,   35.00,   72.00,   18.00],
  [ -88.19,  122.48,  -39.97,   -8.12,   18.71,   73.96,   10.48],
  [ -85.04,  121.61,  -48.99,  -29.00,  -16.52,   76.59,   22.25],
  [ -43.31,   34.25,  -26.25,  -28.01,  -89.80,   58.78,   34.63],
  [  27.75,   72.31,   27.85,   -6.25, -113.21,   67.86,   29.30],
  [  16.34,   34.23,   23.91,   17.63,  -84.65,   48.16,   24.11],
]
export const REACH = [3.8, 57.7, 18.8, 7.5, -101.1, 41.6, 26]
export const TUCK = [-125.5, 162, 4.1, 3.9, -35.2, 7.9, 24.5]
const BRACE = [-46.5, 43.4, -32.9, 1.5, -57.6, 53, 18.2]
const CATCH = [
  [ -84.37,   41.32,   -9.47,   -7.59,  -99.12,   38.64,   38.23],
  [ -93.38,   95.53,  -10.25,  -16.38,  -87.16,   55.64,   28.05],
  [ -87.87,   98.82,  -23.78,   -5.29,  -69.16,   66.55,   27.89],
  [ -89.59,   99.06,  -32.67,   -7.99,  -38.69,   69.37,   26.81],
  [ -96.24,  103.97,  -40.97,   -4.03,  -21.56,   63.54,   15.89],
]

/** Align the feet with the plane without tilting the entire world. */
function align(target: Vector, slope: number) {
  const ref = target.slice()
  ref[2] -= slope
  return ref
}

export function stance(ground: Surface) {
  return align(REST, ground.slope)
}

// Bounds for the correction on steep, low-grip surfaces. These are joint
// references, not body poses. The same continuous law runs on every ground.
const UP = [
  [-121.00,  124.00,  -40.00,    0.00,   35.00,   72.00,   18.00],
  [ -81.27,  126.98,  -34.60,    4.86,   26.14,   81.55,   10.87],
  [ -93.73,  119.97,  -45.10,  -24.21,  -37.19,   82.93,   23.16],
  [ -50.49,   48.93,  -48.29,  -28.68,  -97.78,   46.92,   36.89],
  [  33.41,   77.33,   27.98,   -6.56, -121.22,   84.51,   19.08],
  [  26.01,   23.48,   27.98,   16.35,  -82.90,   56.03,   23.40],
]
const DOWN = [
  [-121.00,  124.00,  -40.00,    0.00,   35.00,   72.00,   18.00],
  [ -84.64,  116.36,  -34.46,   -8.71,   18.51,   71.91,    9.96],
  [ -88.98,  125.65,  -44.29,  -26.10,  -17.91,   75.36,   21.33],
  [ -41.53,   28.76,  -42.29,  -27.26,  -84.62,   58.85,   35.66],
  [  19.98,   63.98,   27.99,   -5.41, -116.47,   77.58,   27.25],
  [   9.61,   34.37,   23.84,   22.66,  -90.33,   44.46,   26.49],
]

/** When compensation is disabled in the ablation tests, the feet still
 * align to the slope and the apex predictor and all PD loops keep running. */
export function references(ground: Surface, compensate: boolean) {
  const {slope, friction} = ground
  const uphill = compensate ? Math.max(0, slope) / 5 : 0
  const gripLoss = Math.min(1, Math.max(0, (0.354 - friction) / 0.204))
  const weight = compensate ? gripLoss * (Math.abs(slope) / 5) ** 0.81 : 0
  const correction = slope > 0 ? UP : DOWN
  const push = PUSH.map((base, j) => {
    const ref = base.map((x, k) => x + weight * (correction[j][k] - x))
    ref[2] -= slope
    if (compensate) ref[2] = Math.max(ref[2], -49)
    return ref
  })
  const interval = 53.51 + weight * (slope > 0 ? 0.43 : 2.02)
  // Reserve ankle travel by opening slightly more on an uphill landing.
  const brace = align(BRACE, slope)
  brace[0] -= 1.25 * uphill
  brace[1] -= 1.75 * uphill
  const landing = CATCH.map((target, j) => {
    const ref = align(target, slope)
    const load = uphill * Math.max(0, (j - 2) / 2)
    ref[1] -= 3.5 * load
    ref[2] += 4 * load
    return ref
  })

  // Downhill gravity consumes part of the friction cone. Lead the sliding
  // sole by changing the target specific angular momentum at impact.
  const slip = compensate ? Math.max(0, -Math.tan(slope * RAD)) / friction : 0
  // At very low friction even a small tangential touchdown velocity causes
  // drift on nearly level ground. Blend from quadratic to linear slip loss.
  const lowGrip = compensate ? Math.min(1, Math.max(0, (0.25 - friction) / 0.1)) : 0
  const drift = 0.09 * Math.max(0, 1 - Math.max(0, slope))
  const loss = slip ** 2 + lowGrip * Math.max(0, 0.585 - slip) * (slip + drift)
  const reserve = 0.082 + 0.003 * slope - 0.56 * loss + 0.016 * uphill * (1 - weight)
  return { rest: stance(ground), push, interval, brace, landing, reserve, compensate }
}

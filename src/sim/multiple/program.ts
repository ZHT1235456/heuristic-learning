import { PUSH, AIR, CATCH } from './references.ts'
import { TRIPLES, TRIPLE_AIR } from './triple.ts'
import { SURFACES } from './surfaces.ts'
import { QUAD, QUAD_CHANGES } from './quad.ts'
import type { Surface } from '../ground.ts'

interface Program {
  launch: number[][]
  flight: number[][]
  landing: number[][]
  offsets: number[][]
  gains: number[]
  drive: number[]
  settle?: number[]
  brake: number
  yaw: number
  knee: number
  hip: number
  stretch: number
}

// Coordinates of the offline calibration measurements. Independent of the
// scene list, its display order, names, meshes and materials.
export const SAMPLES: readonly Surface[] = [
  { friction: 1.25, responseMs: 3.5, slope: 0 },
  { friction: .85, responseMs: 2.5, slope: 0 },
  { friction: .32, responseMs: 3, slope: 0 },
  { friction: 1.05, responseMs: 7, slope: 0 },
  { friction: .90, responseMs: 4, slope: 3 },
  { friction: .90, responseMs: 4, slope: -3 },
  { friction: .20, responseMs: 3.5, slope: 5 },
  { friction: .20, responseMs: 3.5, slope: -5 },
]

function adjusted(rows: number[][], patches: number[][] = []) {
  if (!patches.length) return rows
  const result = rows.map(row => row.slice())
  for (const [k, column, ...values] of patches) {
    result[k].splice(column, values.length, ...values)
  }
  return result
}

function calibration(i: number, turns: 2 | 3 | 4): Program {
  if (turns === 4) {
    const patch: Partial<Program> = QUAD_CHANGES[i]
    return {
      ...QUAD, ...patch,
      launch: adjusted(QUAD.launch, patch.launch),
      flight: adjusted(QUAD.flight, patch.flight),
      landing: adjusted(QUAD.landing, patch.landing),
    }
  }
  const p = SURFACES[i]
  const launch = adjusted(PUSH, p.launch)
  if (turns === 3) {
    const triple = TRIPLES[i]
    return {
      ...triple,
      launch: adjusted(launch, triple.launch),
      flight: adjusted(TRIPLE_AIR, triple.flight),
      landing: CATCH,
    }
  }
  return {
    ...p, launch, drive: [1.6, 1.23, .15, 1], hip: 0, knee: 0,
    flight: adjusted(AIR, p.flight), landing: CATCH,
  }
}

function squaredDistances({friction, responseMs, slope}: Surface) {
  return SAMPLES.map(s => (s.slope - slope) ** 2 +
    (5 * (s.friction - friction)) ** 2 + (.5 * (s.responseMs - responseMs)) ** 2)
}

// Use a common physical scale for all turns. Shepard weights yield exact
// interpolation at each measurement and a continuous reference in between.
export function weights(ground: Surface) {
  const squared = squaredDistances(ground)
  const nearest = Math.min(...squared)
  const relative = squared.map(d => d === 0 ? 1 : (nearest / d) ** 2)
  const sum = relative.reduce((a, b) => a + b)
  return relative.map(x => x / sum)
}

// The local search only adjusts small deviations around the measured range.
export function inSearchRange(ground: Surface) {
  const distance = Math.min(...squaredDistances(ground))
  return distance > 0 && distance <= .25 ** 2
}

export function program(ground: Surface, turns: 2 | 3 | 4): Program {
  const w = weights(ground)
  const samples = SAMPLES.map((_, i) => calibration(i, turns))
  function mean(read: (p: Program) => number) {
    let sum = 0
    for (let i = 0; i < samples.length; ++i) sum += w[i] * read(samples[i])
    return sum
  }
  function series(key: 'launch' | 'flight' | 'landing' | 'offsets') {
    return samples[0][key].map((row, j) => row.map((_, k) => mean(p => p[key][j][k])))
  }
  return {
    launch: series('launch'), flight: series('flight'), landing: series('landing'), offsets: series('offsets'),
    drive: samples[0].drive.map((_, i) => mean(p => p.drive[i])),
    gains: samples[0].gains.map((_, i) => mean(p => p.gains[i])),
    settle: samples[0].settle?.map((_, i) => mean(p => p.settle![i])),
    brake: mean(p => p.brake), yaw: mean(p => p.yaw), knee: mean(p => p.knee),
    hip: mean(p => p.hip), stretch: mean(p => p.stretch),
  }
}

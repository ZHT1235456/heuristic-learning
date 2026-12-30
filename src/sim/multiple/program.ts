import { PUSH, AIR, CATCH } from './references.ts'
import { TRIPLES, TRIPLE_AIR } from './triple.ts'
import { SURFACES } from './surfaces.ts'
import { GROUNDS, type Ground } from '../ground.ts'

function adjusted(rows: number[][], patches: number[][]) {
  const result = rows.map(row => row.slice())
  for (const [k, column, ...values] of patches) {
    result[k].splice(column, values.length, ...values)
  }
  return result
}

export function closest(ground: Ground) {
  // The physical inputs alone select the nearest calibrated launch.
  let nearest = 0, distance = Infinity
  GROUNDS.forEach((g, i) => {
    const d = (g.slope - ground.slope) ** 2 + ((g.friction - ground.friction) * 5) ** 2
      + ((g.responseMs - ground.responseMs) * 0.5) ** 2
    if (d < distance) { distance = d; nearest = i }
  })
  return {index: nearest, ground: GROUNDS[nearest], distance}
}

export function program(ground: Ground, turns: 2 | 3) {
  const {index: nearest} = closest(ground)
  const p = SURFACES[nearest]
  const launch = adjusted(PUSH, p.launch)
  if (turns === 3) {
    const triple = TRIPLES[nearest]
    return {
      ...triple,
      launch: adjusted(launch, triple.launch),
      flight: adjusted(TRIPLE_AIR, triple.flight),
      landing: CATCH,
    }
  }
  return {
    ...p,
    launch, drive: [1.6, 1.23, 0.15, 1], hip: 0, knee: 0,
    flight: adjusted(AIR, p.flight),
    landing: CATCH,
  }
}

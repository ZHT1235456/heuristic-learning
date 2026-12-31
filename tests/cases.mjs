import { GROUNDS } from '../src/sim/ground.ts'

export const standard = GROUNDS[0]
const ground = (friction, responseMs, slope) => ({ ...standard, name: '试验平面', friction, responseMs, slope })

export const single = [
  ...[1.25, 1, .9, .8, .65, .55, .45, .35, .25, .15].map(mu => ground(mu, 3.5, 0)),
  ...[2, 2.5, 3, 4, 4.5, 5, 6, 7, 8, 10, 12].map(t => ground(1.25, t, 0)),
  ...[-5, -3, -2, -1, -.5, .5, 1, 2, 3, 5].map(s => ground(1.25, 3.5, s)),
]

export const grid = []
for (const mu of [.15, .2, .26, .32, .5, .85, 1.25]) {
  for (const response of [2.2, 3.5, 5, 7, 10]) {
    for (const slope of [-5, -3, 0, 3, 5]) grid.push(ground(mu, response, slope))
  }
}

// Fixed low-discrepancy sequence. Continuous parameter combinations in
// between the grid nodes, biased towards the slippery end of the range.
function radicalInverse(n, base) {
  let x = 0, scale = 1
  for (; n; n = Math.floor(n / base)) {
    scale /= base
    x += scale * (n % base)
  }
  return x
}

export function intermediate(count = 96, start = 1) {
  return Array.from({length: count}, (_, i) => {
    const n = i + start
    return ground(
      Number((.15 + 1.1 * radicalInverse(n, 2) ** 2).toFixed(5)),
      Number((2.2 + 7.8 * radicalInverse(n, 3)).toFixed(4)),
      Number((-5 + 10 * radicalInverse(n, 5)).toFixed(4)),
    )
  })
}

const nearLevel = []
for (const mu of [.15, .165, .18, .2, .225]) {
  for (const response of [2.1, 3.5, 5, 7, 10]) {
    for (const slope of [-.3, -.1, -.05, 0, .05, .1, .22, .5, .78, 1.2]) {
      nearLevel.push(ground(mu, response, slope))
    }
  }
}

export const cases = {
  presets: GROUNDS, single, grid, intermediate: intermediate(), nearLevel,
  additional: intermediate(128, 1201),
}

// Only one contact parameter changes per trial. Keep the nominal values in
// GROUNDS intact so the controller and the test never share a perturbed preset.
export const nearby = GROUNDS.flatMap(g =>
  Object.entries({friction: .01, responseMs: .05, slope: .05}).flatMap(([key, step]) =>
    [-1, 1].map(sign => ({...g, [key]: Number((g[key] + sign * step).toFixed(5))}))))

// Separate from the single-parameter checks. Change all three quantities
// simultaneously, at interior points of the same tolerance box.
export const mixed = GROUNDS.flatMap((g, i) => [0, 1].map(j => {
  const n = 301 + 2 * i + j
  const vary = (value, scale, base) => Number((value + scale * (2 * radicalInverse(n, base) - 1)).toFixed(6))
  return {...g, friction: vary(g.friction, .01, 2), responseMs: vary(g.responseMs, .05, 3), slope: vary(g.slope, .05, 5)}
}))

// Quarter and three-quarter positions on all three multi-turn sliders.
// Cover all eight combinations of signs, staying inside the wider single-
// turn box so a user can replay each setting at every rotation.
const directions = [
  [-1, 1, 1], [1, -1, -1], [-1, -1, 1], [1, 1, -1],
  [-1, 1, -1], [1, -1, 1], [-1, -1, -1], [1, 1, 1],
]
export const sliders = GROUNDS.map((g, i) => {
  const [friction, response, slope] = directions[i]
  const round = n => Math.round(n * 1000) / 1000
  return {...g, friction: round(g.friction + friction * .005),
    responseMs: round(g.responseMs + response * .025), slope: round(g.slope + slope * .025)}
})

// Full combinations at the wet multi-turn slider limits. At one turn,
// the same slopes are capped at the editor's absolute five-degree limit.
export const wetLimits = GROUNDS.slice(6).flatMap(g =>
  [.19, .21].flatMap(friction => [3.45, 3.55].flatMap(responseMs =>
    [4.95, 5.05].map(angle => ({...g, friction, responseMs, slope: Math.sign(g.slope) * angle})))))

export const wetSingles = wetLimits.map(g => ({...g, slope: Math.max(-5, Math.min(5, g.slope))}))

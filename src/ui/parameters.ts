import { GROUNDS, type Ground, type Surface } from '../sim/ground.ts'
import type { Turns } from '../sim/physics.ts'

export interface Selection {
  base: number
  ground: Ground
}

export const preset = (base: number): Selection => ({base, ground: GROUNDS[base]})
export const custom = (s: Selection) => s.ground !== GROUNDS[s.base]

// The single-turn sweep spans a broad grid. Higher turns use the
// local tolerance box surrounding the selected calibration point.
export const PARAMETERS = [
  {key: 'friction', label: '摩擦系数', unit: '', min: .15, max: 1.25, radius: .01, step: .001},
  {key: 'responseMs', label: '接触时间常数', unit: 'ms', min: 2.2, max: 10, radius: .05, step: .005},
  {key: 'slope', label: '坡度', unit: '°', min: -5, max: 5, radius: .05, step: .005},
] as const

const round = (n: number) => Math.round(n * 1000) / 1000
export function bounds(base: number, turns: Turns, field: typeof PARAMETERS[number]) {
  const {min, max, key, radius, step} = field
  const center = GROUNDS[base][key]
  return turns === 1 ? {min, max, step} : {min: round(center - radius), max: round(center + radius), step}
}

export function allowed(base: number, turns: Turns, values: Surface) {
  return PARAMETERS.every(field => {
    const {min, max, step} = bounds(base, turns, field)
    const value = values[field.key]
    return value >= min && value <= max && Math.abs(value / step - Math.round(value / step)) < 1e-7
  })
}

export function pick(base: number, values: Surface): Selection {
  const template = GROUNDS[base]
  if (PARAMETERS.every(f => values[f.key] === template[f.key])) return preset(base)
  return {base, ground: {
    name: '自定义', finish: template.finish,
    friction: values.friction, responseMs: values.responseMs, slope: values.slope,
  }}
}

/** Preserve every numerical value when changing the requested rotation.
 * If a new reference is needed, let the editor show it before applying. */
export function compatible(selection: Selection, turns: Turns) {
  const {base, ground} = selection
  if (allowed(base, turns, ground)) return selection
  const match = GROUNDS.findIndex((_, i) => allowed(i, turns, ground))
  if (match >= 0) return pick(match, ground)
}

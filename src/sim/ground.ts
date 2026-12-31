import { RAD } from './model.ts'

/** Pitch is positive when the floor rises along the robot's forward (+X) direction. */
export interface Surface {
  friction: number
  responseMs: number
  slope: number
}

export interface Ground extends Surface {
  name: string
  finish: 'studio' | 'stone' | 'polished' | 'mat' | 'wet'
}

export const GROUNDS: readonly Ground[] = [
  { name: '标准平台',   friction: 1.25, responseMs: 3.5, slope: 0, finish: 'studio' },
  { name: '硬质地面',   friction: 0.85, responseMs: 2.5, slope: 0, finish: 'stone' },
  { name: '低摩擦地面', friction: 0.32, responseMs: 3,   slope: 0, finish: 'polished' },
  { name: '弹性软垫',   friction: 1.05, responseMs: 7,   slope: 0, finish: 'mat' },
  { name: '面朝上坡 3°', friction: 0.90, responseMs: 4,   slope: 3, finish: 'studio' },
  { name: '面朝下坡 3°', friction: 0.90, responseMs: 4,   slope: -3, finish: 'studio' },
  { name: '湿滑上坡 5°', friction: 0.20, responseMs: 3.5, slope: 5, finish: 'wet' },
  { name: '湿滑下坡 5°', friction: 0.20, responseMs: 3.5, slope: -5, finish: 'wet' },
]

/** Only the world plane changes. Joint, actuator, inertia and body parameters stay fixed. */
export function withGround(xml: string, g: Surface) {
  const a = -g.slope * RAD / 2
  const orientation = [Math.cos(a), 0, Math.sin(a), 0].join(' ')
  return xml.replace(/<geom name="ground"[^>]*\/>/, tag =>
    tag.replace('name="ground"', 'name="ground" quat="' + orientation + '"')
      .replace(/friction="[^"]+"/, 'friction="' + g.friction + ' .005 .0001"')
      .replace(/solref="[^"]+"/, 'solref="' + g.responseMs / 1000 + ' 1"'))
}

/** Stable cache identity for physical input. No menu number or render material. */
export function physicsKey(turns: number, g: Surface) {
  return [turns, g.friction, g.responseMs, g.slope].join(',')
}

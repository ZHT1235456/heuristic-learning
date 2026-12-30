import type { Motion } from './physics.ts'
import { CHANNEL, STRIDE, RAD } from './model.ts'

/** Both endpoints must be unsupported. The last toe push and the first
 * impact are deliberately excluded, even at the cost of a fraction of a degree. */
export function aerialRotation(m: Motion) {
  const start = m.liftoff * STRIDE, end = (m.touchdown - 1) * STRIDE
  const degrees = (axis: number) => (m.frames[start + axis] - m.frames[end + axis]) / RAD
  return {pelvis: degrees(CHANNEL.pitch), torso: degrees(CHANNEL.torsoPitch)}
}

/** First unsupported sample at which *both* bodies have crossed each turn. */
export function turnCrossings(m: Motion) {
  const result: {ms: number, gapMm: number}[] = []
  const {frames, liftoff, touchdown} = m
  const start = liftoff * STRIDE
  for (let t = liftoff + 1; t < touchdown && result.length < m.turns; t++) {
    const i = t * STRIDE
    const pelvis = frames[start + CHANNEL.pitch] - frames[i + CHANNEL.pitch]
    const torso = frames[start + CHANNEL.torsoPitch] - frames[i + CHANNEL.torsoPitch]
    if (Math.min(pelvis, torso) >= (result.length + 1) * 2 * Math.PI) {
      result.push({ms: t - liftoff, gapMm: frames[i + CHANNEL.clearance] * 1000})
    }
  }
  return result
}

/** Do not display a new result until a complete flight and a stable finish
 * have been observed in the actual solver output. */
export function completed(m: Motion) {
  const {frames, turns, liftoff, apex, touchdown, duration} = m
  if (!(0 < liftoff && liftoff < apex && apex < touchdown && touchdown < duration) ||
      m.phases.at(-1)?.phase !== 'stand' || m.jointExcess > 0 || m.otherContacts > 0) return false
  if (!(frames[(liftoff - 1) * STRIDE + CHANNEL.contacts] > 0 &&
        frames[touchdown * STRIDE + CHANNEL.contacts] > 0)) return false
  if (turns > 1) {
    const {pelvis, torso} = aerialRotation(m)
    if (!(Math.min(pelvis, torso) >= 360 * turns)) return false
  }
  for (let t = liftoff; t <= duration; t++) {
    const base = t * STRIDE
    const contact = frames[base + CHANNEL.contacts]
    if (t < touchdown && (contact !== 0 || !(frames[base + CHANNEL.clearance] > 0))) return false
    if (t >= touchdown && turns > 1 && contact === 0) return false
    if (t >= duration - 200) {
      const error = frames[base + CHANNEL.torsoPitch] / RAD + turns * 360 - 4
      if (!(contact >= 6 && Math.abs(error) < 3 && Math.abs(frames[base + CHANNEL.forwardSpeed]) < 0.06
        && Math.abs(frames[base + CHANNEL.verticalSpeed]) < 0.03)) return false
    }
  }
  return true
}

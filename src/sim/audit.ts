import type { Motion } from './physics.ts'
import { CHANNEL, STRIDE, RAD, TORSO, JOINTS, DT } from './model.ts'
import { Rotation } from './rotation.ts'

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

/** Verify conservation away from RK4 substeps that can still graze the
 * plane. The full flight, including those boundary samples, is used for
 * the angle and no-intermediate-contact tests. */
function ballistic(m: Motion) {
  const {frames, apex} = m
  let first = m.liftoff, last = m.touchdown - 1
  while (first < apex && frames[first * STRIDE + CHANNEL.clearance] <= .003) first++
  while (last > apex && frames[last * STRIDE + CHANNEL.clearance] <= .003) last--
  if (last - first < 425) return false
  const start = first * STRIDE
  for (let t = first; t <= last; t++) {
    const offset = t * STRIDE, seconds = (t - first) * DT
    const y = frames[start + CHANNEL.y] + seconds * (frames[start + CHANNEL.verticalSpeed] - 4.905 * seconds)
    const z = frames[start + CHANNEL.z] + seconds * frames[start + CHANNEL.forwardSpeed]
    const residual = Math.hypot(frames[offset + CHANNEL.y] - y, frames[offset + CHANNEL.z] - z)
    const drift = frames[offset + CHANNEL.angularMomentum] - frames[start + CHANNEL.angularMomentum]
    if (residual > .0001 || Math.abs(drift) > .001) return false
  }
  return true
}

/** Do not display a new result until a complete flight and a stable finish
 * have been observed in the actual solver output. */
export function completed(m: Motion) {
  const {frames, turns, liftoff, apex, touchdown, duration} = m
  if (!(0 < liftoff && liftoff < apex && apex < touchdown && touchdown < duration) ||
      m.phases.at(-1)?.phase !== 'stand' || m.jointExcess > 0 || m.otherContacts > 0) return false
  if (touchdown - liftoff < 450 || frames.length !== (duration + 1) * STRIDE ||
      !Number.isFinite(m.jointExcess) || m.ctrlRange.length !== 2 * JOINTS) return false
  const slope = m.ground.slope * RAD
  const height = frames[duration * STRIDE + CHANNEL.y] * Math.cos(slope)
    - frames[duration * STRIDE + CHANNEL.z] * Math.sin(slope)
  if (!(height >= .67) || !ballistic(m)) return false
  if (!(frames[(liftoff - 1) * STRIDE + CHANNEL.contacts] > 0 &&
        frames[touchdown * STRIDE + CHANNEL.contacts] > 0)) return false
  if (turns > 1) {
    const {pelvis, torso} = aerialRotation(m)
    if (!(Math.min(pelvis, torso) >= 360 * turns) ||
        !Rotation.verify(frames, 0, liftoff, touchdown, turns, pelvis) ||
        !Rotation.verify(frames, TORSO, liftoff, touchdown, turns, torso)) return false
  }
  for (let i = 0; i < frames.length; i++) if (!Number.isFinite(frames[i])) return false
  for (let t = 0; t <= duration; t++) {
    const base = t * STRIDE
    for (let j = 0; j < JOINTS; j++) {
      const torque = frames[base + CHANNEL.torque + j]
      if (torque < 1.000001 * m.ctrlRange[j * 2] || torque > 1.000001 * m.ctrlRange[j * 2 + 1]) return false
    }
    if (t && Math.abs(frames[base + CHANNEL.pitch] - frames[base - STRIDE + CHANNEL.pitch]) > .05) return false
    if (t < liftoff) continue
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

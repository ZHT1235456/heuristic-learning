import { readFileSync } from 'node:fs'
import { CHANNEL as ch, STRIDE } from '../src/sim/physics.ts'
import { JOINTS, LEFT_FOOT, RIGHT_FOOT, TORSO, RAD } from '../src/sim/model.ts'

export const xml = readFileSync(new URL('../src/sim/g1.xml', import.meta.url), 'utf8')
const limits = Array.from(xml.matchAll(/<motor [^>]*ctrlrange="-[\d.]+ ([\d.]+)"/g), m => Number(m[1]))
if (limits.length !== JOINTS) throw new Error('Check MJCF actuator order and control ranges')
const singleLimits = limits.slice()
singleLimits[3] = singleLimits[9] = 120
const round = (value, digits = 4) => Number(value.toFixed(digits))

// Independent cross-check against the orientations actually sent to the
// renderer. Project the body's horizontal axis and integrate the signed
// turns between consecutive projections. Also measure the X twist of
// b * inverse(a). A small yaw or roll makes the two quantities different.
function renderedRotation({frames, liftoff, touchdown}, body) {
  let angle = 0, twist = 0, previousX = 0, previousY = 0
  const offset = ch.pose + body * 7 + 3
  for (let t = liftoff; t < touchdown; t++) {
    const b = t * STRIDE + offset, a = b - STRIDE
    const horizontal = frames[b + 3] ** 2 + frames[b + 2] ** 2 - frames[b] ** 2 - frames[b + 1] ** 2
    const vertical = 2 * (frames[b] * frames[b + 3] + frames[b + 1] * frames[b + 2])
    if (t > liftoff) {
      angle += Math.atan2(horizontal * previousY - vertical * previousX, horizontal * previousX + vertical * previousY)
    }
    previousX = horizontal
    previousY = vertical
    if (t === liftoff) continue
    const x = frames[b] * frames[a + 3] - frames[b + 3] * frames[a]
      - frames[b + 1] * frames[a + 2] + frames[b + 2] * frames[a + 1]
    const w = frames[b] * frames[a] + frames[b + 1] * frames[a + 1]
      + frames[b + 2] * frames[a + 2] + frames[b + 3] * frames[a + 3]
    twist -= 2 * Math.atan2(w < 0 ? -x : x, Math.abs(w))
  }
  return {angle: angle / RAD, twist: twist / RAD}
}

/** Tests read the same indexed solver output that is sent to Three.js. */
export function assess(motion) {
  const {frames, ground, turns, liftoff, apex, touchdown, duration, phases} = motion
  const cap = turns === 1 ? singleLimits : limits
  const get = (t, channel) => frames[t * STRIDE + channel]
  const failures = []
  if (!frames.every(Number.isFinite)) failures.push('non-finite')
  const flight = liftoff > 0 && liftoff < apex && apex < touchdown && touchdown < duration
  if (!flight || touchdown - liftoff < 450) failures.push('flight')
  if (motion.jointExcess > 0) failures.push('joint-limit')
  if (motion.otherContacts !== 0) failures.push('other-contact')
  if (phases.at(-1)?.phase !== 'stand') failures.push('unsettled')

  let reboundMs = 0, peakRatio = 0, touchInAir = false, lastSpeed = 0, lastVz = 0, lastPitch = 0, lastContacts = 8
  const crosses = []
  let maxPitchStep = 0, comError = 0, momentumError = 0, footMotion = 0
  const finalAngle = get(duration, ch.torsoPitch) / RAD
  const height = get(duration, ch.y) * Math.cos(ground.slope * RAD)
    - get(duration, ch.z) * Math.sin(ground.slope * RAD)
  const footX = t => (get(t, ch.pose + LEFT_FOOT * 7 + 2) + get(t, ch.pose + RIGHT_FOOT * 7 + 2)) / 2
  // A 1 ms sample can have positive clearance while an RK4 substep
  // still grazes the plane. Test conservation in the same >3 mm interval
  // used to engage the airborne controller, without moving either event.
  let start = liftoff, end = touchdown - 1
  while (start < apex && get(start, ch.clearance) <= .003) start++
  while (end > apex && get(end, ch.clearance) <= .003) end--
  if (end - start < 425) failures.push('clearance')
  const foot = flight ? footX(touchdown) : 0
  for (let t = 0; t <= duration; ++t) {
    if (t > 0) maxPitchStep = Math.max(maxPitchStep, Math.abs(get(t, ch.pitch) - get(t - 1, ch.pitch)))
    for (let motor = 0; motor < JOINTS; ++motor) {
      peakRatio = Math.max(peakRatio, Math.abs(get(t, ch.torque + motor)) / cap[motor])
    }
    if (flight && t >= liftoff && t < touchdown) {
      if (get(t, ch.contacts) !== 0 || !(get(t, ch.clearance) > 0)) touchInAir = true
      const angle = axis => (get(liftoff, axis) - get(t, axis)) / RAD
      // First unsupported instant when *both* bodies have reached this turn.
      if (Math.min(angle(ch.pitch), angle(ch.torsoPitch)) >= 360 * (crosses.length + 1)) {
        crosses.push({ms: t - liftoff, gap: round(get(t, ch.clearance) * 1000, 3)})
      }
    }
    if (t >= start && t <= end) {
      const dt = (t - start) / 1000
      const y = get(start, ch.y) + dt * (get(start, ch.verticalSpeed) - 4.905 * dt)
      const z = get(start, ch.z) + dt * get(start, ch.forwardSpeed)
      comError = Math.max(comError, Math.hypot(get(t, ch.y) - y, get(t, ch.z) - z))
      momentumError = Math.max(momentumError, Math.abs(get(t, ch.angularMomentum) - get(start, ch.angularMomentum)))
    }
    if (flight && t >= touchdown) {
      footMotion = Math.max(footMotion, Math.abs(footX(t) - foot))
      if (!get(t, ch.contacts)) reboundMs++
    }
    if (t >= duration - 200) {
      lastSpeed = Math.max(lastSpeed, Math.abs(get(t, ch.forwardSpeed)))
      lastVz = Math.max(lastVz, Math.abs(get(t, ch.verticalSpeed)))
      lastPitch = Math.max(lastPitch, Math.abs(get(t, ch.torsoPitch) / RAD + 360 * turns - 4))
      lastContacts = Math.min(lastContacts, get(t, ch.contacts))
    }
  }

  const airborne = channel => flight ? (get(liftoff, channel) - get(touchdown - 1, channel)) / RAD : 0
  const pelvisDeg = airborne(ch.pitch), torsoDeg = airborne(ch.torsoPitch)
  const visualPelvis = flight ? renderedRotation(motion, 0) : {angle: 0, twist: 0}
  const visualTorso = flight ? renderedRotation(motion, TORSO) : {angle: 0, twist: 0}
  if (turns > 1 && (Math.abs(visualPelvis.angle - pelvisDeg) > .001 || Math.abs(visualTorso.angle - torsoDeg) > .001 ||
      Math.min(visualPelvis.angle, visualTorso.angle, visualPelvis.twist, visualTorso.twist) < 360 * turns)) failures.push('visual-rotation')
  if (turns > 1 && (Math.min(pelvisDeg, torsoDeg) < 360 * turns || crosses.length !== turns)) failures.push('rotation')
  if (turns > 1 && reboundMs) failures.push('rebound')
  if (flight && !(get(liftoff - 1, ch.contacts) > 0 && get(touchdown, ch.contacts) > 0)) failures.push('contact-boundary')
  if (touchInAir) failures.push('interrupted')
  if (maxPitchStep > .05) failures.push('pitch-jump')
  if (peakRatio > 1.000001) failures.push('torque')
  if (comError > .0001 || momentumError > .001) failures.push('ballistic')
  if (lastPitch >= 3 || height < .67) failures.push('posture')
  if (lastSpeed >= .06 || lastVz >= .03) failures.push('velocity')
  if (lastContacts < 6) failures.push('support')

  return {
    turns, friction: ground.friction, responseMs: ground.responseMs, slopeDeg: ground.slope,
    passed: !failures.length, failures: failures.join('|'),
    flightMs: touchdown - liftoff, peakM: round(motion.height), openingMs: motion.plan?.at ?? -1,
    standMs: phases.at(-1)?.phase === 'stand' ? phases.at(-1).ms : -1,
    airbornePelvisDeg: round(pelvisDeg, 3), airborneTorsoDeg: round(torsoDeg, 3), reboundMs,
    ...(turns > 1 ? {
      visualPelvisDeg: round(visualPelvis.angle, 3), visualTorsoDeg: round(visualTorso.angle, 3),
      twistPelvisDeg: round(visualPelvis.twist, 3), twistTorsoDeg: round(visualTorso.twist, 3),
      liftoffMs: liftoff, touchdownMs: touchdown,
      firstTurnMs: crosses[0]?.ms ?? '', firstTurnGapMm: crosses[0]?.gap ?? '',
      secondTurnMs: crosses[1]?.ms ?? '', secondTurnGapMm: crosses[1]?.gap ?? '',
      thirdTurnMs: crosses[2]?.ms ?? '', thirdTurnGapMm: crosses[2]?.gap ?? '',
      fourthTurnMs: crosses[3]?.ms ?? '', fourthTurnGapMm: crosses[3]?.gap ?? '',
    } : {}),
    rotationDeg: round(get(0, ch.torsoPitch) / RAD - finalAngle, 2),
    endHeightM: round(height), lastPitchErrorDeg: round(lastPitch, 3), lastContacts,
    lastSpeedMps: round(lastSpeed, 5), lastVzMps: round(lastVz, 5), jointExcessDeg: round(motion.jointExcess / RAD, 6),
    otherContacts: motion.otherContacts, torqueRatio: round(peakRatio), peakJointSpeedRadps: round(motion.maxMotorSpeed, 2),
    maxIndentMm: round(motion.penetration * 1000, 2), footExcursionMm: round(footMotion * 1000, 1),
    maxComErrorM: round(comError, 9), maxMomentumError: round(momentumError, 8),
  }
}

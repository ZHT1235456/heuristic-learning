import test from 'node:test'
import assert from 'node:assert/strict'
import load from '@mujoco/mujoco'
import { GROUNDS } from '../src/sim/ground.ts'
import { CHANNEL as ch, STRIDE, simulate } from '../src/sim/physics.ts'
import { RAD } from '../src/sim/model.ts'
import { aerialRotation, completed, turnCrossings } from '../src/sim/audit.ts'
import { assess, xml } from './metrics.mjs'

const mj = await load()

for (const turns of [2, 3, 4]) {
  for (const ground of GROUNDS) {
    test(ground.name + ' · ' + 360 * turns + '° · uninterrupted flight and balance through 9.5 s', () => {
      const motion = simulate(mj, xml, ground, {turns})
      const result = assess(motion)
      assert.equal(result.passed, true, JSON.stringify(result))
      assert.equal(completed(motion), true)
      assert.equal(motion.turns, turns)
      assert.ok(result.airbornePelvisDeg >= turns * 360)
      assert.ok(result.airborneTorsoDeg >= turns * 360)
      for (const degrees of [result.visualPelvisDeg, result.visualTorsoDeg, result.twistPelvisDeg, result.twistTorsoDeg]) {
        assert.ok(degrees >= turns * 360)
      }
      assert.equal(result.reboundMs, 0)
      const crossings = [result.firstTurnMs, result.secondTurnMs, result.thirdTurnMs, result.fourthTurnMs].slice(0, turns)
      const events = turnCrossings(motion)
      assert.deepEqual(events.map(c => c.ms), crossings)
      assert.deepEqual(events.map(c => Number(c.gapMm.toFixed(3))),
        [result.firstTurnGapMm, result.secondTurnGapMm, result.thirdTurnGapMm, result.fourthTurnGapMm].slice(0, turns))
      let last = 0
      for (const t of crossings) {
        assert.ok(t > last && t < result.flightMs)
        assert.ok(motion.frames[(motion.liftoff + t) * STRIDE + ch.clearance] > 0)
        last = t
      }
      // The slippery ramps have a longer arc for four turns. Keep the
      // original two- and three-turn regression windows unchanged.
      if (turns === 4) {
        assert.ok(result.peakM > 1.5 && result.peakM < 1.85)
        assert.ok(result.flightMs > 820 && result.flightMs < 960)
      } else {
        assert.ok(result.peakM > 1.4)
        assert.ok(result.flightMs > 740 && result.flightMs < 940)
      }
      assert.ok(Math.abs(result.rotationDeg - 360 * turns) < 3)
      assert.equal(motion.phases.find(p => p.phase === 'launch').ms, motion.liftoff)
      assert.equal(motion.phases.find(p => p.phase === 'absorb').ms, motion.touchdown)
      assert.ok(motion.frames[(motion.liftoff - 1) * STRIDE + ch.contacts] > 0)
      for (let t = motion.liftoff; t < motion.touchdown; ++t) {
        assert.equal(motion.frames[t * STRIDE + ch.contacts], 0)
        assert.ok(motion.frames[t * STRIDE + ch.clearance] > 0)
      }
      const extended = simulate(mj, xml, ground, {turns, duration: 9500})
      assert.deepEqual(extended.frames.subarray(0, motion.frames.length), motion.frames)
      for (let t = motion.duration; t <= extended.duration; ++t) {
        const base = t * STRIDE
        const tilt = extended.frames[base + ch.torsoPitch] / RAD + turns * 360 - 4
        assert.ok(Math.abs(tilt) < 3)
        assert.ok(extended.frames[base + ch.contacts] >= 6)
        assert.ok(Math.abs(extended.frames[base + ch.forwardSpeed]) < 0.06)
        assert.ok(Math.abs(extended.frames[base + ch.verticalSpeed]) < 0.03)
      }
      assert.ok(assess(extended).passed)
      // The runtime guard must reject an otherwise valid replay with even
      // a single intermediate contact, an incomplete turn or a second hop.
      if (ground === GROUNDS[0]) {
        const change = (ms, channel, value) => {
          const i = ms * STRIDE + channel
          const previous = motion.frames[i]
          motion.frames[i] = value
          assert.equal(completed(motion), false)
          motion.frames[i] = previous
        }
        change(motion.liftoff + crossings[0], ch.contacts, 1)
        change(motion.apex, ch.angularMomentum, 0)
        change(motion.apex, ch.y, motion.height + .01)
        change(motion.apex, ch.torque, motion.ctrlRange[1] + 1)
        change(motion.apex, ch.pose, NaN)
        change(motion.duration, ch.y, 0)
        change(motion.touchdown + 30, ch.contacts, 0)
        for (const axis of [ch.pitch, ch.torsoPitch]) {
          const start = motion.frames[motion.liftoff * STRIDE + axis]
          change(motion.touchdown - 1, axis, start - (turns * 360 - 0.01) * RAD)
        }
        const {pelvis, torso} = aerialRotation(motion)
        assert.ok(Math.abs(pelvis - result.airbornePelvisDeg) < .001)
        assert.ok(Math.abs(torso - result.airborneTorsoDeg) < .001)
        assert.ok(completed(motion))
        // A valid sensor trace with a different rendered orientation should
        // still be caught by the independent quaternion check.
        const source = motion.liftoff * STRIDE + ch.pose + 3
        const end = (motion.touchdown - 1) * STRIDE + ch.pose + 3
        const original = motion.frames.slice(end, end + 4)
        motion.frames.copyWithin(end, source, source + 4)
        assert.match(assess(motion).failures, /visual-rotation/)
        assert.equal(completed(motion), false)
        motion.frames.set(original, end)
        assert.ok(completed(motion))
      }
    })
  }
}

for (const turns of [2, 3, 4]) {
  test('Local ground correction keeps the requested physics and initial conditions · ' + turns * 360 + '°', () => {
    const ground = Object.freeze({...GROUNDS[0], friction: 1.24})
    const baseline = simulate(mj, xml, ground, {turns, compensate: false})
    const corrected = simulate(mj, xml, ground, {turns})
    assert.equal(completed(baseline), false)
    assert.equal(corrected.ground, ground)
    assert.equal(corrected.mass, baseline.mass)
    // The solver starts with the same contact history, before the late
    // push changes. A different ground or an injected start pose would fail.
    const prefix = 900 * STRIDE
    assert.deepEqual(corrected.frames.subarray(0, prefix), baseline.frames.subarray(0, prefix))
    assert.ok(completed(corrected))
    const result = assess(corrected)
    assert.equal(result.passed, true, JSON.stringify(result))
  })
}


test('fractional flight-time estimates do not defer the three-turn opening by one tick', () => {
  const surface = Object.freeze({...GROUNDS[1], responseMs: 2.45})
  const motion = simulate(mj, xml, surface, {turns: 3})
  const result = assess(motion)
  assert.equal(motion.ground, surface)
  assert.equal(result.passed, true, JSON.stringify(result))
  assert.ok(completed(motion))
  assert.equal(result.reboundMs, 0)
  assert.ok(Math.min(result.twistPelvisDeg, result.twistTorsoDeg) >= 1080)
})

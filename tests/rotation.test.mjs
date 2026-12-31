import { strict as assert } from 'node:assert'
import test from 'node:test'
import { CHANNEL, RAD, STRIDE, TORSO } from '../src/sim/model.ts'
import { Rotation } from '../src/sim/rotation.ts'

// The display can appear to have finished 4 turns in projection, while a
// small tilt of the rotation axis leaves the actual lateral twist short.
function sample(tilt) {
  const frames = new Float32Array(901 * STRIDE)
  const pose = new Float64Array((TORSO + 2) * 4)
  const q = (TORSO + 1) * 4
  const r = new Rotation()
  for (let i = 0; i <= 900; i++) {
    const angle = -1440.4 * RAD * i / 1800
    const sign = i % 2 ? -1 : 1
    const x = sign * Math.sin(angle) * Math.cos(tilt * RAD)
    const y = sign * Math.sin(angle) * Math.sin(tilt * RAD)
    const w = sign * Math.cos(angle)
    frames.set([x, y, 0, w], i * STRIDE + CHANNEL.pose + TORSO * 7 + 3)
    pose.set([w, 0, x, y], q)
    r.observe(pose, TORSO, i === 0)
  }
  return {frames, r}
}

test('continuous turns survive equivalent quaternion signs, sampling and checkpoint copies', () => {
  const {frames, r} = sample(0)
  assert.ok(Math.abs(r.angle / RAD - 1440.4) < .0001)
  assert.ok(r.reaches(8 * Math.PI))
  assert.ok(Rotation.verify(frames, TORSO, 0, 901, 4, 1440.4))
  const copy = Object.assign(new Rotation(), r)
  r.observe(new Float64Array([0, 0, 0, 0, 1, 0, 0, 0]), 0, true)
  assert.equal(r.angle, 0)
  assert.equal(r.twist, 0)
  assert.ok(copy.reaches(8 * Math.PI))
})

test('a projected fourth turn with incomplete lateral twist is rejected', () => {
  const {frames, r} = sample(2)
  assert.ok(r.angle / RAD > 1440)
  assert.ok(r.twist / RAD < 1440)
  assert.equal(r.reaches(8 * Math.PI), false)
  assert.equal(Rotation.verify(frames, TORSO, 0, 901, 4, r.angle / RAD), false)
})

import test from 'node:test'
import assert from 'node:assert/strict'
import { GROUNDS } from '../src/sim/ground.ts'
import { program, weights, SAMPLES } from '../src/sim/multiple/program.ts'
import { AXES, interpolateObjective } from '../src/sim/multiple/target.ts'

// The display list is intentionally scrambled after the parameters are read.
// All three numerical inputs remain visible, rendering metadata is forbidden.
test('control references do not depend on terrain identity, labels, appearance or list order', () => {
  const order = [5, 1, 7, 3, 0, 4, 2, 6]
  const physical = order.map(i => {
    const {friction, responseMs, slope} = GROUNDS[i]
    return Object.freeze({friction, responseMs, slope,
      get name() { throw Error('Control read a UI label') },
      get finish() { throw Error('Control read a material') },
    })
  })
  const before = physical.map(g => [2, 3, 4].map(t => program(g, t)))
  GROUNDS.reverse()
  try {
    for (const [i, g] of physical.entries()) {
      assert.deepEqual([2, 3, 4].map(t => program(g, t)), before[i])
    }
  } finally {
    GROUNDS.reverse()
  }
})

test('the same interpolation law blends measurements continuously between surfaces', () => {
  const middle = {friction: 1.05, responseMs: 3, slope: 0}
  const w = weights(middle)
  assert.ok(w.every(x => x > 0))
  assert.ok(Math.abs(w.reduce((a, b) => a + b) - 1) < 1e-12)
  assert.ok(Math.abs(w[0] - w[1]) < 1e-12)
  for (const turns of [2, 3, 4]) {
    const left = program({...middle, friction: middle.friction - 1e-8}, turns)
    const right = program({...middle, friction: middle.friction + 1e-8}, turns)
    const points = GROUNDS.map(g => program(g, turns))
    const center = program(middle, turns)
    assert.ok(points.every(p => JSON.stringify(p) !== JSON.stringify(center)))
    for (const key of ['launch', 'flight', 'landing', 'offsets']) {
      for (const [i, row] of center[key].entries()) {
        if (i && key !== 'offsets') assert.ok(row[0] > center[key][i - 1][0])
        row.forEach((x, j) => {
          const expected = points.reduce((sum, p, k) => sum + w[k] * p[key][i][j], 0)
          assert.ok(Math.abs(x - expected) < 1e-10)
          assert.ok(Math.abs(left[key][i][j] - right[key][i][j]) < .001)
        })
      }
    }
  }
})

test('launch, opening and retry targets use the same continuous physical coordinates', () => {
  const samples = SAMPLES.map((_, i) => {
    const vector = AXES.map((_, k) => 10 * i + k)
    return {
      ms: i, rate: i, take: [i, i], release: vector, speeds: vector,
      air: i, delay: i, height: i, momentum: i, pitch: i, vx: i,
      before: {gap: i, foot: i, dx: i, pelvis: i, torso: i, rate: i, angles: vector, speeds: vector},
    }
  })
  for (const [i, g] of SAMPLES.entries()) {
    assert.deepEqual(interpolateObjective(g, samples), samples[i])
  }
  const quad = samples.map((s, i) => ({...s,
    fold: new Float64Array([i, i * 2]),
    landing: new Float64Array([i, i * 3]),
  }))
  for (const [i, g] of SAMPLES.entries()) {
    const t = interpolateObjective(g, quad)
    assert.deepEqual(t, quad[i])
    assert.notEqual(t.fold, quad[i].fold)
    assert.notEqual(t.landing, quad[i].landing)
  }
  // Two points across the bisector between two measurements.
  const means = [1.05 - 1e-8, 1.05, 1.05 + 1e-8].map(friction => {
    const g = {friction, responseMs: 3, slope: 0}
    const target = interpolateObjective(g, samples)
    const expected = weights(g).reduce((v, w, k) => v + w * k, 0)
    const four = interpolateObjective(g, quad)
    assert.equal(four.fold[0], expected)
    assert.equal(four.landing[0], expected)
    assert.ok(Math.abs(four.fold[1] - 2 * expected) < 1e-12)
    assert.ok(Math.abs(four.landing[1] - 3 * expected) < 1e-12)
    assert.equal(target.momentum, expected)
    assert.equal(target.before.foot, expected)
    assert.ok(Math.abs(target.before.angles[4] - 4 - 10 * expected) < 1e-10)
    return target.vx
  })
  assert.ok(Math.abs(means[2] - means[0]) < .00001)
  assert.notEqual(means[0], means[2])
})

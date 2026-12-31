import { strict as assert } from 'node:assert'
import test from 'node:test'
import { GROUNDS, physicsKey } from '../src/sim/ground.ts'
import { inSearchRange } from '../src/sim/multiple/program.ts'
import { allowed, bounds, compatible, custom, PARAMETERS, pick, preset } from '../src/ui/parameters.ts'
import { nearby, sliders, wetLimits, wetSingles } from './cases.mjs'

test('sliders preserve all eight reference surfaces and use the tested local bounds', () => {
  for (const [base, original] of GROUNDS.entries()) {
    assert.equal(pick(base, {...original}).ground, original)
    assert.equal(custom(preset(base)), false)
    for (const turns of [1, 2, 3, 4]) {
      assert.ok(allowed(base, turns, original))
      for (const [i, field] of PARAMETERS.entries()) {
        const {min, max, step} = bounds(base, turns, field)
        const k = field.key
        assert.ok(!allowed(base, turns, {...original, [k]: min - step}))
        assert.ok(!allowed(base, turns, {...original, [k]: max + step}))
        assert.ok(!allowed(base, turns, {...original, [k]: max - step / 2}))
        assert.ok(!allowed(base, turns, {...original, [k]: NaN}))
        for (const [index, value] of [min, max].entries()) {
          const changed = {...original, [k]: value}
          assert.ok(allowed(base, turns, changed))
          if (turns !== 1) {
            assert.equal(value, nearby[base * 6 + i * 2 + index][k])
            assert.ok(inSearchRange(changed))
          }
        }
      }
    }
  }
})

test('changing rotation never silently rounds or substitutes a custom ground', () => {
  const settings = {friction: .199, responseMs: 3.535, slope: 4.995}
  const uphill = pick(6, settings)
  assert.ok(custom(uphill))
  assert.equal(compatible(uphill, 4), uphill)
  assert.equal(compatible(uphill, 1), uphill)
  const broad = pick(0, {friction: .55, responseMs: 5, slope: -2.5})
  assert.ok(compatible(broad, 1))
  assert.equal(compatible(broad, 2), undefined)
  const matched = compatible(pick(0, settings), 3)
  assert.equal(matched.base, 6)
  assert.equal(physicsKey(3, matched.ground), physicsKey(3, settings))
  assert.equal(compatible(pick(6, {...settings, slope: 5.01}), 1), undefined)
})

test('motion cache depends on numerical inputs and turns, independent of visual labels', () => {
  const base = GROUNDS[0]
  const key = physicsKey(2, base)
  assert.equal(physicsKey(2, {...base, name: '改名', finish: 'mat'}), key)
  assert.notEqual(physicsKey(3, base), key)
  for (const {key: k, step} of PARAMETERS) {
    assert.notEqual(physicsKey(2, {...base, [k]: base[k] - step}), key)
  }
})

test('the combined slider tests are selectable as written at all four turn counts', () => {
  for (const [i, g] of sliders.entries()) {
    const value = pick(i, g)
    for (const t of [1, 2, 3, 4]) {
      assert.ok(allowed(i, t, g))
      assert.equal(compatible(value, t), value)
    }
    for (const f of PARAMETERS) {
      const {min, max} = bounds(i, 4, f)
      const offset = (g[f.key] - min) / (max - min)
      assert.ok(Math.abs(Math.abs(.5 - offset) - .25) < 1e-9)
    }
  }
})

test('both wet slopes cover every combination of the three multi-turn slider limits', () => {
  assert.equal(wetLimits.length, 16)
  assert.equal(wetSingles.length, 16)
  for (const turns of [1, 2, 3, 4]) {
    const cases = turns === 1 ? wetSingles : wetLimits
    assert.equal(new Set(cases.map(g => physicsKey(turns, g))).size, 16)
    for (const g of cases) {
      const base = g.slope > 0 ? 6 : 7
      assert.equal(g.finish, 'wet')
      assert.ok(allowed(base, turns, g))
      if (turns === 1) continue
      for (const field of PARAMETERS) {
        const {min, max} = bounds(base, turns, field)
        assert.ok(g[field.key] === min || g[field.key] === max)
      }
    }
  }
})

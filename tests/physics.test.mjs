import test from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import load from '@mujoco/mujoco'
import { GROUNDS, withGround } from '../src/sim/ground.ts'
import { CHANNEL as ch, STRIDE, simulate } from '../src/sim/physics.ts'
import { PART_NAMES, JOINTS, RAD } from '../src/sim/model.ts'
import { assess, xml } from './metrics.mjs'

const mj = await load()

test('Official body order, free root, metre scale, articulated motors and actual floor parameters', () => {
  for (const ground of GROUNDS) {
    const model = mj.MjModel.from_xml_string(withGround(xml, ground))
    const data = new mj.MjData(model)
    try {
      mj.mj_forward(model, data)
      assert.equal(model.nu, JOINTS)
      assert.equal(model.nv, JOINTS + 6)
      assert.equal(model.nq, JOINTS + 7)
      assert.equal(model.nbody, 31)
      assert.equal(model.jnt_type[0], mj.mjtJoint.mjJNT_FREE.value)
      assert.ok(Math.abs(model.body_subtreemass[1] - 35.112142) < 1e-5)
      for (let j = 0; j < JOINTS; j++) {
        assert.equal(model.actuator_trnid[2 * j], j + 1)
        assert.equal(model.jnt_qposadr[j + 1], j + 7)
        assert.equal(model.jnt_dofadr[j + 1], j + 6)
      }
      assert.equal(mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM.value, 'ground'), 0)
      assert.equal(model.geom_friction[0], ground.friction)
      assert.equal(model.geom_solref[0], ground.responseMs / 1000)
      assert.ok(Math.abs(data.geom_xmat[2] + Math.sin(ground.slope * RAD)) < 1e-10)
      assert.ok(Math.abs(data.geom_xmat[8] - Math.cos(ground.slope * RAD)) < 1e-10)
    } finally {
      data.delete()
      model.delete()
    }
  }
})

test('The visual asset has every G1 link and contains no animation tracks', () => {
  const file = readFileSync(new URL('../src/assets/unitree-g1.glb', import.meta.url))
  const size = file.readUInt32LE(12)
  const gltf = JSON.parse(file.subarray(20, 20 + size).toString('utf8'))
  assert.equal(gltf.animations?.length || 0, 0)
  const bodies = new Set(gltf.nodes.filter(n => n.mesh != null).map(n => n.name.split('__')[0]))
  assert.deepEqual([...bodies].sort(), [...PART_NAMES].sort())
})

let first
const openings = new Set()
for (const g of GROUNDS) {
  test(g.name + ' · contact, rigid-body flight, actuator bounds, full turn and balance', () => {
    const m = simulate(mj, xml, g)
    first ??= m
    const result = assess(m)
    assert.equal(result.passed, true, JSON.stringify(result))
    assert.ok(result.rotationDeg > 357 && result.rotationDeg < 363)
    assert.ok(result.flightMs > 540 && result.flightMs < 740)
    assert.ok(result.peakM > 1.05)
    assert.ok(result.maxIndentMm < 17)
    assert.equal(m.phases.find(p => p.phase === 'launch').ms, m.liftoff)
    assert.equal(m.phases.find(p => p.phase === 'absorb').ms, m.touchdown)
    assert.ok(m.frames[(m.liftoff - 1) * STRIDE + ch.contacts] > 0)
    assert.ok(m.frames[m.touchdown * STRIDE + ch.contacts] > 0)
    openings.add(m.plan.at)
    for (let t = 0; t < m.duration; t += 11) {
      for (let j = 0; j < PART_NAMES.length; j++) {
        const offset = STRIDE * t + ch.pose + j * 7 + 3
        const norm = Math.hypot(...m.frames.subarray(offset, offset + 4))
        assert.ok(Math.abs(norm - 1) < 1e-6)
      }
    }
  })
}

test('Landing adaptation changes opening time. Repeating the same run is deterministic', () => {
  assert.ok(openings.size >= 4)
  const repeat = simulate(mj, xml, GROUNDS[0])
  assert.deepEqual(repeat.frames, first.frames)
})

test('Every selectable ground stays in balance when the solver continues through 9.5 s', () => {
  for (const ground of GROUNDS) {
    const hold = simulate(mj, xml, ground, {duration: 9500})
    assert.ok(assess(hold).passed, ground.name)
    if (ground === GROUNDS[0]) {
      assert.deepEqual(hold.frames.subarray(0, first.frames.length), first.frames)
    }
    for (let t = first.duration; t <= hold.duration; ++t) {
      const k = t * STRIDE
      assert.ok(hold.frames[k + ch.contacts] >= 6, ground.name)
      assert.ok(Math.abs(hold.frames[k + ch.torsoPitch] / RAD + 356) < 3, ground.name)
      assert.ok(Math.abs(hold.frames[k + ch.forwardSpeed]) < .06, ground.name)
      assert.ok(Math.abs(hold.frames[k + ch.verticalSpeed]) < .03, ground.name)
    }
  }
})

test('The slippery downhill corner requires ground compensation', () => {
  const slope = {...GROUNDS[0], slope: -5, friction: .15}
  assert.equal(assess(simulate(mj, xml, slope, {compensate: false})).passed, false)
  assert.equal(assess(simulate(mj, xml, slope)).passed, true)
})

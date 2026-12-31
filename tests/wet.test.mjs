import { strict as assert } from 'node:assert'
import test from 'node:test'
import { Color, Group, Matrix4, PerspectiveCamera, Scene, Vector3 } from 'three'
import load from '@mujoco/mujoco'
import { GROUNDS, withGround } from '../src/sim/ground.ts'
import { RAD } from '../src/sim/model.ts'
import { simulate } from '../src/sim/physics.ts'
import { floorReflection } from '../src/view/reflection.ts'
import { footSpray, sprayEvents } from '../src/view/spray.ts'
import { stonePanels } from '../src/view/wetSurface.ts'
import { xml } from './metrics.mjs'

test('wet paving aligns with both physical slopes and leaves the contact model unchanged', () => {
  const tiles = stonePanels()
  const positions = tiles.getAttribute('position')
  const point = new Vector3()
  assert.equal(GROUNDS[2].finish, 'polished')
  for (const g of GROUNDS.slice(6)) {
    assert.equal(g.finish, 'wet')
    assert.equal(withGround(xml, g), withGround(xml, {...g, finish: 'polished'}))
    const a = g.slope * RAD
    const n = new Vector3(0, Math.cos(a), -Math.sin(a))
    let height = -Infinity, lowest = Infinity
    for (let i = 0; i < positions.count; i++) {
      point.fromBufferAttribute(positions, i).applyAxisAngle(new Vector3(1, 0, 0), -a)
      height = Math.max(height, n.dot(point))
      lowest = Math.min(lowest, n.dot(point))
    }
    assert.ok(Math.abs(height) < 1e-6)
    assert.ok(Math.abs(lowest + .0013) < 1e-6)
  }
  tiles.dispose()
})

test('the mirrored camera shares the floor edge and clips everything below it', () => {
  const scene = new Scene(), robot = {root: new Group()}
  const reflected = floorReflection(scene, robot)
  const camera = new PerspectiveCamera(28, 1.6, .025, 60)
  const color = new Color(0xe9e9e9), originalTarget = {}
  let target = originalTarget, alpha = 1, mirror
  const probe = {
    getDrawingBufferSize: v => v.set(1600, 1000),
    getRenderTarget: () => target, setRenderTarget: v => {target = v},
    getClearAlpha: () => alpha, getClearColor: v => v.copy(color),
    setClearColor: (c, a) => { color.set(c); alpha = a },
    render: (s, m) => { assert.equal(s, scene); mirror = m },
  }
  for (const g of GROUNDS.slice(6)) {
    const a = g.slope * RAD
    const n = new Vector3(0, Math.cos(a), -Math.sin(a))
    for (const pos of [[2.7, 1.22, 2.1], [3, 1, 0], [0, 2.9, .64], [0, 1, -2.5]]) {
      camera.position.set(...pos)
      camera.lookAt(0, .6, 0)
      reflected.render(probe, camera, n)
      assert.ok(robot.root.layers.test(mirror.layers))
      assert.ok(!new Group().layers.test(mirror.layers))
      assert.equal(color.getHex(), 0xe9e9e9)
      assert.equal(alpha, 1)
      assert.equal(target, originalTarget)
      assert.ok(Math.abs(camera.position.dot(n) + mirror.position.dot(n)) < 1e-8)
      const point = new Vector3(.07, .1 * Math.tan(a), .1)
      const main = point.clone().project(camera), other = point.clone().project(mirror)
      assert.ok(Math.abs(main.x + other.x) < 1e-8)
      assert.ok(Math.abs(main.y - other.y) < 1e-8)
      assert.ok(Math.abs(other.z + 1) < 1e-8)
      assert.ok(point.clone().addScaledVector(n, .004).project(mirror).z > -1)
      assert.ok(point.clone().addScaledVector(n, -.004).project(mirror).z < -1)
    }
  }
})

test('splash timing follows real takeoff and impact, survives scrubbing, and leaves solver frames intact', async () => {
  const mj = await load()
  const scene = new Scene(), spray = footSpray(scene)
  const mesh = scene.children[0]
  for (const [index, turns] of [[6, 1], [7, 4]]) {
    const m = simulate(mj, xml, GROUNDS[index], {turns})
    const original = m.frames.slice()
    const samples = sprayEvents(m)
    assert.ok(samples.some(s => Math.abs(s.ms - m.liftoff) <= 28))
    assert.ok(samples.some(s => s.ms >= m.touchdown && s.ms < m.touchdown + 96))
    assert.ok(samples.every(s => s.ms <= m.liftoff + 12 || s.ms >= m.touchdown))
    assert.ok(samples.every(s => s.velocity.y > 0 && s.velocity.y < 1.25))
    spray.setMotion(m)
    const sample = () => {
      spray.draw(m.touchdown + 55)
      assert.ok(mesh.visible && mesh.count > 0)
      return mesh.instanceMatrix.array.slice(0, 16 * mesh.count)
    }
    const first = sample()
    // Check gravity in world coordinates and volume preservation during
    // stretch independently of the renderer's slope-local integration.
    const matrix = new Matrix4()
    const position = new Vector3()
    const normal = new Vector3(0, 1, 0).applyQuaternion(mesh.quaternion)
    let visible = 0
    for (const event of samples) {
      const seconds = (m.touchdown + 55 - event.ms) / 1000
      if (seconds < 0) continue
      const world = event.origin.clone().addScaledVector(event.velocity, seconds).applyQuaternion(mesh.quaternion)
      world.y -= 9.81 * seconds ** 2 / 2
      if (normal.dot(world) < 0) continue
      mesh.getMatrixAt(visible++, matrix)
      position.setFromMatrixPosition(matrix).applyQuaternion(mesh.quaternion)
      assert.ok(world.distanceTo(position) < 1e-6)
      assert.ok(Math.abs(matrix.determinant() / event.radius ** 3 - 1) < 1e-5)
    }
    assert.equal(visible, mesh.count)
    for (const ms of [0, m.apex, m.touchdown - 1, m.duration]) {
      spray.draw(ms)
      assert.equal(mesh.visible, false)
    }
    assert.deepEqual(sample(), first)
    spray.setMotion({...m, ground: GROUNDS[2]})
    spray.draw(m.touchdown + 55)
    assert.equal(mesh.visible, false)
    assert.deepEqual(m.frames, original)
  }
})

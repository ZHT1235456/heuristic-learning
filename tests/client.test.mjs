import { strict as assert } from 'node:assert'
import test from 'node:test'
import { GROUNDS } from '../src/sim/ground.ts'

// Use a controllable completion order to exercise worker races that cannot
// be scheduled reliably by waiting for individual physics runs in a browser.
class WorkerDouble {
  requests = []
  terminated = false
  constructor() { WorkerDouble.latest = this }
  postMessage(request) { this.requests.push(request) }
  terminate() { this.terminated = true }
  answer(index, data) { this.onmessage({data: {index, ...data}}) }
}

test('a late message cannot replace a new ground, and cached labels follow the current selection', async t => {
  const native = globalThis.Worker
  t.after(() => {
    if (native === undefined) delete globalThis.Worker
    else globalThis.Worker = native
  })
  globalThis.Worker = WorkerDouble
  const {solve, cancelSolve} = await import('../src/sim/client.ts')
  const a = {...GROUNDS[0], friction: 1.247}, b = {...a, slope: -.015}
  const old = solve(a, 4)
  const first = WorkerDouble.latest
  const fresh = solve(b, 4)
  await assert.rejects(old, {name: 'AbortError'})
  assert.ok(first.terminated)
  const second = WorkerDouble.latest
  assert.notEqual(first, second)
  const duplicate = solve({...b, name: '外观二'}, 4)
  assert.equal(second.requests.length, 1)
  const id = second.requests[0].index
  const frames = new Float32Array([42])
  first.answer(first.requests[0].index, {motion: {frames: new Float32Array([19])}})
  second.answer(id - 1, {error: 'late response'})
  second.answer(id, {motion: {frames}})
  assert.equal((await fresh).frames, frames)
  assert.equal((await duplicate).ground.name, '外观二')
  const samePhysics = await solve({...b, finish: 'mat'}, 4)
  assert.equal(samePhysics.frames, frames)
  assert.equal(samePhysics.ground.finish, 'mat')
  assert.equal(second.requests.length, 1)
  // A different number of turns cannot reuse the previous result.
  const failed = solve(b, 3)
  second.answer(second.requests.at(-1).index, {error: 'not stable'})
  await assert.rejects(failed, /not stable/)
  const retry = solve(b, 3)
  assert.equal(second.requests.length, 3)
  cancelSolve()
  await assert.rejects(retry, {name: 'AbortError'})
  assert.ok(second.terminated)
  assert.equal((await solve(b, 4)).frames, frames)
  const next = solve(a, 2)
  const third = WorkerDouble.latest
  assert.notEqual(third, second)
  third.answer(third.requests[0].index, {motion: {frames}})
  assert.equal((await next).ground, a)
})

import { availableParallelism } from 'node:os'
import { mkdirSync, writeFileSync } from 'node:fs'
import { isMainThread, Worker, workerData, parentPort } from 'node:worker_threads'
import load from '@mujoco/mujoco'
import { simulate } from '../src/sim/physics.ts'
import { assess, xml } from './metrics.mjs'
import { cases, mixed, nearby } from './cases.mjs'

if (!isMainThread) {
  const mj = await load()
  for (const job of workerData) {
    const {ground, group, index, compensate, turns, duration} = job
    const m = simulate(mj, xml, ground, {compensate, turns, duration})
    const result = assess(m)
    parentPort.postMessage({group, index, durationMs: m.duration, ...result})
  }
} else {
  const root = new URL('../reports/', import.meta.url)
  const control = process.argv.includes('--baseline')
  const flips = process.argv.includes('--flips')
  const local = process.argv.includes('--local')
  const simultaneous = process.argv.includes('--mixed')
  const matrix = simultaneous ? {mixed}
    : local ? { [control ? 'localBefore' : 'localAfter']: nearby }
    : flips ? { flips: cases.presets, extended: cases.presets }
    : control ? { baseline: cases.grid } : cases
  const rotations = local || simultaneous ? [2, 3] : flips ? [1, 2, 3] : [1]
  const queue = Object.entries(matrix).flatMap(([group, grounds]) =>
    rotations.flatMap((turns, k) => grounds.map((ground, i) => ({
      group, index: k * grounds.length + i, ground, turns,
      duration: group === 'extended' ? 9500 : undefined, compensate: !control,
    }))))
  const count = Math.max(1, Math.min(4, availableParallelism() - 1))
  const rows = []
  const start = Date.now()
  await Promise.all(Array.from({length: count}, (_, n) => new Promise((resolve, reject) => {
    const jobs = queue.filter((_, i) => i % count === n)
    const worker = new Worker(new URL(import.meta.url), {workerData: jobs})
    worker.on('message', row => {
      rows.push(row)
      if (local || simultaneous) console.log(row.index, row.passed ? 'PASS' : row.failures, row.airbornePelvisDeg, row.airborneTorsoDeg)
      else if (!row.passed && !control) console.error('Failed', row)
      if (!(rows.length % 25)) console.log(rows.length, 'trials finished')
    })
    worker.once('error', reject)
    worker.once('exit', code => code === 0 ? resolve() : reject(new Error('Worker exited with ' + code)))
  })))
  if (rows.length !== queue.length) throw new Error('Incomplete matrix')
  mkdirSync(root, {recursive: true})
  for (const group of Object.keys(matrix)) {
    const sorted = rows.filter(row => row.group === group).sort((a, b) => a.index - b.index)
    const keys = [...new Set(sorted.flatMap(row => Object.keys(row)))]
    const lines = [keys.join(','), ...sorted.map(row => keys.map(k => row[k]).join(','))]
    writeFileSync(new URL(group + '.csv', root), lines.join('\n') + '\n')
    console.log(group, sorted.filter(row => row.passed).length, '/', sorted.length)
  }
  console.log('MuJoCo WASM', Math.round((Date.now() - start) / 1000), 's')
  if (!control && rows.some(row => !row.passed)) process.exitCode = 1
}

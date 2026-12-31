import { availableParallelism } from 'node:os'
import { mkdirSync, writeFileSync } from 'node:fs'
import { isMainThread, Worker, workerData, parentPort } from 'node:worker_threads'
import load from '@mujoco/mujoco'
import { physicsKey } from '../src/sim/ground.ts'
import { completed } from '../src/sim/audit.ts'
import { replayCorrection, simulate } from '../src/sim/physics.ts'
import { assess, xml } from './metrics.mjs'
import { cases, mixed, nearby, sliders, wetLimits, wetSingles } from './cases.mjs'

if (!isMainThread) {
  const mj = await load()
  for (const job of workerData) {
    const {ground, group, index, compensate, turns, duration} = job
    const input = group === 'blind' ? Object.freeze({
      friction: ground.friction, responseMs: ground.responseMs, slope: ground.slope,
      get name() { throw Error('Unexpected terrain label access') },
      get finish() { throw Error('Unexpected material access') },
    }) : ground
    const m = simulate(mj, xml, input, {compensate, turns, duration})
    const result = assess(m)
    if (result.passed && !completed(m)) throw new Error('Runtime audit rejected a passing motion at trial ' + index)
    if (group === 'blind') {
      const normal = simulate(mj, xml, ground, {compensate, turns, duration})
      const same = Buffer.from(m.frames.buffer).equals(Buffer.from(normal.frames.buffer))
      if (!same) throw new Error('Terrain metadata changed the trajectory at trial ' + index)
      result.identicalFrames = same
    }
    // Always solve without a cache. An optional export stores only the
    // motor adjustments, after a second, byte-identical integration.
    let correction
    if (job.prepare && result.passed && m.correction) {
      correction = JSON.parse(JSON.stringify(m.correction))
      const replay = replayCorrection(mj, xml, input, turns, correction)
      if (!Buffer.from(m.frames.buffer).equals(Buffer.from(replay.frames.buffer))) {
        throw new Error('Correction did not reproduce the original physics at trial ' + index)
      }
    }
    parentPort.postMessage({group, index, durationMs: m.duration, correction, ...result})
  }
} else {
  const root = new URL('../reports/', import.meta.url)
  const control = process.argv.includes('--baseline')
  const flips = process.argv.includes('--flips')
  const local = process.argv.includes('--local')
  const simultaneous = process.argv.includes('--mixed')
  const blind = process.argv.includes('--blind')
  const manual = process.argv.includes('--sliders')
  const wet = process.argv.includes('--wet')
  const quad = process.argv.includes('--quad')
  const prepare = process.argv.includes('--prepare')
  if (wet && (quad || local || control || blind || simultaneous || manual || flips)) throw new Error('Use --wet separately')
  if (prepare && (!(local || wet) || control || blind || simultaneous || manual || flips)) {
    throw new Error('Use --prepare with --local or --wet')
  }
  const localKey = control ? 'localBefore' : 'localAfter'
  const matrix = wet ? { 'wet-limits': wetLimits } : manual ? {sliders}
    : blind ? { blind: [6, 3, 7, 0, 4, 1, 5, 2].map(i => cases.presets[i]) }
    : simultaneous ? { [quad ? 'quad-mixed' : 'mixed']: mixed }
    : local ? { [quad ? 'quad-' + localKey : localKey]: nearby }
    : flips ? { flips: cases.presets, extended: cases.presets }
    : control ? { baseline: cases.grid } : cases
  const rotations = quad ? [4] : local || simultaneous ? [2, 3] : flips || blind || manual || wet ? [1, 2, 3, 4] : [1]
  const queue = Object.entries(matrix).flatMap(([group, grounds]) =>
    rotations.flatMap((turns, k) => (wet && turns === 1 ? wetSingles : grounds).map((ground, i) => ({
      group, prepare, index: k * grounds.length + i, ground, turns,
      duration: group === 'extended' ? 9500 : undefined, compensate: !control,
    }))))
  const count = Math.max(1, Math.min(Number.parseInt(process.env.VERIFY_JOBS) || 4, availableParallelism() - 1))
  const rows = [], corrections = new Map()
  const start = Date.now()
  await Promise.all(Array.from({length: count}, (_, n) => new Promise((resolve, reject) => {
    const jobs = queue.filter((_, i) => i % count === n)
    const worker = new Worker(new URL(import.meta.url), {workerData: jobs})
    worker.on('message', ({correction, ...row}) => {
      if (correction) corrections.set(row.index, correction)
      rows.push(row)
      if (local || simultaneous || manual || wet) console.log(row.index, row.passed ? 'PASS' : row.failures, row.airbornePelvisDeg, row.airborneTorsoDeg)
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
  if (prepare) {
    if (rows.some(row => !row.passed)) throw new Error('Some endpoint trials failed, keeping the previous input file')
    const entries = queue.filter(job => corrections.has(job.index))
      .map(job => [physicsKey(job.turns, job.ground), corrections.get(job.index)])
    const file = wet ? 'wet-inputs.json' : quad ? 'quad-inputs.json' : 'multi-inputs.json'
    writeFileSync(new URL('../src/sim/multiple/' + file, import.meta.url), JSON.stringify(Object.fromEntries(entries)) + '\n')
    console.log('Verified and exported', entries.length, 'motor corrections')
  }
  console.log('MuJoCo WASM', Math.round((Date.now() - start) / 1000), 's')
  if (!control && rows.some(row => !row.passed)) process.exitCode = 1
}

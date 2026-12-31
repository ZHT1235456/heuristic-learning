import type { Ground } from './ground.ts'
import { physicsKey } from './ground.ts'
import type { Motion, Turns } from './physics.ts'

interface Job {
  id: number
  key: string
  promise: Promise<Motion>
  resolve: (m: Motion) => void
  reject: (error: Error) => void
}

const recent = new Map<string, Motion>()
let nextId = 0
let job: Job | undefined
let worker: Worker | undefined

function startWorker() {
  const w = new Worker(new URL('./worker.ts', import.meta.url), {type: 'module'})
  w.onmessage = ({data}: MessageEvent<{ index: number, motion?: Motion, error?: string }>) => {
    if (w !== worker || !job || job.id !== data.index) return
    if (data.motion) {
      // A 5.3 s run occupies several MiB. Sliders can produce millions of
      // different settings, so retain only the most recent simulations.
      if (recent.size >= 12) recent.delete(recent.keys().next().value!)
      recent.set(job.key, data.motion)
      job.resolve(data.motion)
    } else job.reject(new Error(data.error || '仿真失败'))
    job = undefined
  }
  w.onerror = event => {
    if (w !== worker) return
    job?.reject(new Error(event.message || '仿真线程无法启动'))
    job = undefined
    w.terminate()
    worker = undefined
  }
  return w
}

// MuJoCo rollouts are synchronous inside the worker. Cancelling must
// release the worker, otherwise the next selection queues behind it.
export function cancelSolve() {
  if (!job) return
  worker?.terminate()
  worker = undefined
  job.reject(new DOMException('已取消试算', 'AbortError'))
  job = undefined
}

export function solve(ground: Ground, turns: Turns = 1): Promise<Motion> {
  const key = physicsKey(turns, ground)
  const attach = (motion: Motion) => ({...motion, ground})
  if (job?.key === key) return job.promise.then(attach)
  cancelSolve()
  const hit = recent.get(key)
  if (hit) {
    recent.delete(key)
    recent.set(key, hit)
    return Promise.resolve(attach(hit))
  }
  worker ??= startWorker()
  const id = ++nextId
  let resolve!: (m: Motion) => void
  let reject!: (error: Error) => void
  const promise = new Promise<Motion>((ok, fail) => { resolve = ok; reject = fail })
  job = {id, key, promise, resolve, reject}
  worker.postMessage({index: id, ground, turns})
  return promise.then(attach)
}

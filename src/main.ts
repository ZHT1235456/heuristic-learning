import { Viewport } from './view/viewport.ts'
import { Robot } from './view/robot.ts'
import type { Motion, Turns } from './sim/physics.ts'
import { GROUNDS } from './sim/ground.ts'
import { controls } from './ui/controls.ts'
import { toggleFullscreen } from './ui/window.ts'
import { button, byId } from './ui/layout.ts'
import './style.css'

const canvas = byId<HTMLCanvasElement>('stage')
const loader = byId('loader')

// Cache the exact solver runs. Re-selecting a surface requires no recomputation.
const cache = new Map<number, Promise<Motion>>()
const tasks = new Map<number, { resolve: (m: Motion) => void, reject: (e: Error) => void }>()
let worker: Worker | undefined

function createWorker() {
  const w = new Worker(new URL('./sim/worker.ts', import.meta.url), { type: 'module' })
  w.onmessage = ({data}: MessageEvent<{ index: number, motion?: Motion, error?: string }>) => {
    const task = tasks.get(data.index)
    if (data.motion) task?.resolve(data.motion)
    else task?.reject(new Error(data.error || '仿真失败'))
    tasks.delete(data.index)
  }
  w.onerror = event => {
    for (const task of tasks.values()) task.reject(new Error(event.message || '仿真线程无法启动'))
    tasks.clear()
    w.terminate()
    worker = undefined
  }
  return w
}

function solve(surface: number, turns: Turns = 1): Promise<Motion> {
  const index = surface + (turns - 1) * GROUNDS.length
  const hit = cache.get(index)
  if (hit) return hit
  const motion = new Promise<Motion>((resolve, reject) => {
    worker ??= createWorker()
    tasks.set(index, {resolve, reject})
    worker.postMessage(index)
  })
  cache.set(index, motion)
  motion.catch(() => cache.delete(index))
  return motion
}

const escapeDuringLoad = (e: KeyboardEvent) => {
  if (e.key === 'Escape') void toggleFullscreen(true)
}

function errorScreen(error: unknown) {
  console.error(error)
  loader.hidden = false
  loader.classList.add('failed')
  byId('status').textContent = error instanceof Error ? error.message : '未能加载仿真'
  button('retry').hidden = false
  button('retry').onclick = () => location.reload()
}

async function init() {
  window.addEventListener('keydown', escapeDuringLoad)
  const [motion, robot] = await Promise.all([solve(0), Robot.load()])
  let request = 0
  function wake() {
    if (!request) request = requestAnimationFrame(draw)
  }
  const viewport = new Viewport(canvas, motion, robot, wake)
  const render = controls(canvas, motion, viewport, wake, solve)
  function draw(timestamp: number) {
    request = 0
    if (render(timestamp)) wake()
    if (!canvas.classList.contains('ready')) {
      canvas.classList.add('ready')
      loader.hidden = true
    }
  }
  window.removeEventListener('keydown', escapeDuringLoad)
  window.addEventListener('resize', () => { viewport.resize(); wake() })
  canvas.addEventListener('webglcontextlost', event => {
    event.preventDefault()
    cancelAnimationFrame(request)
    errorScreen(new Error('图形设备连接中断，请重新加载'))
  })
  wake()
}
void init().catch(errorScreen)

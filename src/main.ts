import { Viewport } from './view/viewport.ts'
import { Robot } from './view/robot.ts'
import { solve } from './sim/client.ts'
import { GROUNDS } from './sim/ground.ts'
import { controls } from './ui/controls.ts'
import { toggleFullscreen } from './ui/window.ts'
import { button, byId } from './ui/layout.ts'
import './style.css'

const canvas = byId<HTMLCanvasElement>('stage')
const loader = byId('loader')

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
  const [motion, robot] = await Promise.all([solve(GROUNDS[0]), Robot.load()])
  let request = 0
  function wake() {
    if (!request) request = requestAnimationFrame(draw)
  }
  const viewport = new Viewport(canvas, motion, robot, wake)
  const render = controls(canvas, motion, viewport, wake)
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

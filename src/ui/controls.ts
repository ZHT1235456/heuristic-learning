import { aerialRotation, turnCrossings } from '../sim/audit.ts'
import type { Motion, Turns } from '../sim/physics.ts'
import { clamp } from '../sim/controller.ts'
import type { ViewName } from '../view/camera.ts'
import type { Viewport } from '../view/viewport.ts'
import { setupDock } from './dock.ts'
import { label } from './icons.ts'
import { button, byId, layout } from './layout.ts'
import { GROUNDS } from '../sim/ground.ts'
import { desktop, toggleFullscreen, windowControls } from './window.ts'

const noticeFiles = import.meta.glob<string>('../../licenses/*.txt', {query: '?raw', import: 'default'})

async function notices() {
  const ordered = Object.entries(noticeFiles).sort(([a],[b]) =>
    Number(b.includes('Unitree')) - Number(a.includes('Unitree')) || a.localeCompare(b))
  const texts = await Promise.all(ordered.map(async ([path, load]) => {
    const name = path.split('/').pop()!.replace('.txt', '')
    return `${name}\n\n${await load()}`
  }))
  byId('notices').textContent = [
    'Heuristic Learning 1.1 · Unitree G1',
    '模型来自宇树开源仓库 unitreerobotics/unitree_mujoco（BSD-3-Clause）。\n' +
    'https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/g1\n' +
    '使用 G1 29 自由度版本。已分离可视网格与碰撞模型，补充材质、传感器外观和关节细节。仿真控制器由本项目实现。',
    ...texts,
  ].join('\n\n──────────────────────\n\n')
}

// Some WebView2 keyboard sources supply a logical key without a scan code.
function shortcut(e: KeyboardEvent) {
  const k = e.key
  if (k === ' ') return 'Space'
  if (k === '/' || k === '?') return 'Slash'
  if (/^[0-9]$/.test(k)) return 'Digit' + k
  if (/^[a-z]$/i.test(k)) return 'Key' + k.toUpperCase()
  if (['Escape','Home','End','ArrowLeft','ArrowRight','F11'].includes(k)) return k
  return e.code
}

export function controls(canvas: HTMLCanvasElement, initial: Motion, viewport: Viewport,
                         wake: () => void, solve: (index: number, turns: Turns) => Promise<Motion>) {
  layout(desktop)
  windowControls()
  const panel = byId('panel'), title = button('title')
  const guide = byId<HTMLDialogElement>('guide')
  const play = button('play'), loop = button('loop'), track = button('track')
  const ground = byId<HTMLSelectElement>('ground'), view = byId<HTMLSelectElement>('view')
  const speed = byId<HTMLSelectElement>('speed')
  const auto = !matchMedia('(prefers-reduced-motion: reduce)').matches
  let motion = initial
  let playing = auto, repeat = true, showPath = false
  let cursor = 0, loopDelay = 0, currentGround = 0, selection = 0
  let previous: number | undefined
  let pending = false, timer = 0, requestedTurns = motion.turns
  speed.value = '0.5'
  view.lastElementChild!.setAttribute('hidden', '')

  const {menu, toggleMenu, show, visible} = setupDock()
  function reset() {
    viewport.rig.setView('three')
    view.value = 'three'
  }
  view.onchange = () => {
    if (view.value) viewport.rig.setView(view.value as ViewName)
    view.blur()
  }
  speed.onchange = () => speed.blur()
  viewport.rig.onManual = () => { view.value = '' }
  button('reset').onclick = reset

  function path() {
    showPath = !showPath
    viewport.showPath = showPath
    track.setAttribute('aria-pressed', String(showPath))
    wake()
  }
  track.onclick = path
  function playState() {
    if (playing) label(play, '暂停', 'pause')
    else if (cursor >= motion.duration) label(play, '重新播放', 'replay')
    else label(play, '播放', 'play')
  }
  function pause() {
    playing = false
    previous = undefined
    loopDelay = 0
    playState()
  }
  function step(ms: number) {
    cursor = clamp(ms, 0, motion.duration)
    pause()
    wake()
  }
  function start(fromStart = false) {
    if (fromStart || cursor >= motion.duration) cursor = 0
    playing = true
    previous = undefined
    loopDelay = 0
    playState()
    wake()
  }
  const toggle = () => playing ? pause() : start()
  play.onclick = toggle
  button('restart').onclick = () => start(true)
  loop.onclick = () => {
    repeat = !repeat
    loop.setAttribute('aria-pressed', String(repeat))
    if (repeat && cursor >= motion.duration) start(true)
  }

  // Keep the current scene alive until the new physics run is complete.
  // An older result can populate the cache but must not win a later selection.
  const message = byId('loader')
  function notify(text: string, ms = 0) {
    clearTimeout(timer)
    message.hidden = false
    byId('status').textContent = text
    if (ms > 0) timer = window.setTimeout(() => { message.hidden = true }, ms)
  }
  function indicate(index: number, turns: Turns) {
    requestedTurns = turns
    ground.value = String(index)
    button('single').setAttribute('aria-pressed', String(turns === 1))
    button('double').setAttribute('aria-pressed', String(turns === 2))
    button('triple').setAttribute('aria-pressed', String(turns === 3))
  }
  indicate(0, motion.turns)
  async function change(index: number, turns = requestedTurns) {
    const token = ++selection
    indicate(index, turns)
    pending = true
    const name = turns * 360 + '°  ·  ' + GROUNDS[index].name
    notify('正在计算  ' + name)
    try {
      const next = await solve(index, turns)
      if (token !== selection) return
      if (next !== motion) viewport.setMotion(next)
      motion = next
      currentGround = index
      cursor = loopDelay = 0
      previous = undefined
      if (!guide.open && !document.hidden && auto) playing = true
      playState()
      notify(name, 950)
    } catch (error) {
      if (token !== selection) return
      console.error(error)
      indicate(currentGround, motion.turns)
      notify('未能完成动作，保留原场景', 2600)
    } finally {
      if (token === selection) {
        pending = false
        if (guide.open) updateSummary()
        wake()
      }
    }
  }
  ground.onchange = () => { ground.blur(); void change(Number(ground.value)) }
  const choose = (turns: Turns) => {
    if (turns !== requestedTurns) void change(Number(ground.value), turns)
  }
  button('single').onclick = () => choose(1)
  button('double').onclick = () => choose(2)
  button('triple').onclick = () => choose(3)

  // A drag, pinch or menu dismissal never toggles playback.
  let tap: {id: number, x: number, y: number} | undefined
  canvas.addEventListener('pointerdown', e => {
    tap = e.button === 0 && e.isPrimary && panel.hidden && !e.shiftKey
      ? {id: e.pointerId, x: e.clientX, y: e.clientY} : undefined
    menu(false)
  })
  canvas.addEventListener('pointermove', e => {
    if (tap && Math.hypot(e.clientX - tap.x, e.clientY - tap.y) > 5) tap = undefined
  })
  canvas.addEventListener('pointercancel', () => { tap = undefined })
  canvas.addEventListener('pointerup', e => {
    if (tap?.id === e.pointerId) toggle()
    tap = undefined
  })

  let continueAfterHelp = false
  function credits(on: boolean) {
    byId('guide-title').textContent = on ? '模型来源与开源许可' : '操作说明'
    button('return').hidden = !on
    byId('instructions').hidden = on
    byId('notices').hidden = !on
    if (on && !byId('notices').textContent) void notices()
    guide.scrollTop = 0
  }
  function updateSummary() {
    if (pending) {
      byId('summary').textContent = '正在计算 ' + requestedTurns * 360 + '° · ' + GROUNDS[Number(ground.value)].name
      return
    }
    const g = motion.ground
    byId('summary').textContent = `${motion.turns * 360}° 后空翻 · ${g.name} · 摩擦系数 ${g.friction} · 接触时间常数 ${g.responseMs} ms。腾空 ${motion.touchdown - motion.liftoff} ms，质心最高 ${motion.height.toFixed(3)} m。`
    if (motion.turns > 1) {
      const {pelvis, torso} = aerialRotation(motion)
      const crossings = turnCrossings(motion)
      const times = crossings.map(c => c.ms).join('、')
      byId('summary').textContent += ` 触地前，骨盆在空中转过 ${pelvis.toFixed(1)}°，躯干转过 ${torso.toFixed(1)}°。`
      byId('summary').textContent += ` 离地后第 ${times} 毫秒分别完成各周，最后一周完成时足底距地 ${crossings.at(-1)!.gapMm.toFixed(2)} 毫米。`
    } else {
      byId('summary').textContent += ' 单周按站立到再次站稳的整段动作计，包含起跳和落地时的转动。'
    }
  }
  function help() {
    updateSummary()
    continueAfterHelp = playing
    pause()
    menu(false)
    credits(false)
    guide.showModal()
  }
  button('help').onclick = help
  button('licenses').onclick = () => credits(true)
  button('return').onclick = () => credits(false)
  button('dismiss').onclick = () => guide.close()
  guide.onclick = e => {
    if (e.target !== guide) return
    const r = guide.getBoundingClientRect()
    if (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom) guide.close()
  }
  guide.oncancel = e => {
    if (!byId('notices').hidden) { e.preventDefault(); credits(false) }
  }
  guide.onclose = () => { show(); if (continueAfterHelp && !document.hidden) start() }

  window.addEventListener('keydown', e => {
    if (guide.open || e.altKey || e.ctrlKey || e.metaKey) return
    const code = shortcut(e)
    if (code === 'Escape') {
      if (!panel.hidden) { menu(false); button('settings').focus() }
      else if (title.hidden) visible(true)
      else void toggleFullscreen(true)
      e.preventDefault()
      return
    }
    if (e.target instanceof HTMLSelectElement) return
    if (code === 'ArrowLeft' || code === 'ArrowRight') {
      e.preventDefault()
      step(Math.round(cursor) + (code === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 1 : 16))
      return
    }
    if (e.repeat) return
    if (code.startsWith('Digit')) {
      const n = Number(code.slice(-1))
      if (n === 0) reset()
      else if (n <= GROUNDS.length) void change(n - 1)
      return
    }
    switch (code) {
      case 'Space': e.preventDefault(); toggle(); break
      case 'KeyM': toggleMenu(); break
      case 'KeyD': choose(requestedTurns === 1 ? 2 : requestedTurns === 2 ? 3 : 1); break
      case 'KeyR': start(true); break
      case 'Home': e.preventDefault(); step(0); break
      case 'End': e.preventDefault(); step(motion.duration); break
      case 'KeyH': visible(title.hidden); break
      case 'KeyT': path(); break
      case 'KeyF': case 'F11': e.preventDefault(); void toggleFullscreen(); break
      case 'Slash': help(); break
    }
  })
  document.addEventListener('visibilitychange', () => {
    previous = undefined
    if (!document.hidden) wake()
  })
  playState()
  return (timestamp: number) => {
    const elapsed = previous === undefined ? 0 : clamp(timestamp - previous, 0, 100)
    previous = timestamp
    if (playing && !pending) {
      cursor = Math.min(motion.duration, cursor + elapsed * Number(speed.value))
      if (cursor === motion.duration) {
        if (!repeat) pause()
        else if ((loopDelay += elapsed) > 520) {
          if (auto) viewport.fadeLastFrame()
          cursor = 0
          loopDelay = 0
        }
      }
    }
    const moving = viewport.draw(Math.round(cursor), elapsed / 1000)
    return (playing && !pending) || moving
  }
}

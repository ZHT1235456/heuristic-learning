import { button, byId } from './layout.ts'

/** Hide the floating controls during a replay. Keep a keyboard user's
 * focus, a select menu and deliberate pointer interaction undisturbed. */
export function setupDock() {
  const dock = byId('dock'), panel = byId('panel')
  const title = button('title'), pin = button('pin'), settings = button('settings')
  const picker = CSS.supports('selector(select:open)') ? 'select:open' : 'select:focus'
  let timer = 0, pinned = false, keyboard = false
  const show = () => {
    clearTimeout(timer)
    dock.inert = false
    dock.classList.remove('idle')
    document.body.classList.remove('idle')
    if (dock.hidden || pinned || !panel.hidden || document.querySelector('dialog[open]')) return
    if (keyboard && dock.contains(document.activeElement)) return
    timer = window.setTimeout(() => {
      if (dock.querySelector(picker + ', :active')) { show(); return }
      dock.inert = true
      dock.classList.add('idle')
      document.body.classList.add('idle')
    }, 2800)
  }

  function visible(on: boolean) {
    title.hidden = dock.hidden = !on
    if (!on) menu(false)
    show()
  }
  function menu(open: boolean) {
    if (open) title.hidden = dock.hidden = false
    panel.hidden = !open
    for (const trigger of [title, settings]) trigger.setAttribute('aria-expanded', String(open))
    title.title = open ? '收起控制菜单 (M)' : '打开控制菜单 (M)'
    show()
  }
  const toggleMenu = () => {
    menu(panel.hidden)
    if (keyboard && !panel.hidden) button('loop').focus()
  }
  title.onclick = settings.onclick = toggleMenu
  pin.onclick = () => {
    pinned = !pinned
    pin.setAttribute('aria-pressed', String(pinned))
    show()
  }
  // A pointer parked on the last clicked angle should not keep the bar
  // on screen for the entire replay. Going inert can itself drop focus.
  dock.addEventListener('focusout', () => queueMicrotask(() => { if (!dock.inert) show() }))
  document.addEventListener('focusin', e => {
    if (!panel.hidden && !panel.contains(e.target as Node) && e.target !== settings && e.target !== title) menu(false)
    show()
  })
  document.addEventListener('pointerdown', e => {
    keyboard = false
    if (dock.contains(e.target as Node) && e.target !== settings && !settings.contains(e.target as Node)) menu(false)
    show()
  }, {passive: true})
  document.addEventListener('pointermove', show, {passive: true})
  document.addEventListener('pointerup', show, {passive: true})
  document.addEventListener('wheel', show, {passive: true})
  document.addEventListener('keydown', e => {
    if (e.key === 'Tab') {
      keyboard = true
      visible(true)
    }
    show()
  }, true)
  window.addEventListener('focus', show)
  show()
  return {show, menu, visible, toggleMenu}
}

import { isTauri } from '@tauri-apps/api/core'
import { getCurrentWindow } from '@tauri-apps/api/window'
import { label } from './icons.ts'
import { button } from './layout.ts'

export const desktop = isTauri()

const native = desktop ? getCurrentWindow() : null
let full = desktop
let busy = false

export async function toggleFullscreen(exit = false) {
  if (busy) return
  busy = true
  try {
    if (native) {
      full = await native.isFullscreen()
      await native.setFullscreen(exit ? false : !full)
    } else if (document.fullscreenElement) {
      await document.exitFullscreen()
    } else if (!exit) {
      await document.documentElement.requestFullscreen()
    }
    await syncFullscreen()
  } catch (err) {
    console.warn('切换全屏失败', err)
  } finally {
    busy = false
  }
}

async function syncFullscreen() {
  full = native ? await native.isFullscreen() : !!document.fullscreenElement
  if (button('screen')) label(button('screen'), full ? '退出全屏' : '全屏', full ? 'shrink' : 'expand')
}

export function windowControls() {
  button('screen').onclick = () => void toggleFullscreen()
  if (native) {
    button('quit').onclick = () => void native.close()
  } else {
    document.addEventListener('fullscreenchange', syncFullscreen)
    if (!document.fullscreenEnabled) button('screen').hidden = true
  }
  void syncFullscreen()
}

import { icon, type Icon } from './icons.ts'
import type { ViewName } from '../view/camera.ts'
import { GROUNDS } from '../sim/ground.ts'

const views: Record<ViewName, string> = {
  three: '斜前方', side: '侧视', front: '正视', back: '后视', top: '俯视',
}
const rates = [0.1, 0.25, 0.5, 1, 1.5, 2]
export const byId = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T
export const button = (id: string) => byId<HTMLButtonElement>(id)

function control(name: Icon, title: string, id: string = name, attr = '') {
  return `<button type="button" id="${id}" title="${title}" aria-label="${title}" ${attr}>${icon(name)}</button>`
}

function choice(id: string, name: string, entries: [string, string][], glyph?: Icon) {
  return `<label class="choice ${id}" title="${name}">
    ${glyph ? icon(glyph) : ''}
    <select id="${id}" aria-label="${name}">
      ${entries.map(([key, text]) => `<option value="${key}">${text}</option>`).join('')}
    </select>${icon('angle')}
  </label>`
}

function action(name: Icon, text: string, id: string = name, key = '', attr = '') {
  return `<button type="button" id="${id}" ${attr}>${icon(name)}${text}<kbd>${key}</kbd></button>`
}

export function layout(desktop: boolean) {
  const dock = byId('dock')
  dock.innerHTML = `
    ${control('play','播放')}
    ${control('restart','从头播放 (R)')}
    <i class="divider"></i>
    <div id="turns" role="group" aria-label="空翻角度">
      <button type="button" id="single" aria-pressed="true" title="后空翻一周 (D)" aria-label="360° 后空翻">360°</button>
      <button type="button" id="double" aria-pressed="false" title="一次起跳，空中翻两周 (D)" aria-label="720° 后空翻">720°</button>
      <button type="button" id="triple" aria-pressed="false" title="一次起跳，空中翻三周 (D)" aria-label="1080° 后空翻">1080°</button>
      <button type="button" id="quad" aria-pressed="false" title="一次起跳，空中翻四周 (D)" aria-label="1440° 后空翻">1440°</button>
    </div>
    ${choice('speed','速度',rates.map(r => [String(r),r+'×']))}
    <i class="divider"></i>
    ${choice('ground','地面',[
      ...GROUNDS.map((g, i): [string, string] => [String(i),g.name]),
      ['custom', '自定义'], ['edit', '调整参数…'],
    ],'ground')}
    ${choice('view','视角',[...Object.entries(views) as [string, string][], ['', '自定义']],'camera')}
    ${control('settings','更多控制 (M)','settings','aria-expanded="false" aria-controls="panel"')}
    ${control('expand','全屏','screen')}
  `
  byId<HTMLSelectElement>('ground').querySelector<HTMLOptionElement>('[value="custom"]')!.hidden = true
  dock.hidden = false
  byId('panel').innerHTML = `
    ${action('loop','循环播放','loop','','aria-pressed="true"')}
    ${action('track','质心轨迹','track','T','aria-pressed="false"')}
    ${action('ground','地面参数','adjust','G','aria-haspopup="dialog"')}
    ${action('reset','重置视角','reset','0')}
    <hr>
    ${action('pin','固定控制栏','pin','','aria-pressed="false"')}
    ${action('help','操作说明','help','/','aria-haspopup="dialog"')}
    ${desktop ? action('close','关闭应用','quit','Alt + F4') : ''}
  `
  byId('guide').innerHTML = `
    <div class="guide-header">
      ${control('back','返回','return','hidden')}
      <h2 id="guide-title">操作说明</h2>
      ${control('close','关闭','dismiss')}
    </div>
    <div id="instructions">
      <div class="shortcuts">
        <div>播放或暂停 <kbd>单击 / Space</kbd></div>
        <div>从头播放 <kbd>R</kbd></div>
        <div>切换空翻周数 <kbd>D</kbd></div>
        <div>切换地面 <kbd>1 – ${GROUNDS.length}</kbd></div>
        <div>调整地面参数 <kbd>G</kbd></div>
        <div>前后单步 <kbd>← / →</kbd></div>
        <div>微调 1 毫秒 <kbd>Shift + ← / →</kbd></div>
        <div>旋转与缩放 <kbd>拖动 / 滚轮</kbd></div>
        <div>平移 <kbd>右键拖动</kbd></div>
        <div>重置视角 <kbd>0</kbd></div>
        <div>质心轨迹 <kbd>T</kbd></div>
        <div>更多控制 <kbd>点击标题 / M</kbd></div>
        <div>隐藏或显示界面 <kbd>H</kbd></div>
        <div>切换全屏 <kbd>F / F11</kbd></div>
        <div>退出全屏 <kbd>Esc</kbd></div>
      </div>
      <div class="about">
        <h3>宇树 G1 · 29 自由度</h3>
        <p id="summary"></p>
        <p>控制栏闲置时自动隐去，移动鼠标、触屏或按 Tab 唤回。可在「更多控制」里固定控制栏。</p>
        <p>MuJoCo 以 1 毫秒步长计算关节力矩和刚体运动。控制器根据速度、角动量和足底接触调整动作，全程未使用神经网络。仅用于仿真，未在真机上验证。</p>
      </div>
      <button type="button" id="licenses">模型来源与开源许可</button>
    </div>
    <pre id="notices" hidden></pre>
  `
  button('title').disabled = false
}

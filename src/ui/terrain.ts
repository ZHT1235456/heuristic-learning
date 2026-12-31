import { GROUNDS, type Surface } from '../sim/ground.ts'
import type { Turns } from '../sim/physics.ts'
import { button, byId } from './layout.ts'
import { icon } from './icons.ts'
import { allowed, bounds, PARAMETERS, pick, type Selection } from './parameters.ts'
import './terrain.css'

function row({key, label, unit}: typeof PARAMETERS[number]) {
  return `<div class="parameter">
    <div class="value-row">
      <label for="${key}Value">${label}</label>
      <span class="reading">
        <input type="number" id="${key}Value" inputmode="decimal" required aria-label="${label}数值${unit ? ' ' + unit : ''}">
        ${unit && `<span>${unit}</span>`}
      </span>
    </div>
    <input type="range" id="${key}" aria-label="${label}">
    <div class="bounds">
      <button type="button" id="${key}Min" aria-label="${label}最小值"></button>
      <button type="button" id="${key}Max" aria-label="${label}最大值"></button>
    </div>
  </div>`
}

export function terrainEditor(finish: (selection: Selection | undefined, turns: Turns) => void) {
  const dialog = byId<HTMLDialogElement>('terrain')
  dialog.innerHTML = `<form id="terrainForm" novalidate>
    <div class="guide-header">
      <h2 id="terrainTitle" tabindex="-1" autofocus>地面参数</h2>
      <button type="button" id="closeTerrain" aria-label="取消编辑">${icon('close')}</button>
    </div>
    <div class="terrain-source">
      <label>${icon('ground')}<select id="reference" aria-label="基准地面">
        ${GROUNDS.map((g, i) => `<option value="${i}">${g.name}</option>`).join('')}
      </select>${icon('angle')}</label>
      <span id="terrainAngle"></span>
    </div>
    ${PARAMETERS.map(row).join('')}
    <p id="terrainNote" aria-live="polite"></p>
    <div class="terrain-actions">
      <button type="button" id="restoreGround">${icon('reset')}恢复预设</button>
      <button type="submit" id="applyGround">应用参数</button>
    </div>
  </form>`

  const reference = byId<HTMLSelectElement>('reference')
  const note = byId('terrainNote')
  const apply = button('applyGround')
  const fields = PARAMETERS.map(field => ({
    field,
    slider: byId<HTMLInputElement>(field.key),
    number: byId<HTMLInputElement>(field.key + 'Value'),
    min: button(field.key + 'Min'), max: button(field.key + 'Max'),
  }))
  let turns: Turns = 1
  let hint = ''
  const advice = () => turns === 1 ? '接触时间常数越大，地面越软。'
    : turns === 4 ? '四圈试算可能需要数分钟，可随时取消。'
    : '按预设微调。应用后将重新验证腾空和落地。'

  function values(): Surface {
    const result: Surface = {friction: 0, responseMs: 0, slope: 0}
    for (const {field, number} of fields) result[field.key] = number.valueAsNumber
    return result
  }
  function validate() {
    const base = Number(reference.value)
    const input = values()
    let error = ''
    for (const {number, field} of fields) {
      const {min, max, step} = bounds(base, turns, field)
      const v = input[field.key]
      const out = !(v >= min && v <= max)
      const off = Math.abs(v / step - Math.round(v / step)) >= 1e-7
      number.setAttribute('aria-invalid', String(out || off))
      if (out) error ||= `${field.label}应在 ${min} 至 ${max} 之间。`
      else if (off) error ||= `${field.label}的调整步长为 ${step}${field.unit}。`
    }
    note.textContent = error || hint || advice()
    apply.disabled = !!error
  }

  function setValues(source: Surface) {
    const base = Number(reference.value)
    for (const {slider, number, min, max, field} of fields) {
      const range = bounds(base, turns, field)
      for (const input of [slider, number]) {
        input.min = String(range.min)
        input.max = String(range.max)
        input.step = String(range.step)
        input.value = String(source[field.key])
      }
      const soft = field.key === 'responseMs'
      min.textContent = (soft ? '硬  ' : '') + range.min + field.unit
      max.textContent = range.max + field.unit + (soft ? '  软' : '')
    }
    validate()
  }
  for (const {slider, number, min, max} of fields) {
    const slide = () => {
      number.value = slider.value
      hint = ''
      validate()
    }
    slider.oninput = slide
    min.onclick = () => { slider.value = slider.min; slide() }
    max.onclick = () => { slider.value = slider.max; slide() }
    number.oninput = () => {
      hint = ''
      if (Number.isFinite(number.valueAsNumber)) slider.value = number.value
      validate()
    }
    number.onfocus = () => number.select()
  }

  function reset() {
    hint = ''
    setValues(GROUNDS[Number(reference.value)])
  }
  reference.onchange = reset
  button('restoreGround').onclick = reset
  function leave(selection?: Selection) {
    dialog.close()
    finish(selection, turns)
  }
  button('closeTerrain').onclick = () => leave()
  dialog.oncancel = e => { e.preventDefault(); leave() }
  dialog.onclick = e => {
    if (e.target !== dialog) return
    const r = dialog.getBoundingClientRect()
    if (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom) leave()
  }
  byId<HTMLFormElement>('terrainForm').onsubmit = e => {
    e.preventDefault()
    const base = Number(reference.value)
    const input = values()
    if (!allowed(base, turns, input)) { validate(); return }
    leave(pick(base, input))
  }

  return {
    get open() { return dialog.open },
    show(selection: Selection, target: Turns, message = '') {
      turns = target
      reference.value = String(selection.base)
      byId('terrainAngle').textContent = target * 360 + '°'
      hint = message
      setValues(selection.ground)
      dialog.showModal()
      dialog.scrollTop = 0
    },
  }
}

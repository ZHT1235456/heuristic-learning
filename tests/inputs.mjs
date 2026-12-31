import { strict as assert } from 'node:assert'
import { readFileSync, readdirSync, writeFileSync } from 'node:fs'
import { chromium } from 'playwright-core'
import { preview } from 'vite'
import { physicsKey } from '../src/sim/ground.ts'
import { CHANNEL, STRIDE, RAD } from '../src/sim/model.ts'
import { allowed } from '../src/ui/parameters.ts'
import { nearby, wetLimits } from './cases.mjs'

// Run the bundled solver, WASM and optional motor corrections in an actual
// browser Worker. Compare against the offline tests, which never read the
// packaged corrections. No private application or browser session is used.
const read = path => readFileSync(new URL('../' + path, import.meta.url), 'utf8')
const input = name => JSON.parse(read('src/sim/multiple/' + name + '-inputs.json'))
const corrections = {...input('multi'), ...input('quad'), ...input('wet')}
const matrix = [
  ...nearby.map((ground, i) => ({ground, base: Math.floor(i / 6)})),
  ...wetLimits.map(ground => ({ground, base: ground.slope > 0 ? 6 : 7})),
]
const cases = [2, 3, 4].flatMap(turns => matrix.map(({ground, base}) => {
  assert.ok(allowed(base, turns, ground))
  return {turns, ground, key: physicsKey(turns, ground)}
}))
assert.equal(new Set(cases.map(c => c.key)).size, cases.length)
const expected = new Map()
for (const name of ['localAfter', 'quad-localAfter', 'wet-limits']) {
  const [header, ...data] = read('reports/' + name + '.csv').trim().split(/\r?\n/)
  const fields = header.split(',')
  for (const line of data) {
    const row = Object.fromEntries(line.split(',').map((v, i) => [fields[i], v]))
    if (row.turns === '1') continue
    const key = [row.turns, row.friction, row.responseMs, row.slopeDeg].join(',')
    assert.equal(row.passed, 'true', key)
    assert.ok(!expected.has(key), 'Duplicate key ' + key)
    expected.set(key, row)
  }
}
assert.equal(expected.size, cases.length)
assert.ok(Object.keys(corrections).length > 0, 'Run npm run prepare:inputs first')
for (const key of Object.keys(corrections)) assert.ok(expected.has(key), 'Unverified key ' + key)
const files = readdirSync(new URL('../dist/assets/', import.meta.url)).filter(f => /^worker-.*\.js$/.test(f))
assert.equal(files.length, 1)
const server = await preview({preview: {host: '127.0.0.1', port: 0}, logLevel: 'error'})
let browser
try {
  const binary = process.env.BROWSER_PATH ? {executablePath: process.env.BROWSER_PATH} : {channel: 'msedge'}
  browser = await chromium.launch({headless: true, ...binary})
  const page = await browser.newPage()
  const url = server.resolvedUrls.local[0] + 'solver-check.html'
  await page.route(url, r => r.fulfill({contentType: 'text/html', body: '<!doctype html><title>Solver check</title>'}))
  await page.goto(url)
  const worker = await page.evaluateHandle(file => new Worker('./assets/' + file, {type: 'module'}), files[0])
  const lines = ['turns,friction,responseMs,slopeDeg,motorCorrection,passed,flightMs,airbornePelvisDeg,airborneTorsoDeg']
  for (const [index, {ground, turns, key}] of cases.entries()) {
    const result = await worker.evaluate((w, {ground, turns, index, stride, ch, rad}) => new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error('Check failed or slow fallback at ' + index)), 60000)
      w.onerror = e => { clearTimeout(timer); reject(new Error(e.message)) }
      w.onmessage = ({data}) => {
        clearTimeout(timer)
        if (data.error || data.index !== index) return reject(new Error(data.error || 'Response ID changed'))
        const {liftoff, touchdown, frames, correction} = data.motion
        const degrees = axis => (frames[liftoff * stride + axis] - frames[(touchdown - 1) * stride + axis]) / rad
        resolve({input: correction && JSON.stringify(correction), flightMs: touchdown - liftoff,
          pelvis: degrees(ch.pitch), torso: degrees(ch.torsoPitch)})
      }
      w.postMessage({ground, turns, index})
    }), {ground, turns, index, stride: STRIDE, ch: CHANNEL, rad: RAD})
    const row = expected.get(key)
    assert.ok(row, key)
    assert.equal(result.input, JSON.stringify(corrections[key]), key)
    assert.equal(result.flightMs, Number(row.flightMs), key)
    assert.ok(Math.min(result.pelvis, result.torso) >= 360 * turns, key)
    assert.ok(Math.abs(result.pelvis - Number(row.airbornePelvisDeg)) <= .001, key)
    assert.ok(Math.abs(result.torso - Number(row.airborneTorsoDeg)) <= .001, key)
    lines.push([key, !!corrections[key], true, result.flightMs, result.pelvis.toFixed(3), result.torso.toFixed(3)].join(','))
    if (!((index + 1) % 12)) console.log(index + 1, '/', cases.length, 'worker runs passed')
  }
  writeFileSync(new URL('../reports/inputs.csv', import.meta.url), lines.join('\n') + '\n')
  console.log(Object.keys(corrections).length, 'motor corrections checked,', cases.length, 'endpoints verified')
} finally {
  await browser?.close()
  await server.close()
}

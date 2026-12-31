import { strict as assert } from 'node:assert'

/** Exercises the worker, real solver, cancellation and the selection shown
 * in the UI together. The surrounding test starts on preset 3, one turn. */
export async function exerciseTerrain(page) {
  const el = id => page.locator('#' + id)
  const key = code => page.keyboard.press(code)
  const apply = async (timeout = 75000) => {
    await el('applyGround').click()
    await el('terrain').waitFor({state: 'hidden'})
    await el('loader').waitFor({state: 'hidden', timeout})
    assert.equal(await el('terrain').isVisible(), false, await el('terrainNote').textContent())
  }
  const summary = async () => {
    await key('/')
    await el('guide').waitFor({state: 'visible'})
    const text = await el('summary').textContent()
    await key('Escape')
    return text
  }
  const bounds = async (field, a, b) => {
    assert.equal(await el(field).getAttribute('min'), String(a))
    assert.equal(await el(field).getAttribute('max'), String(b))
  }
  await el('ground').selectOption('edit')
  await el('terrain').waitFor({state: 'visible'})
  assert.equal(await el('reference').inputValue(), '2')
  await bounds('friction', .15, 1.25)
  await bounds('responseMs', 2.2, 10)
  await bounds('slope', -5, 5)
  await el('frictionValue').fill('0.1')
  assert.ok(await el('applyGround').isDisabled())
  assert.equal(await el('frictionValue').getAttribute('aria-invalid'), 'true')
  await key('Escape')
  assert.equal(await el('ground').inputValue(), '2')
  assert.equal(await el('terrain').isVisible(), false)

  await key('g')
  await el('reference').selectOption('0')
  await el('frictionValue').fill('0.55')
  await el('responseMsValue').fill('5')
  await el('slopeValue').fill('-2.5')
  assert.equal(await el('friction').inputValue(), '0.55')
  assert.ok(await el('applyGround').isEnabled())
  await apply()
  assert.equal(await el('ground').inputValue(), 'custom')
  const original = await summary()
  assert.match(original, /360°.*自定义.*0\.55.*5 ms.*-2\.5°.*腾空/)

  // Change the finish while keeping the three inputs exactly the same.
  // The telemetry must survive a cache hit, and the floor has to redraw.
  // Use a patch of paving away from the robot, dock and other controls.
  const floorColour = async () => {
    const png = await page.screenshot({clip: {x: 60, y: 562, width: 174, height: 96}})
    return page.evaluate(async base64 => {
      const data = Uint8Array.from(atob(base64), c => c.charCodeAt(0))
      const image = await createImageBitmap(new Blob([data], {type: 'image/png'}))
      const ctx = new OffscreenCanvas(image.width, image.height).getContext('2d')
      ctx.drawImage(image, 0, 0)
      const pixels = ctx.getImageData(0, 0, image.width, image.height).data
      image.close()
      const mean = [0, 0, 0]
      for (let i = 0; i < pixels.length; i += 4) {
        for (let k = 0; k < 3; k++) mean[k] += pixels[i + k]
      }
      return mean.map(total => total * 4 / pixels.length)
    }, png.toString('base64'))
  }
  async function sameGround(base) {
    await key('g')
    await el('reference').selectOption(String(base))
    await el('frictionValue').fill('0.55')
    await el('responseMsValue').fill('5')
    await el('slopeValue').fill('-2.5')
    await apply()
    assert.equal(await summary(), original)
    return floorColour()
  }
  const dry = await floorColour()
  const wet = await sameGround(6)
  const restored = await sameGround(0)
  assert.ok(wet[2] - wet[0] > dry[2] - dry[0] + 5, JSON.stringify({dry, wet}))
  assert.ok(dry.every((v, i) => Math.abs(v - restored[i]) < 2), JSON.stringify({dry, restored}))
  console.log('Matched terrain telemetry and verified wet and dry rendering on identical inputs')

  // An incompatible rotation should offer its narrower range and wait.
  await page.mouse.move(150, 177)
  await el('quad').click()
  await el('terrain').waitFor({state: 'visible'})
  assert.equal(await el('terrainAngle').innerText(), '1440°')
  assert.match(await el('terrainNote').innerText(), /超出/)
  await el('closeTerrain').click()
  assert.equal(await summary(), original)
  await el('quad').click()
  await el('restoreGround').click()
  await apply()
  assert.match(await summary(), /1440°.*标准平台/)
  await key('g')
  await el('reference').selectOption('6')
  await bounds('friction', .19, .21)
  await bounds('responseMs', 3.45, 3.55)
  await bounds('slope', 4.95, 5.05)
  await el('frictionMin').click()
  assert.equal(await el('frictionValue').inputValue(), '0.19')
  await el('responseMsValue').fill('3.52')
  await el('slopeValue').fill('5.025')
  await el('applyGround').click()
  await key('h')
  const box = await el('cancelSolve').boundingBox()
  assert.ok(box && box.y > 0 && box.y + box.height < 120 && box.x >= 0)
  await el('cancelSolve').click()
  await key('h')
  await el('loader').waitFor({state: 'hidden'})
  assert.equal(await el('ground').inputValue(), '0')
  assert.match(await summary(), /1440°.*标准平台/)

  // Control only the timing of one synthetic failure so it occurs while
  // help is modal. Every successful result in this suite uses real physics.
  await page.evaluate(() => {
    const original = Worker.prototype.postMessage
    Worker.prototype.postMessage = function (request, ...options) {
      if (request?.ground?.friction !== 1.243) return original.call(this, request, ...options)
      Worker.prototype.postMessage = original
      window.rejectTestMotion = () => this.dispatchEvent(new MessageEvent('message', {
        data: {index: request.index, error: '动作未完成稳定落地'},
      }))
    }
  })
  await key('g')
  await el('frictionValue').fill('1.243')
  await el('responseMsValue').fill('3.51')
  await el('slopeValue').fill('-0.015')
  await key('Enter')
  await el('cancelSolve').waitFor({state: 'visible'})
  await key('/')
  await el('guide').waitFor({state: 'visible'})
  assert.match(await el('summary').textContent(), /正在计算.*1440°.*1\.243.*3\.51 ms.*-0\.015°/)
  await page.evaluate(() => { window.rejectTestMotion(); delete window.rejectTestMotion })
  await page.waitForFunction(() => document.querySelector('#summary').textContent.includes('未能稳定'))
  await key('Escape')
  await el('terrain').waitFor({state: 'visible'})
  assert.match(await el('terrainNote').textContent(), /未能稳定/)
  assert.equal(await el('frictionValue').inputValue(), '1.243')
  assert.equal(await el('responseMsValue').inputValue(), '3.51')
  assert.equal(await el('slopeValue').inputValue(), '-0.015')
  await key('Escape')
  assert.match(await summary(), /1440°.*标准平台/)

  // Verify a custom four-turn motion and reuse its parameters at one turn.
  await key('m')
  await el('adjust').click()
  await el('friction').focus()
  await key('Home')
  assert.equal(await el('frictionValue').inputValue(), '1.24')
  await apply(300000)
  assert.match(await summary(), /1440°.*自定义.*1\.24.*腾空.*第.*毫秒/)
  await page.mouse.move(120, 190)
  await el('single').click()
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  assert.match(await summary(), /360°.*自定义.*1\.24.*腾空/)
  await key('2')
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  await page.mouse.move(312, 220)
  await el('triple').click()
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  await key('g')
  await el('responseMsMin').click()
  assert.equal(await el('responseMsValue').inputValue(), '2.45')
  await apply(300000)
  const three = await summary()
  assert.match(three, /1080°.*自定义.*0\.85.*2\.45 ms.*0°.*腾空/)
  await key('3')
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  await page.mouse.move(217, 240)
  await el('ground').selectOption('custom')
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  assert.equal(await summary(), three)

  // Verify the wet boundary cases through the editor and the solver.
  // Changing the number of turns must keep every compatible parameter.
  await key('g')
  await el('reference').selectOption('6')
  await el('frictionMin').click()
  await el('responseMsMax').click()
  await el('slopeMin').click()
  await apply()
  const wetThree = await summary()
  assert.match(wetThree, /1080°.*自定义.*0\.19.*3\.55 ms.*4\.95°.*腾空.*第.*毫秒/)
  await key('d')
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  assert.match(await summary(), /1440°.*自定义.*0\.19.*3\.55 ms.*4\.95°.*腾空/)
  await key('g')
  await el('responseMsMin').click()
  await apply()
  const wetFour = await summary()
  assert.match(wetFour, /1440°.*自定义.*0\.19.*3\.45 ms.*4\.95°.*腾空/)
  const times = wetFour.match(/离地后第 ([0-9、]+) 毫秒/)?.[1].split('、').map(Number)
  assert.equal(times?.length, 4)
  assert.ok(times[3] < Number(wetFour.match(/腾空 (\d+) ms/)?.[1]))
  assert.ok(Number(wetFour.match(/足底距地 ([0-9.]+) 毫米/)?.[1]) > 0)
  await key('g')
  await el('slopeMax').click()
  await apply()
  const high = await summary()
  assert.match(high, /1440°.*自定义.*5\.05°.*腾空/)
  await key('d')
  await el('terrain').waitFor({state: 'visible'})
  assert.equal(await el('terrainAngle').innerText(), '360°')
  assert.match(await el('terrainNote').innerText(), /超出/)
  await key('Escape')
  assert.equal(await summary(), high)
  console.log('Wet slope endpoint actions, turn counts and range transition OK')

  await key('3')
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  await page.mouse.move(217, 244)
  await el('single').click()
  await el('loader').waitFor({state: 'hidden', timeout: 75000})
  assert.equal(await el('ground').inputValue(), '2')
  console.log('Ground parameters, draft, validation, cancellation and recovery OK')
}

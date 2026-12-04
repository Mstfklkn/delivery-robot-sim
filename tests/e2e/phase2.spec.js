import { test, expect } from '@playwright/test'

function watchErrors(page) {
  const errors = []
  page.on('console', (msg) => { if (msg.type() === 'error') errors.push(msg.text()) })
  page.on('pageerror', (err) => errors.push(err.message))
  return errors
}

async function ready(page) {
  await page.goto('/')
  await page.waitForFunction(() => window.__adr && window.__adr.sim.stepCount > 10 && window.__adr.line.latest)
}

/** Distance from the LDR midpoint to the nearest tape centreline, computed in the page. */
const sensorError = (page) => page.evaluate(() => {
  const { robot, track } = window.__adr
  const { x, y, theta } = robot.pose
  const f = robot.config.ldrForwardOffset
  return track.distanceToLine(x + f * Math.cos(theta), y + f * Math.sin(theta))
})

test('renders the track and shows live LDR readings from the real geometry', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await expect(page.locator('[data-bind="ldrThreshold"]')).toHaveText('500')
  // At the start station the sensors straddle the line: both WHITE but in view
  const left = Number(await page.locator('[data-bind="leftLdr"]').textContent())
  const right = Number(await page.locator('[data-bind="rightLdr"]').textContent())
  expect(left).toBeGreaterThan(500)
  expect(left).toBeLessThan(870)
  expect(right).toBe(left)
  await expect(page.locator('[data-bind="leftLdrState"]')).toHaveText('WHITE')
  await expect(page.locator('[data-bind="lineStatus"]')).toHaveText('DETECTED')
  // Cross-check the dashboard against the sensor model evaluated on the same track
  const expected = await page.evaluate(() => window.__adr.line.latest.left.raw)
  expect(left).toBe(expected)
  await page.screenshot({ path: 'test-results/phase2-start.png' })
  expect(errors).toEqual([])
})

test('follows the line autonomously in real time and keeps the sensors on it', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  const start = await page.evaluate(() => ({ ...window.__adr.robot.pose }))
  await page.getByRole('button', { name: 'Start line following' }).click()
  await expect(page.locator('[data-bind="mode"]')).toHaveText('AUTONOMOUS')
  await expect(page.locator('[data-bind="followerStatus"]')).toHaveText('FOLLOWING')
  let worst = 0
  for (let i = 0; i < 12; i++) {
    await page.waitForTimeout(500)
    worst = Math.max(worst, await sensorError(page))
  }
  const now = await page.evaluate(() => ({ ...window.__adr.robot.pose }))
  expect(Math.hypot(now.x - start.x, now.y - start.y)).toBeGreaterThan(0.5)
  expect(worst).toBeLessThan(0.03)
  await expect(page.locator('[data-bind="leftPwm"]')).not.toHaveText('0')
  await page.screenshot({ path: 'test-results/phase2-following.png' })
  expect(errors).toEqual([])
})

test('manual keys cannot fight AUTONOMOUS; Space stops and returns to MANUAL', async ({ page }) => {
  await ready(page)
  await page.keyboard.press('KeyL')
  await expect(page.locator('[data-bind="mode"]')).toHaveText('AUTONOMOUS')
  await page.keyboard.down('KeyA')
  await page.waitForTimeout(300)
  await page.keyboard.up('KeyA')
  await expect(page.locator('.log')).toContainText('Manual drive ignored')
  expect(await page.evaluate(() => window.__adr.arbiter.mode)).toBe('AUTONOMOUS')

  await page.keyboard.press('Space')
  await expect(page.locator('[data-bind="mode"]')).toHaveText('MANUAL')
  await expect(page.locator('[data-bind="followerStatus"]')).toHaveText('DISABLED')
  const cmds = await page.evaluate(() => [window.__adr.robot.motors.left.command, window.__adr.robot.motors.right.command])
  expect(cmds).toEqual([0, 0])
})

test('parameter sliders are validated; controller mode can be switched', async ({ page }) => {
  await ready(page)
  const base = page.locator('input[data-param="lineBasePwm"]')
  await base.fill('180')
  expect(await page.evaluate(() => window.__adr.robot.config.lineBasePwm)).toBe(180)

  // Threshold above the line-presence level is rejected and the slider snaps back
  await page.locator('input[data-param="ldrThreshold"]').fill('950')
  await expect(page.locator('[data-bind="paramError"]')).toContainText('linePresenceLevel')
  expect(await page.evaluate(() => window.__adr.robot.config.ldrThreshold)).toBe(500)
  await expect(page.locator('input[data-param="ldrThreshold"]')).toHaveValue('500')

  await page.locator('[data-control="controllerMode"]').selectOption('PID')
  expect(await page.evaluate(() => window.__adr.line.controllerMode)).toBe('PID')
})

test('camera mode label in the 3D view follows the selected mode', async ({ page }) => {
  await ready(page)
  await page.keyboard.press('KeyC')
  await expect(page.locator('[data-bind="cameraChip"]')).toHaveText('camera: free')
  await expect(page.locator('[data-bind="cameraMode"]')).toHaveText('free')
})

test('completes the route to the delivery marker (fast-forwarded in the browser)', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.getByRole('button', { name: 'Start line following' }).click()
  // Run the real browser simulation faster than real time
  const result = await page.evaluate(() => {
    const { sim, line } = window.__adr
    sim.pause()
    let steps = 0
    while (line.follower.status !== 'AT_MARKER' && steps < 120 * 90) { sim.step(); steps++ }
    sim.resume()
    return { status: line.follower.status, markers: line.markerEvents, seconds: steps / 120 }
  })
  expect(result.status).toBe('AT_MARKER')
  expect(result.markers).toBe(1)
  await expect(page.locator('[data-bind="markerStatus"]')).toContainText('DETECTED')
  await expect(page.locator('.log')).toContainText('Delivery marker detected')
  await page.waitForTimeout(300)
  await page.screenshot({ path: 'test-results/phase2-marker.png' })
  expect(errors).toEqual([])
})

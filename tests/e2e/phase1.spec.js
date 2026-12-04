import { test, expect } from '@playwright/test'

/** Collects console errors and uncaught exceptions for the whole page lifetime. */
function watchErrors(page) {
  const errors = []
  page.on('console', (msg) => { if (msg.type() === 'error') errors.push(msg.text()) })
  page.on('pageerror', (err) => errors.push(err.message))
  return errors
}

const pose = (page) => page.evaluate(() => ({ ...window.__adr.robot.pose }))

test('loads the 3D scene without console errors', async ({ page }) => {
  const errors = watchErrors(page)
  await page.goto('/')
  await expect(page.locator('#viewport canvas')).toBeVisible()
  await page.waitForFunction(() => window.__adr && window.__adr.sim.stepCount > 30)
  await expect(page.locator('#fatal')).toBeHidden()
  await expect(page.locator('[data-bind="mode"]')).toHaveText('MANUAL')
  await page.screenshot({ path: 'test-results/phase1-initial.png' })
  expect(errors).toEqual([])
})

test('robot stays stationary without input', async ({ page }) => {
  await page.goto('/')
  await page.waitForFunction(() => window.__adr && window.__adr.sim.stepCount > 10)
  const before = await pose(page)
  await page.waitForTimeout(500)
  expect(await pose(page)).toEqual(before)
})

test('keyboard drives the robot through the differential-drive model', async ({ page }) => {
  const errors = watchErrors(page)
  await page.goto('/')
  await page.waitForFunction(() => window.__adr && window.__adr.sim.stepCount > 10)
  await page.locator('#viewport canvas').click({ position: { x: 5, y: 5 } })

  // Forward: x increases (start station faces +x), heading unchanged
  const start = await pose(page)
  await page.keyboard.down('KeyW')
  await page.waitForTimeout(1200)
  await page.keyboard.up('KeyW')
  const afterForward = await pose(page)
  expect(afterForward.x - start.x).toBeGreaterThan(0.1)
  expect(Math.abs(afterForward.theta - start.theta)).toBeLessThan(1e-6)
  await expect(page.locator('[data-bind="leftPwm"]')).not.toHaveText('—')

  // Pivot left: heading increases, position (axle midpoint) stays put once stopped
  await page.waitForTimeout(800) // let the motors spin down
  const beforePivot = await pose(page)
  await page.keyboard.down('KeyA')
  await page.waitForTimeout(800)
  await page.keyboard.up('KeyA')
  await page.waitForTimeout(600)
  const afterPivot = await pose(page)
  expect(afterPivot.theta).toBeGreaterThan(beforePivot.theta + 0.3)
  expect(Math.hypot(afterPivot.x - beforePivot.x, afterPivot.y - beforePivot.y)).toBeLessThan(0.01)

  // Wheels animate: wheel angles advanced
  const wheel = await page.evaluate(() => window.__adr.robot.motors.left.wheelAngle)
  expect(Math.abs(wheel)).toBeGreaterThan(1)

  await page.screenshot({ path: 'test-results/phase1-driven.png' })
  expect(errors).toEqual([])
})

test('gripper, pause and reset controls work', async ({ page }) => {
  await page.goto('/')
  await page.waitForFunction(() => window.__adr && window.__adr.sim.stepCount > 10)
  await page.keyboard.press('KeyG')
  await expect(page.locator('[data-bind="gripperState"]')).toHaveText('CLOSED', { timeout: 3000 })

  await page.getByRole('button', { name: 'Pause' }).click()
  const t = await page.evaluate(() => window.__adr.sim.simTime)
  await page.waitForTimeout(300)
  expect(await page.evaluate(() => window.__adr.sim.simTime)).toBe(t)
  await page.getByRole('button', { name: 'Resume' }).click()

  await page.keyboard.down('KeyW')
  await page.waitForTimeout(500)
  await page.keyboard.up('KeyW')
  await page.getByRole('button', { name: 'Reset to start' }).click()
  const startPose = await page.evaluate(() => ({ ...window.__adr.startPose }))
  expect(await pose(page)).toEqual(startPose)
  await expect(page.locator('.log')).toContainText('Robot reset')
})

import { test, expect } from '@playwright/test'
import { watchErrors, openApp, freeze, unfreeze, advance, runUntil, holdKey, waitFrames } from './support/sim.js'

const pose = (page) => page.evaluate(() => ({ ...window.__adr.robot.pose }))

/** Opens the app, then hands the simulation clock to the test. */
async function ready(page) {
  await openApp(page)
  await freeze(page)
}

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

test('the real-time loop advances the simulation without running ahead of the wall clock', async ({ page }) => {
  await openApp(page)
  const sample = await page.evaluate(() => new Promise((resolve) => {
    const { sim } = window.__adr
    const t0 = performance.now()
    const s0 = sim.simTime
    let frames = 0
    const tick = () => {
      frames += 1
      if (frames < 10) { requestAnimationFrame(tick); return }
      resolve({ wall: (performance.now() - t0) / 1000, sim: sim.simTime - s0, fixedDt: sim.fixedDt, maxFrame: sim.maxFrameTime })
    }
    requestAnimationFrame(tick)
  }))
  expect(sample.sim).toBeGreaterThan(0)
  // Fixed steps consume real elapsed time; at most one clamped frame of carry-over can land in the window
  expect(sample.sim).toBeLessThanOrEqual(sample.wall + sample.maxFrame + sample.fixedDt)
})

test('robot stays stationary without input', async ({ page }) => {
  await ready(page)
  const before = await pose(page)
  await advance(page, 0.5)
  expect(await pose(page)).toEqual(before)
})

test('keyboard drives the robot through the differential-drive model', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.locator('#viewport canvas').click({ position: { x: 5, y: 5 } })

  // Forward: x increases (start station faces +x), heading unchanged
  const start = await pose(page)
  await holdKey(page, 'KeyW', 1.2)
  const afterForward = await pose(page)
  expect(afterForward.x - start.x).toBeGreaterThan(0.1)
  expect(Math.abs(afterForward.theta - start.theta)).toBeLessThan(1e-6)
  await expect(page.locator('[data-bind="leftPwm"]')).not.toHaveText('—')

  // Pivot left: heading increases, position (axle midpoint) stays put once stopped
  await advance(page, 0.8) // let the motors spin down
  const beforePivot = await pose(page)
  await holdKey(page, 'KeyA', 0.8)
  await advance(page, 0.6)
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
  await ready(page)
  await page.keyboard.press('KeyG')
  expect((await runUntil(page, (app) => app.robot.gripper.state === 'CLOSED', { maxSeconds: 3 })).met).toBe(true)
  await expect(page.locator('[data-bind="gripperState"]')).toHaveText('CLOSED')

  // The Pause button toggles the real-time loop: hand it back first
  await unfreeze(page)
  await page.getByRole('button', { name: 'Pause' }).click()
  expect(await page.evaluate(() => window.__adr.sim.paused)).toBe(true)
  const t = await page.evaluate(() => window.__adr.sim.simTime)
  await page.waitForTimeout(300)
  await waitFrames(page, 5) // at least 300 ms and 5 rendered frames: the render loop runs, the simulation does not
  expect(await page.evaluate(() => window.__adr.sim.simTime)).toBe(t)
  await page.getByRole('button', { name: 'Resume' }).click()
  expect(await page.evaluate(() => window.__adr.sim.paused)).toBe(false)

  await holdKey(page, 'KeyW', 0.5)
  await page.getByRole('button', { name: 'Reset to start' }).click()
  const startPose = await page.evaluate(() => ({ ...window.__adr.startPose }))
  expect(await pose(page)).toEqual(startPose)
  await expect(page.locator('.log')).toContainText('Robot reset')
})

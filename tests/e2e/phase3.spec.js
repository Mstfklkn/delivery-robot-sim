import { test, expect } from '@playwright/test'
import { watchErrors, openApp, freeze, advance, runUntil, waitFrames } from './support/sim.js'

/** Opens the app once the ultrasonic reports CLEAR, then hands the simulation clock to the test. */
async function ready(page) {
  await openApp(page, { condition: (app) => app.safety.state === 'CLEAR' })
  await freeze(page)
}

const state = (page) => page.evaluate(() => {
  const { robot, safety, line, arbiter } = window.__adr
  return {
    pose: { ...robot.pose },
    moving: robot.isMoving,
    cmds: [robot.motors.left.command, robot.motors.right.command],
    safety: safety.state,
    latched: safety.estop.latched,
    follower: line.follower.status,
    mode: arbiter.mode,
    reading: safety.latest && { status: safety.latest.status, cm: safety.latest.distanceCm, hit: safety.latest.hitId },
  }
})

const isMoving = (app) => app.robot.isMoving

test('shows a live ultrasonic reading from the scene geometry', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await expect(page.locator('[data-bind="safetyState"]')).toHaveText('CLEAR')
  await expect(page.locator('[data-bind="sensorValidity"]')).toHaveText('VALID')
  await expect(page.locator('[data-bind="estopLatch"]')).toHaveText('released')
  await page.keyboard.press('KeyB') // test box 45 cm ahead of the sensor
  // The next 60 ms measurement sees the new box (the cart ~2 m away may echo first)
  const seen = await runUntil(page, (app) => Boolean(app.safety.latest?.hitId?.startsWith('obstacle-')), { maxSeconds: 0.5 })
  expect(seen.met).toBe(true)
  const s = await state(page)
  expect(s.reading.cm).toBeCloseTo(45, 0)
  await expect(page.locator('[data-bind="ultraDistance"]')).toHaveText(`${s.reading.cm.toFixed(1)} cm`)
  await expect(page.locator('[data-bind="obstacleDetected"]')).toContainText('DETECTED')
  expect(errors).toEqual([])
})

test('autonomous robot stops for an obstacle, stays stopped, and resumes when it is removed', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.keyboard.press('KeyB')
  await page.getByRole('button', { name: 'Start line following' }).click()
  const stop = await runUntil(page, (app) => app.line.follower.status === 'OBSTACLE_WAIT' && !app.robot.isMoving, { maxSeconds: 15 })
  expect(stop.met).toBe(true)
  await expect(page.locator('[data-bind="safetyState"]')).toHaveText('OBSTACLE_STOP')
  await expect(page.locator('[data-bind="followerStatus"]')).toHaveText('OBSTACLE_WAIT')
  await expect(page.locator('#app')).toHaveClass(/app--obstacle/)
  const stopped = await state(page)
  expect(stopped.reading.cm).toBeLessThanOrEqual(15)
  expect(stopped.cmds).toEqual([0, 0])
  await advance(page, 1.5)
  expect((await state(page)).pose).toEqual(stopped.pose)
  await page.screenshot({ path: 'test-results/phase3-obstacle-stop.png' })

  await page.getByRole('button', { name: 'Remove placed' }).click()
  expect((await runUntil(page, isMoving, { maxSeconds: 5 })).met).toBe(true)
  await expect(page.locator('[data-bind="followerStatus"]')).toHaveText('FOLLOWING')
  expect(errors).toEqual([])
})

test('manual driving cannot bypass the obstacle stop', async ({ page }) => {
  await ready(page)
  await page.keyboard.press('KeyB')
  await page.locator('#viewport canvas').click({ position: { x: 5, y: 5 } })
  await page.keyboard.down('KeyW')
  await advance(page, 4)
  const s = await state(page) // read while W is still held
  await page.keyboard.up('KeyW')
  expect(s.safety).toBe('OBSTACLE_STOP')
  expect(s.moving).toBe(false)
  expect(s.reading.cm).toBeLessThanOrEqual(15)
  await expect(page.locator('.log')).toContainText('MANUAL command rejected: OBSTACLE_STOP')
})

test('emergency stop latches, blocks every input, and reset restarts nothing', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.getByRole('button', { name: 'Start line following' }).click()
  expect((await runUntil(page, isMoving, { maxSeconds: 5 })).met).toBe(true)
  await page.getByRole('button', { name: 'EMERGENCY STOP' }).click()

  await expect(page.locator('[data-bind="estopBanner"]')).toBeVisible()
  await expect(page.locator('[data-bind="safetyState"]')).toHaveText('EMERGENCY_STOP')
  await expect(page.locator('[data-bind="estopLatch"]')).toHaveText('LATCHED')
  await expect(page.locator('#app')).toHaveClass(/app--estop/)
  let s = await state(page)
  expect(s.cmds).toEqual([0, 0])
  expect(s.mode).toBe('MANUAL')
  expect(s.follower).toBe('DISABLED')
  await advance(page, 0.6)
  await waitFrames(page, 2)
  await page.screenshot({ path: 'test-results/phase3-estop.png' })

  // Drive keys, line following and a mode switch cannot bypass the latch
  const before = (await state(page)).pose
  await page.keyboard.down('KeyW')
  await advance(page, 0.8)
  await page.keyboard.up('KeyW')
  await page.keyboard.press('KeyL')
  await advance(page, 0.3)
  s = await state(page)
  expect(s.pose).toEqual(before)
  expect(s.latched).toBe(true)
  await expect(page.locator('.log')).toContainText('MANUAL command rejected: EMERGENCY_STOP')
  await expect(page.locator('.log')).toContainText('Line following not started')

  // Reset needs confirmation: dismissing keeps the latch
  page.once('dialog', (dialog) => dialog.dismiss())
  await page.getByRole('button', { name: 'Reset E-stop…' }).click()
  expect((await state(page)).latched).toBe(true)
  page.once('dialog', (dialog) => dialog.accept())
  await page.getByRole('button', { name: 'Reset E-stop…' }).click()
  await expect(page.locator('[data-bind="estopLatch"]')).toHaveText('released')
  await expect(page.locator('[data-bind="estopBanner"]')).toBeHidden()
  await advance(page, 0.8)
  s = await state(page)
  expect(s.pose).toEqual(before) // reset restarted nothing
  expect(s.cmds).toEqual([0, 0])

  // A new drive command moves the robot again
  await page.keyboard.down('KeyW')
  const moved = await runUntil(page, isMoving, { maxSeconds: 3 })
  await page.keyboard.up('KeyW')
  expect(moved.met).toBe(true)
  expect(errors).toEqual([])
})

test('Esc triggers the emergency stop; Space is an ordinary, non-latched stop', async ({ page }) => {
  await ready(page)
  await page.keyboard.press('KeyL')
  expect((await runUntil(page, isMoving, { maxSeconds: 5 })).met).toBe(true)
  await page.keyboard.press('Space')
  let s = await state(page)
  expect(s.latched).toBe(false)
  expect(s.mode).toBe('MANUAL')
  await page.keyboard.press('Escape')
  s = await state(page)
  expect(s.latched).toBe(true)
  await expect(page.locator('[data-bind="estopBanner"]')).toBeVisible()
})

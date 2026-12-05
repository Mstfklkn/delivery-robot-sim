import { test, expect } from '@playwright/test'

function watchErrors(page) {
  const errors = []
  page.on('console', (msg) => { if (msg.type() === 'error') errors.push(msg.text()) })
  page.on('pageerror', (err) => errors.push(err.message))
  return errors
}

async function ready(page, scene = 'network') {
  await page.goto(`/?scene=${scene}`)
  await page.waitForFunction(() => window.__adr && window.__adr.safety.state === 'CLEAR')
}

/** Runs the real browser simulation faster than real time until `status` (or the limit). */
const fastForward = (page, until, seconds = 150) => page.evaluate(({ until, seconds }) => {
  const { sim, navigation } = window.__adr
  sim.pause()
  let steps = 0
  const done = () => (until === 'COMPLETE' ? navigation.mission.status === 'COMPLETE' : navigation.controller.status === until)
  while (!done() && steps < seconds * 120) { sim.step(); steps++ }
  sim.resume()
  return { nav: navigation.controller.status, mission: navigation.mission.status, seconds: steps / 120 }
}, { until, seconds })

/**
 * Deterministic start: pauses the simulation at the next step count divisible by 36. 36 physics
 * steps = 300 ms, a common multiple of the 8.33 ms step, the 20 ms LDR sample interval and the
 * 60 ms ultrasonic cycle, and every sampler's schedule is a function of the step count only —
 * so navigation started there begins at the same point of every sensor schedule, with the robot
 * at rest at START. Without this the Navigate click lands at a random point of the 20 ms LDR
 * schedule (real-time browser), and in ≈ 1 of 4 start phases the T3 side-branch pulse falls
 * outside its ±5 cm window (documented Phase 4 limitation), so T3 is passed by odometry.
 */
const SCHEDULE_PERIOD_STEPS = 36
const alignToSchedule = (page) => page.evaluate((period) => {
  const { sim } = window.__adr
  sim.pause()
  while (sim.stepCount % period !== 0) sim.step()
  return sim.stepCount
}, SCHEDULE_PERIOD_STEPS)

/** Advances the paused simulation by exactly `steps` fixed steps. */
const stepFor = (page, steps) => page.evaluate((n) => {
  const { sim } = window.__adr
  for (let i = 0; i < n; i++) sim.step()
}, steps)

test('loads the warehouse network with navigation graph, destinations and route overlay', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  expect(await page.evaluate(() => window.__adr.scene.id)).toBe('network')
  await expect(page.locator('[data-control="scene"]')).toHaveValue('network')
  const options = await page.locator('[data-control="destination"] option').allTextContents()
  expect(options).toEqual(expect.arrayContaining(['START', 'PICKUP', 'DELIVERY', 'END']))
  await expect(page.locator('[data-bind="navStatus"]')).toHaveText('IDLE')
  expect(await page.evaluate(() => window.__adr.routeOverlay.root.children.length)).toBeGreaterThan(15)
  expect(errors).toEqual([])
})

test('navigates to a selected destination through junction decisions', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.locator('[data-control="destination"]').selectOption('DELIVERY')
  const startStep = await alignToSchedule(page)
  // The real Navigate button (same handler as in normal use), clicked while the simulation is paused
  await page.getByRole('button', { name: 'Navigate' }).click()
  expect(await page.evaluate(() => window.__adr.sim.stepCount)).toBe(startStep)
  await expect(page.locator('[data-bind="navRoute"]')).toContainText('START →')
  await expect(page.locator('[data-bind="navRoute"]')).toContainText('→ DELIVERY')
  await expect(page.locator('[data-bind="navDecision"]')).not.toHaveText('—')
  await stepFor(page, 180) // 1.5 s of simulated driving
  expect(await page.evaluate(() => window.__adr.robot.isMoving)).toBe(true)
  await page.waitForTimeout(300) // let the paused render loop draw the new pose
  await page.screenshot({ path: 'test-results/phase4-navigating.png' })

  const result = await fastForward(page, 'ARRIVED')
  expect(result.nav).toBe('ARRIVED')
  await expect(page.locator('[data-bind="navStatus"]')).toContainText('ARRIVED')
  await expect(page.locator('.log')).toContainText('(sensor) → LEFT')
  await expect(page.locator('.log')).toContainText('arrived at DELIVERY')
  expect(errors).toEqual([])
})

test('runs the START → PICKUP → DELIVERY → END mission', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.getByRole('button', { name: 'Start mission' }).click()
  await expect(page.locator('[data-bind="missionStatus"]')).toHaveText('RUNNING')
  await expect(page.locator('[data-bind="missionPlan"]')).toHaveText('START → [PICKUP] → DELIVERY → END')
  const result = await fastForward(page, 'COMPLETE', 240)
  expect(result.mission).toBe('COMPLETE')
  await expect(page.locator('[data-bind="missionStatus"]')).toHaveText('COMPLETE')
  await page.evaluate(() => window.__adr.view.setCameraMode('top'))
  await page.waitForTimeout(400)
  await page.screenshot({ path: 'test-results/phase4-mission-complete.png' })
  expect(errors).toEqual([])
})

test('re-routes around a blocked aisle and shows the recalculation', async ({ page }) => {
  await ready(page)
  await page.evaluate(() => {
    const { robot, field } = window.__adr
    robot.applyConfig({ ...robot.config, navBlockTimeoutMs: 2500 })
    field.add({ id: 'blocker', type: 'box', kind: 'test', x: 0.3, y: -0.45, length: 0.25, width: 0.2, height: 0.3 })
  })
  await page.locator('[data-control="destination"]').selectOption('DELIVERY')
  await page.getByRole('button', { name: 'Navigate' }).click()
  const blocked = await fastForward(page, 'BLOCKED', 60)
  expect(blocked.nav).toBe('BLOCKED')
  const result = await fastForward(page, 'ARRIVED', 120)
  expect(result.nav).toBe('ARRIVED')
  await expect(page.locator('[data-bind="navBlocked"]')).toHaveText('1')
  await expect(page.locator('[data-bind="navLastEvent"]')).toContainText('Recalculated')
})

test('emergency stop halts navigation and aborts the mission', async ({ page }) => {
  await ready(page)
  await page.getByRole('button', { name: 'Start mission' }).click()
  await page.waitForFunction(() => window.__adr.robot.isMoving)
  await page.keyboard.press('Escape')
  await expect(page.locator('[data-bind="navStatus"]')).toHaveText('IDLE')
  await expect(page.locator('[data-bind="missionStatus"]')).toHaveText('ABORTED')
  await page.getByRole('button', { name: 'Navigate' }).click()
  await page.waitForTimeout(300)
  expect(await page.evaluate(() => window.__adr.navigation.controller.status)).toBe('IDLE') // refused while latched
})

test('switches scenes from the dashboard', async ({ page }) => {
  await ready(page)
  await page.locator('[data-control="scene"]').selectOption('line')
  await page.waitForURL(/scene=line/)
  await page.waitForFunction(() => window.__adr && window.__adr.scene.id === 'line')
  await expect(page.locator('[data-control="scene"]')).toHaveValue('line')
})

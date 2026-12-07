import { test, expect } from '@playwright/test'
import { watchErrors, openApp, freeze, advance, runUntil, waitFrames } from './support/sim.js'

async function ready(page) {
  await openApp(page, { path: '/?scene=network', condition: (app) => app.safety.state === 'CLEAR' })
  await freeze(page) // only the test advances the simulation from here on
}

/** Runs the real browser simulation faster than real time until the mission reaches `state`. */
async function fastForward(page, state, seconds = 150) {
  const run = await runUntil(page, (app, wanted) => app.navigation.mission.state === wanted, { maxSeconds: seconds, arg: state })
  return { state: await page.evaluate(() => window.__adr.navigation.mission.state), seconds: run.seconds }
}

const gripperIs = (page, wanted) => runUntil(page, (app, w) => app.robot.gripper.state === w, { maxSeconds: 3, arg: wanted })

const packageState = (page, id = 'PKG-1') => page.evaluate((pid) => window.__adr.packages.registry.get(pid)?.state ?? null, id)

test('shows the package at the pickup station, the drop zones and the Packages panel', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  expect(await page.evaluate(() => Boolean(window.__adr.packageMeshes.groupFor('PKG-1')))).toBe(true)
  expect(await page.evaluate(() => Boolean(window.__adr.packageMeshes.root.getObjectByName('drop-zone-DELIVERY')))).toBe(true)
  await expect(page.locator('[data-control="package"]')).toHaveValue('PKG-1')
  expect(await page.locator('[data-control="packageDestination"] option').allTextContents()).toEqual(['DELIVERY', 'END'])
  await expect(page.locator('[data-bind="pkgState"]')).toHaveText('AVAILABLE')
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('IDLE')
  await expect(page.locator('[data-bind="missionProgress"] li')).toHaveCount(7)
  await expect(page.locator('[data-bind="maxPayload"]')).toHaveText('0.17')
  expect(errors).toEqual([])
})

test('delivers the package: pickup, transport, release on the pad, then END', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.getByRole('button', { name: 'Start delivery' }).click()
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('NAVIGATING_TO_PICKUP')
  await expect(page.locator('[data-bind="missionProgressOverlay"] li.is-current')).toHaveText('PICKUP')

  expect((await fastForward(page, 'NAVIGATING_TO_DELIVERY', 60)).state).toBe('NAVIGATING_TO_DELIVERY')
  await advance(page, 3) // 360 steps
  await expect(page.locator('[data-bind="pkgState"]')).toHaveText('CARRIED')
  await expect(page.locator('[data-bind="carrying"]')).toHaveText('CARRYING PKG-1')
  await expect(page.locator('[data-bind="pkgGripperState"]')).toHaveText('HOLDING')
  await expect(page.locator('[data-bind="payload"]')).toHaveText('0.10')
  await waitFrames(page, 2)
  await page.screenshot({ path: 'test-results/phase5-carrying.png' })

  expect((await fastForward(page, 'COMPLETED', 120)).state).toBe('COMPLETED')
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('COMPLETED')
  await expect(page.locator('[data-bind="pkgState"]')).toHaveText('DELIVERED')
  await expect(page.locator('[data-bind="deliveryConfirm"]')).toHaveText('CONFIRMED')
  await expect(page.locator('[data-bind="missionStatus"]')).toHaveText('COMPLETE')
  await expect(page.locator('.log')).toContainText('Delivery confirmed: PKG-1 released inside the DELIVERY zone')
  await page.evaluate(() => window.__adr.view.setCameraMode('top'))
  await waitFrames(page, 2)
  await page.screenshot({ path: 'test-results/phase5-delivered.png' })
  expect(errors).toEqual([])
})

test('manual jaw tests work when idle and are refused during an emergency stop', async ({ page }) => {
  await ready(page)
  await page.getByRole('button', { name: 'Close jaws' }).click()
  expect((await gripperIs(page, 'CLOSED')).met).toBe(true)
  await expect(page.locator('[data-bind="pkgGripperState"]')).toHaveText('CLOSED')
  await page.getByRole('button', { name: 'Open jaws' }).click()
  expect((await gripperIs(page, 'OPEN')).met).toBe(true)
  await expect(page.locator('[data-bind="pkgGripperState"]')).toHaveText('OPEN')
  await page.keyboard.press('Escape')
  await page.getByRole('button', { name: 'Close jaws' }).click()
  await expect(page.locator('[data-bind="pkgLastEvent"]')).toContainText('EMERGENCY_STOP latched')
  await advance(page, 0.5)
  expect(await page.evaluate(() => window.__adr.robot.gripper.state)).toBe('OPEN')
  await expect(page.locator('[data-bind="pkgGripperState"]')).toHaveText('OPEN')
})

test('an emergency stop while carrying keeps the grip and does not resume after reset', async ({ page }) => {
  await ready(page)
  await page.getByRole('button', { name: 'Start delivery' }).click()
  await fastForward(page, 'NAVIGATING_TO_DELIVERY', 60)
  await advance(page, 2) // 240 steps
  await page.keyboard.press('Escape')
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('ABORTED')
  await expect(page.locator('[data-bind="pkgState"]')).toHaveText('CARRIED')
  await expect(page.locator('[data-bind="pkgGripperState"]')).toHaveText('HOLDING')
  page.once('dialog', (dialog) => dialog.accept())
  await page.getByRole('button', { name: 'Reset E-stop…' }).click()
  await expect(page.locator('[data-bind="estopLatch"]')).toHaveText('released')
  await advance(page, 1.5)
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('ABORTED')
  expect(await page.evaluate(() => window.__adr.robot.isMoving)).toBe(false)
  expect(await packageState(page)).toBe('CARRIED')
})

test('creates a package for the selected destination and resets the mission', async ({ page }) => {
  await ready(page)
  await page.getByRole('button', { name: 'Create package' }).click()
  await expect(page.locator('[data-bind="pkgLastEvent"]')).toContainText('occupied')
  await page.evaluate(() => window.__adr.packages.registry.remove('PKG-1'))
  await page.locator('[data-control="packageDestination"]').selectOption('END')
  await page.getByRole('button', { name: 'Create package' }).click()
  await expect(page.locator('[data-control="package"] option')).toHaveText(['PKG-1'])
  expect(await page.evaluate(() => window.__adr.packages.registry.get('PKG-1').destination)).toBe('END')
  await page.getByRole('button', { name: 'Start delivery' }).click()
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('NAVIGATING_TO_PICKUP')
  await page.getByRole('button', { name: 'Reset mission' }).click()
  await expect(page.locator('[data-bind="deliveryState"]')).toHaveText('IDLE')
  expect(await page.evaluate(() => window.__adr.arbiter.mode)).toBe('MANUAL')
})

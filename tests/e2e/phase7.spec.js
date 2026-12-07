/**
 * Phase 7 in the browser: the simulated Arduino 2 LCD panel follows the robot, the D4 button
 * changes screens, and a cut link shows NO LINK and recovers — every wait in simulated time.
 * This exercises the browser simulation only; it is not a hardware or Tinkercad test.
 */
import { test, expect } from '@playwright/test'
import { watchErrors, openApp, freeze, advance, runUntil } from './support/sim.js'

const row = (page, n) => page.locator(`[data-testid="lcd-row-${n}"]`)

async function ready(page) {
  await openApp(page, { path: '/?scene=network', condition: (app) => app.telemetry.snapshot.link === 'OK' })
  await freeze(page)
  await advance(page, 0.5)
}

test('shows the Arduino 2 LCD with the mission state and LINK OK', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await expect(row(page, 0)).toHaveText('IDLE            ')
  await expect(row(page, 1)).toHaveText('LINK OK         ')
  await expect(page.locator('[data-bind="lcdScreen"]')).toHaveText('1/5 Main')
  await expect(page.locator('[data-bind="lcdLink"]')).toHaveText('OK')

  await page.getByRole('button', { name: 'Start delivery' }).click()
  await advance(page, 0.5)
  await expect(row(page, 0)).toHaveText('TO PICKUP       ')
  const run = await runUntil(page, (app) => app.telemetry.snapshot.state === 'PICKUP_IN_PROGRESS', { maxSeconds: 60 })
  expect(run.met).toBe(true)
  await advance(page, 0.3)
  await expect(row(page, 0)).toHaveText('PICKING UP      ')
  expect(errors).toEqual([])
})

test('D4 cycles the five screens', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  const d4 = page.getByRole('button', { name: 'D4 · next screen' })
  for (const name of ['2/5 Sensors', '3/5 Mission', '4/5 Events', '5/5 Diagnostics', '1/5 Main']) {
    await d4.click()
    await advance(page, 0.4)
    await expect(page.locator('[data-bind="lcdScreen"]')).toHaveText(name)
  }
  await d4.click()
  await advance(page, 0.6)
  await expect(row(page, 0)).toHaveText(/^L +\d+  R +\d+  $/)
  await expect(row(page, 1)).toHaveText(/^DIST /)
  expect(errors).toEqual([])
})

test('a cut link shows NO LINK after the timeout and recovers when restored', async ({ page }) => {
  const errors = watchErrors(page)
  await ready(page)
  await page.getByRole('button', { name: 'Cut link' }).click()
  const lost = await runUntil(page, (app) => app.telemetry.snapshot.lcd[1].startsWith('NO LINK'), { maxSeconds: 3 })
  expect(lost.met).toBe(true)
  expect(lost.seconds).toBeGreaterThan(1.0)
  expect(lost.seconds).toBeLessThan(1.75)
  await advance(page, 0.1)
  await expect(row(page, 0)).toHaveText('STATE ?         ')
  await expect(page.locator('[data-bind="lcdLink"]')).toHaveText('NO LINK')
  await expect(page.locator('[data-bind="lcdLosses"]')).toHaveText('1')

  await page.getByRole('button', { name: 'Restore link' }).click()
  const back = await runUntil(page, (app) => app.telemetry.snapshot.lcd[0] === 'IDLE            ', { maxSeconds: 3 })
  expect(back.met).toBe(true)
  await advance(page, 0.1)
  await expect(row(page, 1)).toHaveText('LINK OK         ')
  await expect(page.locator('[data-bind="lcdLink"]')).toHaveText('OK')
  expect(errors).toEqual([])
})

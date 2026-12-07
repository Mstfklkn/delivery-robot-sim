/**
 * Simulation-time helpers for the browser E2E tests.
 *
 * The app runs a fixed-step simulation fed by requestAnimationFrame, and each frame may
 * catch up at most SIMULATION.maxFrameTime (0.25 s). On a machine with a slow software
 * renderer (headless CI with SwiftShader) a frame can take seconds, so simulated time
 * runs far slower than the wall clock. A test that holds a key for "1200 ms" or waits
 * "15 s" for a stop then measures the renderer, not the robot.
 *
 * These helpers make every behavioural wait a wait in SIMULATED time: they pause the real
 * loop and run an exact number of fixed steps of the real in-page simulation (same hooks,
 * sensors, controllers and state machines as normal use). The render loop keeps drawing and
 * the dashboard keeps refreshing while paused, so UI assertions still see the live page.
 */

/** Collects console errors and uncaught exceptions for the whole page lifetime. */
export function watchErrors(page) {
  const errors = []
  page.on('console', (msg) => { if (msg.type() === 'error') errors.push(msg.text()) })
  page.on('pageerror', (err) => errors.push(err.message))
  return errors
}

/**
 * Opens the app and waits until `condition(app)` holds on the live (unpaused) page.
 * @param {import('@playwright/test').Page} page
 * @param {{path?: string, condition?: (app: any) => boolean}} [options]
 */
export async function openApp(page, { path = '/', condition = (app) => app.sim.stepCount > 10 } = {}) {
  await page.goto(path)
  await page.waitForFunction(`window.__adr && (${condition.toString()})(window.__adr)`)
}

/** Pauses the real-time loop so only the test advances the simulation. Returns the step count. */
export const freeze = (page) => page.evaluate(() => {
  window.__adr.sim.pause()
  return window.__adr.sim.stepCount
})

/** Hands the simulation back to the real-time loop. */
export const unfreeze = (page) => page.evaluate(() => window.__adr.sim.resume())

/**
 * Advances exactly `seconds` of simulated time (rounded to whole fixed steps). The loop is
 * paused first and stays paused afterwards.
 * @returns {Promise<{steps: number, simTime: number}>}
 */
export const advance = (page, seconds) => page.evaluate((s) => {
  const { sim } = window.__adr
  if (!(s >= 0)) throw new Error(`advance: seconds must be >= 0 (got ${s})`)
  sim.pause()
  const steps = Math.round(s / sim.fixedDt)
  for (let i = 0; i < steps; i++) sim.step()
  return { steps, simTime: sim.simTime }
}, seconds)

/**
 * Steps the paused simulation until `predicate(app, arg)` is true or `maxSeconds` of
 * simulated time have passed. The predicate is checked before the first step.
 * @param {import('@playwright/test').Page} page
 * @param {(app: any, arg: any) => boolean} predicate - serialised into the page; must be self-contained
 * @param {{maxSeconds: number, arg?: any}} options
 * @returns {Promise<{met: boolean, seconds: number}>} seconds = simulated time spent
 */
export const runUntil = (page, predicate, { maxSeconds, arg = null }) => page.evaluate(({ src, maxSeconds: max, arg: a }) => {
  const app = window.__adr
  const { sim } = app
  const test = (0, eval)(`(${src})`)
  sim.pause()
  const limit = Math.round(max / sim.fixedDt)
  let steps = 0
  let met = Boolean(test(app, a))
  while (!met && steps < limit) {
    sim.step()
    steps += 1
    met = Boolean(test(app, a))
  }
  return { met, seconds: steps * sim.fixedDt }
}, { src: predicate.toString(), maxSeconds, arg })

/**
 * Holds `key` for exactly `seconds` of simulated time. `whileHeld` (optional) runs after the
 * hold and before the release, for reading state while the key is still down.
 */
export async function holdKey(page, key, seconds, whileHeld = null) {
  await page.keyboard.down(key)
  try {
    await advance(page, seconds)
    return whileHeld ? await whileHeld() : undefined
  } finally {
    await page.keyboard.up(key)
  }
}

/** Waits for `count` rendered animation frames: proves the render loop is alive. */
export const waitFrames = (page, count) => page.evaluate((n) => new Promise((resolve) => {
  let left = n
  const tick = () => { left -= 1; if (left <= 0) resolve(); else requestAnimationFrame(tick) }
  requestAnimationFrame(tick)
}), count)

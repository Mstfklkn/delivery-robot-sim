/**
 * Phase 7 integration: the simulated robot → simulated Arduino 1 telemetry → 9600-baud wire →
 * simulated Arduino 2 LCD, in the real simulation pipeline (createWorld), in simulation time.
 */
import { describe, it, expect } from 'vitest'
import { createWorld } from '../../src/simulation/World.js'
import { SCENES } from '../../src/environment/routes.js'
import { STATE_LABELS, STATE } from '../../src/telemetry/protocol.js'

const STEPS_PER_S = 120
const network = SCENES.network
const line = SCENES.line

function world(scene = network, options = {}) {
  return createWorld({ route: scene.route, obstacles: scene.obstacles, mission: scene.mission, packages: scene.packages, ...options })
}
function run(w, seconds, onStep = () => false) {
  for (let i = 0; i < Math.round(seconds * STEPS_PER_S); i += 1) {
    w.sim.step()
    if (onStep(w.telemetry.snapshot)) return true
  }
  return false
}
const lcd = (w) => w.telemetry.snapshot.lcd
/** Simulated time (s) until the LCD satisfies `predicate`, or null. */
function timeUntil(w, predicate, maxSeconds) {
  const t0 = w.sim.simTime
  return run(w, maxSeconds, (t) => predicate(t)) ? w.sim.simTime - t0 : null
}
function pressD4(w, times = 1) {
  for (let i = 0; i < times; i += 1) w.telemetry.pressButton()
  run(w, 0.2 * times + 0.3)
}

describe('boot: Arduino 2 learns the link and the state from Arduino 1', () => {
  const w = world()
  it('shows WAIT LINK before the first frame and IDLE / LINK OK right after boot', () => {
    w.sim.step()
    expect(lcd(w)).toEqual(['STATE ?         ', 'WAIT LINK       '])
    run(w, 0.5)
    expect(lcd(w)).toEqual(['IDLE            ', 'LINK OK         '])
    // E:BOOT, then E:CLEAR once the HC-SR04 confirms the path (ObstacleSafety: INITIALIZING → CLEAR)
    expect(w.telemetry.snapshot).toMatchObject({ link: 'OK', state: 'IDLE', lastEvent: 'CLEAR', errors: 0, overflows: 0 })
  })
})

describe('a complete delivery mission on the LCD', () => {
  const w = world()
  run(w, 0.5)
  w.navigation.startMission()
  const shown = []
  const events = new Set()
  const mismatches = []
  let stableSince = 0
  let lastState = null
  run(w, 200, (t) => {
    if (shown.at(-1) !== t.lcd[0]) shown.push(t.lcd[0])
    if (t.lastEvent) events.add(t.lastEvent)
    const state = w.navigation.mission.state
    if (state !== lastState) {
      lastState = state
      stableSince = w.sim.simTime
    }
    // Synchronised: once the mission state has held 0.3 s, Arduino 2 knows it (frames + 200 ms LCD refresh)
    if (w.sim.simTime - stableSince > 0.3 && t.state !== state) mismatches.push(`${w.sim.simTime.toFixed(2)} ${state} ≠ ${t.state}`)
    return ['COMPLETED', 'FAILED', 'ABORTED'].includes(state) && w.sim.simTime - stableSince > 0.5
  })

  it('completes the mission', () => {
    expect(w.navigation.mission.state).toBe('COMPLETED')
  })

  it('shows every mission state label in order on the main screen', () => {
    const labels = ['NAVIGATING_TO_PICKUP', 'PICKUP_IN_PROGRESS', 'PACKAGE_SECURED', 'NAVIGATING_TO_DELIVERY',
      'DELIVERY_IN_PROGRESS', 'DELIVERY_CONFIRMED', 'NAVIGATING_TO_END', 'COMPLETED'].map((s) => STATE_LABELS[STATE[s]].padEnd(16, ' '))
    expect(shown.filter((row) => labels.includes(row))).toEqual(labels)
  })

  it('keeps the LCD state synchronised with the simulated mission', () => {
    expect(mismatches).toEqual([])
  })

  it('receives the firmware events of the mission', () => {
    for (const e of ['START', 'JUNCTION', 'MARKER', 'GRIP_UNVERIFIED', 'RELEASE_UNVERIFIED']) expect(events).toContain(e)
  })

  it('loses no frame on a clean link (no rejected line, no overflow, nothing dropped by Arduino 1)', () => {
    const t = w.telemetry.snapshot
    expect(t).toMatchObject({ errors: 0, overflows: 0, linkLosses: 0, lastError: 'OK' })
    expect(t.arduino1.droppedPeriodic).toBe(0)
    expect(t.wire).toMatchObject({ lost: 0, corrupted: 0, dropped: 0 })
    // Average traffic ≈ 70–90 B/s of the 960 B/s link
    const bytesPerS = t.wire.sent / w.sim.simTime
    expect(bytesPerS).toBeGreaterThan(40)
    expect(bytesPerS).toBeLessThan(150)
  })
})

describe('communication loss and automatic recovery (reproducible)', () => {
  const w = world(line)
  run(w, 1)

  it('shows NO LINK about 1.5 s after the wire is cut, with the time since the last frame', () => {
    w.telemetry.setConnected(false)
    const after = timeUntil(w, (t) => t.lcd[1].startsWith('NO LINK'), 3)
    expect(after).toBeGreaterThan(1.0) // the last H / D: may have arrived up to 0.5 s before the cut
    expect(after).toBeLessThan(1.5 + 0.25) // 1.5 s timeout + one 200 ms refresh
    expect(lcd(w)[0]).toBe('STATE ?         ') // never the old state as current
    run(w, 3)
    expect(lcd(w)[1]).toMatch(/^NO LINK [3-5]\.\ds {4}$/)
    expect(w.telemetry.snapshot.linkLosses).toBe(1)
  })

  it('stops showing sensor values as live (Sensors screen)', () => {
    pressD4(w)
    expect(w.telemetry.snapshot.screenName).toBe('Sensors')
    expect(lcd(w)[0]).toBe('L ----  R ----  ')
    expect(lcd(w)[1]).toMatch(/^NO LINK /)
  })

  it('recovers by itself when the wire is restored: link at once, state within the 2 s repeat', () => {
    pressD4(w, 4) // back to Main
    w.telemetry.setConnected(true)
    const linkBack = timeUntil(w, (t) => t.lcd[1] === 'LINK OK         ', 2)
    expect(linkBack).not.toBeNull()
    expect(linkBack).toBeLessThan(0.8) // next H / D: (≤ 0.5 s) + refresh
    const stateBack = timeUntil(w, (t) => t.lcd[0] === 'IDLE            ', 3)
    expect(stateBack).not.toBeNull()
    expect(linkBack + stateBack).toBeLessThan(2.5) // the S: repeat every 2 s
  })

  it('reproduces exactly: the same cut and restore gives the same LCD transcript', () => {
    const transcript = () => {
      const v = world(line)
      const rows = []
      const sample = () => rows.push(v.telemetry.snapshot.lcd.join('|'))
      for (let i = 0; i < 60; i += 1) {
        if (i === 10) v.telemetry.setConnected(false)
        if (i === 35) v.telemetry.setConnected(true)
        if (i === 40) v.telemetry.setNoise(true)
        run(v, 0.1)
        sample()
      }
      return rows
    }
    expect(transcript()).toEqual(transcript())
  })
})

describe('noise, overflow and resynchronisation', () => {
  it('rejects corrupted lines, never shows an out-of-range value, and recovers when the noise stops', () => {
    const w = world(line)
    run(w, 1)
    pressD4(w) // Sensors screen
    w.telemetry.setNoise(true)
    const rows = []
    run(w, 20, (t) => {
      rows.push(t.lcd)
      return false
    })
    const t = w.telemetry.snapshot
    expect(t.wire.corrupted).toBeGreaterThan(20)
    expect(t.errors).toBeGreaterThan(5)
    for (const [r0, r1] of rows) {
      const ldr = /^L {1,3}(\d{1,4}) {2}R {1,3}(\d{1,4}) {2}$/.exec(r0)
      if (ldr) for (const v of [ldr[1], ldr[2]]) expect(Number(v)).toBeLessThanOrEqual(1023)
      const dist = /^DIST +(\d+)cm/.exec(r1)
      if (dist) expect(Number(dist[1])).toBeLessThanOrEqual(500)
    }
    w.telemetry.setNoise(false)
    pressD4(w, 4)
    const back = timeUntil(w, (s) => s.lcd[0] === 'IDLE            ' && s.lcd[1] === 'LINK OK         ', 3)
    expect(back).not.toBeNull()
  })

  it('reports a receive-buffer overflow when Arduino 2 stalls, then resynchronises', () => {
    const w = world(line)
    run(w, 1)
    w.telemetry.stallArduino2(2000)
    run(w, 2.2)
    const t = w.telemetry.snapshot
    expect(t.overflows).toBeGreaterThanOrEqual(1)
    expect(t.wire.dropped).toBeGreaterThan(0)
    const back = timeUntil(w, (s) => s.lcd[0] === 'IDLE            ', 3)
    expect(back).not.toBeNull()
    expect(w.telemetry.snapshot.link).toBe('OK')
  })
})

describe('D4 button and the five screens', () => {
  const w = world(line)
  run(w, 1)
  it('cycles Main → Sensors → Mission → Events → Diagnostics → Main', () => {
    const seen = [w.telemetry.snapshot.screenName]
    for (let i = 0; i < 5; i += 1) {
      pressD4(w)
      seen.push(w.telemetry.snapshot.screenName)
    }
    expect(seen).toEqual(['Main', 'Sensors', 'Mission', 'Events', 'Diagnostics', 'Main'])
  })

  it('counts several quick clicks (queued presses respect the 30 ms debounce)', () => {
    pressD4(w, 3)
    expect(w.telemetry.snapshot.screenName).toBe('Events')
    pressD4(w, 2)
  })

  it('shows the simulated sensors on the Sensors screen', () => {
    pressD4(w)
    run(w, 0.6)
    const reading = w.line.latest
    const [r0, r1] = lcd(w)
    expect(r0).toBe(`L ${String(reading.left.raw).padStart(4)}  R ${String(reading.right.raw).padStart(4)}  `)
    expect(r1).toMatch(/^DIST (NO ECHO|FAULT| *\d+cm)/)
  })

  it('shows the mission screen with no mission', () => {
    pressD4(w)
    expect(lcd(w)).toEqual(['MSN IDLE        ', 'NO MISSION      '])
    pressD4(w, 3)
  })
})

describe('safety events reach the Events screen', () => {
  const w = world(line)
  run(w, 1)
  pressD4(w, 3) // Events

  it('E-stop → !EVENT E-STOP', () => {
    w.safety.emergencyStop('test')
    run(w, 0.4)
    expect(lcd(w)[0]).toMatch(/^!EVENT +\d\.\ds$/)
    expect(lcd(w)[1]).toBe('E-STOP          ')
  })

  it('ultrasonic fault → SENSOR FAULT, and the D: distance becomes FAULT', () => {
    w.safety.setSensorFault(true)
    run(w, 0.6)
    expect(lcd(w)[1]).toBe('SENSOR FAULT    ')
    pressD4(w, 2) // Main, then Sensors
    pressD4(w)
    run(w, 0.4)
    expect(lcd(w)[1]).toBe('DIST FAULT      ')
  })
})

describe('review fixes: firmware-consistent reporting', () => {
  it('an E-stop during a delivery shows E-STOP (not OPERATOR STOP) and ABORTED, like onEstop()', () => {
    const w = world()
    run(w, 0.5)
    w.navigation.startMission()
    run(w, 3)
    const sent = []
    w.safety.emergencyStop('test')
    run(w, 0.5, (t) => {
      sent.push(...t.arduino1.lastEvents)
      return false
    })
    expect(w.navigation.mission.state).toBe('ABORTED')
    expect(sent).toContain('ESTOP')
    expect(sent).not.toContain('OPERATOR_STOP')
    expect(w.telemetry.snapshot.state).toBe('ABORTED')
    expect(w.telemetry.snapshot.lastEvent).toBe('ESTOP')
  })

  it('a D4 press in progress when Arduino 2 stalls still counts after the stall', () => {
    const w = world(line)
    run(w, 1)
    w.telemetry.pressButton()
    run(w, 0.02) // the press has started (held 80 ms)
    w.telemetry.stallArduino2(500)
    run(w, 1)
    expect(w.telemetry.snapshot.screenName).toBe('Sensors')
  })

  it('driving outside a mission (navigation only) reports no line or route events, state IDLE', () => {
    const w = world()
    run(w, 0.5)
    const sent = []
    w.navigation.navigateTo('delivery')
    run(w, 15, (t) => {
      sent.push(...t.arduino1.lastEvents)
      return false
    })
    expect(w.telemetry.snapshot.state).toBe('IDLE')
    expect(sent.filter((e) => ['LINE_LOST', 'LINE_FOUND', 'LINE_FAILED', 'JUNCTION', 'MARKER'].includes(e))).toEqual([])
  })
})

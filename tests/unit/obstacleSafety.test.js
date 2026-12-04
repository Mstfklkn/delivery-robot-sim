import { describe, it, expect } from 'vitest'
import { ObstacleSafetyController, OBSTACLE_STATE as O } from '../../src/safety/ObstacleSafetyController.js'
import { ULTRASONIC_STATUS as U } from '../../src/sensors/Ultrasonic.js'
import { DEFAULT_CONFIG, mergeConfig } from '../../src/utils/Constants.js'

// Unit level: synthetic readings drive the state machine. Physical sensing is covered by
// the ultrasonic and integration tests.
const cfg = DEFAULT_CONFIG // stop 15, clear 20, 3 clear samples, 2 fault samples
const valid = (cm) => ({ status: U.VALID, distanceCm: cm })
const noEcho = { status: U.NO_ECHO, distanceCm: null }
const fault = { status: U.FAULT, distanceCm: null }
const tooClose = { status: U.INVALID, distanceCm: 1, reason: 'BELOW_MIN_RANGE' }
const garbage = { status: U.INVALID, distanceCm: null, reason: 'GARBAGE' }

function feed(c, reading, n = 1) {
  for (let i = 0; i < n; i++) c.update(reading, cfg)
  return c.state
}
function clearController() {
  const c = new ObstacleSafetyController()
  feed(c, noEcho, cfg.obstacleClearSamples)
  return c
}

describe('ObstacleSafetyController', () => {
  it('starts INITIALIZING (blocking) and needs valid clear readings to become CLEAR', () => {
    const c = new ObstacleSafetyController()
    expect(c.state).toBe(O.INITIALIZING)
    expect(c.blocking).toBe(true)
    expect(feed(c, valid(80), cfg.obstacleClearSamples - 1)).toBe(O.INITIALIZING)
    expect(feed(c, valid(80))).toBe(O.CLEAR)
    expect(c.blocking).toBe(false)
  })

  it('stops at exactly 15 cm (at or below the stop distance)', () => {
    expect(feed(clearController(), valid(15.1))).toBe(O.CLEAR)
    expect(feed(clearController(), valid(15))).toBe(O.OBSTACLE_STOP)
    expect(feed(clearController(), valid(4))).toBe(O.OBSTACLE_STOP)
  })

  it('does not resume at 17 cm after stopping (hysteresis band keeps the state)', () => {
    const c = clearController()
    feed(c, valid(12))
    expect(feed(c, valid(17), 20)).toBe(O.OBSTACLE_STOP)
    expect(feed(c, valid(19.9), 20)).toBe(O.OBSTACLE_STOP)
  })

  it('keeps CLEAR inside the band when approaching from far away', () => {
    expect(feed(clearController(), valid(17), 5)).toBe(O.CLEAR)
  })

  it('becomes eligible to resume at 20 cm after the required number of valid readings', () => {
    const c = clearController()
    feed(c, valid(10))
    expect(feed(c, valid(20), cfg.obstacleClearSamples - 1)).toBe(O.OBSTACLE_STOP)
    expect(feed(c, valid(20))).toBe(O.CLEAR)
  })

  it('treats NO_ECHO (nothing in range) as a valid clear reading', () => {
    const c = clearController()
    feed(c, valid(10))
    expect(feed(c, noEcho, cfg.obstacleClearSamples)).toBe(O.CLEAR)
  })

  it('restarts the clear count when a reading falls back into the band', () => {
    const c = clearController()
    feed(c, valid(10))
    feed(c, valid(25), cfg.obstacleClearSamples - 1)
    feed(c, valid(18))
    expect(feed(c, valid(25), cfg.obstacleClearSamples - 1)).toBe(O.OBSTACLE_STOP)
    expect(feed(c, valid(25))).toBe(O.CLEAR)
  })

  it('never clears an active stop on invalid or failed readings', () => {
    for (const bad of [fault, garbage, tooClose]) {
      const c = clearController()
      feed(c, valid(10))
      feed(c, bad, 50)
      expect(c.blocking, bad.status).toBe(true)
      // and the bad readings did not count toward clearing
      expect(feed(c, valid(30), cfg.obstacleClearSamples - 1)).not.toBe(O.CLEAR)
    }
  })

  it('raises SENSOR_FAULT after consecutive invalid/failed readings while clear', () => {
    const c = clearController()
    expect(feed(c, fault, cfg.sensorFaultSamples - 1)).toBe(O.CLEAR)
    expect(feed(c, fault)).toBe(O.SENSOR_FAULT)
    expect(c.blocking).toBe(true)
    // Recovery needs valid readings, and a close one means an obstacle
    expect(feed(c, valid(10))).toBe(O.OBSTACLE_STOP)
  })

  it('treats an echo inside the blind zone as an obstacle immediately', () => {
    expect(feed(clearController(), tooClose)).toBe(O.OBSTACLE_STOP)
  })

  it('leaves SENSOR_FAULT for OBSTACLE_STOP when a valid reading is inside the hysteresis band', () => {
    const c = clearController()
    feed(c, fault, cfg.sensorFaultSamples)
    expect(feed(c, valid(18))).toBe(O.OBSTACLE_STOP)
  })

  it('reports transitions and blocks only non-zero commands', () => {
    const c = clearController()
    const t = c.update(valid(10), cfg)
    expect(t).toEqual({ from: O.CLEAR, to: O.OBSTACLE_STOP })
    expect(c.update(valid(10), cfg)).toBeNull()
    expect(c.evaluate('MANUAL', { left: 100, right: 100 })).toEqual({ reason: O.OBSTACLE_STOP })
    expect(c.evaluate('MANUAL', { left: -100, right: -100 })).toEqual({ reason: O.OBSTACLE_STOP })
    expect(c.evaluate('MANUAL', { left: 0, right: 0 })).toBeNull()
  })

  it('uses the configured thresholds', () => {
    const c = new ObstacleSafetyController()
    const wide = mergeConfig(cfg, { obstacleThresholdCm: 30, obstacleClearCm: 40 })
    for (let i = 0; i < 3; i++) c.update(noEcho, wide)
    c.update(valid(29), wide)
    expect(c.state).toBe(O.OBSTACLE_STOP)
    for (let i = 0; i < 3; i++) c.update(valid(35), wide)
    expect(c.state).toBe(O.OBSTACLE_STOP)
  })
})

describe('ObstacleSafetyController malformed input', () => {
  it('treats unknown statuses and non-finite distances as faults', () => {
    for (const bad of [{ status: 'WEIRD' }, { status: U.VALID, distanceCm: NaN }, {}, null]) {
      const c = clearController()
      feed(c, bad, cfg.sensorFaultSamples)
      expect(c.state).toBe(O.SENSOR_FAULT)
    }
  })
})

describe('intermittent faults (review)', () => {
  it('raises SENSOR_FAULT when faults alternate with valid readings, and never releases', () => {
    for (const [bad, good] of [[fault, noEcho], [garbage, valid(17)]]) {
      const c = clearController()
      const states = new Set()
      for (let i = 0; i < 20; i++) {
        c.update(bad, cfg)
        if (i >= 2) states.add(c.state) // detection needs a few readings
        c.update(good, cfg)
        if (i >= 2) states.add(c.state)
      }
      expect(states.has(O.SENSOR_FAULT), bad.status).toBe(true)
      expect(states.has(O.CLEAR), bad.status).toBe(false) // blocking the whole time after detection
      expect(c.blocking).toBe(true)
    }
  })

  it('caps the fault score so a long fault does not linger after recovery', () => {
    const c = clearController()
    feed(c, fault, 50)
    feed(c, noEcho, cfg.obstacleClearSamples + 4)
    expect(c.state).toBe(O.CLEAR)
    feed(c, fault) // one later glitch
    expect(c.state).toBe(O.CLEAR)
  })

  it('forgives an isolated glitch in a long run of good readings', () => {
    const c = clearController()
    feed(c, fault)
    feed(c, noEcho, 10)
    feed(c, fault)
    expect(c.state).toBe(O.CLEAR)
  })

  it('stays blocked while faults keep interrupting the clear confirmations', () => {
    const c = clearController()
    feed(c, fault, cfg.sensorFaultSamples)
    for (let i = 0; i < 20; i++) {
      feed(c, noEcho, cfg.obstacleClearSamples - 1)
      feed(c, fault)
    }
    expect(c.blocking).toBe(true)
  })
})

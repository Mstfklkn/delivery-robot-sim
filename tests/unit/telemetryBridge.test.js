/**
 * The simulated Arduino 1 telemetry source: firmware call order and the event mapping, with
 * stand-in simulator objects so every transition can be set directly.
 */
import { describe, it, expect } from 'vitest'
import { TelemetryBridge, distanceCode, medianMm } from '../../src/telemetry/TelemetryBridge.js'
import { Arduino1Telemetry } from '../../src/telemetry/Arduino1Telemetry.js'

function fakeSim() {
  const history = []
  return {
    safety: { estop: { latched: false }, obstacle: { state: 'CLEAR' }, latest: { status: 'VALID', distanceCm: 42.7 } },
    line: { follower: { status: 'DISABLED' }, markerEvents: 0, latest: { left: { raw: 812 }, right: { raw: 95 } } },
    navigation: { controller: { plan: null, stepIndex: 0 }, mission: { state: 'IDLE', history } },
    transition(to) {
      const entry = Object.freeze({ from: this.navigation.mission.state, to })
      this.navigation.mission = { ...this.navigation.mission, state: to, history: [...this.navigation.mission.history, entry] }
    },
  }
}

function rig(options = {}) {
  const sim = fakeSim()
  const telemetry = new Arduino1Telemetry()
  const bridge = new TelemetryBridge({ telemetry, sources: sim, ...options })
  const drain = () => String.fromCharCode(...telemetry.pump(1000))
  return { sim, telemetry, bridge, drain }
}

describe('TelemetryBridge: the simulated RobotController::begin / report', () => {
  it('boots like the firmware: E:BOOT then S:<state>; E:ESTOP_UNAVAILABLE only without an E-stop', () => {
    const a = rig()
    a.bridge.begin(0)
    expect(a.drain()).toBe('E:BOOT\nS:IDLE\n')
    const b = rig({ estopInstalled: false })
    b.bridge.begin(0)
    expect(b.drain()).toBe('E:BOOT\nS:IDLE\nE:ESTOP_UNAVAILABLE\n')
  })

  it('sends D: every 250 ms and H every 500 ms with the raw LDRs and the distance', () => {
    const { bridge, drain } = rig()
    bridge.begin(0)
    drain()
    // Measured from the last frame like Telemetry::schedule: at 20 ms steps D: goes at 260, 520 ms
    for (let ms = 20; ms <= 520; ms += 20) bridge.report(ms)
    expect(drain()).toBe('D:812,95,42\nH\nD:812,95,42\n')
  })

  it('reports events before the state change, and the state once per change', () => {
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    drain()
    sim.transition('NAVIGATING_TO_PICKUP')
    expect(bridge.report(20)).toEqual([2]) // EVENT.START
    expect(drain()).toBe('E:START\nS:NAVIGATING_TO_PICKUP\n')
    bridge.report(40)
    expect(drain()).toBe('')
  })

  it('maps the mission transitions to the firmware package events', () => {
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    drain()
    const steps = [
      ['NAVIGATING_TO_PICKUP', 'E:START\nS:NAVIGATING_TO_PICKUP\n'],
      ['PICKUP_IN_PROGRESS', 'S:PICKUP_IN_PROGRESS\n'],
      ['PACKAGE_SECURED', 'E:GRIP_UNVERIFIED\nS:PACKAGE_SECURED\n'],
      ['NAVIGATING_TO_DELIVERY', 'S:NAVIGATING_TO_DELIVERY\n'],
      ['DELIVERY_IN_PROGRESS', 'S:DELIVERY_IN_PROGRESS\n'],
      ['DELIVERY_CONFIRMED', 'E:RELEASE_UNVERIFIED\nS:DELIVERY_CONFIRMED\n'],
      ['NAVIGATING_TO_END', 'S:NAVIGATING_TO_END\n'],
      ['COMPLETED', 'S:COMPLETED\n'],
    ]
    steps.forEach(([to, expected], i) => {
      sim.transition(to)
      bridge.report(20 * (i + 1))
      expect(drain()).toBe(expected)
    })
  })

  it('reports failures and aborts; with a grip sensor the grip is verified', () => {
    const failing = rig({ gripSensorInstalled: true })
    failing.bridge.begin(0)
    failing.drain()
    failing.sim.transition('NAVIGATING_TO_PICKUP')
    failing.sim.transition('PICKUP_IN_PROGRESS')
    failing.sim.transition('FAILED')
    failing.bridge.report(20)
    // Several transitions in one control step: every event, but only the final state (takeChanged)
    expect(failing.drain()).toBe('E:START\nE:PICKUP_FAILED\nS:FAILED\n')

    const verified = rig({ gripSensorInstalled: true })
    verified.bridge.begin(0)
    verified.drain()
    for (const to of ['NAVIGATING_TO_PICKUP', 'PICKUP_IN_PROGRESS', 'PACKAGE_SECURED']) verified.sim.transition(to)
    verified.bridge.report(20)
    expect(verified.drain()).toContain('E:GRIP_VERIFIED\n')

    const release = rig()
    release.bridge.begin(0)
    release.drain()
    for (const to of ['NAVIGATING_TO_DELIVERY', 'DELIVERY_IN_PROGRESS', 'FAILED']) release.sim.transition(to)
    release.bridge.report(20)
    expect(release.drain()).toBe('E:START\nE:RELEASE_FAILED\nS:FAILED\n')

    const aborted = rig()
    aborted.bridge.begin(0)
    aborted.drain()
    aborted.sim.transition('NAVIGATING_TO_PICKUP')
    aborted.bridge.report(20)
    aborted.drain()
    aborted.sim.transition('ABORTED')
    aborted.bridge.report(40)
    expect(aborted.drain()).toBe('E:OPERATOR_STOP\nS:ABORTED\n')
  })

  it('an E-stop during a mission sends E:ESTOP and S:ABORTED only, like onEstop()', () => {
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    drain()
    sim.transition('NAVIGATING_TO_PICKUP')
    bridge.report(20)
    drain()
    sim.safety.estop.latched = true
    sim.transition('ABORTED')
    bridge.report(40)
    expect(drain()).toBe('E:ESTOP\nS:ABORTED\n')
  })

  it('orders one step\'s events like RobotController::tick: safety, operator, line, package', () => {
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    drain()
    sim.safety.obstacle.state = 'OBSTACLE_STOP'
    sim.line.markerEvents = 1
    sim.transition('NAVIGATING_TO_PICKUP')
    bridge.report(20)
    expect(drain()).toBe('E:OBSTACLE\nE:START\nE:MARKER\nS:NAVIGATING_TO_PICKUP\n')
  })

  it('sends no line or route events while no mission is active (the firmware cannot drive then)', () => {
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    drain()
    sim.line.follower.status = 'FOLLOWING'
    bridge.report(20)
    sim.line.follower.status = 'SEARCHING'
    sim.line.markerEvents = 1
    bridge.report(40)
    sim.safety.obstacle.state = 'OBSTACLE_STOP'
    bridge.report(60)
    expect(drain()).toBe('E:OBSTACLE\n') // safety events still go out
  })

  it('maps the safety layers and the line follower like the firmware modules', () => {
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    sim.transition('NAVIGATING_TO_PICKUP') // line and route events need an active mission
    bridge.report(10)
    drain()
    const step = (ms, change) => {
      change()
      bridge.report(ms)
      return drain().split('\n').filter((l) => l.startsWith('E:')).join(' ')
    }
    expect(step(20, () => { sim.safety.obstacle.state = 'OBSTACLE_STOP' })).toBe('E:OBSTACLE')
    expect(step(40, () => { sim.safety.obstacle.state = 'CLEAR' })).toBe('E:CLEAR')
    expect(step(60, () => { sim.safety.obstacle.state = 'SENSOR_FAULT' })).toBe('E:SENSOR_FAULT')
    expect(step(80, () => { sim.safety.obstacle.state = 'CLEAR' })).toBe('E:SENSOR_OK')
    expect(step(100, () => { sim.safety.estop.latched = true })).toBe('E:ESTOP')
    expect(step(120, () => { sim.safety.estop.latched = false })).toBe('E:ESTOP_RESET')
    expect(step(140, () => { sim.line.follower.status = 'FOLLOWING' })).toBe('')
    expect(step(160, () => { sim.line.follower.status = 'SEARCHING' })).toBe('E:LINE_LOST')
    expect(step(180, () => { sim.line.follower.status = 'FOLLOWING' })).toBe('E:LINE_FOUND')
    expect(step(200, () => { sim.line.follower.status = 'FAILED' })).toBe('E:LINE_FAILED')
    expect(step(220, () => { sim.line.markerEvents = 1 })).toBe('E:MARKER')
    const plan = {}
    expect(step(240, () => { sim.navigation.controller = { plan, stepIndex: 0 } })).toBe('') // a new route
    expect(step(260, () => { sim.navigation.controller = { plan, stepIndex: 1 } })).toBe('E:JUNCTION')
    expect(step(280, () => { sim.navigation.controller = { plan: {}, stepIndex: 0 } })).toBe('')
  })

  it('encodes the distance like RobotController::distanceCm()', () => {
    const safety = (state, latest) => ({ obstacle: { state }, latest })
    expect(distanceCode(safety('CLEAR', { status: 'VALID', distanceCm: 34.9 }))).toBe(34)
    expect(distanceCode(safety('CLEAR', { status: 'NO_ECHO', distanceCm: null }))).toBe(-1)
    expect(distanceCode(safety('CLEAR', { status: 'INVALID', distanceCm: 1.2 }))).toBe(-2)
    expect(distanceCode(safety('SENSOR_FAULT', { status: 'VALID', distanceCm: 50 }))).toBe(-2)
    expect(distanceCode(safety('INITIALIZING', null))).toBe(-2)
    expect(distanceCode(null)).toBe(-2)
    expect(distanceCode(safety('CLEAR', { status: 'VALID', distanceCm: 34.9 }), 512)).toBe(51) // filtered value wins
  })

  it('reports the median of the last three valid distances, like ObstacleSafety::filteredMm()', () => {
    expect(medianMm([])).toBe(0)
    expect(medianMm([400])).toBe(400)
    expect(medianMm([400, 300])).toBe(300)
    expect(medianMm([400, 120, 300])).toBe(300)
    const { sim, bridge, drain } = rig()
    bridge.begin(0)
    drain()
    const readings = [40.2, 12.0, 39.9, 41.5] // a single short echo is filtered out
    readings.forEach((cm, i) => {
      sim.safety.latest = { status: 'VALID', distanceCm: cm }
      bridge.report(60 * (i + 1))
    })
    bridge.report(300)
    expect(drain()).toContain('D:812,95,39\n') // median of 12.0, 39.9, 41.5 → 39 cm
  })

  it('clamps the LDR readings to 0..1023 and sends 0 before the first sample', () => {
    const { sim, bridge, drain } = rig()
    sim.line.latest = null
    bridge.begin(0)
    drain()
    bridge.report(260)
    expect(drain()).toContain('D:0,0,42\n')
    sim.line.latest = { left: { raw: 2000.4 }, right: { raw: -3 } }
    bridge.report(520)
    expect(drain()).toContain('D:1023,0,42\n')
  })
})

import { describe, it, expect } from 'vitest'
import { IntersectionDetector, JUNCTION_TIMING } from '../../src/navigation/IntersectionDetector.js'
import { Odometry } from '../../src/navigation/Odometry.js'
import { ManeuverExecutor } from '../../src/navigation/ManeuverExecutor.js'
import { Robot } from '../../src/robot/Robot.js'
import { DEFAULT_CONFIG, LDR_MODEL } from '../../src/utils/Constants.js'

const cfg = DEFAULT_CONFIG
const r = (l, rr) => ({ left: { raw: l, black: l < cfg.ldrThreshold }, right: { raw: rr, black: rr < cfg.ldrThreshold } })
const B = LDR_MODEL.blackAdc
const W = LDR_MODEL.whiteAdc
const NEAR = 760

function feed(d, reading, ms, step = 20) {
  const out = []
  for (let t = 0; t < ms; t += step) out.push(...d.update(reading, step, cfg))
  return out
}

describe('IntersectionDetector', () => {
  it('fires BOTH once per crossing bar after the minimum duration', () => {
    const d = new IntersectionDetector()
    expect(feed(d, r(B, B), 20)).toEqual([])
    expect(feed(d, r(B, B), 200)).toEqual(['BOTH'])
    feed(d, r(NEAR, NEAR), 40)
    expect(feed(d, r(B, B), 60)).toEqual(['BOTH'])
  })

  it('fires LEFT / RIGHT for one-sided pulses', () => {
    const d = new IntersectionDetector()
    expect(feed(d, r(B, NEAR), 60)).toEqual(['LEFT'])
    expect(feed(d, r(NEAR, B), 60)).toEqual(['RIGHT'])
  })

  it('ignores one-sided blips shorter than the threshold', () => {
    const d = new IntersectionDetector()
    expect(feed(d, r(B, NEAR), JUNCTION_TIMING.sideMs - 20)).toEqual([])
  })

  it('fires LINE_END when the line leaves the field of view', () => {
    const d = new IntersectionDetector()
    expect(feed(d, r(W, W), 100)).toEqual([])
    expect(feed(d, r(W, W), 40)).toEqual(['LINE_END'])
  })
})

describe('Odometry', () => {
  it('integrates distance and heading from wheel rotation', () => {
    const robot = new Robot({ ...cfg, motorAcceleration: 50, motorDeceleration: 50 }, { x: 0, y: 0, theta: 0 })
    const odo = new Odometry(robot)
    robot.motors.setCommands(200, 200)
    for (let i = 0; i < 120; i++) { robot.update(1 / 120); odo.update() }
    expect(odo.distance).toBeCloseTo(robot.pose.x, 6)
    expect(odo.heading).toBeCloseTo(0, 9)
    robot.motors.setCommands(-120, 120)
    for (let i = 0; i < 60; i++) { robot.update(1 / 120); odo.update() }
    expect(odo.heading).toBeCloseTo(robot.pose.theta, 3)
    odo.reset()
    expect(odo.distance).toBe(0)
  })
})

describe('ManeuverExecutor', () => {
  const odo = (distance = 0, heading = 0) => ({ distance, heading })

  it('approaches forward and backward by odometry', () => {
    const m = new ManeuverExecutor()
    m.startApproach(odo(1), 0.1)
    expect(m.update(r(NEAR, NEAR), odo(1.05), cfg).command.left).toBe(cfg.lineBasePwm)
    expect(m.update(r(NEAR, NEAR), odo(1.1), cfg).done).toBe(true)
    m.startApproach(odo(1), -0.1)
    expect(m.update(r(NEAR, NEAR), odo(0.95), cfg).command.left).toBe(-cfg.lineBasePwm)
    expect(m.update(r(NEAR, NEAR), odo(0.89), cfg).done).toBe(true)
  })

  it('pivots until the leading sensor crosses the new line, then finishes', () => {
    const m = new ManeuverExecutor()
    m.startTurn(odo(0, 0), 'LEFT')
    expect(m.update(r(B, W), odo(0, 0.5), cfg).command).toEqual({ left: -cfg.navTurnPwm, right: cfg.navTurnPwm }) // too early
    m.update(r(B, W), odo(0, 1.2), cfg) // leading (left) sensor on the line
    expect(m.update(r(NEAR, NEAR), odo(0, 1.4), cfg).done).toBe(true)
  })

  it('turns right with the right sensor leading and fails beyond the maximum angle', () => {
    const m = new ManeuverExecutor()
    m.startTurn(odo(0, 0), 'RIGHT')
    expect(m.update(r(W, W), odo(0, -0.2), cfg).command).toEqual({ left: cfg.navTurnPwm, right: -cfg.navTurnPwm })
    expect(m.update(r(W, W), odo(0, -3), cfg).failed).toMatch(/no line/)
    expect(() => m.startTurn(odo(), 'SIDEWAYS')).toThrow(/turn/)
    expect(m.update(r(W, W), odo(), cfg)).toMatchObject({ done: true })
  })
})

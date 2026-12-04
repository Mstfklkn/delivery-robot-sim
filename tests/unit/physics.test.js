import { describe, it, expect } from 'vitest'
import {
  computeBodyVelocity,
  integratePose,
  normalizeAngle,
  rampToward,
  stepDifferentialDrive,
} from '../../src/simulation/Physics.js'

const WHEEL_BASE = 0.14

describe('computeBodyVelocity', () => {
  it('uses v = (vR + vL) / 2 and omega = (vR - vL) / wheelBase', () => {
    const { v, omega } = computeBodyVelocity(0.1, 0.3, WHEEL_BASE)
    expect(v).toBeCloseTo(0.2)
    expect(omega).toBeCloseTo(0.2 / WHEEL_BASE)
  })

  it('gives pure rotation when wheels spin in opposite directions', () => {
    const { v, omega } = computeBodyVelocity(-0.2, 0.2, WHEEL_BASE)
    expect(v).toBeCloseTo(0)
    expect(omega).toBeCloseTo(0.4 / WHEEL_BASE)
  })

  it('gives negative v when reversing', () => {
    expect(computeBodyVelocity(-0.2, -0.2, WHEEL_BASE).v).toBeCloseTo(-0.2)
  })

  it('rejects a non-positive or non-finite wheelbase', () => {
    expect(() => computeBodyVelocity(0.1, 0.1, 0)).toThrow(/wheelBase/)
    expect(() => computeBodyVelocity(0.1, 0.1, -1)).toThrow(/wheelBase/)
    expect(() => computeBodyVelocity(0.1, 0.1, NaN)).toThrow(/wheelBase/)
  })

  it('rejects non-finite wheel speeds', () => {
    expect(() => computeBodyVelocity(Infinity, 0, WHEEL_BASE)).toThrow()
  })
})

describe('normalizeAngle', () => {
  it('wraps angles into (-PI, PI]', () => {
    expect(normalizeAngle(3 * Math.PI)).toBeCloseTo(Math.PI)
    expect(normalizeAngle(-3 * Math.PI)).toBeCloseTo(Math.PI)
    expect(normalizeAngle(Math.PI / 2 + 4 * Math.PI)).toBeCloseTo(Math.PI / 2)
    expect(normalizeAngle(-Math.PI / 2)).toBeCloseTo(-Math.PI / 2)
    expect(normalizeAngle(0)).toBe(0)
  })
})

describe('integratePose', () => {
  it('moves straight along the heading when omega is zero', () => {
    const pose = integratePose({ x: 0, y: 0, theta: 0 }, 0.5, 0, 2)
    expect(pose.x).toBeCloseTo(1)
    expect(pose.y).toBeCloseTo(0)
    expect(pose.theta).toBeCloseTo(0)
  })

  it('follows the heading direction (theta = 90deg moves +y)', () => {
    const pose = integratePose({ x: 1, y: 1, theta: Math.PI / 2 }, 0.25, 0, 4)
    expect(pose.x).toBeCloseTo(1)
    expect(pose.y).toBeCloseTo(2)
  })

  it('rotates in place when v is zero', () => {
    const pose = integratePose({ x: 2, y: 3, theta: 0 }, 0, Math.PI / 2, 1)
    expect(pose.x).toBeCloseTo(2)
    expect(pose.y).toBeCloseTo(3)
    expect(pose.theta).toBeCloseTo(Math.PI / 2)
  })

  it('follows an exact circular arc (quarter circle, radius 1)', () => {
    // v = 1 m/s, omega = 1 rad/s => radius 1 m. After PI/2 s: (1, 1), heading 90deg
    const pose = integratePose({ x: 0, y: 0, theta: 0 }, 1, 1, Math.PI / 2)
    expect(pose.x).toBeCloseTo(1, 6)
    expect(pose.y).toBeCloseTo(1, 6)
    expect(pose.theta).toBeCloseTo(Math.PI / 2, 6)
  })

  it('is independent of how the time interval is split (arc integration)', () => {
    let fine = { x: 0, y: 0, theta: 0.3 }
    for (let i = 0; i < 1000; i++) fine = integratePose(fine, 0.2, 0.7, 0.003)
    const coarse = integratePose({ x: 0, y: 0, theta: 0.3 }, 0.2, 0.7, 3)
    expect(fine.x).toBeCloseTo(coarse.x, 6)
    expect(fine.y).toBeCloseTo(coarse.y, 6)
    expect(fine.theta).toBeCloseTo(coarse.theta, 6)
  })

  it('does not mutate the input pose', () => {
    const pose = Object.freeze({ x: 0, y: 0, theta: 0 })
    const next = integratePose(pose, 1, 0.5, 0.1)
    expect(next).not.toBe(pose)
    expect(pose).toEqual({ x: 0, y: 0, theta: 0 })
  })

  it('rejects negative or non-finite dt', () => {
    expect(() => integratePose({ x: 0, y: 0, theta: 0 }, 1, 0, -0.1)).toThrow(/dt/)
    expect(() => integratePose({ x: 0, y: 0, theta: 0 }, 1, 0, NaN)).toThrow(/dt/)
  })
})

describe('rampToward', () => {
  it('approaches the target by at most maxDelta', () => {
    expect(rampToward(0, 1, 0.1)).toBeCloseTo(0.1)
    expect(rampToward(1, 0, 0.25)).toBeCloseTo(0.75)
  })

  it('snaps to the target when within maxDelta', () => {
    expect(rampToward(0.95, 1, 0.1)).toBe(1)
    expect(rampToward(-0.02, 0, 0.1)).toBe(0)
  })
})

describe('stepDifferentialDrive', () => {
  it('combines body velocity and pose integration', () => {
    const result = stepDifferentialDrive({ x: 0, y: 0, theta: 0 }, 0.2, 0.2, WHEEL_BASE, 0.5)
    expect(result.v).toBeCloseTo(0.2)
    expect(result.omega).toBeCloseTo(0)
    expect(result.pose.x).toBeCloseTo(0.1)
  })

  it('turns left (counter-clockwise) when the right wheel is faster', () => {
    const result = stepDifferentialDrive({ x: 0, y: 0, theta: 0 }, 0.1, 0.2, WHEEL_BASE, 0.5)
    expect(result.omega).toBeGreaterThan(0)
    expect(result.pose.theta).toBeGreaterThan(0)
    expect(result.pose.y).toBeGreaterThan(0)
  })

  it('turns right (clockwise) when the left wheel is faster', () => {
    const result = stepDifferentialDrive({ x: 0, y: 0, theta: 0 }, 0.2, 0.1, WHEEL_BASE, 0.5)
    expect(result.omega).toBeLessThan(0)
    expect(result.pose.y).toBeLessThan(0)
  })
})

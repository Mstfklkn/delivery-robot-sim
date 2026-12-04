import { describe, it, expect } from 'vitest'
import { computeManualCommand, keysToManualInput } from '../../src/robot/RobotController.js'

const SETTINGS = { drivePwm: 200, turnPwm: 80, pivotPwm: 140 }

describe('computeManualCommand', () => {
  it('stops with no input', () => {
    expect(computeManualCommand({ forward: 0, turn: 0 }, SETTINGS)).toEqual({ left: 0, right: 0 })
  })

  it('drives both wheels forward equally', () => {
    expect(computeManualCommand({ forward: 1, turn: 0 }, SETTINGS)).toEqual({ left: 200, right: 200 })
  })

  it('drives both wheels in reverse', () => {
    expect(computeManualCommand({ forward: -1, turn: 0 }, SETTINGS)).toEqual({ left: -200, right: -200 })
  })

  it('pivots left around the center (right forward, left backward)', () => {
    expect(computeManualCommand({ forward: 0, turn: 1 }, SETTINGS)).toEqual({ left: -140, right: 140 })
  })

  it('pivots right around the center', () => {
    expect(computeManualCommand({ forward: 0, turn: -1 }, SETTINGS)).toEqual({ left: 140, right: -140 })
  })

  it('arcs left while driving forward (right wheel faster)', () => {
    const cmd = computeManualCommand({ forward: 1, turn: 1 }, SETTINGS)
    expect(cmd.right).toBeGreaterThan(cmd.left)
    expect(cmd.left).toBeGreaterThan(0)
  })

  it('turn=+1 always rotates counter-clockwise, also while reversing', () => {
    // omega = (vR - vL) / wheelBase > 0  <=>  right - left > 0
    const cmd = computeManualCommand({ forward: -1, turn: 1 }, SETTINGS)
    expect(cmd.left).toBeLessThan(0)
    expect(cmd.right).toBeLessThan(0)
    expect(cmd.right - cmd.left).toBeGreaterThan(0)
  })

  it('clamps the results to the PWM range', () => {
    const cmd = computeManualCommand({ forward: 1, turn: 1 }, { drivePwm: 250, turnPwm: 100, pivotPwm: 0 })
    expect(cmd.right).toBeLessThanOrEqual(255)
  })
})

describe('keysToManualInput', () => {
  it('maps WASD and arrow keys to forward/turn axes', () => {
    expect(keysToManualInput(new Set(['KeyW']))).toEqual({ forward: 1, turn: 0 })
    expect(keysToManualInput(new Set(['ArrowDown']))).toEqual({ forward: -1, turn: 0 })
    expect(keysToManualInput(new Set(['KeyA']))).toEqual({ forward: 0, turn: 1 })
    expect(keysToManualInput(new Set(['ArrowRight']))).toEqual({ forward: 0, turn: -1 })
    expect(keysToManualInput(new Set(['KeyW', 'KeyD']))).toEqual({ forward: 1, turn: -1 })
  })

  it('cancels opposing keys', () => {
    expect(keysToManualInput(new Set(['KeyW', 'KeyS']))).toEqual({ forward: 0, turn: 0 })
  })
})

describe('computeManualCommand saturation', () => {
  it('preserves the steering differential when one wheel would exceed 255', () => {
    const cmd = computeManualCommand({ forward: 1, turn: 1 }, { drivePwm: 200, turnPwm: 80, pivotPwm: 140 })
    expect(cmd.right).toBe(255)
    expect(cmd.right - cmd.left).toBe(160)
  })
})

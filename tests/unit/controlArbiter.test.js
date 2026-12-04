import { describe, it, expect, vi } from 'vitest'
import { ControlArbiter, CONTROL_MODES } from '../../src/robot/ControlArbiter.js'
import { MotorDriver } from '../../src/robot/Motors.js'

const motors = () => new MotorDriver({ maxSpeed: 0.3, acceleration: 1, deceleration: 1, wheelRadius: 0.033 })

describe('ControlArbiter', () => {
  it('starts in MANUAL and applies manual commands', () => {
    const m = motors()
    const arbiter = new ControlArbiter(m)
    expect(arbiter.mode).toBe(CONTROL_MODES.MANUAL)
    expect(arbiter.submit(CONTROL_MODES.MANUAL, 100, 120)).toBe(true)
    expect([m.left.command, m.right.command]).toEqual([100, 120])
  })

  it('rejects commands from a source that does not own the motors', () => {
    const m = motors()
    const arbiter = new ControlArbiter(m)
    expect(arbiter.submit(CONTROL_MODES.AUTONOMOUS, 200, 200)).toBe(false)
    expect(m.left.command).toBe(0)
  })

  it('stops the motors on every mode change and hands ownership to the new source', () => {
    const m = motors()
    const arbiter = new ControlArbiter(m)
    arbiter.submit(CONTROL_MODES.MANUAL, 200, 200)
    arbiter.setMode(CONTROL_MODES.AUTONOMOUS, 'test')
    expect([m.left.command, m.right.command]).toEqual([0, 0])
    expect(arbiter.submit(CONTROL_MODES.MANUAL, 200, 200)).toBe(false)
    expect(arbiter.submit(CONTROL_MODES.AUTONOMOUS, 150, 150)).toBe(true)
    expect(m.left.command).toBe(150)
  })

  it('notifies listeners with the previous and new mode', () => {
    const arbiter = new ControlArbiter(motors())
    const listener = vi.fn()
    arbiter.onModeChange(listener)
    arbiter.setMode(CONTROL_MODES.AUTONOMOUS, 'enable')
    arbiter.setMode(CONTROL_MODES.AUTONOMOUS, 'again') // no change => no event
    expect(listener).toHaveBeenCalledTimes(1)
    expect(listener).toHaveBeenCalledWith({ from: 'MANUAL', to: 'AUTONOMOUS', reason: 'enable' })
  })

  it('rejects unknown modes and sources', () => {
    const arbiter = new ControlArbiter(motors())
    expect(() => arbiter.setMode('ROGUE')).toThrow(/mode/)
    expect(() => arbiter.submit('ROGUE', 0, 0)).toThrow(/source/)
  })
})

describe('ControlArbiter.stop', () => {
  it('stops the motors whichever source owns them, without changing the owner', () => {
    const m = motors()
    const arbiter = new ControlArbiter(m)
    arbiter.setMode(CONTROL_MODES.AUTONOMOUS)
    arbiter.submit(CONTROL_MODES.AUTONOMOUS, 200, 200)
    arbiter.stop('operator')
    expect([m.left.command, m.right.command]).toEqual([0, 0])
    expect(arbiter.mode).toBe(CONTROL_MODES.AUTONOMOUS)
  })
})

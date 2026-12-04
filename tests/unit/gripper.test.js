import { describe, it, expect } from 'vitest'
import { Servo, Gripper } from '../../src/robot/Gripper.js'

describe('Servo', () => {
  it('moves toward the target at its slew rate', () => {
    const servo = new Servo({ initialDeg: 25, speedDegPerSec: 100 })
    servo.write(90)
    servo.update(0.2)
    expect(servo.angle).toBeCloseTo(45)
    expect(servo.isMoving).toBe(true)
    servo.update(1)
    expect(servo.angle).toBe(90)
    expect(servo.isMoving).toBe(false)
  })

  it('clamps targets to the 0-180 degree mechanical range', () => {
    const servo = new Servo({ initialDeg: 90, speedDegPerSec: 1000 })
    servo.write(270)
    expect(servo.target).toBe(180)
    servo.write(-5)
    expect(servo.target).toBe(0)
  })

  it('rejects non-numeric angles', () => {
    const servo = new Servo({ initialDeg: 90, speedDegPerSec: 100 })
    expect(() => servo.write(undefined)).toThrow(/angle/)
  })
})

describe('Gripper', () => {
  const config = { gripperOpenDeg: 25, gripperClosedDeg: 90, servoSpeedDegPerSec: 130 }

  it('starts open', () => {
    const gripper = new Gripper(config)
    expect(gripper.servo.angle).toBe(25)
    expect(gripper.isOpen).toBe(true)
    expect(gripper.isClosed).toBe(false)
  })

  it('closes to 90 degrees and reports closed only after the servo arrives', () => {
    const gripper = new Gripper(config)
    gripper.close()
    expect(gripper.isClosed).toBe(false)
    gripper.update(0.25)
    expect(gripper.isClosed).toBe(false)
    gripper.update(1)
    expect(gripper.servo.angle).toBe(90)
    expect(gripper.isClosed).toBe(true)
  })

  it('opens back to 25 degrees', () => {
    const gripper = new Gripper(config)
    gripper.close()
    gripper.update(2)
    gripper.open()
    gripper.update(2)
    expect(gripper.isOpen).toBe(true)
  })

  it('toggle() flips the commanded position', () => {
    const gripper = new Gripper(config)
    gripper.toggle()
    expect(gripper.servo.target).toBe(90)
    gripper.toggle()
    expect(gripper.servo.target).toBe(25)
  })

  it('maps servo angle to a jaw opening that is wide when open and parallel when closed', () => {
    const gripper = new Gripper(config)
    const openYaw = gripper.jawYaw
    gripper.close()
    gripper.update(2)
    expect(openYaw).toBeGreaterThan(0.5)
    expect(gripper.jawYaw).toBeCloseTo(0)
  })
})

describe('Gripper.reset', () => {
  it('resets the existing servo in place so external references stay valid', () => {
    const gripper = new Gripper({ gripperOpenDeg: 25, gripperClosedDeg: 90, servoSpeedDegPerSec: 130 })
    const servo = gripper.servo
    gripper.close()
    gripper.update(2)
    gripper.reset()
    expect(gripper.servo).toBe(servo)
    expect(servo.angle).toBe(25)
    expect(servo.target).toBe(25)
  })
})

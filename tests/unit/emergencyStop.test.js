import { describe, it, expect, vi } from 'vitest'
import { EmergencyStopController } from '../../src/safety/EmergencyStopController.js'
import { ObstacleSafetyController } from '../../src/safety/ObstacleSafetyController.js'
import { ControlArbiter, CONTROL_SOURCES as SRC, SAFETY_PRIORITY } from '../../src/robot/ControlArbiter.js'
import { ArduinoControlSource } from '../../src/hardware/ArduinoControlSource.js'
import { MotorDriver } from '../../src/robot/Motors.js'
import { ULTRASONIC_STATUS as U } from '../../src/sensors/Ultrasonic.js'
import { DEFAULT_CONFIG } from '../../src/utils/Constants.js'
import { Logger } from '../../src/utils/Logger.js'

function setup() {
  const motors = new MotorDriver({ maxSpeed: 0.3, acceleration: 1, deceleration: 1, wheelRadius: 0.033 })
  const logger = new Logger()
  const arbiter = new ControlArbiter(motors, { logger })
  const estop = new EmergencyStopController()
  const obstacle = new ObstacleSafetyController()
  for (let i = 0; i < DEFAULT_CONFIG.obstacleClearSamples; i++) obstacle.update({ status: U.NO_ECHO }, DEFAULT_CONFIG)
  arbiter.addSafetyLayer(obstacle)
  arbiter.addSafetyLayer(estop)
  const arduino = new ArduinoControlSource(arbiter)
  const cmds = () => [motors.left.command, motors.right.command]
  return { motors, logger, arbiter, estop, obstacle, arduino, cmds }
}

describe('EmergencyStopController', () => {
  it('stops manual driving immediately', () => {
    const { arbiter, estop, cmds } = setup()
    arbiter.submit(SRC.MANUAL, 200, 200)
    expect(cmds()).toEqual([200, 200])
    estop.activate('test')
    arbiter.enforce()
    expect(cmds()).toEqual([0, 0])
    arbiter.submit(SRC.MANUAL, 200, 200)
    expect(cmds()).toEqual([0, 0])
  })

  it('stops autonomous driving', () => {
    const { arbiter, estop, cmds } = setup()
    arbiter.setMode(SRC.AUTONOMOUS, 'test')
    arbiter.submit(SRC.AUTONOMOUS, 150, 150)
    estop.activate('test')
    arbiter.enforce()
    expect(cmds()).toEqual([0, 0])
    arbiter.submit(SRC.AUTONOMOUS, 150, 150)
    expect(cmds()).toEqual([0, 0])
  })

  it('overrides Arduino control requests', () => {
    const { arbiter, estop, arduino, cmds } = setup()
    arbiter.setMode(SRC.ARDUINO, 'test')
    arduino.requestDrive(180, 180)
    expect(cmds()).toEqual([180, 180])
    estop.activate('test')
    arbiter.enforce()
    arduino.requestDrive(180, 180)
    expect(cmds()).toEqual([0, 0])
  })

  it('remains latched across control mode changes; only MANUAL may be entered while latched', () => {
    const { arbiter, estop, cmds } = setup()
    estop.activate('test')
    expect(arbiter.setMode(SRC.AUTONOMOUS, 'try')).toBe(false)
    expect(arbiter.setMode(SRC.ARDUINO, 'try')).toBe(false)
    expect(arbiter.mode).toBe(SRC.MANUAL)
    expect(arbiter.setMode(SRC.MANUAL, 'ok')).toBe(true)
    expect(estop.latched).toBe(true)
    arbiter.submit(SRC.MANUAL, 255, 255)
    expect(cmds()).toEqual([0, 0])
  })

  it('cannot be reset by drive input, only by an explicit confirmed reset', () => {
    const { arbiter, estop } = setup()
    estop.activate('test')
    for (let i = 0; i < 10; i++) arbiter.submit(SRC.MANUAL, i % 2 ? 0 : 200, 200)
    expect(estop.latched).toBe(true)
    expect(estop.reset()).toBe(false)
    expect(estop.reset({ confirmed: false })).toBe(false)
    expect(estop.latched).toBe(true)
    expect(estop.reset({ confirmed: true })).toBe(true)
    expect(estop.latched).toBe(false)
  })

  it('reset does not restart the motors: the held command stays blocked', () => {
    const { arbiter, estop, cmds } = setup()
    arbiter.submit(SRC.MANUAL, 200, 200)
    estop.activate('test')
    arbiter.enforce()
    arbiter.submit(SRC.MANUAL, 200, 200) // key still held during the latch
    estop.reset({ confirmed: true })
    arbiter.enforce()
    expect(cmds()).toEqual([0, 0])
    arbiter.submit(SRC.MANUAL, 200, 200) // same command keeps streaming after reset
    expect(cmds()).toEqual([0, 0])
  })

  it('requires a new drive command (neutral, then drive) after reset — manual and Arduino', () => {
    const { arbiter, estop, arduino, cmds } = setup()
    estop.activate('test')
    estop.reset({ confirmed: true })
    arbiter.submit(SRC.MANUAL, 200, 200)
    expect(cmds()).toEqual([0, 0])
    arbiter.submit(SRC.MANUAL, 0, 0) // operator released the key
    arbiter.submit(SRC.MANUAL, 200, 200) // fresh command
    expect(cmds()).toEqual([200, 200])

    arbiter.setMode(SRC.ARDUINO, 'bridge')
    estop.activate('again')
    arbiter.setMode(SRC.MANUAL, 'emergency stop') // SafetySystem forces MANUAL on activation
    arduino.requestDrive(150, 150) // inactive source: ignored
    estop.reset({ confirmed: true })
    expect(cmds()).toEqual([0, 0])
    arbiter.setMode(SRC.ARDUINO, 'bridge') // deliberate operator selection arms the source
    arduino.requestDrive(150, 150) // first command after selection
    expect(cmds()).toEqual([150, 150])
  })

  it('an obstacle stop alone is not an E-stop and does not latch', () => {
    const { arbiter, estop, obstacle, cmds } = setup()
    obstacle.update({ status: U.VALID, distanceCm: 10 }, DEFAULT_CONFIG)
    arbiter.submit(SRC.MANUAL, 200, 200)
    expect(cmds()).toEqual([0, 0])
    expect(estop.latched).toBe(false)
    for (let i = 0; i < 3; i++) obstacle.update({ status: U.NO_ECHO }, DEFAULT_CONFIG)
    arbiter.enforce()
    expect(cmds()).toEqual([200, 200]) // obstacle stop releases automatically, E-stop never does
  })

  it('logs activation, reset and rejected commands', () => {
    const { arbiter, estop, logger } = setup()
    const listener = vi.fn()
    estop.onChange(listener)
    estop.activate('dashboard button')
    arbiter.submit(SRC.MANUAL, 200, 200)
    arbiter.submit(SRC.MANUAL, 200, 200) // logged once per source per latch
    estop.reset({ confirmed: true })
    expect(listener.mock.calls.map(([e]) => e.type)).toEqual(['ACTIVATED', 'REJECTED', 'RESET'])
    const rejected = logger.entries.filter((e) => /rejected.*EMERGENCY_STOP/.test(e.message))
    expect(rejected).toHaveLength(1)
    expect(estop.rejectedCount).toBe(2)
  })

  it('activate is idempotent while latched', () => {
    const { estop } = setup()
    expect(estop.activate('a')).toBe(true)
    expect(estop.activate('b')).toBe(false)
    expect(estop.reason).toBe('a')
  })
})

describe('safety priority model', () => {
  it('orders layers: E-stop (1) > obstacle (2) > control source (3) > motors (4)', () => {
    expect(SAFETY_PRIORITY).toEqual({ EMERGENCY_STOP: 1, OBSTACLE_SAFETY: 2, CONTROL_SOURCE: 3, MOTOR_CONTROLLER: 4 })
    const { arbiter } = setup()
    expect(arbiter.layers.map((l) => l.name)).toEqual(['EMERGENCY_STOP', 'OBSTACLE_SAFETY'])
  })

  it('reports the highest-priority blocker; clearing a lower one does not release a higher one', () => {
    const { arbiter, estop, obstacle } = setup()
    obstacle.update({ status: U.VALID, distanceCm: 10 }, DEFAULT_CONFIG)
    estop.activate('test')
    arbiter.submit(SRC.MANUAL, 100, 100)
    expect(arbiter.blockedBy).toBe('EMERGENCY_STOP')
    for (let i = 0; i < 3; i++) obstacle.update({ status: U.NO_ECHO }, DEFAULT_CONFIG)
    arbiter.enforce()
    expect(arbiter.blockedBy).toBe('EMERGENCY_STOP')
    estop.reset({ confirmed: true })
    obstacle.update({ status: U.VALID, distanceCm: 10 }, DEFAULT_CONFIG)
    arbiter.submit(SRC.MANUAL, 0, 0)
    arbiter.submit(SRC.MANUAL, 100, 100)
    expect(arbiter.blockedBy).toBe('OBSTACLE_SAFETY')
  })
})

describe('ARDUINO command watchdog (review)', () => {
  it('drops a held ARDUINO command when the source stops sending', () => {
    let now = 0
    const motors = new MotorDriver({ maxSpeed: 0.3, acceleration: 1, deceleration: 1, wheelRadius: 0.033 })
    const arbiter = new ControlArbiter(motors, { clock: () => now })
    const arduino = new ArduinoControlSource(arbiter)
    arbiter.setMode(SRC.ARDUINO, 'test')
    arduino.requestDrive(150, 150)
    now = 0.2
    arbiter.enforce()
    expect(motors.left.command).toBe(150)
    now = 0.5 // > 300 ms without a new command
    arbiter.enforce()
    expect(motors.left.command).toBe(0)
    expect(arbiter.requested).toBeNull()
  })
})

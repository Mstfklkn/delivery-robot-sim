/**
 * Safety system: owns the HC-SR04, the obstacle safety controller and the Emergency Stop,
 * registers both as layers of the ControlArbiter, and re-applies the arbiter's pipeline
 * every physics step so a new stop takes effect immediately.
 *
 * Runs as a Simulation step hook BEFORE the autonomous and manual controllers.
 */
import { UltrasonicSensor } from '../sensors/Ultrasonic.js'
import { ObstacleSafetyController } from './ObstacleSafetyController.js'
import { EmergencyStopController } from './EmergencyStopController.js'
import { CONTROL_SOURCES } from '../robot/ControlArbiter.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

const TRANSITION_LOG = Object.freeze({
  CLEAR: ['info', (from) => (from === 'INITIALIZING' ? 'Ultrasonic: path confirmed clear' : 'Ultrasonic: path clear (obstacle stop released)')],
  OBSTACLE_STOP: ['warn', (_, r) => `OBSTACLE_STOP: echo at ${r.distanceCm ?? '< 2'} cm${r.hitId ? ` (${r.hitId})` : ''}`],
  SENSOR_FAULT: ['error', (_, r) => `SENSOR_FAULT: ultrasonic ${r.status}${r.reason ? ` (${r.reason})` : ''} — motion blocked`],
  INITIALIZING: ['info', () => 'Ultrasonic: waiting for valid readings'],
})

export class SafetySystem {
  /**
   * @param {{robot, field, arbiter, logger, seed?: number}} deps
   */
  constructor({ robot, field, arbiter, logger, seed }) {
    this.robot = robot
    this.field = field
    this.arbiter = arbiter
    this.logger = logger
    this.ultrasonic = new UltrasonicSensor({ seed })
    this.obstacle = new ObstacleSafetyController()
    this.estop = new EmergencyStopController()
    arbiter.addSafetyLayer(this.estop)
    arbiter.addSafetyLayer(this.obstacle)
    this.estop.onChange((event) => this.onEmergencyEvent(event))
    this.sinceSampleMs = null
    this.latest = null // last ultrasonic reading
    this.lastEvent = null // { time, level, message }
    this.lastContact = null
    this.listeners = []
    this.step = this.step.bind(this)
  }

  /** Overall safety state for display: EMERGENCY_STOP outranks the obstacle states. */
  get state() {
    return this.estop.latched ? 'EMERGENCY_STOP' : this.obstacle.state
  }

  /** Obstacle-layer state when it blocks motion, else null (used by the line follower). */
  get blockingState() {
    return this.obstacle.blocking ? this.obstacle.state : null
  }

  onChange(listener) {
    this.listeners = [...this.listeners, listener]
  }

  /** Logs a safety event and makes it the "last safety event". */
  record(level, message, { log = true } = {}) {
    this.lastEvent = Object.freeze({ time: this.logger.clock(), level, message })
    if (log) this.logger.log(level, CAT.SAFETY, message)
    this.listeners.forEach((listener) => listener(this.lastEvent))
  }

  /** Latches the Emergency Stop (dashboard button / Esc / X). */
  emergencyStop(reason = 'operator') {
    return this.estop.activate(reason)
  }

  /** Releases the latch; requires { confirmed: true }. Does not restart anything. */
  resetEmergencyStop(options) {
    return this.estop.reset(options)
  }

  onEmergencyEvent(event) {
    if (event.type === 'ACTIVATED') {
      // Order matters: (1) zero output immediately, (2) hand ownership to MANUAL — this makes
      // LineFollowingSystem stop the follower via its mode-change listener — and (3) discard
      // any held request so nothing can resume after a reset. Pinned by the E-stop tests.
      this.arbiter.enforce()
      this.arbiter.setMode(CONTROL_SOURCES.MANUAL, 'emergency stop')
      this.arbiter.stop('emergency stop')
      this.record('error', `EMERGENCY STOP activated (${event.reason}) — latched, all motor output zero`)
    } else if (event.type === 'RESET') {
      this.arbiter.stop('emergency stop reset')
      this.record('warn', 'Emergency stop reset — robot remains stopped until a new drive command')
    } else if (event.type === 'REJECTED') {
      // The arbiter already logged the rejection; only surface it as the last event
      this.record('warn', `Command from ${event.source} rejected: EMERGENCY_STOP latched`, { log: false })
    }
  }

  setSensorFault(fault) {
    this.ultrasonic.setFault(fault)
    this.record(fault ? 'warn' : 'info', fault ? 'Ultrasonic fault injected (simulated wiring fault)' : 'Ultrasonic fault cleared')
  }

  /** Simulation reset: re-validate the sensor; the E-stop latch is deliberately kept. */
  reset() {
    this.obstacle.reset()
    this.sinceSampleMs = null
    this.latest = null
  }

  /** Simulation step hook. */
  step(dt) {
    const config = this.robot.config
    const interval = config.ultrasonicIntervalMs
    this.sinceSampleMs = this.sinceSampleMs === null ? interval : this.sinceSampleMs + dt * 1000
    if (this.sinceSampleMs + 1e-9 >= interval) {
      this.sinceSampleMs = Math.max(0, this.sinceSampleMs - interval)
      const reading = this.ultrasonic.read(this.field, this.robot.pose, config)
      this.latest = reading
      const transition = this.obstacle.update(reading, config)
      if (transition) {
        const [level, describe] = TRANSITION_LOG[transition.to]
        this.record(level, describe(transition.from, reading))
      }
    }
    if (this.robot.contact !== this.lastContact) {
      if (this.robot.contact) this.record('error', `Collision: robot in contact with ${this.robot.contact}`)
      this.lastContact = this.robot.contact
    }
    this.arbiter.enforce()
  }
}

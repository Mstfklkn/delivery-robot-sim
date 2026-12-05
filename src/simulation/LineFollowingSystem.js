/**
 * Runs the line sensors, marker detector and line follower inside the fixed-step loop.
 *
 * Like the Arduino loop(), sensing and control run at the sensor sample interval
 * (sensorSampleIntervalMs, default 20 ms) — not every physics step — and motor commands
 * are held between samples. Sensors are sampled in every control mode so the dashboard
 * always shows live readings; the follower only drives the motors in AUTONOMOUS mode, and
 * only through the ControlArbiter (and therefore through every safety layer).
 *
 * Safety integration (Phase 3): while the safety system blocks motion the follower is held
 * in OBSTACLE_WAIT / SENSOR_FAULT with its context preserved, and it resumes only if
 * AUTONOMOUS is still the active source and no safety condition remains. Losing motor
 * ownership for any reason (Space, E-stop, another source) stops the follower.
 */
import { LineSensorPair } from '../sensors/LDR.js'
import { MarkerDetector } from '../sensors/MarkerDetector.js'
import { LineFollower, FOLLOWER_STATUS } from '../robot/LineFollower.js'
import { CONTROL_SOURCES } from '../robot/ControlArbiter.js'
import { LINE_CONTROLLER_MODES } from '../utils/Constants.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

const EVENT_LOG = Object.freeze({
  LINE_LOST: ['warn', 'Line lost — searching'],
  LINE_REACQUIRED: ['info', 'Line re-acquired — following'],
  SEARCH_FAILED: ['error', 'Line search timed out — motors stopped'],
})

export class LineFollowingSystem {
  /**
   * @param {{robot, track, arbiter, logger, seed?: number,
   *          safety?: {blockingState: string|null}}} deps
   */
  constructor({ robot, track, arbiter, logger, seed, safety = null }) {
    this.robot = robot
    this.track = track
    this.arbiter = arbiter
    this.logger = logger
    this.safety = safety
    this.sensors = new LineSensorPair({ seed })
    this.marker = new MarkerDetector()
    this.follower = new LineFollower()
    this.sinceSampleMs = null // null = sample on the next step
    this.lastSampleTime = null // sim time of the previous sample (s)
    this.latest = null // last LDR reading
    this.lastCommand = null // last follower output
    this.markerEvents = 0
    this.step = this.step.bind(this)
    this.listeners = []
    this.navigator = null // Phase 4: NavigationSystem takes over control while active
    arbiter.onModeChange(({ to, reason }) => {
      if (to === CONTROL_SOURCES.AUTONOMOUS || this.follower.status === FOLLOWER_STATUS.DISABLED) return
      this.follower.stop()
      this.logger.info(CAT.STATE, `Line following stopped (${reason || `control passed to ${to}`})`)
    })
  }

  /** @param {{active: boolean, onSample: Function, onSafetyHold: Function}} navigator */
  setNavigator(navigator) {
    this.navigator = navigator
  }

  get controllerMode() {
    return this.follower.mode
  }

  /** @param {(event: {type: string, data?: object}) => void} listener */
  onEvent(listener) {
    this.listeners = [...this.listeners, listener]
  }

  emit(type, data) {
    this.listeners.forEach((listener) => listener({ type, data }))
  }

  /**
   * Hands the motors to the line follower.
   * @returns {boolean} false if a safety layer refused AUTONOMOUS (e.g. E-stop latched)
   */
  enable(mode = this.follower.mode) {
    if (!LINE_CONTROLLER_MODES.includes(mode)) throw new Error(`Unknown line controller mode "${mode}"`)
    if (!this.arbiter.setMode(CONTROL_SOURCES.AUTONOMOUS, 'line following enabled')) {
      this.logger.warn(CAT.SAFETY, 'Line following not started: control mode change refused by the safety system')
      return false
    }
    this.follower.start(mode)
    this.logger.info(CAT.STATE, `Line following enabled (${this.follower.mode} controller)`)
    return true
  }

  /** Stops the follower and returns the motors to manual control. */
  disable(reason = 'disabled') {
    const wasActive = this.follower.status !== FOLLOWER_STATUS.DISABLED
    this.follower.stop()
    this.arbiter.setMode(CONTROL_SOURCES.MANUAL, reason)
    if (wasActive) this.logger.info(CAT.STATE, `Line following disabled (${reason})`)
  }

  /**
   * Changes SIMPLE/PID. A follower that is actively driving restarts with the new mode;
   * a stopped one (disabled, at the marker, failed) only remembers it — a UI change must
   * never set the robot in motion.
   */
  setControllerMode(mode) {
    if (!LINE_CONTROLLER_MODES.includes(mode)) throw new Error(`Unknown line controller mode "${mode}"`)
    const driving = [FOLLOWER_STATUS.FOLLOWING, FOLLOWER_STATUS.SEARCHING].includes(this.follower.status)
    if (driving) this.follower.start(mode)
    else this.follower.mode = mode
    this.logger.info(CAT.SYSTEM, `Line controller mode: ${mode}`)
  }

  reset() {
    this.follower.stop()
    this.marker.reset()
    this.sinceSampleMs = null
    this.lastSampleTime = null
    this.latest = null
    this.lastCommand = null
    this.markerEvents = 0
  }

  /**
   * Simulation step hook. Samples on a fixed schedule (the overshoot of each step carries
   * over, so 20 ms averages exactly 50 Hz at a 120 Hz physics step); controllers receive the
   * real time elapsed since the previous sample.
   */
  step(dt, simTime = 0) {
    const config = this.robot.config
    const interval = config.sensorSampleIntervalMs
    if (this.sinceSampleMs === null) {
      this.sinceSampleMs = interval // first step: sample immediately
    } else {
      this.sinceSampleMs += dt * 1000
    }
    if (this.sinceSampleMs + 1e-9 < interval) return
    this.sinceSampleMs = Math.max(0, this.sinceSampleMs - interval)
    const sampleDt = this.lastSampleTime === null ? interval / 1000 : simTime - this.lastSampleTime
    this.lastSampleTime = simTime

    const reading = this.sensors.read(this.track, this.robot.pose, config)
    this.latest = reading
    if (this.arbiter.mode !== CONTROL_SOURCES.AUTONOMOUS) {
      this.marker.reset() // markers are a line-following event; parking on a crossing is not one
      return
    }
    if (this.applySafetyHold()) {
      if (this.navigator?.active) {
        this.navigator.onSafetyHold(sampleDt * 1000, config, this.safety?.blockingState ?? null, this.safety?.latest ?? null)
      }
      return
    }
    const markerEvent = this.updateMarker(reading, sampleDt * 1000, config)

    if (this.navigator?.active) {
      // Navigation decides between following the line and junction maneuvers; the command
      // still goes through the arbiter and every safety layer
      const navCommand = this.navigator.onSample({
        reading, dtMs: sampleDt * 1000, config, follower: this.follower, ultrasonic: this.safety?.latest ?? null, markerEvent,
      })
      this.lastCommand = navCommand
      this.arbiter.submit(CONTROL_SOURCES.AUTONOMOUS, navCommand.left, navCommand.right)
      this.logFollowerEvents()
      return
    }

    const command = this.follower.update(reading, config, sampleDt)
    this.lastCommand = command
    this.arbiter.submit(CONTROL_SOURCES.AUTONOMOUS, command.left, command.right)
    this.logFollowerEvents()
  }

  /**
   * Holds or resumes the follower according to the safety state.
   * @returns {boolean} true while holding (no control output this sample)
   */
  applySafetyHold() {
    const blocking = this.safety?.blockingState ?? null
    const active = this.follower.status === FOLLOWER_STATUS.FOLLOWING
      || this.follower.status === FOLLOWER_STATUS.SEARCHING || this.follower.holding
    if (blocking && active) {
      const before = this.follower.status
      this.follower.holdForSafety(blocking)
      if (this.follower.status !== before) {
        this.logger.warn(CAT.SAFETY, `Line following paused: ${blocking} → ${this.follower.status}`)
      }
      this.arbiter.submit(CONTROL_SOURCES.AUTONOMOUS, 0, 0)
      this.lastCommand = Object.freeze({ left: 0, right: 0, error: 0, lineDetected: this.follower.lastOutput.lineDetected })
      return true
    }
    if (!blocking && this.follower.holding) {
      this.follower.resumeFromSafety()
      this.logger.info(CAT.SAFETY, `Path clear — resuming line following (${this.follower.status})`)
    }
    return false
  }

  updateMarker(reading, dtMs, config) {
    const bothBlack = reading.left.black && reading.right.black
    if (!this.marker.update(bothBlack, dtMs, config.deliveryMarkerMs).event) return false
    this.markerEvents += 1
    const { x, y } = this.robot.pose
    this.logger.info(CAT.MISSION, `Delivery marker detected at (${x.toFixed(2)}, ${y.toFixed(2)})`)
    this.emit('MARKER', { x, y })
    if (this.navigator?.active) return true // navigation interprets markers (target or landmark)
    if (this.follower.status === FOLLOWER_STATUS.FOLLOWING) {
      // Phase 2 behaviour: stop on the marker. The DELIVERY state machine arrives in Phase 5.
      this.follower.holdAtMarker()
      this.arbiter.submit(CONTROL_SOURCES.AUTONOMOUS, 0, 0)
      this.logger.info(CAT.MOTION, 'Stopped at delivery marker')
    }
    return true
  }

  logFollowerEvents() {
    for (const name of this.follower.drainEvents()) {
      const [level, message] = EVENT_LOG[name] ?? ['info', name]
      this.logger.log(level, CAT.SENSOR, message)
      this.emit(name)
    }
  }
}

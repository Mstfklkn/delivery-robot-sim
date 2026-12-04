/**
 * Runs the line sensors, marker detector and line follower inside the fixed-step loop.
 *
 * Like the Arduino loop(), sensing and control run at the sensor sample interval
 * (sensorSampleIntervalMs, default 20 ms) — not every physics step — and motor commands
 * are held between samples. Sensors are sampled in every control mode so the dashboard
 * always shows live readings; the follower only drives the motors in AUTO mode, and only
 * through the ControlArbiter.
 */
import { LineSensorPair } from '../sensors/LDR.js'
import { MarkerDetector } from '../sensors/MarkerDetector.js'
import { LineFollower, FOLLOWER_STATUS } from '../robot/LineFollower.js'
import { CONTROL_MODES } from '../robot/ControlArbiter.js'
import { LINE_CONTROLLER_MODES } from '../utils/Constants.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

const EVENT_LOG = Object.freeze({
  LINE_LOST: ['warn', 'Line lost — searching'],
  LINE_REACQUIRED: ['info', 'Line re-acquired — following'],
  SEARCH_FAILED: ['error', 'Line search timed out — motors stopped'],
})

export class LineFollowingSystem {
  /**
   * @param {{robot, track, arbiter, logger, seed?: number}} deps
   */
  constructor({ robot, track, arbiter, logger, seed }) {
    this.robot = robot
    this.track = track
    this.arbiter = arbiter
    this.logger = logger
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

  /** Hands the motors to the line follower. */
  enable(mode = this.follower.mode) {
    this.follower.start(mode)
    this.arbiter.setMode(CONTROL_MODES.AUTO, 'line following enabled')
    this.logger.info(CAT.STATE, `Line following enabled (${this.follower.mode} controller)`)
  }

  /** Stops the follower and returns the motors to manual control. */
  disable(reason = 'disabled') {
    const wasActive = this.follower.status !== FOLLOWER_STATUS.DISABLED
    this.follower.stop()
    this.arbiter.setMode(CONTROL_MODES.MANUAL, reason)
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
    if (this.arbiter.mode !== CONTROL_MODES.AUTO) {
      this.marker.reset() // markers are a line-following event; parking on a crossing is not one
      return
    }
    this.updateMarker(reading, sampleDt * 1000, config)

    const command = this.follower.update(reading, config, sampleDt)
    this.lastCommand = command
    this.arbiter.submit(CONTROL_MODES.AUTO, command.left, command.right)
    this.logFollowerEvents()
  }

  updateMarker(reading, dtMs, config) {
    const bothBlack = reading.left.black && reading.right.black
    if (!this.marker.update(bothBlack, dtMs, config.deliveryMarkerMs).event) return
    this.markerEvents += 1
    const { x, y } = this.robot.pose
    this.logger.info(CAT.MISSION, `Delivery marker detected at (${x.toFixed(2)}, ${y.toFixed(2)})`)
    this.emit('MARKER', { x, y })
    if (this.follower.status === FOLLOWER_STATUS.FOLLOWING) {
      // Phase 2 behaviour: stop on the marker. The DELIVERY state machine arrives in Phase 5.
      this.follower.holdAtMarker()
      this.arbiter.submit(CONTROL_MODES.AUTO, 0, 0)
      this.logger.info(CAT.MOTION, 'Stopped at delivery marker')
    }
  }

  logFollowerEvents() {
    for (const name of this.follower.drainEvents()) {
      const [level, message] = EVENT_LOG[name] ?? ['info', name]
      this.logger.log(level, CAT.SENSOR, message)
      this.emit(name)
    }
  }
}

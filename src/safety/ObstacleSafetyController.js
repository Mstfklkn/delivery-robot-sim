/**
 * Obstacle safety controller (priority 2, below the Emergency Stop).
 *
 * States
 *   INITIALIZING   no confirmed-clear measurement yet (blocking)
 *   CLEAR          path clear — motion allowed
 *   OBSTACLE_STOP  echo at or below obstacleThresholdCm (blocking)
 *   SENSOR_FAULT   sensorFaultSamples consecutive invalid/failed readings (blocking)
 *
 * Hysteresis: ≤ stop distance → OBSTACLE_STOP; between stop and clear distance → keep
 * the current state; ≥ clear distance (or NO_ECHO) counts as one clear confirmation, and
 * obstacleClearSamples consecutive confirmations release a blocking state. INVALID and
 * FAULT readings reset the confirmation count — they are never proof of a clear path.
 * Faults are counted with a leaky score (+1 per bad reading, −0.5 per good one), so faults
 * that alternate with good readings still raise SENSOR_FAULT, while an isolated glitch in a
 * long run of good readings is forgiven.
 * An echo inside the blind zone (INVALID / BELOW_MIN_RANGE) means something is closer
 * than the sensor can time, so it stops immediately.
 *
 * Unlike the Emergency Stop this state releases automatically once the sensor confirms
 * the path is clear.
 */
import { ULTRASONIC_STATUS as U } from '../sensors/Ultrasonic.js'

export const OBSTACLE_STATE = Object.freeze({
  INITIALIZING: 'INITIALIZING',
  CLEAR: 'CLEAR',
  OBSTACLE_STOP: 'OBSTACLE_STOP',
  SENSOR_FAULT: 'SENSOR_FAULT',
})

const S = OBSTACLE_STATE
/** How much one good reading forgives of the fault score (a bad reading adds 1). */
const FAULT_DECAY = 0.5

export class ObstacleSafetyController {
  constructor() {
    this.name = 'OBSTACLE_SAFETY'
    this.priority = 2
    this.reset()
  }

  reset() {
    this.state = S.INITIALIZING
    this.clearCount = 0
    this.faultScore = 0
    this.lastReading = null
  }

  get blocking() {
    return this.state !== S.CLEAR
  }

  /**
   * Feeds one ultrasonic measurement.
   * @returns {{from: string, to: string} | null} the transition, if any
   */
  update(reading, config) {
    this.lastReading = reading
    const next = this.nextState(reading, config)
    if (next === this.state) return null
    const transition = { from: this.state, to: next }
    this.state = next
    return transition
  }

  nextState(reading, config) {
    const { status, distanceCm } = reading ?? {}
    const tooClose = status === U.INVALID && reading.reason === 'BELOW_MIN_RANGE'
    const measured = (status === U.VALID && Number.isFinite(distanceCm)) || status === U.NO_ECHO
    if (!measured && !tooClose) {
      // FAULT, other INVALID readings, and anything unrecognised: never evidence of a clear path
      this.clearCount = 0
      // Capped, so a long fault cannot leave a score that re-trips on one later glitch
      this.faultScore = Math.min(config.sensorFaultSamples, this.faultScore + 1)
      return this.faultScore >= config.sensorFaultSamples ? S.SENSOR_FAULT : this.state
    }
    this.faultScore = Math.max(0, this.faultScore - FAULT_DECAY)
    // Only a VALID reading carries a distance (NO_ECHO has distanceCm === null)
    if (status === U.INVALID || (status === U.VALID && distanceCm <= config.obstacleThresholdCm)) {
      this.clearCount = 0
      return S.OBSTACLE_STOP
    }
    const clearReading = status === U.NO_ECHO || distanceCm >= config.obstacleClearCm
    if (!clearReading) {
      // Hysteresis band: keep CLEAR / OBSTACLE_STOP; leave uncertain states conservatively
      this.clearCount = 0
      return this.state === S.CLEAR ? S.CLEAR : S.OBSTACLE_STOP
    }
    if (this.state === S.CLEAR) return S.CLEAR
    this.clearCount += 1
    return this.clearCount >= config.obstacleClearSamples ? S.CLEAR : this.state
  }

  /** Safety-layer interface used by the ControlArbiter. Zero commands are always allowed. */
  evaluate(source, command) {
    if (!this.blocking || (command.left === 0 && command.right === 0)) return null
    return { reason: this.state }
  }
}

/**
 * Virtual HC-SR04 ultrasonic distance sensor.
 *
 * The transducer face is fixed to the chassis (ultrasonicForwardOffset ahead of the axle,
 * ultrasonicHeight above the floor, aimed ultrasonicMountYawDeg off the heading) and moves
 * with the robot pose. A measurement casts a fan of horizontal rays across the beam
 * (± ultrasonicBeamHalfAngleDeg, 1° apart) against the ObstacleField; an obstacle only
 * counts where its height reaches into the cone at that distance. The nearest valid echo
 * is reported. The robot itself is not part of the obstacle field, so it can never echo.
 *
 * Status:
 *   VALID    distanceCm is the nearest echo (2 cm … range)
 *   NO_ECHO  nothing within range (a valid measurement: the path is clear)
 *   INVALID  an echo the sensor cannot time (closer than the 2 cm blind zone) or a
 *            physically impossible value — never proof that the path is clear
 *   FAULT    the sensor failed (e.g. disconnected / echo timeout) — injected via setFault()
 */
import { ULTRASONIC_MODEL, ROBOT_DIMENSIONS } from '../utils/Constants.js'
import { sensorWorldPosition } from './LDR.js'

export const ULTRASONIC_STATUS = Object.freeze({
  VALID: 'VALID',
  NO_ECHO: 'NO_ECHO',
  INVALID: 'INVALID',
  FAULT: 'FAULT',
})

const DEG = Math.PI / 180

/** Seeded PRNG (same generator family as the LDR noise). */
function mulberry32(seed) {
  let a = seed >>> 0
  return () => {
    a = (a + 0x6d2b79f5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

/** World position (ground plane) of the transducer face for a robot pose. */
export function ultrasonicOrigin(pose) {
  return sensorWorldPosition(pose, ROBOT_DIMENSIONS.ultrasonicForwardOffset, 0)
}

export class UltrasonicSensor {
  constructor({ seed = 4242 } = {}) {
    this.random = mulberry32(seed)
    this.fault = false
  }

  /** Simulates a sensor failure (wiring fault / echo timeout) until cleared. */
  setFault(fault) {
    this.fault = Boolean(fault)
  }

  gaussian() {
    const u = Math.max(this.random(), 1e-12)
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * this.random())
  }

  /**
   * Takes one measurement.
   * @param {import('../environment/ObstacleField.js').ObstacleField} field
   * @param {{x:number,y:number,theta:number}} pose - robot drive-axle pose
   * @param {object} config - simulation config
   */
  read(field, pose, config) {
    const origin = ultrasonicOrigin(pose)
    const aim = pose.theta + config.ultrasonicMountYawDeg * DEG
    const base = { origin, heading: aim }
    if (this.fault) return Object.freeze({ ...base, status: ULTRASONIC_STATUS.FAULT, distanceCm: null, hitId: null, reason: 'SENSOR_FAULT' })

    const half = config.ultrasonicBeamHalfAngleDeg
    const tanHalf = Math.tan(half * DEG)
    const range = config.ultrasonicRangeCm / 100
    const steps = Math.ceil(half / ULTRASONIC_MODEL.rayStepDeg)
    let best = Infinity
    let hitId = null
    let hitAngle = aim
    for (let i = -steps; i <= steps; i++) {
      const angle = aim + ((i * half) / steps) * DEG
      const t = field.raycast(origin.x, origin.y, Math.cos(angle), Math.sin(angle), range, ROBOT_DIMENSIONS.ultrasonicHeight, tanHalf)
      if (t < best) {
        best = t
        hitId = field.lastHitId
        hitAngle = angle
      }
    }
    if (best === Infinity) return Object.freeze({ ...base, status: ULTRASONIC_STATUS.NO_ECHO, distanceCm: null, hitId: null, reason: null })

    const hitPoint = Object.freeze({ x: origin.x + best * Math.cos(hitAngle), y: origin.y + best * Math.sin(hitAngle) })
    const noisy = best * 100 + (config.ultrasonicNoiseCm > 0 ? this.gaussian() * config.ultrasonicNoiseCm : 0)
    const res = ULTRASONIC_MODEL.resolutionCm
    const distanceCm = Math.round(noisy / res) * res
    const fields = { ...base, hitId, hitPoint, distanceCm: Number(distanceCm.toFixed(1)) }
    if (!Number.isFinite(distanceCm)) {
      return Object.freeze({ ...fields, distanceCm: null, status: ULTRASONIC_STATUS.INVALID, reason: 'NON_FINITE' })
    }
    if (distanceCm < ULTRASONIC_MODEL.minRangeCm) {
      return Object.freeze({ ...fields, status: ULTRASONIC_STATUS.INVALID, reason: 'BELOW_MIN_RANGE' })
    }
    if (distanceCm > config.ultrasonicRangeCm) {
      return Object.freeze({ ...base, status: ULTRASONIC_STATUS.NO_ECHO, distanceCm: null, hitId: null, reason: null })
    }
    return Object.freeze({ ...fields, status: ULTRASONIC_STATUS.VALID, reason: null })
  }
}

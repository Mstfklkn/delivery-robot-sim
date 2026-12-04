/**
 * Virtual LDR line sensors.
 *
 * Each sensor's sensing point is fixed to the chassis (forward offset + lateral offset) and
 * transformed by the robot pose. A reading averages the real floor reflectance from the
 * Track over a circular field of view and converts it to a 0–1023 ADC value
 * (white → high, black → low), optionally with Gaussian noise. Nothing about the robot's
 * internal state is used to produce a reading — only its pose and the track geometry.
 */
import { LDR_MODEL } from '../utils/Constants.js'

const ADC_MAX = 1023
const GOLDEN_ANGLE = Math.PI * (3 - Math.sqrt(5))

/**
 * Uniform area samples over the unit disk (Vogel spiral), precomputed once. Offsets are in
 * the sensor frame (u = forward, v = left) so readings do not depend on the robot heading,
 * and the right sensor uses the mirrored pattern so the pair responds symmetrically.
 */
const UNIT_SPOT = Object.freeze(
  Array.from({ length: LDR_MODEL.spotSamples }, (_, i) => {
    const r = Math.sqrt((i + 0.5) / LDR_MODEL.spotSamples)
    const a = i * GOLDEN_ANGLE
    return Object.freeze([r * Math.cos(a), r * Math.sin(a)])
  }),
)

/** Converts reflectance (0 = black … 1 = white) to an ADC reading. */
export function reflectanceToAdc(reflectance) {
  const value = LDR_MODEL.blackAdc + reflectance * (LDR_MODEL.whiteAdc - LDR_MODEL.blackAdc)
  return Math.round(Math.max(0, Math.min(ADC_MAX, value)))
}

/**
 * World position of a chassis-fixed point.
 * @param {{x:number,y:number,theta:number}} pose - drive-axle pose
 * @param {number} forward - metres ahead of the axle
 * @param {number} lateral - metres to the LEFT of the centreline (negative = right)
 */
export function sensorWorldPosition(pose, forward, lateral) {
  const c = Math.cos(pose.theta)
  const s = Math.sin(pose.theta)
  return { x: pose.x + forward * c - lateral * s, y: pose.y + forward * s + lateral * c }
}

/**
 * Mean floor reflectance over the sensor spot centred at (x, y).
 * @param {number} heading - robot heading (rad), orients the sample pattern
 * @param {1|-1} mirror - -1 mirrors the pattern laterally (right-hand sensor)
 */
export function spotReflectance(track, x, y, heading = 0, mirror = 1, radius = LDR_MODEL.spotRadius) {
  const c = Math.cos(heading) * radius
  const s = Math.sin(heading) * radius
  let sum = 0
  for (const [u, v0] of UNIT_SPOT) {
    const v = v0 * mirror
    sum += track.reflectanceAt(x + u * c - v * s, y + u * s + v * c)
  }
  return sum / UNIT_SPOT.length
}

/** Small seeded PRNG so noisy runs are reproducible. */
function mulberry32(seed) {
  let a = seed >>> 0
  return () => {
    a = (a + 0x6d2b79f5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

export class LineSensorPair {
  /** @param {{seed?: number}} [options] - seed for the measurement-noise generator */
  constructor({ seed = 12345 } = {}) {
    this.random = mulberry32(seed)
  }

  /** Standard normal sample (Box–Muller). */
  gaussian() {
    const u = Math.max(this.random(), 1e-12)
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * this.random())
  }

  readOne(track, pose, forward, lateral, config) {
    const { x, y } = sensorWorldPosition(pose, forward, lateral)
    const clean = reflectanceToAdc(spotReflectance(track, x, y, pose.theta, lateral >= 0 ? 1 : -1))
    const noisy = config.ldrNoise > 0 ? clean + this.gaussian() * config.ldrNoise : clean
    const raw = Math.round(Math.max(0, Math.min(ADC_MAX, noisy)))
    return Object.freeze({ raw, black: raw < config.ldrThreshold, x, y })
  }

  /**
   * Samples both sensors (A0 = left, A1 = right).
   * @returns {{left:{raw,black,x,y}, right:{raw,black,x,y}, threshold:number}}
   */
  read(track, pose, config) {
    return Object.freeze({
      left: this.readOne(track, pose, config.ldrForwardOffset, config.ldrLeftOffset, config),
      right: this.readOne(track, pose, config.ldrForwardOffset, -config.ldrRightOffset, config),
      threshold: config.ldrThreshold,
    })
  }
}

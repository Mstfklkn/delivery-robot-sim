/**
 * Central configuration for the simulation.
 *
 * UNITS: the world uses SI units — metres, seconds, radians — unless a key name says
 * otherwise (…Cm, …Ms, …Deg, …Pwm). One Three.js unit = 1 metre.
 *
 * COORDINATES: physics runs in a 2D ground plane using the standard math convention
 * (x right, y up, theta counter-clockwise from +x). The renderer maps a 2D point
 * (x, y) to the Three.js world as (x, 0, -y) and heading theta to rotation.y = theta.
 * See `groundToWorld` in src/render/coords.js.
 */

/** Fixed mechanical dimensions of the robot (metres). Not user-tunable at runtime. */
export const ROBOT_DIMENSIONS = Object.freeze({
  chassisLength: 0.2, // lower acrylic deck, along the heading
  chassisWidth: 0.11,
  chassisRearOverhang: 0.06, // how far the deck extends behind the drive axle
  deckThickness: 0.003,
  lowerDeckHeight: 0.045, // top surface of the lower deck above ground
  upperDeckHeight: 0.095,
  wheelWidth: 0.026,
  casterOffset: 0.105, // caster distance in front of the drive axle
  casterBallRadius: 0.011,
  // Sensors (positions relative to the drive-axle midpoint, x forward, y left)
  ldrForwardOffset: 0.125,
  ldrLateralOffset: 0.018, // each LDR sits this far left/right of the centreline
  ldrHeight: 0.012,
  ultrasonicForwardOffset: 0.145, // transducer face = ray origin
  ultrasonicHeight: 0.082, // above the carried package (top ≈ 0.058 m)
  ultrasonicConeHalfAngleDeg: 15, // HC-SR04 effective beam ~30 deg total
  // Gripper (front-mounted claw)
  gripperPivotForward: 0.15,
  gripperPivotLateral: 0.033,
  gripperJawLength: 0.075,
  packageSize: 0.05,
})

/** Warehouse layout (metres, ground-plane coordinates centred on the origin). */
export const ENVIRONMENT = Object.freeze({
  floorWidth: 24, // along x
  floorDepth: 16, // along y
  wallHeight: 6,
  // Fenced robot work cell that will contain the line-following track (Phase 2)
  workArea: Object.freeze({ minX: -2.6, maxX: 2.6, minY: -1.8, maxY: 1.8 }),
  safetyTapeWidth: 0.08,
})

/** Initial pose before a track/start station exists (Phase 1). */
export const DEFAULT_START_POSE = Object.freeze({ x: 0, y: 0, theta: 0 })

/** Simulation loop settings. */
export const SIMULATION = Object.freeze({
  fixedDt: 1 / 120, // physics step (s): 120 Hz, independent of the display frame rate
  maxFrameTime: 0.25, // clamp per-frame catch-up to avoid a "spiral of death"
  telemetryIntervalMs: 100, // UI refresh period
})

/**
 * Runtime-tunable parameters. Each entry documents its unit, range and purpose and is
 * used both to validate input and to build the parameter panel in the dashboard.
 */
export const PARAM_SCHEMA = Object.freeze({
  maxSpeed: { label: 'Max wheel speed', unit: 'm/s', min: 0.05, max: 1.0, step: 0.01, default: 0.3,
    description: 'Wheel surface speed at PWM 255 (TT gear motor + 66 mm wheel ≈ 0.3 m/s).' },
  motorAcceleration: { label: 'Motor acceleration', unit: 'm/s²', min: 0.05, max: 50, step: 0.05, default: 0.6,
    description: 'Maximum rate at which wheel speed increases toward the commanded speed.' },
  motorDeceleration: { label: 'Motor deceleration', unit: 'm/s²', min: 0.05, max: 50, step: 0.05, default: 1.2,
    description: 'Maximum rate at which wheel speed decreases (coast/brake).' },
  wheelBase: { label: 'Wheelbase', unit: 'm', min: 0.06, max: 0.4, step: 0.005, default: 0.14,
    description: 'Distance between the left and right wheel contact points.' },
  wheelRadius: { label: 'Wheel radius', unit: 'm', min: 0.01, max: 0.1, step: 0.001, default: 0.033,
    description: 'Drive wheel radius; converts surface speed into wheel rotation.' },
  manualDrivePwm: { label: 'Manual drive PWM', unit: 'PWM', min: 0, max: 255, step: 1, default: 200,
    description: 'Duty applied to both motors when driving manually.' },
  manualTurnPwm: { label: 'Manual arc PWM', unit: 'PWM', min: 0, max: 255, step: 1, default: 80,
    description: 'Differential added/removed when steering while driving.' },
  manualPivotPwm: { label: 'Manual pivot PWM', unit: 'PWM', min: 0, max: 255, step: 1, default: 140,
    description: 'Counter-rotating duty when turning in place.' },
  ldrThreshold: { label: 'LDR threshold', unit: 'ADC', min: 0, max: 1023, step: 1, default: 500,
    description: 'Readings above this are treated as black (line).' },
  obstacleThresholdCm: { label: 'Obstacle stop distance', unit: 'cm', min: 2, max: 100, step: 1, default: 15,
    description: 'Stop when an echo is closer than this.' },
  obstacleClearCm: { label: 'Obstacle clear distance', unit: 'cm', min: 3, max: 150, step: 1, default: 20,
    description: 'Resume once the echo is at least this far (hysteresis).' },
  ultrasonicRangeCm: { label: 'Ultrasonic range', unit: 'cm', min: 20, max: 400, step: 5, default: 200,
    description: 'Maximum echo distance; beyond this the sensor reports no echo.' },
  sensorSampleIntervalMs: { label: 'Sensor sample interval', unit: 'ms', min: 5, max: 500, step: 5, default: 20,
    description: 'How often the virtual sensors are sampled.' },
  deliveryMarkerMs: { label: 'Marker dwell time', unit: 'ms', min: 100, max: 3000, step: 50, default: 600,
    description: 'Both LDRs must read black this long to count as a delivery marker.' },
  gripperOpenDeg: { label: 'Gripper open angle', unit: '°', min: 0, max: 180, step: 1, default: 25,
    description: 'Servo angle for the open gripper.' },
  gripperClosedDeg: { label: 'Gripper closed angle', unit: '°', min: 0, max: 180, step: 1, default: 90,
    description: 'Servo angle for the closed gripper.' },
  servoSpeedDegPerSec: { label: 'Servo speed', unit: '°/s', min: 30, max: 1000, step: 10, default: 150,
    description: 'Servo slew rate (SG90 is ~600 °/s unloaded; slowed for visibility).' },
})

/** Default configuration, derived from the schema. */
export const DEFAULT_CONFIG = Object.freeze(
  Object.fromEntries(Object.entries(PARAM_SCHEMA).map(([key, spec]) => [key, spec.default])),
)

/**
 * Validates and normalises one parameter value.
 * @param {string} key - PARAM_SCHEMA key
 * @param {number|string} raw - value (numeric strings from <input> elements are accepted)
 * @returns {number} the validated number
 * @throws {Error} for unknown keys, non-numeric values or values out of range
 */
export function validateParam(key, raw) {
  const spec = PARAM_SCHEMA[key]
  if (!spec) throw new Error(`Unknown parameter "${key}"`)
  const value = typeof raw === 'string' && raw.trim() !== '' ? Number(raw) : raw
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`Parameter "${key}" must be a finite number (got ${String(raw)})`)
  }
  if (value < spec.min || value > spec.max) {
    throw new Error(`Parameter "${key}" out of range [${spec.min}, ${spec.max}] ${spec.unit} (got ${value})`)
  }
  return value
}

/**
 * Returns a new frozen configuration with `patch` applied. Every patched key is validated;
 * the input config is never mutated.
 */
export function mergeConfig(config, patch) {
  const validated = Object.fromEntries(
    Object.entries(patch).map(([key, value]) => [key, validateParam(key, value)]),
  )
  return Object.freeze(validateRelations({ ...config, ...validated }))
}

/** Checks constraints between parameters that individual ranges cannot express. */
export function validateRelations(config) {
  if (!(config.obstacleClearCm > config.obstacleThresholdCm)) {
    throw new Error(`obstacleClearCm (${config.obstacleClearCm}) must be greater than obstacleThresholdCm `
      + `(${config.obstacleThresholdCm}) so stop/resume has hysteresis`)
  }
  if (!(config.gripperClosedDeg > config.gripperOpenDeg)) {
    throw new Error(`gripperClosedDeg (${config.gripperClosedDeg}) must be greater than gripperOpenDeg `
      + `(${config.gripperOpenDeg})`)
  }
  return config
}

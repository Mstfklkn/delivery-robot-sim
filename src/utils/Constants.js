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
  // Sensors (positions relative to the drive-axle midpoint, x forward, y left).
  // LDR mounting offsets are runtime parameters (see PARAM_SCHEMA.ldr*Offset).
  ldrHeight: 0.012,
  ultrasonicForwardOffset: 0.145, // transducer face = ray origin
  ultrasonicHeight: 0.082, // above the carried package (top ≈ 0.058 m)
  // Beam half-angle and mounting yaw are runtime parameters (ultrasonicBeamHalfAngleDeg, ultrasonicMountYawDeg)
  // Gripper (front-mounted claw)
  gripperPivotForward: 0.15,
  gripperPivotLateral: 0.033,
  gripperJawLength: 0.075,
  packageSize: 0.05,
  // Gripper contact geometry (Phase 5), derived from the jaw meshes in robot/parts.js:
  // inner rubber-pad face 8.2 mm inside the pivot line, backstop plate face, jaw-tip hooks
  jawInnerFace: 0.0082,
  jawOuterFace: 0.003,
  jawHookStart: 0.0715, // along the jaw from its pivot
  jawHookInnerFace: 0.01625,
  backstopForward: 0.1635, // front face of the package-holder backstop (axle frame)
  // Collision footprint (rectangle in the robot frame, metres from the axle midpoint)
  footprintFront: 0.228, // jaw tips
  footprintRear: 0.075, // rear deck + motor cans
})

/**
 * HC-SR04 model. The beam is sampled with a horizontal fan of rays across the configured
 * half-angle; an obstacle counts only where its height reaches into the cone at that
 * distance. Readings below the blind zone are INVALID, beyond the range NO_ECHO.
 */
export const ULTRASONIC_MODEL = Object.freeze({
  minRangeCm: 2, // blind zone: closer echoes cannot be timed reliably
  rayStepDeg: 1, // angular spacing of the ray fan (≤ 3.5 cm gap at 2 m); one ray is always on-axis
  resolutionCm: 0.1,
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

/**
 * LDR line-sensor model. Each LDR averages the floor reflectance over a circular field of
 * view (its "spot") and converts it to a 10-bit ADC value: white → high, black → low,
 * like an LDR voltage divider read with analogRead() on A0/A1.
 */
export const LDR_MODEL = Object.freeze({
  whiteAdc: 920, // reading over the white mat (reflectance 1)
  blackAdc: 90, // reading over black tape (reflectance 0)
  spotRadius: 0.01, // radius of the sensed floor area (m)
  spotSamples: 48, // area samples per reading (uniform Vogel spiral)
})

/** Line-following controller modes. */
export const LINE_CONTROLLER_MODES = Object.freeze(['SIMPLE', 'PID'])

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
    description: 'Readings below this are treated as black (line); white reads high.' },
  ldrForwardOffset: { label: 'LDR forward offset', unit: 'm', min: 0.05, max: 0.2, step: 0.005, default: 0.125,
    description: 'Distance of both sensing points ahead of the drive axle.' },
  ldrLeftOffset: { label: 'Left LDR offset', unit: 'm', min: 0.01, max: 0.018, step: 0.001, default: 0.015,
    description: 'Left sensing point left of the centreline (10–18 mm keeps a 20 mm line between the sensors yet in view).' },
  ldrRightOffset: { label: 'Right LDR offset', unit: 'm', min: 0.01, max: 0.018, step: 0.001, default: 0.015,
    description: 'Distance of the right sensing point right of the centreline.' },
  ldrNoise: { label: 'LDR noise (σ)', unit: 'ADC', min: 0, max: 100, step: 1, default: 0,
    description: 'Gaussian measurement noise standard deviation; 0 disables noise.' },
  linePresenceLevel: { label: 'Line presence level', unit: 'ADC', min: 1, max: 1023, step: 1, default: 870,
    description: 'If either reading is below this the line is considered in view (partial coverage counts).' },
  lineBasePwm: { label: 'Line base speed', unit: 'PWM', min: 0, max: 255, step: 1, default: 150,
    description: 'Duty for both motors while following a straight line.' },
  lineSteerPwm: { label: 'Steering strength', unit: 'PWM', min: 0, max: 255, step: 1, default: 110,
    description: 'SIMPLE mode: duty added to one wheel and removed from the other when a sensor sees black.' },
  lineSearchPwm: { label: 'Search pivot speed', unit: 'PWM', min: 40, max: 255, step: 1, default: 100,
    description: 'Pivot duty while searching for a lost line.' },
  lineLossMs: { label: 'Line-loss delay', unit: 'ms', min: 50, max: 3000, step: 10, default: 300,
    description: 'The line must be out of view this long before it is declared lost (bridges gaps).' },
  lineSearchTimeoutMs: { label: 'Search timeout', unit: 'ms', min: 500, max: 20000, step: 100, default: 5000,
    description: 'Give up and stop if the line is not re-acquired within this time.' },
  pidKp: { label: 'PID Kp', unit: 'PWM', min: 0, max: 1000, step: 1, default: 260,
    description: 'PID mode: PWM differential per unit of normalised analog error.' },
  pidKi: { label: 'PID Ki', unit: 'PWM/s', min: 0, max: 500, step: 1, default: 0,
    description: 'PID mode: integral gain.' },
  pidKd: { label: 'PID Kd', unit: 'PWM·s', min: 0, max: 100, step: 0.5, default: 12,
    description: 'PID mode: derivative gain.' },
  obstacleThresholdCm: { label: 'Obstacle stop distance', unit: 'cm', min: 2, max: 100, step: 1, default: 15,
    description: 'Stop when an echo is closer than this.' },
  obstacleClearCm: { label: 'Obstacle clear distance', unit: 'cm', min: 3, max: 150, step: 1, default: 20,
    description: 'Resume once the echo is at least this far (hysteresis).' },
  ultrasonicRangeCm: { label: 'Ultrasonic range', unit: 'cm', min: 20, max: 400, step: 5, default: 200,
    description: 'Maximum echo distance; beyond this the sensor reports no echo.' },
  ultrasonicBeamHalfAngleDeg: { label: 'Ultrasonic beam half-angle', unit: '°', min: 2, max: 30, step: 1, default: 15,
    description: 'Half-angle of the detection cone (HC-SR04 ≈ 15°, i.e. a 30° beam).' },
  ultrasonicMountYawDeg: { label: 'Ultrasonic mount yaw', unit: '°', min: -45, max: 45, step: 1, default: 0,
    description: 'Sensor aim relative to the robot heading (positive = left).' },
  ultrasonicIntervalMs: { label: 'Ultrasonic interval', unit: 'ms', min: 20, max: 200, step: 5, default: 60,
    description: 'Measurement cycle (HC-SR04 datasheet recommends ≥ 60 ms).' },
  ultrasonicNoiseCm: { label: 'Ultrasonic noise (σ)', unit: 'cm', min: 0, max: 5, step: 0.1, default: 0,
    description: 'Gaussian distance noise; 0 = deterministic.' },
  obstacleClearSamples: { label: 'Clear confirmations', unit: 'samples', min: 1, max: 10, step: 1, default: 3,
    description: 'Consecutive valid readings at/over the clear distance needed to release an obstacle stop.' },
  sensorFaultSamples: { label: 'Fault confirmations', unit: 'samples', min: 1, max: 10, step: 1, default: 2,
    description: 'Consecutive invalid/failed readings that raise SENSOR_FAULT.' },
  navStandoffCm: { label: 'Navigation stand-off', unit: 'cm', min: 21, max: 100, step: 1, default: 30,
    description: 'Navigation stops this far from an obstacle on its route (before the safety stop) to decide whether to wait or re-route.' },
  navBlockTimeoutMs: { label: 'Blocked-route timeout', unit: 'ms', min: 1000, max: 60000, step: 500, default: 8000,
    description: 'An obstacle on the route this long marks the segment unavailable and triggers re-planning.' },
  navTurnPwm: { label: 'Navigation turn speed', unit: 'PWM', min: 60, max: 255, step: 1, default: 110,
    description: 'Pivot duty for junction turns and U-turns.' },
  navStationDwellMs: { label: 'Station dwell', unit: 'ms', min: 0, max: 10000, step: 100, default: 1500,
    description: 'Mission pause at each intermediate station (pickup/delivery mechanics arrive in Phase 5).' },
  navRecoveryTimeoutMs: { label: 'Recovery timeout', unit: 'ms', min: 2000, max: 60000, step: 500, default: 20000,
    description: 'A recovery (U-turn and return) must reach a known node within this time or navigation fails.' },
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
  robotMassKg: { label: 'Robot mass', unit: 'kg', min: 0.2, max: 3, step: 0.05, default: 0.55,
    description: 'Unladen robot mass; a payload scales acceleration and braking by m / (m + payload).' },
  payloadCapacityKg: { label: 'Payload capacity', unit: 'kg', min: 0, max: 2, step: 0.01, default: 0.25,
    description: 'Structural payload limit. The usable limit is also capped by grip force and the safe stop distance.' },
  gripperForceN: { label: 'Grip force', unit: 'N', min: 0.5, max: 20, step: 0.1, default: 3,
    description: 'Clamping force of each jaw once it stalls on a package (SG90 holding torque through the linkage).' },
  pickupRetries: { label: 'Pickup retries', unit: 'tries', min: 0, max: 5, step: 1, default: 2,
    description: 'Extra pickup attempts after a failed grasp before the pickup is declared failed.' },
  pickupApproachPwm: { label: 'Docking speed', unit: 'PWM', min: 40, max: 200, step: 1, default: 90,
    description: 'Maximum duty while positioning at a pickup or delivery station.' },
  packageHandlingTimeoutMs: { label: 'Handling timeout', unit: 'ms', min: 2000, max: 60000, step: 500, default: 15000,
    description: 'One pickup attempt or delivery must finish within this time (e.g. jaws jammed). A safety hold pauses it: the robot waits, as in Phase 3.' },
  deliveryBackoffCm: { label: 'Delivery back-off', unit: 'cm', min: 8, max: 30, step: 1, default: 10,
    description: 'How far the robot reverses after releasing a package, so the jaws clear it before turning.' },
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

/**
 * Smallest safe obstacle stop distance (cm) for a configuration: braking distance from top
 * speed (v²/2a), plus the distance covered during one ultrasonic cycle (worst-case reading
 * age), plus how far the gripper jaws stick out ahead of the sensor face.
 */
export function requiredStopDistanceCm(config) {
  const v = config.maxSpeed
  const braking = (v * v) / (2 * config.motorDeceleration)
  const latency = v * (config.ultrasonicIntervalMs / 1000)
  const overhang = ROBOT_DIMENSIONS.footprintFront - ROBOT_DIMENSIONS.ultrasonicForwardOffset
  return (braking + latency + overhang) * 100
}

/**
 * Distance (cm) at which navigation stops for an obstacle on its route: the configured
 * stand-off, but always beyond the safety layer's resume distance so navigation decides
 * (wait / re-route) before the obstacle safety stop engages.
 */
export function effectiveStandoffCm(config) {
  return Math.max(config.navStandoffCm, config.obstacleClearCm + 5)
}

/** Gravity (m/s²) and the rubber-pad friction coefficient of the gripper jaws. */
export const GRAVITY = 9.81
export const JAW_FRICTION = 0.8

/** Acceleration and braking scale with total moving mass (same motor force, more mass). */
export function payloadAccelerationFactor(config, payloadKg) {
  return config.robotMassKg / (config.robotMassKg + Math.max(0, payloadKg))
}

/**
 * Heaviest payload (kg) the robot may carry with this configuration: the structural
 * capacity, what two friction-loaded jaws can hold (2·μ·F / g), and the mass at which
 * braking from top speed would no longer fit inside the obstacle stop distance.
 */
export function maxPayloadKg(config) {
  const grip = (2 * JAW_FRICTION * config.gripperForceN) / GRAVITY
  const v = config.maxSpeed
  const latency = v * (config.ultrasonicIntervalMs / 1000)
  const overhang = ROBOT_DIMENSIONS.footprintFront - ROBOT_DIMENSIONS.ultrasonicForwardOffset
  const brakingBudget = config.obstacleThresholdCm / 100 - latency - overhang
  // braking = v² / (2·decel·M/(M+m)) ≤ budget  →  m ≤ M·(2·decel·budget / v² − 1)
  const braking = brakingBudget > 0 ? config.robotMassKg * ((2 * config.motorDeceleration * brakingBudget) / (v * v) - 1) : 0
  return Math.max(0, Math.min(config.payloadCapacityKg, grip, braking))
}

/** Checks constraints between parameters that individual ranges cannot express. */
export function validateRelations(config) {
  if (!(config.obstacleClearCm > config.obstacleThresholdCm)) {
    throw new Error(`obstacleClearCm (${config.obstacleClearCm}) must be greater than obstacleThresholdCm `
      + `(${config.obstacleThresholdCm}) so stop/resume has hysteresis`)
  }
  if (!(config.ultrasonicRangeCm > config.obstacleClearCm)) {
    throw new Error(`ultrasonicRangeCm (${config.ultrasonicRangeCm}) must exceed obstacleClearCm `
      + `(${config.obstacleClearCm}); otherwise obstacles inside the stop zone read as "no echo"`)
  }
  const needed = requiredStopDistanceCm(config)
  if (config.obstacleThresholdCm < needed) {
    throw new Error(`obstacleThresholdCm (${config.obstacleThresholdCm} cm) is below the stop distance needed `
      + `(${needed.toFixed(1)} cm: braking at maxSpeed ${config.maxSpeed} m/s + sensor latency + jaw overhang)`)
  }
  if (!(config.linePresenceLevel > config.ldrThreshold)) {
    throw new Error(`linePresenceLevel (${config.linePresenceLevel}) must be greater than ldrThreshold `
      + `(${config.ldrThreshold})`)
  }
  if (!(config.gripperClosedDeg > config.gripperOpenDeg)) {
    throw new Error(`gripperClosedDeg (${config.gripperClosedDeg}) must be greater than gripperOpenDeg `
      + `(${config.gripperOpenDeg})`)
  }
  return config
}

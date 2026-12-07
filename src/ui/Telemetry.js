/**
 * Builds immutable telemetry snapshots from the simulation state.
 *
 * The snapshot is the single source the dashboard renders from, and is shaped so that the
 * future Arduino adapter can produce the same structure from serial frames
 * (S:STATE / D:left,right,distance).
 */

import { isLineInView } from '../robot/LineFollower.js'

const RAD_TO_DEG = 180 / Math.PI

function gripperState(gripper) {
  return gripper.state
}

function motorTelemetry(motor, wheelRadius) {
  return {
    pwm: motor.command,
    speed: motor.velocity,
    rpm: (motor.velocity / wheelRadius / (2 * Math.PI)) * 60,
  }
}

function markerTelemetry(line, config) {
  const detector = line.marker
  const state = detector.detected ? 'DETECTED' : detector.candidate ? 'CANDIDATE' : 'IDLE'
  return Object.freeze({ state, progressMs: detector.progressMs, dwellMs: config.deliveryMarkerMs, count: line.markerEvents })
}

/** Line-sensor / line-follower telemetry, or null when there is no line system. */
function lineTelemetry(line, config) {
  if (!line) return null
  const reading = line.latest
  const sensor = (s) => (s ? Object.freeze({ raw: s.raw, black: s.black }) : null)
  const lineDetected = reading ? isLineInView(reading, config) : false
  const following = line.follower.status !== 'DISABLED'
  return Object.freeze({
    left: sensor(reading?.left),
    right: sensor(reading?.right),
    threshold: config.ldrThreshold,
    presenceLevel: config.linePresenceLevel,
    lineDetected,
    error: following && line.lastCommand ? line.lastCommand.error : null,
    status: line.follower.status,
    controllerMode: line.controllerMode,
    marker: markerTelemetry(line, config),
  })
}

/** Ultrasonic / safety telemetry, or null when there is no safety system. */
function safetyTelemetry(safety, arbiter, config) {
  if (!safety) return null
  const r = safety.latest
  return Object.freeze({
    state: safety.state,
    obstacleState: safety.obstacle.state,
    ultrasonic: Object.freeze({ status: r?.status ?? null, distanceCm: r?.distanceCm ?? null, hitId: r?.hitId ?? null }),
    thresholds: Object.freeze({ stopCm: config.obstacleThresholdCm, clearCm: config.obstacleClearCm, rangeCm: config.ultrasonicRangeCm }),
    estop: Object.freeze({ latched: safety.estop.latched, reason: safety.estop.reason, rejected: safety.estop.rejectedCount }),
    controlSource: arbiter?.mode ?? null,
    blockedBy: arbiter?.blockedBy ?? null,
    sensorFault: safety.ultrasonic.fault,
    lastEvent: safety.lastEvent,
  })
}

/**
 * @param {{robot: object, sim: object, mode: string, fps?: number, line?: object,
 *          safety?: object, arbiter?: object}} source
 */
export function createTelemetrySnapshot({
  robot, sim, mode, fps = 0, line = null, safety = null, arbiter = null, navigation = null, packages = null, telemetry = null,
}) {
  const { pose, body, config } = robot
  const heading = ((pose.theta * RAD_TO_DEG) % 360 + 360) % 360
  return Object.freeze({
    time: sim.simTime,
    paused: sim.paused,
    mode,
    fps,
    pose: Object.freeze({ x: pose.x, y: pose.y, headingDeg: heading }),
    velocity: Object.freeze({ linear: body.v, angularDeg: body.omega * RAD_TO_DEG }),
    odometer: robot.odometer,
    motors: Object.freeze({
      left: Object.freeze(motorTelemetry(robot.motors.left, config.wheelRadius)),
      right: Object.freeze(motorTelemetry(robot.motors.right, config.wheelRadius)),
    }),
    gripper: Object.freeze({
      angle: robot.gripper.servo.angle,
      target: robot.gripper.servo.target,
      state: gripperState(robot.gripper),
    }),
    line: lineTelemetry(line, config),
    safety: safetyTelemetry(safety, arbiter, config),
    navigation: navigation ? navigation.snapshot : null,
    packages: packages ? packages.snapshot : null,
    arduinoLink: telemetry ? telemetry.snapshot : null,
  })
}

/**
 * Builds immutable telemetry snapshots from the simulation state.
 *
 * The snapshot is the single source the dashboard renders from, and is shaped so that the
 * future Arduino adapter can produce the same structure from serial frames
 * (S:STATE / D:left,right,distance).
 */

const RAD_TO_DEG = 180 / Math.PI

function gripperState(gripper) {
  if (gripper.isClosed) return 'CLOSED'
  if (gripper.isOpen) return 'OPEN'
  return gripper.isCommandedClosed ? 'CLOSING' : 'OPENING'
}

function motorTelemetry(motor, wheelRadius) {
  return {
    pwm: motor.command,
    speed: motor.velocity,
    rpm: (motor.velocity / wheelRadius / (2 * Math.PI)) * 60,
  }
}

/**
 * @param {{robot: object, sim: object, mode: string, fps?: number}} source
 */
export function createTelemetrySnapshot({ robot, sim, mode, fps = 0 }) {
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
  })
}

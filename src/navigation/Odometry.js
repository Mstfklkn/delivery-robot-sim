/**
 * Wheel odometry from the drive wheels' rotation (the simulated equivalent of wheel
 * encoders): distance travelled by the axle midpoint and accumulated heading change.
 * Navigation uses it — not the simulator's ground-truth pose — to know how far along the
 * current edge the robot is and how far it has rotated during a turn.
 *
 * Note: the physical robot's TT gear motors have no encoders; see
 * docs/TINKERCAD_AUTONOMY_ROADMAP.md for the timing-based equivalent.
 */
export class Odometry {
  /** @param {import('../robot/Robot.js').Robot} robot */
  constructor(robot) {
    this.robot = robot
    this.reset()
  }

  reset() {
    this.lastLeft = this.robot.motors.left.wheelAngle
    this.lastRight = this.robot.motors.right.wheelAngle
    this.distance = 0 // signed axle travel (m)
    this.heading = 0 // accumulated rotation (rad, CCW positive)
  }

  /** Integrates the wheel rotation since the previous call. */
  update() {
    const { left, right } = this.robot.motors
    const r = this.robot.config.wheelRadius
    const dl = (left.wheelAngle - this.lastLeft) * r
    const dr = (right.wheelAngle - this.lastRight) * r
    this.lastLeft = left.wheelAngle
    this.lastRight = right.wheelAngle
    this.distance += (dl + dr) / 2
    this.heading += (dr - dl) / this.robot.config.wheelBase
  }
}

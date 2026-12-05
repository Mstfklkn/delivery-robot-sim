/**
 * Headless robot model: drive motors, gripper servo and pose.
 *
 * This class owns the physical state and is rendering-agnostic (it can run in Node for
 * tests). The 3D meshes live in RobotModel, which reads this state every frame.
 */
import { MotorDriver, motorParamsFromConfig } from './Motors.js'
import { Gripper } from './Gripper.js'
import { stepDifferentialDrive } from '../simulation/Physics.js'

function validatePose(pose) {
  const ok = pose && ['x', 'y', 'theta'].every((k) => typeof pose[k] === 'number' && Number.isFinite(pose[k]))
  if (!ok) throw new Error(`Invalid pose ${JSON.stringify(pose)}: expected finite {x, y, theta}`)
  return Object.freeze({ x: pose.x, y: pose.y, theta: pose.theta })
}

export class Robot {
  /**
   * @param {object} config - validated simulation config (see Constants.DEFAULT_CONFIG)
   * @param {{x:number,y:number,theta:number}} initialPose - metres / radians
   */
  constructor(config, initialPose) {
    this.config = config
    this.motors = new MotorDriver(motorParamsFromConfig(config))
    this.gripper = new Gripper(config)
    this.pose = validatePose(initialPose)
    this.body = Object.freeze({ v: 0, omega: 0 })
    this.odometer = 0 // total distance travelled by the axle midpoint (m)
    this.collisionCheck = null
    this.contact = null // id of the obstacle the robot is pressed against, if any
    this.payloadKg = 0 // mass of a carried package (Phase 5)
  }

  /**
   * Sets the carried payload mass (kg). Acceleration and braking scale with the total mass;
   * the motion state (wheel speeds) is kept.
   */
  setPayloadMass(kg) {
    if (typeof kg !== 'number' || !Number.isFinite(kg) || kg < 0) {
      throw new Error(`Payload mass must be a non-negative number (got ${String(kg)})`)
    }
    this.payloadKg = kg
    this.motors.configure(motorParamsFromConfig(this.config, kg))
  }

  /**
   * Installs a collision test: (pose) => { id, depth } | null. A step is rejected (and the
   * wheels stall) if it would create contact or increase the penetration depth of an
   * existing contact; moving out of contact is always allowed.
   */
  setCollisionCheck(check) {
    this.collisionCheck = check
  }

  /** Applies a new (already validated) configuration without resetting motion state. */
  applyConfig(config) {
    this.config = config
    this.motors.configure(motorParamsFromConfig(config, this.payloadKg))
    this.gripper.applyConfig(config)
  }

  /** Advances the physical state by one fixed time step. */
  update(dt) {
    const leftStart = this.motors.left.velocity
    const rightStart = this.motors.right.velocity
    this.motors.update(dt)
    this.gripper.update(dt)
    // Mean wheel speed over the step (speeds ramp linearly within a step), consistent with
    // the trapezoidal wheel-angle integration in DCMotor
    const { pose, v, omega } = stepDifferentialDrive(
      this.pose,
      (leftStart + this.motors.left.velocity) / 2,
      (rightStart + this.motors.right.velocity) / 2,
      this.config.wheelBase,
      dt,
    )
    if (this.collisionCheck) {
      const hit = this.collisionCheck(pose)
      const current = hit ? this.collisionCheck(this.pose) : null
      if (hit && (!current || hit.depth > current.depth + 1e-9)) {
        this.contact = hit.id
        this.motors.stall()
        this.body = Object.freeze({ v: 0, omega: 0 })
        return
      }
      this.contact = hit ? hit.id : null
    }
    this.pose = Object.freeze(pose)
    this.body = Object.freeze({ v, omega })
    this.odometer += Math.abs(v) * dt
  }

  /** Teleports the robot (used for reset only) and brings everything to rest. */
  resetPose(pose) {
    this.pose = validatePose(pose)
    this.body = Object.freeze({ v: 0, omega: 0 })
    this.odometer = 0
    this.contact = null
    this.motors.reset()
    this.gripper.reset()
  }

  get isMoving() {
    return Math.abs(this.motors.left.velocity) > 1e-6 || Math.abs(this.motors.right.velocity) > 1e-6
  }
}

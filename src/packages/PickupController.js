/**
 * Pickup procedure at a pickup station (runs after navigation has stopped on the pad):
 *
 *   CHECKING     package exists, is AVAILABLE at this station, fits the gripper and the
 *                carrying capacity, and the robot is not already carrying one
 *   PREPARING    open the jaws first if they are not open (e.g. frozen by an E-stop)
 *   POSITIONING  straight move to a stand-off in front of the package
 *   ALIGNING     pivot so the jaw axis points at the package centre (limited correction)
 *   OPENING      open the jaws
 *   DOCKING      creep forward until the package sits just in front of the backstop
 *   CLOSING      close the jaws; they square up the package and stall on it
 *   VERIFYING    jaws stalled on the package, between the pads, grip holds its weight
 *   SECURED      package GRABBED → CARRIED (rigid attachment), payload mass applied
 *
 * A failed attempt (misaligned, jammed, nothing gripped, timed out) opens the jaws, backs off
 * and retries up to pickupRetries times; then the package is marked FAILED (operator check)
 * and the pickup is FAILED. The package is never CARRIED unless the grip was verified.
 * Station positioning uses the package's registered position and the robot's pose (the
 * robot has no sensor that sees a package this close; see the README).
 */
import { PACKAGE_STATES as P } from './Package.js'
import { packageInRobotFrame, GRIP_HEIGHT, jawHalfGap } from './GraspModel.js'
import { StationMotion } from './StationMotion.js'
import { ROBOT_DIMENSIONS as D, maxPayloadKg } from '../utils/Constants.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export const PICKUP_PHASE = Object.freeze({
  IDLE: 'IDLE', CHECKING: 'CHECKING', PREPARING: 'PREPARING', POSITIONING: 'POSITIONING', ALIGNING: 'ALIGNING', OPENING: 'OPENING',
  DOCKING: 'DOCKING', CLOSING: 'CLOSING', VERIFYING: 'VERIFYING', RETREATING: 'RETREATING',
  SECURED: 'SECURED', FAILED: 'FAILED', ABORTED: 'ABORTED',
})
const PH = PICKUP_PHASE
const STOP = Object.freeze({ left: 0, right: 0 })
const JAW_TIP = D.gripperPivotForward + D.gripperJawLength
const STANDOFF = 0.02 // m between the jaw tips and the package before docking
const DOCK_GAP = 0.004 // m between the backstop and the package once docked
const MAX_REACH = 0.45 // m: farther than this the package is not "at" the robot
const MAX_ALIGN = (8 * Math.PI) / 180 // larger heading corrections would leave the line
const ALIGN_DEADBAND = (0.3 * Math.PI) / 180

export class PickupController {
  /**
   * @param {{robot, registry, grasp: import('./GraspModel.js').GraspModel, odometry, logger, carrierId: string}} deps
   */
  constructor({ robot, registry, grasp, odometry, logger, carrierId }) {
    Object.assign(this, { robot, registry, grasp, odometry, logger, carrierId })
    this.motion = new StationMotion()
    this.reset()
  }

  reset() {
    this.phase = PH.IDLE
    this.packageId = null
    this.stationId = null
    this.attempt = 0
    this.failures = []
    this.reason = null
    this.elapsedMs = 0
    this.motion.stop()
  }

  get active() {
    return ![PH.IDLE, PH.SECURED, PH.FAILED, PH.ABORTED].includes(this.phase)
  }

  log(level, message) {
    this.logger.log(level, CAT.GRIPPER, message)
  }

  /** Reasons a pickup cannot even be attempted (not retryable). @returns {string|null} */
  precheck(packageId, stationId, config) {
    const carried = this.registry.carriedBy(this.carrierId)
    if (carried) return `already carrying ${carried.id}`
    const pkg = this.registry.get(packageId)
    if (!pkg) return `package ${packageId} is missing`
    if (pkg.state !== P.AVAILABLE) return `package ${packageId} is ${pkg.state}`
    if (pkg.origin && pkg.origin !== stationId) return `package ${packageId} waits at ${pkg.origin}, not ${stationId}`
    const geo = packageInRobotFrame(this.robot.pose, pkg, pkg)
    if (Math.hypot(geo.cx, geo.cy) > MAX_REACH || geo.cx < D.backstopForward) return `package ${packageId} is not at the pickup position`
    const limit = maxPayloadKg(config)
    if (pkg.mass > limit) return `package ${packageId} (${pkg.mass} kg) exceeds the carrying capacity (${limit.toFixed(2)} kg)`
    if (pkg.height < GRIP_HEIGHT.min || pkg.height > GRIP_HEIGHT.max) return `package ${packageId} height ${pkg.height} m does not fit the gripper`
    if (pkg.width / 2 >= jawHalfGap(this.grasp.maxYaw, D.backstopForward)) return `package ${packageId} is wider than the open jaws`
    return null
  }

  /** @returns {boolean} false if the pickup was refused at once (see this.reason) */
  start(packageId, stationId, config) {
    this.reset()
    this.packageId = packageId
    this.stationId = stationId
    this.phase = PH.CHECKING
    this.odometry.reset()
    const refusal = this.precheck(packageId, stationId, config)
    if (refusal) {
      this.finishFailed(refusal, { markPackage: false })
      return false
    }
    this.registry.transition(packageId, P.APPROACHING)
    this.log('info', `Pickup of ${packageId} at ${stationId}: package available — positioning`)
    this.beginAttempt()
    return true
  }

  geometry() {
    const pkg = this.registry.get(this.packageId)
    return pkg ? packageInRobotFrame(this.robot.pose, this.registry.worldPose(pkg), pkg) : null
  }

  beginAttempt() {
    this.attempt += 1
    this.elapsedMs = 0
    if (!this.robot.gripper.isOpen) {
      this.robot.gripper.open()
      this.phase = PH.PREPARING
      return
    }
    this.position()
  }

  position() {
    const geo = this.geometry()
    this.motion.straight(this.odometry, geo.xNear - (JAW_TIP + STANDOFF))
    this.phase = PH.POSITIONING
  }

  /** One control sample. @returns {{left:number,right:number}} wheel PWM request */
  update(dtMs, config) {
    if (!this.active) return STOP
    this.odometry.update()
    this.elapsedMs += dtMs
    if (!this.registry.get(this.packageId)) return this.finishFailed(`package ${this.packageId} disappeared`, { markPackage: false })
    if (this.elapsedMs > config.packageHandlingTimeoutMs) {
      // A retreat that cannot complete ends the pickup; anything else is one failed attempt
      if (this.phase === PH.RETREATING) return this.finishFailed('could not back away from the package', { markPackage: true })
      return this.attemptFailed(`timed out while ${this.phase}`, config)
    }
    const gripper = this.robot.gripper
    switch (this.phase) {
      case PH.PREPARING:
        if (gripper.isOpen) this.position()
        return STOP
      case PH.POSITIONING: return this.move(config, () => this.align(config))
      case PH.ALIGNING: return this.move(config, () => {
        gripper.open()
        this.phase = PH.OPENING
      })
      case PH.OPENING:
        if (gripper.isOpen) this.dock()
        return STOP
      case PH.DOCKING:
        if (this.robot.contact === this.packageId) return this.attemptFailed('jaws jammed against the package (misaligned)', config)
        return this.move(config, () => {
          gripper.close()
          this.phase = PH.CLOSING
        })
      case PH.CLOSING:
        if (gripper.isHolding || gripper.isClosed) this.phase = PH.VERIFYING
        return STOP
      case PH.VERIFYING: return this.verify(config)
      case PH.RETREATING: return this.move(config, () => {
        if (gripper.isOpen) this.beginAttempt()
      })
      default: return STOP
    }
  }

  move(config, onDone) {
    const result = this.motion.update(this.odometry, this.robot, config)
    if (result.done) {
      onDone()
      return STOP
    }
    return result.command
  }

  align(config) {
    const geo = this.geometry()
    const bearing = Math.atan2(geo.cy, geo.cx)
    if (Math.abs(bearing) > MAX_ALIGN) {
      return this.attemptFailed(`package ${(bearing * 180 / Math.PI).toFixed(1)}° off the gripper axis (limit ±8°)`, config)
    }
    this.phase = PH.ALIGNING
    if (Math.abs(bearing) > ALIGN_DEADBAND) this.motion.pivot(this.odometry, bearing)
    else this.motion.stop()
    return STOP
  }

  dock() {
    const geo = this.geometry()
    this.motion.straight(this.odometry, geo.xNear - (D.backstopForward + DOCK_GAP))
    this.phase = PH.DOCKING
  }

  verify(config) {
    const grip = this.grasp.verifyGrip(this.packageId)
    if (!grip.ok) return this.attemptFailed(grip.reason, config)
    this.registry.transition(this.packageId, P.GRABBED)
    this.registry.attach(this.packageId, this.carrierId)
    const pkg = this.registry.get(this.packageId)
    this.robot.setPayloadMass(pkg.mass)
    this.phase = PH.SECURED
    this.log('info', `Pickup: ${this.packageId} secured (grip ${grip.forceN.toFixed(1)} N, attempt ${this.attempt}) — payload ${pkg.mass} kg`)
    return STOP
  }

  /** A retryable failure: open, back off to the stand-off and try again (or give up). */
  attemptFailed(reason, config) {
    this.failures = [...this.failures, Object.freeze({ attempt: this.attempt, reason })]
    this.log('warn', `Pickup attempt ${this.attempt} failed: ${reason}`)
    this.robot.gripper.open()
    if (this.attempt > config.pickupRetries) {
      return this.finishFailed(`pickup failed after ${this.attempt} attempt(s): ${reason}`, { markPackage: true })
    }
    const geo = this.geometry()
    this.motion.straight(this.odometry, Math.min(0, geo.xNear - (JAW_TIP + STANDOFF)))
    this.phase = PH.RETREATING
    this.elapsedMs = 0
    return STOP
  }

  finishFailed(reason, { markPackage }) {
    this.motion.stop()
    this.reason = reason
    this.phase = PH.FAILED
    const pkg = this.registry.get(this.packageId)
    if (markPackage && pkg?.state === P.APPROACHING) this.registry.transition(pkg.id, P.FAILED, { failure: reason })
    this.log('error', `Pickup failed: ${reason}`)
    return STOP
  }

  /**
   * Interrupted: the package was not secured, so it stays where it is. After an operator stop
   * the jaws let go of it; under an E-stop they stay frozen (the E-stop policy) and the next
   * attempt opens them first.
   */
  abort(reason, { openJaws = true } = {}) {
    if (!this.active) return
    this.motion.stop()
    if (openJaws) this.robot.gripper.open()
    const pkg = this.registry.get(this.packageId)
    if (pkg?.state === P.APPROACHING) this.registry.transition(pkg.id, P.AVAILABLE)
    this.phase = PH.ABORTED
    this.reason = reason
    this.log('warn', `Pickup of ${this.packageId} aborted (${reason}) — package not secured`)
  }

  get snapshot() {
    return Object.freeze({
      phase: this.phase, packageId: this.packageId, attempt: this.attempt, failures: this.failures, reason: this.reason,
    })
  }
}

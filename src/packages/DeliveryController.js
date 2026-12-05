/**
 * Delivery procedure at the destination station (after navigation stopped on the pad):
 *
 *   CHECKING     the robot is at the package's destination, carries the expected package
 *                and still holds it; the station has a delivery surface
 *   ALIGNING     pivot so the carried package lies on the zone's centre line (the line
 *                follower may stop on the pad a few degrees off; corrections ≤ 12°)
 *   POSITIONING  straight move so the package centre is over the station's drop point;
 *                the package must then lie completely inside the delivery zone
 *   RELEASING    open the jaws; the package is released where it is (rests on the floor)
 *   VERIFYING    no longer attached, jaws not holding, footprint inside the zone
 *                → DELIVERED (otherwise FAILED), payload mass removed
 *   BACKING_OFF  reverse deliveryBackoffCm so the jaws clear the package
 *   CLOSING      close the (empty) jaws for travel → DONE
 *
 * Reaching the station is never enough: a package is DELIVERED only after the release has
 * been verified. Refusals before RELEASING keep the package safely attached.
 */
import { PACKAGE_STATES as P } from './Package.js'
import { packageInsideZone } from './layouts.js'
import { StationMotion } from './StationMotion.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export const DELIVERY_PHASE = Object.freeze({
  IDLE: 'IDLE', CHECKING: 'CHECKING', ALIGNING: 'ALIGNING', POSITIONING: 'POSITIONING', RELEASING: 'RELEASING', VERIFYING: 'VERIFYING',
  BACKING_OFF: 'BACKING_OFF', CLOSING: 'CLOSING', DONE: 'DONE', FAILED: 'FAILED', ABORTED: 'ABORTED',
})
const PH = DELIVERY_PHASE
const STOP = Object.freeze({ left: 0, right: 0 })
const MAX_POSITIONING = 0.15 // m: a larger correction means the robot is not at the drop point
const MAX_ALIGN = (12 * Math.PI) / 180

const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a))

export class DeliveryController {
  /**
   * @param {{robot, registry, odometry, logger, carrierId: string, dropZones: object,
   *          zoneOccupant?: (stationId: string, exceptId: string) => string|null}} deps
   */
  constructor({ robot, registry, odometry, logger, carrierId, dropZones, zoneOccupant = () => null }) {
    Object.assign(this, { robot, registry, odometry, logger, carrierId, dropZones, zoneOccupant })
    this.motion = new StationMotion()
    this.reset()
  }

  reset() {
    this.phase = PH.IDLE
    this.packageId = null
    this.stationId = null
    this.reason = null
    this.elapsedMs = 0
    this.confirmed = false
    this.motion.stop()
  }

  get active() {
    return ![PH.IDLE, PH.DONE, PH.FAILED, PH.ABORTED].includes(this.phase)
  }

  log(level, message) {
    this.logger.log(level, CAT.GRIPPER, message)
  }

  /** Reasons not to release here. @returns {string|null} */
  precheck(packageId, stationId) {
    const carried = this.registry.carriedBy(this.carrierId)
    if (!carried) return 'the robot is not carrying a package'
    if (carried.id !== packageId) return `carrying ${carried.id}, expected ${packageId}`
    if (carried.destination !== stationId) return `wrong destination: ${packageId} goes to ${carried.destination}, robot is at ${stationId}`
    if (!this.robot.gripper.isHolding) return `grip on ${packageId} lost`
    if (!this.dropZones[stationId]) return `${stationId} has no delivery surface`
    return null
  }

  start(packageId, stationId) {
    this.reset()
    this.packageId = packageId
    this.stationId = stationId
    this.phase = PH.CHECKING
    this.odometry.reset()
    const refusal = this.precheck(packageId, stationId)
    if (refusal) {
      this.fail(refusal)
      return false
    }
    const zone = this.dropZones[stationId]
    const { attachment } = this.registry.get(packageId)
    const { x, y, theta } = this.robot.pose
    // Heading that puts the package (attachment.dx ahead of the axle) on the zone centre line
    const across = (y - zone.drop.y) * Math.cos(zone.theta) - (x - zone.drop.x) * Math.sin(zone.theta)
    const ratio = -(across + attachment.dy) / attachment.dx
    const heading = Math.abs(ratio) < 1 ? zone.theta + Math.asin(ratio) : null
    const turn = heading === null ? Infinity : wrap(heading - theta)
    if (Math.abs(turn) > MAX_ALIGN) {
      this.fail(`cannot align ${packageId} with the ${zone.label} zone (${(turn * 180 / Math.PI).toFixed(0)}° needed)`)
      return false
    }
    this.motion.pivot(this.odometry, turn)
    this.phase = PH.ALIGNING
    this.log('info', `Delivery of ${packageId} at ${stationId}: destination confirmed — aligning over the drop point`)
    return true
  }

  /** After aligning: straight move until the package centre is level with the drop point. */
  position() {
    const zone = this.dropZones[this.stationId]
    const pose = this.registry.worldPose(this.registry.get(this.packageId))
    const { theta } = this.robot.pose
    const ax = Math.cos(zone.theta)
    const ay = Math.sin(zone.theta)
    const along = Math.cos(theta) * ax + Math.sin(theta) * ay
    const move = -((pose.x - zone.drop.x) * ax + (pose.y - zone.drop.y) * ay) / along
    if (Math.abs(move) > MAX_POSITIONING) return this.fail(`drop point ${(move * 100).toFixed(0)} cm away — not at the delivery position`)
    this.motion.straight(this.odometry, move)
    this.phase = PH.POSITIONING
    return STOP
  }

  update(dtMs, config) {
    if (!this.active) return STOP
    this.odometry.update()
    this.elapsedMs += dtMs
    if (this.elapsedMs > config.packageHandlingTimeoutMs) {
      return this.fail(`timed out while ${this.phase}${this.confirmed ? ` (${this.packageId} was already delivered)` : ''}`)
    }
    const gripper = this.robot.gripper
    switch (this.phase) {
      case PH.ALIGNING: return this.move(config, () => this.position())
      case PH.POSITIONING: return this.move(config, () => this.release())
      case PH.RELEASING: {
        const pkg = this.registry.get(this.packageId)
        if (pkg && !pkg.attachment && !gripper.isHolding) this.phase = PH.VERIFYING
        return STOP
      }
      case PH.VERIFYING: return this.verify(config)
      case PH.BACKING_OFF: return this.move(config, () => {
        gripper.close()
        this.phase = PH.CLOSING
      })
      case PH.CLOSING:
        if (gripper.isClosed) {
          this.phase = PH.DONE
          this.log('info', `Delivery of ${this.packageId} complete — jaws clear`)
        }
        return STOP
      default: return STOP
    }
  }

  move(config, onDone) {
    const result = this.motion.update(this.odometry, this.robot, config)
    if (!result.done) return result.command
    onDone()
    return STOP
  }

  release() {
    const pkg = this.registry.get(this.packageId)
    const zone = this.dropZones[this.stationId]
    if (!packageInsideZone(this.registry.worldPose(pkg), pkg, zone)) {
      return this.fail(`${this.packageId} would land outside the ${zone.label} zone — not released`)
    }
    const occupant = this.zoneOccupant(this.stationId, this.packageId)
    if (occupant) return this.fail(`the ${zone.label} zone is occupied by ${occupant} — not released`)
    this.robot.gripper.open()
    this.phase = PH.RELEASING
    return STOP
  }

  verify(config) {
    const pkg = this.registry.get(this.packageId)
    const zone = this.dropZones[this.stationId]
    this.robot.setPayloadMass(0)
    if (!pkg || pkg.attachment || this.robot.gripper.isHolding || !packageInsideZone(pkg, pkg, zone)) {
      const reason = `${this.packageId} release could not be verified inside the ${zone.label} zone`
      if (pkg && !pkg.attachment) this.registry.transition(pkg.id, P.FAILED, { failure: reason })
      return this.fail(reason)
    }
    this.registry.transition(pkg.id, P.DELIVERED)
    this.confirmed = true
    this.log('info', `Delivery confirmed: ${pkg.id} released inside the ${zone.label} zone`)
    this.motion.straight(this.odometry, -config.deliveryBackoffCm / 100)
    this.phase = PH.BACKING_OFF
    return STOP
  }

  fail(reason) {
    this.motion.stop()
    this.reason = reason
    this.phase = PH.FAILED
    this.log('error', `Delivery failed: ${reason}`)
    return STOP
  }

  /** Interrupted: an attached package stays attached; a released one is verified now. */
  abort(reason, config) {
    if (!this.active) return
    this.motion.stop()
    const pkg = this.registry.get(this.packageId)
    if (pkg && !pkg.attachment && pkg.state === P.CARRIED) this.verify(config)
    this.phase = PH.ABORTED
    this.reason = reason
    this.log('warn', `Delivery of ${this.packageId} aborted (${reason})`)
  }

  get snapshot() {
    return Object.freeze({ phase: this.phase, packageId: this.packageId, confirmed: this.confirmed, reason: this.reason })
  }
}

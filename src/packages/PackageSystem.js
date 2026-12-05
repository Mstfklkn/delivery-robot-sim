/**
 * Wires package handling into the simulation: the package registry, the gripper contact
 * model (a physics step hook and a collision shape set), the pickup and delivery
 * controllers, mission-job validation, known-package route blocking, and the gripper's
 * Emergency-Stop and manual-command policies.
 *
 * Gripper policy
 *   Emergency Stop  drive motors stop (Phase 3). A jaw movement in progress is frozen where
 *                   it is; a held package stays clamped (stopping must never drop a load).
 *                   While latched every gripper command is refused. A reset resumes nothing.
 *   Manual open/close  refused while the E-stop is latched, while a delivery mission owns
 *                   the gripper, and (open) while a package is attached — a carried package is
 *                   released only by a verified delivery.
 */
import { PackageRegistry } from './PackageRegistry.js'
import { GraspModel } from './GraspModel.js'
import { PickupController } from './PickupController.js'
import { DeliveryController } from './DeliveryController.js'
import { resolveLayout, EMPTY_PACKAGE_LAYOUT, packageInsideZone } from './layouts.js'
import { PACKAGE_STATES as P, DEFAULT_PACKAGE } from './Package.js'
import { Odometry } from '../navigation/Odometry.js'
import { boxesOverlap } from '../simulation/geometry2d.js'
import { footprintBox } from '../environment/ObstacleField.js'
import { ROBOT_DIMENSIONS as D } from '../utils/Constants.js'
import { maxPayloadKg } from '../utils/Constants.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'

export const CARRIER_ID = 'ADR-1'
const SLOT_CLEARANCE = 0.08 // m: a pickup slot is occupied if a package rests this close
const JAW_REACH = D.gripperPivotForward + D.gripperJawLength + 0.01 // m ahead of the axle
const ROUTE_CLEARANCE = 0.12 // m from the tape: robot half-width plus margin
/** Parameters that would change the grip or the carrying capacity: locked while carrying. */
const LOCKED_WHILE_CARRYING = Object.freeze([
  'gripperOpenDeg', 'gripperClosedDeg', 'gripperForceN', 'robotMassKg', 'payloadCapacityKg',
  'maxSpeed', 'motorDeceleration', 'obstacleThresholdCm', 'ultrasonicIntervalMs',
])
/** Parameters that move the jaws: locked while the Emergency Stop is latched. */
const LOCKED_BY_ESTOP = Object.freeze(['gripperOpenDeg', 'gripperClosedDeg'])

/**
 * Edges whose tape a resting package lies on (both directions), except `exceptId`.
 * Used so routes avoid known packages instead of discovering them with the sensor.
 */
export function packageBlockedEdges(graph, track, packages, exceptId = null) {
  const blocked = new Set()
  for (const pkg of packages) {
    if (pkg.attachment || pkg.id === exceptId) continue
    const reach = Math.hypot(pkg.length, pkg.width) / 2
    for (const edge of graph.edges) {
      if (edge.direction !== 1) continue
      const { s, distance } = track.projectToPath(edge.pathId, pkg.x, pkg.y)
      if (distance > ROUTE_CLEARANCE) continue
      const lo = Math.min(edge.sFrom, edge.sTo)
      const hi = Math.max(edge.sFrom, edge.sTo)
      if (s + reach > lo && s - reach < hi) {
        blocked.add(edge.id)
        blocked.add(edge.reverseId)
      }
    }
  }
  return blocked
}

export class PackageSystem {
  /**
   * @param {{robot, track, logger, layout?: object, carrierId?: string}} deps
   */
  constructor({ robot, track, logger, layout = EMPTY_PACKAGE_LAYOUT, carrierId = CARRIER_ID }) {
    this.robot = robot
    this.track = track
    this.logger = logger
    this.carrierId = carrierId
    this.layout = resolveLayout(layout, track)
    this.stationIds = new Set(track.stations.map((st) => st.id))
    this.registry = new PackageRegistry(this.layout.packages)
    this.registry.registerCarrier(carrierId, () => robot.pose)
    // Only the package an active pickup has reserved may be pushed by the closing jaws
    this.grasp = new GraspModel({
      robot, registry: this.registry, carrierId,
      mayShape: (id) => this.pickup.active && this.pickup.packageId === id,
    })
    const odometry = new Odometry(robot)
    const common = { robot, registry: this.registry, odometry, logger, carrierId }
    this.pickup = new PickupController({ ...common, grasp: this.grasp })
    this.delivery = new DeliveryController({
      ...common, dropZones: this.layout.dropZones, zoneOccupant: (stationId, exceptId) => this.zoneOccupant(stationId, exceptId),
    })
    this.estop = null
    this.packageMarks = new Set() // edges this system marked unavailable for the current leg
    this.lastRefusal = null
    this.step = this.step.bind(this)
    this.contact = this.contact.bind(this)
  }

  get hasPackages() {
    return Object.keys(this.layout.pickups).length > 0
  }

  get destinations() {
    return Object.keys(this.layout.dropZones)
  }

  /** Physics step hook (before Robot.update). */
  step() {
    this.grasp.step()
    this.settleReleased()
  }

  /**
   * A carried package the jaws let go of outside the delivery procedure (e.g. a stop hit
   * between "open" and the release) must not be left in limbo: verify it where it lies —
   * DELIVERED inside its destination zone, otherwise FAILED — and remove the payload.
   */
  settleReleased() {
    const handling = this.delivery.active && this.delivery.packageId
    for (const pkg of this.registry.packages) {
      if (pkg.state !== P.CARRIED || pkg.attachment || pkg.id === handling) continue
      const zone = this.layout.dropZones[pkg.destination]
      const inside = Boolean(zone) && packageInsideZone(pkg, pkg, zone)
      this.registry.transition(pkg.id, inside ? P.DELIVERED : P.FAILED, inside ? {} : { failure: 'released outside a delivery' })
      this.robot.setPayloadMass(0)
      this.log(inside ? 'info' : 'warn', `${pkg.id} released outside the delivery procedure → ${inside ? 'DELIVERED (inside the zone)' : 'FAILED'}`)
    }
  }

  /** A resting package lying in or against the jaws (the robot must not turn or drive onto it). */
  packageAtJaws() {
    const { pose } = this.robot
    const c = Math.cos(pose.theta)
    const s = Math.sin(pose.theta)
    for (const pkg of this.registry.packages) {
      if (pkg.attachment) continue
      const dx = pkg.x - pose.x
      const dy = pkg.y - pose.y
      const along = dx * c + dy * s
      const across = -dx * s + dy * c
      const reach = Math.hypot(pkg.length, pkg.width) / 2
      if (along - reach < JAW_REACH && along + reach > D.backstopForward - 0.005 && Math.abs(across) < 0.1) return pkg.id
    }
    return null
  }

  /** Reason an autonomous navigation must not start now (null = fine). */
  navigationGuard() {
    const id = this.packageAtJaws()
    return id ? `${id} is in the jaws — back away from it first (S), or start its delivery` : null
  }

  /**
   * Why a parameter may not change now (null = allowed). While carrying, nothing that
   * affects the grip or the carrying capacity may change; while the E-stop is latched, the
   * jaw angles may not (a new angle would move the jaws).
   */
  paramRefusal(key) {
    const carried = this.registry.carriedBy(this.carrierId)
    if (carried && LOCKED_WHILE_CARRYING.includes(key)) return `${key} is locked while ${carried.id} is carried`
    if (this.estop?.latched && LOCKED_BY_ESTOP.includes(key)) return `${key} is locked while the EMERGENCY STOP is latched`
    return null
  }

  /** Robot ↔ resting package collision (combined with obstacles in World). */
  contact(pose) {
    return this.grasp.contact(pose)
  }

  /** E-stop policy: freeze jaw motion, keep any grip. */
  bindEmergencyStop(estop) {
    this.estop = estop
    estop.onChange((event) => {
      if (event.type !== 'ACTIVATED') return
      const gripper = this.robot.gripper
      const held = this.registry.carriedBy(this.carrierId)
      if (gripper.halt()) this.log('warn', `Gripper halted at ${gripper.servo.angle.toFixed(0)}° (EMERGENCY STOP)`)
      else if (held) this.log('info', `EMERGENCY STOP: ${held.id} stays clamped (grip held)`)
    })
  }

  log(level, message) {
    this.logger.log(level, CAT.GRIPPER, message)
  }

  get handlingActive() {
    return this.pickup.active || this.delivery.active
  }

  // ------------------------------------------------------------------ missions

  /** The package "Start mission" uses: the one carried, else the first available one. */
  defaultJob() {
    const carried = this.registry.carriedBy(this.carrierId)
    const pkg = carried ?? this.registry.packages.find((p) => p.state === P.AVAILABLE)
    return pkg ? { packageId: pkg.id, destination: pkg.destination } : null
  }

  /**
   * Validates a delivery job. @returns {{ok: boolean, reason?: string, job?: object, carrying?: boolean}}
   */
  validateJob({ packageId, destination, end = 'END' } = {}) {
    // Pure check: nothing is changed (see applyJob)
    const refuse = (reason) => ({ ok: false, reason })
    const pkg = packageId ? this.registry.get(packageId) : null
    if (!pkg) return refuse(`package ${packageId ?? '(none)'} does not exist`)
    const target = destination ?? pkg.destination
    if (target && target === pkg.origin) return refuse(`destination ${target} is the package's pickup station`)
    if (!target || !this.layout.dropZones[target]) return refuse(`destination ${target ?? '(none)'} has no delivery surface`)
    if (end && !this.stationIds.has(end)) return refuse(`unknown end station ${end}`)
    const carried = this.registry.carriedBy(this.carrierId)
    if (carried && carried.id !== pkg.id) return refuse(`already carrying ${carried.id}`)
    const carrying = carried?.id === pkg.id
    if (carrying && target !== pkg.destination) return refuse(`${pkg.id} is already on its way to ${pkg.destination}`)
    if (!carrying) {
      if (pkg.state !== P.AVAILABLE) return refuse(`package ${pkg.id} is ${pkg.state}`)
      if (!this.layout.pickups[pkg.origin]) return refuse(`package ${pkg.id} is not at a pickup station`)
      const limit = maxPayloadKg(this.robot.config)
      if (pkg.mass > limit) return refuse(`package ${pkg.id} (${pkg.mass} kg) exceeds the carrying capacity (${limit.toFixed(2)} kg)`)
    }
    const occupant = this.zoneOccupant(target, pkg.id)
    if (occupant) return refuse(`the ${target} zone is occupied by ${occupant}`)
    const atJaws = this.packageAtJaws()
    if (atJaws && atJaws !== pkg.id) return refuse(`${atJaws} is in the jaws — back away from it first`)
    // Already standing at this package (e.g. a pickup interrupted by a stop): resume the pickup here
    const resumePickup = !carrying && atJaws === pkg.id
    return { ok: true, carrying, resumePickup, job: { packageId: pkg.id, pickup: pkg.origin, destination: target, end } }
  }

  /** A resting package (other than `exceptId`) lying in a station's drop zone, if any. */
  zoneOccupant(stationId, exceptId) {
    const zone = this.layout.dropZones[stationId]
    if (!zone) return null
    const zoneBox = { x: zone.x, y: zone.y, theta: zone.theta, length: zone.length, width: zone.width }
    const other = this.registry.packages.find((p) => p.id !== exceptId && !p.attachment
      && boxesOverlap(zoneBox, { x: p.x, y: p.y, theta: p.theta, length: p.length, width: p.width }))
    return other?.id ?? null
  }

  /** Commits a validated job (called once the mission has really started). */
  applyJob(job) {
    const pkg = this.registry.get(job.packageId)
    if (pkg?.state === P.AVAILABLE && pkg.destination !== job.destination) this.registry.setDestination(pkg.id, job.destination)
  }

  /**
   * Before each mission leg: segments occupied by resting packages are unavailable —
   * including the one being collected, so the robot reaches the pickup station from the pad
   * side and never drives through the package to get there. Navigation's stand-off ignores
   * the package being collected (it is the target, not an obstruction); the safety layer is
   * not affected.
   */
  prepareLeg(controller, { collect }) {
    controller.ignoredEchoIds = new Set(collect ? [collect] : [])
    const marks = packageBlockedEdges(controller.graph, this.track, this.registry.packages)
    const kept = [...controller.unavailable].filter((id) => !this.packageMarks.has(id))
    controller.unavailable = new Set([...kept, ...marks])
    this.packageMarks = marks
  }

  abortHandling(reason) {
    // Under an E-stop the jaws stay frozen (policy above); otherwise they let go of an unsecured package
    this.pickup.abort(reason, { openJaws: !this.estop?.latched })
    this.delivery.abort(reason, this.robot.config)
  }

  // ------------------------------------------------------------------ operator actions

  refuse(message) {
    this.lastRefusal = message
    this.log('warn', message)
    return false
  }

  /**
   * Manual gripper test ('open' | 'close' | 'toggle'). Never bypasses the E-stop.
   * @param {{missionActive?: boolean}} [context]
   */
  manualGripper(action, { missionActive = false } = {}) {
    const gripper = this.robot.gripper
    if (this.estop?.latched) return this.refuse('Gripper command refused: EMERGENCY_STOP latched')
    if (missionActive || this.handlingActive) return this.refuse('Gripper command refused: the delivery mission controls the gripper')
    const open = action === 'open' || (action === 'toggle' && gripper.isCommandedClosed)
    const attached = this.registry.carriedBy(this.carrierId)
    if (open && attached) return this.refuse(`Gripper open refused: ${attached.id} is attached — it is released only at its destination`)
    if (open) gripper.open()
    else gripper.close()
    this.log('info', `Gripper ${open ? 'opening' : 'closing'} → ${gripper.servo.target}° (manual)`)
    return true
  }

  /** Creates a package at the first free pickup slot. @returns {string|null} id */
  createPackage({ destination, mass = DEFAULT_PACKAGE.mass } = {}) {
    const slot = Object.values(this.layout.pickups)[0]
    const occupied = slot && this.registry.packages.some((p) => {
      const at = this.registry.worldPose(p)
      return Math.hypot(at.x - slot.x, at.y - slot.y) < SLOT_CLEARANCE
    })
    let refusal = null
    if (!slot) refusal = 'This scene has no pickup station'
    else if (!this.layout.dropZones[destination]) refusal = `Cannot create a package for ${destination}: no delivery surface`
    else if (occupied) refusal = `Pickup slot at ${slot.stationId} is occupied`
    else if (this.robotOverSlot(slot)) refusal = `The robot is at the pickup slot of ${slot.stationId}`
    if (refusal) {
      this.refuse(refusal)
      return null
    }
    const id = this.registry.add({ ...DEFAULT_PACKAGE, mass, x: slot.x, y: slot.y, theta: slot.theta, origin: slot.stationId, destination })
    this.log('info', `Package ${id} created at ${slot.stationId} for ${destination}`)
    return id
  }

  robotOverSlot(slot) {
    const { config, pose } = this.robot
    const robot = footprintBox(pose, { front: D.footprintFront, rear: D.footprintRear, halfWidth: config.wheelBase / 2 + D.wheelWidth / 2 })
    const box = { x: slot.x, y: slot.y, theta: slot.theta, length: DEFAULT_PACKAGE.length + 0.02, width: DEFAULT_PACKAGE.width + 0.02 }
    return boxesOverlap(robot, box)
  }

  /**
   * Mission reset: reservations are released, a released-but-unverified package is settled,
   * and FAILED packages still at their pickup slot return to AVAILABLE (one lying elsewhere
   * stays FAILED until an operator moves it — a scene reset restores the layout).
   */
  releaseReservations() {
    this.settleReleased()
    for (const pkg of this.registry.packages) {
      const slot = this.layout.pickups[pkg.origin]
      const atSlot = slot && Math.hypot(pkg.x - slot.x, pkg.y - slot.y) < SLOT_CLEARANCE
      if (pkg.state === P.APPROACHING || (pkg.state === P.FAILED && atSlot)) {
        this.registry.transition(pkg.id, P.AVAILABLE, { failure: null })
      }
    }
    this.pickup.reset()
    this.delivery.reset()
  }

  /** Scene reset: initial package layout, no payload. */
  resetAll() {
    this.registry.reset()
    this.pickup.reset()
    this.delivery.reset()
    this.robot.setPayloadMass(0)
    this.robot.gripper.setObstruction(null)
    this.packageMarks = new Set()
  }

  get snapshot() {
    const gripper = this.robot.gripper
    const carried = this.registry.carriedBy(this.carrierId)
    return Object.freeze({
      packages: this.registry.snapshot,
      carrying: carried?.id ?? null,
      payloadKg: this.robot.payloadKg,
      maxPayloadKg: maxPayloadKg(this.robot.config),
      gripper: Object.freeze({
        angle: gripper.servo.angle, target: gripper.servo.target, state: gripper.state, forceN: gripper.gripForce(),
        contactDeg: gripper.obstructionDeg,
      }),
      pickup: this.pickup.snapshot,
      delivery: this.delivery.snapshot,
      dropZones: this.layout.dropZones,
      pickups: this.layout.pickups,
      destinations: this.destinations,
      lastRefusal: this.lastRefusal,
    })
  }
}

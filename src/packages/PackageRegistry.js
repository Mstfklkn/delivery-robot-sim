/**
 * The warehouse's packages: the single store of package entities, used by the pickup and
 * delivery controllers, the gripper contact model, the ultrasonic sensor (packages are
 * physical boxes it can echo from) and the 3D view.
 *
 * Records are immutable; every change replaces the record and notifies listeners. A carried
 * package's world pose is derived from its carrier's current pose and the attachment
 * transform (see Package.js), so it is always exactly where the gripper holds it.
 */
import {
  createPackage, transitionPackage, composePose, relativePose, PACKAGE_STATES as P,
} from './Package.js'
import { rayBoxInterval } from '../simulation/geometry2d.js'

const scratch = new Float64Array(2)
const scratchBox = { x: 0, y: 0, theta: 0, length: 0, width: 0 }

export class PackageRegistry {
  /** @param {object[]} [definitions] - initial packages (restored by reset()) */
  constructor(definitions = []) {
    this.initial = Object.freeze([...definitions])
    this.carriers = new Map() // carrier id → () => pose
    this.listeners = []
    this.lastHitId = null
    this.nextId = 1
    this.items = []
    this.reset()
  }

  /** Restores the initial package layout (simulation reset). */
  reset() {
    this.items = []
    this.nextId = 1
    for (const def of this.initial) this.add(def)
    this.notify({ type: 'reset' })
  }

  /** @param {string} id @param {() => {x:number,y:number,theta:number}} getPose */
  registerCarrier(id, getPose) {
    this.carriers.set(id, getPose)
  }

  onChange(listener) {
    this.listeners = [...this.listeners, listener]
  }

  notify(event) {
    this.listeners.forEach((listener) => listener(event))
  }

  get packages() {
    return this.items
  }

  get(id) {
    return this.items.find((p) => p.id === id) ?? null
  }

  /** Generates an unused id ("PKG-1", "PKG-2", …). */
  freeId() {
    let id
    do id = `PKG-${this.nextId++}`
    while (this.get(id))
    return id
  }

  /** Adds a package (validated). @returns {string} its id */
  add(def) {
    const pkg = createPackage({ ...def, id: def.id ?? this.freeId() })
    if (this.get(pkg.id)) throw new Error(`Duplicate package id "${pkg.id}"`)
    this.items = [...this.items, pkg]
    this.notify({ type: 'added', id: pkg.id })
    return pkg.id
  }

  remove(id) {
    const pkg = this.get(id)
    if (!pkg) return false
    if (pkg.attachment) throw new Error(`Package ${id} is attached to ${pkg.carrier} and cannot be removed`)
    this.items = this.items.filter((p) => p.id !== id)
    this.notify({ type: 'removed', id })
    return true
  }

  replace(next) {
    this.items = this.items.map((p) => (p.id === next.id ? next : p))
    this.notify({ type: 'changed', id: next.id, state: next.state })
    return next
  }

  require(id) {
    const pkg = this.get(id)
    if (!pkg) throw new Error(`Unknown package "${id}"`)
    return pkg
  }

  /** Validated state change. */
  transition(id, to, patch = {}) {
    return this.replace(transitionPackage(this.require(id), to, patch))
  }

  /** Re-assigns the destination of a package that has not been picked up yet. */
  setDestination(id, destination) {
    const pkg = this.require(id)
    if (pkg.state !== P.AVAILABLE) throw new Error(`Package ${id} is ${pkg.state}: its destination can no longer change`)
    return this.replace(Object.freeze({ ...pkg, destination }))
  }

  /** Moves a resting package (pushed by the closing jaws). */
  setPose(id, { x, y, theta }) {
    const pkg = this.require(id)
    if (pkg.attachment) throw new Error(`Package ${id} is attached; its pose follows the carrier`)
    return this.replace(Object.freeze({ ...pkg, x, y, theta }))
  }

  carrierPose(carrierId) {
    const getPose = this.carriers.get(carrierId)
    if (!getPose) throw new Error(`Unknown carrier "${carrierId}"`)
    return getPose()
  }

  /** World pose of a package: stored when resting, derived from the carrier when attached. */
  worldPose(pkg) {
    if (!pkg.attachment) return { x: pkg.x, y: pkg.y, theta: pkg.theta }
    return composePose(this.carrierPose(pkg.carrier), pkg.attachment)
  }

  /**
   * GRABBED → CARRIED: rigidly attaches the package to the carrier at its current relative
   * pose (no movement — the package stays exactly where the jaws hold it).
   */
  attach(id, carrierId) {
    const pkg = this.require(id)
    const attachment = Object.freeze(relativePose(this.carrierPose(carrierId), this.worldPose(pkg)))
    return this.transition(id, P.CARRIED, { carrier: carrierId, attachment })
  }

  /**
   * Releases an attached package where it is: its world pose becomes its resting pose. The
   * state stays CARRIED until the delivery is verified (→ DELIVERED / FAILED).
   */
  detach(id) {
    const pkg = this.require(id)
    if (!pkg.attachment) return pkg
    const pose = this.worldPose(pkg)
    return this.replace(Object.freeze({ ...pkg, ...pose, carrier: null, attachment: null }))
  }

  /** The package attached to `carrierId`, if any. */
  carriedBy(carrierId) {
    return this.items.find((p) => p.carrier === carrierId) ?? null
  }

  /** The package currently inside the jaws (being picked up or carried) — set by the grasp model. */
  boxOf(pkg, out = scratchBox) {
    const pose = this.worldPose(pkg)
    out.x = pose.x
    out.y = pose.y
    out.theta = pose.theta
    out.length = pkg.length
    out.width = pkg.width
    return out
  }

  /**
   * Ultrasonic ray cast against the packages (same contract as ObstacleField.raycast):
   * a package of height h counts at distance t only where the beam's lower edge has spread
   * down to it. Sets lastHitId. Allocation-free.
   */
  raycast(ox, oy, dx, dy, maxRange, z, tanVertical) {
    let best = Infinity
    this.lastHitId = null
    for (const pkg of this.items) {
      if (!rayBoxInterval(ox, oy, dx, dy, this.boxOf(pkg), scratch)) continue
      const entry = Math.max(0, scratch[0])
      const needed = pkg.height >= z ? 0 : (z - pkg.height) / tanVertical
      const t = Math.max(entry, needed)
      if (t <= scratch[1] && t < best && t <= maxRange) {
        best = t
        this.lastHitId = pkg.id
      }
    }
    return best
  }

  get snapshot() {
    return Object.freeze(this.items.map((p) => {
      const pose = this.worldPose(p)
      return Object.freeze({
        id: p.id, label: p.label, state: p.state, origin: p.origin, destination: p.destination, carrier: p.carrier,
        attached: p.attachment !== null, mass: p.mass, length: p.length, width: p.width, height: p.height,
        x: pose.x, y: pose.y, theta: pose.theta, failure: p.failure,
      })
    }))
  }
}

/**
 * Sensing scene for the ultrasonic sensor: obstacles and packages together. Implements the
 * ObstacleField ray-cast contract (raycast + lastHitId).
 */
export class SensingScene {
  constructor(field, packages) {
    this.field = field
    this.packages = packages
    this.lastHitId = null
  }

  raycast(ox, oy, dx, dy, maxRange, z, tanVertical) {
    const a = this.field.raycast(ox, oy, dx, dy, maxRange, z, tanVertical)
    const aId = this.field.lastHitId
    const b = this.packages.raycast(ox, oy, dx, dy, maxRange, z, tanVertical)
    this.lastHitId = b < a ? this.packages.lastHitId : aId
    return Math.min(a, b)
  }
}

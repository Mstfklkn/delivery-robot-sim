/**
 * Deterministic gripper–package contact model (robot frame: x forward from the drive axle,
 * y to the left; dimensions from ROBOT_DIMENSIONS, matching the jaw meshes).
 *
 * Each jaw pivots at (gripperPivotForward, ±gripperPivotLateral); its inner rubber-pad face
 * lies jawInnerFace inside the pivot line, so at jaw yaw φ the half-gap between the faces at
 * longitudinal position x is
 *
 *     halfGap(φ, x) = pivotLateral + (x − pivotForward)·tan φ − jawInnerFace / cos φ
 *
 * A package "in the jaws" lies between the backstop and the tip hooks and inside the mouth.
 * While the jaws close they square it up and centre it (pushing it continuously — never a
 * jump), and they stall when the pads reach its sides: that contact angle is the servo's
 * mechanical stop (Gripper.setObstruction). The package is held only if the jaws stalled on
 * it (a narrower package lets them close completely: nothing is held).
 *
 * The robot's body (up to the backstop) and both jaws are also collision shapes for resting
 * packages, so a misaligned approach jams against the package instead of passing through it.
 */
import { ROBOT_DIMENSIONS as D, JAW_FRICTION, GRAVITY } from '../utils/Constants.js'
import { boxesPenetration } from '../simulation/geometry2d.js'
import { relativePose } from './Package.js'
import { jawYawForServo, servoForJawYaw } from '../robot/Gripper.js'

const PIVOT_X = D.gripperPivotForward
const PIVOT_Y = D.gripperPivotLateral
const HOOK_X = PIVOT_X + D.jawHookStart // hooks begin here when the jaws are closed
const TIP_X = PIVOT_X + D.gripperJawLength
const HOOK_PUSH_PER_STEP = 0.0015 // m: the closing hooks move the package at most this far per step
const SWEEP_STEPS = 48 // resolution of the closing-jaw collision scan
const NEAR_JAWS = 0.15 // m: packages farther than this from the jaw pivots cannot be touched
const ZONE_TOLERANCE = 0.002 // m
const CONTACT_TOLERANCE = 0.0005 // m: touching is not a collision
const RELEASE_MARGIN_DEG = 0.5 // jaws must move this far off the package to let go
/** Grippable package heights: the pads span 13–35 mm above the floor, the gripper plate 34 mm. */
export const GRIP_HEIGHT = Object.freeze({ min: 0.015, max: 0.034 })
const BODY_REAR = D.footprintRear

/** Half-gap between the jaw pad faces at longitudinal position x (robot frame). */
export function jawHalfGap(yaw, x) {
  return PIVOT_Y + (x - PIVOT_X) * Math.tan(yaw) - D.jawInnerFace / Math.cos(yaw)
}

/** Jaw yaw at which the pads touch a centred package of half-width `halfWidth` at xNear. */
export function contactYaw(halfWidth, xNear, maxYaw) {
  if (jawHalfGap(0, xNear) >= halfWidth) return null // closed jaws do not reach it
  if (jawHalfGap(maxYaw, xNear) <= halfWidth) return maxYaw
  let lo = 0
  let hi = maxYaw
  for (let i = 0; i < 40; i++) {
    const mid = (lo + hi) / 2
    if (jawHalfGap(mid, xNear) < halfWidth) lo = mid
    else hi = mid
  }
  return hi
}

const halfExtentY = (a, b, delta) => a * Math.abs(Math.sin(delta)) + b * Math.abs(Math.cos(delta))
const halfExtentX = (a, b, delta) => a * Math.abs(Math.cos(delta)) + b * Math.abs(Math.sin(delta))

/** Wraps an angle to (−π/2, π/2]: a box looks the same after half a turn. */
function wrapHalfTurn(angle) {
  let a = angle % Math.PI
  if (a > Math.PI / 2) a -= Math.PI
  if (a <= -Math.PI / 2) a += Math.PI
  return a
}

/** Package geometry in the robot frame. */
export function packageInRobotFrame(robotPose, pkgPose, pkg) {
  const rel = relativePose(robotPose, pkgPose)
  const delta = wrapHalfTurn(rel.dtheta)
  const a = pkg.length / 2
  const b = pkg.width / 2
  const hx = halfExtentX(a, b, delta)
  const hy = halfExtentY(a, b, delta)
  return { cx: rel.dx, cy: rel.dy, delta, a, b, hx, hy, xNear: rel.dx - hx, xFar: rel.dx + hx }
}

/**
 * Is the package inside the jaw mouth: in front of the backstop, within the jaws' reach,
 * squared up it fits between the backstop and the tip hooks, and nothing overlaps a jaw?
 */
export function inJawZone(geo, yaw) {
  return geo.xNear >= D.backstopForward - ZONE_TOLERANCE
    && geo.xFar <= TIP_X + ZONE_TOLERANCE
    && 2 * geo.a <= HOOK_X - D.backstopForward
    && Math.abs(geo.cy) + geo.hy <= jawHalfGap(yaw, geo.xNear) + ZONE_TOLERANCE
}

/** Oriented box helper (mutates `out`): centre offset (fx, fy) in a frame at (ox, oy, th). */
function placeBox(out, ox, oy, th, fx, fy, length, width) {
  const c = Math.cos(th)
  const s = Math.sin(th)
  out.x = ox + fx * c - fy * s
  out.y = oy + fx * s + fy * c
  out.theta = th
  out.length = length
  out.width = width
}

const newBox = () => ({ x: 0, y: 0, theta: 0, length: 0, width: 0 })

export class GraspModel {
  /**
   * @param {{robot: import('../robot/Robot.js').Robot, registry: import('./PackageRegistry.js').PackageRegistry,
   *          carrierId: string, mayShape?: (id: string) => boolean}} deps
   *   mayShape: whether the closing jaws may push (square up / centre) this package — only the
   *   one an active pickup has reserved. Any other package is just an obstacle the jaws stop on.
   */
  constructor({ robot, registry, carrierId, mayShape = () => true }) {
    this.robot = robot
    this.registry = registry
    this.carrierId = carrierId
    this.mayShape = mayShape
    this.inJaws = null // id of the resting package between the jaws
    this.contactDeg = null
    this.shapes = Array.from({ length: 5 }, newBox) // body, jaw L, hook L, jaw R, hook R (reused)
    this.pkgBox = newBox()
  }

  get maxYaw() {
    return jawYawForServo(this.robot.config, this.robot.config.gripperOpenDeg)
  }

  /**
   * Physics step (before Robot.update): releases a package the jaws let go of, squares and
   * centres a package the closing jaws press on, and sets the servo's contact stop.
   */
  step() {
    const { robot, registry } = this
    const gripper = robot.gripper
    const carried = registry.carriedBy(this.carrierId)
    if (carried) {
      // Released once the jaws have opened off the package
      if (!gripper.isCommandedClosed && gripper.servo.angle < (this.contactDeg ?? gripper.config.gripperClosedDeg) - RELEASE_MARGIN_DEG) {
        registry.detach(carried.id)
        this.contactDeg = null
        gripper.setObstruction(null)
      }
      return
    }
    const yaw = gripper.jawYaw
    const found = this.findInJaws(yaw)
    this.inJaws = found?.pkg.id ?? null
    if (!found || !this.mayShape(found.pkg.id)) {
      // A package not properly between the jaws is still a solid object: closing jaws stop on it
      this.contactDeg = gripper.isCommandedClosed ? this.sweepStop(yaw) : null
      gripper.setObstruction(this.contactDeg)
      return
    }
    const { pkg, geo } = found
    if (gripper.isCommandedClosed) this.squeeze(pkg, geo, yaw)
    const after = packageInRobotFrame(robot.pose, registry.worldPose(registry.get(pkg.id)), pkg)
    const contact = contactYaw(after.b, after.xNear, this.maxYaw)
    this.contactDeg = contact === null ? null : servoForJawYaw(robot.config, contact)
    gripper.setObstruction(this.contactDeg)
  }

  /** The resting package (if any) lying between the jaws. */
  findInJaws(yaw) {
    for (const pkg of this.registry.packages) {
      if (pkg.attachment) continue
      const geo = packageInRobotFrame(this.robot.pose, pkg, pkg)
      if (inJawZone(geo, yaw)) return { pkg, geo }
    }
    return null
  }

  /** Squares up (rotation toward the jaw axis) and centres a package the jaws press on. */
  squeeze(pkg, geo, yaw) {
    const room = jawHalfGap(yaw, geo.xNear)
    const sticksOut = geo.cx + halfExtentX(geo.a, geo.b, 0) > HOOK_X + 1e-6
    if (Math.abs(geo.cy) + geo.hy <= room && !(sticksOut && room < geo.hy + 0.004)) return
    let { delta, cy } = geo
    if (delta !== 0) {
      let lo = 0
      let hi = 1 // largest fraction of the current misalignment that still fits
      for (let i = 0; i < 30; i++) {
        const k = (lo + hi) / 2
        if (Math.abs(cy) + halfExtentY(geo.a, geo.b, k * delta) <= room) lo = k
        else hi = k
      }
      delta *= lo
    }
    const hy = halfExtentY(geo.a, geo.b, delta)
    if (Math.abs(cy) + hy > room) cy = Math.sign(cy) * Math.max(0, room - hy)
    // The tip hooks push a package that sticks out past them back toward the backstop
    const hx = halfExtentX(geo.a, geo.b, delta)
    const home = Math.max(D.backstopForward + hx, Math.min(geo.cx, HOOK_X - hx))
    const cx = geo.cx - Math.min(HOOK_PUSH_PER_STEP, Math.max(0, geo.cx - home))
    const { pose } = this.robot
    const c = Math.cos(pose.theta)
    const s = Math.sin(pose.theta)
    this.registry.setPose(pkg.id, {
      x: pose.x + cx * c - cy * s,
      y: pose.y + cx * s + cy * c,
      theta: pose.theta + delta,
    })
  }

  /**
   * Servo angle at which closing jaws (from `yaw` toward parallel) first touch a resting
   * package that is not in the jaw mouth, or null if their sweep is clear.
   */
  sweepStop(yaw) {
    const { robot, registry } = this
    const near = registry.packages.filter((pkg) => !pkg.attachment && this.nearJaws(pkg))
    if (near.length === 0) return null
    for (let i = 1; i <= SWEEP_STEPS; i++) {
      const candidate = yaw * (1 - i / SWEEP_STEPS)
      this.placeShapes(robot.pose, candidate)
      for (const pkg of near) {
        const box = registry.boxOf(pkg, this.pkgBox)
        for (let k = 1; k < this.shapes.length; k++) { // jaws and hooks (shape 0 is the body)
          if (boxesPenetration(this.shapes[k], box) > CONTACT_TOLERANCE) {
            return servoForJawYaw(robot.config, yaw * (1 - (i - 1) / SWEEP_STEPS))
          }
        }
      }
    }
    return null
  }

  nearJaws(pkg) {
    const { pose } = this.robot
    const jx = pose.x + PIVOT_X * Math.cos(pose.theta)
    const jy = pose.y + PIVOT_X * Math.sin(pose.theta)
    return Math.hypot(pkg.x - jx, pkg.y - jy) < NEAR_JAWS
  }

  /**
   * Is `pkgId` securely gripped? Jaws stalled on it, the package between the pads, and the
   * friction of both pads able to hold its weight.
   * @returns {{ok: boolean, reason: string|null, forceN: number}}
   */
  verifyGrip(pkgId) {
    const pkg = this.registry.get(pkgId)
    const gripper = this.robot.gripper
    if (!pkg) return { ok: false, reason: 'package missing', forceN: 0 }
    if (this.inJaws !== pkgId) return { ok: false, reason: 'package not between the jaws', forceN: 0 }
    if (!gripper.isHolding) {
      return { ok: false, reason: gripper.isClosed ? 'jaws closed on nothing (package too narrow or missed)' : 'jaws did not close', forceN: 0 }
    }
    const forceN = gripper.gripForce()
    const holdable = (2 * JAW_FRICTION * forceN) / GRAVITY
    if (pkg.mass > holdable) return { ok: false, reason: `grip slips: ${pkg.mass} kg > ${holdable.toFixed(2)} kg`, forceN }
    return { ok: true, reason: null, forceN }
  }

  /** Places the robot's collision shapes for `pose` (allocation-free; reuses this.shapes). */
  placeShapes(pose, yaw) {
    const [body, jawL, hookL, jawR, hookR] = this.shapes
    const front = D.backstopForward
    placeBox(body, pose.x, pose.y, pose.theta, (front - BODY_REAR) / 2, 0, front + BODY_REAR,
      2 * (this.robot.config.wheelBase / 2 + D.wheelWidth / 2))
    const L = D.gripperJawLength
    const armMid = (D.jawInnerFace + D.jawOuterFace) / 2
    const armWidth = D.jawInnerFace - D.jawOuterFace
    const hookLen = L - D.jawHookStart
    const hookMid = (D.jawHookInnerFace + D.jawOuterFace) / 2
    const hookWidth = D.jawHookInnerFace - D.jawOuterFace
    for (const [jaw, hook, side] of [[jawL, hookL, 1], [jawR, hookR, -1]]) {
      const c = Math.cos(pose.theta)
      const s = Math.sin(pose.theta)
      const px = pose.x + PIVOT_X * c - side * PIVOT_Y * s
      const py = pose.y + PIVOT_X * s + side * PIVOT_Y * c
      const th = pose.theta + side * yaw
      // In the jaw frame, "inward" (toward the centreline) is −side along its local y
      placeBox(jaw, px, py, th, L / 2, -side * armMid, L, armWidth)
      placeBox(hook, px, py, th, D.jawHookStart + hookLen / 2, -side * hookMid, hookLen, hookWidth)
    }
    return this.shapes
  }

  /**
   * Deepest contact between the robot (body + jaws at their current yaw) and a resting
   * package, for the robot's collision constraint. @returns {{id, depth}|null}
   */
  contact(pose) {
    const shapes = this.placeShapes(pose, this.robot.gripper.jawYaw)
    let best = null
    for (const pkg of this.registry.packages) {
      if (pkg.attachment) continue
      const box = this.registry.boxOf(pkg, this.pkgBox)
      for (const shape of shapes) {
        const depth = boxesPenetration(shape, box)
        if (depth > CONTACT_TOLERANCE && (!best || depth > best.depth)) best = { id: pkg.id, depth }
      }
    }
    return best
  }
}

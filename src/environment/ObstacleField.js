/**
 * Obstacles in the work cell: the single geometric representation used by the ultrasonic
 * sensor (ray casting), robot collision and the 3D meshes (ObstacleMeshes).
 *
 * Definition:
 *   { id?, type: 'box', x, y, theta?, length, width, height, visible?, kind?, label?, motion? }
 *   { id?, type: 'cylinder', x, y, radius, height, visible?, kind?, label?, motion? }
 *   motion: { path: [{x,y}, {x,y}], speed (m/s), pauseMs }  — ping-pong between the two points
 *
 * Obstacles stand on the floor (z from 0 to height). Invisible obstacles are neither
 * rendered nor detected.
 */
import {
  rayBoxInterval, rayCircleInterval, boxesOverlap, circleBoxOverlap, boxesPenetration, circleBoxPenetration,
} from '../simulation/geometry2d.js'

const scratch = new Float64Array(2)

function assertFinite(name, value) {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`Obstacle ${name} must be a finite number (got ${String(value)})`)
  }
}

function assertPositive(name, value) {
  assertFinite(name, value)
  if (value <= 0) throw new Error(`Obstacle ${name} must be positive (got ${value})`)
}

function validate(def) {
  if (def.type !== 'box' && def.type !== 'cylinder') throw new Error(`Unknown obstacle type "${def.type}"`)
  assertFinite('x', def.x)
  assertFinite('y', def.y)
  assertPositive('height', def.height)
  if (def.type === 'box') {
    assertPositive('length', def.length)
    assertPositive('width', def.width)
    assertFinite('theta', def.theta ?? 0)
  } else {
    assertPositive('radius', def.radius)
  }
  if (def.motion) {
    const { path, speed, pauseMs = 0 } = def.motion
    if (!Array.isArray(path) || path.length !== 2) throw new Error('Obstacle motion needs a two-point path')
    path.forEach((p) => { assertFinite('path x', p.x); assertFinite('path y', p.y) })
    assertPositive('speed', speed)
    assertFinite('pauseMs', pauseMs)
  }
}

/** Immutable runtime state for one obstacle; updates replace the object. */
function createObstacle(def, id) {
  const start = def.motion ? def.motion.path[0] : def
  return Object.freeze({
    ...def,
    id,
    theta: def.theta ?? 0,
    visible: def.visible ?? true,
    x: start.x,
    y: start.y,
    progress: 0, // 0..1 along the motion path
    direction: 1,
    pauseLeftMs: 0,
    waiting: false,
  })
}

export class ObstacleField {
  /** @param {object[]} definitions */
  constructor(definitions = []) {
    this.items = []
    this.nextId = 1
    this.lastHitId = null
    this.listeners = []
    for (const def of definitions) this.add(def)
  }

  /** Current obstacle states (frozen snapshots; replaced when they change). */
  get obstacles() {
    return this.items
  }

  get(id) {
    return this.items.find((o) => o.id === id)
  }

  /** Adds an obstacle; returns its id. */
  add(def) {
    validate(def)
    const id = def.id ?? `obstacle-${this.nextId++}`
    if (this.get(id)) throw new Error(`Duplicate obstacle id "${id}"`)
    this.items = [...this.items, createObstacle(def, id)]
    this.notify({ type: 'added', id })
    return id
  }

  remove(id) {
    const before = this.items.length
    this.items = this.items.filter((o) => o.id !== id)
    const removed = this.items.length !== before
    if (removed) this.notify({ type: 'removed', id })
    return removed
  }

  setVisible(id, visible) {
    if (!this.get(id)) throw new Error(`Unknown obstacle "${id}"`)
    this.items = this.items.map((o) => (o.id === id ? Object.freeze({ ...o, visible }) : o))
    this.notify({ type: 'visibility', id })
  }

  /** @param {(event: {type: string, id: string}) => void} listener */
  onChange(listener) {
    this.listeners = [...this.listeners, listener]
  }

  notify(event) {
    this.listeners.forEach((listener) => listener(event))
  }

  /**
   * Advances moving obstacles.
   * @param {number} dt - seconds
   * @param {(candidate: object, current: object) => boolean} [isBlocked] - true if the obstacle
   *   may not move from `current` to `candidate` (e.g. the robot is in the way); it then waits.
   */
  update(dt, isBlocked = () => false) {
    if (!this.items.some((o) => o.motion)) return
    this.items = this.items.map((o) => (o.motion ? this.advanced(o, dt, isBlocked) : o))
  }

  /** Returns the obstacle state after `dt` seconds of motion (or waiting). */
  advanced(o, dt, isBlocked) {
    const { path, speed, pauseMs = 0 } = o.motion
    const [a, b] = path
    const length = Math.hypot(b.x - a.x, b.y - a.y)
    let budget = dt
    let { progress, direction, pauseLeftMs } = o
    while (budget > 1e-12) {
      if (pauseLeftMs > 0) {
        const used = Math.min(budget, pauseLeftMs / 1000)
        pauseLeftMs -= used * 1000
        budget -= used
        continue
      }
      const target = direction > 0 ? 1 : 0
      const timeToEnd = (Math.abs(target - progress) * length) / speed
      const used = Math.min(budget, timeToEnd)
      progress += direction * ((used * speed) / length)
      budget -= used
      if (used >= timeToEnd - 1e-12) {
        progress = target
        direction = -direction
        pauseLeftMs = pauseMs
      }
    }
    const x = a.x + (b.x - a.x) * progress
    const y = a.y + (b.y - a.y) * progress
    const moved = Object.freeze({ ...o, x, y, progress, direction, pauseLeftMs, waiting: false })
    if (o.visible && isBlocked(moved, o)) return o.waiting ? o : Object.freeze({ ...o, waiting: true })
    return moved
  }

  /**
   * Nearest obstacle along a horizontal ray that reaches into a symmetric vertical cone.
   * An obstacle of height h counts at distance t only if h ≥ z − t·tanVertical (the cone's
   * lower edge), so low objects are seen only once the cone has spread down to them.
   * Sets this.lastHitId. Allocation-free.
   * @returns {number} distance in metres, or Infinity if nothing within maxRange
   */
  raycast(ox, oy, dx, dy, maxRange, z, tanVertical) {
    let best = Infinity
    this.lastHitId = null
    for (const o of this.items) {
      if (!o.visible) continue
      const hit = o.type === 'box'
        ? rayBoxInterval(ox, oy, dx, dy, o, scratch)
        : rayCircleInterval(ox, oy, dx, dy, o, scratch)
      if (!hit) continue
      const entry = Math.max(0, scratch[0])
      const needed = o.height >= z ? 0 : (z - o.height) / tanVertical
      const t = Math.max(entry, needed)
      if (t <= scratch[1] && t < best && t <= maxRange) {
        best = t
        this.lastHitId = o.id
      }
    }
    return best
  }

  /**
   * Robot footprint (rectangle in the robot frame) overlap test.
   * @param {{x,y,theta}} pose - drive-axle pose
   * @param {{front:number, rear:number, halfWidth:number}} footprint
   * @returns {string|null} id of the first overlapping visible obstacle
   */
  overlapsFootprint(pose, footprint) {
    const box = footprintBox(pose, footprint)
    for (const o of this.items) {
      if (!o.visible) continue
      const overlap = o.type === 'box' ? boxesOverlap(box, o) : circleBoxOverlap(o, box)
      if (overlap) return o.id
    }
    return null
  }
}

/**
 * Deepest contact between the robot footprint and any visible obstacle.
 * @returns {{id: string, depth: number} | null}
 */
export function footprintContact(field, pose, footprint) {
  const box = footprintBox(pose, footprint)
  let best = null
  for (const o of field.obstacles) {
    if (!o.visible) continue
    const depth = o.type === 'box' ? boxesPenetration(box, o) : circleBoxPenetration(o, box)
    if (depth > 0 && (!best || depth > best.depth)) best = { id: o.id, depth }
  }
  return best
}

/** The robot footprint as an oriented box. */
export function footprintBox(pose, { front, rear, halfWidth }) {
  const centre = (front - rear) / 2
  return {
    x: pose.x + centre * Math.cos(pose.theta),
    y: pose.y + centre * Math.sin(pose.theta),
    theta: pose.theta,
    length: front + rear,
    width: 2 * halfWidth,
  }
}

/** Does a (moving) obstacle shape overlap a box? */
export function shapeOverlapsBox(shape, box) {
  return shape.type === 'box' ? boxesOverlap(shape, box) : circleBoxOverlap(shape, box)
}

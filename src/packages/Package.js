/**
 * Package entity: an immutable record describing one physical package in the warehouse.
 *
 * A package is a real scene object with its own pose (ground plane x, y, theta; it rests on
 * the floor), dimensions and mass. While carried its pose is not stored but derived every
 * time from the carrier's pose and the rigid attachment transform captured at the moment
 * the jaws closed — so it follows the gripper exactly, through turns and braking, and is
 * never teleported.
 *
 * Lifecycle (validated transitions, see PACKAGE_TRANSITIONS):
 *
 *   AVAILABLE ──reserve──▶ APPROACHING ──jaws hold it──▶ GRABBED ──attach──▶ CARRIED
 *       ▲                     │   │                                           │
 *       └──attempt aborted────┘   └──retries exhausted──▶ FAILED ◀──bad drop──┤
 *       ▲                                                   │                 ▼
 *       └──────────────────operator reset───────────────────┘             DELIVERED
 */

export const PACKAGE_STATES = Object.freeze({
  AVAILABLE: 'AVAILABLE',
  APPROACHING: 'APPROACHING',
  GRABBED: 'GRABBED',
  CARRIED: 'CARRIED',
  DELIVERED: 'DELIVERED',
  FAILED: 'FAILED',
})

const P = PACKAGE_STATES

/** Allowed state changes. DELIVERED is final; FAILED needs an operator reset. */
export const PACKAGE_TRANSITIONS = Object.freeze({
  [P.AVAILABLE]: Object.freeze([P.APPROACHING]),
  [P.APPROACHING]: Object.freeze([P.GRABBED, P.AVAILABLE, P.FAILED]),
  [P.GRABBED]: Object.freeze([P.CARRIED, P.AVAILABLE]),
  [P.CARRIED]: Object.freeze([P.DELIVERED, P.FAILED]),
  [P.DELIVERED]: Object.freeze([]),
  [P.FAILED]: Object.freeze([P.AVAILABLE]),
})

/** Default package: a 50 × 50 mm footprint (the closed jaws' clamp width), 30 mm tall. */
export const DEFAULT_PACKAGE = Object.freeze({ length: 0.05, width: 0.05, height: 0.03, mass: 0.1 })

function assertFinite(name, value) {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`Package ${name} must be a finite number (got ${String(value)})`)
  }
}

function assertPositive(name, value) {
  assertFinite(name, value)
  if (value <= 0) throw new Error(`Package ${name} must be positive (got ${value})`)
}

function assertId(name, value, { optional = false } = {}) {
  if (optional && (value === null || value === undefined)) return
  if (typeof value !== 'string' || !/^[A-Za-z0-9_-]{1,32}$/.test(value)) {
    throw new Error(`Package ${name} must be 1–32 letters, digits, "-" or "_" (got ${String(value)})`)
  }
}

/**
 * Creates a validated, frozen package record.
 * @param {{id: string, x: number, y: number, theta?: number, length?: number, width?: number,
 *          height?: number, mass?: number, origin?: string, destination?: string,
 *          label?: string}} def
 */
export function createPackage(def) {
  if (!def || typeof def !== 'object') throw new Error('Package definition must be an object')
  const spec = { ...DEFAULT_PACKAGE, theta: 0, ...def }
  assertId('id', spec.id)
  assertFinite('x', spec.x)
  assertFinite('y', spec.y)
  assertFinite('theta', spec.theta)
  for (const key of ['length', 'width', 'height', 'mass']) assertPositive(key, spec[key])
  assertId('origin', spec.origin, { optional: true })
  assertId('destination', spec.destination, { optional: true })
  return Object.freeze({
    id: spec.id,
    label: typeof spec.label === 'string' ? spec.label.slice(0, 40) : spec.id,
    x: spec.x,
    y: spec.y,
    theta: spec.theta,
    length: spec.length,
    width: spec.width,
    height: spec.height,
    mass: spec.mass,
    origin: spec.origin ?? null, // station the package waits at
    destination: spec.destination ?? null, // station it must be delivered to
    state: P.AVAILABLE,
    carrier: null, // id of the robot carrying it
    attachment: null, // { dx, dy, dtheta } in the carrier frame while attached
    failure: null, // reason of the last failure
  })
}

/**
 * Returns the package in state `to` with `patch` applied.
 * @throws {Error} if the transition is not allowed
 */
export function transitionPackage(pkg, to, patch = {}) {
  if (!PACKAGE_TRANSITIONS[pkg.state].includes(to)) {
    throw new Error(`Package ${pkg.id}: invalid transition ${pkg.state} → ${to}`)
  }
  return Object.freeze({ ...pkg, ...patch, state: to })
}

export const isAvailable = (pkg) => pkg.state === P.AVAILABLE
export const isAttached = (pkg) => pkg.attachment !== null
export const isDelivered = (pkg) => pkg.state === P.DELIVERED

/** Pose of a point given in a frame `frame` ({x, y, theta}) as {dx, dy, dtheta}. */
export function composePose(frame, { dx, dy, dtheta }) {
  const c = Math.cos(frame.theta)
  const s = Math.sin(frame.theta)
  return { x: frame.x + dx * c - dy * s, y: frame.y + dx * s + dy * c, theta: frame.theta + dtheta }
}

/** Pose `pose` expressed in frame `frame`: the inverse of composePose. */
export function relativePose(frame, pose) {
  const c = Math.cos(frame.theta)
  const s = Math.sin(frame.theta)
  const rx = pose.x - frame.x
  const ry = pose.y - frame.y
  return { dx: rx * c + ry * s, dy: -rx * s + ry * c, dtheta: pose.theta - frame.theta }
}

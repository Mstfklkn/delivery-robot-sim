/**
 * Allocation-free 2D intersection tests used by obstacle sensing and collision.
 *
 * Box: { x, y, theta, length (along its local x), width (along its local y) }
 * Circle: { x, y, radius }
 * Ray directions (dx, dy) must be unit vectors; distances are along the ray.
 */

/**
 * Ray vs oriented box (slab method in the box frame).
 * @param {Float64Array} out - receives [entry, exit] distances
 * @returns {boolean} true if the infinite ray's forward half intersects the box
 */
export function rayBoxInterval(ox, oy, dx, dy, box, out) {
  const c = Math.cos(box.theta)
  const s = Math.sin(box.theta)
  const rx = ox - box.x
  const ry = oy - box.y
  // Origin and direction in box-local coordinates
  const lox = rx * c + ry * s
  const loy = -rx * s + ry * c
  const ldx = dx * c + dy * s
  const ldy = -dx * s + dy * c
  let tMin = -Infinity
  let tMax = Infinity
  for (let i = 0; i < 2; i++) {
    const o = i === 0 ? lox : loy
    const d = i === 0 ? ldx : ldy
    const h = i === 0 ? box.length / 2 : box.width / 2
    if (Math.abs(d) < 1e-12) {
      if (o < -h || o > h) return false
    } else {
      const ta = (-h - o) / d
      const tb = (h - o) / d
      tMin = Math.max(tMin, Math.min(ta, tb))
      tMax = Math.min(tMax, Math.max(ta, tb))
      if (tMin > tMax) return false
    }
  }
  if (tMax < 0) return false
  out[0] = tMin
  out[1] = tMax
  return true
}

/** Ray vs circle. @returns {boolean} hit; out = [entry, exit] */
export function rayCircleInterval(ox, oy, dx, dy, circle, out) {
  const fx = ox - circle.x
  const fy = oy - circle.y
  const b = fx * dx + fy * dy
  const c = fx * fx + fy * fy - circle.radius * circle.radius
  const disc = b * b - c
  if (disc < 0) return false
  const root = Math.sqrt(disc)
  const t1 = -b - root
  const t2 = -b + root
  if (t2 < 0) return false
  out[0] = t1
  out[1] = t2
  return true
}

/** Projection radius of a box onto a unit axis (ax, ay). */
function projectedRadius(box, ax, ay) {
  const c = Math.cos(box.theta)
  const s = Math.sin(box.theta)
  return (box.length / 2) * Math.abs(c * ax + s * ay) + (box.width / 2) * Math.abs(-s * ax + c * ay)
}

function separatedOnAxis(a, b, dx, dy, theta) {
  const ax = Math.cos(theta)
  const ay = Math.sin(theta)
  return Math.abs(dx * ax + dy * ay) > projectedRadius(a, ax, ay) + projectedRadius(b, ax, ay)
}

/** Separating-axis test for two oriented boxes (each box contributes its two edge normals). */
export function boxesOverlap(a, b) {
  const dx = b.x - a.x
  const dy = b.y - a.y
  return !(separatedOnAxis(a, b, dx, dy, a.theta) || separatedOnAxis(a, b, dx, dy, a.theta + Math.PI / 2)
    || separatedOnAxis(a, b, dx, dy, b.theta) || separatedOnAxis(a, b, dx, dy, b.theta + Math.PI / 2))
}

/** Circle vs oriented box: closest point of the box to the circle centre. */
export function circleBoxOverlap(circle, box) {
  const c = Math.cos(box.theta)
  const s = Math.sin(box.theta)
  const rx = circle.x - box.x
  const ry = circle.y - box.y
  const lx = rx * c + ry * s
  const ly = -rx * s + ry * c
  const px = Math.max(-box.length / 2, Math.min(box.length / 2, lx))
  const py = Math.max(-box.width / 2, Math.min(box.width / 2, ly))
  return (lx - px) ** 2 + (ly - py) ** 2 <= circle.radius * circle.radius
}

/**
 * Penetration depth of two oriented boxes: the smallest overlap along the four separating
 * axes (0 when separated). Used to forbid motion that pushes deeper into an obstacle.
 */
function overlapOnAxis(a, b, dx, dy, theta) {
  const ax = Math.cos(theta)
  const ay = Math.sin(theta)
  return projectedRadius(a, ax, ay) + projectedRadius(b, ax, ay) - Math.abs(dx * ax + dy * ay)
}

export function boxesPenetration(a, b) {
  const dx = b.x - a.x
  const dy = b.y - a.y
  const depth = Math.min(
    overlapOnAxis(a, b, dx, dy, a.theta), overlapOnAxis(a, b, dx, dy, a.theta + Math.PI / 2),
    overlapOnAxis(a, b, dx, dy, b.theta), overlapOnAxis(a, b, dx, dy, b.theta + Math.PI / 2),
  )
  return Math.max(0, depth)
}

/** Penetration depth of a circle into an oriented box (0 when separated). */
export function circleBoxPenetration(circle, box) {
  const c = Math.cos(box.theta)
  const s = Math.sin(box.theta)
  const rx = circle.x - box.x
  const ry = circle.y - box.y
  const lx = rx * c + ry * s
  const ly = -rx * s + ry * c
  const hx = box.length / 2
  const hy = box.width / 2
  if (Math.abs(lx) <= hx && Math.abs(ly) <= hy) {
    return circle.radius + Math.min(hx - Math.abs(lx), hy - Math.abs(ly)) // centre inside the box
  }
  const px = Math.max(-hx, Math.min(hx, lx))
  const py = Math.max(-hy, Math.min(hy, ly))
  return Math.max(0, circle.radius - Math.hypot(lx - px, ly - py))
}

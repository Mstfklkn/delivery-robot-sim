/**
 * Track geometry: the single source of truth for both rendering (TrackMesh) and sensing
 * (LDR). Pure math, no Three.js.
 *
 * A track is described by data (see routes.js):
 *   {
 *     lineWidth,                          // tape width (m)
 *     mat?: {minX,maxX,minY,maxY},        // white background; elsewhere is concrete
 *     paths: [{ id, start:{x,y,theta}, commands:[
 *       { type:'straight', length }, { type:'left'|'right', radius, angle(deg) },
 *       { type:'gap', length }            // advances without tape (disconnected segments)
 *     ]}],
 *     markers?: [{ id, type, pathId, s, length, width }],   // black rectangles centred on a path
 *     stations?: [{ id, type, pathId, s, label? }],          // named poses along a path
 *   }
 * Paths are built like a turtle, so consecutive segments are always tangent-continuous.
 * Separate paths may cross each other (intersections).
 */
import { normalizeAngle } from '../simulation/Physics.js'

/** Diffuse reflectance of the floor surfaces (0 = black, 1 = white). */
export const SURFACE_REFLECTANCE = Object.freeze({ line: 0, mat: 1, floor: 0.55 })

const TWO_PI = 2 * Math.PI
const DEG = Math.PI / 180

function assertPositive(name, value) {
  if (typeof value !== 'number' || !Number.isFinite(value) || value <= 0) {
    throw new Error(`Track ${name} must be a positive number (got ${String(value)})`)
  }
}

function lineSegment(pathId, kind, s0, x0, y0, theta, length) {
  const x1 = x0 + length * Math.cos(theta)
  const y1 = y0 + length * Math.sin(theta)
  return { pathId, kind, type: 'line', s0, length, x0, y0, x1, y1, theta }
}

function arcSegment(pathId, kind, s0, x0, y0, theta, radius, angleRad) {
  const sign = kind === 'left' ? 1 : -1
  // Centre lies to the left (left turn) or right (right turn) of the heading
  const cx = x0 - sign * radius * Math.sin(theta)
  const cy = y0 + sign * radius * Math.cos(theta)
  const a0 = theta - sign * (Math.PI / 2) // angle of the start point seen from the centre
  const sweep = sign * angleRad
  return { pathId, kind, type: 'arc', s0, length: radius * angleRad, cx, cy, radius, a0, sweep, theta0: theta }
}

/** Pose at distance `d` (0..length) along a segment. */
function segmentPose(seg, d) {
  if (seg.type === 'line') {
    return { x: seg.x0 + d * Math.cos(seg.theta), y: seg.y0 + d * Math.sin(seg.theta), theta: seg.theta }
  }
  const a = seg.a0 + Math.sign(seg.sweep) * (d / seg.radius)
  return {
    x: seg.cx + seg.radius * Math.cos(a),
    y: seg.cy + seg.radius * Math.sin(a),
    theta: normalizeAngle(seg.theta0 + Math.sign(seg.sweep) * (d / seg.radius)),
  }
}

/** Distance from (px, py) to a segment's centreline. Allocation-free. */
function distanceToSegment(seg, px, py) {
  if (seg.type === 'line') {
    const dx = seg.x1 - seg.x0
    const dy = seg.y1 - seg.y0
    const t = Math.max(0, Math.min(1, ((px - seg.x0) * dx + (py - seg.y0) * dy) / (dx * dx + dy * dy)))
    return Math.hypot(px - (seg.x0 + t * dx), py - (seg.y0 + t * dy))
  }
  const angle = Math.atan2(py - seg.cy, px - seg.cx)
  // Angular offset from the arc start, measured in the sweep direction, in [0, 2PI)
  const raw = seg.sweep >= 0 ? angle - seg.a0 : seg.a0 - angle
  const offset = ((raw % TWO_PI) + TWO_PI) % TWO_PI
  if (offset <= Math.abs(seg.sweep)) return Math.abs(Math.hypot(px - seg.cx, py - seg.cy) - seg.radius)
  const end = seg.a0 + seg.sweep
  return Math.min(
    Math.hypot(px - (seg.cx + seg.radius * Math.cos(seg.a0)), py - (seg.cy + seg.radius * Math.sin(seg.a0))),
    Math.hypot(px - (seg.cx + seg.radius * Math.cos(end)), py - (seg.cy + seg.radius * Math.sin(end))),
  )
}

/** Closest point on a segment to (px, py): returns { d (arc length within the segment), distance }. */
function projectOntoSegment(seg, px, py) {
  if (seg.type === 'line') {
    const dx = seg.x1 - seg.x0
    const dy = seg.y1 - seg.y0
    const t = Math.max(0, Math.min(1, ((px - seg.x0) * dx + (py - seg.y0) * dy) / (dx * dx + dy * dy)))
    return { d: t * seg.length, distance: Math.hypot(px - (seg.x0 + t * dx), py - (seg.y0 + t * dy)) }
  }
  const angle = Math.atan2(py - seg.cy, px - seg.cx)
  const raw = seg.sweep >= 0 ? angle - seg.a0 : seg.a0 - angle
  const offset = ((raw % TWO_PI) + TWO_PI) % TWO_PI
  const sweep = Math.abs(seg.sweep)
  if (offset <= sweep) {
    return { d: offset * seg.radius, distance: Math.abs(Math.hypot(px - seg.cx, py - seg.cy) - seg.radius) }
  }
  // Outside the swept angle: nearest endpoint
  const start = segmentPose(seg, 0)
  const end = segmentPose(seg, seg.length)
  const ds = Math.hypot(px - start.x, py - start.y)
  const de = Math.hypot(px - end.x, py - end.y)
  return ds <= de ? { d: 0, distance: ds } : { d: seg.length, distance: de }
}

function segmentBounds(seg, margin) {
  if (seg.type === 'line') {
    return {
      minX: Math.min(seg.x0, seg.x1) - margin, maxX: Math.max(seg.x0, seg.x1) + margin,
      minY: Math.min(seg.y0, seg.y1) - margin, maxY: Math.max(seg.y0, seg.y1) + margin,
    }
  }
  // Conservative: the full circle's box
  const r = seg.radius + margin
  return { minX: seg.cx - r, maxX: seg.cx + r, minY: seg.cy - r, maxY: seg.cy + r }
}

const inBounds = (b, x, y) => x >= b.minX && x <= b.maxX && y >= b.minY && y <= b.maxY

function compilePath(path) {
  if (!path || typeof path.id !== 'string') throw new Error('Track path requires a string id')
  if (!Array.isArray(path.commands) || path.commands.length === 0) {
    throw new Error(`Track path "${path.id}" needs at least one command`)
  }
  const start = path.start
  if (!start || !['x', 'y', 'theta'].every((k) => Number.isFinite(start[k]))) {
    throw new Error(`Track path "${path.id}" needs a finite start pose {x, y, theta}`)
  }
  let { x, y, theta } = path.start
  let s = 0
  const segments = []
  const pieces = [] // every advancing piece, including gaps, for pose lookup
  for (const cmd of path.commands) {
    if (cmd.type === 'straight' || cmd.type === 'gap') {
      assertPositive('length', cmd.length)
      const seg = lineSegment(path.id, cmd.type === 'gap' ? 'gap' : 'straight', s, x, y, theta, cmd.length)
      pieces.push(seg)
      if (cmd.type === 'straight') segments.push(seg)
      ;({ x1: x, y1: y } = seg)
    } else if (cmd.type === 'left' || cmd.type === 'right') {
      assertPositive('radius', cmd.radius)
      assertPositive('angle', cmd.angle)
      const seg = arcSegment(path.id, cmd.type, s, x, y, theta, cmd.radius, cmd.angle * DEG)
      pieces.push(seg)
      segments.push(seg)
      ;({ x, y, theta } = segmentPose(seg, seg.length))
    } else {
      throw new Error(`Unknown track command "${cmd.type}" in path "${path.id}"`)
    }
    s += pieces[pieces.length - 1].length
  }
  return { id: path.id, length: s, pieces, segments }
}

function compileMarker(marker, pathPose) {
  ;['length', 'width'].forEach((k) => assertPositive(`marker ${k}`, marker[k]))
  const centre = pathPose(marker.pathId, marker.s)
  return Object.freeze({
    ...marker, x: centre.x, y: centre.y, theta: centre.theta,
    cos: Math.cos(centre.theta), sin: Math.sin(centre.theta),
  })
}

export class Track {
  constructor(definition) {
    assertPositive('lineWidth', definition.lineWidth)
    if (!Array.isArray(definition.paths) || definition.paths.length === 0) {
      throw new Error('Track requires at least one path')
    }
    const ids = definition.paths.map((p) => p.id)
    if (new Set(ids).size !== ids.length) throw new Error('Track has duplicate path ids')

    this.definition = definition
    this.lineWidth = definition.lineWidth
    this.halfWidth = definition.lineWidth / 2
    this.mat = definition.mat ? Object.freeze({ ...definition.mat }) : null
    const compiled = definition.paths.map(compilePath)
    this.pathIndex = new Map(compiled.map((p) => [p.id, p]))
    this.paths = Object.freeze(compiled.map((p) => Object.freeze({ id: p.id, length: p.length })))
    this.segments = Object.freeze(compiled.flatMap((p) => p.segments).map((seg) =>
      Object.freeze({ ...seg, bounds: Object.freeze(segmentBounds(seg, this.halfWidth)) })))
    this.markers = Object.freeze((definition.markers ?? []).map((m) => compileMarker(m, this.pathPose.bind(this))))
    this.stations = Object.freeze((definition.stations ?? []).map((st) =>
      Object.freeze({ ...st, pose: Object.freeze(this.pathPose(st.pathId, st.s)) })))
    Object.freeze(this)
  }

  getPath(pathId) {
    const path = this.pathIndex.get(pathId)
    if (!path) throw new Error(`Unknown track path "${pathId}"`)
    return path
  }

  pathLength(pathId) {
    return this.getPath(pathId).length
  }

  /** Pose at arc length `s` along a path (clamped to the path). */
  pathPose(pathId, s) {
    const path = this.getPath(pathId)
    const clamped = Math.max(0, Math.min(path.length, s))
    const piece = path.pieces.find((p) => clamped <= p.s0 + p.length + 1e-12) ?? path.pieces[path.pieces.length - 1]
    return segmentPose(piece, clamped - piece.s0)
  }

  /**
   * Projects a point onto a path's centreline (including gap pieces).
   * @returns {{s: number, distance: number}} arc length of the closest point and its distance
   */
  projectToPath(pathId, x, y) {
    let best = { s: 0, distance: Infinity }
    for (const piece of this.getPath(pathId).pieces) {
      const { d, distance } = projectOntoSegment(piece, x, y)
      if (distance < best.distance) best = { s: piece.s0 + d, distance }
    }
    return best
  }

  stationPose(id) {
    const station = this.stations.find((st) => st.id === id)
    if (!station) throw new Error(`Unknown track station "${id}"`)
    return { ...station.pose }
  }

  /** Distance from a point to the nearest tape centreline (m). */
  distanceToLine(x, y) {
    let best = Infinity
    for (const seg of this.segments) best = Math.min(best, distanceToSegment(seg, x, y))
    return best
  }

  /** Marker whose rectangle contains the point, or null. */
  markerAt(x, y) {
    for (const m of this.markers) {
      const dx = x - m.x
      const dy = y - m.y
      const along = dx * m.cos + dy * m.sin
      const across = -dx * m.sin + dy * m.cos
      if (Math.abs(along) <= m.length / 2 && Math.abs(across) <= m.width / 2) return m
    }
    return null
  }

  /** True if the point is on black tape (a line segment or a marker). Allocation-free. */
  isBlackAt(x, y) {
    for (const seg of this.segments) {
      if (inBounds(seg.bounds, x, y) && distanceToSegment(seg, x, y) <= this.halfWidth) return true
    }
    return this.markerAt(x, y) !== null
  }

  /** Floor reflectance at a point: black tape, white mat, or concrete outside the mat. */
  reflectanceAt(x, y) {
    if (this.isBlackAt(x, y)) return SURFACE_REFLECTANCE.line
    if (!this.mat || inBounds(this.mat, x, y)) return SURFACE_REFLECTANCE.mat
    return SURFACE_REFLECTANCE.floor
  }
}

/** Validates and compiles a track definition. */
export function buildTrack(definition) {
  for (const item of [...(definition.markers ?? []), ...(definition.stations ?? [])]) {
    if (!definition.paths?.some((p) => p.id === item.pathId)) {
      throw new Error(`"${item.id}" references unknown path "${item.pathId}"`)
    }
    if (!Number.isFinite(item.s)) throw new Error(`"${item.id}" needs a finite path position s`)
  }
  const track = new Track(definition)
  for (const item of [...(definition.markers ?? []), ...(definition.stations ?? [])]) {
    if (item.s < 0 || item.s > track.pathLength(item.pathId)) {
      throw new Error(`"${item.id}" at s = ${item.s} is outside path "${item.pathId}"`)
    }
  }
  return track
}

/**
 * Navigation graph derived automatically from the track geometry.
 *
 * Nodes: stations (and marker pads without a station), path ends, crossings between paths
 * and T-joins (a path ending on another). Edges: the stretches of tape between consecutive
 * nodes along each path, in both directions, with length (arc length) and the headings at
 * departure and arrival. Because nodes come from the same compiled Track the sensors and
 * renderer use, the map can never disagree with the tape.
 */
import { normalizeAngle } from '../simulation/Physics.js'

export const NODE_TYPES = Object.freeze({
  STATION: 'STATION',
  FOUR_WAY: 'FOUR_WAY',
  T_JUNCTION: 'T_JUNCTION',
  CORNER: 'CORNER', // two branches at an angle (decision-free join of two paths)
  PASS: 'PASS', // two opposite branches without a station
  DEAD_END: 'DEAD_END',
})

export const TURN = Object.freeze({ STRAIGHT: 'STRAIGHT', LEFT: 'LEFT', RIGHT: 'RIGHT', U_TURN: 'U_TURN' })

/** What the two LDRs are expected to observe when the sensors reach a node. */
export const SIGNATURE = Object.freeze({
  BOTH: 'BOTH', // a crossing bar under both sensors (four-way, T approached from its stem)
  LEFT: 'LEFT', // a side branch under the left sensor
  RIGHT: 'RIGHT',
  LINE_END: 'LINE_END', // the tape ends (dead end)
  MARKER: 'MARKER', // a station marker pad (both black ≥ marker dwell)
  NONE: 'NONE', // nothing visible (station without a pad): odometry only
})

const SAMPLE_STEP = 0.01 // m, scan resolution for path intersections
const TOUCH = 2e-4 // m, centrelines closer than this intersect
const MERGE = 0.02 // m, events closer than this are the same node
const STRAIGHT_LIMIT = Math.PI / 6 // |Δheading| below 30° is "straight"
const U_TURN_LIMIT = (5 * Math.PI) / 6 // above 150° is a U-turn

/** Turn decision for arriving with `headingIn` and leaving with `headingOut`. */
export function classifyTurn(headingIn, headingOut) {
  const rel = normalizeAngle(headingOut - headingIn)
  if (Math.abs(rel) < STRAIGHT_LIMIT) return TURN.STRAIGHT
  if (Math.abs(rel) > U_TURN_LIMIT) return TURN.U_TURN
  return rel > 0 ? TURN.LEFT : TURN.RIGHT
}

/** Ternary search for the minimum of f on [a, b]. */
function minimise(f, a, b) {
  let lo = a
  let hi = b
  for (let i = 0; i < 60; i++) {
    const m1 = lo + (hi - lo) / 3
    const m2 = hi - (hi - lo) / 3
    if (f(m1) < f(m2)) hi = m2
    else lo = m1
  }
  return (lo + hi) / 2
}

/** Points where path P touches path Q (crossings and T-joins), as arc lengths on P. */
function intersections(track, pathP, pathQ) {
  const distance = (s) => {
    const p = track.pathPose(pathP.id, s)
    return track.projectToPath(pathQ.id, p.x, p.y).distance
  }
  const n = Math.ceil(pathP.length / SAMPLE_STEP)
  const samples = Array.from({ length: n + 1 }, (_, i) => Math.min(pathP.length, i * SAMPLE_STEP))
  const values = samples.map(distance)
  const found = []
  values.forEach((v, i) => {
    const isMin = (i === 0 || v <= values[i - 1]) && (i === n || v <= values[i + 1])
    if (!isMin || v > SAMPLE_STEP) return
    const s = minimise(distance, samples[Math.max(0, i - 1)], samples[Math.min(n, i + 1)])
    if (distance(s) < TOUCH) found.push(s)
  })
  return found
}

function collectEvents(track) {
  const events = [] // { pathId, s, x, y, station? }
  const add = (pathId, s, extra = {}) => {
    const p = track.pathPose(pathId, s)
    events.push({ pathId, s, x: p.x, y: p.y, ...extra })
  }
  for (const path of track.paths) {
    add(path.id, 0)
    add(path.id, path.length)
  }
  for (const P of track.paths) {
    for (const Q of track.paths) {
      if (P.id >= Q.id) continue
      for (const s of intersections(track, P, Q)) {
        const p = track.pathPose(P.id, s)
        add(P.id, s)
        add(Q.id, track.projectToPath(Q.id, p.x, p.y).s)
      }
    }
  }
  const markerOwners = new Set(track.stations.map((st) => st.marker).filter(Boolean))
  for (const st of track.stations) add(st.pathId, st.s, { station: st.id, marker: st.marker ?? null, label: st.label ?? st.id })
  for (const m of track.markers) {
    if (!markerOwners.has(m.id)) add(m.pathId, m.s, { station: m.id, marker: m.id, label: m.label ?? m.id })
  }
  return events
}

/** Groups events into nodes by position (stations get their own id). */
function clusterNodes(events) {
  const clusters = []
  for (const e of events) {
    const c = clusters.find((cl) => Math.hypot(cl.x - e.x, cl.y - e.y) < MERGE)
    if (c) {
      c.events.push(e)
      if (e.station) Object.assign(c, { station: e.station, marker: e.marker, label: e.label })
    } else {
      clusters.push({ x: e.x, y: e.y, events: [e], station: e.station ?? null, marker: e.marker ?? null, label: e.label ?? null })
    }
  }
  return clusters
}

function nodeType(cluster, outHeadings) {
  if (cluster.station) return NODE_TYPES.STATION
  if (outHeadings.length <= 1) return NODE_TYPES.DEAD_END
  if (outHeadings.length >= 4) return NODE_TYPES.FOUR_WAY
  if (outHeadings.length === 3) return NODE_TYPES.T_JUNCTION
  const rel = Math.abs(normalizeAngle(outHeadings[0] - outHeadings[1]))
  return rel > U_TURN_LIMIT ? NODE_TYPES.PASS : NODE_TYPES.CORNER
}

export class NavigationGraph {
  constructor(nodes, edges) {
    this.nodes = nodes
    this.edges = edges
    this.nodeIndex = new Map(nodes.map((n) => [n.id, n]))
    this.edgeIndex = new Map(edges.map((e) => [e.id, e]))
    this.outgoing = new Map(nodes.map((n) => [n.id, edges.filter((e) => e.from === n.id)]))
    Object.freeze(this)
  }

  node(id) {
    const node = this.nodeIndex.get(id)
    if (!node) throw new Error(`Unknown navigation node "${id}"`)
    return node
  }

  edge(id) {
    const edge = this.edgeIndex.get(id)
    if (!edge) throw new Error(`Unknown navigation edge "${id}"`)
    return edge
  }

  edgesFrom(nodeId) {
    return this.outgoing.get(nodeId) ?? []
  }

  /** Station-like nodes (navigation targets) in a stable order. */
  get stations() {
    return this.nodes.filter((n) => n.type === NODE_TYPES.STATION || n.type === NODE_TYPES.DEAD_END)
  }
}

/** @param {import('../environment/TrackGeometry.js').Track} track */
export function buildNavigationGraph(track) {
  const clusters = clusterNodes(collectEvents(track))
  const counters = {}
  const nodeIdOf = new Map()

  // Per path: ordered, de-duplicated node stops
  const stops = new Map(track.paths.map((p) => [p.id, []]))
  clusters.forEach((c) => {
    for (const e of c.events) {
      const list = stops.get(e.pathId)
      // The same node may appear twice on one path (a closed loop's start and end)
      if (!list.some((stop) => stop.cluster === c && Math.abs(stop.s - e.s) < MERGE)) list.push({ s: e.s, cluster: c })
    }
  })

  const rawEdges = []
  for (const [pathId, list] of stops) {
    const sorted = [...list].sort((a, b) => a.s - b.s)
    for (let i = 0; i + 1 < sorted.length; i++) {
      const a = sorted[i]
      const b = sorted[i + 1]
      if (b.s - a.s < MERGE) continue
      const ta = track.pathPose(pathId, a.s).theta
      const tb = track.pathPose(pathId, b.s).theta
      rawEdges.push({ pathId, a: a.cluster, b: b.cluster, sA: a.s, sB: b.s, thetaA: ta, thetaB: tb })
    }
  }

  // Node ids and types need the branch headings
  const headingsAt = new Map(clusters.map((c) => [c, []]))
  for (const r of rawEdges) {
    headingsAt.get(r.a).push(r.thetaA)
    headingsAt.get(r.b).push(normalizeAngle(r.thetaB + Math.PI))
  }
  const nodes = clusters.map((c) => {
    const type = nodeType(c, headingsAt.get(c))
    const prefix = { FOUR_WAY: 'X', T_JUNCTION: 'T', CORNER: 'C', PASS: 'P', DEAD_END: 'DE' }[type]
    counters[prefix] = (counters[prefix] ?? 0) + 1
    const id = c.station ?? `${prefix}${counters[prefix]}`
    nodeIdOf.set(c, id)
    return Object.freeze({
      id, type, x: c.x, y: c.y, marker: c.marker, label: c.label ?? id,
      branches: Object.freeze([...headingsAt.get(c)]),
    })
  })

  const edges = []
  rawEdges.forEach((r, i) => {
    const from = nodeIdOf.get(r.a)
    const to = nodeIdOf.get(r.b)
    const length = r.sB - r.sA
    const fwd = `E${i}+`
    const rev = `E${i}-`
    edges.push(Object.freeze({
      id: fwd, reverseId: rev, from, to, pathId: r.pathId, sFrom: r.sA, sTo: r.sB, length, direction: 1,
      headingOut: normalizeAngle(r.thetaA), headingIn: normalizeAngle(r.thetaB),
    }))
    edges.push(Object.freeze({
      id: rev, reverseId: fwd, from: to, to: from, pathId: r.pathId, sFrom: r.sB, sTo: r.sA, length, direction: -1,
      headingOut: normalizeAngle(r.thetaB + Math.PI), headingIn: normalizeAngle(r.thetaA + Math.PI),
    }))
  })
  return new NavigationGraph(Object.freeze(nodes), Object.freeze(edges))
}

/**
 * What the LDRs should observe when the sensors reach `nodeId` while travelling with
 * `headingIn`: depends on which branches lie to the left / right of the approach.
 */
export function expectedSignature(graph, nodeId, headingIn) {
  const node = graph.node(nodeId)
  const others = node.branches.map((h) => classifyTurn(headingIn, h)).filter((t) => t !== TURN.U_TURN)
  const left = others.includes(TURN.LEFT)
  const right = others.includes(TURN.RIGHT)
  if (left && right) return SIGNATURE.BOTH
  if (left) return SIGNATURE.LEFT
  if (right) return SIGNATURE.RIGHT
  if (node.marker) return SIGNATURE.MARKER // a pad is the stronger cue, even where the tape ends
  return others.length === 0 ? SIGNATURE.LINE_END : SIGNATURE.NONE
}

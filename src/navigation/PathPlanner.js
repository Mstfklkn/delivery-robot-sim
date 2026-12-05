/**
 * Shortest-path planning on the NavigationGraph.
 *
 * Search state = (node, edge used to arrive), so turn costs depend on the direction of
 * travel: cost = Σ edge length + a penalty per turn (a 90° turn takes time and is less
 * accurate than going straight) + a larger penalty for a U-turn. Dijkstra by default; A*
 * uses the straight-line distance to the goal, which never over-estimates the remaining
 * cost (edges follow the tape, which is never shorter than the straight line), so both
 * return the same optimum.
 *
 * Start: either at a node with the robot's heading, or part-way along an edge (after an
 * obstacle or a line break), where the robot may continue or turn back.
 */
import { classifyTurn, TURN } from './NavigationGraph.js'

export const PLANNER_COSTS = Object.freeze({ turn: 0.3, uTurn: 0.8 })

const turnPenalty = (turn) => (turn === TURN.U_TURN ? PLANNER_COSTS.uTurn : turn === TURN.STRAIGHT ? 0 : PLANNER_COSTS.turn)

/** Minimal binary-heap priority queue keyed by `priority`. */
class MinQueue {
  constructor() {
    this.items = []
  }

  get size() {
    return this.items.length
  }

  push(item) {
    const a = this.items
    a.push(item)
    let i = a.length - 1
    while (i > 0) {
      const parent = (i - 1) >> 1
      if (a[parent].priority <= a[i].priority) break
      ;[a[parent], a[i]] = [a[i], a[parent]]
      i = parent
    }
  }

  pop() {
    const a = this.items
    const top = a[0]
    const last = a.pop()
    if (a.length > 0) {
      a[0] = last
      let i = 0
      for (;;) {
        const l = 2 * i + 1
        const r = l + 1
        let m = i
        if (l < a.length && a[l].priority < a[m].priority) m = l
        if (r < a.length && a[r].priority < a[m].priority) m = r
        if (m === i) break
        ;[a[m], a[i]] = [a[i], a[m]]
        i = m
      }
    }
    return top
  }
}

/** Initial search states for the start description. */
function initialStates(graph, start, unavailable) {
  if (start.nodeId !== undefined) {
    graph.node(start.nodeId)
    return [{ nodeId: start.nodeId, headingIn: start.heading, cost: 0, length: 0, steps: [], nodes: [start.nodeId] }]
  }
  const edge = graph.edge(start.edgeId)
  const travelled = Math.max(0, Math.min(edge.length, start.travelled))
  const states = []
  if (!unavailable.has(edge.id)) {
    const remaining = edge.length - travelled
    states.push({
      nodeId: edge.to, headingIn: edge.headingIn, cost: remaining, length: remaining,
      steps: [{ edgeId: edge.id, from: null, to: edge.to, decision: 'CONTINUE', length: remaining }],
      nodes: [null, edge.to],
    })
  }
  // Turning back along the current edge is always physically possible (the line is behind us)
  const reverse = graph.edge(edge.reverseId)
  states.push({
    nodeId: reverse.to, headingIn: reverse.headingIn, cost: travelled + PLANNER_COSTS.uTurn, length: travelled,
    steps: [{ edgeId: reverse.id, from: null, to: reverse.to, decision: TURN.U_TURN, length: travelled }],
    nodes: [null, reverse.to],
  })
  return states
}

/**
 * @param {import('./NavigationGraph.js').NavigationGraph} graph
 * @param {{nodeId: string, heading: number} | {edgeId: string, travelled: number}} start
 * @param {string} goalId
 * @param {{unavailable?: Set<string>, algorithm?: 'dijkstra'|'astar'}} [options]
 * @returns {{goal, cost, length, steps: object[], nodes: (string|null)[]} | null} null if unreachable
 */
export function planRoute(graph, start, goalId, { unavailable = new Set(), algorithm = 'dijkstra' } = {}) {
  const goal = graph.node(goalId)
  const h = algorithm === 'astar' ? (id) => {
    const n = graph.node(id)
    return Math.hypot(n.x - goal.x, n.y - goal.y)
  } : () => 0

  const queue = new MinQueue()
  const best = new Map()
  for (const s of initialStates(graph, start, unavailable)) queue.push({ ...s, priority: s.cost + h(s.nodeId) })

  while (queue.size > 0) {
    const state = queue.pop()
    if (state.nodeId === goalId) {
      return Object.freeze({ goal: goalId, cost: state.cost, length: state.length, steps: state.steps, nodes: state.nodes })
    }
    const key = `${state.nodeId}|${state.steps.at(-1)?.edgeId ?? 'start'}`
    if (best.has(key) && best.get(key) <= state.cost) continue
    best.set(key, state.cost)
    for (const edge of graph.edgesFrom(state.nodeId)) {
      if (unavailable.has(edge.id)) continue
      const decision = classifyTurn(state.headingIn, edge.headingOut)
      const cost = state.cost + edge.length + turnPenalty(decision)
      queue.push({
        nodeId: edge.to, headingIn: edge.headingIn, cost, length: state.length + edge.length,
        steps: [...state.steps, { edgeId: edge.id, from: edge.from, to: edge.to, decision, length: edge.length }],
        nodes: [...state.nodes, edge.to], priority: cost + h(edge.to),
      })
    }
  }
  return null
}

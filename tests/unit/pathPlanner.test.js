import { describe, it, expect } from 'vitest'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { WAREHOUSE_NETWORK } from '../../src/environment/routes.js'
import { buildNavigationGraph, TURN } from '../../src/navigation/NavigationGraph.js'
import { planRoute, PLANNER_COSTS } from '../../src/navigation/PathPlanner.js'

const graph = buildNavigationGraph(buildTrack(WAREHOUSE_NETWORK))
const at = (x, y) => graph.nodes.find((n) => Math.hypot(n.x - x, n.y - y) < 0.02).id
const J = {
  AB: at(-1.5, -1), AD: at(0.3, -1), AF: at(1.6, -1), BD: at(0.3, 0), BF: at(1.6, 0), CD: at(0.3, 1), CF: at(1.6, 1),
  DEeast: at(2.3, -1),
}
const edgeBetween = (a, b) => graph.edgesFrom(a).find((e) => e.to === b)
const blockBoth = (a, b) => {
  const e = edgeBetween(a, b)
  return [e.id, e.reverseId]
}
const fromStart = { nodeId: 'START', heading: 0 }

describe('planRoute (Dijkstra / A*)', () => {
  it('finds the shortest-cost route START → DELIVERY through the four-way crossing', () => {
    const plan = planRoute(graph, fromStart, 'DELIVERY')
    expect(plan.nodes).toEqual(['START', J.AB, J.AD, J.BD, J.CD, 'DELIVERY'])
    expect(plan.steps.map((s) => s.decision)).toEqual([TURN.STRAIGHT, TURN.STRAIGHT, TURN.LEFT, TURN.STRAIGHT, TURN.RIGHT])
    expect(plan.length).toBeCloseTo(0.6 + 1.8 + 1.0 + 1.0 + 0.65, 6)
    expect(plan.cost).toBeCloseTo(plan.length + 2 * PLANNER_COSTS.turn, 6)
  })

  it('A* and Dijkstra agree on every station pair', () => {
    for (const a of graph.stations) {
      for (const b of graph.stations) {
        if (a.id === b.id) continue
        const start = { nodeId: a.id, heading: graph.edgesFrom(a.id)[0].headingOut }
        const d = planRoute(graph, start, b.id, { algorithm: 'dijkstra' })
        const s = planRoute(graph, start, b.id, { algorithm: 'astar' })
        expect(s.cost, `${a.id}→${b.id}`).toBeCloseTo(d.cost, 9)
      }
    }
  })

  it('selects an alternative route when an edge is unavailable', () => {
    const unavailable = new Set(blockBoth(J.AD, J.BD))
    const plan = planRoute(graph, fromStart, 'DELIVERY', { unavailable })
    expect(plan.nodes).toEqual(['START', J.AB, 'PICKUP', J.BD, J.CD, 'DELIVERY'])
    expect(plan.steps.map((s) => s.decision)).toEqual([TURN.STRAIGHT, TURN.LEFT, TURN.STRAIGHT, TURN.LEFT, TURN.RIGHT])
  })

  it('falls back to the longer eastern route when two aisles are blocked', () => {
    const unavailable = new Set([...blockBoth(J.AD, J.BD), ...blockBoth(J.AB, 'PICKUP')])
    const plan = planRoute(graph, fromStart, 'DELIVERY', { unavailable })
    expect(plan.nodes).toEqual(['START', J.AB, J.AD, J.AF, J.BF, J.CF, 'DELIVERY'])
  })

  it('reports an unreachable target (null) when every route is blocked', () => {
    const unavailable = new Set([...blockBoth('START', J.AB)])
    expect(planRoute(graph, fromStart, 'DELIVERY', { unavailable })).toBeNull()
  })

  it('plans a U-turn at the start when the robot faces away from the target', () => {
    const plan = planRoute(graph, { nodeId: 'DELIVERY', heading: 0 }, 'START')
    expect(plan.steps[0].decision).toBe(TURN.U_TURN)
    expect(plan.nodes[1]).toBe(J.CD)
  })

  it('plans from a point part-way along an edge: continue, or turn back when ahead is blocked', () => {
    const e = edgeBetween(J.AD, J.BD) // heading north on D
    const cont = planRoute(graph, { edgeId: e.id, travelled: 0.3 }, 'DELIVERY')
    expect(cont.steps[0]).toMatchObject({ edgeId: e.id, decision: 'CONTINUE' })
    expect(cont.steps[0].length).toBeCloseTo(0.7)

    const unavailable = new Set(blockBoth(J.AD, J.BD))
    const back = planRoute(graph, { edgeId: e.id, travelled: 0.3 }, 'DELIVERY', { unavailable })
    expect(back.steps[0]).toMatchObject({ edgeId: e.reverseId, decision: TURN.U_TURN })
    expect(back.steps[0].length).toBeCloseTo(0.3)
    expect(back.nodes.slice(0, 2)).toEqual([null, J.AD])
  })

  it('can target a dead end and leaves it with a U-turn', () => {
    const toDeadEnd = planRoute(graph, fromStart, J.DEeast)
    expect(toDeadEnd.nodes.at(-1)).toBe(J.DEeast)
    const out = planRoute(graph, { nodeId: J.DEeast, heading: 0 }, 'END')
    expect(out.steps[0].decision).toBe(TURN.U_TURN)
  })

  it('returns an empty plan when already at the target and rejects unknown targets', () => {
    expect(planRoute(graph, fromStart, 'START').steps).toEqual([])
    expect(() => planRoute(graph, fromStart, 'NOWHERE')).toThrow(/Unknown/)
  })
})

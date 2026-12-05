import { describe, it, expect } from 'vitest'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { WAREHOUSE_NETWORK, DEFAULT_ROUTE } from '../../src/environment/routes.js'
import { buildNavigationGraph, NODE_TYPES as N, classifyTurn, TURN } from '../../src/navigation/NavigationGraph.js'

const graph = buildNavigationGraph(buildTrack(WAREHOUSE_NETWORK))
const nodeAt = (x, y) => graph.nodes.find((n) => Math.hypot(n.x - x, n.y - y) < 0.02)

describe('buildNavigationGraph — warehouse network', () => {
  it('creates a node for every station, junction and path end (15 nodes)', () => {
    expect(graph.nodes).toHaveLength(15)
    for (const id of ['START', 'PICKUP', 'DELIVERY', 'END']) expect(graph.node(id).type).toBe(N.STATION)
  })

  it('classifies junctions by their branches', () => {
    expect(nodeAt(0.3, 0).type).toBe(N.FOUR_WAY) // D crosses B
    for (const [x, y] of [[-1.5, -1], [0.3, -1], [1.6, -1], [1.6, 0], [0.3, 1], [1.6, 1]]) {
      expect(nodeAt(x, y).type, `${x},${y}`).toBe(N.T_JUNCTION)
    }
    for (const [x, y] of [[-2.3, -1], [2.3, -1], [-0.6, 1], [2.3, 1]]) {
      expect(nodeAt(x, y).type, `${x},${y}`).toBe(N.DEAD_END)
    }
  })

  it('creates two directed edges per traversable segment with lengths and headings', () => {
    expect(graph.edges).toHaveLength(34)
    const start = graph.node('START')
    const jab = nodeAt(-1.5, -1)
    const e = graph.edgesFrom(start.id).find((edge) => edge.to === jab.id)
    expect(e.length).toBeCloseTo(0.6)
    expect(e.headingOut).toBeCloseTo(0)
    expect(e.headingIn).toBeCloseTo(0)
    const back = graph.edge(e.reverseId)
    expect(back.from).toBe(jab.id)
    expect(back.to).toBe(start.id)
    expect(Math.abs(back.headingOut)).toBeCloseTo(Math.PI)
  })

  it('measures edge length along curved paths (corner arc on B)', () => {
    const jab = nodeAt(-1.5, -1)
    const e = graph.edgesFrom(jab.id).find((edge) => edge.to === 'PICKUP')
    expect(e.length).toBeCloseTo(0.75 + 0.25 * (Math.PI / 2) + 0.65, 4)
    expect(e.headingOut).toBeCloseTo(Math.PI / 2) // leaves north
    expect(e.headingIn).toBeCloseTo(0) // arrives heading east after the corner
  })

  it('links station nodes to their marker pads', () => {
    expect(graph.node('PICKUP').marker).toBe('pickup-pad')
    expect(graph.node('START').marker).toBeNull()
  })

  it('every edge lies on the tape (graph and track geometry agree)', () => {
    const track = buildTrack(WAREHOUSE_NETWORK)
    for (const e of graph.edges) {
      for (const f of [0, 0.25, 0.5, 0.75, 1]) {
        const s = e.sFrom + (e.sTo - e.sFrom) * f
        const p = track.pathPose(e.pathId, s)
        expect(track.isBlackAt(p.x, p.y), `${e.id}@${f}`).toBe(true)
      }
    }
  })
})

describe('buildNavigationGraph — line route (Phase 2)', () => {
  const g = buildNavigationGraph(buildTrack(DEFAULT_ROUTE))

  it('finds the four-way intersection and turns the delivery marker into a station node', () => {
    expect(g.nodes.filter((n) => n.type === N.FOUR_WAY)).toHaveLength(1)
    expect(g.node('delivery').type).toBe(N.STATION)
    expect(g.node('start').type).toBe(N.STATION)
    expect(g.node('end').type).toBe(N.STATION)
  })
})

describe('classifyTurn', () => {
  it('maps the heading change at a node to a decision', () => {
    expect(classifyTurn(0, 0.1)).toBe(TURN.STRAIGHT)
    expect(classifyTurn(0, Math.PI / 2)).toBe(TURN.LEFT)
    expect(classifyTurn(Math.PI / 2, 0)).toBe(TURN.RIGHT)
    expect(classifyTurn(0, Math.PI)).toBe(TURN.U_TURN)
    expect(classifyTurn(3, -3)).toBe(TURN.STRAIGHT) // wraps around ±π
  })
})

describe('approach signatures', () => {
  it('predicts what the LDRs will see when arriving at a node', async () => {
    const { expectedSignature, SIGNATURE: S } = await import('../../src/navigation/NavigationGraph.js')
    expect(expectedSignature(graph, nodeAt(0.3, 0).id, 0)).toBe(S.BOTH) // four-way
    expect(expectedSignature(graph, nodeAt(-1.5, -1).id, 0)).toBe(S.LEFT) // side branch on the left
    expect(expectedSignature(graph, nodeAt(1.6, 0).id, 0)).toBe(S.BOTH) // stem into a T bar
    expect(expectedSignature(graph, nodeAt(1.6, 1).id, Math.PI)).toBe(S.LEFT) // westbound on C, F goes south = left
    expect(expectedSignature(graph, nodeAt(2.3, -1).id, 0)).toBe(S.LINE_END) // dead end
    expect(expectedSignature(graph, 'DELIVERY', 0)).toBe(S.MARKER)
    expect(expectedSignature(graph, 'END', 0)).toBe(S.NONE)
  })
})

describe('graph edge cases (review)', () => {
  it('expects the marker at a marker station that ends a path (L2)', async () => {
    const { expectedSignature, SIGNATURE: S } = await import('../../src/navigation/NavigationGraph.js')
    const g = buildNavigationGraph(buildTrack({
      lineWidth: 0.02,
      paths: [{ id: 'p', start: { x: 0, y: 0, theta: 0 }, commands: [{ type: 'straight', length: 1 }] }],
      markers: [{ id: 'pad', type: 'delivery', pathId: 'p', s: 1, length: 0.3, width: 0.1 }],
      stations: [{ id: 'S0', type: 'start', pathId: 'p', s: 0.1 }, { id: 'GOAL', type: 'delivery', pathId: 'p', s: 1, marker: 'pad' }],
    }))
    expect(expectedSignature(g, 'GOAL', 0)).toBe(S.MARKER)
  })

  it('keeps the closing edge of a closed-loop path (L3)', () => {
    const g = buildNavigationGraph(buildTrack({
      lineWidth: 0.02,
      paths: [{ id: 'loop', start: { x: 0, y: 0, theta: 0 }, commands: [
        { type: 'left', radius: 0.5, angle: 180 }, { type: 'left', radius: 0.5, angle: 180 },
      ] }],
      stations: [{ id: 'A', type: 'start', pathId: 'loop', s: 0.8 }],
    }))
    // Loop start/end merge into one node: A ↔ that node along both halves of the loop
    expect(g.edges.length / 2).toBe(2)
  })
})

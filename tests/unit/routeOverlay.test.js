import { describe, it, expect } from 'vitest'
import { buildTrack } from '../../src/environment/TrackGeometry.js'
import { WAREHOUSE_NETWORK } from '../../src/environment/routes.js'
import { buildNavigationGraph } from '../../src/navigation/NavigationGraph.js'
import { planRoute } from '../../src/navigation/PathPlanner.js'
import { RouteOverlay } from '../../src/render/RouteOverlay.js'

describe('RouteOverlay', () => {
  const track = buildTrack(WAREHOUSE_NETWORK)
  const graph = buildNavigationGraph(track)

  it('marks every node and draws the remaining route and blocked segments on the tape', () => {
    const overlay = new RouteOverlay(graph, track)
    expect(overlay.root.children.filter((c) => c.userData.nodeId)).toHaveLength(graph.nodes.length)
    const plan = planRoute(graph, { nodeId: 'START', heading: 0 }, 'DELIVERY')
    const blocked = graph.edges[4]
    overlay.update({ routeEdges: plan.steps.map((s) => s.edgeId), stepIndex: 1, unavailable: [blocked.id, blocked.reverseId] })
    expect(overlay.routeGroup.children).toHaveLength(plan.steps.length - 1)
    expect(overlay.blockedGroup.children).toHaveLength(1)
    // Band vertices lie within the tape's neighbourhood
    const pos = overlay.routeGroup.children[0].geometry.getAttribute('position')
    for (let i = 0; i < pos.count; i += 7) expect(track.distanceToLine(pos.getX(i), -pos.getZ(i))).toBeLessThan(0.03)
    const before = overlay.routeGroup.children[0]
    overlay.update({ routeEdges: plan.steps.map((s) => s.edgeId), stepIndex: 1, unavailable: [blocked.id, blocked.reverseId] })
    expect(overlay.routeGroup.children[0]).toBe(before) // unchanged plan: no rebuild
    overlay.setVisible(false)
    expect(overlay.root.visible).toBe(false)
  })
})

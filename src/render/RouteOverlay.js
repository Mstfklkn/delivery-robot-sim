/**
 * 3D overlay of the navigation graph: node markers coloured by type, the planned route as
 * a translucent band over the tape, and unavailable (blocked) segments in red. Built from
 * the same NavigationGraph and Track the controller uses; purely visual.
 */
import * as THREE from 'three'

const NODE_COLORS = Object.freeze({
  STATION: 0x00e676, FOUR_WAY: 0x29b6f6, T_JUNCTION: 0xffab00, CORNER: 0xb388ff, PASS: 0x90a4ae, DEAD_END: 0xff1744,
})
const ROUTE_COLOR = 0x00b0ff
const BLOCKED_COLOR = 0xff1744
const HEIGHT = 0.0035
const BAND_WIDTH = 0.05
const SAMPLE = 0.02

/** Flat band (triangle strip) along an edge, sampled from the track geometry. */
function bandGeometry(track, edge) {
  const n = Math.max(2, Math.ceil(edge.length / SAMPLE) + 1)
  const positions = []
  for (let i = 0; i < n; i++) {
    const s = edge.sFrom + ((edge.sTo - edge.sFrom) * i) / (n - 1)
    const p = track.pathPose(edge.pathId, s)
    const nx = -Math.sin(p.theta) * (BAND_WIDTH / 2)
    const ny = Math.cos(p.theta) * (BAND_WIDTH / 2)
    positions.push(p.x + nx, HEIGHT, -(p.y + ny), p.x - nx, HEIGHT, -(p.y - ny))
  }
  const index = []
  for (let i = 0; i + 1 < n; i++) {
    const a = 2 * i
    index.push(a, a + 1, a + 2, a + 1, a + 3, a + 2)
  }
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3))
  g.setIndex(index)
  return g
}

export class RouteOverlay {
  constructor(graph, track) {
    this.graph = graph
    this.track = track
    this.root = new THREE.Group()
    this.root.name = 'route-overlay'
    this.routeGroup = new THREE.Group()
    this.blockedGroup = new THREE.Group()
    this.root.add(this.routeGroup, this.blockedGroup)
    this.routeMaterial = new THREE.MeshBasicMaterial({ color: ROUTE_COLOR, transparent: true, opacity: 0.35, depthWrite: false })
    this.blockedMaterial = new THREE.MeshBasicMaterial({ color: BLOCKED_COLOR, transparent: true, opacity: 0.5, depthWrite: false })
    this.key = null
    this.buildNodes()
  }

  buildNodes() {
    const geometry = new THREE.RingGeometry(0.03, 0.042, 24).rotateX(-Math.PI / 2)
    for (const node of this.graph.nodes) {
      const ring = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial({ color: NODE_COLORS[node.type], transparent: true, opacity: 0.85, depthWrite: false }))
      ring.position.set(node.x, HEIGHT, -node.y)
      ring.name = `node-${node.id}`
      ring.userData.nodeId = node.id
      this.root.add(ring)
    }
  }

  /** Rebuilds the route / blocked bands when the plan or the blocked set changes. */
  update(snapshot) {
    const remaining = snapshot.routeEdges.slice(snapshot.stepIndex)
    const key = `${remaining.join(',')}|${snapshot.unavailable.join(',')}`
    if (key === this.key) return
    this.key = key
    for (const group of [this.routeGroup, this.blockedGroup]) {
      group.children.forEach((child) => child.geometry.dispose())
      group.clear()
    }
    for (const id of remaining) this.routeGroup.add(new THREE.Mesh(bandGeometry(this.track, this.graph.edge(id)), this.routeMaterial))
    const blocked = new Set(snapshot.unavailable.map((id) => id.replace(/[+-]$/, '')))
    for (const base of blocked) this.blockedGroup.add(new THREE.Mesh(bandGeometry(this.track, this.graph.edge(`${base}+`)), this.blockedMaterial))
  }

  setVisible(visible) {
    this.root.visible = visible
  }
}

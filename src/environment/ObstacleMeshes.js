/**
 * Three.js view of an ObstacleField. Every obstacle is drawn by one "proxy" mesh whose
 * geometry is exactly the sensing/collision shape (box or cylinder, floor to height), so the
 * ultrasonic sensor can only "see" what is drawn — and a test cross-checks the analytic
 * ray casts against THREE.Raycaster on these proxies. Decorations never extend outside it.
 */
import * as THREE from 'three'

const KIND_STYLE = Object.freeze({
  pallet: { color: 0x9c7a4c, roughness: 0.9 },
  bollard: { color: 0xf2b705, roughness: 0.5 },
  crate: { color: 0xc8a170, roughness: 0.85 },
  cart: { color: 0x1e88e5, roughness: 0.45, metalness: 0.2 },
  test: { color: 0xff7043, roughness: 0.7 },
})
const HIGHLIGHT = Object.freeze({ OBSTACLE_STOP: 0xff1744, default: 0xffab00 })

function proxyGeometry(o) {
  if (o.type === 'box') return new THREE.BoxGeometry(o.length, o.height, o.width).translate(0, o.height / 2, 0)
  return new THREE.CylinderGeometry(o.radius, o.radius, o.height, 28).translate(0, o.height / 2, 0)
}

/** Kind-specific details, all strictly inside the proxy volume. */
function decorate(group, o) {
  if (o.kind === 'bollard') {
    const band = new THREE.Mesh(
      new THREE.CylinderGeometry(o.radius * 0.999, o.radius * 0.999, o.height * 0.18, 28),
      new THREE.MeshStandardMaterial({ color: 0x151515, roughness: 0.6 }),
    )
    band.position.y = o.height * 0.62
    group.add(band)
  }
  if (o.kind === 'cart') {
    // Dark wheel skirt and a white stripe, inset into the body
    const skirt = new THREE.Mesh(new THREE.BoxGeometry(o.length * 0.999, 0.06, o.width * 0.999),
      new THREE.MeshStandardMaterial({ color: 0x263238, roughness: 0.8 }))
    skirt.position.y = 0.03
    const stripe = new THREE.Mesh(new THREE.BoxGeometry(o.length * 0.999, 0.03, o.width * 0.999),
      new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.6 }))
    stripe.position.y = o.height * 0.75
    group.add(skirt, stripe)
  }
}

export class ObstacleMeshes {
  /** @param {import('./ObstacleField.js').ObstacleField} field */
  constructor(field) {
    this.field = field
    this.root = new THREE.Group()
    this.root.name = 'obstacles'
    this.groups = new Map()
    this.highlighted = null
    this.sync()
  }

  build(o) {
    const style = KIND_STYLE[o.kind] ?? KIND_STYLE.test
    const material = new THREE.MeshStandardMaterial({ ...style, emissive: 0x000000 })
    const proxy = new THREE.Mesh(proxyGeometry(o), material)
    proxy.name = `obstacle-${o.id}`
    proxy.userData.obstacleId = o.id
    proxy.castShadow = true
    proxy.receiveShadow = true
    const group = new THREE.Group()
    group.add(proxy)
    decorate(group, o)
    group.traverse((obj) => { if (obj.isMesh) obj.castShadow = true })
    group.userData.proxy = proxy
    this.root.add(group)
    this.groups.set(o.id, group)
    return group
  }

  /** Mirrors the field: adds/removes meshes and copies positions and visibility. */
  sync() {
    const live = new Set()
    for (const o of this.field.obstacles) {
      live.add(o.id)
      const group = this.groups.get(o.id) ?? this.build(o)
      group.position.set(o.x, 0, -o.y)
      group.rotation.y = o.theta ?? 0
      group.visible = o.visible
    }
    for (const [id, group] of this.groups) {
      if (live.has(id)) continue
      this.disposeGroup(group)
      this.root.remove(group)
      this.groups.delete(id)
      if (this.highlighted === id) this.highlighted = null
    }
  }

  groupFor(id) {
    return this.groups.get(id)
  }

  /** All proxy meshes (exact sensing shapes), e.g. for raycasting checks. */
  proxies() {
    return [...this.groups.values()].map((g) => g.userData.proxy)
  }

  /** Tints the obstacle the ultrasonic sensor currently sees (null clears). */
  highlight(id, safetyState) {
    const color = safetyState === 'OBSTACLE_STOP' ? HIGHLIGHT.OBSTACLE_STOP : HIGHLIGHT.default
    if (this.highlighted && this.highlighted !== id) {
      this.groups.get(this.highlighted)?.userData.proxy.material.emissive.setHex(0x000000)
    }
    this.highlighted = id && this.groups.has(id) ? id : null
    if (this.highlighted) {
      const material = this.groups.get(this.highlighted).userData.proxy.material
      material.emissive.setHex(color)
      material.emissiveIntensity = 0.45
    }
  }

  disposeGroup(group) {
    group.traverse((obj) => {
      obj.geometry?.dispose()
      obj.material?.dispose()
    })
  }

  dispose() {
    for (const group of this.groups.values()) this.disposeGroup(group)
    this.groups.clear()
  }
}

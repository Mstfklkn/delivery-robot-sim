/**
 * Three.js rendering of a Track. All tape geometry is generated from the very same
 * compiled segments and markers the LDR sensors sample, so what you see is exactly what
 * the sensors detect.
 *
 * Shapes are built in the 2D ground plane (XY) and mapped to the world with one
 * rotateX(-PI/2), which sends (x, y, 0) to (x, 0, -y) — the project's ground mapping.
 */
import * as THREE from 'three'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'

const HEIGHT = Object.freeze({ mat: 0.0008, tape: 0.0016, marker: 0.002, decal: 0.0012, label: 0.0013 })
const ARROW_SPACING = 0.4
const ARROW_OFFSET = 0.07 // beside the line, outside the sensors' field of view
const STATION_COLORS = Object.freeze({ start: 0x2e7d32, end: 0xc62828, delivery: 0xef6c00 })

/** 2D (XY-plane) geometry for one segment's tape. */
export function segmentGeometry2D(seg, width) {
  if (seg.type === 'line') {
    const g = new THREE.PlaneGeometry(seg.length, width)
    g.rotateZ(seg.theta)
    g.translate((seg.x0 + seg.x1) / 2, (seg.y0 + seg.y1) / 2, 0)
    return g
  }
  const start = Math.min(seg.a0, seg.a0 + seg.sweep)
  const segments = Math.max(8, Math.ceil(Math.abs(seg.sweep) / (Math.PI / 48)))
  const g = new THREE.RingGeometry(seg.radius - width / 2, seg.radius + width / 2, segments, 1, start, Math.abs(seg.sweep))
  g.translate(seg.cx, seg.cy, 0)
  return g
}

/** 2D geometry for a marker rectangle. */
export function markerGeometry2D(marker) {
  const g = new THREE.PlaneGeometry(marker.length, marker.width)
  g.rotateZ(marker.theta)
  g.translate(marker.x, marker.y, 0)
  return g
}

function toGround(geometry, height) {
  return geometry.rotateX(-Math.PI / 2).translate(0, height, 0)
}

function arrowGeometry2D(pose, side) {
  const shape = new THREE.Shape()
  shape.moveTo(0.022, 0)
  shape.lineTo(-0.012, 0.014)
  shape.lineTo(-0.004, 0)
  shape.lineTo(-0.012, -0.014)
  shape.closePath()
  const g = new THREE.ShapeGeometry(shape)
  g.rotateZ(pose.theta)
  const nx = -Math.sin(pose.theta) * side
  const ny = Math.cos(pose.theta) * side
  g.translate(pose.x + nx * ARROW_OFFSET, pose.y + ny * ARROW_OFFSET, 0)
  return g
}

function labelTexture(text, color) {
  if (typeof document === 'undefined') return null
  const canvas = document.createElement('canvas')
  canvas.width = 256
  canvas.height = 64
  const ctx = canvas.getContext('2d')
  ctx.fillStyle = `#${color.toString(16).padStart(6, '0')}`
  ctx.font = 'bold 40px -apple-system, Helvetica, Arial, sans-serif'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, 128, 34)
  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  texture.anisotropy = 4
  return texture
}

export class TrackMesh {
  /** @param {import('./TrackGeometry.js').Track} track */
  constructor(track) {
    this.track = track
    this.root = new THREE.Group()
    this.root.name = 'track'
    this.buildMat()
    this.buildTape()
    this.buildArrows()
    this.buildStations()
  }

  buildMat() {
    const { mat } = this.track
    if (!mat) return
    const g = new THREE.PlaneGeometry(mat.maxX - mat.minX, mat.maxY - mat.minY)
    g.translate((mat.minX + mat.maxX) / 2, (mat.minY + mat.maxY) / 2, 0)
    const mesh = new THREE.Mesh(toGround(g, HEIGHT.mat), new THREE.MeshStandardMaterial({ color: 0xf4f5f1, roughness: 0.92 }))
    mesh.name = 'track-mat'
    mesh.receiveShadow = true
    this.root.add(mesh)
  }

  buildTape() {
    const material = new THREE.MeshStandardMaterial({
      color: 0x0b0b0b, roughness: 0.65, polygonOffset: true, polygonOffsetFactor: -1,
    })
    const tape = mergeGeometries(this.track.segments.map((seg) => segmentGeometry2D(seg, this.track.lineWidth)))
    const tapeMesh = new THREE.Mesh(toGround(tape, HEIGHT.tape), material)
    tapeMesh.name = 'track-tape'
    tapeMesh.receiveShadow = true
    this.root.add(tapeMesh)

    if (this.track.markers.length > 0) {
      const markers = mergeGeometries(this.track.markers.map(markerGeometry2D))
      const markerMesh = new THREE.Mesh(toGround(markers, HEIGHT.marker), material)
      markerMesh.name = 'track-markers'
      markerMesh.receiveShadow = true
      this.root.add(markerMesh)
    }
  }

  /** Direction chevrons along every path (light grey floor paint beside the tape). */
  buildArrows() {
    const arrows = []
    for (const path of this.track.paths) {
      for (let s = ARROW_SPACING / 2; s < path.length - 0.1; s += ARROW_SPACING) {
        const pose = this.track.pathPose(path.id, s)
        if (this.track.isBlackAt(pose.x, pose.y)) arrows.push(arrowGeometry2D(pose, -1)) // skip gaps
      }
    }
    if (arrows.length === 0) return
    const mesh = new THREE.Mesh(
      toGround(mergeGeometries(arrows), HEIGHT.decal),
      new THREE.MeshStandardMaterial({ color: 0x8fa3b0, roughness: 0.9, polygonOffset: true, polygonOffsetFactor: -1 }),
    )
    mesh.name = 'track-arrows'
    this.root.add(mesh)
  }

  /** Corner brackets and floor labels for stations and markers (kept clear of the tape). */
  buildStations() {
    const items = [
      // Stations that have their own marker pad are labelled by the marker
      ...this.track.stations.filter((st) => !st.marker).map((st) => ({ ...st.pose, type: st.type, label: st.label ?? st.id })),
      ...this.track.markers.map((m) => ({ x: m.x, y: m.y, theta: m.theta, type: m.type, label: m.label ?? m.id })),
    ]
    for (const item of items) {
      const color = STATION_COLORS[item.type] ?? 0x546e7a
      const group = new THREE.Group()
      group.name = `station-${item.label}`
      const material = new THREE.MeshStandardMaterial({ color, roughness: 0.8, polygonOffset: true, polygonOffsetFactor: -1 })
      // Four L-shaped corner brackets around a 0.34 x 0.24 m box
      const corners = []
      for (const sx of [-1, 1]) {
        for (const sy of [-1, 1]) {
          const a = new THREE.PlaneGeometry(0.06, 0.012).translate(sx * (0.17 - 0.03), sy * 0.12, 0)
          const b = new THREE.PlaneGeometry(0.012, 0.05).translate(sx * 0.17, sy * (0.12 - 0.025), 0)
          corners.push(a, b)
        }
      }
      group.add(new THREE.Mesh(toGround(mergeGeometries(corners), HEIGHT.decal), material))
      const texture = labelTexture(item.label, color)
      if (texture) {
        const label = new THREE.Mesh(
          toGround(new THREE.PlaneGeometry(0.24, 0.06).translate(0, -0.165, 0), HEIGHT.label),
          new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthWrite: false }),
        )
        group.add(label)
      }
      group.position.set(item.x, 0, -item.y)
      group.rotation.y = item.theta
      this.root.add(group)
    }
  }

  dispose() {
    this.root.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose()
      if (obj.material) {
        obj.material.map?.dispose()
        obj.material.dispose()
      }
    })
  }
}

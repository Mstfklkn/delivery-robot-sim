/**
 * World-space visual of the latest ultrasonic echo: a ray from the transducer face to the
 * nearest hit and a small marker at the hit point. Hidden when there is no echo.
 */
import * as THREE from 'three'
import { ROBOT_DIMENSIONS } from '../utils/Constants.js'

export class EchoVisual {
  constructor() {
    this.root = new THREE.Group()
    this.root.name = 'ultrasonic-echo'
    this.positions = new Float32Array(6)
    const geometry = new THREE.BufferGeometry()
    geometry.setAttribute('position', new THREE.BufferAttribute(this.positions, 3))
    this.material = new THREE.LineBasicMaterial({ color: 0xffab00, transparent: true, opacity: 0.9 })
    this.line = new THREE.Line(geometry, this.material)
    this.line.frustumCulled = false
    this.dotMaterial = new THREE.MeshBasicMaterial({ color: 0xffab00 })
    this.dot = new THREE.Mesh(new THREE.SphereGeometry(0.008, 12, 8), this.dotMaterial)
    this.root.add(this.line, this.dot)
    this.root.visible = false
  }

  /**
   * @param {object|null} reading - ultrasonic reading with origin and hitPoint
   * @param {number} color
   * @param {boolean} [enabled] - false hides the ray (sensor visuals switched off)
   */
  update(reading, color, enabled = true) {
    const hit = reading?.hitPoint
    this.root.visible = enabled && Boolean(hit)
    if (!hit) return
    const h = ROBOT_DIMENSIONS.ultrasonicHeight
    this.positions.set([reading.origin.x, h, -reading.origin.y, hit.x, h, -hit.y])
    this.line.geometry.attributes.position.needsUpdate = true
    this.dot.position.set(hit.x, h, -hit.y)
    this.material.color.setHex(color)
    this.dotMaterial.color.setHex(color)
  }
}

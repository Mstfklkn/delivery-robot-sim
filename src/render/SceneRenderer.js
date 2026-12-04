/**
 * WebGL renderer, scene, lighting and camera rig.
 *
 * Camera modes:
 *   follow – orbit controls whose target tracks the robot (default)
 *   free   – plain orbit controls, target fixed
 *   chase  – camera trails behind the robot
 *   top    – overhead view of the work cell
 */
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { ENVIRONMENT } from '../utils/Constants.js'

export const CAMERA_MODES = Object.freeze(['follow', 'free', 'chase', 'top'])

const BACKGROUND = 0x161b22
const CHASE_DISTANCE = 0.75
const CHASE_HEIGHT = 0.42
const FOLLOW_SMOOTHING = 6 // 1/s, exponential smoothing rate for camera motion
const DEFAULT_CAMERA_OFFSET = Object.freeze({ x: 0.42, y: 0.3, z: 0.55 })

export class SceneRenderer {
  constructor(container) {
    this.container = container
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    this.renderer.shadowMap.enabled = true
    this.renderer.shadowMap.type = THREE.PCFShadowMap
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping
    this.renderer.toneMappingExposure = 1.0
    this.renderer.outputColorSpace = THREE.SRGBColorSpace
    container.appendChild(this.renderer.domElement)

    this.scene = new THREE.Scene()
    this.scene.background = new THREE.Color(BACKGROUND)
    this.scene.fog = new THREE.Fog(BACKGROUND, 16, 38)

    this.camera = new THREE.PerspectiveCamera(48, 1, 0.01, 120)
    this.camera.position.set(DEFAULT_CAMERA_OFFSET.x, DEFAULT_CAMERA_OFFSET.y, DEFAULT_CAMERA_OFFSET.z)
    this.controls = new OrbitControls(this.camera, this.renderer.domElement)
    this.controls.enableDamping = true
    this.controls.dampingFactor = 0.08
    this.controls.minDistance = 0.25
    this.controls.maxDistance = 18
    this.controls.maxPolarAngle = Math.PI / 2 - 0.03 // never go below the floor
    this.controls.target.set(0, 0.05, 0)

    this.cameraMode = 'follow'
    this.lastTarget = null
    this.addLights()
    this.resizeObserver = new ResizeObserver(() => this.resize())
    this.resizeObserver.observe(container)
    this.resize()
  }

  addLights() {
    this.scene.add(new THREE.HemisphereLight(0xdde7f3, 0x40444a, 1.1))
    const sun = new THREE.DirectionalLight(0xfff4e5, 2.4)
    sun.position.set(3.5, 8, 4)
    sun.castShadow = true
    sun.shadow.mapSize.set(2048, 2048)
    const { minX, maxX, minY, maxY } = ENVIRONMENT.workArea
    const half = Math.max(maxX - minX, maxY - minY) / 2 + 0.6
    Object.assign(sun.shadow.camera, { left: -half, right: half, top: half, bottom: -half, near: 1, far: 20 })
    sun.shadow.bias = -0.0004
    sun.shadow.normalBias = 0.015
    this.scene.add(sun, sun.target)
    // Soft fill so the robot's front is readable from the default camera
    const fill = new THREE.DirectionalLight(0xcfe0ff, 0.6)
    fill.position.set(-4, 3, -2)
    this.scene.add(fill)
  }

  resize() {
    const { clientWidth: w, clientHeight: h } = this.container
    if (w === 0 || h === 0) return
    this.renderer.setSize(w, h, false)
    this.camera.aspect = w / h
    this.camera.updateProjectionMatrix()
  }

  /** Snaps the orbit target to the robot and places the camera at the default viewing offset. */
  jumpTo(robotRoot) {
    const p = robotRoot.position
    this.controls.target.set(p.x, 0.05, p.z)
    this.camera.position.set(p.x + DEFAULT_CAMERA_OFFSET.x, DEFAULT_CAMERA_OFFSET.y, p.z + DEFAULT_CAMERA_OFFSET.z)
    this.controls.update()
  }

  /** Cycles to the next camera mode and returns its name. */
  cycleCameraMode() {
    const next = CAMERA_MODES[(CAMERA_MODES.indexOf(this.cameraMode) + 1) % CAMERA_MODES.length]
    return this.setCameraMode(next)
  }

  setCameraMode(mode) {
    if (!CAMERA_MODES.includes(mode)) throw new Error(`Unknown camera mode "${mode}"`)
    this.cameraMode = mode
    this.lastTarget = null
    this.controls.enabled = mode === 'follow' || mode === 'free'
    if (mode === 'top') {
      this.camera.position.set(0, 6.2, 0.01)
      this.controls.target.set(0, 0, 0)
      this.camera.lookAt(0, 0, 0)
    }
    return mode
  }

  /**
   * Updates the camera for the current mode.
   * @param {THREE.Object3D} robotRoot - the robot model's root (world pose)
   * @param {number} dt - frame time (s)
   */
  updateCamera(robotRoot, dt) {
    const k = 1 - Math.exp(-FOLLOW_SMOOTHING * dt)
    const robotPos = robotRoot.position
    if (this.cameraMode === 'follow') {
      const desired = new THREE.Vector3(robotPos.x, 0.05, robotPos.z)
      const target = this.controls.target.clone().lerp(desired, k)
      // Move the camera by the same delta so the user's orbit offset is preserved
      this.camera.position.add(target.clone().sub(this.controls.target))
      this.controls.target.copy(target)
    } else if (this.cameraMode === 'chase') {
      const heading = robotRoot.rotation.y
      const desired = new THREE.Vector3(
        robotPos.x - Math.cos(heading) * CHASE_DISTANCE,
        CHASE_HEIGHT,
        robotPos.z + Math.sin(heading) * CHASE_DISTANCE,
      )
      this.camera.position.lerp(desired, k)
      this.controls.target.lerp(new THREE.Vector3(robotPos.x, 0.06, robotPos.z), k)
      this.camera.lookAt(this.controls.target)
    }
    if (this.controls.enabled) this.controls.update()
  }

  render() {
    this.renderer.render(this.scene, this.camera)
  }

  dispose() {
    this.resizeObserver.disconnect()
    this.controls.dispose()
    this.renderer.dispose()
    this.renderer.domElement.remove()
  }
}

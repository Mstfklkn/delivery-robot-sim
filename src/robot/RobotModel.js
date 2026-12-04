/**
 * Three.js representation of the robot. Purely visual: it reads a Robot's state in sync()
 * and never feeds anything back into the physics.
 *
 * Scene graph (local +X forward, -Z left):
 *   root  ← pose (x, -y, theta)
 *   ├─ chassis        ← lifted by (wheelRadius - default) so the body rides on the wheels
 *   │   ├─ decks, standoffs, electronics, motors, caster, LDR modules, HC-SR04
 *   │   ├─ gripper (servo, jaws, package holder, package anchor)
 *   │   └─ ultrasonic-cone (unit length, scaled to the configured range)
 *   ├─ wheel-left / wheel-right  ← spinner children rotate with the wheel angle
 *   └─ ldr-spot-left / ldr-spot-right  ← ground detection points
 */
import * as THREE from 'three'
import { ROBOT_DIMENSIONS as D, PARAM_SCHEMA, LDR_MODEL } from '../utils/Constants.js'
import { applyPose } from '../render/coords.js'
import {
  createRobotMaterials, boxMesh, cylinderMesh, mesh, roundedPlateGeometry, buildWheel, buildTTMotor,
  buildCaster, buildBatteryPack, buildMotorDriverBoard, buildArduino, buildUltrasonic, buildLdrModule,
  buildServo, buildJaw, buildWire,
} from './parts.js'

const DEFAULT_WHEEL_RADIUS = PARAM_SCHEMA.wheelRadius.default
const CHASSIS_HALF_WIDTH = D.chassisWidth / 2
const DECK_BOTTOM = D.lowerDeckHeight - D.deckThickness
const GRIPPER_PIVOT_HEIGHT = 0.024
const JAW_INNER_OFFSET = 0.007 // pivot -> jaw inner face; closed jaws clamp a 50 mm package
const CONE_COLOR = 0x29b6f6
const LDR_SPOT_COLOR = 0x9e9e9e

export class RobotModel {
  constructor(config) {
    this.materials = createRobotMaterials()
    this.root = new THREE.Group()
    this.root.name = 'robot'
    this.parts = {}
    this.config = null

    this.buildChassis()
    this.buildWheels()
    this.buildSensors()
    this.buildGripper()
    this.buildIndicators()
    this.buildWiring()
    this.enableShadows()
    this.applyConfig(config)
  }

  buildChassis() {
    const m = this.materials
    const chassis = new THREE.Group()
    chassis.name = 'chassis'
    this.root.add(chassis)
    this.parts.chassis = chassis

    const lowerCenterX = (D.chassisLength / 2) - D.chassisRearOverhang
    chassis.add(mesh(roundedPlateGeometry(D.chassisLength, D.chassisWidth, D.deckThickness, 0.014), m.acrylic,
      [lowerCenterX, DECK_BOTTOM, 0], 'lower-deck'))
    chassis.add(mesh(roundedPlateGeometry(0.14, 0.1, D.deckThickness, 0.012), m.acrylic,
      [0.015, D.upperDeckHeight - D.deckThickness, 0], 'upper-deck'))
    const standoffLength = D.upperDeckHeight - D.deckThickness - D.lowerDeckHeight
    for (const x of [-0.045, 0.075]) {
      for (const z of [-0.042, 0.042]) {
        chassis.add(cylinderMesh({ radius: 0.0025, length: standoffLength, segments: 6 }, m.brass,
          [x, D.lowerDeckHeight + standoffLength / 2, z]))
      }
    }

    const motorZ = CHASSIS_HALF_WIDTH - 0.0095
    this.parts.motorLeft = buildTTMotor(m, 'left', { z: -motorZ, axleHeight: DEFAULT_WHEEL_RADIUS, deckBottom: DECK_BOTTOM })
    this.parts.motorRight = buildTTMotor(m, 'right', { z: motorZ, axleHeight: DEFAULT_WHEEL_RADIUS, deckBottom: DECK_BOTTOM })
    chassis.add(this.parts.motorLeft, this.parts.motorRight)
    chassis.add(buildCaster(m, { x: D.casterOffset, deckBottom: DECK_BOTTOM, ballRadius: D.casterBallRadius }))

    const battery = buildBatteryPack(m)
    battery.position.set(-0.022, D.lowerDeckHeight, 0)
    const driverBoard = buildMotorDriverBoard(m)
    driverBoard.position.set(0.05, D.lowerDeckHeight, 0.0)
    const arduino = buildArduino(m)
    arduino.position.set(0.0, D.upperDeckHeight + 0.004, 0)
    chassis.add(battery, driverBoard, arduino)
  }

  buildWheels() {
    for (const side of ['left', 'right']) {
      const { group, spinner, shaft } = buildWheel(this.materials, DEFAULT_WHEEL_RADIUS, D.wheelWidth, side)
      this.root.add(group)
      const key = side === 'left' ? 'Left' : 'Right'
      this.parts[`wheel${key}`] = group
      this.parts[`wheel${key}Spinner`] = spinner
      this.parts[`wheel${key}Shaft`] = shaft
    }
  }

  buildSensors() {
    const m = this.materials
    const chassis = this.parts.chassis

    // Line-sensor bar hanging under the front of the lower deck (x set in applyConfig)
    const barHeight = DECK_BOTTOM - D.ldrHeight - 0.007
    const bar = boxMesh([0.008, barHeight, 0.064], m.blackPlastic, [0, DECK_BOTTOM - barHeight / 2, 0], 'ldr-bar')
    chassis.add(bar)
    this.parts.ldrBar = bar
    for (const side of ['left', 'right']) {
      const module = buildLdrModule(m, side) // positioned from config in applyConfig()
      chassis.add(module)

      // Ground detection point: where the sensor samples the floor
      const spot = new THREE.Group()
      spot.name = `ldr-spot-${side}`
      const spotMaterial = new THREE.MeshBasicMaterial({
        color: LDR_SPOT_COLOR, transparent: true, opacity: 0.9, depthWrite: false,
        polygonOffset: true, polygonOffsetFactor: -2,
      })
      // Centre dot + outline of the exact area the virtual LDR averages (LDR_MODEL.spotRadius)
      const r = LDR_MODEL.spotRadius
      const disc = new THREE.Mesh(new THREE.CircleGeometry(r * 0.3, 16).rotateX(-Math.PI / 2), spotMaterial)
      const ring = new THREE.Mesh(new THREE.RingGeometry(r * 0.82, r, 32).rotateX(-Math.PI / 2), spotMaterial)
      spot.add(disc, ring)
      spot.userData.material = spotMaterial
      this.root.add(spot)
      this.parts[`ldr${side === 'left' ? 'Left' : 'Right'}`] = module
      this.parts[`ldrSpot${side === 'left' ? 'Left' : 'Right'}`] = spot
    }

    // HC-SR04 on a front bracket
    chassis.add(boxMesh([0.003, 0.053, 0.05], m.blackPlastic,
      [D.ultrasonicForwardOffset - 0.0158, D.lowerDeckHeight + 0.0265, 0], 'ultrasonic-bracket'))
    const ultrasonic = buildUltrasonic(m)
    ultrasonic.position.set(D.ultrasonicForwardOffset, D.ultrasonicHeight, 0)
    chassis.add(ultrasonic)
    this.parts.ultrasonic = ultrasonic

    // Detection cone: apex at the transducer face, unit length and unit end radius along +X;
    // applyConfig() scales it to range × tan(beam half-angle) and rotates it by the mount yaw
    const coneGeometry = new THREE.ConeGeometry(1, 1, 32, 1, true)
    coneGeometry.translate(0, -0.5, 0).rotateZ(Math.PI / 2) // apex at origin, opening toward +X
    const coneMaterial = new THREE.MeshBasicMaterial({
      color: CONE_COLOR, transparent: true, opacity: 0.08, depthWrite: false, side: THREE.DoubleSide,
    })
    const cone = new THREE.Mesh(coneGeometry, coneMaterial)
    cone.name = 'ultrasonic-cone'
    const rimMaterial = new THREE.LineBasicMaterial({ color: CONE_COLOR, transparent: true, opacity: 0.35 })
    const rim = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(
        Array.from({ length: 48 }, (_, i) => {
          const a = (i / 48) * Math.PI * 2
          return new THREE.Vector3(1, Math.sin(a), Math.cos(a))
        }),
      ),
      rimMaterial,
    )
    cone.add(rim)
    cone.userData.materials = [coneMaterial, rimMaterial]
    cone.position.copy(ultrasonic.position)
    chassis.add(cone)
    this.parts.ultrasonicCone = cone
  }

  buildGripper() {
    const m = this.materials
    const gripper = new THREE.Group()
    gripper.name = 'gripper'
    this.parts.chassis.add(gripper)
    this.parts.gripper = gripper

    const servo = buildServo(m)
    servo.position.set(0.1, D.lowerDeckHeight, 0.03)
    gripper.add(servo)
    // Mounting plate under the deck nose carrying the two jaw pivots
    gripper.add(boxMesh([0.04, 0.004, 0.085], m.gripper, [D.gripperPivotForward - 0.002, DECK_BOTTOM - 0.002, 0], 'gripper-plate'))
    gripper.add(boxMesh([0.004, 0.004, 0.066], m.metal, [D.gripperPivotForward + 0.012, DECK_BOTTOM - 0.006, 0], 'linkage'))

    for (const side of ['left', 'right']) {
      const jaw = buildJaw(m, side, { length: D.gripperJawLength, innerOffset: JAW_INNER_OFFSET })
      const z = side === 'left' ? -D.gripperPivotLateral : D.gripperPivotLateral
      jaw.position.set(D.gripperPivotForward, GRIPPER_PIVOT_HEIGHT, z)
      gripper.add(jaw)
      this.parts[`jaw${side === 'left' ? 'Left' : 'Right'}`] = jaw
    }

    // Package holder: backstop cradle the package is pushed against while carried
    const holder = new THREE.Group()
    holder.name = 'package-holder'
    holder.add(boxMesh([0.003, 0.03, 0.044], m.darkGrey, [D.gripperPivotForward + 0.012, GRIPPER_PIVOT_HEIGHT, 0]))
    holder.add(boxMesh([0.016, 0.003, 0.044], m.darkGrey, [D.gripperPivotForward + 0.004, DECK_BOTTOM - 0.0055, 0]))
    gripper.add(holder)
    this.parts.packageHolder = holder

    // Attachment point for a carried package (centre of a 50 mm box held by the jaws)
    const anchor = new THREE.Object3D()
    anchor.name = 'package-anchor'
    anchor.position.set(D.gripperPivotForward + 0.0135 + D.packageSize / 2, 0.008 + D.packageSize / 2, 0)
    gripper.add(anchor)
    this.parts.packageAnchor = anchor
  }

  buildIndicators() {
    const m = this.materials
    const top = D.upperDeckHeight
    const ledMaterial = new THREE.MeshStandardMaterial({ color: 0x2979ff, emissive: 0x2979ff, emissiveIntensity: 2.5 })
    const led = new THREE.Group()
    led.name = 'status-led'
    led.add(cylinderMesh({ radius: 0.0025, length: 0.004, segments: 12 }, ledMaterial, [0, 0.002, 0]))
    led.add(mesh(new THREE.SphereGeometry(0.0025, 12, 8, 0, Math.PI * 2, 0, Math.PI / 2), ledMaterial, [0, 0.004, 0]))
    const haloMaterial = new THREE.MeshBasicMaterial({
      color: 0x2979ff, transparent: true, opacity: 0.35, depthWrite: false, blending: THREE.AdditiveBlending,
    })
    led.add(mesh(new THREE.SphereGeometry(0.008, 16, 12), haloMaterial, [0, 0.004, 0]))
    led.position.set(0.07, top, -0.036)
    led.material = ledMaterial // exposed for setStatusLed() and tests
    led.userData.halo = haloMaterial
    this.parts.chassis.add(led)
    this.parts.statusLed = led

    const buzzer = new THREE.Group()
    buzzer.name = 'buzzer'
    buzzer.add(cylinderMesh({ radius: 0.006, length: 0.0095 }, m.blackPlastic, [0, 0.00475, 0]))
    buzzer.add(cylinderMesh({ radius: 0.0012, length: 0.0004, segments: 10 }, m.darkGrey, [0, 0.0097, 0]))
    buzzer.position.set(0.07, top, 0.036)
    this.parts.chassis.add(buzzer)
    this.parts.buzzer = buzzer
  }

  buildWiring() {
    const m = this.materials
    const c = this.parts.chassis
    const top = D.upperDeckHeight + 0.01
    // Arduino headers -> HC-SR04 (VCC, TRIG, ECHO, GND)
    const sensorX = D.ultrasonicForwardOffset - 0.016
    ;[[m.wireRed, -0.006], [m.wireYellow, -0.002], [m.wireGreen, 0.002], [m.wireBlack, 0.006]].forEach(([mat, dz]) => {
      c.add(buildWire([[0.03, top, -0.024 + dz], [0.09, top + 0.006, dz], [sensorX - 0.004, D.ultrasonicHeight - 0.01, dz]], mat))
    })
    // L293D -> motors
    for (const side of [-1, 1]) {
      c.add(buildWire([[0.05, D.lowerDeckHeight + 0.009, side * 0.02], [0.0, D.lowerDeckHeight + 0.004, side * 0.05],
        [-0.068, DECK_BOTTOM - 0.008, side * 0.046]], m.wireRed))
    }
  }

  enableShadows() {
    this.root.traverse((obj) => {
      if (!obj.isMesh) return
      const transparent = Array.isArray(obj.material) ? false : obj.material.transparent
      obj.castShadow = !transparent
      obj.receiveShadow = !transparent
    })
  }

  /** Re-applies geometric configuration (wheelbase, wheel radius, ultrasonic range). */
  applyConfig(config) {
    this.config = config
    const radius = config.wheelRadius
    const halfBase = config.wheelBase / 2
    const shaftLength = Math.max(0.002, halfBase - D.wheelWidth / 2 - CHASSIS_HALF_WIDTH)
    const scale = radius / DEFAULT_WHEEL_RADIUS
    for (const [key, sign] of [['Left', -1], ['Right', 1]]) {
      const wheel = this.parts[`wheel${key}`]
      wheel.position.set(0, radius, sign * halfBase)
      this.parts[`wheel${key}Spinner`].scale.set(scale, scale, 1)
      const shaft = this.parts[`wheel${key}Shaft`]
      shaft.scale.set(1, 1, shaftLength)
      shaft.position.set(0, 0, -sign * (D.wheelWidth / 2 + shaftLength / 2))
    }
    this.parts.chassis.position.y = radius - DEFAULT_WHEEL_RADIUS
    this.placeLineSensors(config)
    const range = config.ultrasonicRangeCm / 100
    const spread = range * Math.tan(THREE.MathUtils.degToRad(config.ultrasonicBeamHalfAngleDeg))
    this.parts.ultrasonicCone.scale.set(range, spread, spread)
    this.parts.ultrasonicCone.rotation.y = THREE.MathUtils.degToRad(config.ultrasonicMountYawDeg)
  }

  /** Colours the detection cone (and its rim) by safety state. */
  setConeColor(hex) {
    for (const material of this.parts.ultrasonicCone.userData.materials) material.color.setHex(hex)
  }

  /** Positions LDR modules and their ground spots from the configured mounting offsets. */
  placeLineSensors(config) {
    const f = config.ldrForwardOffset
    this.parts.ldrBar.position.x = f
    // Physics "left" (+lateral) is local -Z
    this.parts.ldrLeft.position.set(f, D.ldrHeight, -config.ldrLeftOffset)
    this.parts.ldrRight.position.set(f, D.ldrHeight, config.ldrRightOffset)
    this.parts.ldrSpotLeft.position.set(f, 0.0012, -config.ldrLeftOffset)
    this.parts.ldrSpotRight.position.set(f, 0.0012, config.ldrRightOffset)
  }

  /** Shows/hides all sensor visualisation (LDR spots and ultrasonic cone). */
  setSensorVisualsVisible(visible) {
    this.parts.ldrSpotLeft.visible = visible
    this.parts.ldrSpotRight.visible = visible
    this.parts.ultrasonicCone.visible = visible
  }

  get sensorVisualsVisible() {
    return this.parts.ultrasonicCone.visible
  }

  /** Copies the robot's current physical state onto the meshes. */
  sync(robot) {
    if (robot.config !== this.config) this.applyConfig(robot.config)
    applyPose(this.root, robot.pose)
    this.parts.wheelLeftSpinner.rotation.z = -robot.motors.left.wheelAngle
    this.parts.wheelRightSpinner.rotation.z = -robot.motors.right.wheelAngle
    const yaw = robot.gripper.jawYaw
    this.parts.jawLeft.rotation.y = yaw // left jaw swings toward -Z (outward)
    this.parts.jawRight.rotation.y = -yaw
  }

  setStatusLed(hex) {
    const led = this.parts.statusLed
    led.material.color.setHex(hex)
    led.material.emissive.setHex(hex)
    led.userData.halo.color.setHex(hex)
  }

  setLdrSpotColor(side, hex) {
    const spot = side === 'left' ? this.parts.ldrSpotLeft : this.parts.ldrSpotRight
    spot.userData.material.color.setHex(hex)
  }

  setConeVisible(visible) {
    this.parts.ultrasonicCone.visible = visible
  }

  dispose() {
    this.root.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose()
      if (obj.material && obj.material.dispose) obj.material.dispose()
    })
  }
}

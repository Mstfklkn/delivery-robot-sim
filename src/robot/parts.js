/**
 * Geometry builders for the robot's physical components.
 *
 * Local frame of every builder: +X = robot forward, +Y = up, -Z = robot left.
 * Dimensions are in metres and follow common hobby parts (TT gear motor, 66 mm wheel,
 * SG90 servo, HC-SR04, Arduino Uno, 2x18650 holder).
 */
import * as THREE from 'three'

export function createRobotMaterials() {
  const std = (color, roughness = 0.6, metalness = 0) =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness })
  return {
    acrylic: new THREE.MeshPhysicalMaterial({
      color: 0x20262e, roughness: 0.3, metalness: 0, clearcoat: 1, clearcoatRoughness: 0.15,
    }),
    gearbox: std(0xf2c218, 0.5),
    tire: std(0x161616, 0.92),
    hub: std(0xf5b800, 0.45),
    marker: std(0xf0f0f0, 0.5),
    metal: std(0xc3c7cc, 0.28, 0.9),
    brass: std(0xc9a14a, 0.35, 0.85),
    blackPlastic: std(0x121212, 0.55),
    darkGrey: std(0x2c2f33, 0.6),
    white: std(0xf2f2f0, 0.7),
    pcbArduino: std(0x00838f, 0.55),
    pcbSensor: std(0x1557b0, 0.55),
    servo: std(0x2f6fd6, 0.45),
    gripper: std(0xff7a1a, 0.5),
    rubber: std(0x1f1f1f, 0.95),
    ldr: std(0xc6612d, 0.5),
    cellWrap: std(0x2a7de1, 0.4),
    wireRed: std(0xd32f2f, 0.5),
    wireBlack: std(0x1a1a1a, 0.5),
    wireYellow: std(0xf9a825, 0.5),
    wireGreen: std(0x2e7d32, 0.5),
  }
}

/** Mesh helper: creates a mesh and positions it. */
export function mesh(geometry, material, position = [0, 0, 0], name) {
  const m = new THREE.Mesh(geometry, material)
  m.position.set(...position)
  if (name) m.name = name
  return m
}

export const boxMesh = (size, material, position, name) => mesh(new THREE.BoxGeometry(...size), material, position, name)

/** Cylinder whose axis points along 'x', 'y' or 'z'. */
export function cylinderMesh({ radius, length, axis = 'y', segments = 24, radiusTop }, material, position, name) {
  const geometry = new THREE.CylinderGeometry(radiusTop ?? radius, radius, length, segments)
  if (axis === 'x') geometry.rotateZ(-Math.PI / 2)
  if (axis === 'z') geometry.rotateX(Math.PI / 2)
  return mesh(geometry, material, position, name)
}

/** Flat plate with rounded corners, lying on the XZ plane, spanning y in [0, thickness]. */
export function roundedPlateGeometry(length, width, thickness, radius) {
  const hl = length / 2
  const hw = width / 2
  const shape = new THREE.Shape()
  shape.moveTo(-hl + radius, -hw)
  shape.lineTo(hl - radius, -hw)
  shape.quadraticCurveTo(hl, -hw, hl, -hw + radius)
  shape.lineTo(hl, hw - radius)
  shape.quadraticCurveTo(hl, hw, hl - radius, hw)
  shape.lineTo(-hl + radius, hw)
  shape.quadraticCurveTo(-hl, hw, -hl, hw - radius)
  shape.lineTo(-hl, -hw + radius)
  shape.quadraticCurveTo(-hl, -hw, -hl + radius, -hw)
  const geometry = new THREE.ExtrudeGeometry(shape, { depth: thickness, bevelEnabled: false, curveSegments: 6 })
  geometry.rotateX(Math.PI / 2) // extrusion now spans y in [-thickness, 0]
  geometry.translate(0, thickness, 0)
  return geometry
}

/**
 * Drive wheel (66 mm TT wheel). Returns the static group (positioned by the caller at the
 * axle) and the spinner child that rotates about the local Z axis.
 * @param {'left'|'right'} side - decides which face is the outer (visible hub) face
 */
export function buildWheel(mats, radius, width, side) {
  const group = new THREE.Group()
  group.name = `wheel-${side}`
  const spinner = new THREE.Group()
  spinner.name = `wheel-${side}-spinner`
  group.add(spinner)

  const outer = side === 'left' ? -1 : 1 // outer face direction along Z
  spinner.add(cylinderMesh({ radius, length: width, axis: 'z', segments: 40 }, mats.tire))
  // Tread blocks make rolling visible
  for (let i = 0; i < 16; i++) {
    const a = (i / 16) * Math.PI * 2
    const tread = boxMesh([0.004, 0.0016, width * 0.9], mats.tire, [Math.cos(a) * radius, Math.sin(a) * radius, 0])
    tread.rotation.z = a
    spinner.add(tread)
  }
  spinner.add(boxMesh([0.005, 0.0012, width * 1.01], mats.marker, [0, radius + 0.0002, 0])) // white index mark
  spinner.add(cylinderMesh({ radius: radius * 0.74, length: width * 1.06, axis: 'z' }, mats.hub))
  const faceZ = outer * (width * 0.53 + 0.001)
  for (let i = 0; i < 3; i++) {
    const spoke = boxMesh([radius * 1.36, 0.005, 0.002], mats.blackPlastic, [0, 0, faceZ])
    spoke.rotation.z = (i * Math.PI) / 3
    spinner.add(spoke)
  }
  spinner.add(cylinderMesh({ radius: 0.006, length: 0.004, axis: 'z' }, mats.metal, [0, 0, faceZ + outer * 0.001]))

  // Non-rotating motor output shaft (length adjusted when the wheelbase changes)
  const shaft = cylinderMesh({ radius: 0.0027, length: 1, axis: 'z', segments: 10 }, mats.white)
  shaft.name = `wheel-${side}-shaft`
  group.add(shaft)
  return { group, spinner, shaft }
}

/** Yellow TT gear motor with its metal can, mounted under the lower deck. */
export function buildTTMotor(mats, side, { z, axleHeight, deckBottom }) {
  const group = new THREE.Group()
  group.name = `motor-${side}`
  const height = 0.0225
  const y = Math.min(axleHeight, deckBottom - height / 2)
  group.add(boxMesh([0.065, height, 0.0185], mats.gearbox, [-0.012, y, z]))
  group.add(cylinderMesh({ radius: 0.0105, length: 0.022, axis: 'x' }, mats.metal, [-0.0555, y - 0.002, z]))
  group.add(boxMesh([0.004, 0.006, 0.006], mats.brass, [-0.068, y + 0.004, z])) // terminals
  return group
}

/** Ball caster at the front. */
export function buildCaster(mats, { x, deckBottom, ballRadius }) {
  const group = new THREE.Group()
  group.name = 'caster'
  const housingHeight = deckBottom - ballRadius * 1.6
  group.add(cylinderMesh({ radius: 0.012, radiusTop: 0.014, length: housingHeight }, mats.metal,
    [x, deckBottom - housingHeight / 2, 0]))
  group.add(mesh(new THREE.SphereGeometry(ballRadius, 20, 14), mats.metal, [x, ballRadius, 0]))
  return group
}

/** 2x18650 battery holder with cells. Origin = bottom centre. */
export function buildBatteryPack(mats) {
  const group = new THREE.Group()
  group.name = 'battery-pack'
  group.add(boxMesh([0.042, 0.012, 0.077], mats.blackPlastic, [0, 0.006, 0]))
  for (const dx of [-0.0105, 0.0105]) {
    group.add(cylinderMesh({ radius: 0.009, length: 0.065, axis: 'z', segments: 16 }, mats.cellWrap, [dx, 0.012, 0]))
  }
  return group
}

/** Mini breadboard carrying the L293D H-bridge. Origin = bottom centre. */
export function buildMotorDriverBoard(mats) {
  const group = new THREE.Group()
  group.name = 'l293d-board'
  group.add(boxMesh([0.035, 0.0085, 0.047], mats.white, [0, 0.00425, 0]))
  group.add(boxMesh([0.0195, 0.004, 0.0075], mats.blackPlastic, [0, 0.0105, 0]))
  return group
}

/** Arduino Uno R3. Origin = bottom centre of the PCB; USB connector faces -X (rear). */
export function buildArduino(mats) {
  const group = new THREE.Group()
  group.name = 'arduino-uno'
  group.add(boxMesh([0.0686, 0.0016, 0.0534], mats.pcbArduino, [0, 0.0008, 0]))
  group.add(boxMesh([0.016, 0.011, 0.012], mats.metal, [-0.031, 0.0071, -0.012])) // USB-B
  group.add(boxMesh([0.014, 0.011, 0.009], mats.blackPlastic, [-0.03, 0.0071, 0.017])) // DC jack
  group.add(boxMesh([0.035, 0.004, 0.0085], mats.blackPlastic, [0.008, 0.0036, 0.008])) // ATmega328P
  group.add(boxMesh([0.05, 0.0085, 0.0025], mats.blackPlastic, [0.006, 0.0058, -0.0245])) // digital headers
  group.add(boxMesh([0.04, 0.0085, 0.0025], mats.blackPlastic, [0.01, 0.0058, 0.0245])) // analog/power headers
  return group
}

/** HC-SR04. Origin = centre of the transducer faces (the ray origin); faces +X. */
export function buildUltrasonic(mats) {
  const group = new THREE.Group()
  group.name = 'ultrasonic'
  const pcbX = -0.0128
  group.add(boxMesh([0.0016, 0.02, 0.045], mats.pcbSensor, [pcbX, 0, 0]))
  for (const z of [-0.013, 0.013]) {
    group.add(cylinderMesh({ radius: 0.008, length: 0.012, axis: 'x' }, mats.metal, [-0.006, 0, z]))
    group.add(cylinderMesh({ radius: 0.0065, length: 0.0006, axis: 'x' }, mats.darkGrey, [0.0002, 0, z]))
  }
  group.add(boxMesh([0.0025, 0.0035, 0.009], mats.metal, [pcbX + 0.002, 0.0065, 0])) // crystal
  group.add(boxMesh([0.002, 0.0025, 0.012], mats.blackPlastic, [pcbX - 0.002, -0.0085, 0])) // pin header
  return group
}

/**
 * One LDR line-sensor module (photoresistor in a light shroud + white illumination LED).
 * Origin = sensor face centre, facing -Y (down).
 */
export function buildLdrModule(mats, side) {
  const group = new THREE.Group()
  group.name = `ldr-${side}`
  group.add(cylinderMesh({ radius: 0.0045, length: 0.007 }, mats.blackPlastic, [0, 0.0035, 0])) // shroud
  group.add(cylinderMesh({ radius: 0.0026, length: 0.001 }, mats.ldr, [0, -0.0003, 0]))
  const ledZ = side === 'left' ? -0.008 : 0.008 // LED on the outer side
  group.add(cylinderMesh({ radius: 0.0022, length: 0.005, segments: 12 }, mats.white, [0.0, 0.0025, ledZ]))
  return group
}

/** SG90 micro servo. Origin = bottom centre. */
export function buildServo(mats) {
  const group = new THREE.Group()
  group.name = 'servo-sg90'
  group.add(boxMesh([0.0225, 0.0225, 0.0122], mats.servo, [0, 0.01125, 0]))
  group.add(boxMesh([0.032, 0.0025, 0.0122], mats.servo, [0, 0.016, 0])) // mounting tabs
  group.add(cylinderMesh({ radius: 0.0025, length: 0.004, segments: 12 }, mats.white, [0.006, 0.0245, 0]))
  return group
}

/**
 * One gripper jaw. Origin = pivot; at yaw 0 the jaw points along +X, parallel to the
 * centreline. `inward` is +1 for the left jaw (which sits at -Z) and -1 for the right.
 */
export function buildJaw(mats, side, { length, innerOffset }) {
  const group = new THREE.Group()
  group.name = `jaw-${side}`
  const inward = side === 'left' ? 1 : -1
  const thickness = 0.004
  const armZ = inward * (innerOffset - thickness / 2)
  group.add(boxMesh([length, 0.03, thickness], mats.gripper, [length / 2, 0, armZ]))
  group.add(boxMesh([0.007, 0.03, 0.0095], mats.gripper, [length - 0.0035, 0, armZ + inward * 0.0065])) // hook
  group.add(boxMesh([length * 0.55, 0.022, 0.0012], mats.rubber, [length * 0.52, 0, armZ + inward * 0.0026])) // pad
  group.add(cylinderMesh({ radius: 0.0065, length: 0.006 }, mats.gripper, [0, 0.012, 0])) // pivot hub
  return group
}

/** A thin wire run between points (each point: [x, y, z]). */
export function buildWire(points, material, radius = 0.0009) {
  const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p)))
  return mesh(new THREE.TubeGeometry(curve, 24, radius, 6, false), material)
}

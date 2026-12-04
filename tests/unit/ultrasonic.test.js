import { describe, it, expect } from 'vitest'
import * as THREE from 'three'
import { UltrasonicSensor, ULTRASONIC_STATUS as U, ultrasonicOrigin } from '../../src/sensors/Ultrasonic.js'
import { ObstacleField } from '../../src/environment/ObstacleField.js'
import { RobotModel } from '../../src/robot/RobotModel.js'
import { Robot } from '../../src/robot/Robot.js'
import { DEFAULT_CONFIG, mergeConfig, ROBOT_DIMENSIONS as D } from '../../src/utils/Constants.js'

const cfg = DEFAULT_CONFIG
const FACE = D.ultrasonicForwardOffset // sensor face ahead of the axle
/** A 30 cm tall crate whose near face is `cm` centimetres ahead of the sensor face (robot at origin, heading +x). */
const crateAhead = (cm, extra = {}) => ({
  id: 'crate', type: 'box', x: FACE + cm / 100 + 0.1, y: 0, length: 0.2, width: 0.3, height: 0.3, ...extra,
})
const read = (obstacles, pose = { x: 0, y: 0, theta: 0 }, config = cfg, sensor = new UltrasonicSensor()) =>
  sensor.read(new ObstacleField(obstacles), pose, config)

describe('UltrasonicSensor', () => {
  it('detects an obstacle directly ahead and reports the distance in cm', () => {
    const r = read([crateAhead(40)])
    expect(r.status).toBe(U.VALID)
    expect(r.distanceCm).toBeCloseTo(40, 1)
    expect(r.hitId).toBe('crate')
  })

  it('measures different distances', () => {
    for (const cm of [5, 15, 20, 75, 150]) expect(read([crateAhead(cm)]).distanceCm).toBeCloseTo(cm, 1)
  })

  it('returns NO_ECHO when nothing is within range', () => {
    const r = read([crateAhead(250)]) // default range 200 cm
    expect(r.status).toBe(U.NO_ECHO)
    expect(r.distanceCm).toBeNull()
    expect(read([]).status).toBe(U.NO_ECHO)
    const longRange = read([crateAhead(250)], undefined, mergeConfig(cfg, { ultrasonicRangeCm: 300 }))
    expect(longRange.status).toBe(U.VALID)
  })

  it('does not detect objects behind the sensor', () => {
    const behind = { id: 'behind', type: 'box', x: -0.5, y: 0, length: 0.2, width: 0.3, height: 0.3 }
    expect(read([behind]).status).toBe(U.NO_ECHO)
  })

  it('does not detect objects outside the beam (field of view)', () => {
    // 1 m ahead, 0.5 m to the side: 26.6° off-axis > 15° half-angle
    const side = { id: 'side', type: 'cylinder', x: FACE + 1, y: 0.5, radius: 0.03, height: 0.3 }
    expect(read([side]).status).toBe(U.NO_ECHO)
    const wide = read([side], undefined, mergeConfig(cfg, { ultrasonicBeamHalfAngleDeg: 30 }))
    expect(wide.status).toBe(U.VALID)
  })

  it('detects an off-axis obstacle inside the beam at its slant distance', () => {
    const r = read([{ id: 'p', type: 'cylinder', x: FACE + 0.5, y: 0.1, radius: 0.02, height: 0.3 }])
    expect(r.status).toBe(U.VALID)
    expect(r.distanceCm).toBeGreaterThan(48)
    expect(r.distanceCm).toBeLessThan(51)
  })

  it('does not detect invisible objects', () => {
    expect(read([crateAhead(40, { visible: false })]).status).toBe(U.NO_ECHO)
  })

  it('reports INVALID inside the 2 cm blind zone and FAULT when the sensor has failed', () => {
    const blind = read([crateAhead(1)])
    expect(blind.status).toBe(U.INVALID)
    expect(blind.reason).toBe('BELOW_MIN_RANGE')
    const sensor = new UltrasonicSensor()
    sensor.setFault(true)
    const fault = read([crateAhead(40)], undefined, cfg, sensor)
    expect(fault.status).toBe(U.FAULT)
    expect(fault.distanceCm).toBeNull()
    sensor.setFault(false)
    expect(read([crateAhead(40)], undefined, cfg, sensor).status).toBe(U.VALID)
  })

  it('follows robot rotation and position', () => {
    // Robot at (2, 1) heading +y: an obstacle 40 cm in front of its sensor along +y
    const pose = { x: 2, y: 1, theta: Math.PI / 2 }
    const origin = ultrasonicOrigin(pose)
    expect(origin.x).toBeCloseTo(2)
    expect(origin.y).toBeCloseTo(1 + FACE)
    const ahead = { id: 'a', type: 'box', x: 2, y: 1 + FACE + 0.5, length: 0.3, width: 0.2, height: 0.3 }
    const r = read([ahead], pose)
    expect(r.distanceCm).toBeCloseTo(40, 1)
    // The same obstacle is not seen when the robot faces +x
    expect(read([ahead], { ...pose, theta: 0 }).status).toBe(U.NO_ECHO)
  })

  it('honours the mounting yaw', () => {
    const left = { id: 'l', type: 'cylinder', x: FACE + 0.5, y: 0.5, radius: 0.03, height: 0.3 }
    expect(read([left]).status).toBe(U.NO_ECHO)
    expect(read([left], undefined, mergeConfig(cfg, { ultrasonicMountYawDeg: 45 })).status).toBe(U.VALID)
  })

  it('adds seeded noise only when enabled', () => {
    const quiet = read([crateAhead(40)])
    expect(quiet.distanceCm).toBe(40)
    const noisy = mergeConfig(cfg, { ultrasonicNoiseCm: 2 })
    const a = new UltrasonicSensor({ seed: 3 })
    const b = new UltrasonicSensor({ seed: 3 })
    const field = new ObstacleField([crateAhead(40)])
    const va = Array.from({ length: 20 }, () => a.read(field, { x: 0, y: 0, theta: 0 }, noisy).distanceCm)
    const vb = Array.from({ length: 20 }, () => b.read(field, { x: 0, y: 0, theta: 0 }, noisy).distanceCm)
    expect(va).toEqual(vb)
    expect(new Set(va).size).toBeGreaterThan(5)
  })
})

describe('UltrasonicSensor does not detect the robot itself', () => {
  it('reports NO_ECHO in open space although the robot’s own jaws lie inside the cone', () => {
    const robot = new Robot(cfg, { x: 0, y: 0, theta: 0 })
    const model = new RobotModel(cfg)
    model.sync(robot)
    model.root.updateMatrixWorld(true)
    // The jaw tips are physically in front of the sensor face, inside the beam
    const tip = new THREE.Vector3(D.gripperJawLength, 0, 0).applyMatrix4(model.parts.jawLeft.matrixWorld)
    expect(tip.x).toBeGreaterThan(FACE)
    expect(read([], robot.pose).status).toBe(U.NO_ECHO)
  })
})

describe('UltrasonicSensor non-finite distances (review)', () => {
  it('labels a non-finite distance as an INVALID fault reading, not as "too close"', () => {
    const sensor = new UltrasonicSensor()
    const r = read([crateAhead(40)], undefined, mergeConfig(cfg, { ultrasonicNoiseCm: 1 }), Object.assign(sensor, { gaussian: () => NaN }))
    expect(r.status).toBe(U.INVALID)
    expect(r.reason).toBe('NON_FINITE')
  })
})

import { describe, it, expect } from 'vitest'
import * as THREE from 'three'
import { groundToWorld, worldToGround, applyPose } from '../../src/render/coords.js'
import { RobotModel } from '../../src/robot/RobotModel.js'
import { Robot } from '../../src/robot/Robot.js'
import { DEFAULT_CONFIG, mergeConfig, ROBOT_DIMENSIONS } from '../../src/utils/Constants.js'

describe('coordinate mapping', () => {
  it('maps the 2D ground plane (x, y) to Three.js (x, h, -y) and back', () => {
    const w = groundToWorld(1, 2, 0.5)
    expect(w).toEqual({ x: 1, y: 0.5, z: -2 })
    expect(worldToGround(w.x, w.z)).toEqual({ x: 1, y: 2 })
  })

  it('applies heading so that the local +X axis points along theta', () => {
    const obj = new THREE.Object3D()
    applyPose(obj, { x: 1, y: 1, theta: Math.PI / 2 })
    obj.updateMatrixWorld(true)
    const forward = new THREE.Vector3(1, 0, 0).applyQuaternion(obj.quaternion)
    // theta = 90deg => forward is +y in 2D => -z in world
    expect(forward.x).toBeCloseTo(0)
    expect(forward.z).toBeCloseTo(-1)
    expect(obj.position.z).toBeCloseTo(-1)
  })
})

describe('RobotModel', () => {
  const model = new RobotModel(DEFAULT_CONFIG)

  it('contains every required component as a separate object', () => {
    const names = [
      'chassis', 'wheel-left', 'wheel-right', 'motor-left', 'motor-right', 'caster',
      'gripper', 'jaw-left', 'jaw-right', 'package-holder', 'ldr-left', 'ldr-right',
      'ldr-spot-left', 'ldr-spot-right', 'ultrasonic', 'ultrasonic-cone', 'status-led', 'buzzer',
    ]
    for (const name of names) expect(model.root.getObjectByName(name), name).toBeDefined()
  })

  it('places the left wheel on the robot left (-Z local) at half the wheelbase', () => {
    expect(model.parts.wheelLeft.position.z).toBeCloseTo(-DEFAULT_CONFIG.wheelBase / 2)
    expect(model.parts.wheelRight.position.z).toBeCloseTo(DEFAULT_CONFIG.wheelBase / 2)
  })

  it('places the LDR detection spots on the ground under the sensors', () => {
    const spot = model.parts.ldrSpotLeft.position
    expect(spot.x).toBeCloseTo(DEFAULT_CONFIG.ldrForwardOffset)
    expect(spot.z).toBeCloseTo(-DEFAULT_CONFIG.ldrLeftOffset) // left = -Z
    expect(spot.y).toBeLessThan(0.005)
  })

  it('sync() copies pose, wheel rotation and gripper angle from the robot state', () => {
    const robot = new Robot(mergeConfig(DEFAULT_CONFIG, { motorAcceleration: 50 }), { x: 0.3, y: 0.4, theta: 0.5 })
    robot.motors.setCommands(255, 100)
    robot.gripper.close()
    for (let i = 0; i < 60; i++) robot.update(1 / 60)
    model.sync(robot)
    expect(model.root.position.x).toBeCloseTo(robot.pose.x)
    expect(model.root.position.z).toBeCloseTo(-robot.pose.y)
    expect(model.root.rotation.y).toBeCloseTo(robot.pose.theta)
    expect(model.parts.wheelLeftSpinner.rotation.z).toBeCloseTo(-robot.motors.left.wheelAngle)
    expect(model.parts.wheelRightSpinner.rotation.z).toBeCloseTo(-robot.motors.right.wheelAngle)
    expect(model.parts.jawLeft.rotation.y).toBeCloseTo(robot.gripper.jawYaw)
    expect(model.parts.jawRight.rotation.y).toBeCloseTo(-robot.gripper.jawYaw)
  })

  it('applyConfig() moves the wheels for a new wheelbase and rescales the ultrasonic cone', () => {
    const m = new RobotModel(DEFAULT_CONFIG)
    m.applyConfig(mergeConfig(DEFAULT_CONFIG, { wheelBase: 0.2, ultrasonicRangeCm: 100 }))
    expect(m.parts.wheelRight.position.z).toBeCloseTo(0.1)
    expect(m.parts.ultrasonicCone.scale.x).toBeCloseTo(1.0)
  })

  it('setStatusLed() changes the LED emissive colour', () => {
    model.setStatusLed(0xff0000)
    expect(model.parts.statusLed.material.emissive.getHex()).toBe(0xff0000)
  })
})

describe('RobotModel visual helpers', () => {
  it('recolours LDR spots, toggles the cone and disposes cleanly', () => {
    const m = new RobotModel(DEFAULT_CONFIG)
    m.setLdrSpotColor('left', 0x111111)
    m.setLdrSpotColor('right', 0xeeeeee)
    expect(m.parts.ldrSpotLeft.userData.material.color.getHex()).toBe(0x111111)
    expect(m.parts.ldrSpotRight.userData.material.color.getHex()).toBe(0xeeeeee)
    m.setConeVisible(false)
    expect(m.parts.ultrasonicCone.visible).toBe(false)
    expect(() => m.dispose()).not.toThrow()
  })

  it('lifts the chassis when larger wheels are configured', () => {
    const m = new RobotModel(mergeConfig(DEFAULT_CONFIG, { wheelRadius: 0.043 }))
    expect(m.parts.chassis.position.y).toBeCloseTo(0.01)
    expect(m.parts.wheelLeft.position.y).toBeCloseTo(0.043)
  })
})

describe('RobotModel ↔ LDR sensor consistency', () => {
  it('draws each LDR spot exactly where the virtual sensor samples, for any pose and offsets', async () => {
    const { sensorWorldPosition } = await import('../../src/sensors/LDR.js')
    const config = mergeConfig(DEFAULT_CONFIG, { ldrLeftOffset: 0.017, ldrRightOffset: 0.012, ldrForwardOffset: 0.11 })
    const robot = new Robot(config, { x: 0.7, y: -0.4, theta: 2.1 })
    const m = new RobotModel(DEFAULT_CONFIG)
    m.sync(robot) // picks up the new config
    m.root.updateMatrixWorld(true)
    const left = new THREE.Vector3().setFromMatrixPosition(m.parts.ldrSpotLeft.matrixWorld)
    const right = new THREE.Vector3().setFromMatrixPosition(m.parts.ldrSpotRight.matrixWorld)
    const expectLeft = sensorWorldPosition(robot.pose, config.ldrForwardOffset, config.ldrLeftOffset)
    const expectRight = sensorWorldPosition(robot.pose, config.ldrForwardOffset, -config.ldrRightOffset)
    expect(left.x).toBeCloseTo(expectLeft.x, 9)
    expect(-left.z).toBeCloseTo(expectLeft.y, 9)
    expect(right.x).toBeCloseTo(expectRight.x, 9)
    expect(-right.z).toBeCloseTo(expectRight.y, 9)
  })

  it('toggles all sensor visualisation together', () => {
    const m = new RobotModel(DEFAULT_CONFIG)
    m.setSensorVisualsVisible(false)
    expect(m.sensorVisualsVisible).toBe(false)
    expect(m.parts.ldrSpotLeft.visible).toBe(false)
    expect(m.parts.ultrasonicCone.visible).toBe(false)
  })
})

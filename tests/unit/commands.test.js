import { describe, it, expect, vi } from 'vitest'
import { createWorld } from '../../src/simulation/World.js'
import { createCommands } from '../../src/app/commands.js'
import { EchoVisual } from '../../src/render/EchoVisual.js'
import { RobotModel } from '../../src/robot/RobotModel.js'

/** Real world + command handlers; only the browser-specific UI pieces are stubbed. */
function setup({ confirm = () => true } = {}) {
  const w = createWorld()
  const ui = {
    keyboard: { releaseAll: vi.fn() },
    model: new RobotModel(w.robot.config),
    view: { jumpTo: vi.fn(), cycleCameraMode: vi.fn(() => 'free') },
    dashboard: { setCameraMode: vi.fn(), clearLog: vi.fn() },
    confirm: vi.fn(confirm),
  }
  const commands = createCommands(w, ui)
  const run = (seconds) => { for (let i = 0; i < Math.round(seconds * 120); i++) w.sim.step() }
  run(0.3)
  return { w, ui, commands, run }
}

describe('operator commands', () => {
  it('Space stop is ordinary: not latched, leaves AUTONOMOUS, robot can drive again immediately', () => {
    const { w, ui, commands, run } = setup()
    commands.autoOn()
    run(1)
    commands.stop()
    expect(w.safety.estop.latched).toBe(false)
    expect(w.arbiter.mode).toBe('MANUAL')
    expect(ui.keyboard.releaseAll).toHaveBeenCalled()
    expect(w.arbiter.submit('MANUAL', 150, 150)).toBe(true)
    expect(w.robot.motors.left.command).toBe(150)
  })

  it('estop latches; a second press is harmless', () => {
    const { w, commands } = setup()
    commands.estop()
    commands.estop()
    expect(w.safety.estop.latched).toBe(true)
    expect(w.logger.entries.some((e) => /already latched/.test(e.message))).toBe(true)
  })

  it('resetEstop asks for confirmation; cancelling keeps the latch', () => {
    const { w, ui, commands } = setup({ confirm: () => false })
    commands.estop()
    commands.resetEstop()
    expect(ui.confirm).toHaveBeenCalledOnce()
    expect(w.safety.estop.latched).toBe(true)
    expect(w.logger.entries.some((e) => /reset cancelled/.test(e.message))).toBe(true)
  })

  it('confirmed reset releases the latch without restarting anything', () => {
    const { w, commands, run } = setup()
    commands.autoOn()
    run(1)
    commands.estop()
    run(1)
    const pose = { ...w.robot.pose }
    commands.resetEstop()
    expect(w.safety.estop.latched).toBe(false)
    run(2)
    expect(w.robot.pose).toEqual(pose)
    expect(w.line.follower.status).toBe('DISABLED')
  })

  it('resetEstop when not latched does nothing', () => {
    const { w, ui, commands } = setup()
    commands.resetEstop()
    expect(ui.confirm).not.toHaveBeenCalled()
    expect(w.logger.entries.some((e) => /not latched/.test(e.message))).toBe(true)
  })

  it('reset (R) returns to the start but never clears a latched E-stop', () => {
    const { w, commands, run } = setup()
    commands.autoOn()
    run(2)
    commands.estop()
    commands.reset()
    expect(w.robot.pose).toEqual(w.startPose)
    expect(w.safety.estop.latched).toBe(true)
    expect(w.safety.obstacle.state).toBe('INITIALIZING') // sensor is re-validated
  })

  it('places a test obstacle ahead of the sensor and removes it again', () => {
    const { w, commands, run } = setup()
    commands.placeObstacle()
    run(0.2)
    expect(w.safety.latest.status).toBe('VALID')
    expect(w.safety.latest.distanceCm).toBeCloseTo(45, 0)
    commands.clearObstacles()
    expect(w.field.obstacles.some((o) => o.kind === 'test')).toBe(false)
  })

  it('toggles the service cart and the simulated sensor fault', () => {
    const { w, commands, run } = setup()
    commands.toggleCart()
    expect(w.field.get('cart').visible).toBe(false)
    commands.toggleCart()
    expect(w.field.get('cart').visible).toBe(true)
    commands.toggleFault()
    run(0.3)
    expect(w.safety.state).toBe('SENSOR_FAULT')
    commands.toggleFault()
    run(0.3)
    expect(w.safety.state).toBe('CLEAR')
  })

  it('toggleAuto, autoOff, pause, gripper, camera, sensors and clearLog behave', () => {
    const { w, ui, commands } = setup()
    commands.toggleAuto()
    expect(w.arbiter.mode).toBe('AUTONOMOUS')
    commands.toggleAuto()
    expect(w.arbiter.mode).toBe('MANUAL')
    commands.autoOn()
    commands.autoOff()
    expect(w.arbiter.mode).toBe('MANUAL')
    commands.pause()
    expect(w.sim.paused).toBe(true)
    commands.pause()
    expect(w.sim.paused).toBe(false)
    commands.gripper()
    expect(w.robot.gripper.isCommandedClosed).toBe(true)
    commands.camera()
    expect(ui.dashboard.setCameraMode).toHaveBeenCalledWith('free')
    commands.sensors()
    expect(ui.model.sensorVisualsVisible).toBe(false)
    commands.clearLog()
    expect(w.logger.entries).toEqual([])
  })
})

describe('EchoVisual', () => {
  it('draws a ray to the hit point and hides without an echo or when disabled', () => {
    const echo = new EchoVisual()
    const reading = { origin: { x: 0, y: 0 }, hitPoint: { x: 0.3, y: 0.1 } }
    echo.update(reading, 0xff0000)
    expect(echo.root.visible).toBe(true)
    expect(echo.dot.position.x).toBeCloseTo(0.3)
    expect(echo.dot.position.z).toBeCloseTo(-0.1)
    expect(echo.material.color.getHex()).toBe(0xff0000)
    echo.update(reading, 0xff0000, false)
    expect(echo.root.visible).toBe(false)
    echo.update({ origin: { x: 0, y: 0 } }, 0xff0000)
    expect(echo.root.visible).toBe(false)
    echo.update(null, 0)
    expect(echo.root.visible).toBe(false)
  })
})

describe('commands release held keys and clear held requests (review)', () => {
  it('autoOff and toggleAuto release held drive keys', () => {
    const { ui, commands } = setup()
    commands.autoOn()
    ui.keyboard.releaseAll.mockClear()
    commands.autoOff()
    expect(ui.keyboard.releaseAll).toHaveBeenCalled()
    commands.toggleAuto()
    ui.keyboard.releaseAll.mockClear()
    commands.toggleAuto()
    expect(ui.keyboard.releaseAll).toHaveBeenCalled()
  })

  it('reset clears the held motor request in the arbiter', () => {
    const { w, commands } = setup()
    w.arbiter.submit('MANUAL', 200, 200)
    commands.reset()
    expect(w.arbiter.requested).toBeNull()
    expect(w.arbiter.applied).toEqual({ left: 0, right: 0 })
  })
})

describe('navigation commands (Phase 4)', () => {
  it('navigate, startMission, stopNav, restartNav and clearBlocked drive the navigation system', () => {
    const { w, ui, commands, run } = setup()
    ui.dashboard.selectedDestination = 'delivery'
    commands.navigate()
    expect(w.navigation.controller.target).toBe('delivery')
    expect(w.arbiter.mode).toBe('AUTONOMOUS')
    run(1)
    commands.stopNav()
    expect(w.navigation.controller.status).toBe('IDLE')
    expect(w.arbiter.mode).toBe('MANUAL')
    commands.restartNav()
    expect(w.navigation.controller.target).toBe('delivery')
    w.navigation.controller.unavailable = new Set(['x'])
    commands.clearBlocked()
    expect(w.navigation.controller.unavailable.size).toBe(0)
    commands.stopNav()
    w.navigation.lastTarget = null
    w.navigation.mission.reset()
    commands.restartNav()
    expect(w.logger.entries.some((e) => /Nothing to restart/.test(e.message))).toBe(true)
    commands.startMission() // createWorld() without a mission: refused gracefully
    expect(w.navigation.mission.status).toBe('IDLE')
    expect(w.logger.entries.some((e) => /No mission defined/.test(e.message))).toBe(true)
  })
})

describe('package commands (Phase 5)', () => {
  it('createPackage, startDelivery, resetMission and the jaw buttons go through the package system', async () => {
    const { SCENES } = await import('../../src/environment/routes.js')
    const scene = SCENES.network
    const w = createWorld({ route: scene.route, obstacles: scene.obstacles, mission: scene.mission, packages: scene.packages })
    const ui = {
      keyboard: { releaseAll: vi.fn() },
      model: new RobotModel(w.robot.config),
      view: { jumpTo: vi.fn(), cycleCameraMode: vi.fn() },
      dashboard: { selectedPackage: 'PKG-1', selectedPackageDestination: 'DELIVERY', setCameraMode: vi.fn(), clearLog: vi.fn() },
      confirm: () => true,
    }
    const commands = createCommands(w, ui)
    const run = (seconds) => { for (let i = 0; i < Math.round(seconds * 120); i++) w.sim.step() }
    run(0.3)
    commands.gripperClose()
    expect(w.robot.gripper.isCommandedClosed).toBe(true)
    commands.gripperOpen()
    expect(w.robot.gripper.isCommandedClosed).toBe(false)
    commands.createPackage() // the slot is taken by PKG-1
    expect(w.packages.registry.packages).toHaveLength(1)

    commands.startDelivery()
    expect(w.navigation.mission.state).toBe('NAVIGATING_TO_PICKUP')
    expect(w.arbiter.mode).toBe('AUTONOMOUS')
    commands.gripper() // the mission owns the gripper
    expect(w.packages.lastRefusal).toMatch(/mission controls the gripper/)
    run(1)
    commands.resetMission()
    expect(w.navigation.mission.state).toBe('IDLE')
    expect(w.arbiter.mode).toBe('MANUAL')

    commands.startMission() // the scene's mission is the package delivery
    expect(w.navigation.mission.state).toBe('NAVIGATING_TO_PICKUP')
    run(1)
    commands.reset() // scene reset restores the robot and the package layout
    expect(w.navigation.mission.state).toBe('IDLE')
    expect(w.packages.registry.get('PKG-1').state).toBe('AVAILABLE')
  })
})

describe('Arduino link commands (Phase 7)', () => {
  it('press D4, cut and restore the link, toggle noise and stall Arduino 2 — all in simulation time', () => {
    const { w, commands, run } = setup()
    expect(w.telemetry.snapshot.screenName).toBe('Main')
    commands.lcdButton()
    run(0.4)
    expect(w.telemetry.snapshot.screenName).toBe('Sensors')

    commands.toggleLink()
    expect(w.telemetry.connected).toBe(false)
    expect(w.logger.entries.some((e) => /Arduino link cut/.test(e.message))).toBe(true)
    run(2)
    expect(w.telemetry.snapshot.link).toBe('LOST')
    commands.toggleLink()
    expect(w.telemetry.connected).toBe(true)
    run(1)
    expect(w.telemetry.snapshot.link).toBe('OK')

    commands.toggleLinkNoise()
    expect(w.telemetry.snapshot.wire.noise).toBe(true)
    commands.toggleLinkNoise()
    expect(w.telemetry.snapshot.wire.noise).toBe(false)

    commands.stallArduino2()
    run(0.1)
    expect(w.telemetry.snapshot.stalled).toBe(true)
    run(2.5)
    expect(w.telemetry.snapshot.stalled).toBe(false)
    expect(w.telemetry.snapshot.overflows).toBeGreaterThanOrEqual(1)
  })
})

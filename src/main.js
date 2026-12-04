/**
 * Application entry point: wires physics, rendering, input and UI together.
 *
 * Data flow per animation frame:
 *   keyboard ─▶ (step hook) manual controller ─▶ motor PWM ─▶ Robot.update (fixed 120 Hz)
 *   Robot state ─▶ RobotModel.sync ─▶ render       Robot state ─▶ Telemetry ─▶ Dashboard (10 Hz)
 */
import './styles.css'
import { DEFAULT_CONFIG, DEFAULT_START_POSE, SIMULATION } from './utils/Constants.js'
import { Logger, LOG_CATEGORIES as CAT } from './utils/Logger.js'
import { Robot } from './robot/Robot.js'
import { RobotModel } from './robot/RobotModel.js'
import { computeManualCommand, manualSettingsFromConfig } from './robot/RobotController.js'
import { Simulation } from './simulation/Simulation.js'
import { Warehouse } from './environment/Warehouse.js'
import { SceneRenderer } from './render/SceneRenderer.js'
import { KeyboardControls } from './ui/Controls.js'
import { Dashboard } from './ui/Dashboard.js'
import { createTelemetrySnapshot } from './ui/Telemetry.js'

const LED_COLORS = Object.freeze({ idle: 0x2979ff, moving: 0x00e676, paused: 0xffb300 })
// Which source owns the motors. Only MANUAL exists in Phase 1; the safety supervisor
// (Phase 3) and state machine (Phase 5) add AUTO and HARDWARE behind one arbitration point.
const CONTROL_MODE = 'MANUAL'

function describeInput({ forward, turn }) {
  if (forward === 0 && turn === 0) return 'stop'
  const f = forward > 0 ? 'forward' : forward < 0 ? 'reverse' : 'pivot'
  const t = turn > 0 ? ' left' : turn < 0 ? ' right' : ''
  return `${f}${t}`
}

function showFatal(error) {
  console.error('Simulation failed:', error)
  const overlay = document.getElementById('fatal')
  if (!overlay) return
  const isWebGl = /webgl|context/i.test(error.message)
  overlay.querySelector('[data-fatal-message]').textContent = isWebGl
    ? `${error.message}. Check that WebGL/hardware acceleration is enabled, then reload.`
    : `${error.message}. See the browser console for details, then reload.`
  overlay.hidden = false
}

function createApp() {
  const config = DEFAULT_CONFIG
  const logger = new Logger()
  const robot = new Robot(config, DEFAULT_START_POSE)
  const sim = new Simulation({ robot })
  logger.setClock(() => sim.simTime)

  const view = new SceneRenderer(document.getElementById('viewport'))
  const warehouse = new Warehouse()
  const model = new RobotModel(config)
  view.scene.add(warehouse.root, model.root)

  const commands = {
    pause: () => {
      if (sim.paused) sim.resume()
      else sim.pause()
      logger.info(CAT.SYSTEM, sim.paused ? 'Simulation paused' : 'Simulation resumed')
    },
    reset: () => {
      keyboard.releaseAll()
      robot.resetPose(DEFAULT_START_POSE)
      logger.info(CAT.SYSTEM, 'Robot reset to start pose')
    },
    stop: () => {
      // Releasing the keys latches the stop: auto-repeat never re-adds a key, so driving
      // resumes only after a fresh key press
      keyboard.releaseAll()
      robot.motors.stop()
      logger.info(CAT.MOTION, 'Manual stop: motor PWM set to 0 (press a drive key to continue)')
    },
    gripper: () => {
      robot.gripper.toggle()
      const closing = robot.gripper.isCommandedClosed
      logger.info(CAT.GRIPPER, `Gripper ${closing ? 'closing' : 'opening'} → ${robot.gripper.servo.target}°`)
    },
    camera: () => dashboard.setCameraMode(view.cycleCameraMode()),
    cone: () => model.setConeVisible(!model.parts.ultrasonicCone.visible),
    clearLog: () => {
      logger.clear()
      dashboard.clearLog()
    },
  }
  const runCommand = (name) => {
    const command = commands[name]
    if (!command) throw new Error(`Unknown command "${name}"`)
    command()
  }

  const dashboard = new Dashboard(
    { panel: document.getElementById('panel'), topbar: document.getElementById('topbar') },
    { onCommand: runCommand },
  )
  logger.subscribe((entry) => dashboard.appendLog(entry))
  const keyboard = new KeyboardControls(window, { onAction: runCommand })

  // Manual teleoperation, sampled once per fixed physics step
  let lastInput = 'stop'
  sim.addStepHook(() => {
    if (CONTROL_MODE !== 'MANUAL') return
    const input = keyboard.getManualInput()
    const { left, right } = computeManualCommand(input, manualSettingsFromConfig(robot.config))
    robot.motors.setCommands(left, right)
    const description = describeInput(input)
    if (description !== lastInput) {
      logger.debug(CAT.MOTION, `Manual drive: ${description} (L ${left}, R ${right})`)
      lastInput = description
    }
  })

  logger.info(CAT.SYSTEM, 'Simulation ready — drive with W/A/S/D or the arrow keys')
  return { robot, sim, view, model, dashboard, keyboard, logger }
}

function startLoop(app) {
  const { robot, sim, view, model, dashboard } = app
  let last = performance.now()
  let lastUi = 0
  let fps = 60
  let ledColor = null

  const frame = (now) => {
    try {
      // The first rAF timestamp may precede performance.now(): never allow a negative dt
      const frameDt = Math.max(0, Math.min((now - last) / 1000, SIMULATION.maxFrameTime))
      last = now
      if (frameDt > 0) fps += (1 / frameDt - fps) * 0.05

      sim.advance(frameDt)
      model.sync(robot)

      const led = sim.paused ? LED_COLORS.paused : robot.isMoving ? LED_COLORS.moving : LED_COLORS.idle
      if (led !== ledColor) {
        model.setStatusLed(led)
        ledColor = led
      }

      view.updateCamera(model.root, frameDt)
      view.render()

      if (now - lastUi >= SIMULATION.telemetryIntervalMs) {
        dashboard.update(createTelemetrySnapshot({ robot, sim, mode: CONTROL_MODE, fps }))
        lastUi = now
      }
      requestAnimationFrame(frame)
    } catch (error) {
      showFatal(error)
    }
  }
  requestAnimationFrame(frame)
}

try {
  const app = createApp()
  startLoop(app)
  if (import.meta.env.DEV) {
    // Debug/test handle (used by the Playwright smoke tests); not included in production builds
    window.__adr = app
  }
} catch (error) {
  showFatal(error)
}

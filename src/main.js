/**
 * Application entry point: wires physics, sensing, control, rendering and UI together.
 *
 * Per fixed 120 Hz step (Simulation hooks, in this order):
 *   1. LineFollowingSystem — samples the LDRs every sensorSampleIntervalMs, runs the marker
 *      detector and (in AUTO) the line follower → ControlArbiter
 *   2. Manual teleoperation (keyboard) → ControlArbiter (only accepted in MANUAL)
 *   3. Robot.update — motors + differential-drive kinematics
 * Per animation frame: RobotModel.sync → render; Telemetry → Dashboard at 10 Hz.
 */
import './styles.css'
import { DEFAULT_CONFIG, SIMULATION, mergeConfig } from './utils/Constants.js'
import { Logger, LOG_CATEGORIES as CAT } from './utils/Logger.js'
import { Robot } from './robot/Robot.js'
import { RobotModel } from './robot/RobotModel.js'
import { ControlArbiter, CONTROL_MODES } from './robot/ControlArbiter.js'
import { computeManualCommand, manualSettingsFromConfig } from './robot/RobotController.js'
import { Simulation } from './simulation/Simulation.js'
import { LineFollowingSystem } from './simulation/LineFollowingSystem.js'
import { Warehouse } from './environment/Warehouse.js'
import { buildTrack } from './environment/TrackGeometry.js'
import { TrackMesh } from './environment/TrackMesh.js'
import { DEFAULT_ROUTE } from './environment/routes.js'
import { SceneRenderer } from './render/SceneRenderer.js'
import { statusLedColor, ldrSpotColor } from './render/indicators.js'
import { KeyboardControls } from './ui/Controls.js'
import { Dashboard } from './ui/Dashboard.js'
import { createTelemetrySnapshot } from './ui/Telemetry.js'

const PARAM_LOG_DELAY_MS = 500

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

/** Headless simulation objects (no DOM). */
function createWorld() {
  const track = buildTrack(DEFAULT_ROUTE)
  const startPose = track.stationPose('start')
  const robot = new Robot(DEFAULT_CONFIG, startPose)
  const sim = new Simulation({ robot })
  const logger = new Logger({ clock: () => sim.simTime })
  const arbiter = new ControlArbiter(robot.motors)
  const line = new LineFollowingSystem({ robot, track, arbiter, logger })
  sim.addStepHook(line.step) // sensors + autonomous control run before manual input
  arbiter.onModeChange(({ from, to, reason }) => logger.info(CAT.STATE, `Control mode ${from} → ${to} (${reason})`))
  return { track, startPose, robot, sim, logger, arbiter, line }
}

/** Manual teleoperation hook: only effective while MANUAL owns the motors. */
function attachManualControl({ sim, robot, arbiter, logger }, keyboard) {
  let lastInput = 'stop'
  let warnedIgnored = false
  sim.addStepHook(() => {
    const input = keyboard.getManualInput()
    if (arbiter.mode !== CONTROL_MODES.MANUAL) {
      if (keyboard.isDriving && !warnedIgnored) {
        logger.warn(CAT.SAFETY, 'Manual drive ignored: AUTO mode owns the motors (press Space or L to take over)')
      }
      warnedIgnored = keyboard.isDriving
      return
    }
    warnedIgnored = false
    const { left, right } = computeManualCommand(input, manualSettingsFromConfig(robot.config))
    arbiter.submit(CONTROL_MODES.MANUAL, left, right)
    const description = describeInput(input)
    if (description !== lastInput) {
      logger.debug(CAT.MOTION, `Manual drive: ${description} (L ${left}, R ${right})`)
      lastInput = description
    }
  })
}

function createCommands(world, ui) {
  const { robot, sim, logger, arbiter, line, startPose } = world
  const isAuto = () => arbiter.mode === CONTROL_MODES.AUTO
  return {
    autoOn: () => {
      ui.keyboard.releaseAll()
      line.enable()
    },
    autoOff: () => line.disable('operator'),
    toggleAuto: () => {
      if (isAuto()) {
        line.disable('operator (L)')
        return
      }
      ui.keyboard.releaseAll()
      line.enable()
    },
    pause: () => {
      if (sim.paused) sim.resume()
      else sim.pause()
      logger.info(CAT.SYSTEM, sim.paused ? 'Simulation paused' : 'Simulation resumed')
    },
    reset: () => {
      ui.keyboard.releaseAll()
      line.disable('reset')
      line.reset()
      robot.resetPose(startPose)
      ui.model.sync(robot)
      ui.view.jumpTo(ui.model.root)
      logger.info(CAT.SYSTEM, 'Robot reset to the start station')
    },
    stop: () => {
      // Space always stops. In AUTO it also hands control back to MANUAL. Releasing the
      // keys latches the stop: driving resumes only after a fresh key press.
      ui.keyboard.releaseAll()
      if (isAuto()) line.disable('operator stop (Space)')
      arbiter.stop('operator stop')
      logger.info(CAT.MOTION, 'Stop: motor PWM set to 0')
    },
    gripper: () => {
      robot.gripper.toggle()
      const closing = robot.gripper.isCommandedClosed
      logger.info(CAT.GRIPPER, `Gripper ${closing ? 'closing' : 'opening'} → ${robot.gripper.servo.target}°`)
    },
    camera: () => ui.dashboard.setCameraMode(ui.view.cycleCameraMode()),
    sensors: () => ui.model.setSensorVisualsVisible(!ui.model.sensorVisualsVisible),
    clearLog: () => {
      logger.clear()
      ui.dashboard.clearLog()
    },
  }
}

/** Validated parameter updates from the dashboard sliders. */
function createParamHandler({ robot, logger }, ui) {
  const pendingLogs = new Map()
  return (key, value) => {
    try {
      robot.applyConfig(mergeConfig(robot.config, { [key]: value }))
      ui.dashboard.showParamError('')
      clearTimeout(pendingLogs.get(key))
      pendingLogs.set(key, setTimeout(() => logger.info(CAT.SYSTEM, `Parameter ${key} = ${robot.config[key]}`), PARAM_LOG_DELAY_MS))
    } catch (error) {
      ui.dashboard.showParamError(error.message)
      ui.dashboard.setParams(robot.config) // snap the slider back to the valid value
    }
  }
}

function createApp() {
  const world = createWorld()
  const { robot, logger, line, track } = world

  const view = new SceneRenderer(document.getElementById('viewport'))
  const model = new RobotModel(robot.config)
  view.scene.add(new Warehouse().root, new TrackMesh(track).root, model.root)
  model.sync(robot)
  view.jumpTo(model.root)

  const ui = { view, model, keyboard: null, dashboard: null }
  const commands = createCommands(world, ui)
  const runCommand = (name) => {
    const command = commands[name]
    if (!command) throw new Error(`Unknown command "${name}"`)
    command()
  }
  ui.dashboard = new Dashboard(
    {
      panel: document.getElementById('panel'),
      topbar: document.getElementById('topbar'),
      overlay: document.getElementById('viewport'),
    },
    {
      onCommand: runCommand,
      onParam: createParamHandler(world, ui),
      onControllerMode: (mode) => line.setControllerMode(mode),
    },
  )
  ui.dashboard.setParams(robot.config)
  logger.subscribe((entry) => ui.dashboard.appendLog(entry))
  ui.keyboard = new KeyboardControls(window, { onAction: runCommand })
  attachManualControl(world, ui.keyboard)

  logger.info(CAT.SYSTEM, `Route "${DEFAULT_ROUTE.name}" loaded — press L or "Start line following"`)
  return { ...world, ...ui }
}

function startLoop(app) {
  const { robot, sim, view, model, dashboard, arbiter, line } = app
  let last = performance.now()
  let lastUi = 0
  let fps = 60
  const shown = { led: null, left: null, right: null }

  const updateIndicators = () => {
    const led = statusLedColor({ paused: sim.paused, mode: arbiter.mode, followerStatus: line.follower.status, moving: robot.isMoving })
    if (led !== shown.led) model.setStatusLed((shown.led = led))
    for (const side of ['left', 'right']) {
      const color = ldrSpotColor(line.latest?.[side], robot.config.linePresenceLevel)
      if (color !== shown[side]) model.setLdrSpotColor(side, (shown[side] = color))
    }
  }

  const frame = (now) => {
    try {
      // The first rAF timestamp may precede performance.now(): never allow a negative dt
      const frameDt = Math.max(0, Math.min((now - last) / 1000, SIMULATION.maxFrameTime))
      last = now
      if (frameDt > 0) fps += (1 / frameDt - fps) * 0.05

      sim.advance(frameDt)
      model.sync(robot)
      updateIndicators()
      view.updateCamera(model.root, frameDt)
      view.render()

      if (now - lastUi >= SIMULATION.telemetryIntervalMs) {
        dashboard.update(createTelemetrySnapshot({ robot, sim, mode: arbiter.mode, fps, line }))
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
    // Debug/test handle (used by the Playwright tests); not included in production builds
    window.__adr = app
  }
} catch (error) {
  showFatal(error)
}

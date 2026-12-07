/**
 * Application entry point: builds the headless world (createWorld), adds rendering, input
 * and the dashboard, and runs the render loop.
 *
 * Per fixed 120 Hz step (see simulation/World.js for the full order):
 *   world → safety (ultrasonic, E-stop, enforce) → autonomy (LDRs, follower) → manual
 *   (keyboard) → Robot.update. Every motor command goes through the ControlArbiter.
 * Per animation frame: RobotModel/obstacle sync → indicators → render; dashboard at 10 Hz.
 */
import './styles.css'
import { SIMULATION, mergeConfig } from './utils/Constants.js'
import { LOG_CATEGORIES as CAT } from './utils/Logger.js'
import { RobotModel } from './robot/RobotModel.js'
import { CONTROL_SOURCES } from './robot/ControlArbiter.js'
import { computeManualCommand, manualSettingsFromConfig } from './robot/RobotController.js'
import { createWorld, HOOK_PRIORITY } from './simulation/World.js'
import { Warehouse } from './environment/Warehouse.js'
import { TrackMesh } from './environment/TrackMesh.js'
import { ObstacleMeshes } from './environment/ObstacleMeshes.js'
import { SCENES } from './environment/routes.js'
import { SceneRenderer } from './render/SceneRenderer.js'
import { EchoVisual } from './render/EchoVisual.js'
import { RouteOverlay } from './render/RouteOverlay.js'
import { PackageMeshes } from './render/PackageMeshes.js'
import { statusLedColor, ldrSpotColor, coneColor } from './render/indicators.js'
import { KeyboardControls } from './ui/Controls.js'
import { Dashboard } from './ui/Dashboard.js'
import { createTelemetrySnapshot } from './ui/Telemetry.js'
import { createCommands } from './app/commands.js'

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

/** Keyboard teleoperation: submits to the arbiter, which ignores it unless MANUAL owns the motors. */
function attachManualControl({ sim, robot, arbiter, logger }, keyboard) {
  let lastInput = 'stop'
  let warnedIgnored = false
  sim.addStepHook(() => {
    const input = keyboard.getManualInput()
    if (arbiter.mode !== CONTROL_SOURCES.MANUAL) {
      if (keyboard.isDriving && !warnedIgnored) {
        logger.warn(CAT.SAFETY, `Manual drive ignored: ${arbiter.mode} owns the motors (press Space or L to take over)`)
      }
      warnedIgnored = keyboard.isDriving
      return
    }
    warnedIgnored = false
    const { left, right } = computeManualCommand(input, manualSettingsFromConfig(robot.config))
    arbiter.submit(CONTROL_SOURCES.MANUAL, left, right)
    const description = describeInput(input)
    if (description !== lastInput) {
      logger.debug(CAT.MOTION, `Manual drive: ${description} (L ${left}, R ${right})`)
      lastInput = description
    }
  }, { priority: HOOK_PRIORITY.MANUAL })
}

/** Validated parameter updates from the dashboard sliders. */
function createParamHandler({ robot, logger, packages }, ui) {
  const pendingLogs = new Map()
  return (key, value) => {
    try {
      // While carrying (grip, capacity) or under an E-stop (jaw angles) some parameters are locked
      const refusal = packages.paramRefusal(key)
      if (refusal) throw new Error(refusal)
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

/** Scene from the URL (?scene=network); the Phase 2 line route is the default. */
function selectedScene() {
  const id = new URLSearchParams(window.location.search).get('scene')
  return SCENES[id] ?? SCENES.line
}

function switchScene(sceneId) {
  const url = new URL(window.location.href)
  url.searchParams.set('scene', sceneId)
  window.location.assign(url.toString())
}

function createApp() {
  const scene = selectedScene()
  const world = createWorld({ route: scene.route, obstacles: scene.obstacles, mission: scene.mission, packages: scene.packages })
  const { robot, logger, line, track, field, navigation, packages } = world

  const view = new SceneRenderer(document.getElementById('viewport'))
  const model = new RobotModel(robot.config)
  const obstacles = new ObstacleMeshes(field)
  const echo = new EchoVisual()
  const routeOverlay = new RouteOverlay(navigation.graph, track)
  const packageMeshes = new PackageMeshes(packages.registry, packages.layout)
  view.scene.add(new Warehouse().root, new TrackMesh(track).root, routeOverlay.root, obstacles.root, packageMeshes.root, echo.root, model.root)
  model.sync(robot)
  view.jumpTo(model.root)

  const ui = { view, model, obstacles, echo, routeOverlay, packageMeshes, keyboard: null, dashboard: null, confirm: (message) => window.confirm(message) }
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
      app: document.getElementById('app'),
    },
    {
      onCommand: runCommand,
      onParam: createParamHandler(world, ui),
      onControllerMode: (mode) => line.setControllerMode(mode),
      onScene: switchScene,
    },
  )
  ui.dashboard.setParams(robot.config)
  ui.dashboard.setScene(scene.id)
  ui.dashboard.setDestinations(navigation.graph.stations, scene.mission.at(-2))
  ui.dashboard.setPackageDestinations(packages.destinations, packages.defaultJob()?.destination)
  logger.subscribe((entry) => ui.dashboard.appendLog(entry))
  ui.keyboard = new KeyboardControls(window, { onAction: runCommand })
  attachManualControl(world, ui.keyboard)

  logger.info(CAT.SYSTEM, `Scene "${scene.label}" loaded — L: line following · Navigation panel: routes & missions${packages.hasPackages ? ' · Packages panel: pickup & delivery' : ''} · Esc: E-stop`)
  return { ...world, ...ui, scene }
}

function startLoop(app) {
  const { robot, sim, view, model, dashboard, arbiter, line, safety, obstacles, echo, navigation, routeOverlay, packages, packageMeshes, telemetry } = app
  let last = performance.now()
  let lastUi = 0
  let fps = 60
  const shown = { led: null, left: null, right: null, cone: null }

  const updateIndicators = (now) => {
    const state = safety.state
    const led = statusLedColor({
      paused: sim.paused, mode: arbiter.mode, followerStatus: line.follower.status,
      moving: robot.isMoving, safetyState: state, time: now / 1000,
    })
    if (led !== shown.led) model.setStatusLed((shown.led = led))
    for (const side of ['left', 'right']) {
      const color = ldrSpotColor(line.latest?.[side], robot.config.linePresenceLevel)
      if (color !== shown[side]) model.setLdrSpotColor(side, (shown[side] = color))
    }
    const cone = coneColor(state)
    if (cone !== shown.cone) model.setConeColor((shown.cone = cone))
    const reading = safety.latest
    obstacles.highlight(reading?.status === 'VALID' ? reading.hitId : null, state)
    echo.update(reading, cone, model.sensorVisualsVisible)
  }

  const frame = (now) => {
    try {
      // The first rAF timestamp may precede performance.now(): never allow a negative dt
      const frameDt = Math.max(0, Math.min((now - last) / 1000, SIMULATION.maxFrameTime))
      last = now
      if (frameDt > 0) fps += (1 / frameDt - fps) * 0.05

      sim.advance(frameDt)
      model.sync(robot)
      obstacles.sync()
      packageMeshes.sync()
      updateIndicators(now)
      routeOverlay.update(navigation.controller.snapshot)
      view.updateCamera(model.root, frameDt)
      view.render()

      if (now - lastUi >= SIMULATION.telemetryIntervalMs) {
        dashboard.update(createTelemetrySnapshot({ robot, sim, mode: arbiter.mode, fps, line, safety, arbiter, navigation, packages, telemetry }))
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

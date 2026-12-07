/**
 * Operator commands (dashboard buttons and keyboard actions).
 *
 * Stop semantics:
 *   stop    (Space)        ordinary stop — zero the current command, leave AUTONOMOUS; not latched
 *   estop   (Esc / X / button)  EMERGENCY STOP — latched, overrides every source
 *   resetEstop (button only)    requires confirmation; restarts nothing
 */
import { CONTROL_SOURCES } from '../robot/ControlArbiter.js'
import { LOG_CATEGORIES as CAT } from '../utils/Logger.js'
import { ROBOT_DIMENSIONS as D } from '../utils/Constants.js'

const PLACED_DISTANCE = 0.45 // m between the sensor face and the near face of a placed box
const PLACED_BOX = Object.freeze({ type: 'box', kind: 'test', label: 'Test box', length: 0.2, width: 0.25, height: 0.25 })
const STALL_MS = 2000 // "Stall A2" button: Arduino 2 skips its loop this long
const RESET_PROMPT = 'Reset the EMERGENCY STOP?\n\nThe robot will remain stopped until you give a new drive command.'

/**
 * @param {object} world - from createWorld()
 * @param {{keyboard, model, view, dashboard, confirm: (message: string) => boolean}} ui
 */
export function createCommands(world, ui) {
  const { robot, sim, logger, arbiter, line, safety, field, startPose, navigation, packages, telemetry } = world
  const missionActive = () => Boolean(navigation.mission.isDeliveryActive)
  const gripperCommand = (action) => packages.manualGripper(action, { missionActive: missionActive() })
  const isAutonomous = () => arbiter.mode === CONTROL_SOURCES.AUTONOMOUS
  let placed = []

  const enableLine = () => {
    ui.keyboard.releaseAll()
    line.enable()
  }

  return {
    autoOn: enableLine,
    autoOff: () => {
      ui.keyboard.releaseAll() // a key held during AUTONOMOUS must not drive the moment MANUAL takes over
      line.disable('operator')
    },
    toggleAuto: () => {
      ui.keyboard.releaseAll()
      if (isAutonomous()) line.disable('operator (L)')
      else line.enable()
    },
    pause: () => {
      if (sim.paused) sim.resume()
      else sim.pause()
      logger.info(CAT.SYSTEM, sim.paused ? 'Simulation paused' : 'Simulation resumed')
    },
    reset: () => {
      ui.keyboard.releaseAll()
      line.disable('reset')
      arbiter.stop('reset') // drop any held request before teleporting the robot
      navigation.controller.position = null // re-localise at the start pose on the next navigation
      navigation.mission.reset()
      line.reset()
      safety.reset() // re-validates the ultrasonic; the E-stop latch is NOT cleared
      robot.resetPose(startPose)
      packages.resetAll() // initial package layout (a simulation reset, like the robot pose)
      ui.model.sync(robot)
      ui.view.jumpTo(ui.model.root)
      logger.info(CAT.SYSTEM, 'Robot reset to the start station')
    },
    stop: () => {
      ui.keyboard.releaseAll()
      if (isAutonomous()) line.disable('operator stop (Space)')
      arbiter.stop('operator stop')
      logger.info(CAT.MOTION, 'Stop (Space): motor command zero — not latched')
    },
    estop: () => {
      ui.keyboard.releaseAll()
      if (!safety.emergencyStop('operator')) logger.info(CAT.SAFETY, 'Emergency stop already latched')
    },
    resetEstop: () => {
      if (!safety.estop.latched) {
        logger.info(CAT.SAFETY, 'Emergency stop is not latched')
        return
      }
      if (!ui.confirm(RESET_PROMPT)) {
        logger.info(CAT.SAFETY, 'Emergency stop reset cancelled')
        return
      }
      ui.keyboard.releaseAll()
      safety.resetEmergencyStop({ confirmed: true })
    },
    // Manual gripper tests go through the package system: refused while the E-stop is latched,
    // while a mission owns the gripper, and (open) while a package is attached
    gripper: () => gripperCommand('toggle'),
    gripperOpen: () => gripperCommand('open'),
    gripperClose: () => gripperCommand('close'),
    camera: () => ui.dashboard.setCameraMode(ui.view.cycleCameraMode()),
    sensors: () => ui.model.setSensorVisualsVisible(!ui.model.sensorVisualsVisible),
    placeObstacle: () => {
      const { x, y, theta } = robot.pose
      const d = D.ultrasonicForwardOffset + PLACED_DISTANCE + PLACED_BOX.length / 2
      const id = field.add({ ...PLACED_BOX, x: x + d * Math.cos(theta), y: y + d * Math.sin(theta), theta })
      placed = [...placed, id]
      logger.info(CAT.SAFETY, `Test obstacle placed ${Math.round(PLACED_DISTANCE * 100)} cm ahead of the sensor (${id})`)
    },
    clearObstacles: () => {
      placed.forEach((id) => field.remove(id))
      logger.info(CAT.SAFETY, `Removed ${placed.length} placed obstacle(s)`)
      placed = []
    },
    toggleCart: () => {
      const cart = field.get('cart')
      if (!cart) return
      field.setVisible('cart', !cart.visible)
      logger.info(CAT.SAFETY, `Service cart ${cart.visible ? 'removed' : 'returned'}`)
    },
    toggleFault: () => safety.setSensorFault(!safety.ultrasonic.fault),
    // Phase 7: the simulated Arduino 2 and its link (reproducible faults, in simulation time)
    lcdButton: () => telemetry?.pressButton(),
    toggleLink: () => {
      if (!telemetry) return
      telemetry.setConnected(!telemetry.connected)
      logger.warn(CAT.SYSTEM, telemetry.connected ? 'Arduino link restored (A3 → D2)' : 'Arduino link cut (A3 → D2): Arduino 2 shows NO LINK after 1.5 s')
    },
    toggleLinkNoise: () => {
      if (!telemetry) return
      const on = !telemetry.noise
      telemetry.setNoise(on)
      logger.info(CAT.SYSTEM, on ? 'Arduino link noise on (≈ 3 % of the bytes get one bit flipped)' : 'Arduino link noise off')
    },
    stallArduino2: () => {
      if (!telemetry) return
      telemetry.stallArduino2(STALL_MS)
      logger.info(CAT.SYSTEM, `Arduino 2 stalled for ${STALL_MS / 1000} s: its 63-byte receive buffer will overflow`)
    },
    navigate: () => {
      ui.keyboard.releaseAll()
      navigation.navigateTo(ui.dashboard.selectedDestination)
    },
    startMission: () => {
      ui.keyboard.releaseAll()
      navigation.startMission()
    },
    restartNav: () => {
      ui.keyboard.releaseAll()
      if (!navigation.restart()) logger.info(CAT.MISSION, 'Nothing to restart: choose a destination or start a mission')
    },
    stopNav: () => navigation.stop('operator'),
    startDelivery: () => {
      ui.keyboard.releaseAll()
      navigation.startDelivery({ packageId: ui.dashboard.selectedPackage, destination: ui.dashboard.selectedPackageDestination })
    },
    createPackage: () => packages.createPackage({ destination: ui.dashboard.selectedPackageDestination }),
    resetMission: () => navigation.resetMission(),
    clearBlocked: () => navigation.controller.clearUnavailable(),
    clearLog: () => {
      logger.clear()
      ui.dashboard.clearLog()
    },
  }
}

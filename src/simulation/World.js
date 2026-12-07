/**
 * Builds the complete headless simulation: track, obstacles, robot, physics loop, safety
 * layers, line following and the Arduino source interface. Used by the browser app
 * (main.js) and by the integration tests, so both exercise the same pipeline.
 *
 * Per fixed step, hooks run in this explicit order:
 *   WORLD (0)     moving obstacles advance (yielding to the robot)
 *   SAFETY (10)   ultrasonic sample → obstacle controller; E-stop; arbiter.enforce()
 *   AUTONOMY (20) LDR sample → marker → navigation / pickup / delivery → arbiter.submit(AUTONOMOUS)
 *   PACKAGES (25) gripper ↔ package contact: release, squeeze, servo contact stop
 *   MANUAL (30)   keyboard → arbiter.submit(MANUAL)            (registered by main.js)
 *   TELEMETRY (40) simulated Arduino 1 telemetry → 9600-baud wire → Arduino 2 LCD (Phase 7)
 *   then Robot.update (motors, gripper servo → kinematics → collision constraint)
 */
import { buildTrack } from '../environment/TrackGeometry.js'
import { ObstacleField, footprintBox, footprintContact, shapeOverlapsBox } from '../environment/ObstacleField.js'
import { DEFAULT_ROUTE, DEFAULT_OBSTACLES } from '../environment/routes.js'
import { NavigationSystem } from '../navigation/NavigationSystem.js'
import { PackageSystem } from '../packages/PackageSystem.js'
import { SensingScene } from '../packages/PackageRegistry.js'
import { DeliveryMissionManager } from '../packages/DeliveryMission.js'
import { EMPTY_PACKAGE_LAYOUT } from '../packages/layouts.js'
import { Robot } from '../robot/Robot.js'
import { ControlArbiter } from '../robot/ControlArbiter.js'
import { ArduinoControlSource } from '../hardware/ArduinoControlSource.js'
import { SafetySystem } from '../safety/SafetySystem.js'
import { TelemetryLinkSystem } from '../telemetry/TelemetryLinkSystem.js'
import { Simulation } from './Simulation.js'
import { LineFollowingSystem } from './LineFollowingSystem.js'
import { Logger, LOG_CATEGORIES as CAT } from '../utils/Logger.js'
import { DEFAULT_CONFIG, ROBOT_DIMENSIONS as D } from '../utils/Constants.js'

export const HOOK_PRIORITY = Object.freeze({ WORLD: 0, SAFETY: 10, AUTONOMY: 20, PACKAGES: 25, MANUAL: 30, TELEMETRY: 40 })

/** Moving obstacles keep this much clearance from the robot before they wait. */
const YIELD_MARGIN = 0.03

/** The robot's collision rectangle for the current configuration. */
export function robotFootprint(config, margin = 0) {
  return {
    front: D.footprintFront + margin,
    rear: D.footprintRear + margin,
    halfWidth: config.wheelBase / 2 + D.wheelWidth / 2 + margin,
  }
}

/** The deeper of two contacts ({id, depth} | null). */
function deeper(a, b) {
  if (!a) return b
  if (!b) return a
  return b.depth > a.depth ? b : a
}

/**
 * @param {{route?: object, obstacles?: object[], config?: object, startPose?: object, seed?: number,
 *          mission?: string[], packages?: object}} [options]
 *   packages: a package layout (packages/layouts.js); none by default
 */
export function createWorld({
  route = DEFAULT_ROUTE, obstacles = DEFAULT_OBSTACLES, config = DEFAULT_CONFIG, startPose, seed, mission = [],
  packages: packageLayout = EMPTY_PACKAGE_LAYOUT,
} = {}) {
  const track = buildTrack(route)
  const startStation = track.stations.find((st) => st.type === 'start')
  if (!startPose && !startStation) throw new Error(`Route "${route.id}" has no start station`)
  const start = startPose ?? { ...startStation.pose }
  const robot = new Robot(config, start)
  const sim = new Simulation({ robot })
  const logger = new Logger({ clock: () => sim.simTime })
  const arbiter = new ControlArbiter(robot.motors, { logger, clock: () => sim.simTime })
  const field = new ObstacleField(obstacles)

  const packages = new PackageSystem({ robot, track, logger, layout: packageLayout })
  // Obstacles collide with the robot's footprint; resting packages with its body and jaws
  robot.setCollisionCheck((pose) => deeper(footprintContact(field, pose, robotFootprint(robot.config)), packages.contact(pose)))
  sim.addStepHook((dt) => {
    const keepOut = footprintBox(robot.pose, robotFootprint(robot.config, YIELD_MARGIN))
    const distance = (shape) => Math.hypot(shape.x - keepOut.x, shape.y - keepOut.y)
    // Wait rather than enter (or go deeper into) the robot's keep-out zone; moving away is
    // always allowed, so a robot that stopped close to the cart cannot deadlock it.
    field.update(dt, (candidate, current) => shapeOverlapsBox(candidate, keepOut)
      && (!shapeOverlapsBox(current, keepOut) || distance(candidate) < distance(current)))
  }, { priority: HOOK_PRIORITY.WORLD })

  // The HC-SR04 echoes from obstacles and packages alike
  const safety = new SafetySystem({ robot, field: new SensingScene(field, packages.registry), arbiter, logger, seed })
  sim.addStepHook(safety.step, { priority: HOOK_PRIORITY.SAFETY })
  packages.bindEmergencyStop(safety.estop)

  const line = new LineFollowingSystem({ robot, track, arbiter, logger, safety, seed })
  sim.addStepHook(line.step, { priority: HOOK_PRIORITY.AUTONOMY })

  const navigation = new NavigationSystem({
    track, robot, arbiter, line, logger, defaultMission: mission,
    createMission: (deps) => new DeliveryMissionManager({ ...deps, handling: packages }),
    defaultJob: () => packages.defaultJob(),
    guard: () => packages.navigationGuard(),
  })
  sim.addStepHook(packages.step, { priority: HOOK_PRIORITY.PACKAGES })
  const arduino = new ArduinoControlSource(arbiter)
  arbiter.onModeChange(({ from, to, reason }) => logger.info(CAT.STATE, `Control source ${from} → ${to} (${reason})`))

  // Phase 7: what the two Arduinos would send and show for this robot (runs after every controller)
  const telemetry = new TelemetryLinkSystem({ sources: { safety, line, navigation }, seed: seed ?? 1 })
  sim.addStepHook(telemetry.step, { priority: HOOK_PRIORITY.TELEMETRY })

  return { track, startPose: start, robot, sim, logger, arbiter, field, safety, line, navigation, packages, arduino, telemetry }
}

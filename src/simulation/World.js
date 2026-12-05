/**
 * Builds the complete headless simulation: track, obstacles, robot, physics loop, safety
 * layers, line following and the Arduino source interface. Used by the browser app
 * (main.js) and by the integration tests, so both exercise the same pipeline.
 *
 * Per fixed step, hooks run in this explicit order:
 *   WORLD (0)     moving obstacles advance (yielding to the robot)
 *   SAFETY (10)   ultrasonic sample → obstacle controller; E-stop; arbiter.enforce()
 *   AUTONOMY (20) LDR sample → marker → line follower → arbiter.submit(AUTONOMOUS)
 *   MANUAL (30)   keyboard → arbiter.submit(MANUAL)            (registered by main.js)
 *   then Robot.update (motors → kinematics → collision constraint)
 */
import { buildTrack } from '../environment/TrackGeometry.js'
import { ObstacleField, footprintBox, footprintContact, shapeOverlapsBox } from '../environment/ObstacleField.js'
import { DEFAULT_ROUTE, DEFAULT_OBSTACLES } from '../environment/routes.js'
import { NavigationSystem } from '../navigation/NavigationSystem.js'
import { Robot } from '../robot/Robot.js'
import { ControlArbiter } from '../robot/ControlArbiter.js'
import { ArduinoControlSource } from '../hardware/ArduinoControlSource.js'
import { SafetySystem } from '../safety/SafetySystem.js'
import { Simulation } from './Simulation.js'
import { LineFollowingSystem } from './LineFollowingSystem.js'
import { Logger, LOG_CATEGORIES as CAT } from '../utils/Logger.js'
import { DEFAULT_CONFIG, ROBOT_DIMENSIONS as D } from '../utils/Constants.js'

export const HOOK_PRIORITY = Object.freeze({ WORLD: 0, SAFETY: 10, AUTONOMY: 20, MANUAL: 30 })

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

/**
 * @param {{route?: object, obstacles?: object[], config?: object, startPose?: object, seed?: number,
 *          mission?: string[]}} [options]
 */
export function createWorld({
  route = DEFAULT_ROUTE, obstacles = DEFAULT_OBSTACLES, config = DEFAULT_CONFIG, startPose, seed, mission = [],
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

  robot.setCollisionCheck((pose) => footprintContact(field, pose, robotFootprint(robot.config)))
  sim.addStepHook((dt) => {
    const keepOut = footprintBox(robot.pose, robotFootprint(robot.config, YIELD_MARGIN))
    const distance = (shape) => Math.hypot(shape.x - keepOut.x, shape.y - keepOut.y)
    // Wait rather than enter (or go deeper into) the robot's keep-out zone; moving away is
    // always allowed, so a robot that stopped close to the cart cannot deadlock it.
    field.update(dt, (candidate, current) => shapeOverlapsBox(candidate, keepOut)
      && (!shapeOverlapsBox(current, keepOut) || distance(candidate) < distance(current)))
  }, { priority: HOOK_PRIORITY.WORLD })

  const safety = new SafetySystem({ robot, field, arbiter, logger, seed })
  sim.addStepHook(safety.step, { priority: HOOK_PRIORITY.SAFETY })

  const line = new LineFollowingSystem({ robot, track, arbiter, logger, safety, seed })
  sim.addStepHook(line.step, { priority: HOOK_PRIORITY.AUTONOMY })

  const navigation = new NavigationSystem({ track, robot, arbiter, line, logger, defaultMission: mission })
  const arduino = new ArduinoControlSource(arbiter)
  arbiter.onModeChange(({ from, to, reason }) => logger.info(CAT.STATE, `Control source ${from} → ${to} (${reason})`))

  return { track, startPose: start, robot, sim, logger, arbiter, field, safety, line, navigation, arduino }
}

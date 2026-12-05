/**
 * Phase 4 integration: graph navigation on the warehouse network with the real track,
 * LDR + ultrasonic sensing, line follower, maneuvers, Phase 3 safety layers, motors and
 * physics. No sensor readings are mocked.
 */
import { describe, it, expect } from 'vitest'
import { createWorld } from '../../src/simulation/World.js'
import { SCENES, WAREHOUSE_NETWORK } from '../../src/environment/routes.js'
import { NAV_STATUS as NS } from '../../src/navigation/NavigationController.js'
import { MISSION_STATUS as MS } from '../../src/navigation/MissionManager.js'
import { TURN } from '../../src/navigation/NavigationGraph.js'
import { FOLLOWER_STATUS as F } from '../../src/robot/LineFollower.js'
import { CONTROL_SOURCES as SRC } from '../../src/robot/ControlArbiter.js'
import { DEFAULT_CONFIG, mergeConfig } from '../../src/utils/Constants.js'

const scene = SCENES.network
const DONE = [NS.ARRIVED, NS.FAILED, NS.UNREACHABLE]

function world({ route = scene.route, obstacles = scene.obstacles, configPatch = {} } = {}) {
  const w = createWorld({ route, obstacles, mission: scene.mission, config: mergeConfig(DEFAULT_CONFIG, configPatch) })
  run(w, 0.3) // ultrasonic confirms a clear path
  return w
}
function run(w, seconds, until = () => false) {
  const steps = Math.round(seconds * 120)
  for (let i = 0; i < steps; i++) {
    w.sim.step()
    if (until()) return true
  }
  return false
}
const nav = (w) => w.navigation.controller
const at = (w, x, y) => w.navigation.graph.nodes.find((n) => Math.hypot(n.x - x, n.y - y) < 0.02).id
const navLog = (w) => w.logger.entries.filter((e) => e.category === 'mission').map((e) => e.message)
const distanceTo = (w, id) => {
  const n = w.navigation.graph.node(id)
  return Math.hypot(w.robot.pose.x - n.x, w.robot.pose.y - n.y)
}
function navigate(w, target, seconds = 120) {
  expect(w.navigation.navigateTo(target)).toBe(true)
  run(w, seconds, () => DONE.includes(nav(w).status))
  return nav(w).status
}

describe('navigation along the planned route', () => {
  it('drives START → DELIVERY through junction decisions confirmed by the LDRs', () => {
    const w = world()
    expect(navigate(w, 'DELIVERY')).toBe(NS.ARRIVED)
    expect(nav(w).snapshot.route).toEqual(['START', at(w, -1.5, -1), at(w, 0.3, -1), at(w, 0.3, 0), at(w, 0.3, 1), 'DELIVERY'])
    const log = navLog(w)
    expect(log).toContain(`Navigation: ${at(w, -1.5, -1)} (sensor) → STRAIGHT`) // T-junction, side branch
    expect(log).toContain(`Navigation: ${at(w, 0.3, -1)} (sensor) → LEFT`)
    expect(log).toContain(`Navigation: ${at(w, 0.3, 0)} (sensor) → STRAIGHT`) // four-way crossing
    expect(log).toContain(`Navigation: ${at(w, 0.3, 1)} (sensor) → RIGHT`) // T approached from the stem
    expect(distanceTo(w, 'DELIVERY')).toBeLessThan(0.2)
    expect(w.line.follower.events).not.toContain('LINE_LOST')
    expect(w.robot.contact).toBeNull()
  })

  it('completes the mission START → PICKUP → DELIVERY → END', () => {
    const w = world()
    expect(w.navigation.startMission()).toBe(true)
    const visited = []
    run(w, 240, () => {
      const t = nav(w).status === NS.ARRIVED ? nav(w).position?.nodeId : null
      if (t && visited.at(-1) !== t) visited.push(t)
      return [MS.COMPLETE, MS.FAILED, MS.ABORTED].includes(w.navigation.mission.status)
    })
    expect(w.navigation.mission.status).toBe(MS.COMPLETE)
    expect(visited).toEqual(['PICKUP', 'DELIVERY', 'END'])
    expect(distanceTo(w, 'END')).toBeLessThan(0.08)
  })

  it('enters a T-junction from its stem and turns left onto the bar', () => {
    const w = world()
    const xbd = at(w, 0.3, 0)
    const cd = at(w, 0.3, 1)
    const upperD = w.navigation.graph.edgesFrom(xbd).find((e) => e.to === cd)
    nav(w).unavailable = new Set([upperD.id, upperD.reverseId]) // force the route through F
    expect(navigate(w, 'PICKUP')).toBe(NS.ARRIVED)
    expect(navigate(w, 'END')).toBe(NS.ARRIVED)
    const route = nav(w).snapshot.route
    expect(route).toContain(at(w, 1.6, 0)) // B ends on F: stem into the T
    expect(navLog(w)).toContain(`Navigation: ${at(w, 1.6, 0)} (sensor) → LEFT`)
  })

  it('recognises a dead end and leaves it with a U-turn', () => {
    const w = world()
    const deadEnd = at(w, 2.3, -1)
    expect(navigate(w, deadEnd)).toBe(NS.ARRIVED)
    expect(nav(w).snapshot.recovery.active).toBe(false)
    expect(navLog(w).some((m) => m.includes(`arrived at ${deadEnd}`))).toBe(true)
    expect(w.robot.pose.x).toBeGreaterThan(2.0)
    expect(w.robot.pose.x).toBeLessThan(2.35) // stopped near the end of the tape
    expect(navigate(w, 'END')).toBe(NS.ARRIVED)
    expect(nav(w).plan.steps[0].decision).toBe(TURN.U_TURN)
    expect(distanceTo(w, 'END')).toBeLessThan(0.08)
  })
})

describe('recovery and re-planning', () => {
  it('turns back at a broken line, marks the segment unavailable and re-routes', () => {
    // D's tape is missing for 40 cm between A and the crossing: the map still has the edge
    const broken = {
      ...WAREHOUSE_NETWORK,
      paths: WAREHOUSE_NETWORK.paths.map((p) => (p.id !== 'D' ? p : {
        ...p, commands: [{ type: 'straight', length: 0.35 }, { type: 'gap', length: 0.4 }, { type: 'straight', length: 1.25 }],
      })),
    }
    const w = world({ route: broken })
    expect(navigate(w, 'DELIVERY', 180)).toBe(NS.ARRIVED)
    const s = nav(w).snapshot
    expect(s.unavailable.length).toBe(2)
    expect(s.recalculations).toBeGreaterThanOrEqual(2)
    expect(navLog(w).some((m) => /Line ended unexpectedly/.test(m))).toBe(true)
    // Cheapest alternative from the turn-back point is east via F (4.55 vs 7.04 through B)
    expect(s.route).toContain(at(w, 1.6, 1))
    expect(s.route).not.toContain(at(w, 0.3, 0))
    expect(s.recovery.active).toBe(false)
  })

  it('stops short of an obstacle on its route, waits, then re-routes around it', () => {
    const box = { id: 'blocker', type: 'box', x: 0.3, y: -0.45, length: 0.25, width: 0.2, height: 0.3, kind: 'test' }
    const w = world({ obstacles: [...scene.obstacles, box], configPatch: { navBlockTimeoutMs: 3000 } })
    w.navigation.navigateTo('DELIVERY')
    run(w, 60, () => nav(w).status === NS.BLOCKED)
    expect(nav(w).status).toBe(NS.BLOCKED)
    expect(w.safety.state).toBe('CLEAR') // navigation stopped before the safety layer had to
    expect(w.safety.latest.distanceCm).toBeGreaterThan(20)
    run(w, 120, () => DONE.includes(nav(w).status))
    expect(nav(w).status).toBe(NS.ARRIVED)
    expect(nav(w).snapshot.route).toContain(at(w, 1.6, 1)) // re-routed east via F
    expect(nav(w).snapshot.route).not.toContain(at(w, 0.3, 0))
    expect(navLog(w).some((m) => /unavailable \(blocked/.test(m))).toBe(true)
    expect(w.robot.contact).toBeNull()
  })

  it('backs up onto the junction before turning when blocked a little way past it', () => {
    const box = { id: 'blocker', type: 'box', x: 0.3, y: -0.3, length: 0.25, width: 0.2, height: 0.3, kind: 'test' }
    const w = world({ obstacles: [...scene.obstacles, box], configPatch: { navBlockTimeoutMs: 2000 } })
    w.navigation.navigateTo('DELIVERY')
    run(w, 60, () => nav(w).status === NS.BLOCKED)
    expect(nav(w).travelled).toBeGreaterThan(0.08) // it had moved onto D before stopping
    run(w, 120, () => DONE.includes(nav(w).status))
    expect(nav(w).status).toBe(NS.ARRIVED)
    expect(w.robot.contact).toBeNull()
  })

  it('resumes the original route if the obstacle leaves before the timeout', () => {
    const box = { id: 'blocker', type: 'box', x: 0.3, y: -0.45, length: 0.25, width: 0.2, height: 0.3, kind: 'test' }
    const w = world({ obstacles: [...scene.obstacles, box] })
    w.navigation.navigateTo('DELIVERY')
    run(w, 60, () => nav(w).status === NS.BLOCKED)
    w.field.remove('blocker')
    expect(navigate(w, 'DELIVERY') && nav(w).status).toBe(NS.ARRIVED)
  })

  it('reports an unreachable target and keeps the robot stopped', () => {
    const w = world()
    const graph = w.navigation.graph
    const out = graph.edgesFrom('START')
    nav(w).unavailable = new Set(out.flatMap((e) => [e.id, e.reverseId]))
    w.navigation.line.enable()
    expect(nav(w).navigateTo('DELIVERY')).toBe(false)
    expect(nav(w).status).toBe(NS.UNREACHABLE)
    run(w, 2)
    expect(w.robot.isMoving).toBe(false)
  })
})

describe('navigation under the Phase 3 safety layers', () => {
  it('pauses for an obstacle that comes closer than the stop distance and continues afterwards', () => {
    const w = world()
    w.navigation.navigateTo('DELIVERY')
    run(w, 3)
    const { x, y, theta } = w.robot.pose
    const ahead = 0.145 + 0.1 + 0.1 // near face 10 cm in front of the sensor
    w.field.add({ id: 'intruder', type: 'box', x: x + ahead * Math.cos(theta), y: y + ahead * Math.sin(theta), length: 0.2, width: 0.2, height: 0.3 })
    run(w, 2)
    expect(w.safety.state).toBe('OBSTACLE_STOP')
    expect(w.robot.isMoving).toBe(false)
    expect(w.line.follower.status).toBe(F.OBSTACLE_WAIT)
    w.field.remove('intruder')
    run(w, 1)
    expect(w.robot.isMoving).toBe(true)
    expect(navigate(w, 'DELIVERY')).toBe(NS.ARRIVED)
  })

  it('Emergency Stop halts navigation and the mission; nothing restarts after reset', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 6)
    w.safety.emergencyStop('test')
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    expect(nav(w).status).toBe(NS.IDLE)
    expect(w.navigation.mission.status).toBe(MS.ABORTED)
    expect(w.navigation.navigateTo('DELIVERY')).toBe(false) // refused while latched
    run(w, 1) // let the robot brake to a standstill
    w.safety.resetEmergencyStop({ confirmed: true })
    const pose = { ...w.robot.pose }
    run(w, 2)
    expect(w.robot.pose).toEqual(pose)
    expect(w.navigation.restart()).toBe(true) // explicit operator command: re-localise and go
    run(w, 1)
    expect(w.robot.isMoving).toBe(true)
  })

  it('every navigation motor command passed through the arbiter (manual input stays ignored)', () => {
    const w = world()
    w.navigation.navigateTo('DELIVERY')
    let rejected = 0
    w.sim.addStepHook(() => { if (!w.arbiter.submit(SRC.MANUAL, -255, 255)) rejected += 1 }, { priority: 30 })
    run(w, 10)
    expect(rejected).toBe(1200)
    expect(nav(w).status).not.toBe(NS.FAILED)
  })
})

describe('review regressions (Phase 4)', () => {
  it('H1: on the line route a slow cart is waited for, not marked unavailable (no alternative exists)', () => {
    const line = SCENES.line
    const w = createWorld({ route: line.route, obstacles: line.obstacles, mission: line.mission })
    run(w, 0.3)
    expect(w.navigation.startMission()).toBe(true)
    run(w, 240, () => [MS.COMPLETE, MS.FAILED, MS.ABORTED].includes(w.navigation.mission.status))
    expect(w.navigation.mission.status).toBe(MS.COMPLETE)
    expect(nav(w).unavailable.size).toBe(0)
    expect(navLog(w).some((m) => /blocked by cart/.test(m))).toBe(true) // it did meet the cart
  })

  it('H1: operator-started navigation forgets segments blocked on an earlier run', () => {
    const w = world()
    const e = w.navigation.graph.edges[0]
    nav(w).unavailable = new Set([e.id, e.reverseId])
    w.navigation.navigateTo('DELIVERY')
    expect(nav(w).unavailable.size).toBe(0)
  })

  it('H2/H3: an off-route obstacle past a turn junction: arc turn instead of driving into the safety stop', () => {
    const box = { id: 'beyond', type: 'box', x: 0.62, y: -1, length: 0.1, width: 0.2, height: 0.3, kind: 'test' }
    const w = world({ obstacles: [...scene.obstacles, box] })
    w.navigation.navigateTo('DELIVERY')
    let safetyStops = 0
    run(w, 60, () => {
      if (w.safety.state === 'OBSTACLE_STOP') safetyStops += 1
      return DONE.includes(nav(w).status)
    })
    expect(nav(w).status).toBe(NS.ARRIVED) // turned left at the junction without approaching the box
    expect(safetyStops).toBe(0)
    expect(nav(w).unavailable.size).toBe(0)
  })

  for (const x of [0.47, 0.55]) {
    it(`H2: a junction obstructed too closely (box at x = ${x}) is waited for, then fails clearly — never stalls`, () => {
      const box = { id: 'beyond', type: 'box', x, y: -1, length: 0.1, width: 0.2, height: 0.3, kind: 'test' }
      const w = world({ obstacles: [...scene.obstacles, box], configPatch: { navRecoveryTimeoutMs: 4000 } })
      w.navigation.navigateTo('DELIVERY')
      let safetyStops = 0
      run(w, 90, () => {
        if (w.safety.state === 'OBSTACLE_STOP') safetyStops += 1
        return DONE.includes(nav(w).status)
      })
      expect(nav(w).status).toBe(NS.FAILED)
      expect(nav(w).reason).toMatch(/junction/)
      expect(safetyStops).toBe(0) // navigation stopped before the safety layer had to
      expect(nav(w).unavailable.size).toBe(0)
      expect(w.robot.contact).toBeNull()
    })
  }

  it('H2: the obstructed junction is resumed when the obstacle is removed in time', () => {
    const box = { id: 'beyond', type: 'box', x: 0.55, y: -1, length: 0.1, width: 0.2, height: 0.3, kind: 'test' }
    const w = world({ obstacles: [...scene.obstacles, box] })
    w.navigation.navigateTo('DELIVERY')
    run(w, 60, () => nav(w).status === NS.BLOCKED)
    w.field.remove('beyond')
    run(w, 90, () => DONE.includes(nav(w).status))
    expect(nav(w).status).toBe(NS.ARRIVED)
  })

  it('H4: a sensor fault pauses navigation without marking segments, and it continues once cleared', () => {
    const w = world()
    w.navigation.navigateTo('DELIVERY')
    run(w, 4)
    w.safety.setSensorFault(true)
    run(w, 12)
    expect(w.robot.isMoving).toBe(false)
    expect(nav(w).unavailable.size).toBe(0)
    w.safety.setSensorFault(false)
    run(w, 90, () => DONE.includes(nav(w).status))
    expect(nav(w).status).toBe(NS.ARRIVED)
  })

  it('M1: a failed recovery is reported once', () => {
    const w = world({ configPatch: { navRecoveryTimeoutMs: 2000 } })
    w.navigation.navigateTo('DELIVERY')
    nav(w).recovery.start('test')
    run(w, 6)
    expect(nav(w).status).toBe(NS.FAILED)
    expect(w.logger.entries.filter((e) => /Navigation failed/.test(e.message))).toHaveLength(1)
  })

  it('M5: an unknown destination is refused before the motors are handed to AUTONOMOUS', () => {
    const w = world()
    expect(w.navigation.navigateTo('NOWHERE')).toBe(false)
    expect(w.navigation.navigateTo('')).toBe(false)
    expect(w.arbiter.mode).toBe(SRC.MANUAL)
    run(w, 1)
    expect(w.robot.isMoving).toBe(false)
  })

  it('L4: restart continues a mission from its current leg', () => {
    const w = world()
    w.navigation.startMission()
    run(w, 240, () => w.navigation.mission.legIndex === 2)
    w.navigation.stop('test')
    expect(w.navigation.restart()).toBe(true)
    expect(w.navigation.mission.stations).toEqual(['PICKUP', 'DELIVERY', 'END'])
    expect(w.navigation.mission.target).toBe('DELIVERY')
  })
})

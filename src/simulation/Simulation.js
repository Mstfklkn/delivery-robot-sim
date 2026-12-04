/**
 * Fixed-timestep simulation loop.
 *
 * The browser calls advance(frameSeconds) once per animation frame with the real elapsed
 * time. Time is accumulated and consumed in constant fixedDt steps, so physics, sensors
 * and controllers behave identically at 30, 60 or 144 fps. Nothing in the loop blocks:
 * timed behaviour (servo waits, dwell timers) is expressed in simulation time.
 *
 * Per step order:  step hooks (sensors -> controller -> state machine)  ->  robot.update(dt)
 */
import { SIMULATION } from '../utils/Constants.js'

export class Simulation {
  /**
   * @param {{robot: import('../robot/Robot.js').Robot, fixedDt?: number, maxFrameTime?: number}} options
   */
  constructor({ robot, fixedDt = SIMULATION.fixedDt, maxFrameTime = SIMULATION.maxFrameTime }) {
    if (!robot) throw new Error('Simulation requires a robot')
    if (!(fixedDt > 0)) throw new Error(`fixedDt must be > 0 (got ${fixedDt})`)
    this.robot = robot
    this.fixedDt = fixedDt
    this.maxFrameTime = maxFrameTime
    this.accumulator = 0
    this.simTime = 0
    this.stepCount = 0
    this.paused = false
    this.stepHooks = [] // hooks in execution order (derived from hookEntries)
    this.hookEntries = []
    this.hookSeq = 0
  }

  /**
   * Registers a function called at the start of every fixed step. Hooks run in ascending
   * `priority` (default 100); hooks with equal priority run in registration order.
   * @param {(dt:number, simTime:number) => void} hook
   * @param {{priority?: number}} [options]
   * @returns {() => void} unsubscribe function
   */
  addStepHook(hook, { priority = 100 } = {}) {
    this.hookSeq += 1
    const entry = Object.freeze({ hook, priority, seq: this.hookSeq })
    this.hookEntries = [...this.hookEntries, entry].sort((a, b) => a.priority - b.priority || a.seq - b.seq)
    this.stepHooks = this.hookEntries.map((e) => e.hook)
    return () => {
      this.hookEntries = this.hookEntries.filter((e) => e !== entry)
      this.stepHooks = this.hookEntries.map((e) => e.hook)
    }
  }

  pause() {
    this.paused = true
  }

  resume() {
    this.paused = false
    this.accumulator = 0 // don't replay time that passed while paused
  }

  /** Runs exactly one fixed step (also used for single-stepping while paused). */
  step() {
    const dt = this.fixedDt
    for (const hook of this.stepHooks) hook(dt, this.simTime)
    this.robot.update(dt)
    this.stepCount += 1
    // Derive time from the step count to avoid floating-point drift
    this.simTime = this.stepCount * dt
  }

  /**
   * Consumes real elapsed time in fixed steps.
   * @param {number} frameSeconds - wall-clock time since the previous frame
   * @returns {number} number of physics steps executed
   */
  advance(frameSeconds) {
    if (this.paused || !Number.isFinite(frameSeconds) || frameSeconds <= 0) return 0
    this.accumulator += Math.min(frameSeconds, this.maxFrameTime)
    let steps = 0
    // Small epsilon so that e.g. 2 x (1/60) reliably yields 4 steps of 1/120
    while (this.accumulator >= this.fixedDt - 1e-9) {
      this.step()
      this.accumulator -= this.fixedDt
      steps += 1
    }
    return steps
  }

  /** Fraction of a step left in the accumulator (0..1), usable for render interpolation. */
  get alpha() {
    return Math.max(0, this.accumulator / this.fixedDt)
  }
}

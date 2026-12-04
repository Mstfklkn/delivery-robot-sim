/**
 * Simulation event log.
 *
 * Entries are timestamped with *simulation* time (via an injected clock) so the log stays
 * meaningful when the simulation is paused or runs faster/slower than real time.
 * Subscribers (e.g. the dashboard event log) are notified synchronously.
 */

export const LOG_LEVELS = Object.freeze(['debug', 'info', 'warn', 'error'])

export const LOG_CATEGORIES = Object.freeze({
  SYSTEM: 'system',
  STATE: 'state',
  MOTION: 'motion',
  SENSOR: 'sensor',
  SAFETY: 'safety',
  GRIPPER: 'gripper',
  MISSION: 'mission',
  HARDWARE: 'hardware',
})

const DEFAULT_CAPACITY = 500

export class Logger {
  /**
   * @param {{capacity?: number, clock?: () => number}} [options]
   */
  constructor({ capacity = DEFAULT_CAPACITY, clock = () => 0 } = {}) {
    this.capacity = capacity
    this.clock = clock
    this.entries = []
    this.listeners = []
    this.nextId = 1
  }

  setClock(clock) {
    this.clock = clock
  }

  /**
   * @param {'debug'|'info'|'warn'|'error'} level
   * @param {string} category - one of LOG_CATEGORIES
   * @param {string} message
   * @param {object} [data] - optional structured payload
   */
  log(level, category, message, data) {
    if (!LOG_LEVELS.includes(level)) throw new Error(`Unknown log level "${level}"`)
    const entry = Object.freeze({
      id: this.nextId,
      time: this.clock(),
      level,
      category,
      message,
      data: data === undefined ? undefined : Object.freeze({ ...data }),
    })
    this.nextId += 1
    const appended = [...this.entries, entry]
    this.entries = appended.length > this.capacity ? appended.slice(appended.length - this.capacity) : appended
    this.listeners.forEach((listener) => {
      try {
        listener(entry)
      } catch (error) {
        // A broken subscriber must never break the simulation loop
        console.error('Logger subscriber failed:', error)
      }
    })
    return entry
  }

  debug(category, message, data) { return this.log('debug', category, message, data) }
  info(category, message, data) { return this.log('info', category, message, data) }
  warn(category, message, data) { return this.log('warn', category, message, data) }
  error(category, message, data) { return this.log('error', category, message, data) }

  /** @returns {() => void} unsubscribe */
  subscribe(listener) {
    this.listeners = [...this.listeners, listener]
    return () => {
      this.listeners = this.listeners.filter((l) => l !== listener)
    }
  }

  clear() {
    this.entries = []
  }
}

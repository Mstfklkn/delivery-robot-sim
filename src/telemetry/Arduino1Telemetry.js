/**
 * Port of firmware/arduino1/src/Telemetry.h: Arduino 1's telemetry queue.
 *
 * Frames go into a 128-byte ring buffer and are written a few bytes per loop pass (pump).
 * S:/E: frames have priority: periodic D:/H frames (and the S: repeat) are only queued while
 * PERIODIC_RESERVE bytes stay free. If a priority frame ever had to be dropped, E:TLM_OVERFLOW
 * is queued once room is available again.
 */
import { STATE_NAMES, EVENT_NAMES, EVENT, elapsedMs } from './protocol.js'
import { ARDUINO1_TELEMETRY } from './config.js'

const toBytes = (text) => Array.from(text, (c) => c.charCodeAt(0))
const NL = 0x0a

export class Arduino1Telemetry {
  constructor(cfg = ARDUINO1_TELEMETRY) {
    this.cfg = cfg
    this.reset(0)
  }

  reset(nowMs) {
    this.queueBytes = []
    this.droppedPriority = 0
    this.droppedPeriodicCount = 0
    this.lastDataMs = nowMs
    this.lastBeatMs = nowMs
    this.lastStateMs = nowMs
    this.lastCallMs = nowMs
  }

  sendState(state) {
    if (this.queue(`S:${STATE_NAMES[state]}`, true)) this.lastStateMs = this.lastCallMs
  }

  sendEvent(event) {
    this.queue(`E:${EVENT_NAMES[event]}`, true)
  }

  /** Periodic frames: D: every dataIntervalMs, H every heartbeatMs (Telemetry::schedule). */
  schedule(nowMs, left, right, distanceCm) {
    if (elapsedMs(nowMs, this.lastDataMs, this.cfg.dataIntervalMs)) {
      this.lastDataMs = nowMs
      this.queue(`D:${left},${right},${distanceCm}`, false)
    }
    if (elapsedMs(nowMs, this.lastBeatMs, this.cfg.heartbeatMs)) {
      this.lastBeatMs = nowMs
      this.queue('H', false)
    }
  }

  /** Periodic S:<state> repeat; call every control tick with the current state. */
  refreshState(nowMs, state) {
    this.lastCallMs = nowMs
    if (this.cfg.stateRefreshMs === 0 || !elapsedMs(nowMs, this.lastStateMs, this.cfg.stateRefreshMs)) return
    if (this.queue(`S:${STATE_NAMES[state]}`, false)) this.lastStateMs = nowMs // not queued: retried next tick
  }

  /** Writes at most maxBytes queued bytes. @returns {number[]} the bytes written, in order */
  pump(maxBytes) {
    if (this.droppedPriority > 0 && this.freeBytes >= this.cfg.overflowNoticeRoom) {
      this.droppedPriority = 0
      this.sendEvent(EVENT.TLM_OVERFLOW)
    }
    const n = Math.max(0, Math.min(maxBytes, this.queueBytes.length))
    const out = this.queueBytes.slice(0, n)
    this.queueBytes = this.queueBytes.slice(n)
    return out
  }

  get pending() {
    return this.queueBytes.length
  }

  get freeBytes() {
    return this.cfg.bufferSize - this.queueBytes.length
  }

  get droppedPeriodic() {
    return this.droppedPeriodicCount
  }

  /** Queues one frame plus '\n'; returns false (and counts the drop) if it does not fit. */
  queue(text, priority) {
    const needed = text.length + 1
    const room = this.freeBytes
    if (needed > room || (!priority && room < needed + this.cfg.periodicReserve)) {
      if (priority) this.droppedPriority = (this.droppedPriority + 1) & 0xffff
      else this.droppedPeriodicCount = (this.droppedPeriodicCount + 1) & 0xffff
      return false
    }
    this.queueBytes = [...this.queueBytes, ...toBytes(text), NL]
    return true
  }
}

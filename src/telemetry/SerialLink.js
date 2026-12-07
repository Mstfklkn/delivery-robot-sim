/**
 * The one-way SoftwareSerial wire Arduino 1 A3 (TX) → Arduino 2 D2 (RX), in simulation time.
 *
 * Bytes occupy BYTE_MS each on the wire (9600 baud, 8N1 ≈ 1.04 ms). A byte written at time t
 * starts when the line is free (never before t) and arrives BYTE_MS later; the line's busy time
 * carries over between calls, so a saturated link runs at exactly 960 bytes/s. On arrival they enter
 * Arduino 2's receive ring buffer (63 bytes); a byte that arrives while the buffer is full is
 * lost and sets the overflow flag, exactly like SoftwareSerial's _buffer_overflow.
 *
 * Reproducible faults:
 *   connected = false   the wire is cut: transmitted bytes are lost (Arduino 1 does not know)
 *   noise = true        a seeded generator flips one bit in about `noiseRate` of the bytes
 */
import { LINK_WIRE, BYTE_MS } from './config.js'

const EPSILON_MS = 1e-9

/** Deterministic xorshift32 generator (same algorithm as the firmware replay tool). */
export function createRng(seed) {
  let x = (seed >>> 0) || 0x9e3779b9
  return () => {
    x = (x ^ (x << 13)) >>> 0
    x = (x ^ (x >>> 17)) >>> 0
    x = (x ^ (x << 5)) >>> 0
    return x
  }
}

export class SerialLink {
  /**
   * @param {{rxCapacity?: number, byteMs?: number, seed?: number, noiseRate?: number}} [options]
   */
  constructor({ rxCapacity = LINK_WIRE.rxCapacity, byteMs = BYTE_MS, seed = 1, noiseRate = 0.03 } = {}) {
    this.rxCapacity = rxCapacity
    this.byteMs = byteMs
    this.noiseRate = noiseRate
    this.random = createRng(seed)
    this.connected = true
    this.noise = false
    this.reset(0)
  }

  reset(nowMs) {
    this.inFlight = [] // {b, at}: bytes on the wire, arrival time in ms
    this.rx = [] // Arduino 2's receive buffer
    this.overflowFlag = false
    this.txFreeAt = nowMs // the TX line is busy until then
    this.stats = Object.freeze({ sent: 0, lost: 0, corrupted: 0, dropped: 0 })
  }

  /**
   * Bytes Arduino 1 can write at `nowMs`: those that start on the wire before `nowMs + horizonMs`
   * (when Arduino 1 next gets to write). The last one may end after it, so the line never idles
   * between writes while bytes are queued.
   */
  slots(nowMs, horizonMs = 0) {
    const start = Math.max(this.txFreeAt, nowMs)
    return Math.max(0, Math.ceil((nowMs + horizonMs - start) / this.byteMs - EPSILON_MS))
  }

  /** Arduino 1 writes `bytes` at `nowMs`: they cross the wire back to back. */
  transmit(bytes, nowMs) {
    let t = Math.max(this.txFreeAt, nowMs)
    let { sent, lost, corrupted } = this.stats
    const arriving = []
    for (const b of bytes) {
      t += this.byteMs
      sent += 1
      if (!this.connected) {
        lost += 1
        continue
      }
      const flip = this.noise && this.random() / 0x100000000 < this.noiseRate
      if (flip) corrupted += 1
      arriving.push({ b: flip ? b ^ (1 << (this.random() % 8)) : b, at: t })
    }
    this.inFlight = [...this.inFlight, ...arriving]
    this.txFreeAt = t
    this.stats = Object.freeze({ ...this.stats, sent, lost, corrupted })
  }

  /** Moves the bytes that have arrived by `nowMs` into the receive buffer. */
  deliver(nowMs) {
    const arrived = this.inFlight.filter((f) => f.at <= nowMs + EPSILON_MS)
    if (arrived.length === 0) return
    this.inFlight = this.inFlight.slice(arrived.length)
    const room = Math.max(0, this.rxCapacity - this.rx.length)
    const kept = arrived.slice(0, room).map((f) => f.b)
    const dropped = arrived.length - kept.length
    this.rx = [...this.rx, ...kept]
    if (dropped > 0) {
      this.overflowFlag = true
      this.stats = Object.freeze({ ...this.stats, dropped: this.stats.dropped + dropped })
    }
  }

  /** SoftwareSerial::available() */
  get available() {
    return this.rx.length
  }

  /** SoftwareSerial::read() for up to n bytes. */
  read(n) {
    const out = this.rx.slice(0, n)
    this.rx = this.rx.slice(out.length)
    return out
  }

  /** SoftwareSerial::overflow(): reports the flag and clears it. */
  takeOverflow() {
    const flag = this.overflowFlag
    this.overflowFlag = false
    return flag
  }
}

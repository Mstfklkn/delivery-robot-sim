/**
 * JavaScript twin of firmware/test_replay/replay_main.cpp: replays a scenario through the
 * simulation's telemetry port (src/telemetry/) and prints exactly what the firmware replay
 * prints. See that file for the scenario syntax.
 */
import { Arduino1Telemetry } from '../../src/telemetry/Arduino1Telemetry.js'
import { Arduino2Display } from '../../src/telemetry/Arduino2Display.js'
import { STATE_NAMES, EVENT_NAMES } from '../../src/telemetry/protocol.js'

const NOISE = Array.from('SEDH:,-0123456789_ABCDEFGHIJKLMNOPQRSTUVWXYZ\n\r', (c) => c.charCodeAt(0)).concat([0x01, 0x7f, 0xff])

/** xorshift32 as in the C++ (uint32 arithmetic). */
function xorshift(state) {
  let x = state.x
  x = (x ^ (x << 13)) >>> 0
  x = (x ^ (x >>> 17)) >>> 0
  x = (x ^ (x << 5)) >>> 0
  state.x = x
  return x
}

function unescape(text) {
  const out = []
  for (let i = 0; i < text.length; i += 1) {
    const c = text[i]
    if (c !== '\\' || i + 1 >= text.length) {
      out.push(c.charCodeAt(0))
      continue
    }
    i += 1
    const e = text[i]
    if (e === 'n') out.push(0x0a)
    else if (e === 'r') out.push(0x0d)
    else if (e === 'x' && i + 2 < text.length) {
      out.push(parseInt(text.slice(i + 1, i + 3), 16))
      i += 2
    } else out.push(e.charCodeAt(0))
  }
  return out
}

function escape(bytes) {
  return bytes.map((b) => {
    if (b === 0x0a) return '\\n'
    if (b === 0x5c) return '\\\\'
    if (b >= 0x20 && b <= 0x7e) return String.fromCharCode(b)
    return `\\x${b.toString(16).padStart(2, '0')}`
  }).join('')
}

const toBytes = (text) => Array.from(text, (c) => c.charCodeAt(0))

function randomFrame(rng) {
  const kind = xorshift(rng) % 4
  if (kind === 0) return toBytes(`S:${STATE_NAMES[xorshift(rng) % STATE_NAMES.length]}\n`)
  if (kind === 1) return toBytes(`E:${EVENT_NAMES[xorshift(rng) % EVENT_NAMES.length]}\n`)
  if (kind === 2) {
    const l = xorshift(rng) % 1024
    const r = xorshift(rng) % 1024
    const d = (xorshift(rng) % 503) - 2
    return toBytes(`D:${l},${r},${d}\n`)
  }
  return toBytes('H\n')
}

function generated(kind, args) {
  const [seed, count] = args.trim().split(/\s+/).map(Number)
  const rng = { x: seed >>> 0 }
  const bytes = []
  for (let i = 0; i < count; i += 1) {
    if (kind === 'noise') bytes.push(NOISE[xorshift(rng) % NOISE.length])
    else bytes.push(...randomFrame(rng))
  }
  return bytes
}

/** @returns {string} the transcript, one line per printed result (with a trailing newline) */
export function replayScenario(text) {
  const a1 = new Arduino1Telemetry()
  const a2 = new Arduino2Display()
  const out = []
  const receive = (bytes, now) => bytes.forEach((b) => a2.receive(b, now))
  const lines = text.split('\n')
  lines.forEach((raw, i) => {
    if (raw.startsWith('#') || raw === '') return
    const match = /^(\d+)\s+(\S+)\s*(.*)$/.exec(raw)
    if (!match) throw new Error(`line ${i + 1}: bad syntax`)
    const [, msText, cmd, args] = match
    const now = Number(msText) >>> 0
    switch (cmd) {
      case 'rx':
        receive(unescape(args), now)
        break
      case 'noise':
      case 'frames':
        receive(generated(cmd, args), now)
        break
      case 'overflow':
        a2.receiveOverflow()
        break
      case 'update': {
        const written = a2.update(now, Number(args) !== 0)
        const [r0, r1] = a2.shown
        out.push(`${msText} lcd ${a2.screen} |${r0}|${r1}| w=${written}`)
        break
      }
      case 'stat': {
        const m = a2.model
        const b = (v) => (v ? 1 : 0)
        out.push(`${msText} stat link=${m.link} known=${b(m.stateKnown)} state=${m.state} live=${b(m.dataLive(now))} `
          + `valid=${m.validFrames} errors=${m.errors} overflows=${m.overflows} losses=${m.linkLosses} last=${m.lastError} reached=${m.reachedPhase}`)
        break
      }
      case 'a1reset':
        a1.reset(now)
        break
      case 'a1state':
        a1.sendState(STATE_NAMES.indexOf(args))
        break
      case 'a1refresh':
        a1.refreshState(now, STATE_NAMES.indexOf(args))
        break
      case 'a1event':
        a1.sendEvent(EVENT_NAMES.indexOf(args))
        break
      case 'a1data': {
        const [l, r, d] = args.trim().split(/\s+/).map(Number)
        a1.schedule(now, l, r, d)
        break
      }
      case 'a1pump': {
        const bytes = a1.pump(Number(args))
        out.push(`${msText} tx ${escape(bytes)} | pending=${a1.pending}`)
        receive(bytes, now)
        break
      }
      default:
        throw new Error(`line ${i + 1}: unknown command ${cmd}`)
    }
  })
  return out.map((l) => `${l}\n`).join('')
}

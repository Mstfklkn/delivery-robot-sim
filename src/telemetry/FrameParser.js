/**
 * Port of firmware/arduino2/src/FrameParser.h: bounded line assembly and exact frame parsing.
 *
 * Kept statement-for-statement close to the C++ so the two can be compared; the golden replay
 * test (tests/unit/telemetryGolden.test.js) runs the same byte streams through this port and
 * through the compiled firmware and requires identical results.
 */
import { STATE_NAMES, EVENT_NAMES, PARSE, FRAME } from './protocol.js'
import { RX_CONFIG } from './config.js'

const NL = 0x0a
const CR = 0x0d
const COLON = 0x3a
const COMMA = 0x2c
const MINUS = 0x2d
const ZERO = 0x30
const NINE = 0x39
const MAX_DIGITS = 5

export const ASSEMBLER = Object.freeze({ NONE: 0, LINE_READY: 1, LINE_REJECTED: 2 })

/** Collects bytes into lines of at most RX_CONFIG.maxLine characters (LineAssembler). */
export class LineAssembler {
  constructor(maxLine = RX_CONFIG.maxLine) {
    this.maxLine = maxLine
    this.buf = []
    this.readyLine = ''
    this.rejectionCode = PARSE.OK
    this.reset()
  }

  reset() {
    this.buf = []
    this.tooLong = false
    this.badByte = false
  }

  /** One byte (0..255). @returns {number} ASSEMBLER status */
  feed(b) {
    if (b === NL) {
      let status = ASSEMBLER.NONE
      if (this.tooLong) {
        this.rejectionCode = PARSE.TOO_LONG
        status = ASSEMBLER.LINE_REJECTED
      } else if (this.badByte) {
        this.rejectionCode = PARSE.BAD_BYTE
        status = ASSEMBLER.LINE_REJECTED
      } else if (this.buf.length > 0) {
        status = ASSEMBLER.LINE_READY
      }
      this.readyLine = String.fromCharCode(...this.buf)
      this.reset()
      return status
    }
    if (b === CR) return ASSEMBLER.NONE
    if (b < 0x20 || b > 0x7e) this.badByte = true
    if (this.buf.length >= this.maxLine) {
      this.tooLong = true
      return ASSEMBLER.NONE
    }
    this.buf = [...this.buf, b]
    return ASSEMBLER.NONE
  }

  /** The line completed by the last LINE_READY. */
  get line() {
    return this.readyLine
  }

  get rejection() {
    return this.rejectionCode
  }
}

const isTypeChar = (c) => c === 'S' || c === 'E' || c === 'D' || c === 'H'
const isNameChar = (c) => /^[A-Z0-9_]$/.test(c)
const emptyFrame = () => ({ type: FRAME.NONE, index: 0, left: 0, right: 0, distanceCm: 0 })

function parseName(body, names, type) {
  if (body.length === 0) return { result: PARSE.MALFORMED }
  for (const c of body) if (!isNameChar(c)) return { result: PARSE.MALFORMED }
  const index = names.indexOf(body)
  if (index < 0) return { result: PARSE.UNKNOWN_NAME }
  return { result: PARSE.OK, frame: { ...emptyFrame(), type, index } }
}

/** One signed decimal field ending at `end` (',' or the end of the line); FrameParser::parseInt. */
function parseInt(s, pos, end) {
  let p = pos
  const neg = p < s.length && s.charCodeAt(p) === MINUS
  if (neg) p += 1
  let digits = 0
  let v = 0
  while (p < s.length && s.charCodeAt(p) >= ZERO && s.charCodeAt(p) <= NINE) {
    digits += 1
    if (digits > MAX_DIGITS) return null
    v = v * 10 + (s.charCodeAt(p) - ZERO)
    p += 1
  }
  if (digits === 0) return null
  if (end === COMMA) {
    if (p >= s.length || s.charCodeAt(p) !== COMMA) return null
    p += 1
  } else if (p !== s.length) {
    return null
  }
  return { value: neg ? -v : v, pos: p }
}

function parseData(body, cfg) {
  const l = parseInt(body, 0, COMMA)
  const r = l && parseInt(body, l.pos, COMMA)
  const d = r && parseInt(body, r.pos, 0)
  if (!d) return { result: PARSE.MALFORMED }
  const ldrOk = (v) => v >= 0 && v <= cfg.ldrMax
  if (!ldrOk(l.value) || !ldrOk(r.value)) return { result: PARSE.OUT_OF_RANGE }
  if (d.value < cfg.distanceMinCode || d.value > cfg.distanceMaxCm) return { result: PARSE.OUT_OF_RANGE }
  return { result: PARSE.OK, frame: { ...emptyFrame(), type: FRAME.DATA, left: l.value, right: r.value, distanceCm: d.value } }
}

/**
 * Parses one complete line (without '\n'), FrameParser::parse.
 * @returns {{result: number, frame?: {type, index, left, right, distanceCm}}} result is a PARSE code
 */
export function parseFrame(line, cfg = RX_CONFIG) {
  if (line.length === 0) return { result: PARSE.MALFORMED }
  if (line === 'H') return { result: PARSE.OK, frame: { ...emptyFrame(), type: FRAME.HEARTBEAT } }
  const typeError = isTypeChar(line[0]) ? PARSE.MALFORMED : PARSE.UNKNOWN_TYPE
  if (line.length < 2 || line.charCodeAt(1) !== COLON) return { result: typeError }
  const body = line.slice(2)
  switch (line[0]) {
    case 'S':
      return parseName(body, STATE_NAMES, FRAME.STATE)
    case 'E':
      return parseName(body, EVENT_NAMES, FRAME.EVENT)
    case 'D':
      return parseData(body, cfg)
    default:
      return { result: typeError }
  }
}

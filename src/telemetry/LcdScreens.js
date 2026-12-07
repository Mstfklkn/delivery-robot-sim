/**
 * Port of firmware/arduino2/src/Screens.h: the five 16x2 LCD screens as a pure function of
 * (model, screen, time), and LcdShadow, which writes only the characters that changed.
 *
 *   1 MAIN         TO DELIVERY          state (or "STATE ?")
 *                  LINK OK              LINK OK / NO LINK <age> / WAIT LINK
 *   2 SENSORS      L  512  R  498       raw LDRs, only while D: data is live
 *                  DIST  34cm           distance / NO ECHO / FAULT; NO LINK / NO DATA / STALE
 *   3 MISSION      MSN CARRYING         phase
 *                  *P  [C]  D   OK      [x] current, *x done, !x! where it stopped
 *   4 EVENTS       !EVENT        12s    age of the last event ('!' for safety events)
 *                  OBSTACLE
 *   5 DIAG         LNK OK   RX0.2s      link + time since the last valid frame
 *                  ER  3 OV  0 LONG     rejected lines, overflows, last error code
 */
import { STATE_LABELS, EVENT_LABELS, ERROR_CODES, EVENT, LINK, LINK_NAMES, PHASE, PARSE, SCREEN, DISTANCE } from './protocol.js'
import { phaseOf } from './TelemetryModel.js'

export const LCD_COLS = 16
export const LCD_ROWS = 2

const PHASE_NAMES = Object.freeze(['IDLE', 'PICKUP', 'CARRYING', 'DELIVERY', 'TO END', 'COMPLETED', 'FAILED', 'ABORTED'])
const STEPS = Object.freeze(['P', 'C', 'D', 'OK'])
const SAFETY_EVENTS = new Set([
  EVENT.ESTOP, EVENT.ESTOP_UNAVAILABLE, EVENT.OBSTACLE, EVENT.SENSOR_FAULT, EVENT.LINE_FAILED, EVENT.JUNCTION_MISSED,
  EVENT.ROUTE_MISMATCH, EVENT.TURN_FAILED, EVENT.PICKUP_FAILED, EVENT.RELEASE_FAILED, EVENT.HANDLING_TIMEOUT,
  EVENT.LEG_TIMEOUT, EVENT.MISSION_TIMEOUT, EVENT.TLM_OVERFLOW, EVENT.ROUTE_INVALID, EVENT.SENSOR_UNCALIBRATED,
  EVENT.CALIBRATION_FAILED,
])

/** ScreenRenderer::isSafetyEvent */
export function isSafetyEvent(e) {
  return SAFETY_EVENTS.has(e)
}

/** "0.3s" below 10 s, "12s" below 1000 s, ">999s" beyond (ScreenRenderer::formatAge). */
export function formatAge(ms) {
  if (ms < 10000) return `${Math.floor(ms / 1000)}.${Math.floor(ms / 100) % 10}s`
  if (ms < 1000000) {
    const s = Math.floor(ms / 1000)
    return `${s >= 100 ? Math.floor(s / 100) : ''}${Math.floor(s / 10) % 10}${s % 10}s`
  }
  return '>999s'
}

/** Rx::putInt: v right-aligned in `width` characters, '*' fill if it does not fit. */
export function formatInt(width, v) {
  const text = String(Math.trunc(v))
  return text.length > width ? '*'.repeat(width) : text.padStart(width, ' ')
}

/** A 2x16 character frame under construction (LcdFrame). Local to one render call. */
class FrameBuilder {
  constructor() {
    this.rows = [Array(LCD_COLS).fill(' '), Array(LCD_COLS).fill(' ')]
  }

  /** Writes s at (row, col), clipped to the line. */
  put(row, col, s) {
    if (row >= LCD_ROWS) return
    for (let i = 0; i < s.length && col + i < LCD_COLS; i += 1) this.rows[row][col + i] = s[i]
  }

  putInt(row, col, width, v) {
    if (row >= LCD_ROWS || col + width > LCD_COLS) return
    this.put(row, col, formatInt(width, v))
  }

  build() {
    return Object.freeze(this.rows.map((r) => r.join('')))
  }
}

function linkLine(m, nowMs, f) {
  if (m.link === LINK.OK) {
    f.put(1, 0, 'LINK OK')
  } else if (m.link === LINK.LOST) {
    f.put(1, 0, 'NO LINK')
    f.put(1, 8, formatAge(m.rxAgeMs(nowMs)))
  } else {
    f.put(1, 0, 'WAIT LINK')
  }
}

function mainScreen(m, nowMs, f) {
  f.put(0, 0, m.stateKnown ? STATE_LABELS[m.state] : 'STATE ?')
  linkLine(m, nowMs, f)
}

function sensors(m, nowMs, f) {
  if (!m.dataLive(nowMs)) {
    f.put(0, 0, 'L ----  R ----')
    if (m.link !== LINK.OK) linkLine(m, nowMs, f)
    else f.put(1, 0, m.haveData ? 'DATA STALE' : 'NO DATA YET')
    return
  }
  f.put(0, 0, 'L')
  f.putInt(0, 2, 4, m.left)
  f.put(0, 8, 'R')
  f.putInt(0, 10, 4, m.right)
  f.put(1, 0, 'DIST')
  const d = m.distanceCm
  if (d === DISTANCE.NO_ECHO) {
    f.put(1, 5, 'NO ECHO')
  } else if (d < 0) {
    f.put(1, 5, 'FAULT')
  } else {
    f.putInt(1, 5, 3, d)
    f.put(1, 8, 'cm')
  }
}

function missionToken(k, current, stopped, allDone) {
  const step = STEPS[k]
  if (allDone || k < current) return `*${step}`.padEnd(4, ' ')
  if (k === current) return (stopped ? `!${step}!` : `[${step}]`).padEnd(4, ' ')
  return ` ${step}`.padEnd(4, ' ')
}

function mission(m, nowMs, f) {
  if (!m.stateKnown) {
    f.put(0, 0, 'MSN ?')
    if (m.link === LINK.OK) f.put(1, 0, 'WAIT STATE')
    else linkLine(m, nowMs, f)
    return
  }
  const phase = phaseOf(m.state)
  f.put(0, 0, 'MSN')
  f.put(0, 4, PHASE_NAMES[phase])
  if (phase === PHASE.IDLE) {
    f.put(1, 0, 'NO MISSION')
    return
  }
  // Step k (0..3) = phases PICKUP, CARRYING, DELIVERY, then RETURNING/COMPLETED as "OK"
  const stopped = phase === PHASE.FAILED || phase === PHASE.ABORTED
  const at = stopped ? m.reachedPhase : phase
  const current = at === PHASE.IDLE ? -1 : at >= PHASE.RETURNING ? 3 : at - PHASE.PICKUP
  const allDone = phase === PHASE.COMPLETED
  for (let k = 0; k < STEPS.length; k += 1) f.put(1, k * 4, missionToken(k, current, stopped, allDone))
}

function events(m, nowMs, f) {
  if (!m.haveEvent) {
    f.put(0, 0, 'EVENT')
    f.put(1, 0, 'NONE YET')
    return
  }
  const age = formatAge(m.eventAgeMs(nowMs))
  f.put(0, 0, isSafetyEvent(m.event) ? '!EVENT' : 'EVENT')
  f.put(0, LCD_COLS - age.length, age)
  f.put(1, 0, EVENT_LABELS[m.event])
  // The age keeps counting while the link is down; say so, the event may be outdated
  if (m.link !== LINK.OK) f.put(0, 7, 'OLD')
}

const clamp999 = (v) => (v > 999 ? 999 : v)

function diag(m, nowMs, f) {
  f.put(0, 0, 'LNK')
  f.put(0, 4, LINK_NAMES[m.link])
  if (m.link !== LINK.WAITING) {
    f.put(0, 9, 'RX')
    f.put(0, 11, formatAge(m.rxAgeMs(nowMs)))
  }
  f.put(1, 0, 'ER')
  f.putInt(1, 2, 3, clamp999(m.errors))
  f.put(1, 6, 'OV')
  f.putInt(1, 8, 3, clamp999(m.overflows))
  if (m.lastError !== PARSE.OK) f.put(1, 12, ERROR_CODES[m.lastError])
}

const RENDERERS = Object.freeze({
  [SCREEN.SENSORS]: sensors, [SCREEN.MISSION]: mission, [SCREEN.EVENTS]: events, [SCREEN.DIAG]: diag,
})

/**
 * ScreenRenderer::render. @returns {readonly string[]} two rows of exactly 16 characters
 * @param {import('./TelemetryModel.js').TelemetryModel} model
 */
export function renderScreen(model, screen, nowMs) {
  const f = new FrameBuilder()
  ;(RENDERERS[screen] ?? mainScreen)(model, nowMs, f)
  return f.build()
}

/** A frame that differs from every printable one (LcdShadow::invalidate fills with NUL). */
export const BLANK_SHADOW = Object.freeze(['\0'.repeat(LCD_COLS), '\0'.repeat(LCD_COLS)])

/**
 * LcdShadow::apply as a pure function: the characters an LCD showing `shown` must be sent to
 * show `next`, as runs of {row, col, text} (one setCursor per run; the LCD auto-increments).
 */
export function diffFrames(shown, next) {
  const runs = []
  for (let r = 0; r < LCD_ROWS; r += 1) {
    let run = null
    for (let c = 0; c < LCD_COLS; c += 1) {
      if (shown[r][c] === next[r][c]) {
        if (run) runs.push(Object.freeze(run))
        run = null
        continue
      }
      run = run ? { ...run, text: run.text + next[r][c] } : { row: r, col: c, text: next[r][c] }
    }
    if (run) runs.push(Object.freeze(run))
  }
  return Object.freeze(runs)
}

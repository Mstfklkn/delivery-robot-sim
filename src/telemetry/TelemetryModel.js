/**
 * Port of firmware/arduino2/src/TelemetryModel.h: what the display knows about the robot and
 * how fresh it is.
 *
 * Link:   WAITING until the first valid frame, OK while valid frames keep arriving, LOST after
 *         linkTimeoutMs without one. Only complete, valid frames count; the first valid frame
 *         after a loss brings the link back to OK by itself.
 * Values: the state is "known" only after an S: on the current link session and becomes unknown
 *         whenever an S: change may have been missed (link loss, rejected line, overflow,
 *         E:TLM_OVERFLOW). Sensor values are live only while the link is OK and the last D:
 *         frame is younger than dataStaleMs.
 */
import { ASSEMBLER, LineAssembler, parseFrame } from './FrameParser.js'
import { STATE, EVENT, PARSE, FRAME, LINK, PHASE, DISTANCE, elapsedMs, ageMs } from './protocol.js'
import { RX_CONFIG } from './config.js'

const U16_MAX = 0xffff
const saturating = (v) => (v < U16_MAX ? v + 1 : v) // if (x < 0xFFFF) ++x
const wrapping = (v) => (v + 1) & U16_MAX // uint16_t ++x

/** RxMissionPhase of a state (TelemetryModel::phaseOf). */
export function phaseOf(state) {
  switch (state) {
    case STATE.NAVIGATING_TO_PICKUP:
    case STATE.PICKUP_IN_PROGRESS:
      return PHASE.PICKUP
    case STATE.PACKAGE_SECURED:
    case STATE.NAVIGATING_TO_DELIVERY:
      return PHASE.CARRYING
    case STATE.DELIVERY_IN_PROGRESS:
      return PHASE.DELIVERY
    case STATE.DELIVERY_CONFIRMED:
    case STATE.NAVIGATING_TO_END:
      return PHASE.RETURNING
    case STATE.COMPLETED:
      return PHASE.COMPLETED
    case STATE.FAILED:
      return PHASE.FAILED
    case STATE.ABORTED:
      return PHASE.ABORTED
    default:
      return PHASE.IDLE
  }
}

export class TelemetryModel {
  constructor(cfg = RX_CONFIG) {
    this.cfg = cfg
    this.assembler = new LineAssembler(cfg.maxLine)
    this.reset(0)
  }

  reset(nowMs) {
    this.assembler.reset()
    this.linkStatus = LINK.WAITING
    this.lastValidMs = nowMs
    this.lastDataMs = nowMs
    this.lastEventMs = nowMs
    this.known = false
    this.stateIndex = STATE.IDLE
    this.hasData = false
    this.leftRaw = 0
    this.rightRaw = 0
    this.distance = DISTANCE.FAULT
    this.eventIndex = EVENT.NONE
    this.hasEvent = false
    this.reached = PHASE.IDLE
    this.valid = 0
    this.errorCount = 0
    this.overflowCount = 0
    this.lastErrorCode = PARSE.OK
    this.lossCount = 0
  }

  /** One received byte. */
  feed(b, nowMs) {
    const status = this.assembler.feed(b)
    if (status === ASSEMBLER.LINE_REJECTED) {
      this.fail(this.assembler.rejection)
      this.known = false // the rejected line may have been an S: change
    } else if (status === ASSEMBLER.LINE_READY) {
      const { result, frame } = parseFrame(this.assembler.line, this.cfg)
      if (result === PARSE.OK) {
        this.apply(frame, nowMs)
      } else {
        this.fail(result)
        this.known = false
      }
    }
  }

  /** The receive buffer overflowed: bytes were lost, the line being assembled is unreliable. */
  noteOverflow() {
    this.overflowCount = wrapping(this.overflowCount)
    this.assembler.reset()
    this.known = false
  }

  /** Advances the timeouts; call every loop pass. */
  tick(nowMs) {
    if (this.linkStatus === LINK.OK && elapsedMs(nowMs, this.lastValidMs, this.cfg.linkTimeoutMs)) {
      this.linkStatus = LINK.LOST
      this.lossCount = wrapping(this.lossCount)
      this.known = false // Arduino 1 may change state while we cannot hear it
    }
  }

  get link() { return this.linkStatus }
  get stateKnown() { return this.known && this.linkStatus === LINK.OK }
  get state() { return this.stateIndex }
  dataLive(nowMs) { return this.hasData && this.linkStatus === LINK.OK && !elapsedMs(nowMs, this.lastDataMs, this.cfg.dataStaleMs) }
  get haveData() { return this.hasData }
  get left() { return this.leftRaw }
  get right() { return this.rightRaw }
  get distanceCm() { return this.distance }
  get haveEvent() { return this.hasEvent }
  get event() { return this.eventIndex }
  eventAgeMs(nowMs) { return ageMs(nowMs, this.lastEventMs) }
  rxAgeMs(nowMs) { return ageMs(nowMs, this.lastValidMs) }
  dataAgeMs(nowMs) { return ageMs(nowMs, this.lastDataMs) }
  get validFrames() { return this.valid }
  get errors() { return this.errorCount }
  get overflows() { return this.overflowCount }
  get linkLosses() { return this.lossCount }
  get lastError() { return this.lastErrorCode }
  /** Furthest phase of the current mission (kept on FAILED / ABORTED to show where it stopped). */
  get reachedPhase() { return this.reached }

  fail(code) {
    this.errorCount = saturating(this.errorCount)
    this.lastErrorCode = code
  }

  apply(frame, nowMs) {
    this.lastValidMs = nowMs
    this.valid = saturating(this.valid)
    this.linkStatus = LINK.OK
    switch (frame.type) {
      case FRAME.STATE:
        this.applyState(frame.index)
        break
      case FRAME.EVENT:
        this.eventIndex = frame.index
        this.hasEvent = true
        this.lastEventMs = nowMs
        if (frame.index === EVENT.TLM_OVERFLOW) this.known = false // Arduino 1 dropped a frame, maybe an S:
        break
      case FRAME.DATA:
        this.leftRaw = frame.left
        this.rightRaw = frame.right
        this.distance = frame.distanceCm
        this.hasData = true
        this.lastDataMs = nowMs
        break
      default:
        break // heartbeat: liveness only
    }
  }

  applyState(s) {
    const phase = phaseOf(s)
    if (!this.known) this.reached = PHASE.IDLE // unknown before: progress restarts from what is known
    const before = this.known ? phaseOf(this.stateIndex) : PHASE.IDLE
    const wasIdleOrOver = before === PHASE.IDLE || before >= PHASE.COMPLETED
    const active = phase >= PHASE.PICKUP && phase <= PHASE.COMPLETED
    if (phase === PHASE.IDLE || (active && wasIdleOrOver)) this.reached = PHASE.IDLE // a new mission starts
    if (active && phase > this.reached) this.reached = phase
    this.stateIndex = s
    this.known = true
  }
}

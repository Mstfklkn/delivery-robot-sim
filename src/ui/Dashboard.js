/**
 * Engineering dashboard: robot status, line following, LDR sensors, motors, gripper,
 * parameters, manual controls and the event log.
 *
 * The dashboard is a pure view: it renders telemetry snapshots and forwards user input as
 * named commands / parameter changes. All text from the simulation is written via
 * textContent; the only innerHTML is the static markup in panels.js.
 */
import { formatNumber, formatSigned, formatSimTime } from './format.js'
import { PANEL_HTML } from './panels.js'
import { ParameterPanel } from './ParameterPanel.js'

const MAX_LOG_ROWS = 200
const ADC_MAX = 1023

const STATUS_TONE = Object.freeze({
  FOLLOWING: 'ok', SEARCHING: 'warn', AT_MARKER: 'accent', FAILED: 'danger', DISABLED: 'muted',
  OBSTACLE_WAIT: 'warn', SENSOR_FAULT: 'danger',
  AUTONOMOUS: 'ok', MANUAL: 'accent', ARDUINO: 'accent',
  CLEAR: 'ok', INITIALIZING: 'muted', OBSTACLE_STOP: 'warn', EMERGENCY_STOP: 'danger',
})
const ULTRA_TONE = Object.freeze({ VALID: 'ok', NO_ECHO: 'muted', INVALID: 'warn', FAULT: 'danger' })
const NAV_TONE = Object.freeze({
  IDLE: 'muted', FOLLOWING: 'ok', APPROACHING: 'accent', TURNING: 'accent', BLOCKED: 'warn', ARRIVED: 'ok',
  UNREACHABLE: 'danger', FAILED: 'danger', RUNNING: 'ok', DWELLING: 'accent', COMPLETE: 'ok', ABORTED: 'warn',
})
/** Distance shown by the full width of the ultrasonic bar (cm). */
const ULTRA_SCALE_CM = 50

export class Dashboard {
  /**
   * @param {{panel: HTMLElement, topbar: HTMLElement, overlay?: HTMLElement, app?: HTMLElement}} roots
   * @param {{onCommand: (name: string) => void, onParam?: (key: string, value: number) => void,
   *          onControllerMode?: (mode: string) => void}} handlers
   */
  constructor({ panel, topbar, overlay, app }, { onCommand, onParam = () => {}, onControllerMode = () => {}, onScene = () => {} }) {
    panel.innerHTML = PANEL_HTML // static markup only — no simulation data interpolated
    this.app = app ?? null
    this.bindings = new Map()
    for (const root of [panel, topbar, overlay].filter(Boolean)) {
      root.querySelectorAll('[data-bind]').forEach((el) => this.bindings.set(el.dataset.bind, el))
      root.querySelectorAll('[data-command]').forEach((el) => {
        el.addEventListener('click', () => {
          // Drop focus so a later Space/Enter goes to the keyboard handler, not this button
          el.blur()
          onCommand(el.dataset.command)
        })
      })
    }
    this.controllerSelect = panel.querySelector('[data-control="controllerMode"]')
    this.controllerSelect.addEventListener('change', () => {
      onControllerMode(this.controllerSelect.value)
      this.controllerSelect.blur()
    })
    this.params = new ParameterPanel(this.bindings.get('params'), onParam)
    this.destinationSelect = panel.querySelector('[data-control="destination"]')
    this.sceneSelect = panel.querySelector('[data-control="scene"]')
    this.sceneSelect.addEventListener('change', () => onScene(this.sceneSelect.value))
  }

  /** Fills the destination list (navigation graph stations and dead ends). */
  setDestinations(nodes, selected) {
    const options = nodes.map((n) => {
      const option = document.createElement('option')
      option.value = n.id
      option.textContent = n.type === 'DEAD_END' ? `${n.id} (dead end)` : n.label ?? n.id
      return option
    })
    this.destinationSelect.replaceChildren(...options)
    if (selected) this.destinationSelect.value = selected
  }

  get selectedDestination() {
    return this.destinationSelect.value
  }

  setScene(sceneId) {
    this.sceneSelect.value = sceneId
  }

  set(key, text) {
    const el = this.bindings.get(key)
    if (el && el.textContent !== text) el.textContent = text
  }

  /** Sets text and a colour tone (ok / warn / danger / accent / muted) on a chip. */
  setChip(key, text, tone) {
    this.set(key, text)
    const el = this.bindings.get(key)
    if (!el) return
    for (const t of ['ok', 'warn', 'danger', 'accent', 'muted']) el.classList.toggle(`chip--${t}`, t === tone)
  }

  update(t) {
    this.set('simTime', formatSimTime(t.time))
    this.set('fps', String(Math.round(t.fps)))
    this.setChip('runState', t.paused ? 'PAUSED' : 'RUNNING', t.paused ? 'warn' : 'ok')
    this.set('pauseBtn', t.paused ? 'Resume' : 'Pause')
    this.setChip('mode', t.mode, STATUS_TONE[t.mode])
    this.set('x', formatSigned(t.pose.x, 3))
    this.set('y', formatSigned(t.pose.y, 3))
    this.set('heading', formatNumber(t.pose.headingDeg, 1))
    this.set('v', formatSigned(t.velocity.linear, 3))
    this.set('omega', formatSigned(t.velocity.angularDeg, 1))
    this.set('odometer', formatNumber(t.odometer, 2))
    for (const side of ['left', 'right']) {
      const motor = t.motors[side]
      this.set(`${side}Pwm`, formatSigned(motor.pwm, 0))
      this.set(`${side}Speed`, formatSigned(motor.speed, 3))
      this.set(`${side}Rpm`, formatSigned(motor.rpm, 0))
      this.setBipolarBar(`${side}Bar`, motor.pwm / 255)
    }
    this.set('servoAngle', formatNumber(t.gripper.angle, 0))
    this.set('servoTarget', formatNumber(t.gripper.target, 0))
    this.set('gripperState', t.gripper.state)
    if (t.line) this.updateLine(t.line)
    if (t.safety) this.updateSafety(t.safety)
    if (t.navigation) this.updateNavigation(t.navigation)
  }

  updateNavigation(nav) {
    const m = nav.mission
    this.setChip('missionStatus', m.status === 'DWELLING' ? `DWELLING ${(m.dwellLeftMs / 1000).toFixed(1)} s` : m.status, NAV_TONE[m.status])
    this.set('missionPlan', m.stations.length ? m.stations.map((s, i) => (i === m.legIndex ? `[${s}]` : s)).join(' → ') : '—')
    this.setChip('navStatus', nav.reason && nav.status !== 'FOLLOWING' ? `${nav.status} · ${nav.reason}` : nav.status, NAV_TONE[nav.status])
    this.set('navTarget', nav.target ?? '—')
    this.set('navRoute', nav.route.length ? nav.route.join(' → ') : '—')
    this.set('navSegment', nav.segment ? `${nav.segment}${nav.travelled !== null ? ` · ${formatNumber(nav.travelled, 2)} m` : ''}` : '—')
    this.setChip('navDecision', nav.nextDecision ?? '—', nav.nextDecision ? 'accent' : 'muted')
    this.set('navExpected', nav.expected ?? '—')
    const r = nav.recovery
    this.setChip('navRecovery', r.active ? `${r.reason} · ${(r.elapsedMs / 1000).toFixed(1)} s` : 'none', r.active ? 'warn' : 'muted')
    this.set('navBlocked', String(nav.unavailable.length / 2))
    this.set('navRecalcs', String(nav.recalculations))
    this.set('navLastEvent', nav.lastEvent ? `${formatSimTime(nav.lastEvent.time)}  ${nav.lastEvent.message}` : '—')
  }

  updateSafety(safety) {
    const { state, estop, ultrasonic: u, thresholds } = safety
    this.setChip('safetyState', state, STATUS_TONE[state])
    this.setChip('safetyStateCard', state, STATUS_TONE[state])
    this.setChip('estopLatch', estop.latched ? 'LATCHED' : 'released', estop.latched ? 'danger' : 'muted')
    this.setChip('controlSource', safety.controlSource ?? '—', STATUS_TONE[safety.controlSource])
    this.set('blockedBy', safety.blockedBy ?? '—')
    const banner = this.bindings.get('estopBanner')
    if (banner && banner.hidden === estop.latched) banner.hidden = !estop.latched
    if (this.app) {
      this.app.classList.toggle('app--estop', estop.latched)
      this.app.classList.toggle('app--obstacle', !estop.latched && state === 'OBSTACLE_STOP')
      this.app.classList.toggle('app--fault', !estop.latched && (state === 'SENSOR_FAULT' || state === 'INITIALIZING'))
    }

    const status = u.status ?? '—'
    this.set('ultraDistance', u.distanceCm === null ? (status === 'NO_ECHO' ? 'no echo' : '—') : `${formatNumber(u.distanceCm, 1)} cm`)
    this.setChip('ultraStatus', status === 'NO_ECHO' ? 'NO ECHO' : status, ULTRA_TONE[status] ?? 'muted')
    this.setChip('sensorValidity', status === 'VALID' || status === 'NO_ECHO' ? 'VALID' : status,
      status === 'VALID' || status === 'NO_ECHO' ? 'ok' : ULTRA_TONE[status] ?? 'muted')
    const obstacle = state === 'OBSTACLE_STOP' ? 'TOO CLOSE' : u.status === 'VALID' ? `DETECTED · ${u.hitId}` : 'NONE'
    this.setChip('obstacleDetected', obstacle, state === 'OBSTACLE_STOP' ? 'danger' : u.status === 'VALID' ? 'warn' : 'muted')

    const bar = this.bindings.get('ultraBar')
    if (bar) {
      const cm = u.distanceCm ?? ULTRA_SCALE_CM
      bar.style.width = `${(Math.min(cm, ULTRA_SCALE_CM) / ULTRA_SCALE_CM) * 100}%`
      bar.classList.toggle('is-stop', u.distanceCm !== null && cm <= thresholds.stopCm)
      bar.classList.toggle('is-band', u.distanceCm !== null && cm > thresholds.stopCm && cm < thresholds.clearCm)
    }
    const tick = (key, cm) => {
      const el = this.bindings.get(key)
      if (el) el.style.left = `${(Math.min(cm, ULTRA_SCALE_CM) / ULTRA_SCALE_CM) * 100}%`
    }
    tick('ultraStopTick', thresholds.stopCm)
    tick('ultraClearTick', thresholds.clearCm)
    this.set('ultraStopCm', String(thresholds.stopCm))
    this.set('ultraClearCm', String(thresholds.clearCm))
    this.set('ultraScaleCm', String(ULTRA_SCALE_CM))

    const event = safety.lastEvent
    this.set('lastSafetyEvent', event ? `${formatSimTime(event.time)}  ${event.message}` : '—')
    const eventEl = this.bindings.get('lastSafetyEvent')
    if (eventEl) {
      eventEl.classList.toggle('is-warn', event?.level === 'warn')
      eventEl.classList.toggle('is-error', event?.level === 'error')
    }
  }

  updateLine(line) {
    for (const side of ['left', 'right']) {
      const s = line[side]
      this.set(`${side}Ldr`, s ? String(s.raw).padStart(4, ' ') : '—')
      this.setChip(`${side}LdrState`, s ? (s.black ? 'BLACK' : 'WHITE') : '—', s?.black ? 'danger' : 'muted')
      const bar = this.bindings.get(`${side}LdrBar`)
      if (bar) bar.style.width = `${((s?.raw ?? 0) / ADC_MAX) * 100}%`
      const tick = this.bindings.get(`${side}LdrTick`)
      if (tick) tick.style.left = `${(line.threshold / ADC_MAX) * 100}%`
    }
    this.set('ldrThreshold', String(line.threshold))
    this.setChip('followerStatus', line.status, STATUS_TONE[line.status])
    this.setChip('lineStatus', line.lineDetected ? 'DETECTED' : 'LOST', line.lineDetected ? 'ok' : 'warn')
    this.set('lineError', line.error === null ? '—' : formatSigned(line.error, 2))
    const m = line.marker
    const markerText = m.state === 'CANDIDATE'
      ? `CANDIDATE ${Math.round(m.progressMs)}/${m.dwellMs} ms`
      : m.state === 'DETECTED' ? `DETECTED (#${m.count})` : m.count > 0 ? `armed · ${m.count} seen` : 'armed'
    this.setChip('markerStatus', markerText, m.state === 'DETECTED' ? 'accent' : m.state === 'CANDIDATE' ? 'warn' : 'muted')
    if (this.controllerSelect.value !== line.controllerMode && document.activeElement !== this.controllerSelect) {
      this.controllerSelect.value = line.controllerMode
    }
  }

  /** Bar centred at 0: fills right for positive values, left for negative (fraction in [-1, 1]). */
  setBipolarBar(key, fraction) {
    const el = this.bindings.get(key)
    if (!el) return
    const f = Math.max(-1, Math.min(1, fraction))
    el.style.left = f >= 0 ? '50%' : `${50 + f * 50}%`
    el.style.width = `${Math.abs(f) * 50}%`
    el.classList.toggle('bar__fill--neg', f < 0)
  }

  setParams(config) {
    this.params.setValues(config)
  }

  showParamError(message) {
    this.set('paramError', message)
  }

  setCameraMode(mode) {
    this.set('cameraMode', mode)
    this.set('cameraChip', `camera: ${mode}`)
  }

  appendLog(entry) {
    const list = this.bindings.get('log')
    if (!list) return
    const row = document.createElement('li')
    row.className = `log__row log__row--${entry.level}`
    const time = document.createElement('span')
    time.className = 'log__time'
    time.textContent = formatSimTime(entry.time)
    const category = document.createElement('span')
    category.className = 'log__cat'
    category.textContent = entry.category
    const message = document.createElement('span')
    message.className = 'log__msg'
    message.textContent = entry.message
    row.append(time, category, message)
    list.prepend(row)
    while (list.childElementCount > MAX_LOG_ROWS) list.lastElementChild.remove()
  }

  clearLog() {
    const list = this.bindings.get('log')
    if (list) list.replaceChildren()
  }
}

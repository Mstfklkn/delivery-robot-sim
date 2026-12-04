/**
 * Engineering dashboard (Phase 1 subset: robot status, motors, gripper, controls, event log).
 * Sensor, mission and parameter panels are added in later phases.
 *
 * The dashboard is a pure view: it renders telemetry snapshots and forwards button presses
 * as named commands. All text from the simulation is written via textContent.
 */
import { formatNumber, formatSigned, formatSimTime } from './format.js'

const MAX_LOG_ROWS = 200

const PANEL_HTML = `
  <section class="card">
    <h2 class="card__title">Robot status</h2>
    <dl class="kv">
      <dt>Mode</dt><dd><span class="chip" data-bind="mode">—</span></dd>
      <dt>Position x / y</dt><dd><span data-bind="x">—</span> / <span data-bind="y">—</span> m</dd>
      <dt>Heading</dt><dd><span data-bind="heading">—</span>°</dd>
      <dt>Linear velocity</dt><dd><span data-bind="v">—</span> m/s</dd>
      <dt>Angular velocity</dt><dd><span data-bind="omega">—</span> °/s</dd>
      <dt>Odometer</dt><dd><span data-bind="odometer">—</span> m</dd>
    </dl>
  </section>

  <section class="card">
    <h2 class="card__title">Drive motors <small>L293D · EN1 D3 / EN2 D11</small></h2>
    ${['left', 'right'].map((side) => `
      <div class="motor">
        <div class="motor__head">
          <span class="motor__name">${side === 'left' ? 'Left' : 'Right'}</span>
          <span class="mono"><span data-bind="${side}Pwm">0</span> PWM</span>
        </div>
        <div class="bar bar--bipolar"><div class="bar__fill" data-bind="${side}Bar"></div></div>
        <div class="motor__foot mono">
          <span><span data-bind="${side}Speed">0.000</span> m/s</span>
          <span><span data-bind="${side}Rpm">0</span> rpm</span>
        </div>
      </div>`).join('')}
  </section>

  <section class="card">
    <h2 class="card__title">Gripper <small>Servo D8</small></h2>
    <dl class="kv">
      <dt>Servo angle</dt><dd><span data-bind="servoAngle">—</span>° → <span data-bind="servoTarget">—</span>°</dd>
      <dt>State</dt><dd><span class="chip" data-bind="gripperState">—</span></dd>
    </dl>
  </section>

  <section class="card">
    <h2 class="card__title">Controls</h2>
    <div class="btn-row">
      <button class="btn" data-command="pause" data-bind="pauseBtn">Pause</button>
      <button class="btn" data-command="reset">Reset</button>
      <button class="btn" data-command="gripper">Gripper</button>
      <button class="btn" data-command="camera">Camera: <span data-bind="cameraMode">follow</span></button>
      <button class="btn" data-command="cone">Sensor cone</button>
    </div>
    <table class="keys">
      <tr><td><kbd>W</kbd><kbd>↑</kbd></td><td>Forward</td><td><kbd>S</kbd><kbd>↓</kbd></td><td>Reverse</td></tr>
      <tr><td><kbd>A</kbd><kbd>←</kbd></td><td>Turn left</td><td><kbd>D</kbd><kbd>→</kbd></td><td>Turn right</td></tr>
      <tr><td><kbd>Space</kbd></td><td>Stop</td><td><kbd>G</kbd></td><td>Gripper</td></tr>
      <tr><td><kbd>P</kbd></td><td>Pause</td><td><kbd>R</kbd></td><td>Reset</td></tr>
      <tr><td><kbd>C</kbd></td><td>Camera</td><td><kbd>V</kbd></td><td>Cone</td></tr>
    </table>
  </section>

  <section class="card card--grow">
    <h2 class="card__title">Event log <button class="link" data-command="clearLog">clear</button></h2>
    <ol class="log" data-bind="log"></ol>
  </section>
`

export class Dashboard {
  /**
   * @param {{panel: HTMLElement, topbar: HTMLElement}} roots
   * @param {{onCommand: (name: string) => void}} handlers
   */
  constructor({ panel, topbar }, { onCommand }) {
    panel.innerHTML = PANEL_HTML // static markup only — no simulation data interpolated
    this.bindings = new Map()
    for (const root of [panel, topbar]) {
      root.querySelectorAll('[data-bind]').forEach((el) => this.bindings.set(el.dataset.bind, el))
      root.querySelectorAll('[data-command]').forEach((el) => {
        el.addEventListener('click', () => {
          // Drop focus so a later Space/Enter goes to the keyboard handler, not this button
          el.blur()
          onCommand(el.dataset.command)
        })
      })
    }
  }

  set(key, text) {
    const el = this.bindings.get(key)
    if (el && el.textContent !== text) el.textContent = text
  }

  update(t) {
    this.set('simTime', formatSimTime(t.time))
    this.set('fps', String(Math.round(t.fps)))
    this.set('runState', t.paused ? 'PAUSED' : 'RUNNING')
    this.bindings.get('runState')?.classList.toggle('chip--warn', t.paused)
    this.set('pauseBtn', t.paused ? 'Resume' : 'Pause')
    this.set('mode', t.mode)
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

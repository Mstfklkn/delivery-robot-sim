/**
 * Keyboard input.
 *
 * Driving keys (W/A/S/D, arrows) are *held* and sampled every physics step via
 * getManualInput(). Action keys fire once per press through onAction(name).
 * Stuck-key protection: all held keys are released when the window loses focus, the tab is
 * hidden, a context menu opens or Cmd/Ctrl is released (macOS does not send keyup for keys
 * released while Cmd is down). Drive keys held with Cmd/Ctrl are ignored, and auto-repeat
 * never re-adds a key, so after a stop the driver must press the key again.
 */
import { keysToManualInput } from '../robot/RobotController.js'

export const KEY_ACTIONS = Object.freeze({
  Space: 'stop',
  KeyG: 'gripper',
  KeyC: 'camera',
  KeyP: 'pause',
  KeyR: 'reset',
  KeyV: 'sensors',
  KeyL: 'toggleAuto',
  Escape: 'estop', // EMERGENCY STOP (latched). Reset only from the dashboard, with confirmation.
  KeyX: 'estop',
  KeyB: 'placeObstacle',
})

const MODIFIER_KEYS = new Set(['MetaLeft', 'MetaRight', 'ControlLeft', 'ControlRight'])
const RELEASE_EVENTS = ['blur', 'visibilitychange', 'contextmenu']
const DRIVE_KEYS = new Set(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'])

function isTypingTarget(target) {
  if (!target || !target.tagName) return false
  return ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName) || target.isContentEditable
}

export class KeyboardControls {
  /**
   * @param {EventTarget} target - usually window
   * @param {{onAction?: (action: string) => void}} handlers
   */
  constructor(target, { onAction = () => {} } = {}) {
    this.target = target
    this.onAction = onAction
    this.pressed = new Set()
    this.handleKeyDown = this.handleKeyDown.bind(this)
    this.handleKeyUp = this.handleKeyUp.bind(this)
    this.releaseAll = this.releaseAll.bind(this)
    target.addEventListener('keydown', this.handleKeyDown)
    target.addEventListener('keyup', this.handleKeyUp)
    RELEASE_EVENTS.forEach((type) => target.addEventListener(type, this.releaseAll))
  }

  handleKeyDown(event) {
    if (isTypingTarget(event.target)) return
    if (DRIVE_KEYS.has(event.code)) {
      if (event.metaKey || event.ctrlKey) return // browser/OS shortcut, e.g. Cmd+S
      event.preventDefault()
      if (!event.repeat) this.pressed = new Set([...this.pressed, event.code])
      return
    }
    const action = KEY_ACTIONS[event.code]
    if (action && !event.repeat && !event.metaKey && !event.ctrlKey) {
      event.preventDefault()
      this.onAction(action)
    }
  }

  handleKeyUp(event) {
    if (MODIFIER_KEYS.has(event.code)) {
      this.releaseAll()
      return
    }
    if (!this.pressed.has(event.code)) return
    this.pressed = new Set([...this.pressed].filter((code) => code !== event.code))
  }

  releaseAll() {
    this.pressed = new Set()
  }

  getManualInput() {
    return keysToManualInput(this.pressed)
  }

  get isDriving() {
    return this.pressed.size > 0
  }

  dispose() {
    this.target.removeEventListener('keydown', this.handleKeyDown)
    this.target.removeEventListener('keyup', this.handleKeyUp)
    RELEASE_EVENTS.forEach((type) => this.target.removeEventListener(type, this.releaseAll))
  }
}

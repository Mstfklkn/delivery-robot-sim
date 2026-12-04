import { describe, it, expect, vi } from 'vitest'
import { KeyboardControls } from '../../src/ui/Controls.js'

/** Minimal EventTarget stand-in that lets tests fire synthetic events. */
function fakeTarget() {
  const handlers = {}
  return {
    addEventListener: (type, fn) => { handlers[type] = fn },
    removeEventListener: (type) => { delete handlers[type] },
    fire: (type, props = {}) => {
      const event = { preventDefault: vi.fn(), target: { tagName: 'BODY' }, repeat: false, ...props }
      handlers[type]?.(event)
      return event
    },
    handlers,
  }
}

describe('KeyboardControls', () => {
  it('tracks held drive keys and converts them to manual input', () => {
    const target = fakeTarget()
    const keys = new KeyboardControls(target)
    target.fire('keydown', { code: 'KeyW' })
    target.fire('keydown', { code: 'KeyA' })
    expect(keys.getManualInput()).toEqual({ forward: 1, turn: 1 })
    target.fire('keyup', { code: 'KeyA' })
    expect(keys.getManualInput()).toEqual({ forward: 1, turn: 0 })
  })

  it('prevents page scrolling for arrow keys', () => {
    const target = fakeTarget()
    new KeyboardControls(target)
    const event = target.fire('keydown', { code: 'ArrowUp' })
    expect(event.preventDefault).toHaveBeenCalled()
  })

  it('fires one-shot actions and ignores auto-repeat', () => {
    const target = fakeTarget()
    const onAction = vi.fn()
    new KeyboardControls(target, { onAction })
    target.fire('keydown', { code: 'Space' })
    target.fire('keydown', { code: 'Space', repeat: true })
    target.fire('keydown', { code: 'KeyG' })
    expect(onAction.mock.calls).toEqual([['stop'], ['gripper']])
  })

  it('ignores keys typed into form fields', () => {
    const target = fakeTarget()
    const onAction = vi.fn()
    const keys = new KeyboardControls(target, { onAction })
    target.fire('keydown', { code: 'KeyW', target: { tagName: 'INPUT' } })
    target.fire('keydown', { code: 'KeyP', target: { tagName: 'INPUT' } })
    expect(keys.isDriving).toBe(false)
    expect(onAction).not.toHaveBeenCalled()
  })

  it('releases all keys when the window loses focus (no stuck throttle)', () => {
    const target = fakeTarget()
    const keys = new KeyboardControls(target)
    target.fire('keydown', { code: 'KeyW' })
    target.fire('blur')
    expect(keys.getManualInput()).toEqual({ forward: 0, turn: 0 })
  })

  it('removes listeners on dispose', () => {
    const target = fakeTarget()
    const keys = new KeyboardControls(target)
    keys.dispose()
    expect(Object.keys(target.handlers)).toEqual([])
  })
})

describe('KeyboardControls stuck-key protection', () => {
  it('ignores drive keys pressed with Cmd/Ctrl (macOS never sends their keyup)', () => {
    const target = fakeTarget()
    const keys = new KeyboardControls(target)
    target.fire('keydown', { code: 'KeyS', metaKey: true })
    target.fire('keydown', { code: 'KeyA', ctrlKey: true })
    expect(keys.isDriving).toBe(false)
  })

  it('releases everything when Meta is released, the tab is hidden or a context menu opens', () => {
    for (const [type, props] of [['keyup', { code: 'MetaLeft' }], ['visibilitychange', {}], ['contextmenu', {}]]) {
      const target = fakeTarget()
      const keys = new KeyboardControls(target)
      target.fire('keydown', { code: 'KeyW' })
      target.fire(type, props)
      expect(keys.isDriving, type).toBe(false)
    }
  })
})

describe('KeyboardControls stop latch', () => {
  it('auto-repeat does not re-add a key after releaseAll (Space stop)', () => {
    const target = fakeTarget()
    const keys = new KeyboardControls(target)
    target.fire('keydown', { code: 'KeyW' })
    keys.releaseAll()
    target.fire('keydown', { code: 'KeyW', repeat: true })
    expect(keys.isDriving).toBe(false)
    target.fire('keydown', { code: 'KeyW' }) // fresh press
    expect(keys.isDriving).toBe(true)
  })
})

describe('Phase 3 key bindings', () => {
  it('Esc and X trigger the emergency stop; Space stays an ordinary stop', () => {
    const target = fakeTarget()
    const onAction = vi.fn()
    new KeyboardControls(target, { onAction })
    target.fire('keydown', { code: 'Escape' })
    target.fire('keydown', { code: 'KeyX' })
    target.fire('keydown', { code: 'Space' })
    target.fire('keydown', { code: 'KeyB' })
    expect(onAction.mock.calls).toEqual([['estop'], ['estop'], ['stop'], ['placeObstacle']])
  })

  it('has no keyboard shortcut that resets the emergency stop', async () => {
    const { KEY_ACTIONS } = await import('../../src/ui/Controls.js')
    expect(Object.values(KEY_ACTIONS)).not.toContain('resetEstop')
  })
})

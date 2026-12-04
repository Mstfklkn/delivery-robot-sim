import { describe, it, expect, vi } from 'vitest'
import { Logger, LOG_CATEGORIES } from '../../src/utils/Logger.js'

describe('Logger', () => {
  it('records entries with simulation timestamps from the injected clock', () => {
    let now = 1.5
    const logger = new Logger({ clock: () => now })
    logger.info(LOG_CATEGORIES.SYSTEM, 'started')
    now = 2.25
    logger.warn(LOG_CATEGORIES.SAFETY, 'careful', { distance: 12 })
    expect(logger.entries).toHaveLength(2)
    expect(logger.entries[0]).toMatchObject({ time: 1.5, level: 'info', category: 'system', message: 'started' })
    expect(logger.entries[1]).toMatchObject({ time: 2.25, level: 'warn', data: { distance: 12 } })
  })

  it('notifies subscribers and supports unsubscribe', () => {
    const logger = new Logger()
    const listener = vi.fn()
    const unsubscribe = logger.subscribe(listener)
    logger.info(LOG_CATEGORIES.SYSTEM, 'a')
    unsubscribe()
    logger.info(LOG_CATEGORIES.SYSTEM, 'b')
    expect(listener).toHaveBeenCalledTimes(1)
    expect(listener.mock.calls[0][0].message).toBe('a')
  })

  it('keeps only the newest entries up to capacity', () => {
    const logger = new Logger({ capacity: 3 })
    for (let i = 0; i < 5; i++) logger.info(LOG_CATEGORIES.SYSTEM, `m${i}`)
    expect(logger.entries.map((e) => e.message)).toEqual(['m2', 'm3', 'm4'])
  })

  it('isolates a throwing subscriber from the others', () => {
    const logger = new Logger()
    const good = vi.fn()
    logger.subscribe(() => { throw new Error('boom') })
    logger.subscribe(good)
    expect(() => logger.info(LOG_CATEGORIES.SYSTEM, 'x')).not.toThrow()
    expect(good).toHaveBeenCalled()
  })

  it('exposes immutable entries and supports clear()', () => {
    const logger = new Logger()
    logger.error(LOG_CATEGORIES.SYSTEM, 'bad')
    expect(Object.isFrozen(logger.entries[0])).toBe(true)
    logger.clear()
    expect(logger.entries).toEqual([])
  })

  it('rejects unknown levels', () => {
    const logger = new Logger()
    expect(() => logger.log('loud', LOG_CATEGORIES.SYSTEM, 'x')).toThrow(/level/)
  })
})

describe('Logger helpers', () => {
  it('supports debug entries and swapping the clock', () => {
    const logger = new Logger()
    logger.setClock(() => 42)
    const entry = logger.debug(LOG_CATEGORIES.MOTION, 'tick')
    expect(entry).toMatchObject({ time: 42, level: 'debug' })
  })
})

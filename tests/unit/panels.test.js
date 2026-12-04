import { describe, it, expect } from 'vitest'
import { readFileSync } from 'node:fs'
import { PANEL_HTML } from '../../src/ui/panels.js'

const dashboardSource = readFileSync(new URL('../../src/ui/Dashboard.js', import.meta.url), 'utf8')
const indexHtml = readFileSync(new URL('../../index.html', import.meta.url), 'utf8')
const commandsSource = readFileSync(new URL('../../src/app/commands.js', import.meta.url), 'utf8')

const bindsIn = (html) => new Set([...html.matchAll(/data-bind="([^"]+)"/g)].map((m) => m[1]))

describe('dashboard markup contract', () => {
  const available = new Set([...bindsIn(PANEL_HTML), ...bindsIn(indexHtml)])

  it('defines every binding the Dashboard writes to', () => {
    const literal = [...dashboardSource.matchAll(/this\.(?:set|setChip)\('([A-Za-z]+)'/g)].map((m) => m[1])
    const templated = ['left', 'right'].flatMap((side) =>
      [...dashboardSource.matchAll(/`\$\{side\}([A-Za-z]+)`/g)].map((m) => `${side}${m[1]}`))
    const used = [...literal, ...templated]
    expect(used.length).toBeGreaterThan(20)
    const missing = used.filter((key) => !available.has(key))
    expect(missing).toEqual([])
  })

  it('only uses commands that app/commands.js implements', () => {
    const commands = [...PANEL_HTML.matchAll(/data-command="([^"]+)"/g)].map((m) => m[1])
    expect(commands).toEqual(expect.arrayContaining(['autoOn', 'autoOff', 'reset', 'sensors', 'estop', 'resetEstop']))
    for (const command of commands) expect(commandsSource, command).toMatch(new RegExp(`\\b${command}: `))
  })

  it('offers both line-controller modes', () => {
    expect(PANEL_HTML).toContain('value="SIMPLE"')
    expect(PANEL_HTML).toContain('value="PID"')
  })
})

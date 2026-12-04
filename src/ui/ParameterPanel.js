/**
 * Slider controls for runtime parameters, generated from PARAM_SCHEMA (label, unit,
 * range, step, description). Values are validated by the owner (mergeConfig); on a
 * rejected value the panel snaps back to the current configuration.
 */
import { PARAM_SCHEMA } from '../utils/Constants.js'

/** Parameters exposed in the dashboard, in display order. */
export const DASHBOARD_PARAMS = Object.freeze([
  'lineBasePwm', 'lineSteerPwm', 'ldrThreshold', 'pidKp', 'pidKi', 'pidKd',
  'deliveryMarkerMs', 'ldrNoise', 'sensorSampleIntervalMs',
  'obstacleThresholdCm', 'obstacleClearCm', 'ultrasonicRangeCm', 'ultrasonicBeamHalfAngleDeg',
  'ultrasonicMountYawDeg', 'ultrasonicNoiseCm',
])

function decimals(step) {
  const text = String(step)
  return text.includes('.') ? text.split('.')[1].length : 0
}

export class ParameterPanel {
  /**
   * @param {HTMLElement} container
   * @param {(key: string, value: number) => void} onChange
   */
  constructor(container, onChange) {
    this.inputs = new Map()
    this.outputs = new Map()
    for (const key of DASHBOARD_PARAMS) {
      const spec = PARAM_SCHEMA[key]
      const row = document.createElement('label')
      row.className = 'param'
      row.title = spec.description
      const name = document.createElement('span')
      name.className = 'param__name'
      name.textContent = spec.label
      const value = document.createElement('span')
      value.className = 'param__value mono'
      const input = document.createElement('input')
      input.type = 'range'
      input.min = String(spec.min)
      input.max = String(spec.max)
      input.step = String(spec.step)
      input.dataset.param = key
      input.setAttribute('aria-label', spec.label)
      input.addEventListener('input', () => {
        this.showValue(key, Number(input.value))
        onChange(key, Number(input.value))
      })
      row.append(name, value, input)
      container.append(row)
      this.inputs.set(key, input)
      this.outputs.set(key, value)
    }
  }

  showValue(key, value) {
    const spec = PARAM_SCHEMA[key]
    this.outputs.get(key).textContent = `${value.toFixed(decimals(spec.step))} ${spec.unit}`
  }

  /** Synchronises every slider with the given configuration. */
  setValues(config) {
    for (const [key, input] of this.inputs) {
      if (Number(input.value) !== config[key]) input.value = String(config[key])
      this.showValue(key, config[key])
    }
  }
}

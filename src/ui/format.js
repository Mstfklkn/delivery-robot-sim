/** Display formatting helpers for the dashboard. */

export function formatNumber(value, digits = 2) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '—'
  const fixed = value.toFixed(digits)
  // Avoid "-0.00"
  return Number(fixed) === 0 ? (0).toFixed(digits) : fixed
}

export function formatSigned(value, digits = 2) {
  const text = formatNumber(value, digits)
  return value > 0 && text !== formatNumber(0, digits) ? `+${text}` : text
}

/** Simulation time as mm:ss.s */
export function formatSimTime(seconds) {
  if (!Number.isFinite(seconds) || seconds < 0) return '00:00.0'
  const minutes = Math.floor(seconds / 60)
  const rest = seconds - minutes * 60
  return `${String(minutes).padStart(2, '0')}:${rest.toFixed(1).padStart(4, '0')}`
}

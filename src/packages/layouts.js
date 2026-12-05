/**
 * Package layouts per scene (pure data, resolved against the compiled Track).
 *
 *   pickups:   station → slot where packages wait, as an arc length on a path. The slot is
 *              just beyond the station's marker pad, on the tape, so a robot that stopped on
 *              the pad only has to dock forward a few centimetres.
 *   dropZones: station → delivery surface (a marker pad, or a rectangle along a path) and
 *              the drop point the package centre is placed at (beyond the station, so the
 *              released package never straddles the station node).
 *   packages:  initial packages (restored by a scene reset).
 */
import { DEFAULT_PACKAGE } from './Package.js'

const PICKUP_PAD = 'pickup-pad'

export const NETWORK_PACKAGE_LAYOUT = Object.freeze({
  pickups: Object.freeze({ PICKUP: Object.freeze({ marker: PICKUP_PAD, offset: 0.12 }) }),
  dropZones: Object.freeze({
    DELIVERY: Object.freeze({ marker: 'delivery-pad', offset: 0.07 }),
    END: Object.freeze({ pathId: 'C', s: 2.765, length: 0.27, width: 0.12, offset: 0.15, station: 'END', label: 'END dock' }),
  }),
  packages: Object.freeze([
    Object.freeze({ id: 'PKG-1', label: 'Parcel 1', origin: 'PICKUP', destination: 'DELIVERY', ...DEFAULT_PACKAGE }),
  ]),
})

/** Scenes without a layout (the Phase 2 line route) simply have no packages. */
export const EMPTY_PACKAGE_LAYOUT = Object.freeze({ pickups: {}, dropZones: {}, packages: [] })

function stationOf(track, id) {
  const station = track.stations.find((st) => st.id === id)
  if (!station) throw new Error(`Package layout: unknown station "${id}"`)
  return station
}

function markerOf(track, id) {
  const marker = track.markers.find((m) => m.id === id)
  if (!marker) throw new Error(`Package layout: unknown marker "${id}"`)
  return marker
}

/**
 * Resolves a layout against a track: slot poses, zone rectangles and drop points in
 * ground-plane coordinates.
 */
export function resolveLayout(layout, track) {
  const pickups = Object.fromEntries(Object.entries(layout.pickups).map(([stationId, slot]) => {
    const station = stationOf(track, stationId)
    const pose = track.pathPose(station.pathId, station.s + slot.offset)
    return [stationId, Object.freeze({ stationId, x: pose.x, y: pose.y, theta: pose.theta })]
  }))
  const dropZones = Object.fromEntries(Object.entries(layout.dropZones).map(([stationId, zone]) => {
    const station = stationOf(track, stationId)
    let rect
    if (zone.marker) {
      const m = markerOf(track, zone.marker)
      rect = { x: m.x, y: m.y, theta: m.theta, length: m.length, width: m.width }
    } else {
      const p = track.pathPose(zone.pathId, zone.s)
      rect = { x: p.x, y: p.y, theta: p.theta, length: zone.length, width: zone.width }
    }
    const drop = track.pathPose(station.pathId, station.s + zone.offset)
    return [stationId, Object.freeze({ stationId, label: zone.label ?? stationId, ...rect, drop: Object.freeze({ x: drop.x, y: drop.y }) })]
  }))
  const packages = layout.packages.map((def) => {
    const slot = pickups[def.origin]
    if (!slot) throw new Error(`Package layout: package ${def.id} waits at "${def.origin}", which has no pickup slot`)
    return Object.freeze({ ...def, x: slot.x, y: slot.y, theta: slot.theta })
  })
  return Object.freeze({ pickups: Object.freeze(pickups), dropZones: Object.freeze(dropZones), packages: Object.freeze(packages) })
}

/** Is the whole package footprint inside the zone rectangle? */
export function packageInsideZone(pose, pkg, zone) {
  const c = Math.cos(zone.theta)
  const s = Math.sin(zone.theta)
  const pc = Math.cos(pose.theta)
  const ps = Math.sin(pose.theta)
  for (const [u, v] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const x = pose.x + (u * pkg.length * pc - v * pkg.width * ps) / 2 - zone.x
    const y = pose.y + (u * pkg.length * ps + v * pkg.width * pc) / 2 - zone.y
    const along = x * c + y * s
    const across = -x * s + y * c
    if (Math.abs(along) > zone.length / 2 + 1e-9 || Math.abs(across) > zone.width / 2 + 1e-9) return false
  }
  return true
}

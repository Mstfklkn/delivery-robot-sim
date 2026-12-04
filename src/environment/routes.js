/**
 * Track route definitions (pure data, compiled by buildTrack()).
 *
 * New routes can be added here without touching the robot controller: the line follower
 * only ever sees LDR readings, and the start pose comes from the route's 'start' station.
 */
import { ENVIRONMENT } from '../utils/Constants.js'

/**
 * Initial warehouse route (coordinates in metres, ground plane):
 *   START → straight → left curve → straight → right curve → straight (crossing an
 *   intersection) → left/right S-curve → straight → DELIVERY marker → END
 */
export const DEFAULT_ROUTE = Object.freeze({
  id: 'warehouse-route-1',
  name: 'Warehouse route 1',
  lineWidth: 0.02, // 20 mm black tape (≈ 19 mm electrical tape)
  mat: ENVIRONMENT.workArea, // white floor covering the robot work cell
  paths: [
    {
      id: 'main',
      start: { x: -2.2, y: -1.2, theta: 0 },
      commands: [
        { type: 'straight', length: 1.1 },
        { type: 'left', radius: 0.45, angle: 90 },
        { type: 'straight', length: 0.35 },
        { type: 'right', radius: 0.45, angle: 90 },
        { type: 'straight', length: 0.6 }, // crosses the 'cross' path at x = 0.1
        { type: 'left', radius: 0.5, angle: 90 },
        { type: 'right', radius: 0.5, angle: 90 },
        { type: 'straight', length: 0.9 }, // delivery marker, then the final destination
      ],
    },
    {
      // Perpendicular service line forming a four-way intersection with 'main'
      id: 'cross',
      start: { x: 0.1, y: -0.35, theta: Math.PI / 2 },
      commands: [{ type: 'straight', length: 0.8 }],
    },
  ],
  markers: [
    // 300 mm long: both LDRs stay black ≥ 600 ms up to 0.5 m/s (the default top speed is 0.3 m/s)
    { id: 'delivery', type: 'delivery', pathId: 'main', s: 5.435, length: 0.3, width: 0.1, label: 'DELIVERY' },
  ],
  stations: [
    { id: 'start', type: 'start', pathId: 'main', s: 0.1, label: 'START' },
    { id: 'end', type: 'end', pathId: 'main', s: 5.88, label: 'END' },
  ],
})

export const ROUTES = Object.freeze({ [DEFAULT_ROUTE.id]: DEFAULT_ROUTE })

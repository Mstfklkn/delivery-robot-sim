/**
 * Track route definitions (pure data, compiled by buildTrack()).
 *
 * New routes can be added here without touching the robot controller: the line follower
 * only ever sees LDR readings, and the start pose comes from the route's 'start' station.
 */
import { ENVIRONMENT } from '../utils/Constants.js'
import { NETWORK_PACKAGE_LAYOUT, EMPTY_PACKAGE_LAYOUT } from '../packages/layouts.js'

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

/**
 * Obstacles in the default work cell (see ObstacleField for the format).
 * Static props stand ≥ 0.2 m clear of the tape; the service cart shuttles along the
 * cross aisle (x = 0.1) and crosses the main line just as the robot arrives there, so the
 * robot has to stop, wait for it to pass, and resume.
 */
export const DEFAULT_OBSTACLES = Object.freeze([
  { id: 'pallet', type: 'box', kind: 'pallet', label: 'Pallet', x: -1.75, y: -0.05, theta: 0.1, length: 0.4, width: 0.3, height: 0.14 },
  { id: 'bollard-1', type: 'cylinder', kind: 'bollard', label: 'Bollard', x: 0.45, y: -0.45, radius: 0.05, height: 0.3 },
  { id: 'bollard-2', type: 'cylinder', kind: 'bollard', label: 'Bollard', x: -0.25, y: 0.45, radius: 0.05, height: 0.3 },
  { id: 'boxes', type: 'box', kind: 'crate', label: 'Crates', x: 1.8, y: 0.6, theta: -0.2, length: 0.3, width: 0.3, height: 0.35 },
  {
    id: 'cart', type: 'box', kind: 'cart', label: 'Service cart',
    x: 0.1, y: -0.75, length: 0.25, width: 0.3, height: 0.4,
    // Pushed at walking pace: it reaches the main line ≈ 16 s after start, as the robot arrives
    motion: { path: [{ x: 0.1, y: -0.75 }, { x: 0.1, y: 0.85 }], speed: 0.05, pauseMs: 2000 },
  },
])

/**
 * Warehouse network (Phase 4): a small aisle grid for graph navigation.
 *
 *   y= 1.0          ┌C(dead end)──X────[DELIVERY]────T────[END]─┐ (dead end)
 *                   │             │                  │
 *   y= 0.0      ╭───────[PICKUP]──X(4-way)───────────T (B ends on F)
 *               │B                │D                 │F
 *   y=-1.0 ─[START]─T─────────────T──────────────────T────────── (dead end)
 *          x=-2.3  -1.5          0.3                1.6       2.3
 *
 * Contains four-way and T junctions, a smooth corner (B), two dead ends and alternative
 * routes, so blocked aisles can be bypassed. Node positions are derived from this geometry
 * automatically (navigation/NavigationGraph.js).
 */
const PICKUP_S = 0.75 + 0.25 * (Math.PI / 2) + 0.65 // B: straight, corner arc, straight to x = -0.6

export const WAREHOUSE_NETWORK = Object.freeze({
  id: 'warehouse-network',
  name: 'Warehouse network',
  lineWidth: 0.02,
  mat: ENVIRONMENT.workArea,
  paths: [
    { id: 'A', start: { x: -2.3, y: -1.0, theta: 0 }, commands: [{ type: 'straight', length: 4.6 }] },
    {
      id: 'B',
      start: { x: -1.5, y: -1.0, theta: Math.PI / 2 },
      commands: [
        { type: 'straight', length: 0.75 },
        { type: 'right', radius: 0.25, angle: 90 },
        { type: 'straight', length: 2.85 },
      ],
    },
    { id: 'C', start: { x: -0.6, y: 1.0, theta: 0 }, commands: [{ type: 'straight', length: 2.9 }] },
    { id: 'D', start: { x: 0.3, y: -1.0, theta: Math.PI / 2 }, commands: [{ type: 'straight', length: 2.0 }] },
    { id: 'F', start: { x: 1.6, y: -1.0, theta: Math.PI / 2 }, commands: [{ type: 'straight', length: 2.0 }] },
  ],
  markers: [
    { id: 'pickup-pad', type: 'pickup', pathId: 'B', s: PICKUP_S, length: 0.3, width: 0.1, label: 'PICKUP' },
    { id: 'delivery-pad', type: 'delivery', pathId: 'C', s: 1.55, length: 0.3, width: 0.1, label: 'DELIVERY' },
  ],
  stations: [
    { id: 'START', type: 'start', pathId: 'A', s: 0.2, label: 'START' },
    { id: 'PICKUP', type: 'pickup', pathId: 'B', s: PICKUP_S, label: 'PICKUP', marker: 'pickup-pad' },
    { id: 'DELIVERY', type: 'delivery', pathId: 'C', s: 1.55, label: 'DELIVERY', marker: 'delivery-pad' },
    { id: 'END', type: 'end', pathId: 'C', s: 2.7, label: 'END' },
  ],
})

/** Static props in the network scene, all ≥ 0.25 m clear of the tape (no moving cart). */
export const NETWORK_OBSTACLES = Object.freeze([
  { id: 'pallet', type: 'box', kind: 'pallet', label: 'Pallet', x: -2.0, y: 0.45, theta: 0.15, length: 0.4, width: 0.3, height: 0.14 },
  { id: 'crates', type: 'box', kind: 'crate', label: 'Crates', x: -0.55, y: -0.5, theta: -0.2, length: 0.3, width: 0.3, height: 0.35 },
  { id: 'bollard-1', type: 'cylinder', kind: 'bollard', label: 'Bollard', x: 0.95, y: -0.5, radius: 0.05, height: 0.3 },
  { id: 'bollard-2', type: 'cylinder', kind: 'bollard', label: 'Bollard', x: 2.0, y: 0.5, radius: 0.05, height: 0.3 },
])

/**
 * Selectable scenes: the Phase 2 line route (default) and the Phase 4 network, which also
 * carries the Phase 5 package layout (a parcel waiting at PICKUP for DELIVERY).
 */
export const SCENES = Object.freeze({
  line: Object.freeze({
    id: 'line', label: 'Line route', route: DEFAULT_ROUTE, obstacles: DEFAULT_OBSTACLES,
    mission: Object.freeze(['start', 'delivery', 'end']), packages: EMPTY_PACKAGE_LAYOUT,
  }),
  network: Object.freeze({
    id: 'network', label: 'Warehouse network', route: WAREHOUSE_NETWORK, obstacles: NETWORK_OBSTACLES,
    mission: Object.freeze(['START', 'PICKUP', 'DELIVERY', 'END']), packages: NETWORK_PACKAGE_LAYOUT,
  }),
})

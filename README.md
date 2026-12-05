# ADR-1 · Autonomous Delivery Robot Simulator

Interactive 3D simulation of a differential-drive delivery robot (Three.js + Vite), built to
mirror an Arduino/Tinkercad robot: two LDR line sensors, an HC-SR04 ultrasonic sensor, an
L293D-driven pair of TT gear motors and an SG90 servo gripper.

```bash
npm install
npm run dev          # http://localhost:5173
npm test             # unit + integration tests (Vitest)
npm run test:coverage
npm run test:e2e     # Playwright browser tests (first run: npx playwright install chromium)
npm run build
```

## Status

| Phase | Scope | State |
|---|---|---|
| 1 | Vite/Three.js, warehouse, robot model, differential drive, keyboard | **done** |
| 2 | Track geometry, virtual LDRs, line following, marker detection | **done** |
| 3 | HC-SR04 ray casting, obstacles, obstacle stop/resume, safety arbitration, emergency stop | **done** |
| 4 | Graph navigation: junction decisions, route planning, re-routing, dead ends, missions | **done** |
| 4b | Gripper package pickup/release | planned for Phase 5 (servo + jaws already animate) |
| 5 | State machine (IDLE … COMPLETE) | planned |
| 6 | Full dashboard & telemetry | partial (status, safety, line following, LDRs, motors, gripper, parameters, log) |
| 7 | Mission scenario tests | planned |
| 8 | Arduino adapter (`S:` `E:` `D:` `H` protocol) | planned |

## Controls

| Key | Action | Key | Action |
|---|---|---|---|
| `W` / `↑` | forward | `S` / `↓` | reverse |
| `A` / `←` | turn left (pivot, or arc while driving) | `D` / `→` | turn right |
| `L` | start / stop line following | `Space` | ordinary stop (not latched; leaves AUTONOMOUS) |
| **`Esc` / `X`** | **EMERGENCY STOP (latched)** | `B` | place a test obstacle 45 cm ahead |
| `G` | gripper open/close | `R` | reset to the START station (does not clear an E-stop) |
| `P` | pause / resume | `V` | sensor visuals (LDR spots, ultrasonic cone + echo ray) |
| `C` | camera: follow → free → chase → top | | |

There is deliberately **no keyboard shortcut to reset the emergency stop**: use
"Reset E-stop…" in the Safety panel and confirm the dialog.

## Safety architecture (Phase 3)

Every motor command takes one path — `ControlArbiter.submit()` — and nothing else writes to
the motors (a test scans the source to enforce it). Priority, highest first:

| # | Layer | Blocks | Released by |
|---|---|---|---|
| 1 | **Emergency stop** (`safety/EmergencyStopController.js`) | every non-zero command from every source | explicit, confirmed reset only — and then each source must send a neutral command (or be re-selected) before it can drive |
| 2 | **Obstacle safety** (`safety/ObstacleSafetyController.js`) | every non-zero command while `INITIALIZING`, `OBSTACLE_STOP` or `SENSOR_FAULT` | automatically, after `obstacleClearSamples` consecutive valid clear readings |
| 3 | **Control source** (`robot/ControlArbiter.js`) | commands from any source except the owner: `MANUAL`, `AUTONOMOUS` or `ARDUINO` | a mode change (motors stop first) |
| 4 | **Motor controller** (`robot/Motors.js`) | — | — |

A lower layer can never override a higher stop. The owner's last request is re-checked every
120 Hz step, so a new stop takes effect immediately. While the E-stop is latched only
`MANUAL` may be selected; activating it also stops the line follower, and resetting it
restarts nothing.

**Obstacle stop / resume** (defaults): an echo at **≤ 15 cm → `OBSTACLE_STOP`**; between 15 and
20 cm the state is kept (hysteresis); **≥ 20 cm or no echo** counts as one clear confirmation,
and 3 consecutive confirmations release the stop. `INVALID` and `FAULT` readings reset the count
and are never treated as a clear path; they feed a leaky fault score (+1 per bad reading,
−0.5 per good one, capped) that raises `SENSOR_FAULT` at 2 — so intermittent faults are caught
too, while a single glitch is forgiven. An echo inside
the 2 cm blind zone stops immediately. At start-up motion is blocked (`INITIALIZING`) until the
sensor has confirmed a clear path. The obstacle stop applies to manual, autonomous and Arduino
control alike, and blocks reverse too.

**Line-follower states**: `OBSTACLE_WAIT` / `SENSOR_FAULT` hold the robot with the line-following
context preserved (FOLLOWING or SEARCHING, controller mode, timers frozen); when the path clears it
resumes only if `AUTONOMOUS` is still selected. Allowed transitions are listed in
`FOLLOWER_TRANSITIONS` (`robot/LineFollower.js`); any other transition throws.

**HC-SR04 model** (`sensors/Ultrasonic.js`): transducer face 0.145 m ahead of the axle,
0.082 m above the floor, aimed `ultrasonicMountYawDeg` off the heading. Each measurement
(every `ultrasonicIntervalMs`, 60 ms) casts a fan of horizontal rays 1° apart across
± `ultrasonicBeamHalfAngleDeg` (15°) against the obstacle geometry; an obstacle counts only where
its height reaches into the cone at that distance. The nearest echo within `ultrasonicRangeCm`
is reported with status `VALID`, `NO_ECHO`, `INVALID` (blind zone / impossible value) or `FAULT`
(injected sensor failure). The robot is not part of the obstacle geometry, so it can never echo
itself; invisible obstacles are ignored. Optional seeded noise (`ultrasonicNoiseCm`, off).

**Obstacles** (`environment/ObstacleField.js`, `DEFAULT_OBSTACLES` in `routes.js`): boxes and
cylinders standing on the floor, including a service cart that crosses the main line at walking
pace and makes the robot wait. The 3D meshes are built from the same shapes, and a test checks
that Three.js ray casts against them agree with the sensor's own calculation. Moving
obstacles wait rather than drive into the robot (and may always move away from it). The robot
itself has a collision footprint: a step that would create contact, or deepen an existing
contact, is rejected and the wheels stall — so it can never be driven through an obstacle, even
one its forward-facing sensor cannot see.

**Configuration interlocks** (`validateRelations`): `ultrasonicRangeCm` must exceed
`obstacleClearCm` (otherwise an obstacle inside the stop zone would read "no echo"), and
`obstacleThresholdCm` must be at least `requiredStopDistanceCm()` = braking distance at
`maxSpeed` (v²/2·deceleration) + travel during one ultrasonic cycle + the 8.3 cm jaw overhang
(13.9 cm with the defaults). Unsafe combinations are rejected and the slider snaps back.

**Arduino** (`hardware/ArduinoControlSource.js`): an interface only. Future serial or bridge
input must enter through it, so it is subject to the same ownership and safety rules; no serial
communication is implemented. A command watchdog drops a held ARDUINO command after 300 ms
without an update, so a dead link cannot keep the motors running.

Mouse: drag to orbit, scroll to zoom, right-drag to pan (follow/free camera).

## Autonomous navigation (Phase 4)

Two scenes: the Phase 2 **line route** (default) and the **warehouse network**
(`?scene=network`, or the *Scene* selector in the Navigation panel), an aisle grid with
four-way crossings, T-junctions, a curved corner, two dead ends and START / PICKUP /
DELIVERY / END stations.

```
src/navigation/
  NavigationGraph.js     graph built from the track geometry; turn classification; expected LDR signatures
  PathPlanner.js         Dijkstra / A* over (node, arrival edge) states with turn costs
  IntersectionDetector.js LDR pulse patterns: BOTH, LEFT, RIGHT, LINE_END
  Odometry.js            wheel-rotation odometry (distance, heading)
  ManeuverExecutor.js    approach (forward/back onto a node) and pivot-until-line turns
  NavigationController.js route execution, localisation, stand-off, re-planning, recovery
  RecoveryController.js  recovery bookkeeping and timeout
  MissionManager.js      START → PICKUP → DELIVERY → END legs with station dwell
  NavigationSystem.js    wiring: graph + controller + mission, plugged into LineFollowingSystem
```

**Graph.** `buildNavigationGraph(track)` scans every pair of paths for crossings and T-joins
(1 cm sampling refined by ternary search), adds path ends and stations (marker pads without a
station become station nodes too), and merges events closer than 2 cm into nodes. Nodes are
classified by their branches: `FOUR_WAY`, `T_JUNCTION`, `CORNER`, `PASS`, `DEAD_END`,
`STATION`. Edges are the stretches of tape between consecutive nodes, in both directions, with
arc length and departure/arrival headings. Because the graph comes from the same compiled
track the sensors and renderer use, the map cannot disagree with the tape.

**Planning.** `planRoute()` searches states *(node, edge used to arrive)*, so the cost of a
turn depends on the direction of travel: cost = Σ length + 0.3 m per 90° turn + 0.8 m per
U-turn. Dijkstra by default; A* with the straight-line heuristic gives the same optimum
(tested on every station pair). It can start at a node with a heading or part-way along an
edge (continue, or U-turn back), skips unavailable edges, and returns `null` when the target is
unreachable.

**Execution.** The controller tells the existing line follower what to do and never drives
the motors itself: every command still goes through the `ControlArbiter` and the Phase 3
safety layers.
- **Along an edge** it fuses wheel odometry with LDR observations. The map predicts where the
  next node is and what the sensors will see there: a bar under both sensors, a one-sided
  branch, the end of the line, or a marker. An observation inside a small window around the
  prediction confirms the node and re-anchors odometry. Missing a mandatory observation is
  reported as a deviation.
- **At a node** it goes straight on (keeps following), or, for LEFT / RIGHT / U-turn, drives
  the axle onto the node and then pivots until the leading LDR crosses the new line. The robot
  is never teleported.
- **Obstacles on the route.** An obstacle on the route within the stand-off distance (30 cm,
  always beyond the safety layer's resume distance) makes it stop and wait (`BLOCKED`). If the
  obstacle is still there after `navBlockTimeoutMs`, the segment is marked unavailable and the
  route is recalculated — but only if an alternative exists; otherwise the robot keeps waiting
  (a cart crossing the only aisle is waited out, not abandoned). Turning back is a U-turn, or
  backing onto the node it just left.
- **Obstacles beyond a junction where it turns.** Judged from the echo's hit point: an obstacle
  straight ahead past the node (within the robot's width) that driving onto the node would bring
  inside the stop distance makes it turn on an arc of radius `ldrForwardOffset` instead (the arc
  ends with the axle on the new branch). If even the arc would come too close, it stops before
  the junction and waits, failing with a clear reason after `navRecoveryTimeoutMs`. It never
  drives into the safety stop.
- **Safety stops.** If an obstacle still comes closer than the safety stop distance, the Phase 3
  safety layer holds the robot as before. Only an obstacle stop on the route counts toward the
  blocked timeout; a sensor fault just pauses navigation. Separate holds do not add up. A hold
  in the middle of a junction manoeuvre is bounded by `navRecoveryTimeoutMs`.
- **Broken line.** If the tape ends where the map has a segment, that segment is marked
  unavailable, the robot turns back, and the route is recalculated. A recovery must reach a
  known node within `navRecoveryTimeoutMs`, otherwise navigation fails.
- **Dead ends.** They can be targets: the end of the tape confirms arrival, and the next leg
  starts with a U-turn.

**Missions.** `MissionManager` runs the scene's station list (network: START → PICKUP →
DELIVERY → END) leg by leg with a dwell at intermediate stations; package handling itself is
Phase 5. The Space stop, the E-stop or any change of control source halts navigation and
aborts the mission. Nothing restarts by itself; *Restart* re-localises from the current pose
and starts again.

**Dashboard / 3D.** The Navigation panel shows the scene, destination, mission and its progress,
navigation status and reason, planned route, current segment, next decision, the expected
sensor observation, recovery status, blocked segments and the last recalculation. In 3D, node
rings are coloured by type (green station, blue four-way, amber T, red dead end), the
remaining route is a blue band over the tape and blocked segments are red.

**Tinkercad.** See [`docs/TINKERCAD_AUTONOMY_ROADMAP.md`](docs/TINKERCAD_AUTONOMY_ROADMAP.md)
for how these capabilities map onto the two-Arduino hardware, and what Tinkercad cannot
reproduce. The Tinkercad project itself was not changed.

## Physics model

Pose `(x, y, θ)` is the midpoint of the drive axle (the centre of rotation):

```
v = (vRight + vLeft) / 2        ω = (vRight − vLeft) / wheelBase
```

* Integrated with the **exact circular-arc solution** at a fixed **120 Hz** step
  (`Simulation.js`), so results do not depend on the display frame rate.
* Motors take Arduino-style signed PWM (−255…255). Wheel speed slews toward
  `pwm/255 · maxSpeed` with separate acceleration/deceleration limits (`Motors.js`).
* Controllers only ever set motor PWM. Nothing moves the robot except the kinematic model.

**Coordinates:** physics uses the math convention (x right, y up, θ CCW). Three.js world
= `(x, height, −y)`, `rotation.y = θ`, robot local `+X` = forward, `−Z` = left
(`src/render/coords.js`). Units are SI (metres, seconds, radians).

## Track, sensors and line following (Phase 2)

**Track** (`environment/TrackGeometry.js`, `routes.js`): a route is data — paths built from
`straight`, `left`/`right` (radius, angle) and `gap` commands, plus rectangular markers and
named stations. Paths may cross (intersections) and gaps create disconnected segments.
`buildTrack()` compiles it once; the **same compiled segments** drive both the renderer
(`TrackMesh.js`) and the sensors, and a test checks every rendered tape triangle is
detected as black. Default route: START → straight → left curve → straight → right curve
→ straight across a 4-way intersection → S-curve → DELIVERY marker → END.

**LDR sensors** (`sensors/LDR.js`): each sensing point is fixed to the chassis
(`ldrForwardOffset`, `ldrLeftOffset`, `ldrRightOffset`) and transformed by the robot pose.
A reading averages the real floor reflectance over a 10 mm-radius field of view
(48 area samples) → ADC 0–1023: white mat ≈ 920, black tape ≈ 90, concrete ≈ 550.
`black = raw < ldrThreshold`. Optional Gaussian noise (`ldrNoise`, seeded, off by default).
The sensors straddle a 20 mm line, so a centred robot reads WHITE/WHITE, but each reading
dips (≈ 760) because the line edge is in the field of view — that analog dip is how the
controller knows the line is still there (`linePresenceLevel`). Uniformly grey readings on
both sensors (concrete off the mat) are not a line edge, so leaving the mat correctly
triggers line loss → search → `FAILED` stop (`isLineInView`).

**Line follower** (`robot/LineFollower.js`), sampled every `sensorSampleIntervalMs`:

* `SIMPLE` (default): left black → steer left, right black → steer right, else straight;
  steering = ±`lineSteerPwm` around `lineBasePwm`.
* `PID`: error `(right − left)/(white − black)`, steer = Kp·e + Ki·∫e + Kd·ė.
* Line out of view for `lineLossMs` → `SEARCHING`: pivot toward the side it was last seen;
  re-acquired → `FOLLOWING`; not found within `lineSearchTimeoutMs` → `FAILED` (stopped).

Sensors are sampled on a fixed schedule (20 ms → exactly 50 Hz on average at the 120 Hz
physics step); controllers get the real elapsed time between samples.

**Delivery marker** (`sensors/MarkerDetector.js`): while line following, both LDRs black for
`deliveryMarkerMs` (600 ms) → one event, re-armed only after leaving the marker for 200 ms.
Phase 2 stops the robot on the marker (`AT_MARKER`); the full DELIVERY sequence belongs to
Phase 5. Changing the controller mode never restarts a stopped robot.

Measured on the default route (headless, 120 Hz): SIMPLE reaches the marker in 30.4 s with
max sensor-to-line error 6.1 mm; PID in 30.8 s with 3.1 mm; at full PWM, PID takes 19.8 s
(7.9 mm) and SIMPLE 32.2 s (38.6 mm), all without losing the line.

## Parameters (`src/utils/Constants.js → PARAM_SCHEMA`)

| Key | Default | Range | Meaning |
|---|---|---|---|
| `maxSpeed` | 0.30 m/s | 0.05–1.0 | wheel surface speed at PWM 255 |
| `motorAcceleration` | 0.6 m/s² | 0.05–50 | speed-up rate |
| `motorDeceleration` | 1.2 m/s² | 0.05–50 | slow-down rate |
| `wheelBase` | 0.14 m | 0.06–0.4 | wheel contact spacing |
| `wheelRadius` | 0.033 m | 0.01–0.1 | 66 mm TT wheel |
| `manualDrivePwm` / `manualTurnPwm` / `manualPivotPwm` | 200 / 80 / 140 | 0–255 | teleop duties |
| `ldrThreshold` | 500 | 0–1023 | readings below this are black |
| `ldrForwardOffset` | 0.125 m | 0.05–0.2 | sensing points ahead of the axle |
| `ldrLeftOffset` / `ldrRightOffset` | 0.015 m | 0.010–0.018 | sensing points left/right of centre (keeps a 20 mm line between yet in view) |
| `ldrNoise` | 0 | 0–100 | Gaussian noise σ (ADC counts) |
| `linePresenceLevel` | 870 | 1–1023 | line "in view" if either reading is below (must exceed threshold) |
| `lineBasePwm` / `lineSteerPwm` | 150 / 110 | 0–255 | line-follow speed / SIMPLE steering strength |
| `lineSearchPwm` | 100 | 40–255 | pivot duty while searching |
| `lineLossMs` / `lineSearchTimeoutMs` | 300 / 5000 ms | | loss delay (bridges gaps) / give-up time |
| `pidKp` / `pidKi` / `pidKd` | 260 / 0 / 12 | | PID gains (PWM per unit error) |
| `obstacleThresholdCm` | 15 cm | 2–100 | stop distance |
| `obstacleClearCm` | 20 cm | 3–150 | resume distance (hysteresis) |
| `ultrasonicRangeCm` | 200 cm | 20–400 | max echo distance |
| `sensorSampleIntervalMs` | 20 ms | 5–500 | sensor sampling period |
| `deliveryMarkerMs` | 600 ms | 100–3000 | both-black dwell for a delivery marker |
| `gripperOpenDeg` / `gripperClosedDeg` | 25° / 90° | 0–180 | servo positions |
| `servoSpeedDegPerSec` | 150 °/s | 30–1000 | servo slew rate |

| `ultrasonicBeamHalfAngleDeg` | 15° | 2–30 | half-angle of the detection cone |
| `ultrasonicMountYawDeg` | 0° | −45–45 | sensor aim relative to the heading |
| `ultrasonicIntervalMs` | 60 ms | 20–200 | measurement cycle |
| `ultrasonicNoiseCm` | 0 | 0–5 | Gaussian distance noise σ |
| `obstacleClearSamples` | 3 | 1–10 | valid clear readings needed to release an obstacle stop |
| `sensorFaultSamples` | 2 | 1–10 | invalid/failed readings that raise `SENSOR_FAULT` |
| `navStandoffCm` | 30 cm | 21–100 | navigation stops this far from an obstacle on its route (at least resume distance + 5) |
| `navBlockTimeoutMs` | 8000 ms | 1000–60000 | blocked this long → segment unavailable, re-plan |
| `navTurnPwm` | 110 | 60–255 | pivot duty for junction turns and U-turns |
| `navStationDwellMs` | 1500 ms | 0–10000 | mission pause at intermediate stations |
| `navRecoveryTimeoutMs` | 20000 ms | 2000–60000 | recovery must reach a known node within this time |

All values are validated (`validateParam`, `mergeConfig`, plus cross-field checks such as
`obstacleClearCm > obstacleThresholdCm` and `linePresenceLevel > ldrThreshold`); the config
object is frozen.

## Architecture

```
src/
  main.js                 rendering, input and dashboard wiring + render loop
  app/commands.js         operator commands (stop, E-stop, reset, obstacles, …)
  simulation/World.js     builds the headless world + explicit hook order (also used by tests)
  safety/                 SafetySystem, EmergencyStopController, ObstacleSafetyController
  hardware/               ArduinoControlSource (interface only)
  simulation/Physics.js   pure kinematics            Simulation.js  fixed-step loop + step hooks
  robot/Robot.js          headless physical state     Motors.js      DC motor + L293D driver
  robot/Gripper.js        servo + jaw linkage         RobotController.js  control policies
  robot/RobotModel.js     Three.js meshes (view only) parts.js       component builders
  robot/LineFollower.js   SIMPLE/PID controller       ControlArbiter.js  motor ownership
  simulation/LineFollowingSystem.js  sensor sampling + marker + follower (step hook)
  sensors/                LDR, MarkerDetector, Ultrasonic (HC-SR04)
  environment/            TrackGeometry, routes, TrackMesh, ObstacleField, ObstacleMeshes, Warehouse, textures
  simulation/geometry2d.js  allocation-free ray / box / circle intersection tests
  render/                 SceneRenderer, EchoVisual, coords, indicator colours
  ui/                     Dashboard, panels, ParameterPanel, Controls, Telemetry, format
  utils/                  Constants (config schema), Logger (sim-time event log)
```

Physics, track, sensors and controllers run headless in Node (that's how the tests run);
rendering reads state and never writes it back.

## Known limitations

* SIMPLE (on/off) steering swings wider at high base speed (38 mm peak error at PWM 255);
  PID is recommended above ≈ PWM 200.
* The line follower can only see what is within ~35 mm of the sensors; a robot placed
  parallel to but beside the line drives straight (as a real two-LDR robot would).
* The 300 mm delivery marker satisfies the 600 ms rule only up to ≈ 0.5 m/s; with
  `maxSpeed` raised further, lengthen the marker or shorten `deliveryMarkerMs`.
* Following at a very low base speed (≲ PWM 30) can keep both sensors black on the
  intersection for ≥ 600 ms and count it as a marker — inherent to the 600 ms rule.
* An `ldrThreshold` above ≈ 550 makes concrete read black; keep the threshold below the
  floor reading when the robot can leave the mat. In autonomous mode leaving the mat stops
  the robot (line lost → FAILED). **There is no work-cell boundary interlock yet** (it was
  mentioned for Phase 3 but is not part of the Phase 3 spec): a manually driven robot can
  leave the mat; only obstacles stop it.
* The obstacle stop blocks *all* motion, including reverse. A manually driven robot stopped
  in front of a static obstacle stays there until the obstacle is removed or the robot is
  reset (R).
* The ultrasonic beam is a horizontal ray fan (1° apart, ≤ 3.5 cm gap at 2 m) with a vertical
  cone check — no reflections, angle-of-incidence losses or cross-talk. Very thin objects
  between rays at long range may be missed.
* Stopping position depends on speed: at the default line-following speed the robot stops
  ≈ 12–14 cm from the obstacle. The stop-distance interlock assumes head-on approach at
  `maxSpeed`; an obstacle entering the beam from the side (e.g. the cart) can appear closer
  than that, in which case the collision constraint is the last line of defence.
* The collision constraint stops the robot instantly (no impact dynamics or bounce).
* The ARDUINO source is an interface only (no serial transport).
* Navigation relies on wheel odometry (perfect in the simulation: no wheel slip). One-sided
  side-branch pulses are only trusted within ±5 cm of the predicted node; otherwise such nodes
  are passed by odometry alone. The real robot's TT motors have no encoders (see the Tinkercad
  roadmap).
* Start-up localisation (and *Restart*) uses the robot's known pose, like an operator placing
  it on the track; while navigating, only odometry and the sensors are used.
* Segments marked unavailable stay so for the rest of that navigation or mission. A new
  operator command (*Navigate*, *Start mission*, *Restart*) or *Clear blocked* makes them
  available again; there is no time-based expiry. A planned U-turn is executed only when the
  safety layer allows motion.
* An obstacle within about 21 cm beyond a junction where the robot must turn cannot be passed
  safely (neither a pivot nor an arc turn keeps the stop distance); the robot waits and then
  fails with "junction obstructed".
* Junction turns assume roughly perpendicular branches; very acute branches are not supported.
* Sensor offsets and the presence logic assume the 20 mm tape of the default route.

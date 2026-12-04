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
| 3 | Ultrasonic raycasting, obstacles, stop/resume | planned |
| 4 | Gripper package pickup/release | planned (servo + jaws already animate) |
| 5 | State machine (IDLE … COMPLETE) | planned |
| 6 | Full dashboard & telemetry | partial (status, line following, LDRs, motors, gripper, parameters, log) |
| 7 | Mission scenario tests | planned |
| 8 | Arduino adapter (`S:` `E:` `D:` `H` protocol) | planned |

## Controls

| Key | Action | Key | Action |
|---|---|---|---|
| `W` / `↑` | forward | `S` / `↓` | reverse |
| `A` / `←` | turn left (pivot, or arc while driving) | `D` / `→` | turn right |
| `L` | start / stop line following | `Space` | stop (also leaves AUTO) |
| `G` | gripper open/close | `R` | reset to the START station |
| `P` | pause / resume | `V` | sensor visuals (LDR spots + ultrasonic cone) |
| `C` | camera: follow → free → chase → top | | |

**Control modes.** Exactly one source owns the motors (`ControlArbiter`): `MANUAL`
(keyboard) or `AUTO` (line follower). Commands from the other source are rejected, so the
two can never fight; every mode change stops the motors first. Drive keys pressed in AUTO
are ignored with a log warning — press `Space` or `L` to take over. This is a basic
arbitration layer, not the final safety architecture: obstacle interlocks and a latched
emergency stop arrive with the Phase 3 safety supervisor.

Mouse: drag to orbit, scroll to zoom, right-drag to pan (follow/free camera).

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

All values are validated (`validateParam`, `mergeConfig`, plus cross-field checks such as
`obstacleClearCm > obstacleThresholdCm` and `linePresenceLevel > ldrThreshold`); the config
object is frozen. Obstacle and ultrasonic parameters are consumed from Phase 3.

## Architecture

```
src/
  main.js                 wiring + render loop
  simulation/Physics.js   pure kinematics            Simulation.js  fixed-step loop + step hooks
  robot/Robot.js          headless physical state     Motors.js      DC motor + L293D driver
  robot/Gripper.js        servo + jaw linkage         RobotController.js  control policies
  robot/RobotModel.js     Three.js meshes (view only) parts.js       component builders
  robot/LineFollower.js   SIMPLE/PID controller       ControlArbiter.js  motor ownership
  simulation/LineFollowingSystem.js  sensor sampling + marker + follower (step hook)
  sensors/                LDR (virtual line sensors), MarkerDetector
  environment/            TrackGeometry, routes, TrackMesh, Warehouse, procedural textures
  render/                 SceneRenderer (lights, camera modes), coords, indicator colours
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
  floor reading when the robot can leave the mat. Leaving the mat stops the robot (line
  lost → FAILED); the physical work-cell boundary interlock comes with Phase 3.
* Sensor offsets and the presence logic assume the 20 mm tape of the default route.

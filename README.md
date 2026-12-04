# ADR-1 · Autonomous Delivery Robot Simulator

Interactive 3D simulation of a differential-drive delivery robot (Three.js + Vite), built to
mirror an Arduino/Tinkercad robot: two LDR line sensors, an HC-SR04 ultrasonic sensor, an
L293D-driven pair of TT gear motors and an SG90 servo gripper.

```bash
npm install
npm run dev          # http://localhost:5173
npm test             # unit + integration tests (Vitest)
npm run test:coverage
npm run test:e2e     # Playwright smoke tests (first run: npx playwright install chromium)
npm run build
```

## Status

| Phase | Scope | State |
|---|---|---|
| 1 | Vite/Three.js, warehouse, robot model, differential drive, keyboard | **done** |
| 2 | Track geometry, virtual LDRs, line following | planned |
| 3 | Ultrasonic raycasting, obstacles, stop/resume | planned |
| 4 | Gripper package pickup/release | planned (servo + jaws already animate) |
| 5 | State machine (IDLE … COMPLETE) | planned |
| 6 | Full dashboard & telemetry | partial (status, motors, gripper, log) |
| 7 | Mission scenario tests | planned |
| 8 | Arduino adapter (`S:` `E:` `D:` `H` protocol) | planned |

## Manual controls (Phase 1)

| Key | Action | Key | Action |
|---|---|---|---|
| `W` / `↑` | forward | `S` / `↓` | reverse |
| `A` / `←` | turn left (pivot, or arc while driving) | `D` / `→` | turn right |
| `Space` | stop | `G` | gripper open/close |
| `P` | pause / resume | `R` | reset pose |
| `C` | camera: follow → free → chase → top | `V` | ultrasonic cone on/off |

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

## Parameters (`src/utils/Constants.js → PARAM_SCHEMA`)

| Key | Default | Range | Meaning |
|---|---|---|---|
| `maxSpeed` | 0.30 m/s | 0.05–1.0 | wheel surface speed at PWM 255 |
| `motorAcceleration` | 0.6 m/s² | 0.05–50 | speed-up rate |
| `motorDeceleration` | 1.2 m/s² | 0.05–50 | slow-down rate |
| `wheelBase` | 0.14 m | 0.06–0.4 | wheel contact spacing |
| `wheelRadius` | 0.033 m | 0.01–0.1 | 66 mm TT wheel |
| `manualDrivePwm` / `manualTurnPwm` / `manualPivotPwm` | 200 / 80 / 140 | 0–255 | teleop duties |
| `ldrThreshold` | 500 | 0–1023 | ADC value above which an LDR sees black |
| `obstacleThresholdCm` | 15 cm | 2–100 | stop distance |
| `obstacleClearCm` | 20 cm | 3–150 | resume distance (hysteresis) |
| `ultrasonicRangeCm` | 200 cm | 20–400 | max echo distance |
| `sensorSampleIntervalMs` | 20 ms | 5–500 | sensor sampling period |
| `deliveryMarkerMs` | 600 ms | 100–3000 | both-black dwell for a delivery marker |
| `gripperOpenDeg` / `gripperClosedDeg` | 25° / 90° | 0–180 | servo positions |
| `servoSpeedDegPerSec` | 150 °/s | 30–1000 | servo slew rate |

All values are validated (`validateParam`, `mergeConfig`) and the config object is frozen.
Sensor/obstacle parameters are defined now and consumed from Phase 2 onward.

## Architecture

```
src/
  main.js                 wiring + render loop
  simulation/Physics.js   pure kinematics            Simulation.js  fixed-step loop + step hooks
  robot/Robot.js          headless physical state     Motors.js      DC motor + L293D driver
  robot/Gripper.js        servo + jaw linkage         RobotController.js  control policies
  robot/RobotModel.js     Three.js meshes (view only) parts.js       component builders
  environment/            Warehouse, procedural textures
  render/                 SceneRenderer (lights, camera modes), coords mapping
  ui/                     Dashboard, keyboard Controls, Telemetry snapshots, formatting
  utils/                  Constants (config schema), Logger (sim-time event log)
```

Physics, robot state and controllers run headless in Node (that's how the tests run);
rendering reads state and never writes it back.

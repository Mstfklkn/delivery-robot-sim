# ADR-1 · Autonomous Delivery Robot Simulator

**🌐 Language / Dil:** English · [Türkçe](README.md)

Interactive 3D simulation of a differential-drive delivery robot (Three.js + Vite), built to
mirror an Arduino/Tinkercad robot: two LDR line sensors, an HC-SR04 ultrasonic sensor, an
L293D-driven pair of TT gear motors and an SG90 servo gripper.

[![Demo: a full delivery mission, 4× speed](docs/media/demo-preview.gif)](demo.mp4)

**Demo video (86 s, simulation only):** [`demo.mp4`](demo.mp4). It shows a full pickup →
delivery → END mission in the warehouse network, with the Phase 7 Arduino 2 LCD panel. The
animation above plays it at 4× speed.

```bash
npm install
npm run dev          # http://localhost:5173
npm test             # Vitest unit + integration tests AND the firmware host tests (C++, Arduino 1 and 2)
npm run test:js      # Vitest only
npm run test:coverage
npm run test:e2e     # Playwright browser tests (first run: npx playwright install chromium)
npm run build
npm run test:firmware      # only the firmware host tests: Arduino 1, Arduino 2 + link (system C++ compiler)
npm run firmware:bundle    # regenerate the single-file Tinkercad sketches (Arduino 1 and 2)
npm run firmware:setup     # once: pinned AVR toolchain via arduino-cli (brew install arduino-cli)
npm run firmware:compile   # compile both Tinkercad sketches for the Arduino Uno, report flash / SRAM
npm run validate           # everything above that CI runs: tests, bundle check, Uno compile, build, E2E
```

## Status

> **Final status: the project is closed after Phase 7.** All seven phases are complete **in
> software**: tests, firmware host tests, golden replay, E2E, and Uno compilation all pass.
> **Neither firmware has been run in Tinkercad or on physical hardware.** That is the remaining
> validation, listed in the final report.
> **Final project report (Turkish): [`docs/FINAL_PROJECT_REPORT.md`](docs/FINAL_PROJECT_REPORT.md).**

| Phase | Scope | State |
|---|---|---|
| 1 | Vite/Three.js, warehouse, robot model, differential drive, keyboard | **done** |
| 2 | Track geometry, virtual LDRs, line following, marker detection | **done** |
| 3 | HC-SR04 ray casting, obstacles, obstacle stop/resume, safety arbitration, emergency stop | **done** |
| 4 | Graph navigation: junction decisions, route planning, re-routing, dead ends, missions | **done** |
| 5 | Packages, gripper contact model, pickup / transport / delivery, delivery mission state machine | **done** |
| 6 | Arduino 1 firmware: line following, route junction decisions, HC-SR04 safety, gripper, mission FSM, telemetry, EEPROM LDR calibration | **software done**: 110 host tests, compiled for the ATmega328P (74 % flash, 48 % static SRAM). **Not yet run in Tinkercad or on hardware.** |
| 7 | Arduino 2 LCD telemetry display: protocol parser, link monitor, five 16×2 screens, screen button; Arduino 1 `S:` repeat; the A1 → A2 telemetry chain inside the browser simulation (LCD panel) | **software done**: 39 host tests incl. the Arduino 1 → 2 link end to end, golden replay of firmware vs browser port (7 scenarios), compiled for the ATmega328P (37 % flash, 39 % static SRAM). **Not run in Tinkercad or on hardware.** |
| — | Simulator dashboard & telemetry | done (status, safety, navigation, packages, line following, LDRs, motors, gripper, parameters, log, Arduino 2 LCD) |
| — | Browser ↔ real hardware bridge (serial port into the simulator) | not in scope (interface only: `ArduinoControlSource`) |

## Controls

| Key | Action | Key | Action |
|---|---|---|---|
| `W` / `↑` | forward | `S` / `↓` | reverse |
| `A` / `←` | turn left (pivot, or arc while driving) | `D` / `→` | turn right |
| `L` | start / stop line following | `Space` | ordinary stop (not latched; leaves AUTONOMOUS) |
| **`Esc` / `X`** | **EMERGENCY STOP (latched)** | `B` | place a test obstacle 45 cm ahead |
| `G` | gripper open/close (manual test; refused during an E-stop or a delivery mission) | `R` | reset to the START station and the initial packages (does not clear an E-stop) |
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

## Pickup & delivery (Phase 5)

In the warehouse network a parcel (`PKG-1`, 50 × 50 × 30 mm, 0.1 kg) waits just beyond the
PICKUP pad, addressed to DELIVERY. **Start delivery** (Packages panel), or **Start mission**
in the Navigation panel, runs

```
START → PICKUP → GRAB → TRANSPORT → DELIVERY → RELEASE → END
```

```
src/packages/
  Package.js            package entity (pose, size, mass, origin, destination, state, carrier, attachment) + transition table
  PackageRegistry.js    the package store: attach / detach, world poses, ultrasonic ray casting (SensingScene)
  GraspModel.js         jaw geometry, squeeze / centring push, contact stall, release, robot ↔ package collision
  StationMotion.js      slow odometry-closed straight moves and pivots for docking
  PickupController.js   pickup procedure with retries
  DeliveryController.js delivery procedure with verification
  DeliveryMission.js    DeliveryMissionManager (extends the Phase 4 MissionManager): explicit states
  PackageSystem.js      wiring, job validation, gripper policies, package-occupied route segments
  layouts.js            per-scene pickup slots, drop zones and initial packages
src/render/PackageMeshes.js  boxes, state colours, pickup slots, drop-zone outlines
```

**Package entity.** A package is a scene object with its own pose, size and mass, a pickup
station (`origin`), a `destination`, a `state` and, while carried, a `carrier` and an
attachment transform. Records are immutable; every change goes through the registry and a
validated transition:

| From | Allowed next states |
|---|---|
| `AVAILABLE` | `APPROACHING` (reserved by a pickup) |
| `APPROACHING` | `GRABBED` (grip verified), `AVAILABLE` (attempt aborted), `FAILED` (retries exhausted) |
| `GRABBED` | `CARRIED` (attached), `AVAILABLE` |
| `CARRIED` | `DELIVERED` (release verified in the zone), `FAILED` (release could not be verified) |
| `FAILED` | `AVAILABLE` (operator: *Reset mission*) |
| `DELIVERED` | — (final) |

**Gripper mechanism.** The SG90 servo slews at `servoSpeedDegPerSec` between
`gripperOpenDeg` and `gripperClosedDeg`; a linkage turns servo angle into jaw yaw. The
contact model uses the jaw meshes' real geometry: rubber pads 8.2 mm inside the pivot
line (49.6 mm apart when parallel), a backstop plate at 163.5 mm and tip hooks. A package
lying in the jaw mouth is pushed continuously while the jaws close: first squared up, then
centred, and pushed back by the hooks if it sticks out. The jaws stall when the pads touch it,
which is the servo's mechanical stop. The package counts as **held** only if the jaws stalled
on it, it lies between the pads, and the friction of both pads (2·μ·F, μ = 0.8,
F = `gripperForceN`) carries its weight. A narrower package lets the jaws close completely,
so nothing is held. A package outside the mouth is a solid object: closing jaws stop on it, and
the body and jaws collide with resting packages (a misaligned approach jams instead of
passing through).

**Pickup** (`PickupController`), after navigation stops on the PICKUP pad:
1. *Checking*: the robot is not already carrying a package; the package exists, is AVAILABLE
   at this station and fits the gripper (height 15–34 mm, width within the open jaws); its
   mass is within the carrying capacity. A failure here is not retried.
2. *Positioning*: a straight move to 2 cm between the jaw tips and the package.
3. *Aligning*: a pivot that points the jaw axis at the package centre (at most ±8°).
4. *Opening* the jaws.
5. *Docking*: the robot creeps forward until the package is 4 mm in front of the backstop.
6. *Closing* the jaws.
7. *Verifying* the grip as described under the gripper mechanism.
8. *Secured*: the package goes GRABBED → CARRIED and the payload is applied.

A failed attempt opens the jaws, backs off and retries (`pickupRetries`). Every failure is logged.
When the retries are used up, the package is marked FAILED and the mission FAILED, which you can
recover from with *Reset mission*. A package is never CARRIED without a verified grip.

**Transport.** The package is attached by the transform between it and the robot at the
moment of grasping, and its pose is derived from the robot's pose every time. It cannot slip,
lag or jump through turns, pivots, acceleration and braking. It is held between the backstop
and the hooks, below the deck, the LDR bar and the ultrasonic beam. The payload mass scales
acceleration and braking by `robotMassKg / (robotMassKg + payload)`; with no payload the
factor is exactly 1, so Phases 1–4 are unchanged. The **carrying capacity** is the smallest of:
- `payloadCapacityKg`;
- what the grip can hold (2·μ·F / g);
- the heaviest payload whose braking from `maxSpeed` still fits inside the obstacle stop
  distance — 0.17 kg with the defaults.

A second pickup while carrying is refused.

**Delivery** (`DeliveryController`), after navigation stops on the destination pad:
1. *Checking*: the robot is at the package's destination, carries the expected package and
   still holds it, and the station has a delivery surface. Otherwise it is refused and nothing
   is released.
2. *Aligning*: a pivot (at most ±12°) that puts the carried package on the zone's centre line.
3. *Positioning*: a straight move until the package centre is over the station's drop point.
   If the package would then not lie entirely inside the zone, it is **not released**: the
   mission fails and the package stays attached.
4. *Releasing*: the jaws open and the package is released where it is.
5. *Verifying*: the package is no longer attached, the jaws are not holding it, and its
   footprint is inside the zone. Only then is it DELIVERED and the payload removed.
6. *Backing off* `deliveryBackoffCm` so the jaws clear the package before the U-turn.
7. *Closing* the empty jaws for travel.

The package now rests on the aisle, so the next leg treats that segment as unavailable
and goes round it.

**Mission state machine** (`DeliveryMissionManager`):

```
IDLE → NAVIGATING_TO_PICKUP → PICKUP_IN_PROGRESS → PACKAGE_SECURED → NAVIGATING_TO_DELIVERY
     → DELIVERY_IN_PROGRESS → DELIVERY_CONFIRMED → NAVIGATING_TO_END → COMPLETED
```

- **Ending states:** any active state can go to `FAILED` (navigation, pickup or delivery
  failure) or `ABORTED` (operator, E-stop, control-source change). `COMPLETED`, `FAILED` and
  `ABORTED` only lead back to `IDLE`; invalid transitions throw.
- **Package already on board:** a mission for a package the robot already carries starts at
  `NAVIGATING_TO_DELIVERY`, with no second pickup.
- **Destination is END:** the mission completes right after the release.
- **Several packages:** packages and destinations are generic (several packages, `DELIVERY`
  or the `END` dock as destinations). The validated scenario is one package per mission, run
  repeatedly.
- **Route planning around packages:**
  - On each leg, segments occupied by resting packages are unavailable.
  - This includes the package being collected, so PICKUP is always approached from the pad
    side.
  - Navigation's stand-off ignores only the echo of the package being collected. It is the
    target, not an obstruction.

**Safety behaviour.**
* All docking, alignment and back-off moves are wheel-PWM requests submitted through the
  `ControlArbiter` as AUTONOMOUS. The Emergency Stop and the obstacle stop apply to them exactly
  as to line following.
* The HC-SR04 sees packages as real boxes. A 30 mm package is inside the beam only beyond
  ≈ 19 cm, so the minimum reading is ≈ 19.4 cm and it never triggers the 15 cm obstacle stop.
  A carried package is never in the beam.
* **Emergency Stop:**
  * Drive motors stop at once and the mission is aborted.
  * A jaw movement in progress freezes where it is. A held package stays clamped: stopping
    never drops a load.
  * While latched, every gripper command is refused, manual ones included.
  * The reset restarts nothing. The mission stays ABORTED until the operator starts it again.
    With a package on board it then continues to the destination.
* The obstacle stop stays active while carrying. The robot stops and keeps its grip, and
  resumes when the path clears. A safety hold during docking pauses the handling timeout: the
  robot waits, as in Phase 3.
* **Parameters:**
  * While a package is carried, parameters that change the grip or the carrying capacity are
    locked: jaw angles, grip force, masses, `maxSpeed`, `motorDeceleration`,
    `obstacleThresholdCm` and `ultrasonicIntervalMs`.
  * While the E-stop is latched, the jaw angles are locked (a new angle would move the jaws).
* **Operator stop during a pickup:** an unsecured package is let go. After an E-stop the jaws
  stay frozen, and the next attempt opens them first.
* **Only the package being collected is pushed.** The closing jaws push (square up, centre)
  only the package an active pickup has reserved; any other package is an obstacle they stop
  on.
* **A release interrupted by a stop is still verified:** the package becomes DELIVERED inside
  its zone, otherwise FAILED, and the payload is removed.
* **A destination zone already holding a package is refused**, both at mission start and
  before the release.
* **Manual jaw tests** (*Open jaws*, *Close jaws*, `G`):
  * Refused while the E-stop is latched and while a delivery mission owns the gripper.
  * *Open* is refused while a package is attached; it is released only by a verified
    delivery.
  * Manual tests only move the servo, never the motors.
* A failed pickup can never become a delivery. *Reset mission* stops the robot, returns to
  IDLE and releases reservations (FAILED packages return to AVAILABLE).

**Dashboard / 3D.** The Packages panel shows:
- a progress indicator;
- package ID, destination and mass;
- package state and mission state;
- pickup phase and attempt;
- gripper angle and state, and grip force;
- payload against capacity;
- carrying status, delivery confirmation, failures and retries, and the last failure reason.

Its controls are *Start delivery*, *Create package* (at the pickup slot, for the selected
destination), *Reset mission*, *Open jaws* and *Close jaws*. The progress indicator is also
shown over the 3D view.

In 3D, packages are drawn at their true size. Their outline and top indicator are coloured by
state:

| Colour | State |
|---|---|
| green | AVAILABLE |
| amber | APPROACHING |
| cyan | GRABBED |
| blue | CARRIED |
| magenta | DELIVERED |
| red | FAILED |

The pickup slot is a dashed square. Drop zones are orange outlines with a drop-point cross,
and turn green once a package is delivered on them.

**Manual test procedure** (`npm run dev`, open `/?scene=network`):
1. **Full mission.** Press *Start delivery*.
   - The progress indicator advances.
   - At PICKUP the jaws open, the robot docks, the jaws close and the parcel turns blue
     (CARRIED).
   - It rides in the gripper through the junction turns.
   - At DELIVERY it is released inside the orange zone (magenta, DELIVERED). The robot backs
     off, turns round and goes the long way to END, because the delivered parcel now blocks
     the direct aisle.
2. **E-stop while carrying.** Press `Esc` while the parcel is being carried.
   - The robot stops and the parcel stays in the jaws (HOLDING).
   - *Open jaws* is refused.
   - After *Reset E-stop…* nothing moves. *Start delivery* continues to DELIVERY without a
     new pickup.
3. **Failed pickup and retry.** Press *Reset to start*. Then, in the browser console (dev
   server only), shift the parcel 4.5 cm sideways:

   `__adr.packages.registry.setPose('PKG-1', { ...__adr.packages.registry.get('PKG-1'), y: 0.045 })`

   Press *Start delivery*. Each pickup attempt fails ("off the gripper axis"); after the
   retries the parcel is FAILED and the mission FAILED. *Reset mission* makes the parcel
   AVAILABLE again.
4. **Second package.** After a delivery, choose *Deliver to: END* and press
   *Create package*, then *Start delivery*.
5. **Gripper tests.** While idle, *Open jaws* and *Close jaws* move the servo. During an
   E-stop they are refused.

## Arduino 1 firmware (Phase 6)

The real robot's main controller lives in [`firmware/`](firmware/): header-only, hardware-
independent C++11 modules (`firmware/arduino1/src/`) plus a thin sketch for the pins, Servo,
SoftwareSerial and the HC-SR04. It is a port of the simulator's behaviour adapted to the
hardware:
- **Route:** two LDRs and no encoders, so the robot follows a configured route (a junction
  decision queue) instead of planning on a graph.
- **Safety:** one safety arbiter is the only path to the motors (E-stop › obstacle /
  sensor fault › mission state › navigation › line follower).
- **Honest about missing hardware:**
  * there is no E-stop until one is wired on A4;
  * grip and release are "unverified" without a package sensor on A5.
- **No placeholder calibration:**
  * the robot refuses to start until its LDRs are calibrated (serial `c` … `C`);
  * the calibration is saved to EEPROM with a CRC and reloaded at boot.

| Pin | Use | Pin | Use |
|---|---|---|---|
| A0 / A1 | left / right LDR | D8 | SG90 gripper servo |
| A2 / A3 | SoftwareSerial RX (unused) / TX → Arduino 2 D2, 9600 baud | D9 / D10 | status LED / buzzer (digital) |
| A4 / A5 | free: optional E-stop / package switch | D11 | L293D EN2 (right PWM) |
| D2 | start button (to GND) | D12 / D13 | HC-SR04 TRIG / ECHO |
| D3 | L293D EN1 (left PWM) | D0 / D1 | USB serial, 115200 baud (diagnostics) |
| D4–D7 | L293D IN1–IN4 | | |

Tinkercad accepts one file only. Paste
`firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino`, generated by
`npm run firmware:bundle` and checked by `npm test`.

Before pasting, **duplicate** the Tinkercad circuit, then paste into Arduino 1 of the copy.
Afterwards, calibrate the LDRs from the Serial Monitor. The full procedure is in
[§ 6 of the firmware docs](docs/ARDUINO1_FIRMWARE.md#6-tinkercad-setup-instructions).

Full documentation: [`docs/ARDUINO1_FIRMWARE.md`](docs/ARDUINO1_FIRMWARE.md). It covers the
architecture, state machine, pin map, timer conflicts, memory budget, wiring, **track geometry
requirements** (LDR spacing vs. tape width), calibration, test scenarios, limitations and
deployment.

## Arduino 2 LCD telemetry display (Phase 7)

Arduino 2 ([`firmware/arduino2/`](firmware/arduino2/)) receives Arduino 1's telemetry
(`S:` state, `E:` event, `D:left,right,distance`, `H` heartbeat; A3 → D2, 9600 baud, one-way)
and shows it on the 16×2 LCD. It is independent: Arduino 1 never waits for it, and it cannot
move the robot.

- **Five screens**, cycled with a push button on D4: main (state + link), sensors (LDRs,
  distance), mission progress (pickup › carrying › delivery › done, and where a mission
  stopped), last event with its age, and link diagnostics.
- **Reliable link handling:**
  * non-blocking, bounded reception;
  * exact frame parsing, with every malformed, unknown, out-of-range or over-long line rejected
    and counted;
  * `NO LINK` after 1.5 s without a valid frame, and automatic recovery;
  * old sensor values or an old state are never shown as live.
- **No flicker:** the LCD is refreshed at 5 Hz, and only changed characters are written.
- **One backward-compatible protocol addition:** Arduino 1 repeats `S:<STATE>` every 2 s, so a
  display that starts late or reconnects learns the state without waiting for a change.

| Pin | Use | Pin | Use |
|---|---|---|---|
| D2 | link RX ← Arduino 1 A3 | D8 / D9 | LCD RS / E |
| D3 | SoftwareSerial TX (unused, leave open) | D10–D13 | LCD D4–D7 |
| D4 | screen button to GND (new) | D0 / D1 | USB serial, 115200 (debug: `v` echo, `?` status) |

**In the browser simulation**, the **Arduino 2 · LCD** panel shows what this LCD would display
for the simulated robot. It is produced by a JavaScript port of the firmware's telemetry and
display logic, running in simulated time. A golden replay checks Arduino 1's telemetry queue
and Arduino 2's parser and LCD logic against the compiled firmware. The events come from
watching the simulated robot, and the wire is a timing model. The panel has buttons for:
* **D4**, the screen button;
* **Cut / Restore link**;
* **Noise**, which corrupts bytes on the wire;
* **Stall A2**, which forces a receive-buffer overflow.

The robot itself is still driven by the simulator's controllers, not by the firmware. This is
not a hardware or Tinkercad result.

Tinkercad: duplicate the circuit first, add the D4 button, and paste
`firmware/dist/arduino2_tinkercad/arduino2_tinkercad.ino` into Arduino 2. Full documentation,
the integration analysis, the firmware-to-simulation mapping and the manual test list are in
[`docs/ARDUINO2_TELEMETRY.md`](docs/ARDUINO2_TELEMETRY.md).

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
| `robotMassKg` | 0.55 kg | 0.2–3 | unladen mass; a payload scales acceleration/braking by m/(m+payload) |
| `payloadCapacityKg` | 0.25 kg | 0–2 | structural limit (usable limit also capped by grip and stop distance) |
| `gripperForceN` | 3 N | 0.5–20 | clamping force of each jaw once stalled on a package |
| `pickupRetries` | 2 | 0–5 | extra pickup attempts after a failed grasp |
| `pickupApproachPwm` | 90 | 40–200 | maximum duty for docking / station positioning |
| `packageHandlingTimeoutMs` | 15000 ms | 2000–60000 | one pickup attempt or delivery must finish within this time (paused during a safety hold) |
| `deliveryBackoffCm` | 10 cm | 8–30 | reverse distance after a release (jaws clear the package) |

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
  robot/Gripper.js        servo + jaw linkage + contact stop   RobotController.js  control policies
  packages/               package entity, registry, grasp model, pickup / delivery, delivery mission
  robot/RobotModel.js     Three.js meshes (view only) parts.js       component builders
  robot/LineFollower.js   SIMPLE/PID controller       ControlArbiter.js  motor ownership
  simulation/LineFollowingSystem.js  sensor sampling + marker + follower (step hook)
  sensors/                LDR, MarkerDetector, Ultrasonic (HC-SR04)
  environment/            TrackGeometry, routes, TrackMesh, ObstacleField, ObstacleMeshes, Warehouse, textures
  simulation/geometry2d.js  allocation-free ray / box / circle intersection tests
  render/                 SceneRenderer, EchoVisual, RouteOverlay, PackageMeshes, coords, indicator colours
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
* **Package handling has no package sensor.** The robot has no sensor that sees a package at
  docking range: the 30 mm parcel is below the ultrasonic beam within ≈ 19 cm. So station
  positioning and alignment use the package's registered position and the robot's pose, which
  stands in for a localisation sensor the real robot lacks. Whether the grasp *succeeds* is
  decided by the contact model; a package that is not where it was registered fails the grasp.
* **The gripping model is deterministic and planar.**
  * A fixed `gripperForceN` once stalled; jaw friction μ = 0.8.
  * No lift axis: the package is clamped at floor level.
  * No tipping, bouncing or package–package contact.
  * Packages rotated more than ≈ 11° (50 mm square) do not fit between the backstop and the
    hooks, so the grasp fails.
* **Delivery surfaces:** only stations with a drop zone in the scene layout accept packages
  (`DELIVERY`, `END`), and there is one pickup slot (`PICKUP`).
* **Taller packages:** a package taller than ≈ 34 mm is refused (it would not fit under the
  gripper plate). Packages taller than the 30 mm default reach into the HC-SR04 cone closer
  than 19 cm; a 50 mm one would trigger the obstacle stop on approach.
* **Route marks:** package-occupied segments are re-computed at the start of every mission
  leg. A package added during a leg is found by the ultrasonic stand-off instead.
* **Payload limit:** it is checked when a pickup starts. Lowering
  `obstacleThresholdCm` / `motorDeceleration` while carrying is not re-checked.
* **Pickup alignment:** a pickup can only correct ±8° of misalignment. A package more than
  ≈ 4 cm off the line is unreachable by design (the robot would leave the line).

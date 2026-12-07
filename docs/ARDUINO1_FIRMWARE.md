# Arduino 1 firmware — autonomous robot controller (Phase 6)

Firmware for **Arduino 1** (the main robot controller, Arduino Uno / ATmega328P) of the
two-Arduino delivery robot. It reproduces the essential autonomous behaviour of the 3D
simulator on the real hardware: line following, junction decisions along a configured
route, ultrasonic obstacle safety, servo-gripper pickup and delivery, a mission state machine
and telemetry to Arduino 2. Arduino 2 (LCD) is Phase 7 and is not changed here.

> **Validation status.** The firmware logic is tested on the host (74 tests) and the exact
> Tinkercad file compiles for the ATmega328P with the official Arduino AVR toolchain
> (`avr-gcc` 7.3.0). It has **not** been run in Tinkercad or on a physical robot yet — that
> is the manual procedure in [§ 8](#8-test-scenarios).

```
firmware/
  arduino1/arduino1.ino          sketch: pins, Servo, SoftwareSerial, HC-SR04 timing (hardware glue)
  arduino1/src/*.h               hardware-independent modules (header-only C++11)
  dist/arduino1_tinkercad/       GENERATED single-file sketch to paste into Tinkercad
  test/*.cpp                     host tests (npm run test:firmware)
  tools/                         bundle.mjs · host-tests.mjs · compile-avr.mjs
```

| Command | What it does |
|---|---|
| `npm run test:firmware` | builds and runs the host tests (system C++ compiler, C++11, `-Werror`, ASan/UBSan) |
| `npm run firmware:bundle` | regenerates `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino` |
| `npm run firmware:check` | fails if the committed bundle is out of date (also checked by `npm test`) |
| `npm run firmware:compile` | compiles the bundle for the Uno with the installed Arduino AVR core and reports flash / SRAM |

## 1. Architecture

```
                 ┌──────────────────────────── arduino1.ino (hardware glue) ─────────────────────────────┐
  A0/A1 LDRs ───►│ analogRead      D2 button ─► debounce      A4 E-stop (optional)      D12/D13 HC-SR04  │
                 │                                                                     bounded timing    │
                 │                          RobotInputs ──► RobotController::tick() ──► RobotOutputs     │
                 │  D3/D11 PWM, D4–D7 dir ◄── DriverOutput     D8 Servo ◄── angle     D9 LED / D10 buzzer │
                 │  A3 SoftwareSerial TX ◄── Telemetry (metered, 2 bytes per loop pass)                   │
                 └────────────────────────────────────────────────────────────────────────────────────────┘

RobotController (src/RobotController.h) — every 20 ms:
  sense ──► LineSensor · ObstacleSafety · EmergencyStop · Button
  decide ─► MissionManager ─► RouteNavigator (LineFollower + JunctionDetector + Maneuver)
                           └─► PackageHandler (GripperController + Maneuver)
  arbitrate (the ONLY motor path)            actuate
     1 E-stop latched            → zero ──┐
     2 obstacle / sensor fault   → zero ──┤
     3 mission forbids motion    → zero ──┼──► MotorController (ramps, safe reversal, trim) ──► L293D
     4 navigation / handling request ─────┤
     5 line-follower request (inside 4) ──┘
  report ► Telemetry (S: / E: / D: / H) · StatusIndicator (LED, buzzer)
```

| Module | Responsibility |
|---|---|
| `Config.h` | pin map (fixed) and every tunable (`RobotConfig`); `[CAL]` marks values to calibrate |
| `Route.h` | the route: a decision queue of expected features and actions, validated at boot |
| `MotorController.h` | L293D output, speed/accel limits, trim, dead band, zero-crossing with a pause, immediate stop |
| `LineSensor.h` | LDR calibration, EMA filter, darkness 0–1, black/visible with hysteresis, calibration capture |
| `LineFollower.h` | PID on the left–right darkness difference, line loss, search, safe stop on timeout |
| `JunctionDetector.h` | bars (junctions) and station pads from the duration of "both black", re-arming |
| `Maneuver.h` | timed drives; pivots that end when the sensors find the new line (min / max time) |
| `RouteNavigator.h` | runs one mission leg along the route; fails safely on any deviation |
| `ObstacleSafety.h` | HC-SR04 reading classification and the obstacle stop / sensor-fault state machine |
| `EmergencyStop.h` | E-stop latch (ready for an input; unavailable until wired) and the start button |
| `GripperController.h` | gradual servo motion, carry lock, freeze; honest grip verification |
| `PackageHandler.h` | pickup and delivery sequences, retries, timeouts |
| `MissionManager.h` | the 11-state mission machine with a transition table |
| `Telemetry.h` | `S:` `E:` `D:` `H` frames in a ring buffer, metered output |
| `StatusIndicator.h` | LED and buzzer patterns without `delay()` |
| `RobotController.h` | ties everything together; the safety arbiter |

Design rules: no dynamic memory, no `String`, no `delay()` in the loop (only the 10 µs
trigger pulse uses `delayMicroseconds`), `millis()`-wrap-safe timing, names in flash
(`PROGMEM`), one translation unit. A Vitest check enforces the rules on every `npm test`.

## 2. Mission state machine

```
          start (button, safe)                                  operator stop / E-stop
 IDLE ─────────────────► NAVIGATING_TO_PICKUP ─── any active state ───────────────────► ABORTED
  ▲  start while carrying      │ PICKUP pad                          fault / timeout / deviation
  │ ─────────────────┐         ▼                                ───────────────────────► FAILED
  │                  │  PICKUP_IN_PROGRESS ── grip failed / timeout ──► FAILED
  │                  │         │ jaws closed (+ verified if a sensor is fitted)
  │                  │         ▼
  │                  │  PACKAGE_SECURED  (500 ms hand-over)
  │                  ▼         ▼
  │        NAVIGATING_TO_DELIVERY
  │                  │ DELIVERY pad
  │                  ▼
  │        DELIVERY_IN_PROGRESS ── release not possible / timeout ──► FAILED
  │                  │ released, backed off, jaws stowed
  │                  ▼
  │        DELIVERY_CONFIRMED  (500 ms hand-over)
  │                  ▼
  │        NAVIGATING_TO_END ── END pad / line end ──► COMPLETED
  │
  └── COMPLETED / FAILED / ABORTED ── new start command ──► IDLE ──► …
```

* Every other transition is rejected (`MissionManager::transition` returns false).
* Nothing starts after power-up or an E-stop reset without a start command. The start button
  must have been seen released after boot before a press counts.
* A start is refused (event `START_REFUSED` plus the reason) when:
  * the route is invalid;
  * the E-stop is latched or its circuit is open;
  * the ultrasonic sensor has not yet confirmed a clear path, is faulty, or sees an obstacle;
  * the line sensors are uncalibrated;
  * the gripper is frozen.
* Motion is allowed only in `NAVIGATING_*`, `PICKUP_IN_PROGRESS` and `DELIVERY_IN_PROGRESS`.
  After an obstacle stop clears, the robot continues only in those states.
* Timeouts: a navigation leg must finish within `legTimeoutMs` (120 s), the whole mission
  within `missionTimeoutMs` (600 s), and each pickup/delivery step within `handlingTimeoutMs` (8 s).
* **Restart after an abort.** The physical robot cannot localise itself. A new start
  therefore assumes the operator has placed it at the start of a leg:
  * with a package on board, at the pickup station — the mission continues with
    `NAVIGATING_TO_DELIVERY` (no second pickup);
  * otherwise at START.

## 3. Pin mapping (Arduino 1)

Source of truth: the existing Tinkercad circuit. **No pin was changed.**

| Pin | Component | Use in the firmware |
|---|---|---|
| A0 | left LDR (divider) | `analogRead` |
| A1 | right LDR (divider) | `analogRead` |
| A2 | SoftwareSerial RX | declared by `SoftwareSerial`, unused (one-way link; internal pull-up keeps it quiet) |
| A3 | SoftwareSerial TX → Arduino 2 D2 | telemetry |
| D2 | start button | `INPUT_PULLUP`, active LOW (configurable) |
| D3 | L293D EN1 | left motor PWM (Timer2) |
| D4 / D5 | L293D IN1 / IN2 | left direction |
| D6 / D7 | L293D IN3 / IN4 | right direction |
| D8 | SG90 servo | `Servo` (Timer1) |
| D9 | status LED | digital only |
| D10 | buzzer | digital only |
| D11 | L293D EN2 | right motor PWM (Timer2) |
| D12 / D13 | HC-SR04 TRIG / ECHO | bounded timing |
| A4 | *free* — **proposed** E-stop input | only if wired (`estopInstalled`) |
| A5 | *free* — **proposed** package-present switch | only if wired (`gripSensorInstalled`) |
| D0 / D1 | USB serial | diagnostics and commands (115200 baud) |

**Timer and timing constraints (Arduino Uno)**

* **Servo (Timer1).** The `Servo` library uses Timer1, so `analogWrite` does not work on D9
  and D10. The LED and buzzer are switched on/off only.
* **`tone()` (Timer2).** `tone()` uses Timer2, which also generates the motor PWM on D3 and
  D11. `tone()` is **not used**: the buzzer is driven on/off in non-blocking patterns. An
  *active* buzzer beeps; a passive piezo (Tinkercad "Piezo") only clicks. Fit an active buzzer
  for audible beeps.
* **Timer0** (millis/micros, PWM on D5/D6) is untouched. D5 and D6 are used as digital
  direction pins only.
* **SoftwareSerial** defines all pin-change interrupt vectors. The HC-SR04 echo on D13
  therefore cannot be interrupt-driven, and is timed in the loop with bounded waits:
  * ECHO must rise within 3 ms;
  * the pulse is timed only up to the 2 m range;
  * worst case ≈ 15 ms every 60 ms.
* **SoftwareSerial transmission** disables interrupts for about 1 ms per byte at 9600 baud.
  That can delay the servo pulse and the `millis()` tick. Telemetry is therefore metered to 2
  bytes per loop pass.

## 4. Wiring instructions

The existing circuit needs **no changes** to run this firmware. Two optional additions use
the free pins.

### 4.1 Optional hardware Emergency Stop (recommended) — A4

The current circuit has **no E-stop**, and the firmware says so: it reports
`E:ESTOP_UNAVAILABLE` at boot and `estopInstalled = false`. A software latch is **not** a
substitute for a hardware E-stop.

1. Use a **normally-closed** (NC) push button, ideally a latching mushroom E-stop.
2. Tinkercad wiring for the input:
   * one terminal of the NC contact to **A4**;
   * the other terminal to **GND**.

   No resistor is needed (internal pull-up). A pressed button or a broken wire both read
   HIGH, which means STOP.
3. On real hardware, add a **second NC contact in series with the motor supply** (L293D pin 8,
   VCC2). That makes the E-stop cut motor power independently of the software. Tinkercad can
   show this with a switch in the VCC2 line.
4. Set `estopInstalled = true` in `Config.h` and regenerate the bundle.

Reset: close the E-stop circuit (release the button), then hold the start button for 3 s.
Nothing moves until a new start press.

### 4.2 Optional package-present switch — A5

The jaws give no feedback, so without a sensor a pickup is reported as **unverified**.
* **Wiring:** a micro-switch (or IR reflective sensor with a digital output) that closes to
  **GND** when a package sits between the jaws, connected to **A5** (internal pull-up).
* **Firmware:** set `gripSensorInstalled = true`. To make a pickup fail without a confirmed
  grip, also set `requireGripVerification = true`.

### 4.3 Start button polarity

The default is `INPUT_PULLUP` with the button between D2 and GND (pressed = LOW). If your
circuit has a pull-down resistor with the button to 5 V, set `startButtonActiveLow = false`.
A wrong setting cannot start the robot: a press only counts after the button has been seen
released.

## 5. Arduino library requirements

| Library | Where it comes from | Tinkercad |
|---|---|---|
| `Servo` | Arduino library (install with `arduino-cli lib install Servo` or the IDE Library Manager) | built in |
| `SoftwareSerial` | part of the Arduino AVR core | built in |

No other libraries. The code is C++11 (`-std=gnu++11`, as the Arduino builder uses).

## 6. Tinkercad setup instructions

1. Open the existing two-Arduino circuit in Tinkercad Circuits.
2. Select **Arduino 1**. Open **Code**, then switch from **Blocks** to **Text**, and confirm
   that you want to replace the current code. Keep a copy of the existing code first; this
   firmware does not modify the Tinkercad project for you.
3. Open `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino`, copy the **whole file**,
   and paste it into the editor.
4. Leave Arduino 2's code as it is (Phase 7).
5. Start the simulation, then open the **Serial Monitor** (115200 baud) and type `d` to see
   live diagnostics.
6. Tinkercad does not move the robot. Exercise the behaviour by hand:
   * set the photoresistors' light level (bright = white floor, dark = black tape);
   * move the object in front of the HC-SR04;
   * click the start button.

   § 8 lists the scenarios.

To use the Arduino IDE instead:
* **Modular layout:** open `firmware/arduino1/arduino1.ino`. The `src/` folder is compiled
  with it.
* **Bundle:** open the bundle folder.
* **Either way:** select *Arduino Uno* and upload.

## 7. Calibration procedure

All `[CAL]` values in `Config.h` are starting points copied from the simulator. They must be
measured on your robot, because they depend on the sensors, the motors and the floor.

1. **LDR readings.** Send `d` and note the raw `LDR raw L/R` values over white floor and over
   black tape. Alternatively:
   1. send `c`;
   2. slowly sweep both sensors across tape and floor for a few seconds;
   3. send `C`.

   The firmware prints the captured white/black values; copy them into `whiteLeft/Right` and
   `blackLeft/Right`. Set `whiteReadsHigh` to match your divider orientation.
2. **Sensor checks.** With the robot on the line, `blk` must read `00` when the line runs
   between the sensors and `10` / `01` when it drifts. Over a crossing bar it must read `11`.
3. **Motor direction and balance.**
   1. Lift the wheels and start a mission over a straight line.
   2. If a wheel turns backwards, flip `invertLeft` / `invertRight`.
   3. If the robot drifts on a straight line, reduce `trimLeftPct` / `trimRightPct` on the
      faster side.
   4. Raise `deadbandPwm` until the motors no longer just hum at low duty.
4. **Line-following gains.** Start with `kd = 0`, increase `kp` until the robot follows
   smoothly, then add `kd` to damp oscillation. Lower `basePwm` if it overshoots in curves.
5. **Junction timing.**
   * Measure the speed at `basePwm`, then set `approachMs` = LDR-to-axle distance / speed.
   * Set `markerMs` well above the time a crossing bar stays under the sensors, and below the
     time a pad does.
   * `turnMinMs` / `turnMaxMs` / `uturnMinMs` / `uturnMaxMs` bound the pivot times at
     `turnPwm`. Measure 90° and 180°.
6. **Obstacle distances.** Check the stop distance with an object at known distances. The
   15 / 20 cm defaults are the simulator's reference values, not proven safe stopping
   distances; increase them if the robot stops too close.
7. **Gripper.**
   1. Find the open and closed angles of your mechanism (`gripperOpenDeg`,
      `gripperClosedDeg`) without straining the servo.
   2. Set `pickupApproachMs` so the package ends up between the jaws.
   3. Set `deliveryBackoffMs` so the jaws clear the package.
8. Regenerate the bundle (`npm run firmware:bundle`) after changing `Config.h`.

## 8. Test scenarios

**Automated** (`npm run test:firmware`, 74 tests):
* **Motor control:** direction mapping, idle output, speed limits / trim / dead band,
  acceleration limits, zero-crossing with a pause, immediate stop.
* **Line following:**
  * both white (line between the sensors), both black, left black, right black;
  * line loss, search and recovery;
  * search timeout → stop;
  * inverted divider and calibration capture.
* **Junctions:** bar once, marker after the dwell time, ambiguous broad black ignored,
  flicker bridging, pad under the sensors at start ignored.
* **Ultrasonic:** classification (valid / no echo / no response / blind zone / out of range),
  initial confirmation, stop on one reading, hysteresis, consecutive clear readings, invalid
  readings never release, faults (timeouts, invalid), median filter.
* **Mission:** valid and invalid transitions, motion permissions, leg and mission timeouts.
* **Pickup and delivery:** pickup unverified vs. verified, empty grip → retries → failure,
  delivery requires a package, release not verified when the sensor still sees it, abort
  never opens, handling timeout.
* **Safety:**
  * E-stop priority, latch, reset rules, no restart;
  * E-stop unavailable when not wired;
  * obstacle stop overrides the follower and resumes only when permitted;
  * sensor fault pauses the mission;
  * operator stop keeps the grip;
  * no motion after boot even with the button held.
* **Full missions with a scripted track:**
  * complete route with junction turns;
  * dead end with a U-turn;
  * missing junction, unexpected marker, lost line;
  * restart while carrying.
* **Telemetry:** frame formats, metering, priority room, overflow event, distance codes.

**Manual — Tinkercad** (light sliders and the HC-SR04 object):

| # | Do | Expect |
|---|---|---|
| 1 | Start the simulation | LED blinks 1 Hz once the sonar has seen 3 clear readings; Serial Monitor shows `ready`; motors 0 |
| 2 | Move the sonar object to 10 cm, press START | start refused: 3 short beeps; `E:START_REFUSED`, `E:OBSTACLE` on the link |
| 3 | Object at 100 cm, both LDRs at a mid light level (line between the sensors), press START | `S:NAVIGATING_TO_PICKUP`; both motors forward (EN1/EN2 ≈ 150) |
| 4 | Make the left LDR dark | left motor slows, right speeds up (turn left) |
| 5 | Move the object to 10 cm | motors stop at once; LED blinks 4 Hz; `E:OBSTACLE` |
| 6 | Move it to 18 cm, then 40 cm | stays stopped at 18 cm; resumes after ≈ 3 readings at 40 cm (`E:CLEAR`) |
| 7 | Make both LDRs bright (no line) | after 0.3 s `E:LINE_LOST`, pivot search; after 4 s `E:LINE_FAILED`, `S:FAILED`, motors 0 |
| 8 | Press START during a mission | `E:OPERATOR_STOP`, `S:ABORTED`, motors 0; the servo does not move |
| 9 | Make both LDRs dark for ≈ 0.12 s (a bar) while expecting a junction | `E:JUNCTION`; with STRAIGHT the robot keeps going |
| 10 | Make both LDRs dark for > 0.6 s at a station step | `E:MARKER`; pickup sequence: servo opens, creeps forward, closes; `E:GRIP_UNVERIFIED`, `S:PACKAGE_SECURED` |
| 11 | Disconnect the HC-SR04 ECHO wire | `E:SENSOR_FAULT`; motors stay 0; LED blinks 8 Hz |
| 12 | (with an E-stop on A4) open the E-stop | `E:ESTOP`, `S:ABORTED`, motors 0; LED 10 Hz; holding START 3 s after closing it gives `E:ESTOP_RESET` but nothing moves |

**Manual — physical robot**:
1. Calibrate (§ 7).
2. Test each module with the wheels lifted.
3. Then run the example track:
   ```
   START ──┼── [PICKUP pad] ──┐(T from its stem: LEFT)
           │                  │
           │        ┌─────────┼── (crossing: RIGHT) ── [DELIVERY pad] ──┼── [END pad]
   ```
   The default route expects, in order: crossing STRAIGHT → PICKUP pad → bar LEFT → bar
   RIGHT → DELIVERY pad → crossing STRAIGHT → END pad. Edit `DEFAULT_ROUTE` in `Route.h` for
   your track.

## 9. Known hardware limitations

* **No full localisation with two LDRs.** The robot follows a known route and counts
  features.
  * Side branches (a pulse under one sensor only) cannot be told apart from steering
    corrections, so every decision point must present a bar across both sensors, or a
    station pad. A third (centre) LDR on a free pin would remove this restriction.
  * If an expected feature is missed, the mission fails safely (`JUNCTION_MISSED`); the
    robot does not guess.
* **No encoders.** Approach distances and turns are times at a given duty. They drift with
  battery voltage and load, so the turns end on the sensors and time is only a bound.
* **No grip feedback.** Without the optional switch a pickup is "jaws closed as commanded",
  not "package held", and a release is "jaws opened", not "package left". Telemetry states
  this (`GRIP_UNVERIFIED`, `RELEASE_UNVERIFIED`).
* **No E-stop yet.** Until one is wired (§ 4.1) the only stop is the start button (operator
  stop) and the obstacle layer. This is not an emergency stop.
* **HC-SR04.** Single narrow beam; soft or angled surfaces may not echo. A package taller
  than the beam's lower edge at the pickup will trigger the obstacle stop on approach (mount
  the sensor higher, or keep packages low). Waits are bounded but blocking (≤ 15 ms per 60 ms).
* **Telemetry.** Interrupts are off during SoftwareSerial transmission, so the servo can
  jitter slightly while frames are sent. 9600 baud is kept for compatibility with Arduino 2;
  19200 would halve the effect (Phase 7).
* **Tinkercad.** It does not simulate a moving robot, motor dynamics or a track. Timing in
  Tinkercad is slower than real time and approximate. Only the I/O behaviour can be checked
  there.
* **Arduino 2 display.** Mission state names such as `NAVIGATING_TO_DELIVERY` are longer
  than the 16-character LCD line. Arduino 2 (Phase 7) must abbreviate them.

## 10. How to deploy

| Target | Steps |
|---|---|
| **Tinkercad** | paste `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino` into Arduino 1 (Text mode), see § 6 |
| **Arduino IDE** | open `firmware/arduino1/arduino1.ino` (or the bundle), board *Arduino Uno*, Upload |
| **arduino-cli** | `arduino-cli lib install Servo` then `arduino-cli compile --fqbn arduino:avr:uno firmware/arduino1` and `arduino-cli upload -p <port> --fqbn arduino:avr:uno firmware/arduino1` |
| **This repository** | `npm run firmware:compile` builds `firmware/build/avr/arduino1.hex` and prints flash / SRAM use (needs the Arduino AVR core and the Servo library installed) |

After editing anything under `firmware/arduino1/`:
1. Run `npm run test:firmware`.
2. Run `npm run firmware:bundle`.
3. Optionally run `npm run firmware:compile`.

`npm test` fails if the bundle is stale.

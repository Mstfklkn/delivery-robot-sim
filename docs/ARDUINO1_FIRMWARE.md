# Arduino 1 firmware — autonomous robot controller (Phase 6)

Firmware for **Arduino 1** (the main robot controller, Arduino Uno / ATmega328P) of the
two-Arduino delivery robot. It reproduces the essential autonomous behaviour of the 3D
simulator on the real hardware: line following, junction decisions along a configured
route, ultrasonic obstacle safety, servo-gripper pickup and delivery, a mission state machine
and telemetry to Arduino 2. The Arduino 2 LCD display is Phase 7: see
[`ARDUINO2_TELEMETRY.md`](ARDUINO2_TELEMETRY.md). Phase 7 changed only one thing here: the
telemetry repeats `S:<STATE>` every 2 s (§ 1, `Telemetry.h`). The control behaviour is unchanged.

> **Validation status (what has actually been run).**
> * **Host tests:** 110 C++ tests / 570 checks pass (`npm test`), built with `-Werror` and
>   AddressSanitizer + UBSan.
> * **Static checks:** 12 Vitest checks on the sources and the bundle.
> * **Uno compile:** the exact Tinkercad file compiles for the ATmega328P, both with the
>   repository's avr-gcc build and with `arduino-cli compile` (the real Arduino builder).
>   Flash 23,890 / 32,256 B (74.1 %), static SRAM 985 / 2,048 B (48.1 %). See § 3.1.
> * **Not run yet:** Tinkercad and a physical robot. Those are the manual procedures in
>   [§ 6](#6-tinkercad-setup-instructions) and [§ 8](#8-test-scenarios).

```
firmware/
  arduino1/arduino1.ino          sketch: pins, Servo, SoftwareSerial, EEPROM, HC-SR04 pins (hardware glue)
  arduino1/src/*.h               hardware-independent modules (header-only C++11)
  dist/arduino1_tinkercad/       GENERATED single-file sketch to paste into Tinkercad
  test/*.cpp                     host tests (npm run test:firmware, also part of npm test)
  tools/                         bundle.mjs · host-tests.mjs · compile-avr.mjs · setup-avr.mjs
```

| Command | What it does |
|---|---|
| `npm test` | Vitest (simulator + firmware static checks) **and** the firmware host tests |
| `npm run test:firmware` | only the host tests (system C++ compiler, C++11, `-Werror`, ASan/UBSan) |
| `npm run firmware:bundle` | regenerates `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino` |
| `npm run firmware:check` | fails if the committed bundle is out of date (also checked by `npm test`) |
| `npm run firmware:setup` | installs the pinned AVR toolchain with arduino-cli: `arduino:avr@1.8.8`, `Servo@1.2.2` |
| `npm run firmware:compile` | compiles the bundle for the Uno; checks that no allocator is linked; reports flash / SRAM; then compiles it again with `arduino-cli` if installed |
| `npm run validate` | everything: `npm test`, `firmware:check`, `firmware:compile`, `build`, `test:e2e` (CI runs the same) |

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
| `MotorController.h` | L293D output, speed/accel limits, trim, dead band, zero-crossing with a pause (also after an immediate stop), immediate stop |
| `LineSensor.h` | LDR calibration, EMA filter, darkness 0–1, black/visible with hysteresis, calibration capture, calibration plausibility and source |
| `CalibrationStore.h` | 13-byte LDR calibration record for EEPROM: magic, version, CRC-8, plausibility; all-or-nothing load |
| `LineFollower.h` | PID on the left–right darkness difference, line loss, search, safe stop on timeout |
| `JunctionDetector.h` | bars (junctions) and station pads from the duration of "both black", re-arming |
| `Maneuver.h` | timed drives; pivots that end when the sensors find the new line (min / max time) |
| `RouteNavigator.h` | runs one mission leg along the route; fails safely on any deviation |
| `ObstacleSafety.h` | bounded HC-SR04 measurement (`EchoReading::measure`, injected pins/clock), reading classification, obstacle stop / sensor-fault state machine |
| `EmergencyStop.h` | E-stop latch (ready for an input; unavailable until wired) and the start button |
| `GripperController.h` | gradual servo motion, carry lock, freeze; honest grip verification |
| `PackageHandler.h` | pickup and delivery sequences, retries, timeouts |
| `MissionManager.h` | the 11-state mission machine with a transition table |
| `Telemetry.h` | `S:` `E:` `D:` `H` frames in a ring buffer, metered output; `S:` also repeated every `stateRefreshMs` (2 s) as periodic traffic, so a late or reconnected Arduino 2 learns the state (Phase 7, same frame format) |
| `StatusIndicator.h` | LED and buzzer patterns without `delay()` |
| `RobotController.h` | ties everything together; the safety arbiter |

Design rules: no dynamic memory, no `String`, no `delay()` in the loop (only the 10 µs
trigger pulse uses `delayMicroseconds`), `millis()`/`micros()`-wrap-safe timing, names in flash
(`PROGMEM`), one translation unit, no free functions besides `setup()`/`loop()` (the Arduino
builder's generated prototypes would precede the types). Vitest enforces the rules on every
`npm test`: every loop is bounded, there is one motor path, and every type is defined once.
`firmware:compile` additionally checks the linked binary for `malloc`/`free`/`new`.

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
  * an LDR calibration capture is running (`E:CALIBRATING`);
  * the line sensors are not calibrated (`E:SENSOR_UNCALIBRATED`). The simulator placeholder
    values shipped in `Config.h` **never** count — see § 7;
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
  * The periodic frames need about 64 B/s: a `D:` frame of ≤ 16 B every 250 ms, plus `H` every 500 ms.
  * A host test runs a complete mission while pumping only 2 bytes per 20 ms control period
    (100 B/s, far below the real loop rate). No frame is lost and the queue drains.
* **USB serial commands** are handled one byte per loop pass. A stream of input therefore
  cannot starve the control loop, the E-stop or the sonar polling.
* **EEPROM** holds the 13-byte LDR calibration record at address 0 (`calibrationEepromAddr`).
  An address that would not fit inside the 1 KB EEPROM is never read or written.
  It is written only on an explicit operator command while no mission runs, using
  `EEPROM.update`, which skips unchanged bytes.

### 3.1 Memory budget (ATmega328P, measured)

| | Used | Limit | Notes |
|---|---|---|---|
| Flash (avr-gcc 7.3.0, `-Os -flto`) | 23,890 B | 32,256 B (74.1 %) | `arduino-cli compile` reports 23,288 B (72 %) |
| Static SRAM (`.data` + `.bss`) | 985 B | 2,048 B (48.1 %) | `arduino-cli` reports 966 B; 1,063–1,082 B remain for the stack |
| Largest stack frames | 53 B `RobotController::report` (with the inlined `S:` repeat), 40 B `sense`, 34 B telemetry frames | | from `-fstack-usage` |
| Sum of **all** sketch stack frames | 755 B | 1,063 B | a very conservative bound: no real call chain nests them all |
| Dynamic memory | none | | the linked binary contains no `malloc`/`free`/`new` |

`setup()` fills the free RAM with a marker. The `d` diagnostics print **`stack never used`**:
the bytes the stack has never reached since boot. That is the measured SRAM safety margin,
including library and interrupt frames. The marker stops 32 bytes below the stack pointer of
`setup()`, which the timer0 interrupt may use at that point. Check it in Tinkercad (§ 8, test M2). It must stay
well above 100 B.

## 4. Wiring instructions

The existing circuit needs **no changes** to run this firmware. Two optional additions use
the free pins. The track and sensor mount must meet the geometry in § 4.4.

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

### 4.4 Track geometry requirements

The firmware reads the line with two LDRs (no centre sensor), so the track and the sensor
mount must satisfy the following. Simulator reference values are in brackets.

| Quantity | Symbol | Reference |
|---|---|---|
| tape width | `w` | 20 mm black tape (≈ 19 mm electrical tape) |
| distance from each LDR to the robot centre line | `o` | 15 mm (spacing 2·o = 30 mm) |
| radius of the floor area each LDR sees | `r` | ≈ 10 mm (depends on height and shroud) |
| LDR distance ahead of the drive axle | | 125 mm |

1. **Both sensors must see the tape edge while centred:** `o − r < w / 2` (reference
   15 − 10 = 5 mm < 10 mm).
   * Why: with the line between the sensors, both read *nearly* white. The follower treats
     this as "on the line" only while at least one sensor sees part of the tape (darkness ≥
     `presenceLevel` = 0.06).
   * If the spots miss the tape entirely, a perfectly centred robot reports `E:LINE_LOST`
     after 0.3 s and starts searching. Fix it by moving the LDRs closer together, using wider
     tape, or raising the LDRs a little (a larger spot).
2. **Steering needs the spot centres outside the tape:** `o > w / 2` (15 mm > 10 mm).
   Otherwise both sensors read black on a straight line and the error signal disappears.
3. **Capture range.** The line stays visible while its centre is within `o + r + w / 2` of
   the robot centre (reference 35 mm). Curve radii and speed must keep it there.
4. **Crossing bars (junctions).**
   * A bar must reach across **both** sensors: length ≥ 2·o + 2·r (50 mm). Use full
     perpendicular tape.
   * Both sensors must be black for `barMinMs` … `barMaxMs` (30 … 300 ms), i.e.
     `barMinMs ≤ (bar width + 2·r) / speed ≤ barMaxMs`. A 20 mm bar (40 mm with the spots)
     works from 0.13 m/s to 1.3 m/s.
   * Junctions at least `minJunctionSpacingMs` (0.5 s of travel) apart.
5. **Station pads.**
   * Width ≥ 2·o + 2·r (50 mm) [100 mm].
   * Long enough that both sensors stay black for at least `markerMs` (600 ms):
     `pad length + 2·r ≥ speed × 0.6 s` plus a margin. Reference: a 300 mm pad is enough up to
     ≈ 0.5 m/s.
   * Keep the black between `barMaxMs` and `markerMs` off the track: it is deliberately
     ignored.
6. **No side branches at decision points.** A branch that passes under one sensor only looks
   like a steering correction. Every decision point must present a bar across both sensors,
   or a pad.
7. **Ultrasonic height.** Mount the HC-SR04 above the package: in the simulator at 82 mm,
   with the package top at 58 mm. Otherwise the package at the pickup pad triggers the
   obstacle stop on the approach.

## 5. Arduino library requirements

| Library | Where it comes from | Pinned version | Tinkercad |
|---|---|---|---|
| `Servo` | Arduino library (`npm run firmware:setup`, or the IDE Library Manager) | 1.2.2 | built in |
| `SoftwareSerial` | part of the Arduino AVR core | core 1.8.8 | built in |
| `EEPROM` | part of the Arduino AVR core | core 1.8.8 | built in |

No other libraries. The code is plain C++11 (`-std=gnu++11`, as the Arduino builder uses):
no exceptions, RTTI, standard library, `auto`, `constexpr` or `nullptr`.

**Reproducible toolchain** (tested from a fresh `arduino-cli` setup on macOS; CI runs the same
on Linux):
```
brew install arduino-cli           # or https://arduino.github.io/arduino-cli/latest/installation/
npm run firmware:setup             # arduino:avr@1.8.8 (avr-gcc 7.3.0-atmel3.6.1-arduino7) + Servo@1.2.2
npm run firmware:compile
```
Without the toolchain, `firmware:compile` exits with code 2 and names what is missing. The
compile prints a warning if the installed versions differ from the pinned ones.

## 6. Tinkercad setup instructions

> **Status: not yet performed.** No automated access to Tinkercad was available, so this
> procedure is still a manual step.

1. **Back up first.**
   * In the Tinkercad dashboard, open the menu of the existing two-Arduino circuit and choose
     **Duplicate**.
   * Rename the copy, e.g. `… – Phase 6 firmware`, and work only in the copy. The original
     circuit stays untouched.
2. **Save Arduino 2's original code** before replacing it with the Phase 7 sketch
   ([`ARDUINO2_TELEMETRY.md` § 8](ARDUINO2_TELEMETRY.md#8-tinkercad-setup-and-test-procedure-manual)).
   1. In the copy, select **Arduino 2**, open **Code** → **Text**, and copy its code to a file
      (for example `firmware/arduino2/original_tinkercad.ino`).
   2. Note its `SoftwareSerial` pins and the baud rate in `begin(…)`. This firmware sends
      on **A3 → Arduino 2 D2 at 9600 baud**.
   3. If Arduino 2 uses a different baud rate, set `linkBaud` in `Config.h` to match, then
      run `npm run firmware:bundle`.
3. **Load Arduino 1.**
   1. Select **Arduino 1**, open **Code**, switch from **Blocks** to **Text**, and confirm
      the replacement.
   2. Open `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino`, copy the **whole file**
      (≈ 2,700 lines, beginning with `// ADR-1 Autonomous Delivery Robot`), and paste it.
4. **Compile.** Start the simulation. Tinkercad compiles first; a compile error appears
   under the code editor. Expect none: the same file compiles cleanly with the Arduino
   builder.
5. **Watch the boot output.** Open the **Serial Monitor** (115200 baud). Expect:
   * `CAL none stored: …`
   * `LDRs NOT calibrated: start is refused until you calibrate (c ... C)`
   * `ADR-1 Arduino 1 ready …`
6. **Calibrate the LDRs** (§ 7.1). Type `c` and press Enter. Drag both photoresistor light
   sliders to bright and then to dark (twice), type `C`, and expect `CAL ok, saved to EEPROM`.
   * Tinkercad may reset the simulated EEPROM when the simulation restarts. If
     `CAL none stored` appears again at the next start, recalibrate.
   * Alternatively, for repeated Tinkercad sessions, enter the values it printed in
     `Config.h`, set `ldrCalibrationMeasured = true`, and re-bundle.
7. Type `d` for live diagnostics, then run the manual tests in § 8. Tinkercad does not move
   the robot, so exercise the behaviour by hand:
   * the photoresistor light levels (bright = white floor, dark = black tape);
   * the object in front of the HC-SR04;
   * the start button.
8. **Save the copy** (Tinkercad autosaves; check the title shows *Saved*).

To use the Arduino IDE instead:
* **Modular layout:** open `firmware/arduino1/arduino1.ino`. The `src/` folder is compiled
  with it.
* **Bundle:** open the bundle folder.
* **Either way:** select *Arduino Uno* and upload.

## 7. Calibration procedure

All `[CAL]` values in `Config.h` are starting points copied from the simulator. They must be
measured on your robot, because they depend on the sensors, the motors and the floor.

### 7.1 LDR calibration (required — the robot refuses to start without it)

The white/black values shipped in `Config.h` are the simulator's (920 / 90). They are
**placeholders**. `ldrCalibrationMeasured = false` makes the firmware treat them as
uncalibrated, and every start is refused with `E:SENSOR_UNCALIBRATED`. There are two ways to
calibrate.

**A. Capture and save to EEPROM (recommended).** Over USB serial (115200 baud), with no
mission running:
1. Set `whiteReadsHigh` in `Config.h` to match your dividers (white floor gives the higher
   reading = `true`; check with `d`).
2. Send `c`. Starts are refused while capturing (`E:CALIBRATING`).
3. Slowly sweep **both** sensors across tape and floor for a few seconds.
4. Send `C`. The capture is accepted only if each sensor saw at least `minCalibrationSpan`
   (100) counts of contrast.
   * Accepted: `CAL ok, saved to EEPROM: white L/R … black L/R …`, and `E:CALIBRATED` on the
     link.
   * Rejected: `CAL FAILED …, unchanged` and `E:CALIBRATION_FAILED`.
5. At every boot the record is loaded (`CAL loaded from EEPROM: …`). It is rejected, and the
   robot stays uncalibrated, when:
   * it is missing (`CAL none stored`);
   * it is corrupt: bad CRC-8 or another version;
   * it was captured with the other `whiteReadsHigh` orientation;
   * its values are implausible.
6. `F` forgets the calibration: it erases the record and returns to the `Config.h` values.
   If those are declared measured (option B), the robot keeps running on them; otherwise
   starts are refused until you recalibrate. The message says which applies.

**B. Enter measured values in `Config.h`.** Send `d`, note `LDR raw L/R` over white floor and
over black tape, put them into `whiteLeft/Right` and `blackLeft/Right`, set
`ldrCalibrationMeasured = true`, and re-bundle. A valid EEPROM record still takes precedence
at boot. The boot line then reads `CAL loaded from EEPROM (overrides Config.h …)`: send `F`
once to fall back to the new `Config.h` values.

**Either way**, values must be plausible: every value within 0–1023, white − black ≥ 100 in
the direction `whiteReadsHigh` says. This catches swapped values and a rewired divider.

### 7.2 Remaining calibration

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

**Automated** (`npm test` → host tests: 110 tests, 570 checks; plus 12 static Vitest checks):
* **Motor control:**
  * direction mapping, idle output, speed limits / trim / dead band, acceleration limits;
  * zero-crossing with a pause, also when reversing right after an immediate stop;
  * per-wheel reversal in a pivot, an undelayed same-direction restart, immediate stop.
* **LDR calibration:**
  * placeholders rejected; measured config values accepted;
  * plausibility: range, contrast, orientation, swapped values;
  * capture accepted or refused;
  * EEPROM record round trip; blank / corrupt / wrong version / other orientation /
    implausible records rejected; every single-bit error detected;
  * controller: start refused during a capture and when uncalibrated; load at boot; forget;
    refused during a mission.
* **Line following:**
  * both white (line between the sensors), both black, left black, right black;
  * line loss, search and recovery;
  * search timeout → stop;
  * inverted divider and calibration capture.
* **Junctions:** bar once, marker after the dwell time, ambiguous broad black ignored,
  flicker bridging, pad under the sensors at start ignored.
* **Ultrasonic:**
  * classification: valid / no echo / no response / blind zone / out of range;
  * the bounded measurement loop against a simulated HC-SR04: valid echo, missing sensor
    (≤ 3 ms), 38 ms no-echo pulse (≤ 15 ms), ECHO stuck high, `micros()` wrap-around;
  * initial confirmation, stop on one reading, hysteresis, consecutive clear readings;
  * invalid readings never release; faults (timeouts, invalid); median filter.
* **Mission:** valid and invalid transitions, motion permissions, leg and mission timeouts.
* **Pickup and delivery:** pickup unverified vs. verified, empty grip → retries → failure,
  delivery requires a package, release not verified when the sensor still sees it, abort
  never opens, handling timeout.
* **Safety:**
  * E-stop priority, latch, reset rules, no restart;
  * an E-stop circuit already open at power-up latches before anything can move;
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
* **Telemetry:** frame formats, metering, priority room, overflow event, distance codes; a full
  mission at 2 bytes per control period without losing a frame; the periodic `S:` repeat
  (restarted by a change, low priority, can be disabled). The receiving side and the link end
  to end are tested in the Arduino 2 suite (`firmware/test_arduino2/`).
* **Static (Vitest, `tests/unit/firmware.test.js`):**
  * the bundle is current, holds every module once, defines every type once, and has no
    free functions besides `setup`/`loop`;
  * only standard libraries; no exceptions / STL / `auto` / `constexpr`;
  * no `malloc`, `new`, `String`, `tone()`, `delay()` or `pulseIn()`; every loop bounded;
  * a single motor path behind the safety block, with the layer priority order;
  * the Tinkercad pin map; E-stop and grip sensor marked as not installed; the LDR
    placeholders uncalibrated.

**Manual — Tinkercad** (light sliders and the HC-SR04 object):

| # | Do | Expect |
|---|---|---|
| M1 | Start the simulation (no calibration yet), press START | `LDRs NOT calibrated` on the Serial Monitor; LED short flash every 2 s (not ready); START refused (3 beeps), `E:SENSOR_UNCALIBRATED`; motors 0 |
| M2 | Type `d` | a diagnostics line every 0.5 s; `cal 0`; `stack never used` ≥ 100 (note the value) |
| M3 | Type `c`, press START, sweep both light sliders bright ↔ dark, type `C` | START refused while capturing (`E:CALIBRATING`); then `CAL ok, saved to EEPROM`, `E:CALIBRATED`, `cal 1` |
| M4 | Type `c`, leave the sliders still, type `C` | `CAL FAILED (not enough contrast), unchanged`; `cal` unchanged |
| 1 | (calibrated) Restart the simulation | LED blinks 1 Hz once the sonar has seen 3 clear readings; `CAL loaded from EEPROM` (or recalibrate, § 6 step 6); motors 0 |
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
| 13 | Type `F`, then press START | `CAL forgotten`; START refused, `E:SENSOR_UNCALIBRATED` |
| 14 | After the tests, type `d` again | `stack never used` still ≥ 100 (the SRAM margin after a full exercise) |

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
* **HC-SR04.**
  * Single narrow beam; soft or angled surfaces may not echo.
  * A package taller than the beam's lower edge at the pickup triggers the obstacle stop on
    the approach (§ 4.4, item 7).
  * Waits are bounded but blocking (≤ 15 ms per 60 ms).
  * Some HC-SR04 clones hold ECHO high for up to ≈ 200 ms after a "no echo" pulse. The next
    reading then finds ECHO still high, classifies it as invalid (never as clear), and after 2
    such readings reports `SENSOR_FAULT`. If that happens in open space, raise
    `ultrasonicPeriodMs` or use a genuine module.
* **LDR calibration.**
  * The capture stores what the sensors saw during the sweep. Ambient light changes still
    shift the readings, so recalibrate under the lighting you run in.
  * Tinkercad's simulated EEPROM may not persist between simulation runs.
* **Telemetry.** Interrupts are off during SoftwareSerial transmission, so the servo can
  jitter slightly while frames are sent. Phase 7 kept 9600 baud: both ends use it, and the
  measured load is about 80 B/s (≈ 8 % of the link). 19200 would halve the per-byte
  interrupt-off time, but needs both sketches changed and is not verified in Tinkercad.
* **Tinkercad.** It does not simulate a moving robot, motor dynamics or a track. Timing in
  Tinkercad is slower than real time and approximate. Only the I/O behaviour can be checked
  there.
* **Arduino 2 display.** Mission state names such as `NAVIGATING_TO_DELIVERY` are longer
  than the 16-character LCD line. Arduino 2 (Phase 7) shows 16-character labels instead
  (`RX_STATE_LABELS` / `RX_EVENT_LABELS` in `firmware/arduino2/src/RxCommon.h`).
* **Arduino 2 link not verified in Tinkercad or on hardware.** The Phase 7 receiver listens
  on D2 at 9600 baud, matching this firmware. The link is tested end to end on the host only;
  the original Tinkercad Arduino 2 code was never copied into this repository.

## 10. How to deploy

| Target | Steps |
|---|---|
| **Tinkercad** | paste `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino` into Arduino 1 (Text mode), see § 6 |
| **Arduino IDE** | open `firmware/arduino1/arduino1.ino` (or the bundle), board *Arduino Uno*, Upload |
| **arduino-cli** | `npm run firmware:setup` then `arduino-cli compile --fqbn arduino:avr:uno firmware/arduino1` and `arduino-cli upload -p <port> --fqbn arduino:avr:uno firmware/arduino1` |
| **This repository** | `npm run firmware:setup` once, then `npm run firmware:compile`: builds `firmware/build/avr/arduino1.hex`, checks for dynamic memory, prints flash / SRAM use, and cross-checks with `arduino-cli compile` |

After editing anything under `firmware/arduino1/`:
1. Run `npm run firmware:bundle`.
2. Run `npm run validate`: all tests, the bundle check, both Uno compiles, the build and E2E.
   GitHub Actions (`.github/workflows/ci.yml`) runs the same on every push and pull request.

`npm test` fails if the bundle is stale.

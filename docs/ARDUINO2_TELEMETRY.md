# Arduino 2 — LCD Telemetry Display (Phase 7)

Arduino 2 receives the telemetry that Arduino 1 (the robot controller, Phase 6) sends, and
shows it on a 16×2 LCD. It is an independent display unit:
* the link is one-way (Arduino 1 → Arduino 2);
* Arduino 1 never waits for Arduino 2;
* nothing on Arduino 2 can start, stop or slow the robot.

> **Validation status (what has actually been run).**
> * **Host tests:** 39 C++ tests (`npm test`, suite "Arduino 2 + link"), built with `-Werror` and
>   AddressSanitizer + UBSan. They include an end-to-end link test: the real Arduino 1
>   `Telemetry` code sends through a 9600-baud wire model and a 63-byte receive buffer into the
>   real Arduino 2 receiver.
> * **Static checks:** 9 Vitest checks on the sources and the bundle.
> * **Uno compile:** the exact Tinkercad file compiles for the ATmega328P with the repository's
>   avr-gcc build and with `arduino-cli compile` (§ 7).
> * **Golden replay:** 7 scenarios are run through the compiled firmware (C++) and through the
>   browser port (JavaScript). Both transcripts must equal the committed `*.golden` files: every
>   LCD frame, character count, counter and pumped byte (§ 11).
> * **Browser simulation:** the same Arduino 1 → Arduino 2 chain runs in the simulator and is
>   shown as an LCD panel (§ 10). It is tested by unit, integration and Playwright E2E tests.
> * **NOT done:** it has **not** been run in Tinkercad, and **not** on hardware. No Tinkercad
>   access was available. The LCD itself, the contrast, the button, the real SoftwareSerial
>   timing and the two-board link are unverified. The browser simulation is a model of the
>   firmware, not evidence that the circuit works. Follow § 8 to run it.

## 1. Architecture

```
 Arduino 1 (robot)                                Arduino 2 (display)
 RobotController ─► Telemetry (ring buffer) ─►  A3 TX ═══ 9600 baud ═══► D2 RX  SoftwareSerial (63 B buffer)
                     2 bytes per loop pass                                  │  ≤ 64 bytes per loop pass
                                                                            ▼
                                       LineAssembler ─► FrameParser ─► TelemetryModel (link, freshness)
                                                                            │
                         ScreenButton (D4) ─► TelemetryDisplay ─► ScreenRenderer ─► LcdShadow ─► LiquidCrystal
                                                                  (pure, 2×16)    (writes only changed chars)
```

| Module (`firmware/arduino2/src/`) | Role |
|---|---|
| `RxCommon.h` | Wire name tables (same order as Arduino 1), LCD labels, integer/age helpers |
| `RxConfig.h` | Pin map and every tunable number (timeouts, refresh rate, value ranges) |
| `FrameParser.h` | `LineAssembler`: bounded lines, `\r` tolerated, over-long and noisy lines rejected. `FrameParser`: exact syntax |
| `TelemetryModel.h` | Applies valid frames. Owns the link status, data freshness, mission progress and error counters |
| `Screens.h` | The five screens as a pure function, plus `LcdShadow`, which diffs against the shown text |
| `TelemetryDisplay.h` | `ScreenButton` (debounce, held-at-boot lock-out) and the loop-pass API |
| `arduino2.ino` | Pins, `LiquidCrystal`, `SoftwareSerial`, the USB debug console |

**Rules:**
* No `delay()`, no dynamic memory, no `String`. All timing uses `millis()` and is wrap-safe.
* Every loop is bounded: at most `maxBytesPerLoop` = 64 bytes per pass (only those already
  buffered when the pass starts), and at most one USB
  command per pass.
* `lcd.clear()` is called once, in `setup()`.
* Only the sketch touches pins or the clock; the modules are hardware-independent.

## 2. Pin map and pin-conflict check

The link and LCD pins are the existing Tinkercad circuit's and are **unchanged**.

| Pin | Use | Note |
|---|---|---|
| D0 / D1 | USB serial, 115200 baud | debug console only (§ 6) |
| **D2** | **link RX ← Arduino 1 A3** | SoftwareSerial, pin-change interrupt PCINT18 (port D) |
| **D3** | SoftwareSerial TX (**new, unused**) | the library needs a TX pin; leave it **unconnected** |
| **D4** | **screen button to GND** (**new**) | `INPUT_PULLUP`, momentary push button |
| D5–D7 | free | |
| **D8** | LCD RS | |
| **D9** | LCD E | |
| **D10–D13** | LCD D4–D7 | D13 also drives the on-board LED. It flickers with LCD writes, which is harmless |
| A0–A5 | free | |

**Conflict check** (also enforced by `tests/unit/firmwareArduino2.test.js`):
* **One job per pin:** every pin has exactly one use, and D0/D1 stay with USB.
* **D3 and D4 were unused before.** D3 is a PWM pin, but nothing uses `analogWrite` or
  `tone()` on Arduino 2.
* **No timer conflicts:** Arduino 2 has no Servo and no PWM. SoftwareSerial uses pin-change
  interrupts only. `millis()` (Timer0) is the only timer in use.
* **D4 cannot fight the link:** it is polled, not interrupt-driven, so it cannot share the
  port D pin-change vector with D2.

## 3. Telemetry protocol

ASCII, one frame per line, terminated by `\n`. A `\r` before the `\n` is tolerated. This is
the protocol Arduino 1 already used; nothing was renamed or reformatted.

| Frame | Meaning | Rate (Arduino 1 defaults) |
|---|---|---|
| `S:<STATE>` | Mission state. One of 11 names, e.g. `S:NAVIGATING_TO_DELIVERY` | on every change, at boot, **and every 2 s** (new, see below) |
| `E:<EVENT>` | Event. One of 38 names, e.g. `E:OBSTACLE`, `E:ESTOP` | when it happens |
| `D:<l>,<r>,<d>` | Raw LDRs 0–1023 and distance in cm. `-1` = no echo in range, `-2` = no valid reading / fault | every 250 ms |
| `H` | Heartbeat | every 500 ms |

**The one protocol change: a periodic `S:` repeat** (`Config.h → stateRefreshMs = 2000`, 0 turns it off).

* **Problem:** Arduino 1 used to send `S:` only on a change. An Arduino 2 that starts later,
  is reset, or loses the link would not know the state until the next change, which can be
  minutes away.
* **Backward compatibility:** the repeat is the identical `S:<STATE>` frame. Any receiver that
  only expects `S:` on a change just sees the same state again. No frame type, name or field
  changed.
* **Traffic:** the repeat is queued as low-priority periodic traffic in Arduino 1's ring
  buffer. It is admitted only while 48 bytes stay free for `S:`/`E:` changes; if it does not
  fit, it is retried on the next control tick. The queue itself is first-in first-out, so an
  `E:` queued right after a repeat waits for it (≈ 25 ms at 2 bytes per pass). It adds at most
  about 13 B/s.
* **Tests:** `telemetry_repeats_the_current_state_for_a_receiver_that_joins_late` and
  `telemetry_state_repeat_is_periodic_traffic_and_can_be_disabled` and
  `telemetry_a_state_repeat_that_did_not_fit_is_retried_without_waiting_a_full_period`. The existing test
  "a full mission at only 2 bytes per control period loses no frame" still passes.
* **Effect on the robot:** none on its control. The change is about 20 lines in `Telemetry.h`,
  `Config.h` and one call in `RobotController::report()`.

**Accepted lines.** A line is accepted only if it matches exactly:
* the name comes from Arduino 1's table (checked textually by Vitest and end-to-end by
  `link_every_arduino1_state_and_event_arrives_with_the_same_meaning`);
* there are exactly three integer fields, with at most 5 digits each;
* the LDR values are 0–1023 and the distance is −2…500.

**Rejected lines** are dropped, counted and never applied partially:

| Code (Diagnostics screen) | Cause |
|---|---|
| `FORM` | wrong syntax: missing field, extra character, empty name, lower case, … |
| `TYPE` | not an `S` / `E` / `D` / `H` frame |
| `NAME` | an `S:` / `E:` name Arduino 1 never sends |
| `RNGE` | `D:` value out of range |
| `LONG` | longer than 32 characters. It is discarded up to its `\n`, so a missing newline cannot lock the receiver |
| `BYTE` | a control or non-ASCII byte inside the line: noise, or a wrong baud rate |

## 4. Link reliability

* **Non-blocking reception.** Each loop pass reads only the bytes already buffered when it
  starts, at most 64, which covers the whole SoftwareSerial buffer (63 bytes usable). Nothing
  waits for data.
* **Link status.**
  * `WAIT`: until the first valid frame.
  * `OK`: while valid frames keep arriving.
  * `LOST` (**NO LINK**): after `linkTimeoutMs` = 1500 ms without one, which is 3 missed
    heartbeats.
  * Only complete, valid frames count, so noise cannot keep a dead link alive.
  * The first valid frame after a loss returns to `OK` by itself.
* **No stale values shown as live.**
  * Sensor values are shown only while the link is `OK` and the last `D:` frame is younger than
    `dataStaleMs` = 1000 ms (4 periods). Otherwise the screen shows `DATA STALE` or `NO LINK`
    with dashes.
  * The state becomes "unknown" (`STATE ?`) whenever an `S:` change may have been missed:
    * after a link loss;
    * after any rejected line (it may have been the `S:`);
    * after a receive-buffer overflow;
    * after `E:TLM_OVERFLOW` (Arduino 1 itself dropped a frame).

    It stays unknown until the next valid `S:`, which arrives within 2 s thanks to the repeat.
    The cost is that a single noisy line shows `STATE ?` for up to 2 s. Mission progress also
    restarts from the first known state, so a `!x!` marker never refers to an unseen mission.
  * The last event keeps its age and is marked `OLD` while the link is down.
* **Buffer overflow.**
  * `link.overflow()` is checked every pass, before and after reading. An overflow is counted
    (`OV`), and the half-assembled line is dropped.
  * The pass reads only the bytes buffered when it started. On an overflow these all come
    before the gap; bytes that arrive later are left for the next pass. So the line assembler
    is reset exactly at the gap, and two partial lines cannot be glued into one valid frame.
    This ordering is checked statically by Vitest; the host link test drains instantly and
    cannot show it.
  * Sizing: bursts arrive at the wire rate (about 960 B/s), so the 63-byte buffer lasts at least
    65 ms. Arduino 2's slowest loop pass, a full 32-character LCD redraw, takes about 7 ms.
    Arduino 1 averages about 80 B/s.
  * Tested: a whole mission with Arduino 2 draining only every 50 ms gives 0 overflows, and a
    2 s stall overflows, is reported and resynchronises.
* **Rapid frames.** Back-to-back frames in the same millisecond are all applied in order
  (test: 222 frames in one burst).
* **No checksum.** The protocol has none, and adding one would change the frame format.
  * A single flipped bit **inside a digit** can still form a valid number ('5' → '7'), so a
    corrupted `D:` value can be shown. It is always in range.
  * Names cannot be confused this way.
  * On a short wired link at 9600 baud, bit errors are rare. The noise test (3 % corrupted
    bytes) shows the receiver never locks up and recovers by itself.

## 5. LCD screens

Press the **D4 button** to go to the next screen (1 → 2 → … → 5 → 1).
* The press is debounced (30 ms).
* A button already held at power-up is ignored until it is released.
* Holding the button does not repeat.
* A screen change is drawn at once. Otherwise the LCD is refreshed every 200 ms, and only the
  characters that changed are written. There is no `clear()`, so nothing flickers.

```
1 MAIN            2 SENSORS         3 MISSION         4 EVENTS          5 DIAGNOSTICS
┌────────────────┐┌────────────────┐┌────────────────┐┌────────────────┐┌────────────────┐
│TO DELIVERY     ││L  512  R  498  ││MSN CARRYING    ││!EVENT      12s ││LNK OK   RX0.2s │
│LINK OK         ││DIST  34cm      ││*P  [C]  D   OK ││OBSTACLE        ││ER  3 OV  0 FORM│
└────────────────┘└────────────────┘└────────────────┘└────────────────┘└────────────────┘
```

| Screen | Line 1 | Line 2 |
|---|---|---|
| 1 Main | state label (`TO PICKUP`, `PICKING UP`, `PKG SECURED`, `TO DELIVERY`, `DELIVERING`, `DELIVERED`, `TO END`, `COMPLETED`, `FAILED`, `ABORTED`, `IDLE`), or `STATE ?` | `LINK OK` / `NO LINK 12s` / `WAIT LINK` |
| 2 Sensors | `L ####  R ####` (raw LDRs) | `DIST ###cm` / `DIST NO ECHO` / `DIST FAULT`. When not live: dashes and `DATA STALE` / `NO DATA YET` / `NO LINK …` |
| 3 Mission | `MSN` + phase: `PICKUP`, `CARRYING`, `DELIVERY`, `TO END`, `COMPLETED`, `FAILED`, `ABORTED`, `IDLE` | Progress P(ickup) › C(arrying) › D(elivery) › OK. `*x` = done, `[x]` = current, `!x!` = where a failed or aborted mission stopped |
| 4 Events | `EVENT` / `!EVENT` (a safety event: E-stop, obstacle, sensor fault, failures, timeouts), `OLD` when the link is down, and the age | the event label, e.g. `E-STOP`, `OBSTACLE`, `PICKUP FAILED`, `GRIP UNVERIFIED` |
| 5 Diagnostics | link status and the time since the last valid frame | `ER` rejected lines, `OV` buffer overflows, the last error code (§ 3) |

Ages read `0.3s` below 10 s, `12s` below 1000 s, and `>999s` beyond.

## 6. Arduino 1 ↔ Arduino 2 integration analysis

| Aspect | Finding |
|---|---|
| Baud rate | 9600 on both sides. Vitest checks `Config.h` against `RxConfig.h` |
| SoftwareSerial pins | Arduino 1: A3 TX (A2 RX, unused). Arduino 2: D2 RX (D3 TX, unused). Only A3 → D2 and GND ↔ GND are wired |
| Message format | Unchanged. Every state and event name round-trips with the same meaning (end-to-end test) |
| Message rate | `D:` 4/s, `H` 2/s, `S:` repeat 0.5/s, plus changes. About 80 B/s on average, about 8 % of the 9600-baud link |
| Buffer overflow | Arduino 1 meters 2 bytes per loop pass and keeps 48 B reserved for `S:`/`E:` (Phase 6). Arduino 2: § 4 |
| Arduino 1 timers | SoftwareSerial **TX** disables interrupts for about 1 ms per byte. That delays Servo (Timer1) interrupts, so the gripper can jitter slightly while frames are sent. This was already the case in Phase 6 and is documented in `ARDUINO1_FIRMWARE.md` § 9. The `S:` repeat adds about 13 B/s, roughly 1.3 % more interrupt-off time. The motor PWM (Timer2 hardware, D3/D11) is unaffected |
| Arduino 1 blocking | Telemetry never blocks the control loop: at most 2 bytes (about 2 ms) per pass, frames are queued, and a full queue drops periodic frames first. Motor and safety logic run before the pump in every pass |
| Arduino 2 timers | SoftwareSerial **RX** holds interrupts off for about 1 ms per received byte. The Timer0 overflow stays pending, so `millis()` is delayed but not lost. LiquidCrystal uses `delayMicroseconds` (about 0.2 ms per character), well inside the buffer budget |

## 7. Build and memory

```bash
npm run firmware:setup      # once: arduino:avr 1.8.8, Servo 1.2.2, LiquidCrystal 1.0.7 (pinned)
npm run firmware:bundle     # regenerate firmware/dist/arduino{1,2}_tinkercad/*.ino
npm run firmware:compile    # compile both bundles for the Uno, report flash / SRAM
npm test                    # Vitest + both C++ host-test suites
```

Measured on macOS, avr-gcc 7.3.0 (arduino:avr 1.8.8):

| Arduino 2 | Repository build (`-Os -flto`) | `arduino-cli compile` |
|---|---|---|
| Flash | 11,886 / 32,256 B (36.8 %) | 11,274 B (34 %) |
| Static SRAM | 791 / 2,048 B (38.6 %), 1,257 B left for the stack | 770 B (37 %) |
| Dynamic memory | none (no `malloc`/`free`/`new` in the binary) | |

The display strings (`"LINK OK"`, …) are in SRAM. If SRAM ever becomes tight, they can move to
flash with `F()` or `PROGMEM`; the name and label tables already are in flash.

## 8. Tinkercad setup and test procedure (manual)

> Do **not** edit the original circuit. Every step below happens in a **copy**.

1. **Back up.** In Tinkercad, open the design list. On the project, choose **Duplicate**, and
   rename the copy, e.g. `ADR-1 Phase 7 test`. Work only in the copy.
2. **Save Arduino 2's old code.** In the copy, select Arduino 2, open **Code → Text**, and copy
   its code into a file outside Tinkercad.
3. **Check the existing wiring** against § 2. It must not change:
   * Arduino 1 **A3** → Arduino 2 **D2**, and **GND ↔ GND** between the boards;
   * LCD RS D8, E D9, D4–D7 on D10–D13;
   * RW, VSS and K to GND, VDD to 5 V;
   * VO to the potentiometer wiper (pot ends to 5 V and GND);
   * A to 5 V through 220 Ω.
4. **Add the screen button.** Place a pushbutton. Wire one leg to **Arduino 2 D4** and the
   diagonal leg to **GND**. No resistor is needed (internal pull-up). Leave **D3 unconnected**.
5. **Arduino 2 code.** Paste all of `firmware/dist/arduino2_tinkercad/arduino2_tinkercad.ino`
   (Text mode, replacing everything). If Tinkercad offers Blocks, keep Text.
6. **Arduino 1 code.** Paste `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino`. It
   contains the `S:` repeat. Calibrate as in `ARDUINO1_FIRMWARE.md` § 7.1.
7. **Start Simulation.** Both sketches compile in Tinkercad's own compiler. **This is not yet
   verified:** Tinkercad's toolchain is older than avr-gcc 7.3, and the code avoids `auto`,
   `constexpr`, `nullptr`, `float` (Arduino 2) and free functions for that reason.

Manual tests (expected result in brackets):

| # | Action | Expected |
|---|---|---|
| T1 | Start simulation, Arduino 1 running | Screen 1 shows `IDLE` and `LINK OK` within about 2 s. Before that it shows `WAIT LINK` |
| T2 | Press the D4 button 5 times | Screens 2, 3, 4, 5, then 1 again. No flicker |
| T3 | Screen 2, move the LDR light sliders | `L`/`R` values follow within about 0.5 s |
| T4 | Screen 2, move the HC-SR04 object / out of range | The distance in cm follows. Out of range shows `DIST NO ECHO` |
| T5 | Start the mission (Arduino 1 button) | Screen 1: `TO PICKUP`. Screen 3: `[P]` |
| T6 | Bring the obstacle close | Screen 4: `!EVENT` and `OBSTACLE`, age counting |
| T7 | Delete the A3 → D2 wire (or stop Arduino 1) | After about 1.5 s: `NO LINK <age>`. Screen 2 shows dashes |
| T8 | Restore the wire | `LINK OK` within about 0.5 s. The state reappears within 2 s, without a state change |
| T9 | Serial Monitor of Arduino 2 (115200), send `v` | Echo of the raw frames. `?` prints the counters |
| T10 | Screen 5 during all of the above | `ER 0 OV 0` on a clean link |

Record the results (pass/fail, and the Tinkercad compile output) in the Phase 7 PR.

## 9. Known limitations

* **Not run in Tinkercad or on hardware** (see the status box at the top).
* **No checksum on the wire** (§ 4): a rare bit error inside a digit can show a wrong but
  in-range value.
* **Tinkercad timing is approximate and slower than real time.** The 1.5 s timeout may need to
  be raised if Tinkercad stalls under load. It is set in `RxConfig.h → linkTimeoutMs`.
* **LCD contrast** depends on the potentiometer. A blank or all-blocks display is a contrast
  problem, not a firmware one.
* **The on-board LED (D13)** flickers with LCD writes, because LCD D7 shares the pin.
* **Gripper jitter.** Arduino 1's servo may jitter slightly while telemetry is sent; this is a
  SoftwareSerial TX limitation (§ 6).
* **The browser robot is not driven by the firmware.** The simulator's own controllers
  (Phases 2–5) drive the robot; the firmware's C++ control code does not run in the browser.
  Only the telemetry and display path (§ 10) is the firmware's logic. § 10.3 lists where the
  simulator's parameters differ from `Config.h`.
* **Simulated events are observations.** The simulator raises an event when it sees the
  matching change (§ 10.2), not from the firmware module that raises it on the robot. For
  example, `E:JUNCTION` is sent when the route step advances, not when a black bar is detected.
* **Events the simulator never sends:** `START_REFUSED`, `LINE_END`, `JUNCTION_MISSED`,
  `ROUTE_MISMATCH`, `TURN_FAILED`, `GRIP_EMPTY`, `HANDLING_TIMEOUT`, `LEG_TIMEOUT`,
  `MISSION_TIMEOUT`, `GRIPPER_LOCKED`, `ROUTE_INVALID`, `SENSOR_UNCALIBRATED`, `CALIBRATING`,
  `CALIBRATED`, `CALIBRATION_FAILED`. They come from firmware checks the simulator does not
  model, or that it models differently (calibration, route validation, leg timeouts, the grip
  sensor, start refusal). Arduino 2 handles all of them (golden replay and host tests).
  `tests/unit/telemetryParity.test.js` checks this list against the code.
  `TLM_OVERFLOW` is sent by the simulated Arduino 1 telemetry queue itself, as on the board.
* **Duplicate failure events.** On the board, some failures are reported twice: once by the
  module and once by `failMission`. Examples are `E:LINE_FAILED` and `E:PICKUP_FAILED`, which
  `GRIP_EMPTY` may precede. The simulator sends each failure once.
* **Driving outside a mission.** The simulator can drive without a delivery mission: line
  following with **L**, *navigate to station*, or a Phase 4 station tour. The firmware cannot.
  The simulated Arduino 1 then reports `S:IDLE`, with safety events and `D:` values only, and
  no line or route events.
* **Arduino 1's sending rate.** The firmware writes 2 bytes per loop pass, so its real rate
  depends on how fast `loop()` runs. The simulation sends at the full wire rate (960 B/s) and
  never faster. A clean mission uses about 80 B/s, so neither rate is a limit.
* **Wire noise is a model.** One random bit per corrupted byte, on about 3 % of bytes. Real
  noise (bursts, framing errors) can look different.

## 10. Browser simulation integration

The browser simulation runs the same telemetry chain as the two boards, in simulated time. The
dashboard shows Arduino 2's LCD as a panel (**Arduino 2 · LCD**).

### 10.1 Architecture

```
 Simulation step (fixed 1/120 s), hooks in priority order:
   WORLD 0 → SAFETY 10 → AUTONOMY 20 → PACKAGES 25 → MANUAL 30 → TELEMETRY 40 → Robot.update

 TelemetryLinkSystem (src/telemetry/TelemetryLinkSystem.js), the TELEMETRY hook:
   every 20 ms   TelemetryBridge.report()  ── observes safety, line, navigation, mission
                     │  (the calls RobotController::begin/report makes on Telemetry)
                     ▼
                 Arduino1Telemetry  (port of Telemetry.h: 128 B ring, 48 B priority room)
                     │  pump(bytes the wire can take now)
                     ▼
                 SerialLink  (9600 baud = 1.04 ms/byte, never earlier than written,
                     │        63 B RX buffer, overflow flag, cut, seeded bit-flip noise)
                     ▼
   every step    Arduino 2 loop pass (order of arduino2.ino):
                   read ≤ 64 buffered bytes → overflow? → update(now, D4)
                 Arduino2Display = LineAssembler + FrameParser + TelemetryModel
                                   + ScreenButton + renderScreen + LCD diff
                     │
                     ▼  frozen snapshot
                 createTelemetrySnapshot → Dashboard.updateArduinoLink → LCD panel
```

**Rules:**
* `src/telemetry/` has no DOM and no Three.js. It runs headless in Vitest.
* Both Arduinos use the simulation clock: `millis()` is the whole number of simulated
  milliseconds. Pausing the simulation pauses them. The same inputs always give the same LCD.
* The hook runs after every controller, so the telemetry reports the state that step produced.
* The panel controls act in simulated time. **D4 · next screen** holds the button for 80 ms
  (above the 30 ms debounce), and clicks are queued. **Cut link / Restore link** removes or
  restores the A3 → D2 wire. **Noise on/off** flips one bit in about 3 % of bytes, with a fixed
  seed. **Stall A2 2 s** skips Arduino 2's loop so that its receive buffer overflows.

| Module (`src/telemetry/`) | Port of |
|---|---|
| `protocol.js`, `config.js` | `FwCommon.h`, `RxCommon.h`, `Config.h`, `RxConfig.h` (tables and constants) |
| `Arduino1Telemetry.js` | `arduino1/src/Telemetry.h` |
| `TelemetryBridge.js` | `RobotController::begin` / `report` (what is sent, and in which order) |
| `SerialLink.js` | SoftwareSerial wire and receive buffer (model) |
| `FrameParser.js` | `arduino2/src/FrameParser.h` |
| `TelemetryModel.js` | `arduino2/src/TelemetryModel.h` |
| `LcdScreens.js` | `arduino2/src/Screens.h` (screens and `LcdShadow`) |
| `Arduino2Display.js` | `arduino2/src/TelemetryDisplay.h` |
| `TelemetryLinkSystem.js` | `arduino2.ino` loop and the board-to-board wiring |

### 10.2 Firmware-to-simulation mapping

| Firmware behaviour | In the simulation |
|---|---|
| Mission states (11) | `DeliveryMissionManager` uses the same 11 names. The LCD shows the firmware labels |
| Motor direction and speed | Simulated L293D motors (Phase 1), same PWM limits as `Config.h` (§ 10.3) |
| Line following | Simulated LDRs and follower (Phase 2). `D:` carries the raw LDR values, clamped to 0..1023 |
| Ultrasonic distance | Simulated HC-SR04 (Phase 3). `D:` is the median of the last three valid readings (`filteredMm()`), `-1` no echo, `-2` fault or no reading yet |
| Obstacle stop / resume | `ObstacleSafety` states → `E:OBSTACLE`, `E:CLEAR`, `E:SENSOR_FAULT`, `E:SENSOR_OK` |
| E-stop | latch / reset → `E:ESTOP`, `E:ESTOP_RESET` |
| Line loss | follower `SEARCHING` / `FOLLOWING` / `FAILED` → `E:LINE_LOST`, `E:LINE_FOUND`, `E:LINE_FAILED` |
| Junctions and markers | route step advanced → `E:JUNCTION`; station marker → `E:MARKER` |
| Servo, pickup and delivery | Phase 5 gripper and mission. `PACKAGE_SECURED` → `E:GRIP_UNVERIFIED`, `DELIVERY_CONFIRMED` → `E:RELEASE_UNVERIFIED` (no grip sensor, as in the firmware default) |
| Failures | `FAILED` during pickup / delivery → `E:PICKUP_FAILED` / `E:RELEASE_FAILED` |
| Operator stop / E-stop | `ABORTED` by the operator → `E:OPERATOR_STOP`. By the E-stop → `E:ESTOP` only, then `S:ABORTED` (`onEstop()` adds no event) |
| Boot | `E:BOOT`, `S:IDLE` |
| Periodic telemetry | `D:` every 250 ms, `H` every 500 ms, `S:` repeat every 2 s, measured as in `Telemetry::schedule` |
| Several changes in one control step | every event is sent, then only the final state (`takeChanged`), as on Arduino 1 |
| Arduino 2 parser, timeout, NO LINK, recovery, 5 screens, D4 | Ported firmware logic, checked by the golden replay (§ 11) |

**What the golden replay does and does not cover.** It checks two parts against the compiled
firmware:
* the Arduino 1 telemetry queue (`Arduino1Telemetry`);
* the whole Arduino 2 receiver (parser, model, screens, button, LCD diff).

Two parts are simulator-side models and are checked by unit and integration tests only:
* **`TelemetryBridge`**, which decides which events and states are sent by watching the
  simulator;
* **`SerialLink`**, the wire timing.

### 10.3 Parameters: same and different

`tests/unit/telemetryParity.test.js` reads the firmware headers. It fails if a shared value
drifts, or if a documented difference changes.

**Same value in the simulator and in `Config.h`:**
* Obstacle detection:
  * stop distance 15 cm and resume distance 20 cm;
  * range 200 cm and blind zone 2 cm;
  * ultrasonic period 60 ms;
  * 3 clear readings to resume, 2 failed readings to fault.
* Line following:
  * control and LDR period 20 ms;
  * base PWM 150, search PWM 100;
  * line loss after 300 ms.
* Navigation: junction turn PWM 110, station marker dwell 600 ms.
* Gripper and handling: gripper 25° open and 90° closed, pickup creep PWM 90, hand-off pause
  500 ms.
* LDR readings: white 920, black 90.
* Telemetry: every table, period, buffer size and range.

**Deliberately different** (simulator defaults kept; changing them would change the tuned
Phase 2–5 behaviour):

| Parameter | Simulator | Firmware | Why |
|---|---|---|---|
| Line search timeout | 5000 ms | 4000 ms | Simulator tuned for its track geometry |
| Servo speed | 150 °/s | 90 °/s | Simulated SG90 model; the firmware ramps slower, which is gentler on the real servo |
| Pickup retries | 2 | 1 | Simulator demonstrates the retry path |
| Package handling timeout | 15000 ms | 8000 ms | Simulated gripper phases are longer |
| PID kp / kd | 260 / 12 | 160 / 8 | Different error scale (simulator: metres of offset; firmware: normalised LDR difference) |

So the times *inside* a pickup or a line search can differ from the robot. The **mission state
sequence and the event types** are the same. Within one control step, events go out in the
firmware's category order:
1. safety;
2. the operator's start and stop;
3. line and route;
4. package.

The differences in which events are sent are listed in § 9.

## 11. Tests

| Command | What it runs |
|---|---|
| `npm test` | Vitest (all JS tests), then both C++ host suites and the golden replay |
| `npm run test:js` | Vitest only |
| `npm run test:firmware` | C++ host suites (Arduino 1, Arduino 2 + link) and the golden replay |
| `node firmware/tools/host-tests.mjs --update-golden` | Rewrite `firmware/test_replay/scenarios/*.golden` from the **firmware** (review the diff) |
| `npm run test:coverage` | Vitest with coverage |
| `npm run test:e2e` | Playwright, including `tests/e2e/phase7.spec.js` |
| `npm run validate` | All of the above, plus `firmware:check`, `firmware:compile` and `build` |

**Golden replay.** `firmware/test_replay/replay_main.cpp` runs a scenario script (`*.scn`)
through the real `Telemetry.h` and `TelemetryDisplay.h`. `tests/support/telemetryReplay.js`
runs the same script through the JavaScript port. Both transcripts must equal the committed
`*.golden` file. The 7 scenarios cover:
1. every screen;
2. parser errors, including `0x7E` / `0x7F` and over-long lines;
3. link loss and the age formatting (9.9 s, 10 s, 999 s, `>999s`);
4. mission progress;
5. Arduino 1 queueing and overflow;
6. seeded random frames;
7. button debounce.

If the firmware changes, update the goldens from the firmware, then make the JavaScript port
match them.

**Simulation tests:**
* `tests/unit/telemetryParity.test.js`: tables, timing and parameters against the firmware
  headers.
* `tests/unit/serialLink.test.js`: wire rate, buffer, overflow, cut and noise determinism.
* `tests/unit/telemetryBridge.test.js`: boot order, schedule and the event mapping (§ 10.2).
* `tests/integration/telemetryLink.test.js`, in the real `createWorld` pipeline:
  * a full delivery shown on the LCD, kept in sync with the mission, with no lost frame;
  * NO LINK in 1.0–1.75 s after a cut, then recovery;
  * noise never shows an out-of-range value;
  * a stall gives an overflow, then resynchronisation;
  * the D4 screens and the safety events;
  * a bit-identical repeat run.
* `tests/e2e/phase7.spec.js`: the LCD panel in the browser (state, D4, cut and restore).

# Tinkercad Autonomy Roadmap

How the capabilities of the 3D simulator can be implemented on the **existing two-Arduino
Tinkercad project** — and where Tinkercad or the hardware cannot match the simulator.

> **Status (Phase 7):** the Arduino 2 LCD telemetry display now exists — see
> [`ARDUINO2_TELEMETRY.md`](ARDUINO2_TELEMETRY.md). With it, all six items of § 11 exist in
> software, including the Arduino 2 side of item 4.
> * **Done:** frame parser, link monitor (`NO LINK` after 1.5 s, automatic recovery, no stale
>   values shown as live), five 16×2 screens with a button on the free pin D4, and flicker-free
>   LCD updates. On Arduino 1, `S:` is now also repeated every 2 s (backward compatible).
> * **Evidence:** 39 host tests, including the Arduino 1 → 2 link end to end, and an
>   ATmega328P compile (11.9 KB flash, 791 B static SRAM).
> * **Not done:** neither Arduino has been run in Tinkercad or on hardware. No Tinkercad
>   access was available; the manual procedure is in `ARDUINO2_TELEMETRY.md` § 8.
>
> **Status (Phase 6):** the Arduino 1 firmware now exists — see
> [`ARDUINO1_FIRMWARE.md`](ARDUINO1_FIRMWARE.md).
> * **Done:** items 1–3 and 5–6 of § 11 and the Arduino 1 side of item 4. That covers line
>   following, the obstacle gate, the E-stop latch (software only, no input is wired), the
>   mission FSM, servo pickup / delivery and the junction decision queue. Added on top:
>   EEPROM-persisted LDR calibration.
> * **Evidence:** 105 host tests, and an ATmega328P compile with avr-gcc and arduino-cli
>   (23.6 KB flash, 975 B static SRAM).
> * **Not done:** it has not yet been run in Tinkercad or on hardware, and the Arduino 2 LCD
>   layout of item 4 is Phase 7.
> * **Pin table correction (Phase 6):** the link to Arduino 2 uses **SoftwareSerial on
>   A2/A3**, not D0/D1, so only A4/A5 are free.
> * **Calibration:** the threshold approach below was replaced by a per-sensor white/black
>   calibration with hysteresis. Track geometry requirements are in
>   [`ARDUINO1_FIRMWARE.md` § 4.4](ARDUINO1_FIRMWARE.md#44-track-geometry-requirements).
>
> **Original status (Phase 4): plan only.** Nothing in this document was implemented in
> Tinkercad, and the Tinkercad code was not modified during Phase 4. The 3D simulator's navigation does **not**
> automatically exist on the Arduino; each item below must be written, wired and tested
> separately. Tinkercad cannot be connected to this browser simulator (no serial link).

## 1. Existing hardware (kept as is)

**Arduino 1 — robot controller**

| Pin | Function | Notes |
|---|---|---|
| A0 / A1 | Left / right LDR (voltage divider) | `analogRead`, 0–1023 |
| D2 | Start button | interrupt-capable (INT0) |
| D3 | L293D EN1 (left PWM) | Timer2 PWM |
| D4 / D5 | L293D IN1 / IN2 (left direction) | |
| D6 / D7 | L293D IN3 / IN4 (right direction) | |
| D8 | Servo (gripper) | `Servo` library uses **Timer1** |
| D9 | Status LED | digital only while `Servo` is attached (Timer1) |
| D10 | Buzzer | digital only while `Servo` is attached (Timer1) |
| D11 | L293D EN2 (right PWM) | Timer2 PWM |
| D12 / D13 | HC-SR04 TRIG / ECHO | |
| A2 / A3 | SoftwareSerial RX / TX — **A3 TX → Arduino 2 D2** (one-way link) | corrected in Phase 6 |
| D0 / D1 | USB serial (Serial Monitor) | diagnostics only |
| **A4–A5** | **free** | usable as digital pins — see Emergency Stop |

**Arduino 2 — display controller**: 16×2 LCD (RS D8, E D9, D4–D7 on D10–D13); `SoftwareSerial`
RX D2 (from Arduino 1 A3) receiving the existing protocol (`S:STATE`, `E:EVENT`,
`D:left,right,distance`, `H` heartbeat). Phase 7 adds a screen button on D4 (to GND) and uses
D3 as the unconnected SoftwareSerial TX; everything else is unchanged.

**Timer constraints to respect**
- `Servo` (Timer1) disables `analogWrite` on D9 and D10. The LED and buzzer stay on/off
  digital signals; a pulsing LED must be done in software.
- `tone()` uses **Timer2**, which also generates the motor PWM on D3 and D11. **Do not use
  `tone()`**: drive the buzzer (an active buzzer) with `digitalWrite`, or toggle it in
  software for beeps.

No pin changes are required for anything below.

## 2. Two-LDR line following

Same logic as the simulator's SIMPLE controller (`src/robot/LineFollower.js`):

```cpp
const int THRESHOLD = 500;            // white reads high, black low (as wired in the divider)
bool leftBlack  = analogRead(A0) < THRESHOLD;
bool rightBlack = analogRead(A1) < THRESHOLD;
if (leftBlack && !rightBlack)      drive(BASE - STEER, BASE + STEER); // line on the left
else if (rightBlack && !leftBlack) drive(BASE + STEER, BASE - STEER);
else                               drive(BASE, BASE);                 // centred, crossing or marker
```

- Calibrate `THRESHOLD` from real white/black readings (midpoint) and store it as a constant.
- **Line loss:** both white for > 300 ms → pivot toward the side last seen black; give up after a
  timeout. Without the simulator's analog "line in view" dip (it depends on the sensor field of
  view), use a timer-based rule.
- Run the loop every ~20 ms with `millis()`, never `delay()`.

## 3. Intersection detection and decisions

The Arduino has no map localisation and no wheel encoders, so use **junction counting**:

- **Detection:** both LDRs black for 30–200 ms = junction bar (four-way crossing or a T
  approached from its stem). Both black ≥ 600 ms = station marker. Side branches (one sensor
  only) cannot be told apart from steering corrections on two sensors — design routes so that
  every decision point presents a bar to both sensors, or add a third (centre) LDR on a free
  analog pin (A4 or A5 — A2/A3 carry the link to Arduino 2).
- **Route:** store the plan as a list of decisions per junction, computed offline from the
  simulator's planner, e.g. `const char route[] = {'S','L','S','R','M'};` (S = straight,
  L/R = turn, M = expect marker). Increment an index at every detected bar.
- **Turn maneuver** (equivalent of `ManeuverExecutor`): after the bar, drive straight for the
  time it takes the axle to reach the junction (≈ sensor offset ÷ speed, e.g. 0.125 m ÷
  0.18 m/s ≈ 700 ms), then pivot until the leading LDR sees black and then white again
  (line between the sensors). Time-based turns drift with battery voltage; the sensor-based
  stop is essential.
- **Dead end:** both white for longer than the gap tolerance at a place where the route
  expects a line → pivot 180° using the same "find the line" rule.
- **Re-routing** around blocked aisles needs either a stored alternative decision list per
  blocked segment or running a small Dijkstra on the Arduino (feasible for ~15 nodes in
  2 KB RAM, but the junction count is the only position estimate).

## 4. HC-SR04 obstacle detection

```cpp
digitalWrite(12, LOW); delayMicroseconds(2);
digitalWrite(12, HIGH); delayMicroseconds(10); digitalWrite(12, LOW);
unsigned long us = pulseIn(13, HIGH, 25000UL);  // 25 ms timeout ≈ 4.3 m
float cm = us ? us / 58.0 : -1;                  // -1 = no echo
```

- Measure every 60 ms (datasheet), interleaved with line following via `millis()`.
- `pulseIn` blocks up to the timeout; keep the timeout short so the line follower is not
  starved, or measure with a pin-change interrupt on D13.
- Classify like the simulator: `cm < 2` → INVALID (too close), `0` → NO_ECHO, implausible
  jumps → INVALID; count consecutive invalid readings → SENSOR_FAULT.

## 5. Obstacle stop and resume

Port `ObstacleSafetyController` directly: stop at ≤ 15 cm; between 15 and 20 cm keep the
state; release only after 3 consecutive valid readings ≥ 20 cm (or no echo); invalid
readings never release. Apply it in one place: a `setMotors(left, right)` function that
checks the safety state **before** writing EN/IN pins, so no code path can bypass it.

## 6. Emergency Stop

The start button (D2) is the only operator input. Options, in order of preference:

1. **Dedicated E-stop button on A4** (free pin, `INPUT_PULLUP`, normally-closed contact so a
   broken wire also stops). Read it every loop iteration (and/or a pin-change interrupt).
2. Re-use D2: a long press (> 1 s) while running = E-stop. Simpler but less robust.

Behaviour, same as `EmergencyStopController`: latch, zero both EN pins immediately, ignore
all motion requests, send `E:ESTOP` and `S:EMERGENCY_STOP` to Arduino 2, blink the LED.
Reset only with a deliberate action (e.g. hold the start button 3 s while latched), and
afterwards stay stopped until a new start command. A hardware E-stop that cuts motor power
(L293D VCC2) is the real-world solution; Tinkercad can show it with a switch in series.

## 7. Mission state machine

Keep the existing state names: `IDLE → PICKUP → FOLLOW_LINE → OBSTACLE_WAIT →
DELIVERY → COMPLETE`, plus `EMERGENCY_STOP` and `SENSOR_FAULT` from the safety work.
Implement as a `switch (state)` in `loop()` with `millis()` timers (no `delay()`), send
`S:<STATE>` on every transition and `E:<EVENT>` for events (`OBSTACLE`, `CLEAR`, `MARKER`,
`JUNCTION`, `ESTOP`). The navigation states of the simulator (`TURNING`, `BLOCKED`, …)
can be added as sub-states of `FOLLOW_LINE`.

## 8. Servo package pickup and delivery

- `Servo gripper; gripper.attach(8);` — open 25°, closed 90° (same as the simulator).
- PICKUP: stop motors, `write(90)`, wait 1200 ms (timer), then continue.
- DELIVERY (marker = both black ≥ 600 ms): stop, `write(25)`, wait 1200 ms.
- The servo can draw enough current to brown out the Uno; power it from the battery through a
  regulator, not from the 5 V pin, on real hardware.

## 9. LCD telemetry (Arduino 2)

> **Implemented in Phase 7** ([`ARDUINO2_TELEMETRY.md`](ARDUINO2_TELEMETRY.md)). It differs
> from the suggestion below:
> * five screens instead of one, because a 16×2 line cannot hold a state, an event and three
>   values legibly;
> * `NO LINK` after 1.5 s (three missed heartbeats) instead of 2 s;
> * `D:` arrives every 250 ms, not every 100 ms.
>
> The original suggestion is kept below for reference.

Keep the protocol. Suggested 16×2 layout:

```
FOLLOW_LINE   E:-
L512 R498 D 34cm
```

- Line 1: state (`S:`) and the last event (`E:`).
- Line 2: from `D:left,right,distance` frames.
- `H` heartbeat every 500 ms; show `LINK LOST` after 2 s without one.
- Update the LCD at ≤ 5 Hz to avoid flicker and serial back-pressure.
- At 9600 baud a `D:` frame (~15 bytes) every 100 ms uses about 15% of the link.

## 10. Limitations of the Tinkercad hardware and simulation

- **No physical world.** Tinkercad does not move the robot. LDRs are driven by a light slider
  and the HC-SR04 by a draggable object, so line following, junctions and obstacle approach
  can only be tested by changing values by hand. They cannot be tested as a moving robot.
- **No encoders.** TT motors have no feedback. Distances and turns are time-based (drift with
  battery voltage and load) unless encoders are added; the simulator's odometry has no
  Tinkercad equivalent.
- **Two LDRs only.** Side branches are ambiguous; reliable junction decisions need bars across
  both sensors or a third sensor.
- **Timing.** Tinkercad runs slower than real time and its timing is approximate. `pulseIn`
  and `millis()` behaviour differ from real hardware under load.
- **Memory.** 2 KB RAM limits on-board maps and planners to small graphs.
- **Timers.** `Servo` (Timer1) and `tone()` (Timer2) conflicts as described in section 1.
- **No browser link.** Tinkercad cannot exchange serial data with this simulator. A future
  hardware link (Phase 8) needs a real Arduino and Web Serial or a local bridge.

## 11. Suggested order

1. Line following with `millis()` timing and calibrated threshold.
2. HC-SR04 measurement plus obstacle stop and resume in a single `setMotors()` gate.
3. Emergency Stop on A4 (latched, reset by long press).
4. Mission state machine with `S:` and `E:` frames, and the LCD layout on Arduino 2.
5. Servo pickup and delivery.
6. Junction counting with a stored decision list. Consider a third LDR.

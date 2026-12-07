// ADR-1 Arduino 1 firmware — configuration.
//
// Pin numbers are fixed by the existing Tinkercad circuit (see docs/ARDUINO1_FIRMWARE.md).
// Every tunable lives in RobotConfig. Values marked [CAL] are starting points taken from the
// 3D simulator and MUST be calibrated on the real robot / Tinkercad circuit (see the
// calibration procedure in the docs) — they are not guaranteed safe physical values.
#ifndef ADR_CONFIG_H
#define ADR_CONFIG_H

#include "FwCommon.h"

/** Arduino 1 pin map — the existing Tinkercad wiring (source of truth). Do not change silently. */
struct Pins {
  static const uint8_t LDR_LEFT = 14;     // A0
  static const uint8_t LDR_RIGHT = 15;    // A1
  static const uint8_t LINK_RX = 16;      // A2  SoftwareSerial RX (unused: one-way link)
  static const uint8_t LINK_TX = 17;      // A3  SoftwareSerial TX → Arduino 2 D2
  static const uint8_t ESTOP = 18;        // A4  OPTIONAL E-stop input — only if wired (see docs)
  static const uint8_t GRIP_SENSOR = 19;  // A5  OPTIONAL package-present switch — only if wired
  static const uint8_t START_BUTTON = 2;  // D2
  static const uint8_t MOTOR_EN1 = 3;     // D3  L293D EN1 — left PWM (Timer2)
  static const uint8_t MOTOR_IN1 = 4;     // D4
  static const uint8_t MOTOR_IN2 = 5;     // D5
  static const uint8_t MOTOR_IN3 = 6;     // D6
  static const uint8_t MOTOR_IN4 = 7;     // D7
  static const uint8_t SERVO = 8;         // D8  Servo library → Timer1
  static const uint8_t STATUS_LED = 9;    // D9  digital only (Timer1 used by Servo)
  static const uint8_t BUZZER = 10;       // D10 digital only (Timer1); tone() would break motor PWM
  static const uint8_t MOTOR_EN2 = 11;    // D11 L293D EN2 — right PWM (Timer2)
  static const uint8_t US_TRIG = 12;      // D12 HC-SR04 TRIG
  static const uint8_t US_ECHO = 13;      // D13 HC-SR04 ECHO
};

struct RobotConfig {
  // --- hardware options (false until the part is actually wired) ---------------------------
  bool estopInstalled = false;       // NC E-stop on A4 (open circuit = stop). Unavailable until wired.
  bool gripSensorInstalled = false;  // package-present switch on A5 (closed = package in the jaws)
  bool requireGripVerification = false;  // true: pickup FAILS without a grip sensor confirming it
  bool startButtonActiveLow = true;  // INPUT_PULLUP, button to GND. false: external pull-down, button to 5 V

  // --- timing --------------------------------------------------------------------------------
  uint16_t controlPeriodMs = 20;      // control loop / LDR sample period
  uint16_t ultrasonicPeriodMs = 60;   // HC-SR04 cycle (datasheet ≥ 60 ms)

  // --- motors (L293D) ----------------------------------------------------------------------------
  int16_t maxPwm = 255;
  int16_t deadbandPwm = 25;           // |pwm| below this → 0 (motor would only hum) [CAL]
  uint16_t accelPwmPerSec = 1200;     // ramp-up limit (0 → 255 in ≈ 0.2 s) [CAL]
  uint16_t decelPwmPerSec = 2400;     // ramp-down limit [CAL]
  uint16_t reverseDwellMs = 40;       // pause at zero before a direction change
  uint8_t trimLeftPct = 100;          // motor imbalance correction (100 = none) [CAL]
  uint8_t trimRightPct = 100;
  bool invertLeft = false;            // swap if the left motor runs backwards when told forward
  bool invertRight = false;

  // --- line sensors (LDR dividers on A0/A1) ---------------------------------------------------
  bool whiteReadsHigh = true;         // divider orientation: white floor gives the higher reading [CAL]
  // White / black ADC readings. The values below are the SIMULATOR's, i.e. placeholders: a
  // start is refused until the robot is calibrated — by a capture (USB serial `c` … `C`, saved
  // to EEPROM and reloaded at every boot), or by entering MEASURED values here and setting
  // ldrCalibrationMeasured = true. See docs/ARDUINO1_FIRMWARE.md § 7.
  int16_t whiteLeft = 920, whiteRight = 920;  // [CAL]
  int16_t blackLeft = 90, blackRight = 90;
  bool ldrCalibrationMeasured = false;  // true ONLY after replacing the four values above with measurements
  int16_t minCalibrationSpan = 100;   // white–black difference below this = not a usable calibration
  uint16_t calibrationEepromAddr = 0; // EEPROM address of the 13-byte calibration record
  float filterAlpha = 0.6f;           // EMA weight of a new sample (1 = no filtering)
  float blackOn = 0.55f;              // darkness (0 white … 1 black) to call a sensor black
  float blackOff = 0.45f;             // … and to call it white again (hysteresis)
  float presenceLevel = 0.06f;        // darkness above this = line edge in view

  // --- line follower (PID on the left–right darkness difference) -----------------------------
  int16_t basePwm = 150;              // [CAL]
  int16_t maxCorrectionPwm = 110;     // [CAL]
  float kp = 160.0f;                  // PWM per unit error [CAL]
  float ki = 0.0f;                    // PWM per unit error·s
  float kd = 8.0f;                    // PWM per unit error/s [CAL]
  float integralLimit = 0.5f;
  uint16_t lineLossMs = 300;          // both sensors white this long → line lost
  int16_t searchPwm = 100;
  uint16_t searchTimeoutMs = 4000;    // give up searching → safe stop

  // --- junctions and station markers ---------------------------------------------------------
  uint16_t barMinMs = 30;             // both black at least this long = a crossing bar
  uint16_t barMaxMs = 300;            // … at most this long (longer: not a bar)
  uint16_t markerMs = 600;            // both black this long = a station marker pad [CAL with speed]
  uint16_t blackGapToleranceMs = 40;  // a white flicker shorter than this does not end a black region
  uint16_t rearmMs = 150;             // both not-black this long before the next junction counts
  uint16_t minJunctionSpacingMs = 500;
  uint16_t approachMs = 700;          // drive on after a bar so the axle reaches the junction [CAL]
  int16_t turnPwm = 110;              // pivot duty
  uint16_t turnMinMs = 500;           // ≈ 55° at turnPwm before the new line may be accepted [CAL]
  uint16_t turnMaxMs = 1600;          // ≈ 160° — no line by then = turn failed [CAL]
  uint16_t uturnMinMs = 1350;         // ≈ 145° [CAL]
  uint16_t uturnMaxMs = 2400;         // ≈ 250° [CAL]

  // --- ultrasonic safety (HC-SR04) -----------------------------------------------------------
  uint16_t stopDistanceMm = 150;      // stop at ≤ 15 cm (simulator reference) [CAL]
  uint16_t resumeDistanceMm = 200;    // release only at ≥ 20 cm (hysteresis) [CAL]
  uint16_t maxRangeMm = 2000;         // longer echoes = no obstacle in range
  uint16_t minRangeMm = 20;           // shorter = invalid (blind zone)
  uint8_t clearSamples = 3;           // consecutive clear readings needed to release a stop
  uint8_t faultSamples = 2;           // consecutive failed/invalid readings → SENSOR_FAULT
  uint16_t echoRiseTimeoutUs = 3000;  // ECHO must rise within this after TRIG, else no sensor

  // --- gripper (SG90 on D8) -------------------------------------------------------------------
  uint8_t gripperOpenDeg = 25;        // [CAL]
  uint8_t gripperClosedDeg = 90;      // [CAL]
  uint8_t gripperBootDeg = 90;        // closed at power-up: a reset never drops a held package
  uint16_t servoDegPerSec = 90;       // gradual movement
  uint16_t servoSettleMs = 250;       // allowance for the real servo to finish after the command
  uint16_t handlingTimeoutMs = 8000;  // one pickup / delivery step
  uint8_t pickupRetries = 1;          // only meaningful with a grip sensor
  int16_t pickupPwm = 90;
  uint16_t pickupApproachMs = 400;    // creep that brings the package between the jaws [CAL]
  uint16_t deliveryBackoffMs = 600;   // reverse after release so the jaws clear the package [CAL]
  uint16_t handoffMs = 500;           // pause on PACKAGE_SECURED / DELIVERY_CONFIRMED

  // --- mission --------------------------------------------------------------------------------
  uint32_t legTimeoutMs = 120000UL;
  uint32_t missionTimeoutMs = 600000UL;

  // --- telemetry (SoftwareSerial A3 → Arduino 2 D2) ------------------------------------------
  uint32_t linkBaud = 9600;
  uint16_t dataIntervalMs = 250;      // D: frames
  uint16_t heartbeatMs = 500;         // H frames
  uint16_t stateRefreshMs = 2000;     // repeat S:<STATE> so a late / reconnected Arduino 2 learns it (0 = off)
  uint8_t linkBytesPerLoop = 2;       // SoftwareSerial TX blocks ≈ 1 ms/byte at 9600 baud
};

#endif

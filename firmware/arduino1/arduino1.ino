// ADR-1 Autonomous Delivery Robot — Arduino 1 (main robot controller), Phase 6.
//
// Hardware glue only: pins, Servo, SoftwareSerial and the HC-SR04 timing. All decisions are
// made by RobotController (src/), which is hardware-independent and unit-tested on the host.
//
// Libraries: Servo, SoftwareSerial, EEPROM (all standard; all available in Tinkercad).
// Tinkercad: paste firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino (generated from
// this sketch and src/ by `npm run firmware:bundle`) — Tinkercad accepts only one file.
//
// Safety at power-up: motor pins are driven LOW before anything else, the gripper holds its
// closed position, and nothing moves until the start button is pressed (and released first).
// USB Serial (115200 baud) — diagnostics and commands, never needed for normal operation:
//   s start · x stop · d diagnostics on/off · ? help
//   c start LDR calibration capture · C finish it and save it to EEPROM · F forget it
// The LDR calibration is loaded from EEPROM at boot; without one the robot refuses to start.
#include <Servo.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include "src/RobotController.h"

extern char __heap_start;  // linker: first byte after .data/.bss (no heap is used)

RobotConfig config;
RouteTable route;
RobotController robot(config, route);
Servo gripperServo;
SoftwareSerial link(Pins::LINK_RX, Pins::LINK_TX);

class LinkSink : public ByteSink {
 public:
  void writeByte(uint8_t b) { link.write(b); }
};
LinkSink linkSink;

/** Pin access and the bounded HC-SR04 measurement (static members: no sketch prototypes needed). */
struct Hal {
  static uint32_t lastEchoMs;
  static bool echoFresh;
  static EchoReading echo;
  static bool diagnostics;
  static uint32_t lastDiagMs;
  static int16_t lastServoDeg;
  static const uint8_t STACK_CANARY = 0xA5;

  /** HC-SR04 pins and clock for EchoReading::measure (bounded, no pulseIn). */
  struct EchoIo {
    bool echoHigh() { return digitalRead(Pins::US_ECHO) == HIGH; }
    uint32_t nowUs() { return micros(); }
    void trigger() {
      digitalWrite(Pins::US_TRIG, LOW);
      delayMicroseconds(2);
      digitalWrite(Pins::US_TRIG, HIGH);
      delayMicroseconds(10);
      digitalWrite(Pins::US_TRIG, LOW);
    }
  };

  /**
   * Fills the free RAM between the static data and the stack with a marker, so the
   * never-used stack can be measured later (`d` diagnostics). Called first in setup(), while
   * only the timer0 interrupt runs; 32 bytes below the stack pointer stay untouched for it.
   */
  static void paintStack() {
    uint8_t *p = (uint8_t *)&__heap_start;
    uint8_t *limit = (uint8_t *)(SP - 32);
    while (p < limit) *p++ = STACK_CANARY;
  }

  /** Bytes of RAM the stack has never reached since boot (the SRAM safety margin). */
  static uint16_t stackNeverUsed() {
    const uint8_t *p = (const uint8_t *)&__heap_start;
    uint16_t n = 0;
    while (p + n < (const uint8_t *)RAMEND && p[n] == STACK_CANARY) ++n;
    return n;
  }

  static bool eepromAddressValid() { return CalibrationStore::fits(config.calibrationEepromAddr, E2END + 1); }

  static void readCalibrationRecord(uint8_t *rec) {
    for (uint8_t i = 0; i < CalibrationStore::SIZE; ++i) rec[i] = EEPROM.read(config.calibrationEepromAddr + i);
  }

  /** Writes a record (unchanged bytes are skipped) and reads it back. @return verified */
  static bool writeCalibrationRecord(const uint8_t *rec) {
    if (!eepromAddressValid()) return false;
    for (uint8_t i = 0; i < CalibrationStore::SIZE; ++i) EEPROM.update(config.calibrationEepromAddr + i, rec[i]);
    uint8_t check[CalibrationStore::SIZE];
    readCalibrationRecord(check);
    return memcmp(rec, check, CalibrationStore::SIZE) == 0;
  }

  static void printCalibration() {
    Serial.print(F(" white L/R "));
    Serial.print(config.whiteLeft);
    Serial.print('/');
    Serial.print(config.whiteRight);
    Serial.print(F("  black L/R "));
    Serial.print(config.blackLeft);
    Serial.print('/');
    Serial.println(config.blackRight);
  }

  static void loadCalibration() {
    uint8_t rec[CalibrationStore::SIZE];
    if (eepromAddressValid()) readCalibrationRecord(rec);
    else CalibrationStore::erase(rec);  // misconfigured address: never read past the EEPROM
    uint8_t r = robot.loadCalibration(rec);
    if (r == CAL_LOAD_OK && config.ldrCalibrationMeasured) Serial.print(F("CAL loaded from EEPROM (overrides Config.h; F forgets it):"));
    else if (r == CAL_LOAD_OK) Serial.print(F("CAL loaded from EEPROM:"));
    else if (r == CAL_LOAD_EMPTY) Serial.print(F("CAL none stored:"));
    else if (r == CAL_LOAD_MISMATCH) Serial.print(F("CAL stored for the other divider orientation, ignored:"));
    else Serial.print(F("CAL stored record invalid, ignored:"));
    printCalibration();
    if (!robot.line().calibrated()) Serial.println(F("LDRs NOT calibrated: start is refused until you calibrate (c ... C)"));
  }

  static void safeMotorPins() {
    const uint8_t pins[] = {Pins::MOTOR_IN1, Pins::MOTOR_IN2, Pins::MOTOR_IN3, Pins::MOTOR_IN4, Pins::MOTOR_EN1, Pins::MOTOR_EN2};
    for (uint8_t i = 0; i < sizeof(pins); ++i) {
      digitalWrite(pins[i], LOW);
      pinMode(pins[i], OUTPUT);
    }
  }

  /** One bounded HC-SR04 measurement (worst case ≈ 15 ms; SoftwareSerial owns all pin-change vectors). */
  static EchoReading measureEcho() {
    EchoIo io;
    return EchoReading::measure(io, config);
  }

  static RobotInputs readInputs(uint32_t now) {
    RobotInputs in;
    in.ldrLeft = (int16_t)analogRead(Pins::LDR_LEFT);
    in.ldrRight = (int16_t)analogRead(Pins::LDR_RIGHT);
    bool level = digitalRead(Pins::START_BUTTON) == HIGH;
    in.buttonPressed = config.startButtonActiveLow ? !level : level;
    // NC E-stop to GND with the internal pull-up: closed = LOW; pressed or broken wire = HIGH
    in.estopClosed = !config.estopInstalled || digitalRead(Pins::ESTOP) == LOW;
    in.gripSensorPresent = config.gripSensorInstalled && digitalRead(Pins::GRIP_SENSOR) == LOW;
    if (Fw::elapsed(now, lastEchoMs, config.ultrasonicPeriodMs)) {
      lastEchoMs = now;
      echo = measureEcho();
      echoFresh = true;
    }
    in.echoFresh = echoFresh;
    in.echo = echo;
    return in;
  }

  static void writeOutputs(const RobotOutputs &o) {
    digitalWrite(Pins::MOTOR_IN1, o.motors.in1 ? HIGH : LOW);
    digitalWrite(Pins::MOTOR_IN2, o.motors.in2 ? HIGH : LOW);
    digitalWrite(Pins::MOTOR_IN3, o.motors.in3 ? HIGH : LOW);
    digitalWrite(Pins::MOTOR_IN4, o.motors.in4 ? HIGH : LOW);
    analogWrite(Pins::MOTOR_EN1, o.motors.en1);
    analogWrite(Pins::MOTOR_EN2, o.motors.en2);
    if (o.servoDeg != lastServoDeg) {
      gripperServo.write(o.servoDeg);
      lastServoDeg = o.servoDeg;
    }
    digitalWrite(Pins::STATUS_LED, o.led ? HIGH : LOW);
    digitalWrite(Pins::BUZZER, o.buzzer ? HIGH : LOW);
  }

  static void handleCommand(int c) {
    uint8_t rec[CalibrationStore::SIZE];
    if (c == 's') robot.commandStart();
    else if (c == 'x') robot.commandStop();
    else if (c == 'd') diagnostics = !diagnostics;
    else if (c == '?') Serial.println(F("s start | x stop | d diagnostics | c calibrate LDRs | C finish+save | F forget calibration"));
    else if (c == 'c') {
      if (robot.startCalibration()) Serial.println(F("CAL: sweep both LDRs over tape and floor, then send C"));
      else Serial.println(F("CAL refused: mission active"));
    } else if (c == 'C') {
      if (!robot.line().capturing()) {
        Serial.println(F("CAL: send c first"));
      } else if (robot.finishCalibration(rec)) {
        Serial.print(writeCalibrationRecord(rec) ? F("CAL ok, saved to EEPROM:") : F("CAL ok but EEPROM write FAILED (lost at reset):"));
        printCalibration();
      } else {
        Serial.print(F("CAL FAILED (not enough contrast), unchanged:"));
        printCalibration();
      }
    } else if (c == 'F') {
      if (!robot.forgetCalibration(rec)) {
        Serial.println(F("CAL refused: mission active"));
      } else {
        Serial.print(writeCalibrationRecord(rec) ? F("CAL forgotten, EEPROM erased. ") : F("CAL forgotten, but the EEPROM erase FAILED. "));
        if (robot.line().calibrated()) Serial.print(F("Using the measured Config.h values:"));
        else Serial.print(F("Start refused until recalibrated:"));
        printCalibration();
      }
    }
  }

  static void printDiagnostics(uint32_t now) {
    if (!diagnostics || !Fw::elapsed(now, lastDiagMs, 500)) return;
    lastDiagMs = now;
    const LineSensor &l = robot.line();
    Serial.print(F("LDR raw "));
    Serial.print(l.raw(0));
    Serial.print('/');
    Serial.print(l.raw(1));
    Serial.print(F(" filt "));
    Serial.print(l.filtered(0));
    Serial.print('/');
    Serial.print(l.filtered(1));
    Serial.print(F(" blk "));
    Serial.print(l.black(0) ? 1 : 0);
    Serial.print(l.black(1) ? 1 : 0);
    Serial.print(F(" | US "));
    Serial.print(robot.distanceCm());
    Serial.print(F("cm safety "));
    Serial.print(robot.safetyState());
    Serial.print(F(" | mission "));
    Serial.print(robot.missionState());
    Serial.print(F(" block "));
    Serial.print(robot.block());
    Serial.print(F(" | pwm "));
    Serial.print(robot.motors().leftPwm());
    Serial.print('/');
    Serial.print(robot.motors().rightPwm());
    Serial.print(F(" | servo "));
    Serial.print(robot.gripper().servoDeg());
    Serial.print(F(" | cal "));
    Serial.print(robot.line().calibrated() ? 1 : 0);
    Serial.print(F(" | stack never used "));
    Serial.println(stackNeverUsed());
  }
};

uint32_t Hal::lastEchoMs = 0;
bool Hal::echoFresh = false;
EchoReading Hal::echo = {ECHO_NO_RESPONSE, 0};
bool Hal::diagnostics = false;
uint32_t Hal::lastDiagMs = 0;
int16_t Hal::lastServoDeg = -1;

void setup() {
  Hal::safeMotorPins();  // first: the motors must never twitch at power-up
  Hal::paintStack();
  pinMode(Pins::STATUS_LED, OUTPUT);
  pinMode(Pins::BUZZER, OUTPUT);
  digitalWrite(Pins::STATUS_LED, LOW);
  digitalWrite(Pins::BUZZER, LOW);
  pinMode(Pins::START_BUTTON, config.startButtonActiveLow ? INPUT_PULLUP : INPUT);
  if (config.estopInstalled) pinMode(Pins::ESTOP, INPUT_PULLUP);
  if (config.gripSensorInstalled) pinMode(Pins::GRIP_SENSOR, INPUT_PULLUP);
  pinMode(Pins::US_TRIG, OUTPUT);
  digitalWrite(Pins::US_TRIG, LOW);
  pinMode(Pins::US_ECHO, INPUT);
  gripperServo.write(config.gripperBootDeg);  // first pulse already at the hold position
  gripperServo.attach(Pins::SERVO);
  Hal::lastServoDeg = config.gripperBootDeg;
  Serial.begin(115200);
  link.begin(config.linkBaud);
  Hal::loadCalibration();  // before begin(): the boot telemetry reports the calibration state
  robot.begin(millis());
  Serial.println(F("ADR-1 Arduino 1 ready — press START (d: diagnostics, ?: help)"));
}

void loop() {
  uint32_t now = millis();
  RobotInputs in = Hal::readInputs(now);
  if (robot.tick(now, in)) Hal::echoFresh = false;
  Hal::writeOutputs(robot.outputs(now));
  robot.telemetry().pump(linkSink, config.linkBytesPerLoop);
  if (Serial.available() > 0) Hal::handleCommand(Serial.read());  // one command per pass: input cannot starve the control loop
  Hal::printDiagnostics(now);
}

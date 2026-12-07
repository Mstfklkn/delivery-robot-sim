// ADR-1 Autonomous Delivery Robot — Arduino 1 (main robot controller), Phase 6.
//
// Hardware glue only: pins, Servo, SoftwareSerial and the HC-SR04 timing. All decisions are
// made by RobotController (src/), which is hardware-independent and unit-tested on the host.
//
// Libraries: Servo, SoftwareSerial (both standard; both available in Tinkercad).
// Tinkercad: paste firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino (generated from
// this sketch and src/ by `npm run firmware:bundle`) — Tinkercad accepts only one file.
//
// Safety at power-up: motor pins are driven LOW before anything else, the gripper holds its
// closed position, and nothing moves until the start button is pressed (and released first).
// USB Serial (115200 baud) — diagnostics and commands, never needed for normal operation:
//   s start · x stop · d diagnostics on/off · c start LDR calibration capture · C finish it
#include <Servo.h>
#include <SoftwareSerial.h>
#include "src/RobotController.h"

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

  static void safeMotorPins() {
    const uint8_t pins[] = {Pins::MOTOR_IN1, Pins::MOTOR_IN2, Pins::MOTOR_IN3, Pins::MOTOR_IN4, Pins::MOTOR_EN1, Pins::MOTOR_EN2};
    for (uint8_t i = 0; i < sizeof(pins); ++i) {
      digitalWrite(pins[i], LOW);
      pinMode(pins[i], OUTPUT);
    }
  }

  /**
   * One HC-SR04 measurement with bounded waits (worst case ≈ echoRiseTimeoutUs + range time,
   * ≈ 15 ms): ECHO must rise after the trigger (else the sensor is missing/disconnected),
   * and the pulse is timed only up to the configured range (longer = nothing in range).
   * Interrupt-driven timing is not possible here: SoftwareSerial owns all pin-change vectors.
   */
  static EchoReading measureEcho() {
    if (digitalRead(Pins::US_ECHO) == HIGH) {  // a previous pulse is still running: unusable
      EchoReading r;
      r.status = ECHO_INVALID;
      r.distanceMm = 0;
      return r;
    }
    digitalWrite(Pins::US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(Pins::US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(Pins::US_TRIG, LOW);
    uint32_t t0 = micros();
    bool rose = false;
    while ((uint32_t)(micros() - t0) < config.echoRiseTimeoutUs) {
      if (digitalRead(Pins::US_ECHO) == HIGH) {
        rose = true;
        break;
      }
    }
    if (!rose) return EchoReading::classify(false, false, 0, config);
    uint32_t start = micros();
    uint32_t maxWidth = EchoReading::widthForMm(config.maxRangeMm) + 100;
    uint32_t width = 0;
    bool ended = false;
    while ((width = micros() - start) < maxWidth) {
      if (digitalRead(Pins::US_ECHO) == LOW) {
        ended = true;
        break;
      }
    }
    return EchoReading::classify(true, ended, width, config);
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
    LineSensor &line = robot.lineSensor();
    if (c == 's') robot.commandStart();
    else if (c == 'x') robot.commandStop();
    else if (c == 'd') diagnostics = !diagnostics;
    else if (c == 'c' && !robot.mission().active()) {
      line.startCapture();
      Serial.println(F("CAL: sweep both LDRs over tape and floor, then send C"));
    } else if (c == 'C' && line.capturing()) {
      bool ok = line.finishCapture();
      Serial.print(ok ? F("CAL ok  white L/R ") : F("CAL FAILED (not enough contrast) — kept white L/R "));
      Serial.print(config.whiteLeft);
      Serial.print('/');
      Serial.print(config.whiteRight);
      Serial.print(F("  black L/R "));
      Serial.print(config.blackLeft);
      Serial.print('/');
      Serial.println(config.blackRight);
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
    Serial.println(robot.gripper().servoDeg());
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
  robot.begin(millis());
  Serial.println(F("ADR-1 Arduino 1 ready — press START (d: diagnostics)"));
}

void loop() {
  uint32_t now = millis();
  RobotInputs in = Hal::readInputs(now);
  if (robot.tick(now, in)) Hal::echoFresh = false;
  Hal::writeOutputs(robot.outputs(now));
  robot.telemetry().pump(linkSink, config.linkBytesPerLoop);
  while (Serial.available() > 0) Hal::handleCommand(Serial.read());
  Hal::printDiagnostics(now);
}

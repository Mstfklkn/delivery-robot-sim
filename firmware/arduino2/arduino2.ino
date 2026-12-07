// ADR-1 Autonomous Delivery Robot — Arduino 2 (LCD telemetry display), Phase 7.
//
// Receives Arduino 1's telemetry (A3 TX → D2 RX, 9600 baud, one-way) and shows it on a 16x2
// LCD. Independent of the robot: Arduino 1 never waits for Arduino 2, and nothing here can
// stop or start the robot. Hardware glue only — all logic is in src/ and host-tested.
//
// Libraries: LiquidCrystal, SoftwareSerial (both standard; both available in Tinkercad).
// Tinkercad: paste firmware/dist/arduino2_tinkercad/arduino2_tinkercad.ino (generated from
// this sketch and src/ by `npm run firmware:bundle`) — Tinkercad accepts only one file.
//
// Wiring (unchanged LCD and link): RS D8 · E D9 · D4 D10 · D5 D11 · D6 D12 · D7 D13 ·
// RW/VSS/K to GND · VDD 5V · VO to the contrast pot wiper · A via 220 Ω to 5V ·
// link: D2 ← Arduino 1 A3, GND ↔ GND. New: screen button D4 → GND. D3 is the (unused)
// SoftwareSerial TX: leave it unconnected.
//
// USB Serial (115200 baud), optional: v toggles an echo of every received byte, ? prints status.
#include <LiquidCrystal.h>
#include <SoftwareSerial.h>
#include "src/TelemetryDisplay.h"

RxConfig config;
TelemetryDisplay display(config);
LiquidCrystal lcd(RxPins::LCD_RS, RxPins::LCD_E, RxPins::LCD_D4, RxPins::LCD_D5, RxPins::LCD_D6, RxPins::LCD_D7);
SoftwareSerial link(RxPins::LINK_RX, RxPins::LINK_TX);

class LiquidCrystalSink : public LcdSink {
 public:
  void setCursor(uint8_t col, uint8_t row) { lcd.setCursor(col, row); }
  void writeChar(char c) { lcd.write((uint8_t)c); }
};
LiquidCrystalSink lcdSink;

/** USB debug console (static members: no sketch prototypes needed). */
struct Console {
  static bool echo;

  static void handle(int c) {
    if (c == 'v') {
      echo = !echo;
      Serial.println(echo ? F("echo on") : F("echo off"));
    } else if (c == '?') {
      const TelemetryModel &m = display.model();
      Serial.print(F("link "));
      Serial.print(m.link() == RXL_OK ? F("OK") : (m.link() == RXL_LOST ? F("LOST") : F("WAIT")));
      Serial.print(F(" | frames "));
      Serial.print(m.validFrames());
      Serial.print(F(" rejected "));
      Serial.print(m.errors());
      Serial.print(F(" overflows "));
      Serial.print(m.overflows());
      Serial.print(F(" losses "));
      Serial.print(m.linkLosses());
      Serial.print(F(" | screen "));
      Serial.println(display.screen() + 1);
    }
  }
};
bool Console::echo = false;

void setup() {
  pinMode(RxPins::SCREEN_BUTTON, INPUT_PULLUP);
  lcd.begin(LcdFrame::COLS, LcdFrame::ROWS);
  lcd.clear();  // once at power-up only; afterwards only changed characters are written
  Serial.begin(115200);
  link.begin(config.linkBaud);
  link.listen();
  display.begin(millis());
  Serial.println(F("ADR-1 Arduino 2 display ready (v: echo, ?: status)"));
}

void loop() {
  uint32_t now = millis();
  // Read only the bytes already buffered when the pass starts, then check for an overflow:
  // bytes that arrive after a gap are left for the next pass, so the line assembler is reset
  // before it can glue two partial lines into one frame. overflow() also clears the flag.
  int waiting = link.available();
  uint8_t budget = waiting < (int)config.maxBytesPerLoop ? (uint8_t)waiting : config.maxBytesPerLoop;
  bool lost = link.overflow();
  while (budget > 0) {
    int b = link.read();
    if (b < 0) break;
    if (Console::echo) Serial.write((uint8_t)b);
    display.receive((uint8_t)b, now);
    --budget;
  }
  if (lost || link.overflow()) display.receiveOverflow();
  display.update(now, digitalRead(RxPins::SCREEN_BUTTON) == LOW, lcdSink);
  if (Serial.available() > 0) Console::handle(Serial.read());
}

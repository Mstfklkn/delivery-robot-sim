// ADR-1 Arduino 2 firmware — pins and tunable parameters (one place for every number).
#ifndef ADR2_RX_CONFIG_H
#define ADR2_RX_CONFIG_H

#include "RxCommon.h"

/**
 * Arduino 2 (Uno) pin map. The link and LCD pins are the existing Tinkercad circuit's and
 * must not change; D3 and D4 were free and are the only additions.
 *
 *   D0/D1  USB Serial (debug, 115200)    D8  LCD RS      D11 LCD D5
 *   D2     link RX  ← Arduino 1 A3 TX    D9  LCD E       D12 LCD D6
 *   D3     link TX (unused, leave open)  D10 LCD D4      D13 LCD D7 (also the on-board LED)
 *   D4     screen button to GND (internal pull-up)
 *   D5–D7, A0–A5 free
 */
struct RxPins {
  static const uint8_t LINK_RX = 2;       // SoftwareSerial RX (PCINT18, port D)
  static const uint8_t LINK_TX = 3;       // SoftwareSerial needs a TX pin; nothing is sent
  static const uint8_t SCREEN_BUTTON = 4;  // momentary push button to GND
  static const uint8_t LCD_RS = 8;
  static const uint8_t LCD_E = 9;
  static const uint8_t LCD_D4 = 10;
  static const uint8_t LCD_D5 = 11;
  static const uint8_t LCD_D6 = 12;
  static const uint8_t LCD_D7 = 13;
};

struct RxConfig {
  // --- link (must match Arduino 1: Config.h linkBaud / dataIntervalMs / heartbeatMs) -----------
  uint32_t linkBaud = 9600;
  uint16_t linkTimeoutMs = 1500;   // no valid frame for 3 heartbeats (500 ms) → NO LINK
  uint16_t dataStaleMs = 1000;     // a D: frame older than 4 periods (250 ms) is not shown as live
  uint8_t maxBytesPerLoop = 64;    // bound the receive work per loop pass (≥ the 63 bytes SoftwareSerial holds)

  // --- display ---------------------------------------------------------------------------------
  uint16_t renderIntervalMs = 200;  // LCD refresh (only changed characters are written)
  uint16_t buttonDebounceMs = 30;

  // --- plausibility of D:<left>,<right>,<distance> ------------------------------------------
  int16_t ldrMax = 1023;          // analogRead range 0..1023
  int16_t distanceMinCode = -2;   // -1 = no echo in range, -2 = no valid reading / fault
  int16_t distanceMaxCm = 500;    // HC-SR04 datasheet range is 400 cm; anything above is corrupt
};

#endif

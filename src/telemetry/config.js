/**
 * Firmware constants used by the simulated telemetry link. Each value mirrors a field of the
 * firmware configuration (named in the comment); tests/unit/telemetryParity.test.js reads the
 * firmware headers and checks every one of them.
 */

/** Arduino 1: firmware/arduino1/src/Config.h (RobotConfig) and Telemetry.h. */
export const ARDUINO1_TELEMETRY = Object.freeze({
  controlPeriodMs: 20, // RobotConfig::controlPeriodMs — report() runs once per control step
  dataIntervalMs: 250, // RobotConfig::dataIntervalMs — D: frames
  heartbeatMs: 500, // RobotConfig::heartbeatMs — H frames
  stateRefreshMs: 2000, // RobotConfig::stateRefreshMs — S: repeat (0 = off)
  bufferSize: 128, // Telemetry::SIZE
  periodicReserve: 48, // Telemetry::PERIODIC_RESERVE
  overflowNoticeRoom: 18, // Telemetry::pump(): E:TLM_OVERFLOW once this much room is free
})

/** The wire: SoftwareSerial at RobotConfig::linkBaud / RxConfig::linkBaud, 8N1. */
export const LINK_WIRE = Object.freeze({
  baud: 9600,
  bitsPerByte: 10, // start + 8 data + stop
  rxCapacity: 63, // SoftwareSerial _SS_MAX_RX_BUFF = 64, one slot always empty
})

/** Arduino 2: firmware/arduino2/src/RxConfig.h (RxConfig). */
export const RX_CONFIG = Object.freeze({
  linkTimeoutMs: 1500,
  dataStaleMs: 1000,
  maxBytesPerLoop: 64,
  renderIntervalMs: 200,
  buttonDebounceMs: 30,
  ldrMax: 1023,
  distanceMinCode: -2,
  distanceMaxCm: 500,
  maxLine: 32, // LineAssembler::MAX_LINE
})

/** Milliseconds one byte occupies on the wire. */
export const BYTE_MS = (1000 * LINK_WIRE.bitsPerByte) / LINK_WIRE.baud

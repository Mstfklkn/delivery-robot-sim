// Golden replay: drives the REAL firmware telemetry code (Arduino 1 Telemetry, Arduino 2
// TelemetryDisplay) with a scripted scenario and prints what it does. The browser simulation's
// JavaScript port (src/telemetry/) replays the same scenarios; both outputs must equal the
// committed *.golden file (firmware/tools/host-tests.mjs and tests/unit/telemetryGolden.test.js).
//
// Scenario lines:  <ms> <command> [args]     ('#' comments and blank lines are ignored)
//   rx <text>               Arduino 2 receives the bytes of <text> (escapes: \n \r \\ \xHH)
//   noise <seed> <count>    Arduino 2 receives <count> pseudo-random bytes (xorshift32)
//   frames <seed> <count>   Arduino 2 receives <count> random valid frames
//   overflow                the SoftwareSerial receive buffer overflowed
//   update <0|1>            TelemetryDisplay::update(ms, buttonDown) → prints the LCD
//   stat                    prints the receiver's counters
//   a1reset | a1state <S> | a1event <E> | a1data <l> <r> <d> | a1refresh <S>
//                           Arduino 1 Telemetry calls (a1data = schedule)
//   a1pump <n>              Telemetry::pump(n): prints the bytes and feeds them to Arduino 2
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "../arduino1/src/Telemetry.h"
#include "../arduino2/src/TelemetryDisplay.h"

namespace {

class Recorder : public LcdSink {
 public:
  void setCursor(uint8_t, uint8_t) {}
  void writeChar(char) {}
};

class BytesSink : public ByteSink {
 public:
  void writeByte(uint8_t b) { bytes.push_back((char)b); }
  std::string bytes;
};

uint32_t xorshift(uint32_t &x) {
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  return x;
}

const char NOISE[] = "SEDH:,-0123456789_ABCDEFGHIJKLMNOPQRSTUVWXYZ\n\r\x01\x7f\xff";

std::string unescape(const char *s) {
  std::string out;
  for (; *s; ++s) {
    if (*s != '\\' || !s[1]) {
      out.push_back(*s);
      continue;
    }
    ++s;
    if (*s == 'n') out.push_back('\n');
    else if (*s == 'r') out.push_back('\r');
    else if (*s == 'x' && s[1] && s[2]) {
      char hex[3] = {s[1], s[2], 0};
      out.push_back((char)strtol(hex, 0, 16));
      s += 2;
    } else out.push_back(*s);
  }
  return out;
}

std::string escape(const std::string &bytes) {
  std::string out;
  char buf[8];
  for (size_t i = 0; i < bytes.size(); ++i) {
    unsigned char c = (unsigned char)bytes[i];
    if (c == '\n') out += "\\n";
    else if (c == '\\') out += "\\\\";
    else if (c >= 0x20 && c <= 0x7e) out.push_back((char)c);
    else {
      snprintf(buf, sizeof(buf), "\\x%02x", c);
      out += buf;
    }
  }
  return out;
}

int indexOf(const char *table, uint8_t count, const char *name) {
  return Rx::findName(table, count, name, (uint8_t)strlen(name));
}

std::string randomFrame(uint32_t &x) {
  char buf[40];
  uint32_t kind = xorshift(x) % 4;
  if (kind == 0) {
    char name[32];
    Rx::copyName(RX_STATE_NAMES, (uint8_t)(xorshift(x) % RXS_COUNT), name, sizeof(name));
    snprintf(buf, sizeof(buf), "S:%s\n", name);
  } else if (kind == 1) {
    char name[32];
    Rx::copyName(RX_EVENT_NAMES, (uint8_t)(xorshift(x) % RXE_COUNT), name, sizeof(name));
    snprintf(buf, sizeof(buf), "E:%s\n", name);
  } else if (kind == 2) {
    int l = (int)(xorshift(x) % 1024), r = (int)(xorshift(x) % 1024), d = (int)(xorshift(x) % 503) - 2;
    snprintf(buf, sizeof(buf), "D:%d,%d,%d\n", l, r, d);
  } else {
    snprintf(buf, sizeof(buf), "H\n");
  }
  return buf;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    fprintf(stderr, "usage: %s <scenario>\n", argv[0]);
    return 2;
  }
  FILE *in = fopen(argv[1], "r");
  if (!in) {
    fprintf(stderr, "cannot open %s\n", argv[1]);
    return 2;
  }
  RobotConfig a1cfg;
  Telemetry a1(a1cfg);
  RxConfig a2cfg;
  TelemetryDisplay a2(a2cfg);
  Recorder lcd;
  a1.reset(0);
  a2.begin(0);

  char line[512];
  unsigned lineNo = 0;
  while (fgets(line, sizeof(line), in)) {
    ++lineNo;
    line[strcspn(line, "\n")] = 0;
    if (line[0] == '#' || line[0] == 0) continue;
    unsigned long ms = 0;
    char cmd[32] = {0};
    int consumed = 0;
    if (sscanf(line, "%lu %31s %n", &ms, cmd, &consumed) < 2) {
      fprintf(stderr, "line %u: bad syntax\n", lineNo);
      return 2;
    }
    const char *args = line + consumed;
    uint32_t now = (uint32_t)ms;
    std::string c(cmd);
    if (c == "rx" || c == "noise" || c == "frames") {
      std::string bytes;
      if (c == "rx") {
        bytes = unescape(args);
      } else {
        unsigned long seed = 0, count = 0;
        sscanf(args, "%lu %lu", &seed, &count);
        uint32_t x = (uint32_t)seed;
        for (unsigned long i = 0; i < count; ++i) {
          bytes += c == "noise" ? std::string(1, NOISE[xorshift(x) % (sizeof(NOISE) - 1)]) : randomFrame(x);
        }
      }
      for (size_t i = 0; i < bytes.size(); ++i) a2.receive((uint8_t)bytes[i], now);
    } else if (c == "overflow") {
      a2.receiveOverflow();
    } else if (c == "update") {
      int down = atoi(args);
      uint8_t written = a2.update(now, down != 0, lcd);
      char r0[17], r1[17];
      a2.shown().row(0, r0);
      a2.shown().row(1, r1);
      printf("%lu lcd %u |%s|%s| w=%u\n", ms, (unsigned)a2.screen(), r0, r1, (unsigned)written);
    } else if (c == "stat") {
      const TelemetryModel &m = a2.model();
      printf("%lu stat link=%u known=%u state=%u live=%u valid=%u errors=%u overflows=%u losses=%u last=%u reached=%u\n", ms,
             (unsigned)m.link(), (unsigned)m.stateKnown(), (unsigned)m.state(), (unsigned)m.dataLive(now),
             (unsigned)m.validFrames(), (unsigned)m.errors(), (unsigned)m.overflows(), (unsigned)m.linkLosses(),
             (unsigned)m.lastError(), (unsigned)m.reachedPhase());
    } else if (c == "a1reset") {
      a1.reset(now);
    } else if (c == "a1state" || c == "a1refresh") {
      int s = indexOf(MISSION_STATE_NAMES, MS_COUNT, args);
      if (s < 0) {
        fprintf(stderr, "line %u: unknown state %s\n", lineNo, args);
        return 2;
      }
      if (c == "a1state") a1.sendState((uint8_t)s);
      else a1.refreshState(now, (uint8_t)s);
    } else if (c == "a1event") {
      int e = indexOf(EVENT_NAMES, EV_COUNT, args);
      if (e < 0) {
        fprintf(stderr, "line %u: unknown event %s\n", lineNo, args);
        return 2;
      }
      a1.sendEvent((uint8_t)e);
    } else if (c == "a1data") {
      int l = 0, r = 0, d = 0;
      sscanf(args, "%d %d %d", &l, &r, &d);
      a1.schedule(now, (int16_t)l, (int16_t)r, (int16_t)d);
    } else if (c == "a1pump") {
      BytesSink sink;
      a1.pump(sink, (uint8_t)atoi(args));
      printf("%lu tx %s | pending=%u\n", ms, escape(sink.bytes).c_str(), (unsigned)a1.pending());
      for (size_t i = 0; i < sink.bytes.size(); ++i) a2.receive((uint8_t)sink.bytes[i], now);
    } else {
      fprintf(stderr, "line %u: unknown command %s\n", lineNo, cmd);
      return 2;
    }
  }
  fclose(in);
  return 0;
}

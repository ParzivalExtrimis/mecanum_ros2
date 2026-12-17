// mecanum_sensor_esp32: one sensor board (front or rear) of the mecanum washroom robot.
//
// Reads two DFRobot A02YYUW ultrasonics (UART, 9600 baud, free-running) and two VL53L0X cliff
// ToF sensors (I2C, one XSHUT line each; the fitted modules are VL53L0X, not the BOM's
// VL53L1X), and streams their ranges to the host over USB serial
// at 20 Hz. The host node publishes them on the sensor contract topics (docs/plan.md).
// The protocol is in README.md, section "Protocol". It reuses the drive board's framing
// (COBS + CRC-16/CCITT-FALSE) with its own message codes, so neither host side can mistake
// one board for the other.
//
// There are no bumpers on the robot (owner, 2026-11-16) and the e-stop cuts the power supply,
// so this board reads only the four range sensors.
//
// Sections: 1 CONFIG · 2 framing · 3 sensors · 4 setup and loop.

#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>  // Pololu, 1.3.x

struct Cliff;  // forward declaration for the prototypes the Arduino builder generates

// ---------------------------------------------------------------------------------------------
// 1. CONFIG. Pins found on the front board by a wiring probe (2026-11-16). LEFT is +y in
// base_footprint for both boards (rear_left is the rear sensor on the robot's left side).
// ---------------------------------------------------------------------------------------------
#define ROLE_FRONT 0
#define ROLE_REAR 1
#ifndef ROLE
#define ROLE ROLE_FRONT  // set ROLE_REAR before uploading to the rear board
#endif

static const int PIN_US_LEFT_RX = 18;   // ultrasonic TX (yellow) -> ESP32 RX
static const int PIN_US_RIGHT_RX = 25;
static const int PIN_I2C_SDA = 21;
static const int PIN_I2C_SCL = 22;
// The cliff pair is wired the other way round on the two boards (owner's cover tests,
// 2026-11-16): front left 33 / right 32, rear left 32 / right 33.
#if ROLE == ROLE_REAR
static const int PIN_XSHUT_LEFT = 32;
static const int PIN_XSHUT_RIGHT = 33;
#else
static const int PIN_XSHUT_LEFT = 33;
static const int PIN_XSHUT_RIGHT = 32;
#endif

static const uint8_t ADDR_CLIFF_LEFT = 0x30;
static const uint8_t ADDR_CLIFF_RIGHT = 0x31;

static const uint32_t REPORT_PERIOD_MS = 50;       // 20 Hz RANGES
static const uint32_t HELLO_PERIOD_MS = 1000;
static const uint32_t US_STALE_MS = 300;           // about 3 periods of the A02YYUW (~10 Hz)
static const uint32_t CLIFF_STALE_MS = 150;        // 3 periods of the ToF
static const uint32_t CLIFF_PERIOD_MS = 50;        // inter-measurement period
static const uint32_t CLIFF_BUDGET_US = 33000;     // timing budget (the VL53L0X default)
static const uint16_t CLIFF_MAX_MM = 2000;         // VL53L0X: 8190/8191 mean no target
static const uint32_t CLIFF_RETRY_MS = 1000;       // re-initialise a sensor that failed
static const uint16_t US_MIN_MM = 30;              // A02YYUW blind zone
static const uint16_t US_MAX_MM = 4500;

static const uint16_t PROTOCOL_VERSION = 1;
static const uint8_t FW_MAJOR = 1;
static const uint8_t FW_MINOR = 0;

// ---------------------------------------------------------------------------------------------
// 2. Framing: COBS(type, body, crc16 little-endian) 0x00, as the drive board.
// ---------------------------------------------------------------------------------------------
enum : uint8_t { MSG_HELLO = 0x41, MSG_HELLO_REQ = 0x42, MSG_RANGES = 0x50 };
enum : uint8_t { ST_OK = 0, ST_NO_TARGET = 1, ST_STALE = 2, ST_FAULT = 3 };

#pragma pack(push, 1)
struct HelloBody {
  uint16_t version;
  uint8_t fw_major;
  uint8_t fw_minor;
  uint8_t role;
  uint8_t ultrasonics;
  uint8_t cliffs;
};
struct Reading {
  uint16_t mm;
  uint8_t status;
  uint8_t count;   // +1 for every new measurement (wraps)
};
struct RangesBody {
  uint32_t seq;
  uint32_t millis;
  Reading r[4];    // ultrasonic left, ultrasonic right, cliff left, cliff right
  uint16_t us_checksum_errors;
  uint16_t i2c_errors;
  uint16_t rx_errors;
};
#pragma pack(pop)

static uint16_t crc16(const uint8_t * d, size_t n)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= static_cast<uint16_t>(d[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) :
        static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

static size_t cobsEncode(const uint8_t * in, size_t len, uint8_t * out)
{
  size_t code_pos = 0, o = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < len; ++i) {
    if (in[i] == 0) {
      out[code_pos] = code; code_pos = o++; code = 1;
    } else {
      out[o++] = in[i];
      if (++code == 0xFF) { out[code_pos] = code; code_pos = o++; code = 1; }
    }
  }
  out[code_pos] = code;
  return o;
}

static size_t cobsDecode(const uint8_t * in, size_t len, uint8_t * out)
{
  size_t i = 0, o = 0;
  while (i < len) {
    const uint8_t code = in[i];
    if (code == 0 || i + code > len) return 0;
    for (uint8_t k = 1; k < code; ++k) out[o++] = in[i + k];
    i += code;
    if (code < 0xFF && i < len) out[o++] = 0;
  }
  return o;
}

static void sendFrame(uint8_t type, const void * body, size_t len)
{
  uint8_t payload[1 + sizeof(RangesBody) + 2];
  payload[0] = type;
  memcpy(payload + 1, body, len);
  const uint16_t crc = crc16(payload, 1 + len);
  payload[1 + len] = crc & 0xFF;
  payload[2 + len] = crc >> 8;
  uint8_t frame[sizeof(payload) + 4];
  const size_t n = cobsEncode(payload, len + 3, frame);
  frame[n] = 0x00;
  if (Serial.availableForWrite() >= static_cast<int>(n + 1)) Serial.write(frame, n + 1);
}

static uint16_t g_rx_errors = 0;

static void sendHello()
{
  HelloBody h{PROTOCOL_VERSION, FW_MAJOR, FW_MINOR, ROLE, 2, 2};
  sendFrame(MSG_HELLO, &h, sizeof(h));
}

static void pollHost()
{
  static uint8_t buf[32];
  static size_t n = 0;
  while (Serial.available()) {
    const uint8_t c = Serial.read();
    if (c != 0x00) {
      if (n < sizeof(buf)) buf[n++] = c; else n = sizeof(buf) + 1;
      continue;
    }
    uint8_t p[32];
    const size_t m = (n <= sizeof(buf)) ? cobsDecode(buf, n, p) : 0;
    n = 0;
    if (m < 3) { if (m) ++g_rx_errors; continue; }
    const uint16_t crc = p[m - 2] | (p[m - 1] << 8);
    if (crc != crc16(p, m - 2)) { ++g_rx_errors; continue; }
    if (p[0] == MSG_HELLO_REQ && m == 3) sendHello(); else ++g_rx_errors;
  }
}

// ---------------------------------------------------------------------------------------------
// 3. Sensors
// ---------------------------------------------------------------------------------------------
struct Ultrasonic {
  HardwareSerial * port;
  int rx_pin;
  uint8_t buf[4];
  uint8_t n = 0;
  Reading out{0, ST_STALE, 0};
  uint32_t last_ms = 0;
  uint16_t checksum_errors = 0;

  void begin() { port->begin(9600, SERIAL_8N1, rx_pin, -1); }

  void poll()
  {
    while (port->available()) {
      const uint8_t c = port->read();
      if (n == 0 && c != 0xFF) continue;
      buf[n++] = c;
      if (n < 4) continue;
      n = 0;
      if (((buf[0] + buf[1] + buf[2]) & 0xFF) != buf[3]) { ++checksum_errors; continue; }
      const uint16_t mm = (buf[1] << 8) | buf[2];
      out.mm = mm;
      out.status = (mm >= US_MIN_MM && mm <= US_MAX_MM) ? ST_OK : ST_NO_TARGET;
      ++out.count;
      last_ms = millis();
    }
    if (millis() - last_ms > US_STALE_MS) out.status = ST_STALE;
  }
};

struct Cliff {
  int xshut;
  uint8_t addr;
  VL53L0X dev;
  bool ok = false;
  Reading out{0, ST_FAULT, 0};
  uint32_t last_ms = 0;
  uint32_t last_try_ms = 0;
};

static Ultrasonic g_us[2];
static Cliff g_cliff[2];
static uint16_t g_i2c_errors = 0;

// Bring one sensor up at its own address. The other sensor must be held in reset (XSHUT low)
// if it is still at the default 0x29.
static bool startCliff(Cliff * cp)
{
  Cliff & c = *cp;
  digitalWrite(c.xshut, HIGH);
  delay(5);
  c.dev = VL53L0X();  // after a reset the chip is back at 0x29; the library must think so too
  c.dev.setBus(&Wire);
  c.dev.setTimeout(100);
  if (!c.dev.init()) { digitalWrite(c.xshut, LOW); return false; }
  c.dev.setAddress(c.addr);
  c.dev.setMeasurementTimingBudget(CLIFF_BUDGET_US);
  c.dev.startContinuous(CLIFF_PERIOD_MS);
  c.last_ms = millis();
  return true;
}

static void startCliffs()
{
  for (auto & c : g_cliff) { pinMode(c.xshut, OUTPUT); digitalWrite(c.xshut, LOW); }
  delay(10);
  for (auto & c : g_cliff) { c.ok = startCliff(&c); c.last_try_ms = millis(); }
}

static void pollCliff(Cliff * cp)
{
  Cliff & c = *cp;
  const uint32_t now = millis();
  if (!c.ok) {
    c.out.status = ST_FAULT;
    if (now - c.last_try_ms < CLIFF_RETRY_MS) return;
    // Re-initialise: reset only this sensor. The other one keeps its own address.
    c.last_try_ms = now;
    digitalWrite(c.xshut, LOW);
    delay(5);
    c.ok = startCliff(&c);
    if (!c.ok) ++g_i2c_errors;
    return;
  }
  // Non-blocking read: a new result is ready when the interrupt status has a cause.
  const uint8_t irq = c.dev.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (irq & 0x07) {
    const uint8_t range_status = (c.dev.readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;
    const uint16_t mm = c.dev.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    c.dev.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    c.out.mm = mm;
    // Anything but a valid range (no return, weak signal, phase fail) is "no target", which the
    // host publishes as +inf and the safety gate reads as a drop: fail-safe. 11 = range valid.
    c.out.status = (range_status == 11 && mm < CLIFF_MAX_MM) ? ST_OK : ST_NO_TARGET;
    ++c.out.count;
    c.last_ms = now;
  } else if (now - c.last_ms > CLIFF_STALE_MS) {
    c.out.status = ST_STALE;
    if (now - c.last_ms > 4 * CLIFF_STALE_MS) { ++g_i2c_errors; c.ok = false; }
  }
}

// ---------------------------------------------------------------------------------------------
// 4. Setup and loop
// ---------------------------------------------------------------------------------------------
void setup()
{
  Serial.setTxBufferSize(512);
  Serial.begin(921600);
  g_us[0].port = &Serial1; g_us[0].rx_pin = PIN_US_LEFT_RX;
  g_us[1].port = &Serial2; g_us[1].rx_pin = PIN_US_RIGHT_RX;
  for (auto & u : g_us) u.begin();
  g_cliff[0].xshut = PIN_XSHUT_LEFT;  g_cliff[0].addr = ADDR_CLIFF_LEFT;
  g_cliff[1].xshut = PIN_XSHUT_RIGHT; g_cliff[1].addr = ADDR_CLIFF_RIGHT;
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
  Wire.setTimeOut(20);
  startCliffs();
  sendHello();
}

void loop()
{
  static uint32_t seq = 0, last_report = 0, last_hello = 0;
  pollHost();
  for (auto & u : g_us) u.poll();
  for (auto & c : g_cliff) pollCliff(&c);

  const uint32_t now = millis();
  if (now - last_hello >= HELLO_PERIOD_MS) { last_hello = now; sendHello(); }
  if (now - last_report >= REPORT_PERIOD_MS) {
    last_report += REPORT_PERIOD_MS;
    if (now - last_report > REPORT_PERIOD_MS) last_report = now;  // no catch-up bursts
    RangesBody b{};
    b.seq = seq++;
    b.millis = now;
    b.r[0] = g_us[0].out;
    b.r[1] = g_us[1].out;
    b.r[2] = g_cliff[0].out;
    b.r[3] = g_cliff[1].out;
    b.us_checksum_errors = g_us[0].checksum_errors + g_us[1].checksum_errors;
    b.i2c_errors = g_i2c_errors;
    b.rx_errors = g_rx_errors;
    sendFrame(MSG_RANGES, &b, sizeof(b));
  }
}

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- user settings ----------------
#ifndef TRANSPORT_UDP
#define TRANSPORT_UDP 1          // 1 = Wi-Fi UDP, 0 = USB serial
#endif
static const char*  WIFI_SSID = "Project 3";
static const char*  WIFI_PASS = "8888888888";
static const char*  PC_IP_STR = "10.53.42.203";   // laptop address on that network (check ipconfig each session)
static const uint16_t PC_PORT = 5005;
static const uint32_t SERIAL_BAUD = 921600;         // used when TRANSPORT_UDP == 0
// -----------------------------------------------

// ---------------- OLED settings ----------------
#ifndef OLED_ENABLE
#define OLED_ENABLE 1
#endif
// 1 = OLED on its own I2C bus (Wire1, GPIO5 SDA / GPIO6 SCL): screen updates never delay IMU reads.
// 0 = OLED shares the IMU bus (GPIO8/9): fewer wires, but each screen update can delay a sample by a few ms.
#ifndef OLED_OWN_BUS
#define OLED_OWN_BUS 1
#endif
static const uint8_t  OLED_ADDR = 0x3C;             // most modules; some are 0x3D ("0x78"/"0x7A" printed on the back)
static const int      OLED_SDA = 5, OLED_SCL = 6;   // only used when OLED_OWN_BUS == 1
static const uint32_t OLED_PERIOD_MS = 200;         // 5 screen updates per second
// -----------------------------------------------

static const uint8_t  ADDR_THIGH = 0x68;
static const uint8_t  ADDR_SHANK = 0x69;
static const float    ACC_LSB_PER_G = 8192.0f;      // +-4 g
static const float    GYRO_LSB_PER_DPS = 65.5f;     // +-500 deg/s
// ESP32-S3 has no GPIO22, so I2C moves to GPIO8/9 (its Arduino default). Avoid GPIO35/36/37 on
// N16R8 boards (octal PSRAM), GPIO19/20 (native USB), and the boot pins 0, 3, 45, 46.
// Sync LED and button. On an ESP32-S3 board the built-in RGB LED and the BOOT button are used,
// so nothing extra needs wiring. Set USE_ONBOARD_IO to 0 to use an external LED on GPIO2 and a
// button on GPIO4 instead. RGB LED pin is GPIO48 on most N16R8 boards (some use 38): if it does
// not light, change RGB_PIN below.
#ifndef USE_ONBOARD_IO
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
    #define USE_ONBOARD_IO 1
  #else
    #define USE_ONBOARD_IO 0
  #endif
#endif
#if defined(CONFIG_IDF_TARGET_ESP32S3)
static const int      PIN_SDA = 8, PIN_SCL = 9;
#else
static const int      PIN_SDA = 21, PIN_SCL = 22;
#endif
#if USE_ONBOARD_IO
  #ifdef RGB_BUILTIN
static const int      RGB_PIN = RGB_BUILTIN;
  #else
static const int      RGB_PIN = 48;
  #endif
static const int      PIN_BTN = 0;                  // BOOT button, reads LOW when pressed
static void ledSet(bool on) {
  uint8_t v = on ? 255 : 0;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(RGB_PIN, v, v, v);
#else
  neopixelWrite(RGB_PIN, v, v, v);
#endif
}
static void ledInit() { ledSet(false); }
#else
static const int      PIN_LED = 2, PIN_BTN = 4;
static bool           ledState = false;
static void ledSet(bool on) { ledState = on; digitalWrite(PIN_LED, on ? HIGH : LOW); }
static void ledInit() { pinMode(PIN_LED, OUTPUT); ledSet(false); }
#endif
static bool           blinkState = false;
static const uint32_t PERIOD_US = 10000;            // 100 Hz
static const uint8_t  SAMPLES_PER_PACKET = 5;
static const uint8_t  PROTOCOL_VERSION = 1;
static const uint16_t MAGIC = 0xA55A;

struct Sample {
  uint32_t t_us;
  int16_t  a1[3], g1[3], a2[3], g2[3];
  uint8_t  flags;
  uint8_t  reserved;
} __attribute__((packed));
static_assert(sizeof(Sample) == 30, "Sample must be 30 bytes");

struct Header {
  uint16_t magic;
  uint8_t  version;
  uint8_t  n;
  uint32_t firstSeq;
} __attribute__((packed));
static_assert(sizeof(Header) == 8, "Header must be 8 bytes");

static QueueHandle_t sampleQueue;
static uint32_t overflowCount = 0;          // written by the sampler task only
static uint32_t i2cFailCount[2] = {0, 0};   // written by the sampler task only
#if TRANSPORT_UDP
static WiFiUDP udp;
static IPAddress pcIp;
#endif

// Latest sample, copied by the sampler task for the display task.
static portMUX_TYPE latestMux = portMUX_INITIALIZER_UNLOCKED;
static Sample latestSample;
static uint32_t sampleCount = 0;
static volatile uint32_t lastSyncMs = 0;

// ---------------- OLED ----------------
#if OLED_ENABLE
  #if OLED_OWN_BUS
    #define OLED_WIRE Wire1
  #else
    #define OLED_WIRE Wire
  #endif
// clkAfter = 400 kHz so the library never drops the bus back to 100 kHz after a screen update.
static Adafruit_SSD1306 oled(128, 64, &OLED_WIRE, -1, 400000UL, 400000UL);
static bool oledOk = false;

static void oledInit() {
#if OLED_OWN_BUS
  Wire1.begin(OLED_SDA, OLED_SCL, 400000);
  Wire1.setTimeOut(20);
#endif
  OLED_WIRE.beginTransmission(OLED_ADDR);
  if (OLED_WIRE.endTransmission() != 0) {
#if TRANSPORT_UDP
    Serial.printf("OLED not found at 0x%02X (continuing without display)\n", OLED_ADDR);
#endif
    oledOk = false;
    return;
  }
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);   // false: bus already started above
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.display();
  }
}

static void oledMessage(const char* l1, const char* l2, const char* l3) {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setCursor(0, 0);
  oled.print("KineTrack-6");
  oled.setCursor(0, 16);
  oled.print(l1);
  oled.setCursor(0, 28);
  oled.print(l2);
  oled.setCursor(0, 40);
  oled.print(l3);
  oled.display();
}

// Keeps every gyro field 6 characters wide with at least one leading space.
static void fmtGyro(char* out, size_t n, float v) {
  if (fabsf(v) < 99.95f) {
    snprintf(out, n, "%6.1f", v);
  } else {
    snprintf(out, n, "%6.0f", v);
  }
}

// Three text rows: name/status, accel x y z in g, gyro x y z in deg/s.
static void oledImuBlock(int y, const char* name, uint8_t addr, const int16_t* a, const int16_t* g, bool ok) {
  char line[40];
  char gx[12], gy[12], gz[12];
  snprintf(line, sizeof(line), "%s 0x%02X %s", name, addr, ok ? "ok" : "FAIL");
  oled.setCursor(0, y);
  oled.print(line);
  snprintf(line, sizeof(line), "a %6.2f%6.2f%6.2f",
           a[0] / ACC_LSB_PER_G, a[1] / ACC_LSB_PER_G, a[2] / ACC_LSB_PER_G);
  oled.setCursor(0, y + 8);
  oled.print(line);
  fmtGyro(gx, sizeof(gx), g[0] / GYRO_LSB_PER_DPS);
  fmtGyro(gy, sizeof(gy), g[1] / GYRO_LSB_PER_DPS);
  fmtGyro(gz, sizeof(gz), g[2] / GYRO_LSB_PER_DPS);
  snprintf(line, sizeof(line), "g %s%s%s", gx, gy, gz);
  oled.setCursor(0, y + 16);
  oled.print(line);
}

// Low-priority task on core 0 (Wi-Fi has higher priority there); core 1 stays free for sampling.
static void oledTask(void*) {
  uint32_t lastCount = 0;
  uint32_t lastMs = millis();
  uint32_t rateHz = 0;
  char line[40];
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(OLED_PERIOD_MS));
    Sample s;
    uint32_t count;
    portENTER_CRITICAL(&latestMux);
    s = latestSample;
    count = sampleCount;
    portEXIT_CRITICAL(&latestMux);

    uint32_t now = millis();
    if (now - lastMs >= 1000) {
      rateHz = (count - lastCount) * 1000UL / (now - lastMs);
      lastCount = count;
      lastMs = now;
    }

    oled.clearDisplay();
    oled.setCursor(0, 0);
    oled.print("g,dps  x     y     z");
    // Copy out of the packed struct into aligned arrays (unaligned int16 access can fault on Xtensa).
    int16_t a1[3], g1[3], a2[3], g2[3];
    memcpy(a1, s.a1, 6);
    memcpy(g1, s.g1, 6);
    memcpy(a2, s.a2, 6);
    memcpy(g2, s.g2, 6);
    oledImuBlock(8, "THIGH", ADDR_THIGH, a1, g1, (s.flags & 0x02) == 0);
    oledImuBlock(32, "SHANK", ADDR_SHANK, a2, g2, (s.flags & 0x04) == 0);

#if TRANSPORT_UDP
    const char* link = (WiFi.status() == WL_CONNECTED) ? "UDP" : "noWiFi";
#else
    const char* link = "SER";
#endif
    snprintf(line, sizeof(line), "%s %luHz ovf%lu", link, (unsigned long)rateHz, (unsigned long)overflowCount);
    oled.setCursor(0, 56);
    oled.print(line);
    if (lastSyncMs != 0 && millis() - lastSyncMs < 1000) {   // shows for 1 s after a BOOT press
      oled.fillRect(98, 56, 30, 8, SSD1306_WHITE);
      oled.setTextColor(SSD1306_BLACK);
      oled.setCursor(101, 56);
      oled.print("SYNC");
      oled.setTextColor(SSD1306_WHITE);
    }
    oled.display();
  }
}
#else
static bool oledOk = false;
static void oledInit() {}
static void oledMessage(const char*, const char*, const char*) {}
#endif
// --------------------------------------

static uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readReg(uint8_t addr, uint8_t reg, uint8_t* out) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  *out = Wire.read();
  return true;
}

// Burst-read accel(3), temp(1), gyro(3) = 14 bytes starting at 0x3B.
static bool readImuRaw(uint8_t addr, int16_t a[3], int16_t g[3]) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  a[0] = v[0]; a[1] = v[1]; a[2] = v[2];
  g[0] = v[4]; g[1] = v[5]; g[2] = v[6];
  return true;
}

static bool initImu(uint8_t addr) {
  uint8_t who = 0;
  if (!readReg(addr, 0x75, &who)) return false;
  // Genuine MPU6050 reads 0x68. Some clone boards read 0x70/0x71/0x98; accept and warn.
  bool known = (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x98);
#if TRANSPORT_UDP
  Serial.printf("IMU 0x%02X WHO_AM_I=0x%02X%s\n", addr, who, known ? "" : " (unexpected)");
#else
  (void)known;   // serial mode: the port carries packets only
#endif
  bool ok = writeReg(addr, 0x6B, 0x01);   // wake, clock = gyro X PLL
  delay(50);
  ok &= writeReg(addr, 0x19, 4);          // sample rate divider: 1 kHz/(1+4) = 200 Hz internal
  ok &= writeReg(addr, 0x1A, 0x03);       // DLPF ~42 Hz gyro / 44 Hz accel
  ok &= writeReg(addr, 0x1B, 0x08);       // gyro +-500 deg/s
  ok &= writeReg(addr, 0x1C, 0x08);       // accel +-4 g
  return ok;
}

// Runs every 10 ms on core 1. Both IMUs are read back-to-back (under 1 ms apart).
static void samplerTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t ledOffAtMs = 0;
  bool btnWasDown = false;
  uint8_t consecutiveFail[2] = {0, 0};
  bool pendingOverflow = false;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_US / 1000));
    Sample s;
    memset(&s, 0, sizeof(s));
    s.t_us = micros();
    int16_t a1[3] = {0, 0, 0}, g1[3] = {0, 0, 0}, a2[3] = {0, 0, 0}, g2[3] = {0, 0, 0};
    bool ok1 = readImuRaw(ADDR_THIGH, a1, g1);
    bool ok2 = readImuRaw(ADDR_SHANK, a2, g2);
    memcpy(s.a1, a1, 6); memcpy(s.g1, g1, 6); memcpy(s.a2, a2, 6); memcpy(s.g2, g2, 6);
    if (!ok1) { s.flags |= 0x02; i2cFailCount[0]++; consecutiveFail[0]++; } else consecutiveFail[0] = 0;
    if (!ok2) { s.flags |= 0x04; i2cFailCount[1]++; consecutiveFail[1]++; } else consecutiveFail[1] = 0;
    if (consecutiveFail[0] > 10 || consecutiveFail[1] > 10) {   // bus stuck: restart it
      Wire.end();
      Wire.begin(PIN_SDA, PIN_SCL);
      Wire.setClock(400000);
      Wire.setTimeOut(5);
      consecutiveFail[0] = consecutiveFail[1] = 0;
    }
    bool down = (digitalRead(PIN_BTN) == LOW);
    if (down && !btnWasDown) {
      s.flags |= 0x01;
      ledSet(true);
      ledOffAtMs = millis() + 300;
      lastSyncMs = millis();
    }
    btnWasDown = down;
    if (ledOffAtMs && (int32_t)(millis() - ledOffAtMs) > 0) { ledSet(false); ledOffAtMs = 0; }
    if (pendingOverflow) { s.flags |= 0x08; pendingOverflow = false; }

    portENTER_CRITICAL(&latestMux);
    latestSample = s;
    sampleCount++;
    portEXIT_CRITICAL(&latestMux);

    if (xQueueSend(sampleQueue, &s, 0) != pdTRUE) { overflowCount++; pendingOverflow = true; }
  }
}

static void sendPacket(const void* samples, uint8_t n, uint32_t firstSeq) {   // void*: Arduino's auto-prototype step runs before the struct is defined
  uint8_t buf[sizeof(Header) + SAMPLES_PER_PACKET * sizeof(Sample) + 2];
  Header h = {MAGIC, PROTOCOL_VERSION, n, firstSeq};
  size_t len = 0;
  memcpy(buf + len, &h, sizeof(h)); len += sizeof(h);
  memcpy(buf + len, samples, n * sizeof(Sample)); len += n * sizeof(Sample);
  uint16_t c = crc16(buf, len);
  memcpy(buf + len, &c, 2); len += 2;
#if TRANSPORT_UDP
  udp.beginPacket(pcIp, PC_PORT);
  udp.write(buf, len);
  udp.endPacket();
#else
  Serial.write(buf, len);
#endif
}

void setup() {
  Serial.begin(TRANSPORT_UDP ? 115200 : SERIAL_BAUD);
  ledInit();
  pinMode(PIN_BTN, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5);
  oledInit();
  oledMessage("Starting...", "", "");

  bool a = initImu(ADDR_THIGH), b = initImu(ADDR_SHANK);
  if (!a || !b) {
#if TRANSPORT_UDP
    Serial.printf("IMU init failed (thigh %d, shank %d). Check wiring and AD0.\n", a, b);
#endif
    oledMessage("IMU init FAILED",
                a ? "thigh 0x68 ok" : "thigh 0x68 FAIL",
                b ? "shank 0x69 ok" : "shank 0x69 FAIL");
    for (;;) { blinkState = !blinkState; ledSet(blinkState); delay(150); }   // fast blink = IMU not found
  }
#if TRANSPORT_UDP
  oledMessage("WiFi connecting to", WIFI_SSID, "(2.4 GHz only)");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                 // modem sleep adds tens of ms of jitter
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print('.'); }
  Serial.print("\nip "); Serial.println(WiFi.localIP());
  pcIp.fromString(PC_IP_STR);
  char ipLine[28], pcLine[28];
  snprintf(ipLine, sizeof(ipLine), "me %s", WiFi.localIP().toString().c_str());
  snprintf(pcLine, sizeof(pcLine), "pc %s", PC_IP_STR);
  oledMessage("WiFi connected", ipLine, pcLine);
  delay(1500);
#endif
  sampleQueue = xQueueCreate(200, sizeof(Sample));   // 2 s of slack for Wi-Fi hiccups
  xTaskCreatePinnedToCore(samplerTask, "sampler", 4096, nullptr, 3, nullptr, 1);
#if OLED_ENABLE
  if (oledOk) {
    xTaskCreatePinnedToCore(oledTask, "oled", 4096, nullptr, 1, nullptr, 0);
  }
#endif
}

void loop() {
  static Sample batch[SAMPLES_PER_PACKET];
  static uint8_t filled = 0;
  static uint32_t seq = 0, firstSeq = 0;
  Sample s;
  if (xQueueReceive(sampleQueue, &s, pdMS_TO_TICKS(20)) == pdTRUE) {
    if (filled == 0) firstSeq = seq;
    batch[filled++] = s;
    seq++;
    if (filled == SAMPLES_PER_PACKET) { sendPacket(batch, filled, firstSeq); filled = 0; }
  }
#if TRANSPORT_UDP
  static uint32_t lastReconnect = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastReconnect > 2000) {
    lastReconnect = millis();
    WiFi.reconnect();
  }
  static uint32_t lastReport = 0;
  if (millis() - lastReport > 5000) {
    lastReport = millis();
    Serial.printf("seq %lu overflow %lu i2cfail %lu/%lu\n", (unsigned long)seq,
                  (unsigned long)overflowCount, (unsigned long)i2cFailCount[0], (unsigned long)i2cFailCount[1]);
  }
#endif
}

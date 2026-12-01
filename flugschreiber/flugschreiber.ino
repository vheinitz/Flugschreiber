// Flugdatenschreiber (FDR): ESP32-C3 SuperMini + MPU-6050
//
// Hardware
//   MPU-6050   I2C 0x68, SDA=GPIO8, SCL=GPIO9
//   Arming     Taster GPIO4 -> GND (interner Pull-up)
//   Status-LED optional GPIO3 -> 330 Ohm -> LED -> GND
//              (die Onboard-LED liegt auf GPIO8 = SDA und ist nicht nutzbar)
//
// Ablauf
//   DISARMED --Taster/ARM--> ARMED (zeichnet auf, 50 Hz)
//   ARMED: Landeerkennung = Aufprall (|a| > IMPACT_G) und danach Stillstand
//          für STILL_MS -> Log schließen -> DISARMED.
//          Taster im ARMED-Zustand beendet die Aufzeichnung manuell.
//   Aufprall allein reicht nicht (Handstart erzeugt auch einen Stoß), und
//   Stillstand allein nicht (Flugzeug liegt nach dem Arming oft noch am Boden).
//
// Koordinaten nach DIN 9300 / ISO 1151 (körperfest, FRD):
//   x vorn, y rechts, z unten; p,q,r = Drehraten um x,y,z;
//   Rollwinkel phi positiv = rechte Fläche unten, Nickwinkel theta positiv = Nase hoch.
//   Ein Beschleunigungssensor misst die spezifische Kraft: in Ruhe ist az = -1 g.
//   Einbau-Annahme: Chip oben, Sensor-X nach vorn. Restliche Schräglage
//   beseitigt die Einbaulage-Korrektur (COMMAND LEVEL_CAL).
//
// Kommunikation: Binärprotokoll (siehe Msg unten, Namen angelehnt an MAVLink),
//   per ESP-NOW (Kanal 1) zur Bodenstation und gleichzeitig über USB:
//   USB raus:  "RX <eigene MAC> <hex>\n" für jeden gesendeten Frame
//   USB rein:  "TX <hex>\n" wird behandelt wie ein per ESP-NOW empfangener Frame
//   Zeilen mit '#' sind Klartext-Meldungen.
//   Damit spricht eine Gegenstelle (App, Python) mit dem Schreiber direkt per
//   Kabel genauso wie über die Bodenstation.

#include <Wire.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <algorithm>
#include <vector>

// ---------------- Konfiguration ----------------
const int SDA_PIN = 8, SCL_PIN = 9, ARM_PIN = 4, LED_PIN = 3;
const uint8_t MPU = 0x68;
const uint32_t SAMPLE_US = 10000;   // 100 Hz Filterrate
const int LOG_DIV = 2;              // 50 Hz ins Log
const int LIVE_DIV = 10;            // 10 Hz Live-Telemetrie
const float ALPHA = 0.98f;          // Komplementärfilter: Anteil Gyro
const float ACC_GATE_G = 0.15f;     // weicht |a| mehr als das von g0 ab, ist der
                                    // Acc durch Flugmanöver verfälscht -> nur Gyro
const float IMPACT_G = 2.0f;
const uint32_t IMPACT_ARM_DELAY_MS = 1000;  // Stoß beim Tasterdrücken ignorieren
const float STILL_ACC_G = 0.05f;    // Stillstand: ||a|-g0| darunter ...
const float STILL_RATE_DPS = 4.0f;  // ... und |omega| darunter ...
const uint32_t STILL_MS = 3000;     // ... so lange ununterbrochen
const uint32_t MIN_FREE_BYTES = 16384;
const int WIFI_CHANNEL = 1;

const float ACC_LSB = 2048.0f;      // ±16 g (Aufprall!)
const float GYR_LSB = 32.8f;        // ±1000 °/s

// ---------------- Protokoll ----------------
enum Msg : uint8_t {
  MSG_HEARTBEAT = 0x01, MSG_LIVE = 0x02,
  MSG_LOG_REQUEST_LIST = 0x10, MSG_LOG_ENTRY = 0x11,
  MSG_LOG_REQUEST_DATA = 0x12, MSG_LOG_DATA = 0x13, MSG_LOG_ERASE = 0x14,
  MSG_COMMAND = 0x20, MSG_STATUSTEXT = 0x30,
};
enum Cmd : uint8_t { CMD_LEVEL_CAL = 1, CMD_CLEAR_CAL = 2, CMD_ARM = 3, CMD_DISARM = 4 };
enum State : uint8_t { DISARMED = 0, ARMED = 1 };
enum LogFlags : uint16_t { LF_LANDED = 1, LF_MANUAL = 2, LF_FLASH_FULL = 4, LF_IMPACT = 8 };

// Ein Messpunkt, identisch im Log und in MSG_LIVE. Ganzzahlig skaliert.
struct __attribute__((packed)) Sample {
  uint32_t t_ms;          // seit Arming (Live: seit Start)
  int16_t ax, ay, az;     // mg
  int16_t p, q, r;        // 0,1 °/s
  int16_t roll, pitch;    // 0,01 °
};
static_assert(sizeof(Sample) == 20, "Sample");

// Kopf jeder Log-Datei; wird beim Schließen mit den Endwerten überschrieben.
struct __attribute__((packed)) LogHeader {
  char magic[4];          // "FDR1"
  uint16_t version;       // 1
  uint16_t rate_hz;       // 50
  uint16_t sample_size;   // 20
  uint16_t flags;         // LogFlags
  uint32_t log_num;
  uint32_t sample_count;
  uint32_t impact_ms;     // Zeitpunkt des letzten Aufpralls (0 = keiner)
  uint32_t duration_ms;
  uint16_t max_accel_mg;
  uint16_t reserved;
};
static_assert(sizeof(LogHeader) == 32, "LogHeader");

struct __attribute__((packed)) MsgHeartbeat {
  uint8_t msg; uint8_t state; uint8_t impact_seen; uint8_t calibrated;
  uint16_t log_count; uint32_t free_bytes; uint32_t uptime_ms;
};
struct __attribute__((packed)) MsgLive { uint8_t msg; uint8_t state; Sample s; };
struct __attribute__((packed)) MsgLogEntry {
  uint8_t msg; uint16_t log_num; uint16_t index; uint16_t count;
  uint32_t size; uint32_t duration_ms; uint16_t max_accel_mg; uint16_t flags;
};
struct __attribute__((packed)) MsgLogRequestData { uint8_t msg; uint16_t log_num; uint32_t ofs; uint32_t count; };
const int LOG_DATA_MAX = 232;
struct __attribute__((packed)) MsgLogData { uint8_t msg; uint16_t log_num; uint32_t ofs; uint8_t count; uint8_t data[LOG_DATA_MAX]; };
struct __attribute__((packed)) MsgLogErase { uint8_t msg; uint16_t log_num; };  // 0xFFFF = alle
struct __attribute__((packed)) MsgCommand { uint8_t msg; uint8_t cmd; };

// Woher eine Anfrage kam -> wohin die Antwort geht.
struct Source { bool usb; uint8_t mac[6]; };
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---------------- Zustand ----------------
float gb[3] = {0, 0, 0};            // Gyro-Bias, Sensorsystem, roh
float R[3][3];                      // Sensor -> Körper (inkl. Einbaulage)
bool calibrated = false;
float g0 = 1.0f;                    // |a| in Ruhe (enthält Skalenfehler des Sensors)
float roll = 0, pitch = 0;          // rad
State state = DISARMED;
Preferences prefs;
uint8_t myMac[6];

File logFile;
LogHeader hdr;
uint32_t armMs = 0, stillSince = 0;
bool impactSeen = false;
Sample logBuf[25];                  // 0,5 s puffern, dann ein Flash-Schreibvorgang
int logBufN = 0;

struct RxFrame { uint8_t mac[6]; uint8_t len; uint8_t data[250]; };
QueueHandle_t rxQueue;
volatile bool sendDone = true;

// ---------------- Hilfsfunktionen ----------------
// Basis: Chip oben, Sensor-X vorn -> Körper-FRD = 180° um x.
const float S_BASE[3][3] = {{1, 0, 0}, {0, -1, 0}, {0, 0, -1}};

void matMul(const float A[3][3], const float B[3][3], float C[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
}
void rotate(const float M[3][3], float v[3]) {
  float o[3];
  for (int i = 0; i < 3; i++) o[i] = M[i][0] * v[0] + M[i][1] * v[1] + M[i][2] * v[2];
  memcpy(v, o, sizeof(o));
}
float wrapPi(float a) {
  while (a > PI) a -= 2 * PI;
  while (a < -PI) a += 2 * PI;
  return a;
}
int16_t sat16(float v) { return (int16_t)constrain(lroundf(v), -32768, 32767); }

void wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
bool readRaw(int16_t v[7]) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  return true;
}
void average(int n, float acc[3], float gyr[3]) {   // acc in g, gyr roh
  int16_t v[7];
  for (int k = 0; k < 3; k++) acc[k] = gyr[k] = 0;
  for (int i = 0; i < n; i++) {
    readRaw(v);
    for (int k = 0; k < 3; k++) { acc[k] += v[k] / ACC_LSB; gyr[k] += v[4 + k]; }
    delay(5);
  }
  for (int k = 0; k < 3; k++) { acc[k] /= n; gyr[k] /= n; }
}

// ---------------- Senden ----------------
void usbFrame(const uint8_t *mac, const void *data, int len) {
  static const char *hx = "0123456789abcdef";
  char line[16 + 2 * 250 + 2];
  int n = sprintf(line, "RX %02x%02x%02x%02x%02x%02x ", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  const uint8_t *d = (const uint8_t *)data;
  for (int i = 0; i < len; i++) { line[n++] = hx[d[i] >> 4]; line[n++] = hx[d[i] & 15]; }
  line[n++] = '\n';
  Serial.write((const uint8_t *)line, n);
}

void espnowSend(const uint8_t *mac, const void *data, int len) {
  if (!esp_now_is_peer_exist(mac)) {
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, mac, 6);
    p.channel = WIFI_CHANNEL;
    esp_now_add_peer(&p);
  }
  // Auf den vorigen Sendeabschluss warten, sonst läuft die ESP-NOW-Warteschlange über.
  uint32_t t0 = millis();
  while (!sendDone && millis() - t0 < 30) delay(1);
  sendDone = false;
  if (esp_now_send(mac, (const uint8_t *)data, len) != ESP_OK) sendDone = true;
}

// Antwort an den Anfragenden.
void reply(const Source &src, const void *data, int len) {
  if (src.usb) usbFrame(myMac, data, len);
  else espnowSend(src.mac, data, len);
}
// Rundsendung: ESP-NOW-Broadcast und USB.
void broadcast(const void *data, int len) {
  espnowSend(BCAST, data, len);
  usbFrame(myMac, data, len);
}
void statusText(const char *fmt, ...) {
  uint8_t buf[1 + 200];
  buf[0] = MSG_STATUSTEXT;
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf((char *)buf + 1, 200, fmt, ap);
  va_end(ap);
  n = constrain(n, 0, 199);
  Serial.printf("# %s\n", (char *)buf + 1);
  broadcast(buf, 1 + n);
}

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len <= 0 || len > 250) return;
  RxFrame f;
  memcpy(f.mac, info->src_addr, 6);
  f.len = len;
  memcpy(f.data, data, len);
  xQueueSend(rxQueue, &f, 0);
}
void onSent(const esp_now_send_info_t *, esp_now_send_status_t) { sendDone = true; }

// ---------------- Logs im Flash ----------------
String logPath(uint16_t n) { char b[24]; sprintf(b, "/logs/%05u.bin", n); return String(b); }

int countLogs() {
  int n = 0;
  File d = LittleFS.open("/logs");
  for (File f = d.openNextFile(); f; f = d.openNextFile()) n++;
  return n;
}
uint32_t freeBytes() { return LittleFS.totalBytes() - LittleFS.usedBytes(); }

void flushLogBuf() {
  if (logBufN && logFile) logFile.write((const uint8_t *)logBuf, logBufN * sizeof(Sample));
  logBufN = 0;
}

void startLog() {
  if (freeBytes() < MIN_FREE_BYTES) { statusText("Flash voll - Logs löschen"); return; }
  uint32_t num = prefs.getUInt("lognum", 1);
  prefs.putUInt("lognum", num + 1);
  memset(&hdr, 0, sizeof(hdr));
  memcpy(hdr.magic, "FDR1", 4);
  hdr.version = 1;
  hdr.rate_hz = 1000000 / (SAMPLE_US * LOG_DIV);
  hdr.sample_size = sizeof(Sample);
  hdr.log_num = num;
  logFile = LittleFS.open(logPath(num), "w");
  if (!logFile) { statusText("Log-Datei nicht anlegbar"); return; }
  logFile.write((const uint8_t *)&hdr, sizeof(hdr));
  armMs = millis();
  impactSeen = false;
  stillSince = 0;
  logBufN = 0;
  state = ARMED;
  statusText("ARMED - Log %u", num);
}

void stopLog(uint16_t why) {
  flushLogBuf();
  hdr.flags |= why | (impactSeen ? LF_IMPACT : 0);
  hdr.duration_ms = millis() - armMs;
  logFile.seek(0);
  logFile.write((const uint8_t *)&hdr, sizeof(hdr));
  logFile.close();
  state = DISARMED;
  statusText("DISARMED - Log %u: %.1f s, %u Punkte, max %.1f g%s", hdr.log_num,
             hdr.duration_ms / 1000.0f, hdr.sample_count, hdr.max_accel_mg / 1000.0f,
             why == LF_LANDED ? ", Landung erkannt" : why == LF_MANUAL ? ", manuell" : ", Flash voll");
}

// ---------------- Kalibrierung ----------------
void setRotation(const float L[3][3]) { matMul(L, S_BASE, R); }

// Einbaulage: kleinste Drehung, die die gemessene spezifische Kraft auf
// (0,0,-1) bringt (Rodrigues). Um die Hochachse wird nicht gedreht, das ist
// aus der Schwerkraft auch nicht bestimmbar.
void levelCalibrate() {
  float a[3], g[3];
  average(200, a, g);
  rotate(S_BASE, a);
  float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (n < 0.8f || n > 1.2f) { statusText("Einbaulage abgebrochen: |a|=%.2f g, nicht ruhig", n); return; }
  for (int k = 0; k < 3; k++) a[k] /= n;
  const float t[3] = {0, 0, -1};
  float v[3] = {a[1] * t[2] - a[2] * t[1], a[2] * t[0] - a[0] * t[2], a[0] * t[1] - a[1] * t[0]};
  float c = a[0] * t[0] + a[1] * t[1] + a[2] * t[2];
  float L[3][3];
  if (c < -0.999f) {                 // genau kopfüber: 180° um x
    float F[3][3] = {{1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    memcpy(L, F, sizeof(L));
  } else {
    float K[3][3] = {{0, -v[2], v[1]}, {v[2], 0, -v[0]}, {-v[1], v[0], 0}};
    float K2[3][3];
    matMul(K, K, K2);
    float k = 1.0f / (1.0f + c);
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) L[i][j] = (i == j) + K[i][j] + K2[i][j] * k;
  }
  setRotation(L);
  prefs.putBytes("L", L, sizeof(L));
  calibrated = true;
  roll = pitch = 0;
  statusText("Einbaulage gespeichert (Sensor %.1f° geneigt)", acosf(constrain(c, -1.f, 1.f)) * RAD_TO_DEG);
}

void clearCalibration() {
  float I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  setRotation(I);
  prefs.remove("L");
  calibrated = false;
  statusText("Einbaulage gelöscht");
}

void initAttitude() {
  float a[3], g[3];
  average(20, a, g);
  rotate(R, a);
  roll = atan2f(-a[1], -a[2]);
  pitch = atan2f(a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
}

// ---------------- Protokoll-Behandlung ----------------
void handleFrame(const Source &src, const uint8_t *d, int len) {
  switch (d[0]) {
    case MSG_LOG_REQUEST_LIST: {
      // Dateien sortiert nach Nummer melden
      uint16_t nums[256]; int n = 0;
      File dir = LittleFS.open("/logs");
      for (File f = dir.openNextFile(); f && n < 256; f = dir.openNextFile())
        nums[n++] = atoi(f.name());
      std::sort(nums, nums + n);
      if (n == 0) { MsgLogEntry e = {MSG_LOG_ENTRY, 0, 0, 0, 0, 0, 0, 0}; reply(src, &e, sizeof(e)); }
      for (int i = 0; i < n; i++) {
        File f = LittleFS.open(logPath(nums[i]), "r");
        LogHeader h = {};
        f.read((uint8_t *)&h, sizeof(h));
        MsgLogEntry e = {MSG_LOG_ENTRY, nums[i], (uint16_t)i, (uint16_t)n, (uint32_t)f.size(),
                         h.duration_ms, h.max_accel_mg, h.flags};
        f.close();
        reply(src, &e, sizeof(e));
      }
      break;
    }
    case MSG_LOG_REQUEST_DATA: {
      if (len < (int)sizeof(MsgLogRequestData)) break;
      if (state != DISARMED) { statusText("Download nur im Zustand DISARMED"); break; }
      MsgLogRequestData q; memcpy(&q, d, sizeof(q));
      File f = LittleFS.open(logPath(q.log_num), "r");
      if (!f) { statusText("Log %u fehlt", q.log_num); break; }
      uint32_t end = min((uint32_t)f.size(), q.ofs + q.count);
      f.seek(q.ofs);
      MsgLogData m; m.msg = MSG_LOG_DATA; m.log_num = q.log_num;
      // MAVLink-Prinzip: Bereich am Stück senden; Lücken fordert die Gegenstelle neu an.
      for (uint32_t o = q.ofs; o < end; o += LOG_DATA_MAX) {
        m.ofs = o;
        m.count = f.read(m.data, min((uint32_t)LOG_DATA_MAX, end - o));
        reply(src, &m, 8 + m.count);
      }
      if (q.ofs >= end) { m.ofs = q.ofs; m.count = 0; reply(src, &m, 8); }  // EOF-Marker
      f.close();
      break;
    }
    case MSG_LOG_ERASE: {
      if (len < (int)sizeof(MsgLogErase)) break;
      if (state != DISARMED) { statusText("Löschen nur im Zustand DISARMED"); break; }
      MsgLogErase e; memcpy(&e, d, sizeof(e));
      if (e.log_num == 0xFFFF) {
        File dir = LittleFS.open("/logs");
        std::vector<String> names;
        for (File f = dir.openNextFile(); f; f = dir.openNextFile()) names.push_back(String("/logs/") + f.name());
        for (auto &p : names) LittleFS.remove(p);
        statusText("Alle Logs gelöscht");
      } else {
        statusText(LittleFS.remove(logPath(e.log_num)) ? "Log %u gelöscht" : "Log %u fehlt", e.log_num);
      }
      break;
    }
    case MSG_COMMAND: {
      if (len < 2) break;
      switch (d[1]) {
        case CMD_LEVEL_CAL:
          if (state == DISARMED) levelCalibrate(); else statusText("Kalibrieren nur DISARMED");
          break;
        case CMD_CLEAR_CAL: clearCalibration(); initAttitude(); break;
        case CMD_ARM: if (state == DISARMED) startLog(); break;
        case CMD_DISARM: if (state == ARMED) stopLog(LF_MANUAL); break;
      }
      break;
    }
  }
}

void pollUsb() {
  static char line[600];
  static int n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (n < (int)sizeof(line) - 1) line[n++] = c; continue; }
    line[n] = 0; n = 0;
    if (strncmp(line, "TX ", 3) != 0) continue;
    uint8_t buf[250]; int len = 0;
    for (const char *p = line + 3; p[0] && p[1] && len < 250; p += 2) {
      char h[3] = {p[0], p[1], 0};
      buf[len++] = strtoul(h, nullptr, 16);
    }
    if (len) { Source s = {true, {}}; handleFrame(s, buf, len); }
  }
}

// ---------------- Setup / Loop ----------------
void setup() {
  Serial.setTxBufferSize(4096);   // vor begin: Log-Download über USB kommt als Schwall
  Serial.begin(115200);
  // Timeout 2 ms, NICHT 0: in HWCDC::write() läuft "tries = tx_timeout_ms; tries--"
  // bei 0 über (uint32) und write() wartet dann endlos auf einen lesenden Host
  // (arduino-esp32 3.3.3, HWCDC.cpp). Mit 2 ms gibt write() auf und puffert danach
  // nicht-blockierend, solange niemand liest (Flug am Akku, Port am PC zu).
  Serial.setTxTimeoutMs(2);
  pinMode(ARM_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  delay(500);

  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  wr(0x6B, 0x00);   // aus Sleep wecken
  wr(0x1A, 0x03);   // DLPF ~44 Hz gegen Motorvibration
  wr(0x1B, 0x10);   // Gyro ±1000 °/s
  wr(0x1C, 0x18);   // Acc ±16 g
  delay(100);

  if (!LittleFS.begin(true)) Serial.println("# LittleFS defekt");
  LittleFS.mkdir("/logs");

  prefs.begin("fdr", false);
  float L[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  calibrated = prefs.getBytes("L", L, sizeof(L)) == sizeof(L);
  setRotation(L);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  WiFi.macAddress(myMac);
  rxQueue = xQueueCreate(8, sizeof(RxFrame));
  if (esp_now_init() != ESP_OK) Serial.println("# ESP-NOW init fehlgeschlagen");
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);

  // Gyro-Bias und Ruhebetrag g0: 1 s mitteln, Flugzeug ruhig halten.
  digitalWrite(LED_PIN, HIGH);
  float a[3];
  average(200, a, gb);
  g0 = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  digitalWrite(LED_PIN, LOW);
  initAttitude();
  statusText("Flugschreiber bereit, g0=%.3f, Einbaulage %s, %d Logs, %u kB frei",
             g0, calibrated ? "kalibriert" : "NICHT kalibriert", countLogs(), freeBytes() / 1024);
}

void handleButton() {
  static bool last = HIGH;
  static uint32_t tChange = 0;
  bool b = digitalRead(ARM_PIN);
  if (b != last && millis() - tChange > 50) {   // Entprellen
    tChange = millis();
    last = b;
    if (b == LOW) {
      if (state == DISARMED) startLog(); else stopLog(LF_MANUAL);
    }
  }
}

void updateLed() {
  uint32_t t = millis();
  bool on = state == DISARMED ? false
          : impactSeen ? (t / 100) % 2      // Aufprall gesehen, warte auf Stillstand
                       : (t / 250) % 2;     // zeichnet auf
  digitalWrite(LED_PIN, on);
}

void loop() {
  static uint32_t next = micros(), last = micros(), lastHb = 0;
  static int cnt = 0;

  pollUsb();
  RxFrame f;
  while (xQueueReceive(rxQueue, &f, 0) == pdTRUE) {
    Source s = {false, {}};
    memcpy(s.mac, f.mac, 6);
    handleFrame(s, f.data, f.len);
  }
  handleButton();
  updateLed();

  if (millis() - lastHb >= 1000) {
    lastHb = millis();
    MsgHeartbeat h = {MSG_HEARTBEAT, state, impactSeen, calibrated,
                      (uint16_t)countLogs(), freeBytes(), millis()};
    broadcast(&h, sizeof(h));
  }

  uint32_t now = micros();
  if ((int32_t)(now - next) < 0) return;
  next += SAMPLE_US;
  if ((int32_t)(now - next) > 50000) next = now;   // nach langem Block (Download) nicht nachholen

  int16_t v[7];
  if (!readRaw(v)) return;
  // dt gemessen statt fest: Flash-Schreibvorgänge können einige ms blockieren.
  float dt = constrain((now - last) * 1e-6f, 0.001f, 0.05f);
  last = now;

  float a[3] = {v[0] / ACC_LSB, v[1] / ACC_LSB, v[2] / ACC_LSB};
  float w[3] = {(v[4] - gb[0]) / GYR_LSB, (v[5] - gb[1]) / GYR_LSB, (v[6] - gb[2]) / GYR_LSB};
  rotate(R, a);
  rotate(R, w);
  float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  float wn = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  float p = w[0] * DEG_TO_RAD, q = w[1] * DEG_TO_RAD, r = w[2] * DEG_TO_RAD;

  // Euler-Kinematik: Körper-Drehraten -> Änderung von Roll/Nick.
  float sp = sinf(roll), cp = cosf(roll);
  float ct = cosf(pitch);
  if (fabsf(ct) < 0.05f) ct = copysignf(0.05f, ct);   // Singularität bei ±90° Nick
  float rollDot = p + (q * sp + r * cp) * sinf(pitch) / ct;
  float pitchDot = q * cp - r * sp;
  float rg = roll + rollDot * dt, pg = pitch + pitchDot * dt;
  if (fabsf(an - g0) < ACC_GATE_G) {
    float accRoll = atan2f(-a[1], -a[2]);
    float accPitch = atan2f(a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
    roll = wrapPi(accRoll + ALPHA * wrapPi(rg - accRoll));
    pitch = accPitch + ALPHA * (pg - accPitch);
  } else {
    roll = wrapPi(rg);
    pitch = constrain(pg, -HALF_PI, HALF_PI);
  }

  uint32_t tArm = state == ARMED ? millis() - armMs : millis();
  Sample s = {tArm, sat16(a[0] * 1000), sat16(a[1] * 1000), sat16(a[2] * 1000),
              sat16(w[0] * 10), sat16(w[1] * 10), sat16(w[2] * 10),
              sat16(roll * RAD_TO_DEG * 100), sat16(pitch * RAD_TO_DEG * 100)};

  if (state == ARMED) {
    hdr.max_accel_mg = max(hdr.max_accel_mg, (uint16_t)min(an * 1000, 65535.0f));
    // Landeerkennung: Aufprall, danach Stillstand.
    if (tArm > IMPACT_ARM_DELAY_MS && an > IMPACT_G) {
      impactSeen = true;
      hdr.impact_ms = tArm;
      stillSince = 0;
    }
    bool still = fabsf(an - g0) < STILL_ACC_G && wn < STILL_RATE_DPS;
    if (!still) stillSince = 0;
    else if (!stillSince) stillSince = millis();

    if (cnt % LOG_DIV == 0) {
      logBuf[logBufN++] = s;
      hdr.sample_count++;
      if (logBufN == (int)(sizeof(logBuf) / sizeof(logBuf[0]))) {
        flushLogBuf();
        if (freeBytes() < MIN_FREE_BYTES) stopLog(LF_FLASH_FULL);
      }
    }
    if (state == ARMED && impactSeen && stillSince && millis() - stillSince >= STILL_MS)
      stopLog(LF_LANDED);
  }

  if (++cnt % LIVE_DIV == 0) {
    MsgLive m = {MSG_LIVE, state, s};
    broadcast(&m, sizeof(m));
  }
}

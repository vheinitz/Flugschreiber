// Bodenstation (GCS-Brücke): ESP32-C3 mit 0,42"-OLED, hängt per USB-OTG am Handy oder am PC.
//
// Transparente Brücke ESP-NOW <-> USB; die Protokoll-Logik steckt in der App.
//
//   ESP-NOW empfangen  -> USB "RX <mac> <hex>\n"
//   USB "TX <hex>\n"   -> ESP-NOW an den zuletzt gehörten Flugschreiber
//                         (vorher: Broadcast)
//
// Gleiche Zeilen wie der Flugschreiber direkt am Kabel: die App merkt keinen
// Unterschied. Kanal muss zum Flugschreiber passen (WIFI_CHANNEL).
//
// Das OLED zeigt nur an (HEARTBEAT/LIVE mitgelesen, dazu die Empfangsstärke
// RSSI für Reichweitentests). Ändert sich das Protokoll, muss nur die Anzeige
// angepasst werden; die Brückenfunktion bleibt gleich.
//
// OLED: SSD1306 72x40 an I2C 0x3C, SDA=GPIO5, SCL=GPIO6. Der Controller hat
// einen 128x64-Puffer, das Panel zeigt davon den Ausschnitt ab (OX, OY).
//
// Zwei Watchdogs (2026-12-01, nach einmal "kein FDR" am Handy, das erst
// Ab-/Anstecken behob; Ursache nicht geklärt):
//   - Task-Watchdog: hängt loop() länger als WDT_S, Neustart des Chips.
//   - Funk-Watchdog: RADIO_SILENCE_MS lang kein ESP-NOW-Frame, ESP-NOW und
//     WLAN neu starten. Der Flugschreiber sendet jede Sekunde einen
//     HEARTBEAT; ist er aus, startet der Funk eben alle 10 s neu (harmlos).

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

const int WIFI_CHANNEL = 1;
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
const uint32_t WDT_S = 5, RADIO_SILENCE_MS = 10000;
const int OLED_SDA = 5, OLED_SCL = 6, OX = 28, OY = 24, OW = 72, OH = 40;

struct RxFrame { uint8_t mac[6]; int8_t rssi; uint8_t len; uint8_t data[250]; };
QueueHandle_t rxQueue;
uint8_t fdrMac[6];
bool fdrKnown = false;
volatile bool sendDone = true;
uint32_t lastRx = 0;   // millis() des letzten ESP-NOW-Frames (Funk-Watchdog)

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;
// Anzeigezustand, aus mitgelesenen Frames
struct {
  uint32_t lastHb = 0, lastLive = 0, lastData = 0;
  uint8_t state = 0, impact = 0, calibrated = 0;
  uint16_t logs = 0;
  float roll = 0, pitch = 0;
  int8_t rssi = 0;
} disp;

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len <= 0 || len > 250) return;
  RxFrame f;
  memcpy(f.mac, info->src_addr, 6);
  f.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
  f.len = len;
  memcpy(f.data, data, len);
  xQueueSend(rxQueue, &f, 0);
}
void onSent(const esp_now_send_info_t *, esp_now_send_status_t) { sendDone = true; }

void send(const uint8_t *mac, const uint8_t *data, int len) {
  if (!esp_now_is_peer_exist(mac)) {
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, mac, 6);
    p.channel = WIFI_CHANNEL;
    esp_now_add_peer(&p);
  }
  uint32_t t0 = millis();
  while (!sendDone && millis() - t0 < 30) delay(1);
  sendDone = false;
  if (esp_now_send(mac, data, len) != ESP_OK) sendDone = true;
}

// Nur für die Anzeige: HEARTBEAT (0x01) und LIVE (0x02) mitlesen.
void peek(const RxFrame &f) {
  const uint8_t *d = f.data;
  disp.rssi = f.rssi;
  if (d[0] == 0x01 && f.len >= 14) {
    disp.lastHb = millis();
    disp.state = d[1]; disp.impact = d[2]; disp.calibrated = d[3];
    disp.logs = d[4] | d[5] << 8;
  } else if (d[0] == 0x02 && f.len >= 22) {
    disp.lastLive = millis();
    disp.roll = (int16_t)(d[18] | d[19] << 8) / 100.0f;   // Sample ab Byte 2, roll bei +16
    disp.pitch = (int16_t)(d[20] | d[21] << 8) / 100.0f;
  } else if (d[0] == 0x13) {
    disp.lastData = millis();
  }
}

void drawOled() {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  bool alive = disp.lastHb && millis() - disp.lastHb < 3000;
  oled.setCursor(OX, OY);
  if (!alive) {
    oled.print("kein FDR");
    oled.setCursor(OX, OY + 10); oled.print("Kanal "); oled.print(WIFI_CHANNEL);
    oled.drawRect(OX, OY, OW, OH, SSD1306_WHITE);   // Rahmen = sichtbarer Bereich
  } else {
    oled.print(disp.state ? (disp.impact ? "ARM AUFPR" : "ARMED") : "DISARMED");
    oled.setCursor(OX, OY + 8);  oled.printf("R%+4.0f N%+3.0f", disp.roll, disp.pitch);
    oled.setCursor(OX, OY + 16); oled.printf("Logs %u %s", disp.logs, disp.calibrated ? "" : "!K");
    oled.setCursor(OX, OY + 24); oled.printf("RSSI %d", disp.rssi);
    if (millis() - disp.lastData < 1000) { oled.setCursor(OX, OY + 32); oled.print("Download"); }
  }
  oled.display();
}

void radioStart() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  sendDone = true;
  lastRx = millis();
}

// Peers gehen bei esp_now_deinit verloren; send() trägt sie bei Bedarf neu ein.
void radioRestart() {
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);
  delay(50);
  radioStart();
  Serial.println("# Funk-Watchdog: ESP-NOW neu gestartet");
}

void setup() {
  // Größerer Puffer (vor begin!): ein Log-Download kommt als Paketschwall.
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  // Timeout 2 ms, NICHT 0: in HWCDC::write() läuft "tries = tx_timeout_ms; tries--"
  // bei 0 über (uint32) und write() wartet dann endlos auf einen lesenden Host
  // (arduino-esp32 3.3.3, HWCDC.cpp). Mit 2 ms gibt write() auf und puffert danach
  // nicht-blockierend, solange niemand liest (Flug am Akku, Port am PC zu).
  Serial.setTxTimeoutMs(2);
  Wire.begin(OLED_SDA, OLED_SCL, 400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  rxQueue = xQueueCreate(32, sizeof(RxFrame));
  radioStart();
  // Der Arduino-Core richtet den Task-Watchdog schon ein, nur ohne loop().
  esp_task_wdt_config_t wdt = { .timeout_ms = WDT_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt);
  esp_task_wdt_add(NULL);
  Serial.printf("# Bodenstation bereit, MAC %s, Kanal %d, OLED %s\n",
                WiFi.macAddress().c_str(), WIFI_CHANNEL, oledOk ? "ok" : "fehlt");
}

void loop() {
  static const char *hx = "0123456789abcdef";
  esp_task_wdt_reset();
  RxFrame f;
  while (xQueueReceive(rxQueue, &f, 0) == pdTRUE) {
    lastRx = millis();
    if (!fdrKnown || memcmp(fdrMac, f.mac, 6)) {
      memcpy(fdrMac, f.mac, 6);
      fdrKnown = true;
      Serial.printf("# Flugschreiber %02x:%02x:%02x:%02x:%02x:%02x\n",
                    f.mac[0], f.mac[1], f.mac[2], f.mac[3], f.mac[4], f.mac[5]);
    }
    peek(f);
    char line[16 + 2 * 250 + 2];
    int n = sprintf(line, "RX %02x%02x%02x%02x%02x%02x ", f.mac[0], f.mac[1], f.mac[2], f.mac[3], f.mac[4], f.mac[5]);
    for (int i = 0; i < f.len; i++) { line[n++] = hx[f.data[i] >> 4]; line[n++] = hx[f.data[i] & 15]; }
    line[n++] = '\n';
    Serial.write((const uint8_t *)line, n);
  }

  static char in[600];
  static int n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (n < (int)sizeof(in) - 1) in[n++] = c; continue; }
    in[n] = 0; n = 0;
    if (strncmp(in, "TX ", 3) != 0) continue;
    uint8_t buf[250]; int len = 0;
    for (const char *p = in + 3; p[0] && p[1] && len < 250; p += 2) {
      char h[3] = {p[0], p[1], 0};
      buf[len++] = strtoul(h, nullptr, 16);
    }
    if (len) send(fdrKnown ? fdrMac : BCAST, buf, len);
  }

  if (millis() - lastRx > RADIO_SILENCE_MS) radioRestart();

  // Display-Update blockiert ~25 ms (I2C); während eines Downloads aussetzen,
  // sonst läuft die Empfangswarteschlange über.
  static uint32_t lastDraw = 0;
  if (oledOk && millis() - lastDraw > 250 && millis() - disp.lastData > 300) {
    lastDraw = millis();
    drawOled();
  }
}

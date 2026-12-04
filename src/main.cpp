#include <Arduino.h>
#include "credentials/credentials.h"

#include <SPI.h>
#include <time.h>
#include <HTTPClient.h>
#include <esp_task_wdt.h>
#include <SPIFFS.h>
#include <NTPClient.h>
#include <WiFiUdp.h>

#define DEBUG
//#define OLED_TEST_MODE        // Décommenter pour le test OLED au démarrage
//#define INFLUXDB_USE_HTTPS    // Décommenter pour du HTTPS (certificat non vérifié, LAN uniquement)

// Filtrage : seuil RSSI minimum (paquets sous ce seuil = bruit, ignorés)
#define LORA_MIN_RSSI -100

// Whitelist de devices séparés par des virgules (vide = tous acceptés)
#define DEVICE_WHITELIST ""

// spécifique TTGO lora OLED pins
#define OLED_SDA   4
#define OLED_SCL  15
#define OLED_RST  16

// SPI LoRa Radio
#define LORA_SCK   5
#define LORA_MISO 19
#define LORA_MOSI 27
#define LORA_CS   18
#define LORA_RST  14
#define LORA_IRQ  26

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

//////////////////////////////
// Program state
//////////////////////////////
enum STATE {
  INIT,
  WAIT,
  RECEIVING,
  MANAGE,
  WIFI_CONNECT,
  SEND,
  ERROR
};

volatile STATE state = INIT;
volatile int receivedPacketSize = 0;

int lastRssi = 0;
float lastSnr = 0.0f;

unsigned long wifiConnectStart = 0;
#define WIFI_CONNECT_TIMEOUT 10000

// Timers non bloquants pour tâches périodiques en WAIT
unsigned long lastHeartbeat = 0;
#define HEARTBEAT_INTERVAL 60000     // heartbeat broker toutes les 60s
unsigned long lastWifiCheck = 0;
#define WIFI_CHECK_INTERVAL 30000    // reconnexion WiFi proactive toutes les 30s
unsigned long lastDisplayRefresh = 0;
#define DISPLAY_REFRESH_INTERVAL 10000

const char* stateToStr(STATE s) {
  switch (s) {
    case INIT:         return "INIT";
    case WAIT:         return "WAIT";
    case RECEIVING:    return "RECEIVING";
    case MANAGE:       return "MANAGE";
    case WIFI_CONNECT: return "WIFI_CONNECT";
    case SEND:         return "SEND";
    case ERROR:        return "ERROR";
    default:           return "UNKNOWN";
  }
}

static void setState(STATE next) {
#ifdef DEBUG
  if (next != state) {
    Serial.printf("[state] %s -> %s\n", stateToStr(state), stateToStr(next));
  }
#endif
  state = next;
}

//////////////////////////////////////
// LoRa
//////////////////////////////////////
#include <LoRa.h>

#define LORA_BAND                 870E6
#define LORA_TX_POWER             20
#define LORA_BANDWIDTH            125E3
#define LORA_SPREADING_FACTOR     7
#define LORA_CODINGRATE_DENOMINATOR 5
#define LORA_MAX_PACKET_SIZE      200

void LoRa_rxMode() {
  LoRa.disableInvertIQ();
  LoRa.receive();
}

void onTxDone() {}

void onReceive(int packetSize) {
  portENTER_CRITICAL_ISR(&mux);
  receivedPacketSize = packetSize;
  state = RECEIVING;
  portEXIT_CRITICAL_ISR(&mux);
}

void initLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_IRQ);

  if (!LoRa.begin(LORA_BAND)) {
    Serial.println("LoRa init failed. Check your connections.");
    while (true) { delay(1000); }
  }

  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setCodingRate4(LORA_CODINGRATE_DENOMINATOR);
  LoRa.setSignalBandwidth(LORA_BANDWIDTH);
  LoRa.setTxPower(LORA_TX_POWER);

  LoRa.onReceive(onReceive);
  LoRa.onTxDone(onTxDone);
  LoRa_rxMode();

  Serial.println("LoRa started OK in receive mode");
}

//////////////////////////////
// WiFi + NTP
//////////////////////////////
#include <WiFi.h>

WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 3600, 60000);  // UTC+1, refresh 60s

void onWifiEvent(arduino_event_t* event) {
#ifdef DEBUG
  Serial.printf("[WiFi-event] event: %d - ", event->event_id);
  switch (event->event_id) {
    case ARDUINO_EVENT_WIFI_READY:           Serial.printf("WiFi ready\n"); break;
    case ARDUINO_EVENT_WIFI_SCAN_DONE:       Serial.printf("WiFi scan done\n"); break;
    case ARDUINO_EVENT_WIFI_STA_START:       Serial.printf("WiFi station start\n"); break;
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:   Serial.printf("Connected to SSID\n"); break;
    case ARDUINO_EVENT_WIFI_STA_STOP:        Serial.printf("Station Stop\n"); break;
    case ARDUINO_EVENT_WIFI_STA_LOST_IP:     Serial.printf("Lost IP\n"); break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      Serial.printf("Got IP: %s\n", IPAddress(event->event_info.got_ip.ip_info.ip.addr).toString().c_str());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: Serial.printf("Disconnected from SSID\n"); break;
    default:                                 Serial.printf("Unknown event\n"); break;
  }
#endif
}

// Timestamp NTP en nanosecondes, 0 si pas synchronisé
uint64_t ntpTimestampNs() {
  if (!timeClient.isTimeSet()) return 0;
  return (uint64_t)timeClient.getEpochTime() * 1000000000ULL;
}

//////////////////////////////
// JSON
//////////////////////////////
#include <ArduinoJson.h>

/////////////////////////////////
// OLED Display
/////////////////////////////////
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool displayFound = false;

unsigned long lastDisplayUpdate = 0;
#define DISPLAY_TIMEOUT 30000  // écran allumé 30s après le dernier paquet

void displayInit() {
  delay(200);

  pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, HIGH);
  delay(50);
  digitalWrite(OLED_RST, LOW);
  delay(50);
  digitalWrite(OLED_RST, HIGH);
  delay(50);

  Wire.begin(OLED_SDA, OLED_SCL);

  uint8_t addresses[] = {0x3C, 0x3D, 0x78, 0x7A};

  for (uint8_t addr : addresses) {
    if (display.begin(SSD1306_SWITCHCAPVCC, addr)) {
      displayFound = true;
      display.ssd1306_command(SSD1306_SETCONTRAST);
      display.ssd1306_command(0xFF);
      break;
    }
  }
  if (!displayFound) {
    for (uint8_t addr : addresses) {
      if (display.begin(SSD1306_EXTERNALVCC, addr)) {
        displayFound = true;
        break;
      }
    }
  }

  if (displayFound) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.cp437(true);
    display.println("ESP32 LoRa Broker");
    display.display();
    lastDisplayUpdate = millis();
  }
#ifdef DEBUG
  else {
    Serial.println("ERROR: No SSD1306 display found!");
  }
#endif
}

void displayStatus(const String& line1, const String& line2 = "", const String& line3 = "", const String& line4 = "") {
  if (!displayFound) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(line1);
  if (line2.length() > 0) { display.setCursor(0, 12); display.println(line2); }
  if (line3.length() > 0) { display.setCursor(0, 24); display.println(line3); }
  if (line4.length() > 0) { display.setCursor(0, 36); display.println(line4); }
  display.display();
  lastDisplayUpdate = millis();
}

// Écran d'accueil avec infos système (appelé périodiquement en WAIT)
void displayHome(int wifiRssi, int qCount) {
  if (!displayFound) return;
  String ip = WiFi.isConnected() ? WiFi.localIP().toString() : "no wifi";
  String t = timeClient.isTimeSet() ? timeClient.getFormattedTime() : "--:--:--";
  displayStatus("ESP32 LoRa Broker", "IP: " + ip,
                "WiFi: " + String(wifiRssi) + "dBm Q:" + String(qCount),
                t);
}

void displayClearAfterTimeout() {
  if (displayFound && (millis() - lastDisplayUpdate) > DISPLAY_TIMEOUT) {
    display.clearDisplay();
    display.display();
  }
}

/////////////////////////////////
// InfluxDB3
/////////////////////////////////

const char* influxdb_server = INFLUXDB_SERVER;
int influxdb_port = INFLUXDB_PORT;
const char* influxdb_token = INFLUXDB_TOKEN;
const char* influxdb_db = INFLUXDB_DB;

String message;
String device = "N/A";

JsonDocument g_doc;

bool managePacket(const String& msg, JsonDocument& outDoc);
String buildLineProtocol(JsonDocument& doc, int rssi, float snr, uint64_t tsNs);
String buildHeartbeat(uint64_t tsNs);
bool postInfluxDB(const String& line);

// Ring buffer persistant (SPIFFS) de lignes line protocol en attente
#define QUEUE_SIZE 10
#define QUEUE_MAX_RETRIES 3
#define QUEUE_RETRY_DELAY 5000
#define QUEUE_FILE "/queue.txt"

String queue[QUEUE_SIZE];
int queueRetries[QUEUE_SIZE];
int queueHead = 0;
int queueCount = 0;
unsigned long queueNextRetry = 0;

void queueSave() {
  File f = SPIFFS.open(QUEUE_FILE, "w");
  if (!f) return;
  for (int i = 0; i < queueCount; i++) {
    int idx = (queueHead + i) % QUEUE_SIZE;
    f.println(queue[idx]);
  }
  f.close();
}

void queueLoad() {
  if (!SPIFFS.exists(QUEUE_FILE)) return;
  File f = SPIFFS.open(QUEUE_FILE, "r");
  if (!f) return;
  queueCount = 0;
  queueHead = 0;
  while (f.available() && queueCount < QUEUE_SIZE) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      queue[queueCount] = line;
      queueRetries[queueCount] = 0;
      queueCount++;
    }
  }
  f.close();
#ifdef DEBUG
  Serial.printf("Queue rechargée: %d paquet(s)\n", queueCount);
#endif
}

bool queuePush(const String& line) {
  if (queueCount >= QUEUE_SIZE) {
#ifdef DEBUG
    Serial.println("Queue pleine, paquet perdu");
#endif
    return false;
  }
  int tail = (queueHead + queueCount) % QUEUE_SIZE;
  queue[tail] = line;
  queueRetries[tail] = 0;
  queueCount++;
  queueSave();
  return true;
}

void queuePop() {
  queueHead = (queueHead + 1) % QUEUE_SIZE;
  queueCount--;
  queueNextRetry = 0;
  queueSave();
}

bool queueProcess() {
  if (queueCount == 0) return true;
  if (WiFi.status() != WL_CONNECTED) return false;
  if (millis() < queueNextRetry) return false;

  if (postInfluxDB(queue[queueHead])) {
    queuePop();
    return queueCount == 0;
  }

  queueRetries[queueHead]++;
  if (queueRetries[queueHead] >= QUEUE_MAX_RETRIES) {
#ifdef DEBUG
    Serial.println("Paquet abandonné après 3 retries");
#endif
    queuePop();
  } else {
    queueNextRetry = millis() + QUEUE_RETRY_DELAY;
  }
  return false;
}

// Échappement line protocol
String escapeTag(const String& s) {
  String r = s;
  r.replace(" ", "\\ ");
  r.replace(",", "\\,");
  r.replace("=", "\\=");
  return r;
}

String escapeFieldString(const String& s) {
  String r = s;
  r.replace("\\", "\\\\");
  r.replace("\"", "\\\"");
  return r;
}

// Whitelist : true si le device est autorisé
bool isDeviceAllowed(const String& dev) {
  if (strlen(DEVICE_WHITELIST) == 0) return true;
  String wl = DEVICE_WHITELIST;
  int start = 0;
  while (start <= (int)wl.length()) {
    int comma = wl.indexOf(',', start);
    String item = (comma < 0) ? wl.substring(start) : wl.substring(start, comma);
    item.trim();
    if (item == dev) return true;
    if (comma < 0) break;
    start = comma + 1;
  }
  return false;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SETUP
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void setup() {
#ifdef DEBUG
  Serial.begin(115200);
#endif

  esp_task_wdt_init(30, true);
  esp_task_wdt_add(NULL);

  displayInit();

  // SPIFFS pour la persistance de la queue
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed");
  }
  queueLoad();

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(AP_NAME, AP_PASSRHRASE);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  // NTP
  timeClient.begin();

  initLoRa();

#ifdef DEBUG
  Serial.println("--------- SETUP ENDED ---------");
#endif
}

//////////////////////////////
// LOOP
//////////////////////////////

void loop() {
  esp_task_wdt_reset();

  switch (state) {

  case INIT:
    setState(WAIT);
    break;

  case ERROR:
    displayStatus("ERROR", device);
    setState(WAIT);
    break;

  case WAIT: {
    unsigned long now = millis();

    // Rafraîchit l'écran d'accueil périodiquement
    if (now - lastDisplayRefresh > DISPLAY_REFRESH_INTERVAL) {
      lastDisplayRefresh = now;
      displayHome(WiFi.RSSI(), queueCount);
    }
    displayClearAfterTimeout();

    // NTP update (non bloquant, seulement si WiFi OK pour éviter l'erreur DNS au boot)
    if (WiFi.status() == WL_CONNECTED) {
      timeClient.update();
    }

    // Reconnexion WiFi proactive
    if (WiFi.status() != WL_CONNECTED && now - lastWifiCheck > WIFI_CHECK_INTERVAL) {
      lastWifiCheck = now;
#ifdef DEBUG
      Serial.println("WiFi proactive: reconnexion...");
#endif
      WiFi.begin(AP_NAME, AP_PASSRHRASE);
    }

    // Heartbeat broker vers InfluxDB
    if (WiFi.status() == WL_CONNECTED && now - lastHeartbeat > HEARTBEAT_INTERVAL) {
      lastHeartbeat = now;
      String hb = buildHeartbeat(ntpTimestampNs());
      if (!hb.isEmpty() && !postInfluxDB(hb)) {
        queuePush(hb);
      }
    }

    // Réessaie les paquets en attente
    queueProcess();
    break;
  }

  case RECEIVING: {
    int packetSize = receivedPacketSize;
    receivedPacketSize = 0;

    if (packetSize <= 0 || packetSize > LORA_MAX_PACKET_SIZE) {
      setState(WAIT);
      break;
    }

    lastRssi = LoRa.packetRssi();
    lastSnr = LoRa.packetSnr();

    // Filtre RSSI : ignore les paquets trop faibles
    if (lastRssi < LORA_MIN_RSSI) {
#ifdef DEBUG
      Serial.printf("Paquet ignoré, RSSI %d < %d\n", lastRssi, LORA_MIN_RSSI);
#endif
      LoRa.flush();
      setState(WAIT);
      break;
    }

    message.reserve(packetSize);
    message = "";

    while (LoRa.available()) {
      message += (char)LoRa.read();
      if (message.length() > LORA_MAX_PACKET_SIZE) {
#ifdef DEBUG
        Serial.println("Message too long !");
#endif
        LoRa.flush();
        setState(ERROR);
        break;
      }
    }

    if (state == RECEIVING) {
      setState(MANAGE);
    }

#ifdef DEBUG
    Serial.print("Received packet, size: ");
    Serial.print(packetSize);
    Serial.print(", RSSI: ");
    Serial.print(lastRssi);
    Serial.print(", SNR: ");
    Serial.print(lastSnr);
    Serial.println(" dB");
    Serial.print("Message: ");
    Serial.println(message);
#endif

    displayStatus("Packet recu", "Dev: " + device, "Size: " + String(message.length()));
    break;
  }

  case MANAGE: {
    g_doc.clear();
    if (managePacket(message, g_doc)) {
      if (!isDeviceAllowed(device)) {
#ifdef DEBUG
        Serial.printf("Device '%s' non autorisé, ignoré\n", device.c_str());
#endif
        setState(WAIT);
      } else {
        setState(SEND);
      }
    } else {
      device = "MSG Err";
      setState(ERROR);
    }
    break;
  }

  case WIFI_CONNECT:
    if (WiFi.status() == WL_CONNECTED) {
      setState(SEND);
    } else if (millis() - wifiConnectStart > WIFI_CONNECT_TIMEOUT) {
#ifdef DEBUG
      Serial.println("WiFi connect timeout");
#endif
      String line = buildLineProtocol(g_doc, lastRssi, lastSnr, ntpTimestampNs());
      if (!line.isEmpty()) queuePush(line);
      setState(WAIT);
    }
    break;

  case SEND: {
    if (WiFi.status() != WL_CONNECTED) {
      if (!WiFi.isConnected()) {
        WiFi.begin(AP_NAME, AP_PASSRHRASE);
      }
      wifiConnectStart = millis();
      setState(WIFI_CONNECT);
      break;
    }

    String line = buildLineProtocol(g_doc, lastRssi, lastSnr, ntpTimestampNs());
    if (line.isEmpty()) {
      setState(ERROR);
    } else if (postInfluxDB(line)) {
      setState(WAIT);
    } else {
      queuePush(line);
      setState(WAIT);
    }
    break;
  }

  default:
#ifdef DEBUG
    Serial.println("State unknown !");
#endif
    setState(WAIT);
    break;
  }
}

//////////////////////////////
// Manage LoRa / JSON Packet
//////////////////////////////

bool managePacket(const String& msg, JsonDocument& outDoc) {
#ifdef DEBUG
  Serial.println("--> Manage Packet");
  Serial.printf("RSSI: %d SNR: %.2f\n", lastRssi, lastSnr);
#endif

  DeserializationError err = deserializeJson(outDoc, msg);
#ifdef DEBUG
  Serial.print("Deserialization: ");
  Serial.println(err.c_str());
#endif

  if (err) {
    device = "unknown";
    return false;
  }

  const char* dev = outDoc["device"];
  if (dev) {
    device = dev;
  }

#ifdef DEBUG
  Serial.print("device = ");
  Serial.print(device);
  Serial.printf(" with %d elements\n", outDoc.size());
#endif

  return true;
}

/////////////////////////////////
// InfluxDB3 line protocol
/////////////////////////////////

// Ajoute le timestamp NTP en ns à la fin de la ligne si tsNs > 0
static String withTimestamp(const String& line, uint64_t tsNs) {
  if (tsNs == 0) return line;
  return line + " " + String((unsigned long long)tsNs);
}

String buildLineProtocol(JsonDocument& doc, int rssi, float snr, uint64_t tsNs) {
  const char* dev = doc["device"];
  if (dev) device = dev;

  JsonObject obj = doc.as<JsonObject>();
  if (obj.isNull()) return "";

  String influxData = "home,device_id=" + escapeTag(device);
  bool firstField = true;

  for (JsonPair p : obj) {
    const char* key = p.key().c_str();
    if (strcmp(key, "device") == 0) continue;

    if (!firstField) influxData += ",";
    else influxData += " ";
    firstField = false;

    if (p.value().is<const char*>()) {
      const char* s = p.value().as<const char*>();
      char* endPtr = nullptr;
      float f = strtof(s, &endPtr);
      if (endPtr != s && *endPtr == '\0') {
        influxData += String(key) + "=" + String(f, 4);
      } else {
        influxData += String(key) + "=\"" + escapeFieldString(s) + "\"";
      }
    }
    else if (p.value().is<bool>()) {
      influxData += String(key) + "=" + (p.value().as<bool>() ? "true" : "false");
    }
    else if (p.value().is<int>() || p.value().is<float>()) {
      // Toujours en float : le schéma InfluxDB a été créé avec des float
      influxData += String(key) + "=" + String(p.value().as<float>(), 4);
    }
  }

  if (firstField) return "";

  influxData += ",rssi=" + String(rssi) + "i";
  influxData += ",snr=" + String(snr, 2);

  return withTimestamp(influxData, tsNs);
}

// Heartbeat du broker lui-même
String buildHeartbeat(uint64_t tsNs) {
  String line = "broker,device_id=ESP32_BROKER"
                " wifi_rssi=" + String(WiFi.RSSI()) + "i" +
                ",queue_depth=" + String(queueCount) + "i" +
                ",free_heap=" + String(ESP.getFreeHeap()) + "i" +
                ",uptime_s=" + String(millis() / 1000) + "i";
  return withTimestamp(line, tsNs);
}

/////////////////////////////////
// POST HTTP(S) vers InfluxDB3
/////////////////////////////////

bool postInfluxDB(const String& line) {
#ifdef DEBUG
  Serial.println("--> Send to InfluxDB3");
  Serial.print("InfluxDB3 data: ");
  Serial.println(line);
#endif

#ifdef INFLUXDB_USE_HTTPS
  #include <WiFiClientSecure.h>
  WiFiClientSecure client;
  client.setInsecure();  // LAN uniquement, certificat non vérifié
  String url = "https://" + String(influxdb_server) + ":" + String(influxdb_port) +
               "/api/v3/write_lp?db=" + String(influxdb_db);
  HTTPClient http;
  http.begin(client, url);
#else
  String url = "http://" + String(influxdb_server) + ":" + String(influxdb_port) +
               "/api/v3/write_lp?db=" + String(influxdb_db);
  HTTPClient http;
  http.begin(url);
#endif

  http.addHeader("Authorization", "Bearer " + String(influxdb_token));
  http.addHeader("Content-Type", "text/plain");
  http.setTimeout(10000);

  int httpResponseCode = http.POST(line);
  bool retval = (httpResponseCode == 204);

#ifdef DEBUG
  if (httpResponseCode > 0) {
    Serial.printf("InfluxDB3 HTTP Response: %d\n", httpResponseCode);
    if (httpResponseCode != 204) {
      Serial.print("InfluxDB3 error body: ");
      Serial.println(http.getString());
    }
  } else {
    Serial.printf("InfluxDB3 POST failed: %s\n", http.errorToString(httpResponseCode).c_str());
  }
  Serial.print("--> Send to InfluxDB3 End: ");
  Serial.println(retval ? "OK" : "FAILED");
#endif

  http.end();
  return retval;
}

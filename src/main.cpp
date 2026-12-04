#include <Arduino.h>
#include "credentials/credentials.h"

#include <SPI.h>
#include <time.h>
#include <HTTPClient.h>
#include <esp_task_wdt.h>

#define DEBUG
//#define OLED_TEST_MODE  // Décommenter pour le test OLED bloquant au démarrage

// spécifique TTGO lora OLED pins
// I2C OLED Display works with SSD1306 driver
#define OLED_SDA   4
#define OLED_SCL  15
#define OLED_RST  16

// SPI LoRa Radio
#define LORA_SCK   5      // GPIO5  - SX1276 SCK
#define LORA_MISO 19      // GPIO19 - SX1276 MISO
#define LORA_MOSI 27      // GPIO27 - SX1276 MOSI
#define LORA_CS   18      // GPIO18 - SX1276 CS
#define LORA_RST  14      // GPIO14 - SX1276 RST
#define LORA_IRQ  26      // GPIO26 - SX1276 IRQ (interrupt request)

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

//////////////////////////////
// Program state
//////////////////////////////
enum STATE {
  INIT,
  WAIT,
  WAKEUP,
  RECEIVING,
  MANAGE,
  WIFI_CONNECT,
  SEND,
  BROKER,
  DATA,
  SLEEP,
  ERROR
};

volatile STATE state = INIT;
volatile STATE prevState;
volatile int receivedPacketSize = 0;  // Store packet size from interrupt

unsigned long wifiConnectStart = 0;
#define WIFI_CONNECT_TIMEOUT 10000  // 10 secondes max

void stateToStr(char *text){
  switch(state) {
    case INIT:         strcpy(text, "INIT"); break;
    case WAIT:         strcpy(text, "WAIT"); break;
    case WAKEUP:       strcpy(text, "WAKEUP"); break;
    case RECEIVING:    strcpy(text, "RECEIVING"); break;
    case MANAGE:       strcpy(text, "MANAGE"); break;
    case WIFI_CONNECT: strcpy(text, "WIFI_CONNECT"); break;
    case SEND:         strcpy(text, "SEND"); break;
    case BROKER:       strcpy(text, "BROKER"); break;
    case DATA:         strcpy(text, "DATA"); break;
    case SLEEP:        strcpy(text, "SLEEP"); break;
    case ERROR:        strcpy(text, "ERROR"); break;
    default:           strcpy(text, "UNKNOWN"); break;
  }
}

//////////////////////////////////////
// LoRa
//////////////////////////////////////
#include <LoRa.h>

#define LORA_BAND                                   870E6    // Hz
#define LORA_TX_POWER                               20        // dBm
#define LORA_BANDWIDTH                              125E3
#define LORA_SPREADING_FACTOR                       7         // [SF7..SF12]
#define LORA_CODINGRATE_DENOMINATOR                 5         // 4/5
#define LORA_MAX_PACKET_SIZE                        200

const uint8_t LoRa_buffer_size = 128;

void LoRa_rxMode(){
  LoRa.disableInvertIQ();               // normal mode
  LoRa.receive();                       // set receive mode
}

void onTxDone() {
  // rien à faire, on reste en réception
}

// LoRa receive callback
void onReceive(int packetSize) {
  portENTER_CRITICAL_ISR(&mux);
  receivedPacketSize = packetSize;
  state = RECEIVING;
  portEXIT_CRITICAL_ISR(&mux);
}

void initLoRa(){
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
// WiFi
//////////////////////////////
#include <WiFi.h>
#include <WiFiClient.h>

WiFiClient wifiClient;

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
#define DISPLAY_TIMEOUT 10000  // 10 secondes

void displayInit() {
  delay(200);  // laisse le temps à l'alim de se stabiliser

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
      display.ssd1306_command(0xFF);  // luminosité max
      break;
    }
  }

  if (!displayFound) {
    // tentative avec alimentation externe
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

#ifdef OLED_TEST_MODE
    display.setTextSize(2);
    display.setCursor(0, 16);
    display.println("OLED TEST");
    display.println("Working!");
    display.display();
    delay(3000);
    display.clearDisplay();
    display.display();
#endif
  }
#ifdef DEBUG
  else {
    Serial.println("ERROR: No SSD1306 display found!");
  }
#endif
}

void displayStatus(const String& line1, const String& line2 = "", const String& line3 = "") {
  if (!displayFound) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(line1);
  if (line2.length() > 0) {
    display.setCursor(0, 12);
    display.println(line2);
  }
  if (line3.length() > 0) {
    display.setCursor(0, 24);
    display.println(line3);
  }
  display.display();
  lastDisplayUpdate = millis();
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

// Document JSON partagé entre MANAGE et SEND (évite le double parsing)
JsonDocument g_doc;

bool managePacket(const String& msg, JsonDocument& outDoc);
bool sendInfluxDB3(JsonDocument& doc);

//////////////////////////////
// Interrupts / Sleep
//////////////////////////////
#include <esp_sleep.h>
#define uS_TO_S_FACTOR 1000000ULL
#define BUTTON_PIN 12

struct Button {
  const uint8_t PIN;
  uint32_t numberKeyPresses;
  bool pressed;
};

Button button1 = {BUTTON_PIN, 0, false};

void IRAM_ATTR isr(void* arg) {
  Button* s = static_cast<Button*>(arg);
  s->numberKeyPresses += 1;
  s->pressed = true;
  state = SEND;
}

#define TIME_TO_SEND_BROKER_DATA 60

void IRAM_ATTR onBrokerTimer() {
  portENTER_CRITICAL_ISR(&mux);
  prevState = state;
  state = BROKER;
  portEXIT_CRITICAL_ISR(&mux);
}

#define TIME_TO_COLLECT_DATA 9 * 5

void IRAM_ATTR onDataTimer() {
  portENTER_CRITICAL_ISR(&mux);
  prevState = state;
  state = DATA;
  portEXIT_CRITICAL_ISR(&mux);
}

void print_wakeup_reason(){
#ifdef DEBUG
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  switch(wakeup_reason) {
    case ESP_SLEEP_WAKEUP_EXT0:      Serial.println("Wakeup: external signal RTC_IO"); break;
    case ESP_SLEEP_WAKEUP_EXT1:      Serial.println("Wakeup: external signal RTC_CNTL"); break;
    case ESP_SLEEP_WAKEUP_TIMER:     Serial.println("Wakeup: timer"); break;
    case ESP_SLEEP_WAKEUP_TOUCHPAD:  Serial.println("Wakeup: touchpad"); break;
    case ESP_SLEEP_WAKEUP_ULP:       Serial.println("Wakeup: ULP program"); break;
    case ESP_SLEEP_WAKEUP_UNDEFINED: Serial.println("Wakeup: undefined"); break;
    default:                         Serial.println("Wakeup: not from deep sleep"); break;
  }
#endif
}

// Échappe une valeur pour le line protocol InfluxDB (tags et measurement)
String escapeTag(const String& s) {
  String r = s;
  r.replace(" ", "\\ ");
  r.replace(",", "\\,");
  r.replace("=", "\\=");
  return r;
}

// Échappe une string field pour le line protocol InfluxDB
String escapeFieldString(const String& s) {
  String r = s;
  r.replace("\\", "\\\\");
  r.replace("\"", "\\\"");
  return r;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SETUP
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void setup() {
#ifdef DEBUG
  Serial.begin(115200);
#endif

  // Watchdog 30 secondes
  esp_task_wdt_init(30, true);
  esp_task_wdt_add(NULL);

  displayInit();

  print_wakeup_reason();

  // WiFi init
  WiFi.mode(WIFI_STA);
  WiFi.begin(AP_NAME, AP_PASSRHRASE);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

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
    state = WAIT;
    break;

  case ERROR:
    displayStatus("ERROR", device);
    delay(5000);
    state = WAIT;
    break;

  case WAIT:
    displayClearAfterTimeout();
    break;

  case RECEIVING: {
    int packetSize = receivedPacketSize;
    receivedPacketSize = 0;

    if (packetSize <= 0 || packetSize > LORA_MAX_PACKET_SIZE) {
      state = WAIT;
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
        state = ERROR;
        break;
      }
    }

    if (state == RECEIVING) {
      state = MANAGE;
    }

#ifdef DEBUG
    Serial.print("Received packet, size: ");
    Serial.print(packetSize);
    Serial.print(", RSSI: ");
    Serial.print(LoRa.packetRssi());
    Serial.print(", SNR: ");
    Serial.print(LoRa.packetSnr());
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
      state = SEND;
    } else {
      device = "MSG Err";
      state = ERROR;
    }
    break;
  }

  case WIFI_CONNECT:
    if (WiFi.status() == WL_CONNECTED) {
      state = SEND;
    } else if (millis() - wifiConnectStart > WIFI_CONNECT_TIMEOUT) {
#ifdef DEBUG
      Serial.println("WiFi connect timeout");
#endif
      state = ERROR;
    }
    break;

  case SEND: {
    if (WiFi.status() != WL_CONNECTED) {
      if (!WiFi.isConnected()) {
        WiFi.begin(AP_NAME, AP_PASSRHRASE);
      }
      wifiConnectStart = millis();
      state = WIFI_CONNECT;
      break;
    }

    if (!sendInfluxDB3(g_doc)) {
      state = ERROR;
    } else {
      state = WAIT;
    }
    break;
  }

  case BROKER:
    state = WAIT;
    break;

  case DATA:
    state = prevState;
    break;

  case SLEEP:
    Serial.flush();
    LoRa.end();
    // Réveil par bouton (GPIO12) ou par timer
    esp_sleep_enable_ext0_wakeup(GPIO_NUM_12, 1);
    esp_sleep_enable_timer_wakeup(TIME_TO_SEND_BROKER_DATA * uS_TO_S_FACTOR);
    esp_deep_sleep_start();
    // jamais atteint
    break;

  default:
#ifdef DEBUG
    Serial.println("State unknown !");
#endif
    state = WAIT;
    break;
  }
}

//////////////////////////////
// Manage LoRa / JSON Packet
//////////////////////////////

bool managePacket(const String& msg, JsonDocument& outDoc) {
#ifdef DEBUG
  Serial.println("--> Manage Packet");
  Serial.printf("RSSI: %d SNR: %.2f\n", LoRa.packetRssi(), LoRa.packetSnr());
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
// Send data to InfluxDB3
/////////////////////////////////

bool sendInfluxDB3(JsonDocument& doc) {
#ifdef DEBUG
  Serial.println("--> Send to InfluxDB3");
#endif

  const char* dev = doc["device"];
  if (dev) device = dev;

  // Construction du line protocol InfluxDB
  String influxData = "home,device_id=" + escapeTag(device);
  bool firstField = true;

  JsonObject obj = doc.as<JsonObject>();
  for (JsonPair p : obj) {
    const char* key = p.key().c_str();
    if (strcmp(key, "device") == 0) continue;

    if (!firstField) influxData += ",";
    else influxData += " ";
    firstField = false;

    if (p.value().is<const char*>()) {
      // Si la string est numérique, l'envoyer en float (le schéma InfluxDB attend float)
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
      // Toujours envoyer en float : le schéma InfluxDB a été créé avec des float
      // (un champ ne peut pas changer de type, sinon erreur 400 "invalid column type")
      influxData += String(key) + "=" + String(p.value().as<float>(), 4);
    }
    // les autres types (null, array, object) sont ignorés
  }

  // Métriques LoRa
  influxData += ",rssi=" + String(LoRa.packetRssi()) + "i";
  influxData += ",snr=" + String(LoRa.packetSnr(), 2);

  String url = "http://" + String(influxdb_server) + ":" + String(influxdb_port) +
               "/api/v3/write_lp?db=" + String(influxdb_db);

#ifdef DEBUG
  Serial.print("InfluxDB3 data: ");
  Serial.println(influxData);
  Serial.print("InfluxDB3 URL: ");
  Serial.println(url);
#endif

  HTTPClient http;
  http.begin(url);
  http.addHeader("Authorization", "Bearer " + String(influxdb_token));
  http.addHeader("Content-Type", "text/plain");
  http.setTimeout(10000);

  int httpResponseCode = http.POST(influxData);
  bool retval = true;

  if (httpResponseCode > 0) {
#ifdef DEBUG
    Serial.printf("InfluxDB3 HTTP Response: %d\n", httpResponseCode);
    if (httpResponseCode != 204) {
      String respBody = http.getString();
      Serial.print("InfluxDB3 error body: ");
      Serial.println(respBody);
    }
#endif
    if (httpResponseCode != 204) retval = false;
  } else {
#ifdef DEBUG
    Serial.printf("InfluxDB3 POST failed: %s\n", http.errorToString(httpResponseCode).c_str());
#endif
    retval = false;
  }

  http.end();

#ifdef DEBUG
  Serial.print("--> Send to InfluxDB3 End: ");
  Serial.println(retval ? "OK" : "FAILED");
#endif
  return retval;
}

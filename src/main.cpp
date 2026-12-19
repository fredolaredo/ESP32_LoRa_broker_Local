#include <Arduino.h>
#include "credentials/credentials.h"
#include "config.h"
#include "state.h"
#include "lora_handler.h"
#include "wifi_manager.h"
#include "display.h"
#include "influx_client.h"
#include "queue.h"
#include "config_manager.h"

#include <SPI.h>
#include <time.h>
#include <esp_task_wdt.h>
#include <SPIFFS.h>
#include <LoRa.h>
#include <WiFi.h>

// Timers non bloquants pour tâches périodiques en WAIT
static unsigned long lastHeartbeat = 0;
static unsigned long lastDisplayRefresh = 0;
static unsigned long wifiConnectStart = 0;

bool managePacket(const String& msg, JsonDocument& outDoc);

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SETUP
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void setup() {
#ifdef DEBUG
  Serial.begin(115200);
#endif

  // Diagnostic watchdog : détecte un reset précédent et log le dernier état
  checkWatchdogReset();

  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  esp_task_wdt_add(NULL);

  displayInit();

  // SPIFFS pour la persistance de la queue
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS mount failed");
  }
  configManagerLoad();
  queueLoad();

  wifiManagerInit();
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
      displayHome(WiFi.RSSI(), getQueueCount());
    }
    displayClearAfterTimeout();

    // NTP update (non bloquant, seulement si WiFi OK pour éviter l'erreur DNS au boot)
    if (WiFi.status() == WL_CONNECTED) {
      timeClient.update();
    }

    // Reconnexion WiFi proactive
    wifiProactiveReconnect();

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

    // Filtre RSSI : ignore les paquets trop faibles (seuil runtime — étape 8)
    if (lastRssi < runtimeLoraMinRssi) {
      statPacketsRssiDrop++;
#ifdef DEBUG
      Serial.printf("Paquet ignoré, RSSI %d < %d\n", lastRssi, runtimeLoraMinRssi);
#endif
      LoRa.flush();
      setState(WAIT);
      break;
    }

    statPacketsReceived++;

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
        statPacketsWhitelist++;
#ifdef DEBUG
        Serial.printf("Device '%s' non autorisé, ignoré\n", device.c_str());
#endif
        setState(WAIT);
      } else {
        setState(SEND);
      }
    } else {
      statPacketsJsonError++;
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
      statPacketsSent++;
      sendLoRaAck();
      setState(WAIT);
    } else {
      statPacketsQueued++;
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

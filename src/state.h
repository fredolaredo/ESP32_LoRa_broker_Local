#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// ============================================================
// État global partagé entre modules
// ============================================================

enum STATE {
  INIT,
  WAIT,
  RECEIVING,
  MANAGE,
  WIFI_CONNECT,
  SEND,
  ERROR
};

extern volatile STATE state;
extern volatile int receivedPacketSize;

extern int lastRssi;
extern float lastSnr;

extern String message;
extern String device;
extern JsonDocument g_doc;

extern int queueCount;

// Stats LoRa (étape 9)
extern uint32_t statPacketsReceived;    // Paquets LoRa reçus (passent filtre RSSI)
extern uint32_t statPacketsRssiDrop;    // Ignorés : RSSI trop faible
extern uint32_t statPacketsJsonError;   // Ignorés : JSON invalide
extern uint32_t statPacketsWhitelist;   // Ignorés : device non whitelisté
extern uint32_t statPacketsSent;        // Envoyés à InfluxDB avec succès
extern uint32_t statPacketsQueued;      // Mis en queue (échec envoi)

const char* stateToStr(STATE s);
void setState(STATE next);

// Watchdog diagnostic (étape 11)
void saveLastStateForWatchdog();
void checkWatchdogReset();

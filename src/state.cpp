#include "state.h"
#include "config.h"
#include <esp_system.h>
#include <esp_sleep.h>

// ============================================================
// Définitions des variables globales partagées
// ============================================================

volatile STATE state = INIT;
volatile int receivedPacketSize = 0;

int lastRssi = 0;
float lastSnr = 0.0f;

String message;
String device = "N/A";
JsonDocument g_doc;

int queueCount = 0;

// Stats LoRa (étape 9)
uint32_t statPacketsReceived  = 0;
uint32_t statPacketsRssiDrop  = 0;
uint32_t statPacketsJsonError = 0;
uint32_t statPacketsWhitelist = 0;
uint32_t statPacketsSent      = 0;
uint32_t statPacketsQueued    = 0;

// Watchdog diagnostic (étape 11) — RTC memory conservée après watchdog reset
// (RTC_SLOW_ATTR place la variable en RTC slow memory, préservée par les resets)
static RTC_SLOW_ATTR uint32_t rtcLastState = 0;
static RTC_SLOW_ATTR uint32_t rtcMagic = 0;
static const uint32_t RTC_MAGIC_VALUE = 0xDEADBEEF;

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

void setState(STATE next) {
#ifdef DEBUG
  if (next != state) {
    Serial.printf("[state] %s -> %s\n", stateToStr(state), stateToStr(next));
  }
#endif
  state = next;
  saveLastStateForWatchdog();
}

// Sauvegarde le dernier état en RTC memory (survit au watchdog reset)
void saveLastStateForWatchdog() {
  rtcLastState = (uint32_t)state;
  rtcMagic = RTC_MAGIC_VALUE;
}

// Appelé au boot : détecte un reset watchdog et log le dernier état connu
void checkWatchdogReset() {
  esp_reset_reason_t reason = esp_reset_reason();

  if (reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT || reason == ESP_RST_INT_WDT) {
    Serial.printf("[watchdog] Reset watchdog detecte (reason=%d)\n", reason);
    if (rtcMagic == RTC_MAGIC_VALUE) {
      Serial.printf("[watchdog] Dernier etat avant reset: %s (%lu)\n",
                    stateToStr((STATE)rtcLastState), rtcLastState);
    } else {
      Serial.println("[watchdog] Pas d'etat sauvegarde (premier boot ou power-on)");
    }
  }
  // Invalide le magic pour ne pas réimprimer au prochain boot normal
  rtcMagic = 0;
}

#include "wifi_manager.h"
#include "config.h"
#include "credentials/credentials.h"

WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 3600, 60000);  // UTC+1, refresh 60s

static unsigned long lastWifiCheck = 0;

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

void wifiManagerInit() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(AP_NAME, AP_PASSRHRASE);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.onEvent(onWifiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  timeClient.begin();
}

// Timestamp NTP en nanosecondes, 0 si pas synchronisé
uint64_t ntpTimestampNs() {
  if (!timeClient.isTimeSet()) return 0;
  return (uint64_t)timeClient.getEpochTime() * 1000000000ULL;
}

// Reconnexion WiFi proactive (appelé périodiquement depuis WAIT)
void wifiProactiveReconnect() {
  unsigned long now = millis();
  if (WiFi.status() != WL_CONNECTED && now - lastWifiCheck > WIFI_CHECK_INTERVAL) {
    lastWifiCheck = now;
#ifdef DEBUG
    Serial.println("WiFi proactive: reconnexion...");
#endif
    WiFi.begin(AP_NAME, AP_PASSRHRASE);
  }
}

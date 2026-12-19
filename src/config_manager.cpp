#include "config_manager.h"
#include "config.h"
#include <SPIFFS.h>
#include <ArduinoJson.h>

// Valeurs par défaut depuis config.h, surchargeables via /config.json
int runtimeLoraMinRssi = LORA_MIN_RSSI;
String runtimeDeviceWhitelist = DEVICE_WHITELIST;

#define CONFIG_FILE "/config.json"

// Charge la configuration runtime depuis SPIFFS.
// Format attendu dans /config.json :
// {
//   "lora_min_rssi": -90,
//   "device_whitelist": "sensor1,sensor2"
// }
// Toute clé absente conserve sa valeur par défaut (config.h).
void configManagerLoad() {
  if (!SPIFFS.exists(CONFIG_FILE)) {
#ifdef DEBUG
    Serial.println("Pas de /config.json, utilisation des défauts de config.h");
#endif
    return;
  }

  File f = SPIFFS.open(CONFIG_FILE, "r");
  if (!f) return;

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, f);
  f.close();

  if (err) {
    Serial.printf("config.json invalide: %s\n", err.c_str());
    return;
  }

  if (doc["lora_min_rssi"].is<int>()) {
    runtimeLoraMinRssi = doc["lora_min_rssi"].as<int>();
  }
  if (doc["device_whitelist"].is<const char*>()) {
    runtimeDeviceWhitelist = doc["device_whitelist"].as<const char*>();
  }

#ifdef DEBUG
  Serial.printf("Config runtime: lora_min_rssi=%d whitelist='%s'\n",
                runtimeLoraMinRssi, runtimeDeviceWhitelist.c_str());
#endif
}

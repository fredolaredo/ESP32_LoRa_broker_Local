#include "influx_client.h"
#include "state.h"
#include "config.h"
#include "config_manager.h"
#include "credentials/credentials.h"
#include <WiFi.h>
#include <HTTPClient.h>

static const char* influxdb_server = INFLUXDB_SERVER;
static int influxdb_port = INFLUXDB_PORT;
static const char* influxdb_token = INFLUXDB_TOKEN;
static const char* influxdb_db = INFLUXDB_DB;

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

// Whitelist : true si le device est autorisé (utilise la config runtime — étape 8)
bool isDeviceAllowed(const String& dev) {
  if (runtimeDeviceWhitelist.length() == 0) return true;
  String wl = runtimeDeviceWhitelist;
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

// Heartbeat du broker lui-même (avec stats LoRa — étape 9)
String buildHeartbeat(uint64_t tsNs) {
  String line = "broker,device_id=ESP32_BROKER"
                " wifi_rssi=" + String(WiFi.RSSI()) + "i" +
                ",queue_depth=" + String(queueCount) + "i" +
                ",free_heap=" + String(ESP.getFreeHeap()) + "i" +
                ",uptime_s=" + String(millis() / 1000) + "i" +
                ",lora_rx=" + String(statPacketsReceived) + "i" +
                ",lora_rssi_drop=" + String(statPacketsRssiDrop) + "i" +
                ",lora_json_err=" + String(statPacketsJsonError) + "i" +
                ",lora_whitelist_drop=" + String(statPacketsWhitelist) + "i" +
                ",influx_sent=" + String(statPacketsSent) + "i" +
                ",influx_queued=" + String(statPacketsQueued) + "i";
  return withTimestamp(line, tsNs);
}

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

  if (!retval) {
    String body = http.getString();

    // Parser le message d'erreur JSON d'InfluxDB3 pour un log actionable
    String errorMsg = body;
    JsonDocument errDoc;
    if (deserializeJson(errDoc, body) == DeserializationError::Ok) {
      const char* err = errDoc["error"];
      if (err) errorMsg = err;
      const char* msg = errDoc["message"];
      if (msg) errorMsg = msg;
    }

#ifdef DEBUG
    if (httpResponseCode > 0) {
      Serial.printf("InfluxDB3 HTTP %d: %s\n", httpResponseCode, errorMsg.c_str());
      // Hint pour les erreurs fréquentes
      if (httpResponseCode == 400) {
        if (errorMsg.indexOf("type conflict") >= 0 || errorMsg.indexOf("field type") >= 0) {
          Serial.println("  -> Hint: type de champ incompatible. Verifier que les numeriques sont en float.");
        } else if (errorMsg.indexOf("unable to parse") >= 0) {
          Serial.println("  -> Hint: line protocol mal forme. Verifier l'échappement des tags/champs.");
        } else if (errorMsg.indexOf("database not found") >= 0) {
          Serial.printf("  -> Hint: base '%s' inexistante. Creer la base dans InfluxDB3.\n", influxdb_db);
        }
      } else if (httpResponseCode == 401) {
        Serial.println("  -> Hint: token invalide. Verifier INFLUXDB_TOKEN dans credentials.h.");
      }
    } else {
      Serial.printf("InfluxDB3 POST failed: %s\n", http.errorToString(httpResponseCode).c_str());
    }
#endif
  }

#ifdef DEBUG
  Serial.print("--> Send to InfluxDB3 End: ");
  Serial.println(retval ? "OK" : "FAILED");
#endif

  http.end();
  return retval;
}

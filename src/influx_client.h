#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

String escapeTag(const String& s);
String escapeFieldString(const String& s);
bool isDeviceAllowed(const String& dev);
String buildLineProtocol(JsonDocument& doc, int rssi, float snr, uint64_t tsNs);
String buildHeartbeat(uint64_t tsNs);
bool postInfluxDB(const String& line);

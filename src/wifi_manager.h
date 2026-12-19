#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <NTPClient.h>
#include <WiFiUdp.h>

extern NTPClient timeClient;

void wifiManagerInit();
void onWifiEvent(arduino_event_t* event);
uint64_t ntpTimestampNs();
void wifiProactiveReconnect();

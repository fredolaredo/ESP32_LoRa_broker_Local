#pragma once

#include <Arduino.h>

// Configuration runtime surchargeable via /config.json sur SPIFFS
// (étape 8). Les valeurs par défaut viennent de config.h.

extern int runtimeLoraMinRssi;
extern String runtimeDeviceWhitelist;

void configManagerLoad();

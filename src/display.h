#pragma once

#include <Arduino.h>

void displayInit();
void displayStatus(const String& line1, const String& line2 = "", const String& line3 = "", const String& line4 = "");
void displayHome(int wifiRssi, int qCount);
void displayClearAfterTimeout();
bool isDisplayFound();

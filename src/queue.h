#pragma once

#include <Arduino.h>

void queueLoad();
bool queuePush(const String& line);
void queuePop();
bool queueProcess();
int getQueueCount();

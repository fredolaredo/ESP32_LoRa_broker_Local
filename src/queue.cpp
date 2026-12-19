#include "queue.h"
#include "state.h"
#include "config.h"
#include "influx_client.h"
#include <SPIFFS.h>
#include <WiFi.h>

// Ring buffer persistant (SPIFFS) de lignes line protocol en attente
static String queue[QUEUE_SIZE];
static int queueRetries[QUEUE_SIZE];
static int queueHead = 0;
static unsigned long queueNextRetry = 0;

int getQueueCount() { return queueCount; }

static void queueSave() {
  File f = SPIFFS.open(QUEUE_FILE, "w");
  if (!f) return;
  for (int i = 0; i < queueCount; i++) {
    int idx = (queueHead + i) % QUEUE_SIZE;
    f.println(queue[idx]);
  }
  f.close();
}

void queueLoad() {
  if (!SPIFFS.exists(QUEUE_FILE)) return;
  File f = SPIFFS.open(QUEUE_FILE, "r");
  if (!f) return;
  queueCount = 0;
  queueHead = 0;
  while (f.available() && queueCount < QUEUE_SIZE) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      queue[queueCount] = line;
      queueRetries[queueCount] = 0;
      queueCount++;
    }
  }
  f.close();
#ifdef DEBUG
  Serial.printf("Queue rechargée: %d paquet(s)\n", queueCount);
#endif
}

bool queuePush(const String& line) {
  if (queueCount >= QUEUE_SIZE) {
#ifdef DEBUG
    Serial.println("Queue pleine, paquet perdu");
#endif
    return false;
  }
  int tail = (queueHead + queueCount) % QUEUE_SIZE;
  queue[tail] = line;
  queueRetries[tail] = 0;
  queueCount++;
  queueSave();
  return true;
}

void queuePop() {
  queueHead = (queueHead + 1) % QUEUE_SIZE;
  queueCount--;
  queueNextRetry = 0;
  queueSave();
}

bool queueProcess() {
  if (queueCount == 0) return true;
  if (WiFi.status() != WL_CONNECTED) return false;
  if (millis() < queueNextRetry) return false;

  if (postInfluxDB(queue[queueHead])) {
    queuePop();
    return queueCount == 0;
  }

  queueRetries[queueHead]++;
  if (queueRetries[queueHead] >= QUEUE_MAX_RETRIES) {
#ifdef DEBUG
    Serial.println("Paquet abandonné après 3 retries");
#endif
    queuePop();
  } else {
    queueNextRetry = millis() + QUEUE_RETRY_DELAY;
  }
  return false;
}

#include "display.h"
#include "config.h"
#include "wifi_manager.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

static Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
static bool displayFound = false;
static unsigned long lastDisplayUpdate = 0;

bool isDisplayFound() { return displayFound; }

void displayInit() {
  delay(200);

  pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, HIGH);
  delay(50);
  digitalWrite(OLED_RST, LOW);
  delay(50);
  digitalWrite(OLED_RST, HIGH);
  delay(50);

  Wire.begin(OLED_SDA, OLED_SCL);

  uint8_t addresses[] = {0x3C, 0x3D, 0x78, 0x7A};

  for (uint8_t addr : addresses) {
    if (display.begin(SSD1306_SWITCHCAPVCC, addr)) {
      displayFound = true;
      display.ssd1306_command(SSD1306_SETCONTRAST);
      display.ssd1306_command(0xFF);
      break;
    }
  }
  if (!displayFound) {
    for (uint8_t addr : addresses) {
      if (display.begin(SSD1306_EXTERNALVCC, addr)) {
        displayFound = true;
        break;
      }
    }
  }

  if (displayFound) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.cp437(true);
    display.println("ESP32 LoRa Broker");
    display.display();
    lastDisplayUpdate = millis();
  }
#ifdef DEBUG
  else {
    Serial.println("ERROR: No SSD1306 display found!");
  }
#endif
}

void displayStatus(const String& line1, const String& line2, const String& line3, const String& line4) {
  if (!displayFound) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(line1);
  if (line2.length() > 0) { display.setCursor(0, 12); display.println(line2); }
  if (line3.length() > 0) { display.setCursor(0, 24); display.println(line3); }
  if (line4.length() > 0) { display.setCursor(0, 36); display.println(line4); }
  display.display();
  lastDisplayUpdate = millis();
}

// Écran d'accueil avec infos système (appelé périodiquement en WAIT)
void displayHome(int wifiRssi, int qCount) {
  if (!displayFound) return;
  String ip = WiFi.isConnected() ? WiFi.localIP().toString() : "no wifi";
  String t = timeClient.isTimeSet() ? timeClient.getFormattedTime() : "--:--:--";
  displayStatus("ESP32 LoRa Broker", "IP: " + ip,
                "WiFi: " + String(wifiRssi) + "dBm Q:" + String(qCount),
                t);
}

void displayClearAfterTimeout() {
  if (displayFound && (millis() - lastDisplayUpdate) > DISPLAY_TIMEOUT) {
    display.clearDisplay();
    display.display();
  }
}

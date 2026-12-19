#include "lora_handler.h"
#include "state.h"
#include "config.h"
#include <SPI.h>
#include <LoRa.h>

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void LoRa_rxMode() {
  LoRa.disableInvertIQ();
  LoRa.receive();
}

void onTxDone() {}

void onReceive(int packetSize) {
  portENTER_CRITICAL_ISR(&mux);
  receivedPacketSize = packetSize;
  state = RECEIVING;
  portEXIT_CRITICAL_ISR(&mux);
}

void initLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_IRQ);

  if (!LoRa.begin(LORA_BAND)) {
    Serial.println("LoRa init failed. Check your connections.");
    while (true) { delay(1000); }
  }

  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setCodingRate4(LORA_CODINGRATE_DENOMINATOR);
  LoRa.setSignalBandwidth(LORA_BANDWIDTH);
  LoRa.setTxPower(LORA_TX_POWER);

  LoRa.onReceive(onReceive);
  LoRa.onTxDone(onTxDone);
  LoRa_rxMode();

  Serial.println("LoRa started OK in receive mode");
}

// Envoie un accusé de réception au device (étape 10 — ACK optionnel)
// Format : "ACK:<device>" — le device peut filtrer sur ce pattern
void sendLoRaAck() {
#ifdef LORA_ENABLE_ACK
  if (device.length() == 0 || device == "N/A") return;

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print("ACK:");
  LoRa.print(device);
  LoRa.endPacket();
  LoRa_rxMode();
#ifdef DEBUG
  Serial.printf("ACK envoyé à '%s'\n", device.c_str());
#endif
#endif
}

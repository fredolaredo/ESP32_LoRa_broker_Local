#pragma once

// ============================================================
// Configuration matériel — TTGO LoRa32 V1
// ============================================================

// OLED SSD1306 (I2C)
#define OLED_SDA   4
#define OLED_SCL   15
#define OLED_RST   16
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64

// SPI LoRa Radio (SX127x)
#define LORA_SCK   5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_CS    18
#define LORA_RST   14
#define LORA_IRQ   26

// ============================================================
// Configuration LoRa
// ============================================================

#define LORA_BAND                 870E6   // Fréquence (868 MHz Europe)
#define LORA_TX_POWER             20      // Puissance TX en dBm (2-20)
#define LORA_BANDWIDTH            125E3   // Bande passante (7.8E3 à 500E3)
#define LORA_SPREADING_FACTOR     7       // SF6 à SF12 (7 = rapide, 12 = longue portée)
#define LORA_CODINGRATE_DENOMINATOR 5     // 4/5 à 4/8
#define LORA_MAX_PACKET_SIZE      200     // Taille max paquet en octets
#define LORA_MIN_RSSI             -100    // Seuil RSSI minimum (paquets dessous = ignorés)

// Whitelist de devices séparés par des virgules (vide = tous acceptés)
// Exemple : "sensor1,sensor2,gateway"
#define DEVICE_WHITELIST ""

// ACK LoRa : renvoyer "ACK:<device>" après envoi réussi à InfluxDB
//#define LORA_ENABLE_ACK

// ============================================================
// Timers et intervalles (en millisecondes)
// ============================================================

#define WIFI_CONNECT_TIMEOUT      10000   // Timeout connexion WiFi
#define HEARTBEAT_INTERVAL        60000   // Heartbeat broker vers InfluxDB
#define WIFI_CHECK_INTERVAL       30000   // Reconnexion WiFi proactive
#define DISPLAY_REFRESH_INTERVAL  10000   // Rafraîchissement écran d'accueil
#define DISPLAY_TIMEOUT           30000   // Extinction écran après dernier paquet

// ============================================================
// Queue persistante (SPIFFS)
// ============================================================

#define QUEUE_SIZE            10      // Nombre max de lignes en attente
#define QUEUE_MAX_RETRIES     3       // Tentatives avant abandon
#define QUEUE_RETRY_DELAY     5000    // Délai entre retries
#define QUEUE_FILE            "/queue.txt"

// ============================================================
// Watchdog
// ============================================================

#define WDT_TIMEOUT_SEC       30      // Timeout watchdog en secondes

// ============================================================
// Debug
// ============================================================

#define DEBUG                       // Décommenter pour activer les logs série
//#define OLED_TEST_MODE            // Décommenter pour test OLED au démarrage
//#define INFLUXDB_USE_HTTPS        // Décommenter pour HTTPS (certificat non vérifié, LAN uniquement)

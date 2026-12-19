# ESP32 LoRa Broker → InfluxDB3

Broker LoRa sur **TTGO LoRa32 V1** (ESP32 + SX127x + OLED SSD1306). Reçoit des paquets JSON via LoRa, les transforme en line protocol et les envoie à **InfluxDB3** via HTTP.

## Architecture

```
┌─────────────┐   LoRa 868MHz    ┌──────────────┐   HTTP    ┌─────────────┐
│   Devices   │ ────────────────▶│    ESP32     │ ────────▶│  InfluxDB3  │
│  (sensors)  │  JSON packets    │    Broker    │ line proto│  (timeseries)│
└─────────────┘                  └──────────────┘           └─────────────┘
                                        │
                                  ┌─────▼─────┐
                                  │   OLED    │
                                  │  SSD1306  │
                                  └───────────┘
```

## Démarrage rapide

### 1. Prérequis
- [PlatformIO](https://platformio.org/) (CLI ou IDE)
- Carte TTGO LoRa32 V1

### 2. Configuration

Copier le template de credentials :
```bash
cp include/credentials/credentials.h.example include/credentials/credentials.h
```

Éditer `include/credentials/credentials.h` et remplacer les valeurs exemples par les vôtres :

| Define | Valeur attendue |
|--------|-----------------|
| `AP_NAME` | SSID de votre WiFi |
| `AP_PASSRHRASE` | Mot de passe WiFi |
| `INFLUXDB_SERVER` | IP de votre serveur InfluxDB3 |
| `INFLUXDB_PORT` | Port API (défaut 8282) |
| `INFLUXDB_TOKEN` | Token `apiv3_...` généré dans InfluxDB3 |
| `INFLUXDB_DB` | Nom de la base (ex: `stats`) |

Configurer le matériel et le LoRa dans `include/config.h` (fréquence, SF, RSSI min, whitelist, timers...).

### 3. Build & Upload
```bash
pio run --target upload
pio device monitor
```

## Format des paquets LoRa

Les devices envoient du JSON via LoRa. Le champ `device` est obligatoire :

```json
{
  "device": "salon",
  "temperature": 21.5,
  "humidity": 45,
  "batch": true,
  "status": "ok"
}
```

### Réglages LoRa (défaut)
| Paramètre | Valeur |
|-----------|--------|
| Fréquence | 868 MHz |
| Spreading Factor | SF7 |
| Bande passante | 125 kHz |
| Coding rate | 4/5 |
| Puissance TX | 20 dBm |
| RSSI minimum | -100 dBm |

## Line protocol généré

```
home,device_id=salon temperature=21.5000,humidity=45.0000,batch=true,status="ok",rssi=-45i,snr=7.50 1712345678000000000
```

- Les strings numériques sont converties en float
- Les entiers sont envoyés en float (schéma InfluxDB existant)
- `rssi` est en entier (`i`), `snr` en float
- Timestamp NTP en nanosecondes si synchronisé

## Heartbeat broker

Toutes les 60s, le broker envoie ses propres métriques :

```
broker,device_id=ESP32_BROKER wifi_rssi=-62i,queue_depth=0i,free_heap=182345i,uptime_s=3600i <timestamp>
```

## File d'attente persistante

Si InfluxDB ou le WiFi est indisponible, les lignes sont stockées dans un ring buffer persisté sur SPIFFS (`/queue.txt`) :
- Capacité : 10 lignes
- Retry : 3 tentatives avec 5s de délai
- Survit aux redémarrages

## Structure du code

```
src/
├── main.cpp          # Setup, loop, machine à états, parsing JSON
├── state.h/cpp       # État global partagé (enum, variables extern)
├── config.h          # Toute la configuration (pins, LoRa, timers)
├── lora_handler.*    # Init LoRa, callbacks reception
├── wifi_manager.*    # WiFi, NTP, reconnexion proactive
├── display.*         # OLED SSD1306
├── influx_client.*   # Line protocol, POST HTTP, escape, whitelist
└── queue.*           # Ring buffer SPIFFS persistant

include/
├── config.h          # Configuration matériel et LoRa
└── credentials/
    ├── credentials.h         # Secrets (git-ignoré)
    └── credentials.h.example # Template
```

## Machine à états

```
INIT → WAIT ←→ RECEIVING → MANAGE → SEND → WAIT
         ↑                        ↓
         └──── WIFI_CONNECT ←─────┘
         ↑                        ↓
         └──────── ERROR ─────────┘
```

| État | Action |
|------|--------|
| `WAIT` | Heartbeat, NTP, reconnexion WiFi, queue, OLED |
| `RECEIVING` | Lecture paquet LoRa, filtre RSSI |
| `MANAGE` | Parsing JSON, whitelist |
| `SEND` | POST vers InfluxDB3 |
| `WIFI_CONNECT` | Attente WiFi (timeout 10s) |
| `ERROR` | Affichage erreur, retour WAIT |

## Sécurité

- `credentials.h` est dans `.gitignore` — ne jamais committer
- Scanner de secrets pre-commit : `scripts/check-secrets.sh`
- HTTPS optionnel pour InfluxDB (`INFLUXDB_USE_HTTPS` dans `config.h`) — certificat non vérifié, LAN uniquement

## Dépannage

| Problème | Solution |
|----------|----------|
| LoRa init failed | Vérifier les pins SPI dans `config.h` |
| No SSD1306 found | Vérifier câblage I2C (SDA=4, SCL=15, RST=16) |
| InfluxDB 400 | Vérifier que les champs numériques sont en float |
| WiFi ne se connecte pas | Vérifier AP_NAME/AP_PASSRHRASE dans credentials.h |
| Queue pleine | InfluxDB inaccessible trop longtemps — vérifier la connectivité |

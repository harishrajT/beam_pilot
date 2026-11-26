// ===== BEAM PILOT - FIXED REFERENCE TRANSMITTER (building-to-building setup) =====
// Goes on the OTHER building, pointing roughly towards the aligning unit.
// The aligning unit (beampilot_rx) turns its Yagi to find this beacon.
// CHANNEL and INTERVAL_MS must match the receiver (CHANNEL = 1, TX_INTERVAL_MS = 50).
// ESP32-WROOM-32U (connect its external antenna before powering!)
// Broadcasts a small ESP-NOW packet with a sequence number every 50 ms (20 per second).
// The receiver uses the sequence numbers to work out packet loss.
// Needs ESP32 board package 3.x (Tools > Board > Boards Manager > "esp32 by Espressif").

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const uint8_t  CHANNEL     = 1;    // must match the receiver
const uint32_t INTERVAL_MS = 50;   // 20 packets per second

typedef struct {
  uint32_t seq;
} Packet;

uint8_t broadcastAddr[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
Packet pkt = {0};

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);                       // needed to force the channel
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) delay(1000);
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddr, 6);
  peer.channel = CHANNEL;
  peer.encrypt = false;
  peer.ifidx   = WIFI_IF_STA;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add broadcast peer");
    while (true) delay(1000);
  }

  Serial.printf("Transmitter running on channel %d, %lu ms interval\n",
                CHANNEL, INTERVAL_MS);
}

void loop() {
  static uint32_t lastSend = 0;
  if (millis() - lastSend >= INTERVAL_MS) {
    lastSend = millis();
    pkt.seq++;
    esp_now_send(broadcastAddr, (uint8_t *)&pkt, sizeof(pkt));
    if (pkt.seq % 100 == 0) Serial.printf("Sent %lu packets\n", pkt.seq);
  }
}

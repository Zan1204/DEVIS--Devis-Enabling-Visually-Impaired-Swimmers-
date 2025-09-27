#include <WiFi.h>
#include <esp_now.h>

// Change for each anchor
const char* anchorID = "C";  // A,B,D,C

// Receiver's MAC address
uint8_t receiverMac[] = {0x24, 0xec, 0x4a, 0xca, 0x8a, 0x50};

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = 1;
  peerInfo.encrypt = false;

  if (!esp_now_is_peer_exist(receiverMac)) {
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println("Failed to add peer");
      return;
    }
  }
  Serial.printf("📡 Anchor %s broadcasting to receiver...\n", anchorID);
}

void loop() {
  esp_err_t result = esp_now_send(receiverMac, (const uint8_t*)anchorID, strlen(anchorID));
  if (result == ESP_OK) {
    Serial.printf("Sent anchor ID '%s'\n", anchorID);
  } else {
    Serial.printf("Failed to send packet (%d)\n", result);
  }

  delay(1000);
}
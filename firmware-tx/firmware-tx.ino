#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WebSocketsServer.h>
#include <espnow.h>

#include "../shared/protocol.h"

namespace {

constexpr char AP_SSID[] = "YKM-DRONE";
constexpr char AP_PASSWORD[] = "12345678";
constexpr uint8_t WIFI_CHANNEL = 1;
constexpr uint32_t PHONE_TIMEOUT_MS = 500;
constexpr uint32_t TX_PERIOD_MS = 20;

uint8_t TARGET_FC_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
WebSocketsServer webSocket(81);

uint16_t rcChannels[8] = {
    1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};
uint32_t lastPhoneFrameMs = 0;
uint32_t nextTxMs = 0;
bool receivedPhoneFrame = false;
uint32_t lastEspNowErrorLogMs = 0;

bool validPhoneFrame(const uint8_t *payload, size_t length) {
  if (length != 16) return false;
  for (uint8_t i = 0; i < 8; ++i) {
    const uint16_t value = decodeLittleEndianU16(payload + i * 2);
    if (value < 1000 || value > 2000) return false;
  }
  return true;
}

void handleWebSocketEvent(uint8_t client, WStype_t type, uint8_t *payload,
                          size_t length) {
  if (type == WStype_BIN && validPhoneFrame(payload, length)) {
    for (uint8_t i = 0; i < 8; ++i) {
      rcChannels[i] = decodeLittleEndianU16(payload + i * 2);
    }
    lastPhoneFrameMs = millis();
    receivedPhoneFrame = true;
  } else if (type == WStype_TEXT && length > 1 && payload[0] == 'P') {
    if (length > 21) return;
    for (size_t i = 1; i < length; ++i) {
      if (payload[i] < '0' || payload[i] > '9') return;
    }
    char timestamp[21] = {};
    memcpy(timestamp, payload + 1, length - 1);
    char response[32];
    snprintf(response, sizeof(response), "{\"t\":%s}", timestamp);
    webSocket.sendTXT(client, response);
  }
}

void applyPhoneFailsafe() {
  if (!receivedPhoneFrame || millis() - lastPhoneFrameMs > PHONE_TIMEOUT_MS) {
    rcChannels[2] = 1000;
    rcChannels[4] = 1000;
  }
}

void sendRcPacket() {
  applyPhoneFailsafe();

  MessageRc packet = {};
  packet.type = RC_DATA;
  packet.ch1 = rcChannels[0];
  packet.ch2 = rcChannels[1];
  packet.ch3 = rcChannels[2];
  packet.ch4 = rcChannels[3];
  packet.ch5 = encodeAux(rcChannels[4]);
  packet.ch6 = encodeAux(rcChannels[5]);
  packet.ch7 = encodeAux(rcChannels[6]);
  packet.ch8 = encodeAux(rcChannels[7]);
  packet.csum = calcChecksum(packet);

  const int result = esp_now_send(TARGET_FC_MAC,
                                  reinterpret_cast<uint8_t *>(&packet),
                                  sizeof(packet));
  if (result != 0 && millis() - lastEspNowErrorLogMs >= 1000) {
    lastEspNowErrorLogMs = millis();
    Serial.printf("ESP-NOW send failed: %d\n", result);
  }
}

bool initializeEspNow() {
  if (esp_now_init() != 0) return false;
  if (esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER) != 0) return false;
  return esp_now_add_peer(TARGET_FC_MAC, ESP_NOW_ROLE_SLAVE, WIFI_CHANNEL,
                          nullptr, 0) == 0;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP);

  const IPAddress apIp(192, 168, 4, 1);
  const IPAddress gateway(192, 168, 4, 1);
  const IPAddress subnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(apIp, gateway, subnet) ||
      !WiFi.softAP(AP_SSID, AP_PASSWORD, WIFI_CHANNEL, false)) {
    Serial.println("SoftAP initialization failed.");
    while (true) delay(1000);
  }
  Serial.print("Bridge AP ready at ");
  Serial.println(WiFi.softAPIP());

  if (!initializeEspNow()) {
    Serial.println("ESP-NOW initialization or peer registration failed.");
    while (true) delay(1000);
  }

  webSocket.begin();
  webSocket.onEvent(handleWebSocketEvent);
  nextTxMs = millis();
  Serial.println("WebSocket RC bridge listening on port 81.");
}

void loop() {
  webSocket.loop();

  const uint32_t now = millis();
  if (static_cast<int32_t>(now - nextTxMs) >= 0) {
    nextTxMs += TX_PERIOD_MS;
    sendRcPacket();
    if (static_cast<int32_t>(now - nextTxMs) >= 0) {
      nextTxMs = now + TX_PERIOD_MS;
    }
  }
}

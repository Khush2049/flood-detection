
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const uint8_t BROADCAST_ADDRESS[6] = {
  255, 255, 255, 255, 255, 255
};

const uint8_t ESPNOW_CHANNEL = 1;

struct SensorPacket {
  uint8_t nodeId;
  float distanceCm;
  uint16_t rainRaw;
  uint8_t rainDetected;
  uint32_t sequence;
};

bool startEspNowSender() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  if (esp_wifi_set_channel(
      ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_ADDRESS, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;

  esp_err_t result = esp_now_add_peer(&peer);

  return result == ESP_OK ||
         result == ESP_ERR_ESPNOW_EXIST;
}

// Improved ultrasonic measurement with median filtering
float readDistance(uint8_t trigPin, uint8_t echoPin) {
  const int NUM_READINGS = 5;
  float readings[NUM_READINGS];
  int validCount = 0;

  for (int i = 0; i < NUM_READINGS; i++) {

    digitalWrite(trigPin, LOW);
    delayMicroseconds(3);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long duration =
      pulseIn(echoPin, HIGH, 30000UL);

    if (duration > 0) {
      float distance = duration * 0.0343f / 2.0f;

      if (distance >= 2.0f && distance <= 300.0f) {
        readings[validCount++] = distance;
      }
    }

    delay(60);
  }

  // Reject measurement if fewer than 3 readings are valid
  if (validCount < 3) {
    return -1.0f;
  }

  // Sort readings in ascending order
  for (int i = 0; i < validCount - 1; i++) {
    for (int j = i + 1; j < validCount; j++) {
      if (readings[j] < readings[i]) {
        float temp = readings[i];
        readings[i] = readings[j];
        readings[j] = temp;
      }
    }
  }

  // Return median reading
  return readings[validCount / 2];
}

// NODE 1: ESP32 + HC-SR04

const uint8_t TRIG_PIN = 5;
const uint8_t ECHO_PIN = 18;

uint32_t sequenceNumber = 0;
unsigned long lastSend = 0;

void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  Serial.println("NODE 1 - WATER LEVEL");

  if (!startEspNowSender()) {
    Serial.println("ESP-NOW setup failed");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("ESP-NOW ready on channel 1");
}

void loop() {
  if (millis() - lastSend >= 2000) {
    lastSend = millis();

    SensorPacket packet = {};

    packet.nodeId = 1;
    packet.distanceCm = readDistance(TRIG_PIN, ECHO_PIN);
    packet.rainRaw = 0;
    packet.rainDetected = 0;
    packet.sequence = ++sequenceNumber;

    esp_err_t result = esp_now_send(
      BROADCAST_ADDRESS,
      reinterpret_cast<const uint8_t*>(&packet),
      sizeof(packet)
    );

    Serial.print("Distance: ");

    if (packet.distanceCm < 0) {
      Serial.print("No valid echo");
    } else {
      Serial.print(packet.distanceCm, 1);
      Serial.print(" cm");
    }

    Serial.print(" | ESP-NOW: ");

    Serial.println(
      result == ESP_OK ? "queued" : "send error"
    );
  }

  delay(10);
}



#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ESP-NOW broadcast address
const uint8_t BROADCAST_ADDRESS[6] = {
  255, 255, 255, 255, 255, 255
};

const uint8_t ESPNOW_CHANNEL = 1;

// Shared data structure
struct SensorPacket {
  uint8_t nodeId;
  float distanceCm;
  uint16_t rainRaw;
  uint8_t rainDetected;
  uint32_t sequence;
};

// Start ESP-NOW sender
bool startEspNowSender() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  if (esp_wifi_set_channel(
      ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK)
    return false;

  if (esp_now_init() != ESP_OK)
    return false;

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_ADDRESS, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;

  esp_err_t result = esp_now_add_peer(&peer);

  return result == ESP_OK ||
         result == ESP_ERR_ESPNOW_EXIST;
}

// Node 2 pins
const uint8_t TRIG_PIN = 5;
const uint8_t ECHO_PIN = 18;
const uint8_t RAIN_AO_PIN = 34;

// Rain sensor calibration
const uint16_t RAIN_THRESHOLD = 2500;
const bool WET_WHEN_BELOW = true;

// Timing
const unsigned long SEND_INTERVAL = 2000;

uint32_t sequenceNumber = 0;
unsigned long lastSend = 0;

// Read one ultrasonic measurement
float readSingleDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (duration == 0)
    return -1.0f;

  float distance =
    duration * 0.0343f / 2.0f;

  // Reject readings outside HC-SR04's practical range
  if (distance < 2.0f || distance > 400.0f)
    return -1.0f;

  return distance;
}

// Take 5 readings and calculate their median
float readStableDistance() {
  const int SAMPLE_COUNT = 5;

  float readings[SAMPLE_COUNT];
  int validCount = 0;

  for (int i = 0; i < SAMPLE_COUNT; i++) {
    float distance = readSingleDistance();

    if (distance >= 2.0f && distance <= 400.0f) {
      readings[validCount] = distance;
      validCount++;
    }

    delay(60);
  }

  // Require at least 3 valid readings
  if (validCount < 3)
    return -1.0f;

  // Sort valid readings
  for (int i = 0; i < validCount - 1; i++) {
    for (int j = i + 1; j < validCount; j++) {
      if (readings[j] < readings[i]) {
        float temp = readings[i];
        readings[i] = readings[j];
        readings[j] = temp;
      }
    }
  }

  // Return median
  if (validCount % 2 == 1) {
    return readings[validCount / 2];
  }

  return (readings[validCount / 2 - 1] +
          readings[validCount / 2]) / 2.0f;
}

// Average rain sensor readings
uint16_t readStableRain() {
  const int SAMPLE_COUNT = 5;

  uint32_t total = 0;

  for (int i = 0; i < SAMPLE_COUNT; i++) {
    total += analogRead(RAIN_AO_PIN);
    delay(5);
  }

  return total / SAMPLE_COUNT;
}

void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(RAIN_AO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  analogReadResolution(12);

  Serial.println("NODE 2 - DOWNSTREAM + RAIN");

  if (!startEspNowSender()) {
    Serial.println("ESP-NOW setup failed");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("ESP-NOW ready on channel 1");
}

void loop() {
  if (millis() - lastSend >= SEND_INTERVAL) {
    lastSend = millis();

    SensorPacket packet = {};

    packet.nodeId = 2;

    // Stable ultrasonic measurement
    packet.distanceCm = readStableDistance();

    // Averaged rain sensor measurement
    packet.rainRaw = readStableRain();

    bool wet = WET_WHEN_BELOW
      ? packet.rainRaw < RAIN_THRESHOLD
      : packet.rainRaw > RAIN_THRESHOLD;

    packet.rainDetected = wet ? 1 : 0;

    packet.sequence = ++sequenceNumber;

    // Send data to central gateway
    esp_err_t result = esp_now_send(
      BROADCAST_ADDRESS,
      reinterpret_cast<const uint8_t*>(&packet),
      sizeof(packet)
    );

    // Serial Monitor output
    Serial.print("Distance: ");

    if (packet.distanceCm < 0) {
      Serial.print("No valid echo");
    } else {
      Serial.print(packet.distanceCm, 1);
      Serial.print(" cm");
    }

    Serial.print(" | Rain AO: ");
    Serial.print(packet.rainRaw);

    Serial.print(" | Rain: ");
    Serial.print(packet.rainDetected ? "DETECTED" : "DRY");

    Serial.print(" | ESP-NOW: ");
    Serial.println(
      result == ESP_OK ? "queued" : "send error"
    );
  }

  delay(10);
}


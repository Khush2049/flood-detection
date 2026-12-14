
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <Wire.h>
#include <U8g2lib.h>

// OLED: 1.3-inch SH1106, 128x64
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(
  U8G2_R0, U8X8_PIN_NONE
);

// Pin configuration
const uint8_t BUZZER_PIN = 25;
const uint8_t GREEN_LED_PIN = 26;
const uint8_t RED_LED_PIN = 32;

// OLED I2C pins
const uint8_t OLED_SDA = 21;
const uint8_t OLED_SCL = 22;

// Container calibration
// Empty sensor-to-bottom distance = 11 cm
const float CONTAINER_HEIGHT_CM = 9.0f;
const float MAX_DISPLAY_DEPTH_CM = 9.0f;

// Flood thresholds (water depth, not sensor distance)
const float WARNING_DEPTH_CM = 4.0f;
const float DANGER_DEPTH_CM = 5.0f;

// Shared data structure
struct SensorPacket {
  uint8_t nodeId;
  float distanceCm;
  uint16_t rainRaw;
  uint8_t rainDetected;
  uint32_t sequence;
};

// Stores latest sensor information
struct NodeState {
  bool received = false;
  float distanceCm = -1.0f;
  uint16_t rainRaw = 0;
  bool rainDetected = false;
  uint32_t sequence = 0;
  unsigned long lastSeen = 0;
};

NodeState node1, node2;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

WebServer server(80);
bool buzzerOn = false;

unsigned long lastDisplayUpdate = 0;
uint8_t currentScreen = 0;

// Convert sensor distance into water depth
float waterDepth(float distanceCm) {
  if (distanceCm < 0) return -1.0f;

  float depth = CONTAINER_HEIGHT_CM - distanceCm;

  if (depth < 0) depth = 0;
  if (depth > MAX_DISPLAY_DEPTH_CM)
    depth = MAX_DISPLAY_DEPTH_CM;

  return depth;
}

// Check whether a node is online
bool isOnline(const NodeState &n) {
  return n.received && millis() - n.lastSeen <= 10000UL;
}

// Determine flood status
String floodStatus(const NodeState &n) {

  if (!isOnline(n)) return "OFFLINE";

  if (n.distanceCm < 0) return "SENSOR ERROR";

  float depth = waterDepth(n.distanceCm);

  if (depth >= DANGER_DEPTH_CM)
    return "DANGER";

  if (depth >= WARNING_DEPTH_CM)
    return "WARNING";

  return "SAFE";
}

// Receive data from sensor nodes
void onDataReceived(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len
) {
  if (len != sizeof(SensorPacket)) return;

  SensorPacket packet;
  memcpy(&packet, data, sizeof(packet));

  portENTER_CRITICAL(&dataMux);

  NodeState *target = nullptr;

  if (packet.nodeId == 1) target = &node1;
  else if (packet.nodeId == 2) target = &node2;

  if (target != nullptr) {
    target->received = true;
    target->distanceCm = packet.distanceCm;
    target->rainRaw = packet.rainRaw;
    target->rainDetected = packet.rainDetected == 1;
    target->sequence = packet.sequence;
    target->lastSeen = millis();
  }

  portEXIT_CRITICAL(&dataMux);
}

// Convert water depth into readable text
String depthText(float distanceCm) {
  float depth = waterDepth(distanceCm);

  if (depth < 0) return "No reading";

  return String(depth, 1) + " cm";
}

// Web dashboard
void handleRoot() {

  NodeState a, b;

  portENTER_CRITICAL(&dataMux);
  a = node1;
  b = node2;
  portEXIT_CRITICAL(&dataMux);

  String html = "<!doctype html><html><head>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<meta http-equiv='refresh' content='2'>";
  html += "<title>Flood Monitor</title>";

  html += "<style>";
  html += "body{font-family:Arial;background:#eef3f8;padding:18px;color:#172033}";
  html += ".card{background:white;padding:18px;margin:12px 0;border-radius:12px}";
  html += "</style></head><body>";

  html += "<h1>Multi-Node Flood Detection</h1>";
  html += "<h3>Bengaluru, Karnataka</h3>";

  // Node 1
  html += "<div class='card'><h2>Node 1 - Upstream</h2><h1>";
  html += isOnline(a) ? depthText(a.distanceCm) : "OFFLINE";
  html += "</h1><p>Flood status: " + floodStatus(a) + "</p></div>";

  // Node 2
  html += "<div class='card'><h2>Node 2 - Downstream</h2><h1>";
  html += isOnline(b) ? depthText(b.distanceCm) : "OFFLINE";

  html += "</h1><p>Flood status: " + floodStatus(b) + "</p>";
  html += "<p>Rain: ";

  html += isOnline(b) ?
    (b.rainDetected ? "DETECTED" : "DRY") : "UNKNOWN";

  html += "</p><p>Rain analog value: " + String(b.rainRaw);
  html += "</p></div>";

  // Evacuation information
  html += "<div class='card'><h2>Candidate evacuation areas</h2>";
  html += "<p>1. Basavanagudi</p>";
  html += "<p>2. Jayanagar</p>";
  html += "<p>3. Yelahanka</p>";
  html += "<p>Verify local shelters and safe routes.</p></div>";

  html += "</body></html>";

  server.send(200, "text/html", html);
}

// OLED screen 1: Location and water levels
void displayWaterLevels(NodeState a, NodeState b) {

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  u8g2.drawStr(0, 10, "BENGALURU FLOOD MONITOR");
  u8g2.drawHLine(0, 13, 128);

  String up = "Upstream: ";
  up += isOnline(a) ? depthText(a.distanceCm) : "OFFLINE";

  String down = "Downstream: ";
  down += isOnline(b) ? depthText(b.distanceCm) : "OFFLINE";

  u8g2.drawStr(0, 29, up.c_str());
  u8g2.drawStr(0, 43, down.c_str());

  String rain = "Rain: ";
  rain += isOnline(b) ?
    (b.rainDetected ? "DETECTED" : "DRY") : "UNKNOWN";

  u8g2.drawStr(0, 58, rain.c_str());

  u8g2.sendBuffer();
}

// OLED screen 2: Flood warning
void displayFloodStatus(NodeState a, NodeState b) {

  String statusA = floodStatus(a);
  String statusB = floodStatus(b);

  String overall = "SAFE";

  if (statusA == "DANGER" || statusB == "DANGER") {
    overall = "DANGER";
  }
  else if (statusA == "WARNING" ||
           statusB == "WARNING" ||
           (isOnline(b) && b.rainDetected)) {
    overall = "WARNING";
  }
  else if (statusA == "OFFLINE" && statusB == "OFFLINE") {
    overall = "NO DATA";
  }
  else if (statusA == "SENSOR ERROR" ||
           statusB == "SENSOR ERROR") {
    overall = "CHECK SENSOR";
  }

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  u8g2.drawStr(0, 10, "FLOOD ALERT STATUS");
  u8g2.drawHLine(0, 13, 128);

  u8g2.setFont(u8g2_font_helvB14_tf);
  u8g2.drawStr(0, 35, overall.c_str());

  u8g2.setFont(u8g2_font_6x10_tf);

  String line1 = "Up: " + statusA;
  String line2 = "Down: " + statusB;

  u8g2.drawStr(0, 49, line1.c_str());
  u8g2.drawStr(0, 62, line2.c_str());

  u8g2.sendBuffer();
}

// OLED screen 3: Candidate evacuation areas
void displayEvacuationAreas() {

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  u8g2.drawStr(0, 10, "EVACUATION AREAS");
  u8g2.drawHLine(0, 13, 128);

  u8g2.drawStr(0, 28, "1. Basavanagudi");
  u8g2.drawStr(0, 41, "2. Jayanagar");
  u8g2.drawStr(0, 54, "3. Yelahanka");

  u8g2.sendBuffer();
}

// Update OLED every 3 seconds
void updateOLED(NodeState a, NodeState b) {

  if (millis() - lastDisplayUpdate < 3000UL)
    return;

  lastDisplayUpdate = millis();

  if (currentScreen == 0) {
    displayWaterLevels(a, b);
  }
  else if (currentScreen == 1) {
    displayFloodStatus(a, b);
  }
  else {
    displayEvacuationAreas();
  }

  currentScreen = (currentScreen + 1) % 3;
}

void setup() {

  Serial.begin(115200);

  // Configure buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Configure LEDs
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);

  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);

  // Initialize OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  u8g2.begin();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 25, "FLOOD MONITOR");
  u8g2.drawStr(0, 42, "Starting Gateway...");
  u8g2.sendBuffer();

  // Start Wi-Fi access point on channel 1
  WiFi.mode(WIFI_AP_STA);

  if (!WiFi.softAP("Flood-Gateway", "Flood123", 1)) {
    Serial.println("Dashboard Wi-Fi AP failed to start");
  }
  else {
    Serial.print("Connect to Wi-Fi Flood-Gateway; dashboard: http://");
    Serial.println(WiFi.softAPIP());
  }

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    while (true) delay(1000);
  }

  esp_now_register_recv_cb(onDataReceived);

  // Start web server
  server.on("/", handleRoot);
  server.begin();

  Serial.println("Gateway ready; waiting for sensor nodes");
}

void loop() {

  server.handleClient();

  NodeState a, b;

  portENTER_CRITICAL(&dataMux);
  a = node1;
  b = node2;
  portEXIT_CRITICAL(&dataMux);

  bool aOnline = isOnline(a);
  bool bOnline = isOnline(b);

  float depthA = aOnline ? waterDepth(a.distanceCm) : -1;
  float depthB = bOnline ? waterDepth(b.distanceCm) : -1;

  // Flood danger condition
  bool danger =
    (depthA > DANGER_DEPTH_CM) ||
    (depthB > DANGER_DEPTH_CM);

  // Flood warning condition
  bool warning =
    (depthA > WARNING_DEPTH_CM) ||
    (depthB > WARNING_DEPTH_CM) ||
    (bOnline && b.rainDetected);

  // Buzzer control
  if (danger) {
    buzzerOn = true;
  }
  else if (warning) {
    buzzerOn = ((millis() / 500UL) % 2UL) == 0;
  }
  else {
    buzzerOn = false;
  }

  digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);

  // LED indication
  bool systemHasData = aOnline && bOnline;

  // Green LED: Both nodes online and conditions are safe
  digitalWrite(
    GREEN_LED_PIN,
    (systemHasData && !warning && !danger) ? HIGH : LOW
  );

  // Red LED: Warning or danger condition
  digitalWrite(
    RED_LED_PIN,
    (systemHasData && (warning || danger)) ? HIGH : LOW
  );

  // Update OLED
  updateOLED(a, b);

  delay(10);
}


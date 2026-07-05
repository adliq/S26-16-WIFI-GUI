
#ifndef ROBOT_WIFI_COMM_H
#define ROBOT_WIFI_COMM_H

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoJson.h>
/*
 * wifi comms
 *By Adli Qanadilo
 * this code initializes and defines functions to connect arduino to WiFi
 *recieves and parses commands from backend to update navigation destination, speed, and stop/start robot
 *send json data packets of sensor data from lidar to process obstacle coords in backend, IMU heading to show on compass, gps to show bot on map accordingly
 */

// ================= WIFI CONFIG =================
// Change these to match your laptop hotspot/router.
static char WIFI_SSID[] = "QA";
static char WIFI_PASS[] = "12345678";

// This should be your laptop/server IP running FastAPI.
// Example for Windows hotspot is often 192.168.137.1.
static const char* SERVER_HOST = "192.168.137.1";
static const int SERVER_PORT = 8000;

// ================= DATA STRUCTS =================
const int MAX_LIDAR_POINTS = 40;

struct LidarBuffer {
  float angles[MAX_LIDAR_POINTS];      // raw LiDAR angle in degrees
  float distances[MAX_LIDAR_POINTS];   // LiDAR distance in mm
  int count = 0;
};

struct RobotCommand {
  bool start = true;            // true = allow nav to run, false = stop motors
  int speed = 30;               // stored for GUI command; nav can ignore it
  float target_x = 0.0f;        // meters
  float target_y = 2.0f;        // meters
  String message = "idle";
  bool reset = false;
  bool valid = false;
};

static RobotCommand latestCmd;

// ================= WIFI HELPERS =================
void connectWiFi() {
  Serial.println("[WIFI] Connecting...");

  while (WiFi.begin(WIFI_SSID, WIFI_PASS) != WL_CONNECTED) {
    Serial.println("[WIFI] Connect failed, retrying...");
    delay(2000);
  }

  Serial.println("[WIFI] Connected");
  Serial.print("[WIFI] Arduino IP: ");
  Serial.println(WiFi.localIP());
}

bool wifiIsConnected() {
  return WiFi.status() == WL_CONNECTED;
}

// Polls FastAPI GET /commands
bool getCommandsJSON() {
  if (!wifiIsConnected()) {
    Serial.println("[WIFI] Not connected");
    return false;
  }

  WiFiClient client;

  if (!client.connect(SERVER_HOST, SERVER_PORT)) {
    Serial.println("[WIFI] GET /commands failed");
    return false;
  }

  client.println("GET /commands HTTP/1.1");
  client.print("Host: ");
  client.println(SERVER_HOST);
  client.println("Connection: close");
  client.println();

  String response = "";
  unsigned long timeout = millis();

  while (client.connected() && millis() - timeout < 3000) {
    while (client.available()) {
      response += (char)client.read();
      timeout = millis();
    }
  }

  while (client.available()) {
    response += (char)client.read();
  }

  client.stop();

  int bodyStart = response.indexOf("\r\n\r\n");
  if (bodyStart == -1) {
    Serial.println("[WIFI] Invalid HTTP response from /commands");
    return false;
  }

  String jsonBody = response.substring(bodyStart + 4);

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, jsonBody);
  if (err) {
    Serial.print("[WIFI] Command JSON parse failed: ");
    Serial.println(err.c_str());
    return false;
  }

  // Only overwrite fields that exist so old command values do not get wiped.
  if (doc["start"].is<bool>())       latestCmd.start = doc["start"];
  if (doc["speed"].is<int>())        latestCmd.speed = doc["speed"];
  if (doc["target_x"].is<float>())   latestCmd.target_x = doc["target_x"];
  if (doc["target_y"].is<float>())   latestCmd.target_y = doc["target_y"];
  if (doc["reset"].is<bool>())       latestCmd.reset = doc["reset"];

  const char* msg = doc["message"] | latestCmd.message.c_str();
  latestCmd.message = String(msg);

  latestCmd.valid = true;
  return true;
}

// Sends FastAPI POST /telemetry.
// This sends the fields your current backend/GUI expects:
// x, y, heading, obstacle_distance, error, obstacles.
bool sendTelemetryJSON(float robotX,
                       float robotY,
                       float headingDeg,
                       const LidarBuffer& buffer,
                       const String& errorMsg,
                       const String& stateName,
                       bool resetAck = false) {
  if (!wifiIsConnected()) {
    Serial.println("[WIFI] Not connected");
    return false;
  }

  WiFiClient client;

  if (!client.connect(SERVER_HOST, SERVER_PORT)) {
    Serial.println("[WIFI] POST /telemetry failed");
    return false;
  }

  JsonDocument doc;
  doc["x"] = robotX;
  doc["y"] = robotY;
  doc["heading"] = headingDeg;
  doc["error"] = errorMsg;
  doc["state"] = stateName;
  doc["reset_ack"] = resetAck;

  float nearestM = -1.0f;
  JsonArray obstacles = doc["obstacles"].to<JsonArray>();

  for (int i = 0; i < buffer.count; i++) {
    float distMm = buffer.distances[i];
    float rawAngle = buffer.angles[i];

    if (distMm <= 0) continue;

    // Match navigation convention: keep front 180 degrees only.
    float relAngle = rawAngle;
    if (relAngle > 180.0f) relAngle -= 360.0f;
    if (relAngle < -90.0f || relAngle > 90.0f) continue;

    float distM = distMm / 1000.0f;
    if (nearestM < 0 || distM < nearestM) nearestM = distM;

    // World convention used by nav: X = East, Y = North.
    float absBearing = headingDeg + relAngle;
    while (absBearing >= 360.0f) absBearing -= 360.0f;
    while (absBearing < 0.0f) absBearing += 360.0f;

    float bearingRad = absBearing * PI / 180.0f;
    float obsX = robotX + distM * sin(bearingRad);
    float obsY = robotY + distM * cos(bearingRad);

    JsonArray pt = obstacles.add<JsonArray>();
    pt.add(obsX);
    pt.add(obsY);
  }

  if (nearestM >= 0) doc["obstacle_distance"] = nearestM;
  else doc["obstacle_distance"] = nullptr;

  String body;
  serializeJson(doc, body);

  client.println("POST /telemetry HTTP/1.1");
  client.print("Host: ");
  client.println(SERVER_HOST);
  client.println("Content-Type: application/json");
  client.print("Content-Length: ");
  client.println(body.length());
  client.println("Connection: close");
  client.println();
  client.print(body);

  client.stop();
  return true;
}

#endif

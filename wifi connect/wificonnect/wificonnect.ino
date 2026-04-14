#include <WiFi.h>

char ssid[] = "QA";
char pass[] = "12345678";

const char* host = "192.168.137.1";
const int port = 8000;

WiFiClient client;




void sendTelemetry(float x, float y, float heading, float obstacleDistance) {
  if (!client.connect(host, port)) {
    Serial.println("POST connect failed");
    return;
  }

  Serial.println("Connected for POST");

  String body = "{";
  body += "\"x\":" + String(x, 3) + ",";
  body += "\"y\":" + String(y, 3) + ",";
  body += "\"heading\":" + String(heading, 3) + ",";
  body += "\"obstacle_distance\":" + String(obstacleDistance, 3) + ",";
  body += "\"error\":null,";
  body += "\"obstacles\":[]";
  body += "}";

  client.println("POST /telemetry HTTP/1.1");
  client.print("Host: ");
  client.println(host);
  client.println("Content-Type: application/json");
  client.print("Content-Length: ");
  client.println(body.length());
  client.println("Connection: close");
  client.println();
  client.print(body);

  Serial.println("Telemetry sent");

  unsigned long timeout = millis();
  while (client.connected() && millis() - timeout < 3000) {
    while (client.available()) {
      char c = client.read();
      Serial.write(c);
      timeout = millis();
    }

  }

  client.stop();
  Serial.println("\nPOST done");
}

void getCommands() {
  if (!client.connect(host, port)) {
    Serial.println("GET connect failed");
    return;
  }

  Serial.println("Connected for GET");

  client.println("GET /commands HTTP/1.1");
  client.print("Host: ");
  client.println(host);
  client.println("Connection: close");
  client.println();

  String response = "";
  unsigned long timeout = millis();

  while (client.connected() && millis() - timeout < 5000) {
    while (client.available()) {
      char c = client.read();
      response += c;
      timeout = millis();
    }
  }

  client.stop();

  Serial.println("Command response:");
  Serial.println(response);

  if (response.indexOf("\"start\":true") != -1) {
    digitalWrite(LED_BUILTIN, HIGH);
    Serial.println("LED ON");
  } else {
    digitalWrite(LED_BUILTIN, LOW);
    Serial.println("LED OFF");
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.begin(115200);
  delay(2000);

  Serial.println("Booting...");
  Serial.println("Connecting to WiFi...");

  while (WiFi.begin(ssid, pass) != WL_CONNECTED) {
    Serial.println("WiFi connect failed, retrying...");
    delay(2000);
  }

  Serial.println("WiFi connected");
  Serial.print("Arduino IP: ");
  Serial.println(WiFi.localIP());
}

void loop() {
  Serial.println("\n--- LOOP START ---");

  Serial.println(String(millis()));


  sendTelemetry(float(millis()), 0.5, 45.0, 0.3);
  delay(10);

  getCommands();
  delay(10);
}
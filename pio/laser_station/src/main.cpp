#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>

const char* WIFI_SSID = "matrix_production";
const char* WIFI_PASSWORD = "";
const auto ESP32_IP = IPAddress(192, 168, 100, 200);
const auto ESP32_SUBNET = IPAddress(255, 255, 255, 0);
const auto ESP32_GATEWAY = IPAddress(192, 168, 100, 1);

const char* ROS_WEB_HOST = "192.168.100.250";
const int ROS_WEB_PORT = 3000;

// REST endpoints exposed by rclnodejs/web
const char* STATE_ENDPOINT = "/capability/publish/esp32_1_state";
const char* COMMAND_ENDPOINT = "/capability/subscribe/esp32_1_command";

const int LASER_PIN = 2;

// Client for Server-Sent Events (SSE)
WiFiClient sseClient;

bool connectSSE();

void setup() {
  Serial.begin(115200);
  if (!WiFi.config(ESP32_IP, ESP32_GATEWAY, ESP32_SUBNET)) {
    while (true) {
      Serial.println("Failed to configure WiFi");
      delay(1000);
    }
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.println("Connecting to WiFi...");
  }

  Serial.println("Connected to WiFi");
  connectSSE();
}

void loop() {
  // put your main code here, to run repeatedly:
}

bool connectSSE() {
  Serial.println("Connecting to SSE...");

  if (!sseClient.connect(ROS_WEB_HOST, ROS_WEB_PORT)) {
    Serial.println("SSE connection failed");
    return false;
  }

  sseClient.print(
      String("GET ") + COMMAND_ENDPOINT + " HTTP/1.1\r\n" +
      "Host: " + ROS_WEB_HOST + "\r\n" + "Accept: text/event-stream\r\n" +
      "Cache-Control: no-cache\r\n" + "Connection: keep-alive\r\n" + "\r\n");

  Serial.println("SSE connection established");

  return true;
}
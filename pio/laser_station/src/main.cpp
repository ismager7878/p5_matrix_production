#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>

#define LED_PIN 8
#define LED_COUNT 1

const char* SSID = "TP-Link_285E";
const char* PASS = "gruppe543";
const char* SERVER = "192.168.0.103";
const uint16_t WS_PORT = 9000;

const uint32_t PUB_PERIOD_US = 500000;

const char* WS_PATH = "/capability";
bool wsReady = false;

WebSocketsClient ws;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

// ACK Latency stats
static uint32_t sentUs[32];
static uint32_t pubSeq = 0, ackCnt = 0, ackSum = 0, ackMax = 0;

static void ledToggle() {
  static bool ledState = false;
  ledState = !ledState;
  strip.setPixelColor(0, ledState ? strip.Color(50, 0, 0) : 0);
  strip.show();
}

static void handleFrame(const uint8_t* data, size_t len) {
  static JsonDocument doc;
  doc.clear();
  if (deserializeJson(doc, data, len)) {
    return;
  }

  if (doc["ok"].is<bool>()) {
    if (doc["id"].is<uint32_t>()) {
      uint32_t dt = micros() - sentUs[doc["id"].as<uint32_t>() % 32];
      ackCnt++;
      ackSum += dt;
      if (dt > ackMax) ackMax = dt;
    }
    if (!doc["ok"].as<bool>()) {
      Serial.printf("error: %s\n", doc["error"] | "?");
    }
    return;
  }
  if (strcmp(doc["event"] | "", "message") == 0) {
    if (strcmp(doc["payload"]["data"] | "", "toggle") == 0) {
      ledToggle();
      return;
    }
    Serial.printf("unhandled frame: %.*s\n", (int)len, (const char*)data);
  }
}

static void onWsEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.println("ws connected");
      wsReady = true;
      ws.sendTXT(
          "{\"id\":\"sub\",\"kind\":\"subscribe\",\"capability\":\"/"
          "response_topic\"}");
      break;
    case WStype_DISCONNECTED:
      Serial.println("ws disconnected");
      wsReady = false;
      break;
    case WStype_TEXT:
      handleFrame(payload, len);
      break;
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  strip.begin();
  strip.show();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // before begin(): no modem sleep latency
  WiFi.begin(SSID, PASS);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.println("Connecting to Wifi...");
    delay(200);
  }
  ws.begin(SERVER, WS_PORT, WS_PATH);
  ws.onEvent(onWsEvent);
  ws.setReconnectInterval(1000);
  ws.enableHeartbeat(15000,3000,2);
}

void loop(){
  ws.loop();

  static uint32_t nextPubUs = micros();
  static uint32_t lastStatMs = millis();

  if (wsReady && (int32_t)(micros()-nextPubUs) >= 0){
    char msg[128];
    pubSeq++;
    int n = snprintf(msg, sizeof msg,
      "{\"id\":%u,\"kind\":\"publish\",\"capability\":\"/topic\","
      "\"payload\":{\"data\":\"Hello from ESP32\"}}", (unsigned)pubSeq);
    sentUs[pubSeq % 32] = micros();
    ws.sendTXT(msg, n);

    nextPubUs += PUB_PERIOD_US;
    if ((int32_t)(micros() - nextPubUs) >= (int32_t)PUB_PERIOD_US){
      nextPubUs = micros() + PUB_PERIOD_US;
    }
  }

  if (millis() - lastStatMs >= 1000){
    lastStatMs = millis();
    if (ackCnt){
      Serial.printf("ack: n=%u avg=%uus max=%uus\n", ackCnt, ackSum / ackCnt, ackMax);
      ackCnt = ackSum = ackMax = 0;
    }
  }
  delay(1);
}
#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Arduino.h>

#define LED_PIN 8
#define LED_COUNT 1

// Pin definitions
const int buttonPin = 2;  // the number of the pushbutton pin
const int servoPin_1 = 11; // Servo pin 1
const int servoPin_2 = 10; // Servo pin 2

// Servo position variables
int pos1 = 0;    // variable to store the servo position
const int POS_A = 0; // The start position of each servo motor
const int POS_B = 110; // The destination of each servo motor

bool dispensing = false; // Flag to indicate if the station is currently dispensing
char dispensing_side = 'A'; // Variable to track which side the station is dispensing from ('A' or 'B')

int buttonState = 0;  // variable for reading the pushbutton status

const int freq = 50;
const int resolution = 14; // WHAT DOES THIS DO???

// WiFi and WebSocket configuration
const char* stationID = "a4013266-0248-4881-b0a2-dae3b7a99bff";
const char* SSID = "TP-Link_285E";
const char* PASS = "gruppe543";
const char* SERVER = "192.168.0.106";
const uint16_t WS_PORT = 9000;

const uint32_t PUB_PERIOD_US = 500000;

const char* WS_PATH = "/capability";
bool wsReady = false;

WebSocketsClient ws;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
JsonDocument status_msg;

// ACK Latency stats
static uint32_t sentUs[32];
static uint32_t pubSeq = 0, ackCnt = 0, ackSum = 0, ackMax = 0;


enum LedState {
  STATION_OFFLINE = 0,
  STATION_IDLE = 1,
  STATION_BUSY = 2,
  STATION_MAINTENANCE = 3,
  STATION_FAULT = 4
};

void servoWrite(int servoPin, int angle) {
  int us = map(angle, 0, 180, 500, 2400);   // widen to 500-2400 if you need full travel
  ledcWrite(servoPin, (uint32_t)((us / 20000.0) * ((1 << resolution) - 1)));
}


// Turn on the LED with the color corresponding to the station state
static void ledOn(uint8_t state) {
  switch (state) {
    case STATION_OFFLINE:
      strip.setPixelColor(0, strip.Color(20, 20, 20));
      break;
    case STATION_IDLE:
      strip.setPixelColor(0, strip.Color(20, 20, 0));
      break;
    case STATION_BUSY:
      strip.setPixelColor(0, strip.Color(0, 20, 0));
      break;
    case STATION_MAINTENANCE:
      strip.setPixelColor(0, strip.Color(0, 0, 20));
      break;
    case STATION_FAULT:
      strip.setPixelColor(0, strip.Color(20, 0, 0));
      break;
  }
  strip.show();
}

static void constructStatusMsg(JsonDocument &doc, uint8_t state) {
  ledOn(state);

  doc["stamp"]["sec"] = millis();
  doc["stamp"]["nanosec"] = micros();
  doc["station_identifier"] = stationID;
  doc["state"] = state;

  JsonArray operations = doc["supported_operations"].to<JsonArray>();
  for (int i=0; i<10; i++) {
    operations.add(i);
  }
  JsonArray signals = doc["signals"].to<JsonArray>();
  for (int i=0; i<20; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = "signal1";
    signal["direction"] = 0;
    signal["type"] = 0;
  }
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

      //Serial.printf("State: %hhu\n", doc["state"]);
      //ledOn(static_cast<unsigned int>(status_msg["state"].as<uint8_t>()));
      //Serial.printf("Station state: %u\n",
      //        static_cast<unsigned int>(status_msg["state"].as<uint8_t>()));
    }
    if (!doc["ok"].as<bool>()) {
      Serial.printf("error: %s\n", doc["error"] | "?");
      constructStatusMsg(status_msg, STATION_FAULT);
    }
    return;
  }
  if (strcmp(doc["event"] | "", "message") == 0) {

    // Compare strings to determine whether to activate the LED or print an unhandled frame message
    if (strcmp(doc["payload"]["data"] | "", "activate") == 0) {
      constructStatusMsg(status_msg, STATION_BUSY);
      Serial.println("Station state set to BUSY; Trigger received");
      return;
    }
    Serial.printf("unhandled frame: %.*s\n", (int)len, (const char*)data);
  }
}

static void onWsEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.println("Station state set to IDLE; ws connected");
      constructStatusMsg(status_msg, STATION_IDLE);
      wsReady = true;

      // Note the backslach \ in the capability string is required to escape the hyphen - in the UUID
      ws.sendTXT(
          "{\"id\":\"sub\",\"kind\":\"subscribe\",\"capability\":\""
          "/station_esp/e4e11ae12a2c47d5a2bcf0abd56f2059/cmd\"}");
      break;
    case WStype_DISCONNECTED:
      Serial.println("Station state set to OFFLINE; ws disconnected");
      constructStatusMsg(status_msg, STATION_OFFLINE);
      wsReady = false;
      break;
    case WStype_TEXT:
      handleFrame(payload, len);
      break;
    case WStype_ERROR:
      Serial.println("Station state set to FAULT; WebSocket error!");
      constructStatusMsg(status_msg, STATION_FAULT);
      if (payload && len > 0) {
        Serial.printf("Error: %.*s\n", (int)len, (char*)payload);
      }
      break;
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);

  // initialize pins
  pinMode(buttonPin, INPUT);
  pinMode(servoPin_1, OUTPUT);
  pinMode(servoPin_2, OUTPUT);

  // Use the LEDC peripheral to control the servo motors
  ledcAttach(servoPin_1, freq, resolution);
  ledcAttach(servoPin_2, freq, resolution);

  // tell servo to go to position in variable 'pos'
  servoWrite(servoPin_1, 180-pos1);
  servoWrite(servoPin_2, pos1);

  // Initialize the NeoPixel strip
  strip.begin();
  strip.setPixelColor(0, strip.Color(255, 0, 0));

  constructStatusMsg(status_msg, STATION_MAINTENANCE);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // before begin(): no modem sleep latency
  WiFi.begin(SSID, PASS);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.println("Connecting to Wifi...");
    delay(200);
  }

  Serial.println("\nWiFi connected!");

  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());

  Serial.print("Subnet Mask: ");
  Serial.println(WiFi.subnetMask());

  Serial.print("Gateway IP: ");
  Serial.println(WiFi.gatewayIP());

  Serial.print("Signal strength: ");
  Serial.print(WiFi.RSSI());
  Serial.println(" dBm");

  Serial.print("WebSocket server: ");
  Serial.println(SERVER);

  constructStatusMsg(status_msg, STATION_OFFLINE);

  ws.begin(SERVER, WS_PORT, WS_PATH);
  ws.onEvent(onWsEvent);                // event handler runs in background
  ws.setReconnectInterval(1000);

  // Maintains connection with server, 
  // sends ping every 15s, expects pong within 3s, 
  // disconnects after 2 missed pongs
  ws.enableHeartbeat(15000, 3000, 2);
}

void loop() {
  ws.loop();


  static uint32_t nextPubUs = micros();
  static uint32_t lastStatMs = millis();

  // Publish status message every PUB_PERIOD_US microseconds
  if (wsReady && (int32_t)(micros() - nextPubUs) >= 0) {
    char payload[1024];
    pubSeq++;
    size_t len = serializeJson(status_msg, payload, sizeof(payload));
    sentUs[pubSeq % 32] = micros();
    auto text = String("{\"id\":") + pubSeq + ",\"kind\":\"publish\",\"capability\":\"/topic\",\"payload\":" + String(payload, len) + "}";
    ws.sendTXT(text); // auto res = ws.sendTXT(text);
    //Serial.printf("pub: seq=%u len=%u res=%d\n", pubSeq, len, res);
    nextPubUs += PUB_PERIOD_US;
    if ((int32_t)(micros() - nextPubUs) >= (int32_t)PUB_PERIOD_US) {
      nextPubUs = micros() + PUB_PERIOD_US;
    }
  }
  /*
  if (millis() - lastStatMs >= 1000) {
    lastStatMs = millis();
    // If ackCnt is non-zero, print the average and maximum latency of ACKs received in the last second
    if (ackCnt) {
      //Serial.printf("ack: n=%u avg=%uus max=%uus\n", ackCnt, ackSum / ackCnt,
      //              ackMax);
      ackCnt = ackSum = ackMax = 0;
    }
  }
  */

  buttonState = digitalRead(buttonPin);

  if (buttonState == 1 && status_msg["state"].as<uint8_t>() != STATION_BUSY) {
    constructStatusMsg(status_msg, STATION_BUSY);
    dispensing = true;
    Serial.println("Station state set to BUSY; Button pressed");
  }


  // The dispensing process activates when the station state is STATION_BUSY.
  if (status_msg["state"].as<uint8_t>() == STATION_BUSY) {
    
    // The dispensing process with side A
    if (dispensing == true && dispensing_side == 'A') {
      if (pos1 < POS_B) {
        servoWrite(servoPin_1, 180-pos1);
        //servoWrite(servoPin_2, pos1/2);
        pos1++;
        delay(5);
      }
      else {
        dispensing = false;
      }
    }

    if (dispensing == false && dispensing_side == 'A') {
      if (pos1 > POS_A) {
        servoWrite(servoPin_1, 180-pos1);
        //servoWrite(servoPin_2, pos1/2);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        dispensing_side = 'B';
        constructStatusMsg(status_msg, STATION_IDLE);
        Serial.println("Station state set to IDLE; PCB dispensing complete (side A)");
      }
    }

    // The dispensing process with side B
    if (dispensing == true && dispensing_side == 'B') {
      if (pos1 < POS_B) {
        //servoWrite(servoPin_1, 180-pos1/2);
        servoWrite(servoPin_2, pos1);
        pos1++;
        delay(5);
      }
      else {
        dispensing = false;
      }
    }

    if (dispensing == false && dispensing_side == 'B') {
      if (pos1 > POS_A) {
        //servoWrite(servoPin_1, 180-pos1/2);
        servoWrite(servoPin_2, pos1);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        dispensing_side = 'A';
        constructStatusMsg(status_msg, STATION_IDLE);
        Serial.println("Station state set to IDLE; PCB dispensing complete (side B)");
      }
    }

  }

  delay(1);
}
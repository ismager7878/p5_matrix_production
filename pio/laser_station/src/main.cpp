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

bool dispensing = true; // Indicates if the station is currently dispensing the PCB downward (true) or upward (false)
uint8_t station_state = 255; // Indicates the state of the station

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
  STATION_DISCONNECTED_FROM_WIFI = 255,
  STATION_OFFLINE = 0,
  STATION_IDLE = 1,
  STATION_BUSY = 2,
  STATION_MAINTENANCE = 3,
  STATION_FAULT = 4
};

// Number of signal values sent via wifi
const uint8_t signal_count = 3;

enum signal_names {
  SIGNAL_DISPENSE = 0,
  SIGNAL_MAINTENANCE = 1,
  SIGNAL_DISPENSING_SIDE = 2
};

// The actual signal values sent via wifi
const String signal_name[signal_count] = {"dispense", "maintenance", "dispensing_side"};
const uint8_t signal_direction[signal_count] = {2, 1, 1};
String signal_value[signal_count] = {"0", "0", "A"};

uint8_t past_LedState;

void servoWrite(int servoPin, int angle) {
  int us = map(angle, 0, 180, 500, 2400);   // widen to 500-2400 to provide full travel
  ledcWrite(servoPin, (uint32_t)((us / 20000.0) * ((1 << resolution) - 1)));
}


// Turn on the LED with the color corresponding to the station state
static void ledOn(uint8_t state) {

  station_state = state;

  switch (state) {
    case STATION_DISCONNECTED_FROM_WIFI:
      strip.setPixelColor(0, strip.Color(0, 0, 0));   // Off (other LEDs indicate ESP is on)
      break;
    case STATION_OFFLINE:
      strip.setPixelColor(0, strip.Color(20, 20, 20));  // White
      break;
    case STATION_IDLE:
      strip.setPixelColor(0, strip.Color(20, 20, 0));   // Yellow
      break;
    case STATION_BUSY:
      strip.setPixelColor(0, strip.Color(0, 20, 0));    // Green
      break;
    case STATION_MAINTENANCE:
      strip.setPixelColor(0, strip.Color(0, 0, 20));    // Blue
      break;
    case STATION_FAULT:
      strip.setPixelColor(0, strip.Color(20, 0, 0));    // Red
      break;
  }
  strip.show();
}

static void constructStatusMsg(JsonDocument &doc, uint8_t state) {
  ledOn(state);

  doc.clear();

  doc["stamp"]["sec"] = millis();
  doc["stamp"]["nanosec"] = micros();
  doc["station_identifier"] = stationID;
  doc["state"] = state;

  JsonArray operations = doc["supported_operations"].to<JsonArray>();

  // In StationStatus.msg, the following is present:
  // MOUNT_PCB = 3
  // , hence start from 30 to provide 10 actions that don't overlap with the rest
  for (int i=30; i<40; i++) {
    operations.add(i);
  }
  JsonArray signals = doc["signals"].to<JsonArray>();
  for (int i=0; i<signal_count; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_name[i];
    signal["direction"] = signal_direction[i];

    signal["value"]["type"] = 4;
    signal["value"]["string_value"] = signal_value[i];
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
      //constructStatusMsg(status_msg, STATION_FAULT);
      station_state = STATION_FAULT;
    }
    return;
  }
  if (strcmp(doc["event"] | "", "message") == 0) {
    const String data_temp = doc["payload"]["data"] | "";

    JsonDocument command;
    DeserializationError err = deserializeJson(command, data_temp);
    if (err) {
      Serial.printf("Invalid command JSON: %s\n", data_temp);
      return;
    }
    
    // Update signal values if they are set to anything but input
    Serial.print("\nDoc -> ");
    for (int i = 0; i < signal_count; i++) {
      String temp_value = command[signal_name[i].c_str()] | "(missing)";
      if (signal_direction[i] != 0 && temp_value != "(missing)") {
        signal_value[i] = command[signal_name[i].c_str()] | "(missing)";
        Serial.print(signal_name[i]);
        Serial.printf(": %s, ", signal_value[i]);
      }
    }
    Serial.println();

    Serial.print("Current signal values: ");
    for (int i = 0; i < signal_count; i++) {
      Serial.print(signal_name[i]);
      Serial.printf(": %s, ", signal_value[i]);
    }
    Serial.println();
  }
}

static void onWsEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.println("Station state set to IDLE; ws connected");
      station_state = STATION_IDLE;
      wsReady = true;

      ws.sendTXT(
          "{\"id\":\"sub\",\"kind\":\"subscribe\",\"capability\":\""
          "/station_esp/a401326602484881b0a2dae3b7a99bff/cmd\"}");
      break;
    case WStype_DISCONNECTED:
      Serial.println("Station state set to OFFLINE; ws disconnected");
      station_state = STATION_OFFLINE;
      wsReady = false;
      break;
    case WStype_TEXT:
      handleFrame(payload, len);
      
      // This is positioned here to allow station_state to become STATION_BUSY when dispensing
      if (signal_value[SIGNAL_MAINTENANCE] == "1") {
        station_state = STATION_MAINTENANCE;
      }
      else {
        // At this point, this is safe to assume is the case
        station_state = STATION_IDLE;
      }

      break;
    case WStype_ERROR:
      Serial.println("Station state set to FAULT; WebSocket error!");
      station_state = STATION_FAULT;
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
}

void loop_dispensing() {
  buttonState = digitalRead(buttonPin);

  if (buttonState == 1       && status_msg["state"].as<uint8_t>() != STATION_BUSY 
      || signal_value[SIGNAL_DISPENSE] == "1" && status_msg["state"].as<uint8_t>() != STATION_BUSY) {
    // ||signal_value[1] == "1" && status_msg["state"].as<uint8_t>() != STATION_BUSY
    past_LedState = status_msg["state"].as<uint8_t>();
    signal_value[SIGNAL_DISPENSE] = "1";
    Serial.println("Station state temporarily set to BUSY; Dispensing");
  }

  // The dispensing process activates when the station state is STATION_BUSY.
  if (signal_value[SIGNAL_DISPENSE] == "1") {
    station_state = STATION_BUSY;
    constructStatusMsg(status_msg, station_state);

    // The dispensing process with side A
    if (dispensing == true && signal_value[SIGNAL_DISPENSING_SIDE] == "A") {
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

    if (dispensing == false && signal_value[SIGNAL_DISPENSING_SIDE] == "A") {
      if (pos1 > POS_A) {
        servoWrite(servoPin_1, 180-pos1);
        //servoWrite(servoPin_2, pos1/2);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        signal_value[SIGNAL_DISPENSE] = "0";
        signal_value[SIGNAL_DISPENSING_SIDE] = "B";
        constructStatusMsg(status_msg, past_LedState);
        Serial.println("PCB dispensing complete (side A)");
      }
    }

    // The dispensing process with side B
    if (dispensing == true && signal_value[SIGNAL_DISPENSING_SIDE] == "B") {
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

    if (dispensing == false && signal_value[SIGNAL_DISPENSING_SIDE] == "B") {
      if (pos1 > POS_A) {
        //servoWrite(servoPin_1, 180-pos1/2);
        servoWrite(servoPin_2, pos1);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        signal_value[SIGNAL_DISPENSE] = "0";
        signal_value[SIGNAL_DISPENSING_SIDE] = "A";
        constructStatusMsg(status_msg, past_LedState);
        Serial.println("PCB dispensing complete (side B)");
      }
    }

  }
}

void connect_to_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // before begin(): no modem sleep latency
  WiFi.begin(SSID, PASS);

  constructStatusMsg(status_msg, station_state);

  Serial.println("Connecting to Wifi...");
  while (WiFi.status() != WL_CONNECTED) {
    loop_dispensing();
    delay(1); // Delay must be the same as depicted by 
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

  station_state = STATION_OFFLINE;

  ws.begin(SERVER, WS_PORT, WS_PATH);
  ws.onEvent(onWsEvent);                // event handler runs in background
  ws.setReconnectInterval(1000);

  // Maintains connection with server, 
  // sends ping every 15s, expects pong within 3s, 
  // disconnects after 2 missed pongs
  ws.enableHeartbeat(15000, 3000, 2);
}

void loop() {
  static uint32_t nextPubUs = micros();
  static uint32_t lastStatMs = millis();
  
  switch (station_state) {
    // In this state, the ESP is not connected to the WiFi
    case STATION_DISCONNECTED_FROM_WIFI:
      connect_to_wifi();
      break;

    // In this state, the ESP is connected to the WiFi, but cannot find the server
    case STATION_OFFLINE:

    // In this state, the ESP is connected to the WiFi and is able to find the server
    case STATION_IDLE:

    // In this state, the station is set to dispense a PCB
    case STATION_BUSY:

    // In this state, the station is getting reconfigured
    case STATION_MAINTENANCE:

      // Publish status message every PUB_PERIOD_US microseconds
      if (wsReady && (int32_t)(micros() - nextPubUs) >= 0) {
        char payload[1024];
        pubSeq++;
        size_t len = serializeJson(status_msg, payload, sizeof(payload));
        sentUs[pubSeq % 32] = micros();
        auto text = String(
          "{\"id\":") + 
          pubSeq + 
          ",\"kind\":\"publish\",\"capability\":\"/station_esp/a401326602484881b0a2dae3b7a99bff/return\",\"payload\":" + 
          String(payload, len) +
          "}";
        ws.sendTXT(text); // auto res = ws.sendTXT(text);
        //Serial.printf("pub: seq=%u len=%u res=%d\n", pubSeq, len, res);
        nextPubUs += PUB_PERIOD_US;
        if ((int32_t)(micros() - nextPubUs) >= (int32_t)PUB_PERIOD_US) {
          nextPubUs = micros() + PUB_PERIOD_US;
        }
      }
      ws.loop(); // Send and receive using wifi
  }

  loop_dispensing();
  constructStatusMsg(status_msg, station_state);

  /*
  if (millis() - lastStatMs >= 1000) {
    lastStatMs = millis();
    // If ackCnt is non-zero, print the average and maximum latency of ACKs received in the last second
    if (ackCnt) {
      Serial.printf("ack: n=%u avg=%uus max=%uus\n", ackCnt, ackSum / ackCnt,
                    ackMax);
      ackCnt = ackSum = ackMax = 0;
    }
  }
  */

  delay(1);
}
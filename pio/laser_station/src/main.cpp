#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Arduino.h>
#include <vector>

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

// The actual signal values sent via wifi
//const String signal_name[signal_count] = {"dispense", "maintenance", "dispensing_side"};
//const uint8_t signal_direction[signal_count] = {2, 1, 1};
//String signal_stored[signal_count] = {"0", "0", "A"};

// Number of signal values of each compatible datatype
const uint8_t signal_count_bool = 1;
const uint8_t signal_count_int = 1;
const uint8_t signal_count_float = 1;
const uint8_t signal_count_string = 3;
const uint8_t signal_count_byte_array = 1;

// Number of signal values sent via wifi
const uint8_t signal_count =  signal_count_bool + 
                              signal_count_int + 
                              signal_count_float + 
                              signal_count_string + 
                              signal_count_byte_array;

struct SignalDescriptor {
  // Booleans
  String bool_name[signal_count_bool];
  uint8_t bool_direction[signal_count_bool];
  uint8_t bool_type;
  bool bool_value[signal_count_bool];

  // Integers
  String int_name[signal_count_int];
  uint8_t int_direction[signal_count_int];
  uint8_t int_type;
  int int_value[signal_count_int];

  // Floats
  String float_name[signal_count_float];
  uint8_t float_direction[signal_count_float];
  uint8_t float_type;
  float float_value[signal_count_float];

  // Strings
  String string_name[signal_count_string];
  uint8_t string_direction[signal_count_string];
  uint8_t string_type;
  String string_value[signal_count_string];

  // byte (uint8_t)
  String byte_array_name[signal_count_byte_array];
  uint8_t byte_array_direction[signal_count_byte_array];
  uint8_t byte_array_type;
  std::vector<uint8_t> byte_array_value;

  // Int array (vector)
  //String int_array_name[signal_count_char];
  //uint8_t int_array_direction[signal_count_char];
  //uint8_t int_array_type;
  //std::vector<uint8_t> int_array_value;
};

enum signal_names {
  // Booleans
  SIGNAL_BOOL_TEST = 0,

  // int
  SIGNAL_INT_TEST = 0,

  // float
  SIGNAL_FLOAT_TEST = 0,

  // String
  SIGNAL_DISPENSE = 0,
  SIGNAL_MAINTENANCE = 1,
  SIGNAL_DISPENSING_SIDE = 2,

  // byte array
  SIGNAL_BYTE_ARRAY_TEST = 0
};

SignalDescriptor signal_stored = {
  // Booleans
  {"bool_test"}, 
  {2}, 
  1,
  {0},

  // int
  {"int_test"}, 
  {2}, 
  2,
  {0},

  // float
  {"float_test"}, 
  {2}, 
  3,
  {0.0},

  // String
  {"dispense", "maintenance", "dispensing_side"}, 
  {2, 1, 1}, 
  4,
  {"0", "0", "A"},

  // char
  {"byte_array_test"}, 
  {2}, 
  5,
  {std::vector<uint8_t>({0})}

  // Int array (vector)
  //{"char_test"}, 
  //{2}, 
  //6,
  //{48}
};

// 1 = bool; 2 = bigint; 3 = double; 4 = string; 
// 5 = "byte-array"; 6 = bool array; 7 = bigint array; 8 = double array; 9 = string array
//const uint8_t signal_type[signal_count] = {1, 4, 4, 4};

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

  // Updates all boolean signals in status_msg
  for (int i=0; i<signal_count_bool; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.bool_name[i];
    signal["direction"] = signal_stored.bool_direction[i];

    signal["value"]["type"] = signal_stored.bool_type;
    signal["value"]["bool_value"] = signal_stored.bool_value[i];
  }

  // Updates all integer signals in status_msg
  for (int i=0; i<signal_count_int; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.int_name[i];
    signal["direction"] = signal_stored.int_direction[i];

    signal["value"]["type"] = signal_stored.int_type;
    signal["value"]["integer_value"] = signal_stored.int_value[i];
  }

  // Updates all float signals in status_msg
  for (int i=0; i<signal_count_float; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.float_name[i];
    signal["direction"] = signal_stored.float_direction[i];

    signal["value"]["type"] = signal_stored.float_type;
    signal["value"]["float_value"] = signal_stored.float_value[i];
  }

  // Updates all string signals in status_msg
  for (int i=0; i<signal_count_string; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.string_name[i];
    signal["direction"] = signal_stored.string_direction[i];

    signal["value"]["type"] = signal_stored.string_type;
    signal["value"]["string_value"] = signal_stored.string_value[i];
  }

  // Updates all byte/uint8_t array signals in status_msg
  /*
  for (int i=0; i<signal_count_byte_array; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.byte_array_name[i];
    signal["direction"] = signal_stored.byte_array_direction[i];

    signal["value"]["type"] = signal_stored.byte_array_type;
    signal["value"]["byte_array_value"] = signal_stored.byte_array_value[i];
  }
  */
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
    Serial.print("\nNewly assigned signals -> ");

    // Update boolean signals
    for (int i = 0; i < signal_count_bool; i++) {
      // Because booleans can be considered integers, assign boolean as integer
      uint8_t comparison_value = 255;
      uint8_t temp_value = command[signal_stored.bool_name[i].c_str()] | comparison_value;
      if (signal_stored.bool_direction[i] != 0 && temp_value != comparison_value) {
        signal_stored.bool_value[i] = temp_value;
        Serial.print(signal_stored.bool_name[i]);
        Serial.printf(": %s, ", signal_stored.bool_value[i] ? "true" : "false");
      }
    }

    // Update int signals
    for (int i = 0; i < signal_count_int; i++) {
      // The maximum value of a signed int32 is 2,147,483,647, 
      // hence set comparison_value received upon error to one above that
      int64_t comparison_value = 2147483648;
      int64_t temp_value = command[signal_stored.int_name[i].c_str()] | comparison_value;
      if (signal_stored.int_direction[i] != 0 && temp_value != comparison_value) {
        signal_stored.int_value[i] = temp_value;
        Serial.print(signal_stored.int_name[i]);
        Serial.printf(": %i, ", signal_stored.int_value[i]);
      }
    }

    // Update float signals
    for (int i = 0; i < signal_count_float; i++) {
      // Because float has 6-7 decimals of precision, while double has up to 15-16, use double and very low decimals
      double comparison_value = 0.0000000000001;
      double temp_value = command[signal_stored.float_name[i].c_str()] | comparison_value;
      if (signal_stored.float_direction[i] != 0 && temp_value != comparison_value) {
        signal_stored.float_value[i] = temp_value;
        Serial.print(signal_stored.float_name[i]);
        Serial.printf(": %i, ", signal_stored.float_value[i]);
      }
    }

    // Update string signals
    for (int i = 0; i < signal_count_string; i++) {
      String temp_value = command[signal_stored.string_name[i].c_str()] | "()";
      if (signal_stored.string_direction[i] != 0 && temp_value != "()") {
        signal_stored.string_value[i] = temp_value;
        Serial.print(signal_stored.string_name[i]);
        Serial.printf(": %s, ", signal_stored.string_value[i]);
      }
    }

    /*
    // Update byte/uint8_t array signals
    for (int i = 0; i < signal_count_byte_array; i++) {
      // Set comparison_value to NULL aka. '\0' OR int value of 0 for arbitrary reasons
      int8_t comparison_value = 0;
      int8_t temp_value = command[signal_stored.byte_array_name[i].c_str()] | comparison_value;
      if (signal_stored.byte_array_direction[i] != 0 && temp_value != comparison_value) {
        //signal_stored.byte_array_value[i] = temp_value;
        //Serial.print(signal_stored.byte_array_name[i]);
        //Serial.printf(": %c, ", char(signal_stored.byte_array_value[i]));

        Serial.print(signal_stored.byte_array_name[i]);
        Serial.printf(": %i, ", temp_value);
      }
    }
    */

    Serial.println();

    Serial.print("Current signal values -> ");

    // Booleans
    for (int i = 0; i < signal_count_bool; i++) {
      Serial.print(signal_stored.bool_name[i]);
      Serial.printf(": %s, ", signal_stored.bool_value[i] ? "true" : "false");
    }

    // Integers
    for (int i = 0; i < signal_count_int; i++) {
      Serial.print(signal_stored.int_name[i]);
      Serial.printf(": %i, ", signal_stored.int_value[i]);
    }

    // Floats
    for (int i = 0; i < signal_count_float; i++) {
      Serial.print(signal_stored.float_name[i]);
      Serial.printf(": %f, ", signal_stored.float_value[i]);
    }

    // Strings
    for (int i = 0; i < signal_count_string; i++) {
      Serial.print(signal_stored.string_name[i]);
      Serial.printf(": %s, ", signal_stored.string_value[i]);
    }
    Serial.println();

    /*
    // Bytes
    for (int i = 0; i < signal_count_byte_array; i++) {
      Serial.print(signal_stored.byte_array_name[i]);
      Serial.printf(": %i, ", signal_stored.byte_array_value[i]);
    }
    Serial.println();
    */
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
      // This is positioned here to allow station_state to become STATION_BUSY when dispensing
      if (signal_stored.string_value[SIGNAL_MAINTENANCE] == "1") {
        station_state = STATION_MAINTENANCE;
      }
      else {
        // At this point, this is safe to assume is the case
        station_state = STATION_IDLE;
      }

      handleFrame(payload, len);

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
      || signal_stored.string_value[SIGNAL_DISPENSE] == "1" && status_msg["state"].as<uint8_t>() != STATION_BUSY) {
    // ||signal_stored[1] == "1" && status_msg["state"].as<uint8_t>() != STATION_BUSY
    past_LedState = status_msg["state"].as<uint8_t>();
    signal_stored.string_value[SIGNAL_DISPENSE] = "1";
    Serial.println("Station state temporarily set to BUSY; Dispensing");
  }

  // The dispensing process activates when the station state is STATION_BUSY.
  if (signal_stored.string_value[SIGNAL_DISPENSE] == "1") {
    station_state = STATION_BUSY;
    constructStatusMsg(status_msg, station_state);

    // The dispensing process with side A
    if (dispensing == true && signal_stored.string_value[SIGNAL_DISPENSING_SIDE] == "A") {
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

    if (dispensing == false && signal_stored.string_value[SIGNAL_DISPENSING_SIDE] == "A") {
      if (pos1 > POS_A) {
        servoWrite(servoPin_1, 180-pos1);
        //servoWrite(servoPin_2, pos1/2);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        signal_stored.string_value[SIGNAL_DISPENSE] = "0";
        signal_stored.string_value[SIGNAL_DISPENSING_SIDE] = "B";
        constructStatusMsg(status_msg, past_LedState);
        Serial.println("PCB dispensing complete (side A)");
      }
    }

    // The dispensing process with side B
    if (dispensing == true && signal_stored.string_value[SIGNAL_DISPENSING_SIDE] == "B") {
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

    if (dispensing == false && signal_stored.string_value[SIGNAL_DISPENSING_SIDE] == "B") {
      if (pos1 > POS_A) {
        //servoWrite(servoPin_1, 180-pos1/2);
        servoWrite(servoPin_2, pos1);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        signal_stored.string_value[SIGNAL_DISPENSE] = "0";
        signal_stored.string_value[SIGNAL_DISPENSING_SIDE] = "A";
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
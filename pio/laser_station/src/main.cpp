#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Arduino.h>
#include <inttypes.h>
#include <vector>

#define LED_PIN 8
#define LED_COUNT 1

// WiFi and WebSocket configuration
const char* stationID = "a4013266-0248-4881-b0a2-dae3b7a99bff";
const char* SSID = "TP-Link_285E";
const char* PASS = "gruppe543";
const char* SERVER = "192.168.0.106";
const uint16_t WS_PORT = 9000;

const uint32_t PUB_PERIOD_US = 10000; // 500000; // Send WIFI message every 10ms (0.01s)

// Pin definitions
const int buttonPin = 2;  // the number of the pushbutton pin
const int servoPin_1 = 11; // Servo pin 1
const int servoPin_2 = 10; // Servo pin 2

// Servo position variables
int pos1 = 0;    // variable to store the servo position
const int POS_START = 0; // The start position of each servo motor
const int POS_END = 110; // The destination of each servo motor

bool dispensing = true; // Indicates if the station is currently dispensing the PCB downward (true) or upward (false)
uint8_t station_state = 255; // Indicates the state of the station

int buttonState = 0;  // variable for reading the pushbutton status

const int freq = 50;
const int resolution = 14;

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

// Number of signal values of each compatible datatype
const uint8_t signal_count_bool = 3;
const uint8_t signal_count_int = 1;
const uint8_t signal_count_double = 1;
const uint8_t signal_count_string = 2;
const uint8_t signal_count_byte_array = 1;
const uint8_t signal_count_bool_array = 1;
const uint8_t signal_count_int_array = 1;
const uint8_t signal_count_double_array = 1;
const uint8_t signal_count_string_array = 1;

// Number of signal values sent via wifi
const uint8_t signal_count =  signal_count_bool + 
                              signal_count_int + 
                              signal_count_double + 
                              signal_count_string + 
                              signal_count_byte_array +
                              signal_count_bool_array +
                              signal_count_int_array +
                              signal_count_double_array +
                              signal_count_string_array;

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
  int64_t int_value[signal_count_int];

  // double
  String double_name[signal_count_double];
  uint8_t double_direction[signal_count_double];
  uint8_t double_type;
  double double_value[signal_count_double];

  // Strings
  String string_name[signal_count_string];
  uint8_t string_direction[signal_count_string];
  uint8_t string_type;
  String string_value[signal_count_string];

  // Vector array of bytes (uint8_t)
  String byte_array_name[signal_count_byte_array];
  uint8_t byte_array_direction[signal_count_byte_array];
  uint8_t byte_array_type;
  std::vector<uint8_t> byte_array_value;

  // Vector array of bools
  String bool_array_name[signal_count_bool_array];
  uint8_t bool_array_direction[signal_count_bool_array];
  uint8_t bool_array_type;
  std::vector<bool> bool_array_value;

  // Vector array of integers
  String int_array_name[signal_count_int_array];
  uint8_t int_array_direction[signal_count_int_array];
  uint8_t int_array_type;
  std::vector<int64_t> int_array_value;

  // Vector array of doubles
  String double_array_name[signal_count_double_array];
  uint8_t double_array_direction[signal_count_double_array];
  uint8_t double_array_type;
  std::vector<double> double_array_value;

  // Vector array of string
  String string_array_name[signal_count_string_array];
  uint8_t string_array_direction[signal_count_string_array];
  uint8_t string_array_type;
  std::vector<String> string_array_value;
};

enum signal_names {
  // Booleans
  SIGNAL_MAINTENANCE = 1,
  SIGNAL_DISPENSE = 2,

  // int

  // double

  // String
  SIGNAL_DISPENSING_SIDE = 1,

  // byte array

  // Bool array
  
  // Int array

  // Double array

  // String array
};

SignalDescriptor signal_stored = {
  // Booleans
  {"bool_test", "maintenance", "dispense"}, 
  {2, 1, 2}, 
  1,
  {0, 0, 0},

  // int
  {"int_test"}, 
  {2}, 
  2,
  {0},

  // double
  {"double_test"}, 
  {2}, 
  3,
  {0.0},

  // String
  {"string_test", "dispensing_side"}, 
  {2, 1}, 
  4,
  {"0", "A"},

  // byte/uint8_t array
  {"byte_array_test"}, 
  {2}, 
  5,
  std::vector<uint8_t>({0}),

  // Bool array
  {"bool_array_test"}, 
  {2}, 
  6,
  std::vector<bool>({0}),

  // Int array
  {"int_array_test"}, 
  {2}, 
  7,
  std::vector<int64_t>({0}),

  // double array
  {"double_array_test"}, 
  {2}, 
  8,
  std::vector<double>({0.0}),

  // String array
  {"string_array_test"}, 
  {2}, 
  9,
  std::vector<String>({"0"})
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

// Build the JSON status payload sent to the server. This describes the station's
// identity, state, supported operations and the current values of all signals so
// the controller can decide whether to accept new commands or report a fault.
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
    char integer_value[22];
    snprintf(integer_value, sizeof(integer_value), "%" PRId64 "n", signal_stored.int_value[i]);
    signal["value"]["integer_value"] = integer_value;
  }

  // Updates all double signals in status_msg
  for (int i=0; i<signal_count_double; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.double_name[i];
    signal["direction"] = signal_stored.double_direction[i];

    signal["value"]["type"] = signal_stored.double_type;
    signal["value"]["double_value"] = signal_stored.double_value[i];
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
  for (int i=0; i<signal_count_byte_array; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.byte_array_name[i];
    signal["direction"] = signal_stored.byte_array_direction[i];

    signal["value"]["type"] = signal_stored.byte_array_type;
    JsonArray byte_values = signal["value"].createNestedArray("byte_array_value");
    for (const uint8_t value : signal_stored.byte_array_value) {
      byte_values.add(value);
    }
  }

  // Updates all bool array signals in status_msg
  for (int i=0; i<signal_count_bool_array; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.bool_array_name[i];
    signal["direction"] = signal_stored.bool_array_direction[i];

    signal["value"]["type"] = signal_stored.bool_array_type;
    JsonArray bool_values = signal["value"].createNestedArray("bool_array_value");
    for (const bool value : signal_stored.bool_array_value) {
      bool_values.add(value);
    }
  }

  // Updates all int array signals in status_msg
  for (int i=0; i<signal_count_int_array; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.int_array_name[i];
    signal["direction"] = signal_stored.int_array_direction[i];

    signal["value"]["type"] = signal_stored.int_array_type;
    JsonArray int_values = signal["value"].createNestedArray("integer_array_value");
    for (const int64_t value : signal_stored.int_array_value) {
      char integer_value[22];
      snprintf(integer_value, sizeof(integer_value), "%" PRId64 "n", value);
      int_values.add(integer_value);
    }
  }

  // Updates all double array signals in status_msg
  for (int i=0; i<signal_count_double_array; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.double_array_name[i];
    signal["direction"] = signal_stored.double_array_direction[i];

    signal["value"]["type"] = signal_stored.double_array_type;
    JsonArray double_values = signal["value"].createNestedArray("double_array_value");
    for (const double value : signal_stored.double_array_value) {
      double_values.add(value);
    }
  }

  // Updates all string array signals in status_msg
  for (int i=0; i<signal_count_string_array; i++) {
    JsonObject signal = signals.add().to<JsonObject>();
    signal["name"] = signal_stored.string_array_name[i];
    signal["direction"] = signal_stored.string_array_direction[i];

    signal["value"]["type"] = signal_stored.string_array_type;
    JsonArray string_values = signal["value"].createNestedArray("string_array_value");
    for (const String value : signal_stored.string_array_value) {
      string_values.add(value);
    }
  }
}

static void publishCommandAck(const char* commandId) {
  JsonDocument acknowledgement;
  acknowledgement["command_id"] = commandId;

  String acknowledgementData;
  serializeJson(acknowledgement, acknowledgementData);

  JsonDocument frame;
  frame["id"] = "command_ack";
  frame["kind"] = "publish";
  frame["capability"] = "/station_esp/a401326602484881b0a2dae3b7a99bff/ack";
  frame["payload"]["data"] = acknowledgementData;

  String text;
  serializeJson(frame, text);
  ws.sendTXT(text);
}

// All incoming WebSocket payloads are parsed here. The frame may contain an ACK for
// a previously sent publish, an error report, or a command object that updates local
// signal values. Each command is validated before it is applied so an invalid array or
// type does not corrupt the station state.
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
    const char* commandId = nullptr;
    if (!command["command_id"].is<const char*>()) {
      Serial.println("Command is missing a valid command_id; acknowledgement not sent");
    } else {
      commandId = command["command_id"].as<const char*>();
    }

    // Update signal values if they are set to anything but input
    Serial.print("\nNewly assigned signals -> ");

    // Update boolean signals
    for (int i = 0; i < signal_count_bool; i++) {
      JsonVariantConst value = command[signal_stored.bool_name[i].c_str()];
      if (signal_stored.bool_direction[i] != 0 && value.is<bool>()) {
        signal_stored.bool_value[i] = value.as<bool>();
        Serial.print(signal_stored.bool_name[i]);
        Serial.printf(": %s, ", signal_stored.bool_value[i] ? "true" : "false");
      }
    }

    // Update int signals
    for (int i = 0; i < signal_count_int; i++) {
      JsonVariantConst value = command[signal_stored.int_name[i].c_str()];
      if (signal_stored.int_direction[i] != 0 && value.is<int64_t>()) {
        signal_stored.int_value[i] = value.as<int64_t>();
        Serial.print(signal_stored.int_name[i]);
        //Serial.printf(": %i, ", signal_stored.int_value[i]);
        Serial.printf(": %", PRId64 ", ", signal_stored.int_value[i]);
      }
    }

    // Update double signals
    for (int i = 0; i < signal_count_double; i++) {
      JsonVariantConst value = command[signal_stored.double_name[i].c_str()];
      if (signal_stored.double_direction[i] != 0 && value.is<double>()) {
        signal_stored.double_value[i] = value.as<double>();
        Serial.print(signal_stored.double_name[i]);
        Serial.printf(": %.17g, ", signal_stored.double_value[i]);
      }
    }

    // Update string signals
    for (int i = 0; i < signal_count_string; i++) {
      JsonVariantConst value = command[signal_stored.string_name[i].c_str()];
      if (signal_stored.string_direction[i] != 0 && value.is<String>()) {
        signal_stored.string_value[i] = value.as<String>();
        Serial.print(signal_stored.string_name[i]);
        Serial.printf(": %s, ", signal_stored.string_value[i]);
      }
    }

    // Update byte/uint8_t array signals
    for (int i = 0; i < signal_count_byte_array; i++) {
      const char* name = signal_stored.byte_array_name[i].c_str();
      JsonVariantConst received_value = command[name];
      if (signal_stored.byte_array_direction[i] == 0 || received_value.isUnbound()) {
        continue;
      }

      if (!received_value.is<JsonArrayConst>()) {
        Serial.printf("Invalid array '%s': expected a JSON array\n", name);
        continue;
      }

      std::vector<uint8_t> temp_value;
      JsonArrayConst received_bytes = received_value.as<JsonArrayConst>();
      temp_value.reserve(received_bytes.size());

      bool valid_byte_array = true;
      for (JsonVariantConst byte_value : received_bytes) {
        if (!byte_value.is<uint8_t>()) {
          Serial.printf("Invalid byte array '%s': each value must be in [0, 255]\n", name);
          valid_byte_array = false;
          break;
        }
        temp_value.push_back(byte_value.as<uint8_t>());
      }

      if (!valid_byte_array) {
        continue;
      }

      signal_stored.byte_array_value = temp_value;
      Serial.print(signal_stored.byte_array_name[i]);
      Serial.print(": (");
      for (uint8_t value : signal_stored.byte_array_value) {
        Serial.printf("%u, ", static_cast<unsigned int>(value));
      }
      Serial.print("), ");
    }

    // Update bool array signals
    for (int i = 0; i < signal_count_bool_array; i++) {
      const char* name = signal_stored.bool_array_name[i].c_str();
      JsonVariantConst received_value = command[name];
      if (signal_stored.bool_array_direction[i] == 0 || received_value.isUnbound()) {
        continue;
      }

      if (!received_value.is<JsonArrayConst>()) {
        Serial.printf("Invalid array '%s': expected a JSON array\n", name);
        continue;
      }

      std::vector<bool> temp_value;
      JsonArrayConst received_bools = received_value.as<JsonArrayConst>();
      temp_value.reserve(received_bools.size());

      bool valid_bool_array = true;
      for (JsonVariantConst bool_value : received_bools) {
        if (!bool_value.is<bool>()) {
          Serial.printf("Invalid bool array '%s': each value must be in [0, 1]\n", name);
          valid_bool_array = false;
          break;
        }
        temp_value.push_back(bool_value.as<bool>());
      }

      if (!valid_bool_array) {
        continue;
      }

      signal_stored.bool_array_value = temp_value;
      Serial.print(signal_stored.bool_array_name[i]);
      Serial.print(": (");
      for (bool value : signal_stored.bool_array_value) {
        Serial.printf("%u, ", static_cast<bool>(value));
      }
      Serial.print("), ");
    }

    // Update int array signals
    for (int i = 0; i < signal_count_int_array; i++) {
      const char* name = signal_stored.int_array_name[i].c_str();
      JsonVariantConst received_value = command[name];
      if (signal_stored.int_array_direction[i] == 0 || received_value.isUnbound()) {
        continue;
      }

      if (!received_value.is<JsonArrayConst>()) {
        Serial.printf("Invalid array '%s': expected a JSON array\n", name);
        continue;
      }

      std::vector<int64_t> temp_value;
      JsonArrayConst received_ints = received_value.as<JsonArrayConst>();
      temp_value.reserve(received_ints.size());

      bool valid_int_array = true;
      for (JsonVariantConst int_value : received_ints) {
        if (!int_value.is<int64_t>()) {
          Serial.printf("Invalid int array '%s': each value must be an int64_t \n", name);
          valid_int_array = false;
          break;
        }
        temp_value.push_back(int_value.as<int64_t>());
      }

      if (!valid_int_array) {
        continue;
      }

      signal_stored.int_array_value = temp_value;
      Serial.print(signal_stored.int_array_name[i]);
      Serial.print(": (");
      for (int value : signal_stored.int_array_value) {
        Serial.printf("%u, ", static_cast<int>(value));
      }
      Serial.print("), ");
    }

    // Update double array signals
    for (int i = 0; i < signal_count_double_array; i++) {
      const char* name = signal_stored.double_array_name[i].c_str();
      JsonVariantConst received_value = command[name];
      if (signal_stored.double_array_direction[i] == 0 || received_value.isUnbound()) {
        continue;
      }

      if (!received_value.is<JsonArrayConst>()) {
        Serial.printf("Invalid array '%s': expected a JSON array\n", name);
        continue;
      }

      std::vector<double> temp_value;
      JsonArrayConst received_doubles = received_value.as<JsonArrayConst>();
      temp_value.reserve(received_doubles.size());

      bool valid_double_array = true;
      for (JsonVariantConst double_value : received_doubles) {
        if (!double_value.is<double>()) {
          Serial.printf("Invalid double array '%s': each value must be a double value\n", name);
          valid_double_array = false;
          break;
        }
        temp_value.push_back(double_value.as<double>());
      }

      if (!valid_double_array) {
        continue;
      }

      signal_stored.double_array_value = temp_value;
      Serial.print(signal_stored.double_array_name[i]);
      Serial.print(": (");
      for (double value : signal_stored.double_array_value) {
        Serial.printf("%f, ", static_cast<double>(value));
      }
      Serial.print("), ");
    }

    // Update string array signals
    for (int i = 0; i < signal_count_string_array; i++) {
      const char* name = signal_stored.string_array_name[i].c_str();
      JsonVariantConst received_value = command[name];
      if (signal_stored.string_array_direction[i] == 0 || received_value.isUnbound()) {
        continue;
      }

      if (!received_value.is<JsonArrayConst>()) {
        Serial.printf("Invalid array '%s': expected a JSON array\n", name);
        continue;
      }

      std::vector<String> temp_value;
      JsonArrayConst received_strings = received_value.as<JsonArrayConst>();
      temp_value.reserve(received_strings.size());

      bool valid_string_array = true;
      for (JsonVariantConst string_value : received_strings) {
        if (!string_value.is<String>()) {
          Serial.printf("Invalid string array '%s': each value must be a string value\n", name);
          valid_string_array = false;
          break;
        }
        temp_value.push_back(string_value.as<String>());
      }

      if (!valid_string_array) {
        continue;
      }

      signal_stored.string_array_value = temp_value;
      Serial.print(signal_stored.string_array_name[i]);
      Serial.print(": (");
      for (String value : signal_stored.string_array_value) {
        Serial.print(static_cast<String>(value));
        Serial.print(", ");
      }
      Serial.print("), ");
    }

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

    // doubles
    for (int i = 0; i < signal_count_double; i++) {
      Serial.print(signal_stored.double_name[i]);
      Serial.printf(": %.17g, ", signal_stored.double_value[i]);
    }

    // Strings
    for (int i = 0; i < signal_count_string; i++) {
      Serial.print(signal_stored.string_name[i]);
      Serial.printf(": %s, ", signal_stored.string_value[i]);
    }

    // Byte arrays
    for (int i = 0; i < signal_count_byte_array; i++) {
      Serial.print(signal_stored.byte_array_name[i]);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.byte_array_value.size(); j++) {
          Serial.printf("%i, ", signal_stored.byte_array_value[j]);
      }
      Serial.print("), ");
    }

    // Bool arrays
    for (int i = 0; i < signal_count_bool_array; i++) {
      Serial.print(signal_stored.bool_array_name[i]);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.bool_array_value.size(); j++) {
          Serial.printf("%s, ", signal_stored.bool_array_value[j] ? "true" : "false");
      }
      Serial.print("), ");
    }

    // Int arrays
    for (int i = 0; i < signal_count_int_array; i++) {
      Serial.print(signal_stored.int_array_name[i]);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.int_array_value.size(); j++) {
          Serial.printf("%i, ", signal_stored.int_array_value[j]);
      }
      Serial.print("), ");
    }

    // double arrays
    for (int i = 0; i < signal_count_double_array; i++) {
      Serial.print(signal_stored.double_array_name[i]);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.double_array_value.size(); j++) {
          Serial.printf("%f, ", signal_stored.double_array_value[j]);
      }
      Serial.print("), ");
    }

    // String arrays
    for (int i = 0; i < signal_count_string_array; i++) {
      Serial.print(signal_stored.string_array_name[i]);
      Serial.print(": (");

      for (int j = 0; j < signal_stored.string_array_value.size(); j++) {
          Serial.printf("%s, ", signal_stored.string_array_value[j]);
      }
      Serial.print("), ");
    }

    Serial.println();
    if (commandId != nullptr) {
      publishCommandAck(commandId);
    }
  }
}

// Triggers whenever the websocket receives a message from wifi
static void onWsEvent(WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED: {
      Serial.println("Station state set to IDLE; ws connected");
      station_state = STATION_IDLE;
      wsReady = true;

      // This ensures the publisher stays connected by subscribing to the command
      // channel for this station.
      JsonDocument subscription;
      subscription["id"] = "sub";
      subscription["kind"] = "subscribe";
      subscription["capability"] = "/station_esp/a401326602484881b0a2dae3b7a99bff/cmd";

      String text;
      serializeJson(subscription, text);
      ws.sendTXT(text);
      break;
    }
    case WStype_DISCONNECTED:
      Serial.println("Station state set to OFFLINE; ws disconnected");
      station_state = STATION_OFFLINE;
      wsReady = false;
      break;
    case WStype_TEXT:
      // This is positioned here to allow station_state to become STATION_BUSY when dispensing
      if (signal_stored.bool_value[SIGNAL_MAINTENANCE] == 1) {
        station_state = STATION_MAINTENANCE;
      }
      else {
        // In this section of code, it is safe to assume the following 
        // because of the received websocket msg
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

// A button press or an incoming dispense signal starts a cycle, the servo moves
// in steps toward the configured end position, and once the end is reached the
// station swaps sides and returns to its previous LED state. This keeps the 
// physical motion independent from the WiFi task while still allowing remote commands
// to trigger the same behavior.
void loop_dispensing() {
  buttonState = digitalRead(buttonPin);

  if (buttonState == 1       && status_msg["state"].as<uint8_t>() != STATION_BUSY 
      || signal_stored.bool_value[SIGNAL_DISPENSE] == 1 && status_msg["state"].as<uint8_t>() != STATION_BUSY) {
    // ||signal_stored[1] == "1" && status_msg["state"].as<uint8_t>() != STATION_BUSY
    past_LedState = status_msg["state"].as<uint8_t>();
    signal_stored.bool_value[SIGNAL_DISPENSE] = 1;
    Serial.println("Station state temporarily set to BUSY; Dispensing");
  }

  // The dispensing process activates when the station state is STATION_BUSY.
  if (signal_stored.bool_value[SIGNAL_DISPENSE] == 1) {
    station_state = STATION_BUSY;
    constructStatusMsg(status_msg, station_state);

    // The dispensing process with side A
    if (dispensing == true && signal_stored.string_value[SIGNAL_DISPENSING_SIDE] == "A") {
      if (pos1 < POS_END) {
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
      if (pos1 > POS_START) {
        servoWrite(servoPin_1, 180-pos1);
        //servoWrite(servoPin_2, pos1/2);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        signal_stored.bool_value[SIGNAL_DISPENSE] = 0;
        signal_stored.string_value[SIGNAL_DISPENSING_SIDE] = "B";
        constructStatusMsg(status_msg, past_LedState);
        Serial.println("PCB dispensing complete (side A)");
      }
    }

    // The dispensing process with side B
    if (dispensing == true && signal_stored.string_value[SIGNAL_DISPENSING_SIDE] == "B") {
      if (pos1 < POS_END) {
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
      if (pos1 > POS_START) {
        //servoWrite(servoPin_1, 180-pos1/2);
        servoWrite(servoPin_2, pos1);
        pos1--;
        delay(5);
      }
      else {
        dispensing = true;
        signal_stored.bool_value[SIGNAL_DISPENSE] = 0;
        signal_stored.string_value[SIGNAL_DISPENSING_SIDE] = "A";
        constructStatusMsg(status_msg, past_LedState);
        Serial.println("PCB dispensing complete (side B)");
      }
    }

  }
}

// Connect the ESP to the local WiFi network and then bring up the WebSocket client.
// The firmware continues to run the dispense logic while the connection is still in
// progress, which keeps the hardware responsive during startup and reconnection.
void connect_to_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // before begin(): no modem sleep latency
  WiFi.begin(SSID, PASS);

  constructStatusMsg(status_msg, station_state);

  Serial.println("Connecting to Wifi...");
  while (WiFi.status() != WL_CONNECTED) {
    loop_dispensing();
    delay(1);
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

// Keep the station state machine active, publishes status at a fixed interval when the 
// WebSocket is ready, listens for incoming frames, and runs the mechanical dispense cycle
// as a background action.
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

      // Publish status message every PUB_PERIOD_US microseconds. This is done for stability
      if (wsReady && (int32_t)(micros() - nextPubUs) >= 0) {
        
        // Dynamically allocate space for wifi payload
        String payload;
        payload.reserve(measureJson(status_msg));
        serializeJson(status_msg, payload);
        pubSeq++;
        sentUs[pubSeq % 32] = micros();
        
        auto text = String(
          "{\"id\":") +
          pubSeq +
          ",\"kind\":\"publish\",\"capability\":\"/station_esp/a401326602484881b0a2dae3b7a99bff/return\",\"payload\":" +
          payload +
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

  delay(1);
}